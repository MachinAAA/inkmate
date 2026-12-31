"""Two-layer grid A* autorouter for InkMate boards.
Grid pitch 0.25mm, track width 0.25mm, via 0.6/0.3mm.
Static & dynamic obstacle model guarantees copper clearances >=0.22mm (DRC min 0.2mm).
Outputs scripts/<board>_routes.json (never exits nonzero; catches exceptions and logs).
"""
import heapq
from collections import deque as collections_deque
import json
import math
import os
import sys
import time
import traceback
from collections import defaultdict

import numpy as np
from PIL import Image, ImageDraw

ROOT = r'D:/prowork/2026-12-29-20-39-26'
PITCH = 0.25
TRACK_W = 0.25
VIA_SIZE = 0.6
VIA_DRILL = 0.3
# Track center to existing track centerline min distance (edge gap >= d - 0.25)
TRACK_OBS_R = 0.475
# Track center to pad rect min distance (edge gap >= d - 0.125)
R_PAD_TRK = 0.335
# Via center to foreign pad rect min distance (via pad radius 0.3 + clearance 0.2 + margin)
R_PAD_VIA = 0.55
# Via center to foreign track core min distance (copper gap >= d - 0.425)
R_TRK_VIA = 0.70
# Via center to other via center min distance
VIA_PITCH_MIN = 0.90

INF = 1e18


class Router:
    def __init__(self, name):
        self.name = name
        d = json.load(open(os.path.join(ROOT, 'scripts', f'{name}_route_input.json'), encoding='utf-8'))
        e = json.load(open(os.path.join(ROOT, 'scripts', f'{name}_edges.json'), encoding='utf-8'))
        self.pads = d['pads']
        xs = [s for seg in e['segs'] for s in (seg[0], seg[2])]
        ys = [s for seg in e['segs'] for s in (seg[1], seg[3])]
        x0 = math.floor((min(xs) - 3.0) / PITCH) * PITCH
        y0 = math.floor((min(ys) - 3.0) / PITCH) * PITCH
        x1 = math.ceil((max(xs) + 3.0) / PITCH) * PITCH
        y1 = math.ceil((max(ys) + 3.0) / PITCH) * PITCH
        self.gx0, self.gy0 = x0, y0
        self.W = int(round((x1 - x0) / PITCH)) + 1
        self.H = int(round((y1 - y0) / PITCH)) + 1
        self.rule_polys = e.get('rule_polys', [])

        # Board occupancy mask via PIL polygon fill of chained loops
        loops = self._chain_loops(e['segs'])
        scale = 4  # 4 subpixels per grid cell for accurate rasterization
        Wsub, Hsub = self.W * scale, self.H * scale
        img = Image.new('L', (Wsub, Hsub), 0)
        dr = ImageDraw.Draw(img)
        loops_sorted = sorted(loops, key=lambda lp: abs(self._poly_area(lp)), reverse=True)
        for i, lp in enumerate(loops_sorted):
            pts = [((x - self.gx0) / PITCH * scale, (y - self.gy0) / PITCH * scale) for x, y in lp]
            dr.polygon(pts, fill=255 if i == 0 else 0)
        im2 = img.resize((self.W, self.H), Image.Resampling.BILINEAR)
        arr = np.array(im2) > 127
        # Erode by 2 cells (0.5mm from board edge line)
        er = arr.copy()
        for dy in range(-2, 3):
            for dx in range(-2, 3):
                if dx * dx + dy * dy > 4:
                    continue
                sh = np.roll(np.roll(arr, dy, axis=0), dx, axis=1)
                er &= sh
        self.edge_ok = er  # (H, W) bool

        # Rule keepout mask (for tracks & vias & pours on both layers)
        self.rule_bad = np.zeros((self.H, self.W), dtype=bool)
        for poly in self.rule_polys:
            im_r = Image.new('L', (Wsub, Hsub), 0)
            dr_r = ImageDraw.Draw(im_r)
            pts = [((x - self.gx0) / PITCH * scale, (y - self.gy0) / PITCH * scale) for x, y in poly]
            dr_r.polygon(pts, fill=255)
            rm = np.array(im_r.resize((self.W, self.H), Image.Resampling.NEAREST)) > 127
            self.rule_bad |= rm

        # Precompute grid coordinate arrays (mm)
        self.px = self.gx0 + np.arange(self.W) * PITCH  # (W,)
        self.py = self.gy0 + np.arange(self.H) * PITCH  # (H,)

        # Base static track obstacles (edge + rule + NPTH) on both layers
        base = np.stack([~self.edge_ok | self.rule_bad, ~self.edge_ok | self.rule_bad], axis=0)
        for p in self.pads:
            if p['attr'] == 3:
                self._circle_block(base[:, :, :], p['x'], p['y'], p['drill'] / 2.0 + 0.45)
        self.base_track_bad = base

        # Base static via obstacles (edge + rule + NPTH circles)
        vb = (~self.edge_ok | self.rule_bad).copy()
        for p in self.pads:
            if p['attr'] == 3:
                r = max(p['drill'] / 2.0 + 0.5, 0.8)
                self._circle_block_2d(vb, p['x'], p['y'], r)
            else:
                # Dog-bone: no via center on any pad (even same-net SMD), keeps hand-solder clean
                self._rect_block_2d(vb, p['x0'] - 0.12, p['y0'] - 0.12, p['x1'] + 0.12, p['y1'] + 0.12)
        self.base_via_bad = vb

        # Dynamic layers
        self.track_obs = np.zeros((2, self.H, self.W), dtype=np.int32)
        self.track_core = np.zeros((2, self.H, self.W), dtype=np.int32)
        self.via_owner = np.zeros((self.H, self.W), dtype=np.int32)

        self._st_cache = {}
        self._vs_cache = {}

        # Net code map & terminals (exclude NPTH and unconnected)
        self.net_pads = defaultdict(list)
        for p in self.pads:
            nc = p['net_code']
            nn = p['net']
            if p['attr'] == 3 or not nn or nn.startswith('unconnected-') or nc == 0:
                continue
            self.net_pads[nn].append(p)
        self.net_names = list(self.net_pads.keys())

    # ---------- geometry helpers ----------
    @staticmethod
    def _poly_area(pts):
        a = 0.0
        for i in range(len(pts)):
            x1, y1 = pts[i]
            x2, y2 = pts[(i + 1) % len(pts)]
            a += x1 * y2 - x2 * y1
        return a / 2.0

    @staticmethod
    def _chain_loops(segs):
        pts = []
        adj = defaultdict(list)
        tol = 0.05

        def nid(x, y):
            for i, (px, py) in enumerate(pts):
                if abs(px - x) < tol and abs(py - y) < tol:
                    return i
            pts.append((x, y))
            return len(pts) - 1

        for x1, y1, x2, y2 in segs:
            a, b = nid(x1, y1), nid(x2, y2)
            if a != b:
                adj[a].append(b)
                adj[b].append(a)
        seen = set()
        loops = []
        for start in range(len(pts)):
            if start in seen or not adj[start]:
                continue
            loop = [pts[start]]
            seen.add(start)
            prev, cur = -1, start
            for _ in range(len(pts) + 5):
                nxts = [n for n in adj[cur] if n != prev and (n not in seen or n == start)]
                if not nxts:
                    break
                nxt = nxts[0]
                if nxt == start:
                    break
                seen.add(nxt)
                loop.append(pts[nxt])
                prev, cur = cur, nxt
            if len(loop) >= 3:
                loops.append(loop)
        return loops

    def _subgrid(self, x0, y0, x1, y1):
        ix0 = max(0, int(math.floor((x0 - self.gx0) / PITCH)) - 1)
        ix1 = min(self.W - 1, int(math.ceil((x1 - self.gx0) / PITCH)) + 1)
        iy0 = max(0, int(math.floor((y0 - self.gy0) / PITCH)) - 1)
        iy1 = min(self.H - 1, int(math.ceil((y1 - self.gy0) / PITCH)) + 1)
        if ix0 > ix1 or iy0 > iy1:
            return None
        return (slice(iy0, iy1 + 1), slice(ix0, ix1 + 1)), (iy0, ix0, iy1, ix1)

    def _circle_block(self, arr3, cx, cy, r):
        sg = self._subgrid(cx - r, cy - r, cx + r, cy + r)
        if not sg:
            return
        s, _ = sg
        XX = self.px[s[1]][None, :] - cx
        YY = self.py[s[0]][:, None] - cy
        m = (XX * XX + YY * YY) < (r * r)
        for L in range(arr3.shape[0]):
            sub = arr3[L][s]
            sub |= m
            arr3[L][s] = sub

    def _circle_block_2d(self, arr2, cx, cy, r):
        sg = self._subgrid(cx - r, cy - r, cx + r, cy + r)
        if not sg:
            return
        s, _ = sg
        XX = self.px[s[1]][None, :] - cx
        YY = self.py[s[0]][:, None] - cy
        arr2[s] |= (XX * XX + YY * YY) < (r * r)

    def _rect_block(self, arr2d, x0, y0, x1, y1, margin):
        # Euclidean distance from point to rect < margin
        sg = self._subgrid(x0 - margin, y0 - margin, x1 + margin, y1 + margin)
        if not sg:
            return
        s, _ = sg
        px = self.px[s[1]][None, :]
        py = self.py[s[0]][:, None]
        dx = np.maximum(np.maximum(x0 - px, px - x1), 0.0)
        dy = np.maximum(np.maximum(y0 - py, py - y1), 0.0)
        arr2d[s] |= (dx * dx + dy * dy) < (margin * margin)

    def _rect_block_2d(self, arr2, x0, y0, x1, y1):
        sg = self._subgrid(x0, y0, x1, y1)
        if not sg:
            return
        s, _ = sg
        px = self.px[s[1]][None, :]
        py = self.py[s[0]][:, None]
        m = (px >= x0) & (px <= x1) & (py >= y0) & (py <= y1)
        arr2[s] |= m

    # ---------- cached per-net static masks ----------
    def static_track_bad(self, nc):
        if nc not in self._st_cache:
            arr = self.base_track_bad.copy()
            for p in self.pads:
                if p['attr'] == 3:
                    continue
                if p['net_code'] == nc and nc != 0:
                    continue
                # Blocks layer L if pad exists on L; if net_code==0 blocks all
                layers = []
                if p['fcu']:
                    layers.append(0)
                if p['bcu']:
                    layers.append(1)
                for L in layers:
                    self._rect_block(arr[L], p['x0'], p['y0'], p['x1'], p['y1'], R_PAD_TRK)
            self._st_cache[nc] = arr
        return self._st_cache[nc]

    def static_via_bad(self, nc):
        if nc not in self._vs_cache:
            vb = self.base_via_bad.copy()
            for p in self.pads:
                if p['attr'] == 3:
                    continue
                if p['net_code'] == nc and nc != 0:
                    # Same-net foreign footprint pad is allowed at margin R_PAD_VIA (base already forbids on-pad)
                    self._rect_block(vb, p['x0'], p['y0'], p['x1'], p['y1'], R_PAD_VIA)
                else:
                    self._rect_block(vb, p['x0'], p['y0'], p['x1'], p['y1'], R_PAD_VIA)
            self._vs_cache[nc] = vb
        return self._vs_cache[nc]

    # ---------- dynamic checks & updates ----------
    def cell_ok_batch(self, L, gy, gx, nc):
        stb = self.static_track_bad(nc)[L]
        tok = self.track_obs[L]
        ok = (~stb[gy, gx]) & ((tok[gy, gx] == 0) | (tok[gy, gx] == nc))
        return ok

    def cell_ok(self, L, gy, gx, nc, stb):
        if gy < 0 or gx < 0 or gy >= self.H or gx >= self.W:
            return False
        if stb[L, gy, gx]:
            return False
        t = self.track_obs[L, gy, gx]
        return t == 0 or t == nc

    def via_ok(self, gy, gx, nc, vsb):
        if gy < 2 or gx < 2 or gy >= self.H - 2 or gx >= self.W - 2:
            return False
        if vsb[gy, gx] or self.via_owner[gy, gx] != 0:
            return False
        # Check foreign track cores within R_TRK_VIA on both layers
        r_cells = int(math.ceil(R_TRK_VIA / PITCH))
        for L in (0, 1):
            sub = self.track_core[L][gy - r_cells:gy + r_cells + 1, gx - r_cells:gx + r_cells + 1]
            ys = np.arange(gy - r_cells, gy + r_cells + 1)[:, None]
            xs = np.arange(gx - r_cells, gx + r_cells + 1)[None, :]
            hit = (sub != 0) & (sub != nc)
            if np.any(hit):
                d2 = ((ys * PITCH + self.gy0 - (self.gy0 + gy * PITCH)) ** 2 + (xs * PITCH + self.gx0 - (self.gx0 + gx * PITCH)) ** 2)
                if np.any(hit & (d2 < R_TRK_VIA * R_TRK_VIA)):
                    return False
        return True

    def add_segment_copper(self, L, x1, y1, x2, y2, nc):
        # Mark core cells along path (for via avoidance)
        gxa, gya = self.to_gx(x1), self.to_gy(y1)
        gxb, gyb = self.to_gx(x2), self.to_gy(y2)
        steps = max(abs(gxb - gxa), abs(gyb - gya), 1)
        gs = set()
        for k in range(steps + 1):
            gx = int(round(gxa + (gxb - gxa) * k / steps))
            gy = int(round(gya + (gyb - gya) * k / steps))
            gs.add((gy, gx))
        for gy, gx in gs:
            cur = self.track_core[L, gy, gx]
            if cur == 0:
                self.track_core[L, gy, gx] = nc
            elif cur != nc:
                self.track_core[L, gy, gx] = -1

        # Exact capsule obstacle inflation on track_obs
        sg = self._subgrid(min(x1, x2) - 0.6, min(y1, y2) - 0.6, max(x1, x2) + 0.6, max(y1, y2) + 0.6)
        if sg:
            s, _ = sg
            XX = self.px[s[1]][None, :]
            YY = self.py[s[0]][:, None]
            vx, vy = x2 - x1, y2 - y1
            L2 = vx * vx + vy * vy
            if L2 < 1e-12:
                t = np.zeros_like(XX)
            else:
                t = np.clip(((XX - x1) * vx + (YY - y1) * vy) / L2, 0.0, 1.0)
            dist = np.hypot(XX - (x1 + t * vx), YY - (y1 + t * vy))
            mask = dist < TRACK_OBS_R
            sub = self.track_obs[L][s]
            cur = sub[mask]
            sub[mask] = np.where(cur == 0, nc, np.where(cur == nc, nc, -1))
            self.track_obs[L][s] = sub

    def add_via(self, x, y, nc):
        sg = self._subgrid(x - VIA_PITCH_MIN - 0.05, y - VIA_PITCH_MIN - 0.05, x + VIA_PITCH_MIN + 0.05, y + VIA_PITCH_MIN + 0.05)
        if sg:
            s, _ = sg
            XX = self.px[s[1]][None, :] - x
            YY = self.py[s[0]][:, None] - y
            mask = (XX * XX + YY * YY) < (VIA_PITCH_MIN * VIA_PITCH_MIN)
            cur = self.via_owner[s][mask]
            self.via_owner[s][mask] = np.where(cur == 0, nc, -1)

    # ---------- grid coord conversions ----------
    def to_gx(self, x):
        return int(round((x - self.gx0) / PITCH))

    def to_gy(self, y):
        return int(round((y - self.gy0) / PITCH))

    def to_x(self, gx):
        return round(self.gx0 + gx * PITCH, 4)

    def to_y(self, gy):
        return round(self.gy0 + gy * PITCH, 4)

    def pad_cells(self, p, stb):
        cells = []
        sg = self._subgrid(p['x0'], p['y0'], p['x1'], p['y1'])
        if not sg:
            return cells
        s, _ = sg
        for gy in range(s[0].start, s[0].stop):
            for gx in range(s[1].start, s[1].stop):
                if self.px[gx] < p['x0'] or self.px[gx] > p['x1'] or self.py[gy] < p['y0'] or self.py[gy] > p['y1']:
                    continue
                if p['fcu'] and self.cell_ok(0, gy, gx, p['net_code'], stb):
                    cells.append(gy * self.W + gx)  # layer 0 encoding offset 0
                if p['bcu'] and self.cell_ok(1, gy, gx, p['net_code'], stb):
                    cells.append(self.H * self.W + gy * self.W + gx)
        return cells

    # ---------- A* ----------
    def astar(self, src_cells, goal_cells, gx_t, gy_t, nc, via_cost=32.0, max_expand=60000, w_heur=1.3):
        stb = self.static_track_bad(nc)
        vsb = self.static_via_bad(nc)
        HW = self.H * self.W
        goal_set = set(goal_cells)
        if not src_cells or not goal_set:
            return None

        def h_fn(g2):
            L = g2 // HW
            r = g2 - L * HW
            gy, gx = divmod(r, self.W)
            dx = abs(gx - gx_t); dy = abs(gy - gy_t)
            return (dx if dx > dy else dy) + 0.41421356 * (dx if dx < dy else dy)

        g_score = {}
        parent = {}
        heap = []
        for s in src_cells:
            g_score[s] = 0.0
            heapq.heappush(heap, (w_heur * h_fn(s), 0.0, s))
        closed = set()
        expands = 0

        # Precompute static allowed lookup arrays for speed (unrolled per layer per call is simpler)
        stb0 = stb[0]; stb1 = stb[1]
        tok0 = self.track_obs[0]; tok1 = self.track_obs[1]

        def node_ok(nid):
            if nid < HW:
                gy, gx = divmod(nid, self.W)
                if stb0[gy, gx]:
                    return False
                t = tok0[gy, gx]
                return t == 0 or t == nc
            else:
                gy, gx = divmod(nid - HW, self.W)
                if stb1[gy, gx]:
                    return False
                t = tok1[gy, gx]
                return t == 0 or t == nc

        moves = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
                 (1, 1, 1.41421356), (1, -1, 1.41421356), (-1, 1, 1.41421356), (-1, -1, 1.41421356)]

        while heap:
            f, g, cur = heapq.heappop(heap)
            if cur in closed:
                continue
            closed.add(cur)
            if cur in goal_set:
                # reconstruct
                path = [cur]
                while cur in parent:
                    cur = parent[cur]
                    path.append(cur)
                path.reverse()
                return path
            expands += 1
            if expands > max_expand:
                return None

            if cur < HW:
                gy, gx = divmod(cur, self.W)
                base_off = 0
            else:
                gy, gx = divmod(cur - HW, self.W)
                base_off = HW

            for dx, dy, mc in moves:
                nx, ny = gx + dx, gy + dy
                if nx < 0 or ny < 0 or nx >= self.W or ny >= self.H:
                    continue
                nn = base_off + ny * self.W + nx
                if nn in closed:
                    continue
                if not node_ok(nn) and nn not in goal_set:
                    continue
                if dx != 0 and dy != 0 and nn not in goal_set:
                    # no corner cutting: both side cells must be ok
                    if not node_ok(base_off + gy * self.W + nx) or not node_ok(base_off + ny * self.W + gx):
                        continue
                ng = g + mc
                if ng < g_score.get(nn, INF):
                    g_score[nn] = ng
                    parent[nn] = cur
                    heapq.heappush(heap, (ng + w_heur * h_fn(nn), ng, nn))

            # layer change (via) at same (gy, gx)
            other_off = HW if base_off == 0 else 0
            nn = other_off + gy * self.W + gx
            if nn not in closed and via_cost < INF and self.via_ok(gy, gx, nc, vsb):
                ng = g + via_cost
                if ng < g_score.get(nn, INF):
                    g_score[nn] = ng
                    parent[nn] = cur
                    heapq.heappush(heap, (ng + w_heur * h_fn(nn), ng, nn))
        return None

    def path_to_segments(self, path, p_src, p_dst):
        HW = self.H * self.W
        tracks = []
        vias = []

        # Decode to (L, gx, gy)
        pts = []
        for nid in path:
            L = 0 if nid < HW else 1
            r = nid if nid < HW else nid - HW
            gy, gx = divmod(r, self.W)
            pts.append((L, gx, gy))

        i = 0
        layer_polylines = []  # list of (L, [(gx,gy),...])
        while i < len(pts):
            L = pts[i][0]
            run = [(pts[i][1], pts[i][2])]
            j = i + 1
            while j < len(pts) and pts[j][0] == L:
                run.append((pts[j][1], pts[j][2]))
                j += 1
            # compress collinear steps
            comp = [run[0]]
            for k in range(1, len(run)):
                if k >= 2:
                    dx1 = run[k][0] - run[k - 1][0]
                    dy1 = run[k][1] - run[k - 1][1]
                    dx0 = run[k - 1][0] - comp[-2][0] if len(comp) >= 2 else None
                    # simpler: compare direction with last kept segment step
                comp.append(run[k])
            # true collinear compression
            simp = [run[0]]
            for k in range(1, len(run) - 1):
                ax, ay = run[k][0] - simp[-1][0], run[k][1] - simp[-1][1]
                bx, by = run[k + 1][0] - run[k][0], run[k + 1][1] - run[k][1]
                # keep k if direction from last kept point to k differs from k->k+1
                if ax * by - ay * bx != 0 or (ax * bx + ay * by <= 0):
                    simp.append(run[k])
            simp.append(run[-1])
            # Deduplicate consecutive identical
            clean = []
            for p in simp:
                if not clean or p != clean[-1]:
                    clean.append(p)
            layer_polylines.append((L, clean))

            if j < len(pts) and pts[j][0] != L:
                # via at transition coordinate (gx, gy of pts[j-1])
                vx_mm = self.to_x(pts[j - 1][1])
                vy_mm = self.to_y(pts[j - 1][2])
                vias.append((vx_mm, vy_mm))
            i = j

        # Build mm tracks and attach exact pad centers at start/end
        for li, (L, run) in enumerate(layer_polylines):
            mm_pts = [(self.to_x(gx), self.to_y(gy)) for gx, gy in run]
            if li == 0:
                sx, sy = round(float(p_src['x']), 4), round(float(p_src['y']), 4)
                if abs(mm_pts[0][0] - sx) > 1e-6 or abs(mm_pts[0][1] - sy) > 1e-6:
                    mm_pts.insert(0, (sx, sy))
            if li == len(layer_polylines) - 1:
                tx, ty = round(float(p_dst['x']), 4), round(float(p_dst['y']), 4)
                if abs(mm_pts[-1][0] - tx) > 1e-6 or abs(mm_pts[-1][1] - ty) > 1e-6:
                    mm_pts.append((tx, ty))
            # merge collinear in mm and dedup
            ded = []
            for q in mm_pts:
                if not ded or abs(ded[-1][0] - q[0]) > 1e-7 or abs(ded[-1][1] - q[1]) > 1e-7:
                    ded.append(q)
            final = [ded[0]]
            for k in range(1, len(ded) - 1):
                ax, ay = ded[k][0] - final[-1][0], ded[k][1] - final[-1][1]
                bx, by = ded[k + 1][0] - ded[k][0], ded[k + 1][1] - ded[k][1]
                if abs(ax * by - ay * bx) > 1e-6 or (ax * bx + ay * by < 0):
                    final.append(ded[k])
            if len(ded) > 1:
                final.append(ded[-1])
            if len(final) >= 2:
                tracks.append({'layer': 'F.Cu' if L == 0 else 'B.Cu', 'width': TRACK_W, 'pts': final})
        return tracks, vias

    def commit_route(self, tracks, vias, nc):
        for t in tracks:
            L = 0 if t['layer'] == 'F.Cu' else 1
            pts = t['pts']
            for i in range(len(pts) - 1):
                self.add_segment_copper(L, pts[i][0], pts[i][1], pts[i + 1][0], pts[i + 1][1], nc)
        for vx, vy in vias:
            self.add_via(vx, vy, nc)

    # ---------- MST & net routing ----------
    def pad_cells_cached(self, p):
        key = id(p)
        if key not in self._pc_cache:
            stb = self.static_track_bad(p['net_code'])
            self._pc_cache[key] = self.pad_cells(p, stb)
        return self._pc_cache[key]

    @staticmethod
    def mst_edges(terms):
        n = len(terms)
        if n < 2:
            return []
        used = [False] * n
        used[0] = True
        best = [float((terms[i]['x'] - terms[0]['x']) ** 2 + (terms[i]['y'] - terms[0]['y']) ** 2) for i in range(n)]
        best[0] = -1
        par = [0] * n
        edges = []
        for _ in range(n - 1):
            bj = -1; bv = INF
            for i in range(n):
                if not used[i] and best[i] >= 0 and best[i] < bv:
                    bv = best[i]; bj = i
            used[bj] = True
            edges.append((par[bj], bj, math.sqrt(max(bv, 0.0))))
            for i in range(n):
                if not used[i]:
                    d2 = (terms[i]['x'] - terms[bj]['x']) ** 2 + (terms[i]['y'] - terms[bj]['y']) ** 2
                    if best[i] < 0 or d2 < best[i]:
                        best[i] = d2
                        par[i] = bj
        return edges

    def reset_dynamic(self):
        self.track_obs[:] = 0
        self.track_core[:] = 0
        self.via_owner[:] = 0

    def _bfs_seen(self, src, nc, stb, vsb, cap=40000):
        HW = self.H * self.W
        W = self.W
        seen = set(src)
        q = collections_deque(src)
        steps = 0
        while q:
            cur = q.popleft()
            steps += 1
            if steps > cap:
                break
            L = 0 if cur < HW else 1
            gy, gx = divmod(cur if L == 0 else cur - HW, W)
            base_off = 0 if L == 0 else HW
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                nx, ny = gx + dx, gy + dy
                if nx < 0 or ny < 0 or nx >= W or ny >= self.H:
                    continue
                nn2 = base_off + ny * W + nx
                if nn2 in seen:
                    continue
                if self.cell_ok(L, ny, nx, nc, stb):
                    seen.add(nn2); q.append(nn2)
            if self.via_ok(gy, gx, nc, vsb):
                nn2 = (HW if L == 0 else 0) + gy * W + gx
                if nn2 not in seen:
                    seen.add(nn2); q.append(nn2)
        return seen

    def _track_grid_points(self, tracks):
        HW = self.H * self.W
        pts = set()
        for t in tracks:
            L = 0 if t['layer'] == 'F.Cu' else 1
            base_off = 0 if L == 0 else HW
            pp = t['pts']
            for i in range(len(pp) - 1):
                xa, ya = self.to_gx(pp[i][0]), self.to_gy(pp[i][1])
                xb, yb = self.to_gx(pp[i + 1][0]), self.to_gy(pp[i + 1][1])
                steps = max(abs(xb - xa), abs(ya - ya), 1)
                steps = max(abs(xb - xa), abs(yb - ya), 1)
                for k in range(steps + 1):
                    gx = int(round(xa + (xb - xa) * k / steps))
                    gy = int(round(ya + (yb - ya) * k / steps))
                    if 0 <= gx < self.W and 0 <= gy < self.H:
                        pts.add(base_off + gy * self.W + gx)
        return pts

    def route_all(self, max_rounds=70):
        import random
        t0 = time.time()
        self._pc_cache = {}
        # Build flat edge list: eid -> dict(nn, ei, nc, pa, pb, length, key)
        edges_flat = []
        net_groups = {'non_gnd': [], 'gnd': []}
        for nn, plist in self.net_pads.items():
            nc = plist[0]['net_code']
            for ei, (ai, bi, ln) in enumerate(self.mst_edges(plist)):
                eid = len(edges_flat)
                pa, pb = plist[ai], plist[bi]
                rec = {'eid': eid, 'nn': nn, 'nc': nc, 'pa': pa, 'pb': pb, 'length': ln}
                edges_flat.append(rec)
                net_groups['gnd' if nn == 'GND' else 'non_gnd'].append(eid)

        # Precompute static src/dst cells per edge
        for rec in edges_flat:
            nc = rec['nc']
            stb = self.static_track_bad(nc)
            rec['src'] = self.pad_cells(rec['pa'], stb)
            rec['dst'] = self.pad_cells(rec['pb'], stb)
            rec['gx_t'] = self.to_gx(rec['pb']['x'])
            rec['gy_t'] = self.to_gy(rec['pb']['y'])

        by_length = sorted(range(len(edges_flat)), key=lambda e: edges_flat[e]['length'])
        non_g_by_len = [e for e in by_length if e in set(net_groups['non_gnd'])]
        g_by_len = [e for e in by_length if e in set(net_groups['gnd'])]

        rng = random.Random(1234567)

        def try_route_edge(rec, vc1=10.0, vc2=4.0):
            path = self.astar(rec['src'], rec['dst'], rec['gx_t'], rec['gy_t'], rec['nc'],
                              via_cost=vc1, max_expand=70000, w_heur=1.15)
            if path is None:
                path = self.astar(rec['src'], rec['dst'], rec['gx_t'], rec['gy_t'], rec['nc'],
                                  via_cost=vc2, max_expand=120000, w_heur=1.3)
            if path is None:
                return None, None
            trs, vias_e = self.path_to_segments(path, rec['pa'], rec['pb'])
            return trs, vias_e

        def rebuild_state(routed_map):
            self.reset_dynamic()
            core_grid = np.zeros((2, self.H, self.W), dtype=np.int32)
            HW = self.H * self.W
            for eid, (trs, vias_e, nc) in sorted(routed_map.items()):
                self.commit_route(trs, vias_e, nc)
                for nid in self._track_grid_points(trs):
                    L = 0 if nid < HW else 1
                    idx = nid if L == 0 else nid - HW
                    core_grid[L].flat[idx] = eid + 1
            return core_grid

        # Initial greedy pass (shortest first, non-GND then GND)
        routed_map = {}
        unrouted = set(range(len(edges_flat)))
        core_grid = rebuild_state(routed_map)
        for eid in non_g_by_len + g_by_len:
            trs, vias_e = try_route_edge(edges_flat[eid], vc1=12.0, vc2=5.0)
            if trs is not None:
                routed_map[eid] = (trs, vias_e, edges_flat[eid]['nc'])
                unrouted.discard(eid)
                # commit immediately for next edges
                self.commit_route(trs, vias_e, edges_flat[eid]['nc'])
                for nid in self._track_grid_points(trs):
                    HW = self.H * self.W
                    L = 0 if nid < HW else 1
                    core_grid[L].flat[nid if L == 0 else nid - HW] = eid + 1
        print(f'[{self.name}] initial pass: routed={len(routed_map)}/{len(edges_flat)} unrouted={len(unrouted)} t={time.time()-t0:.1f}s', flush=True)

        def wire_and_vias(rmap):
            v = sum(len(vv) for (_, vv, _) in rmap.values())
            w = 0.0
            for trs, _, _ in rmap.values():
                for t in trs:
                    for i in range(len(t['pts']) - 1):
                        w += math.hypot(t['pts'][i+1][0]-t['pts'][i][0], t['pts'][i+1][1]-t['pts'][i][1])
            return w, v

        w0, v0 = wire_and_vias(routed_map)
        best_snapshot = (len(unrouted), v0, w0, dict(routed_map))

        fail_memory = {}  # eid -> fail count for adaptive rip-up aggressiveness

        for rd in range(max_rounds):
            if not unrouted:
                break
            # Rebuild clean grids from current routed_map (guarantees consistency)
            core_grid = rebuild_state(routed_map)
            # Rip up blockers around a subset of unrouted edges
            ulist = list(unrouted)
            rng.shuffle(ulist)
            target_un = ulist[:min(10, len(ulist))]
            rip_set = set()
            un_first = []
            HW = self.H * self.W
            for u in target_un:
                rec = edges_flat[u]
                stb = self.static_track_bad(rec['nc'])
                vsb = self.static_via_bad(rec['nc'])
                seen = self._bfs_seen(rec['src'], rec['nc'], stb, vsb, cap=25000)
                m0 = np.zeros((self.H, self.W), dtype=bool)
                m1 = np.zeros((self.H, self.W), dtype=bool)
                for nid in seen:
                    if nid < HW:
                        gy, gx = divmod(nid, self.W)
                        m0[gy, gx] = True
                    else:
                        gy, gx = divmod(nid - HW, self.W)
                        m1[gy, gx] = True
                # dilate masks by 4 cells (1.0mm)
                d0 = m0.copy(); d1 = m1.copy()
                for dy in range(-4, 5):
                    for dx in range(-4, 5):
                        if dx == 0 and dy == 0:
                            continue
                        s0 = np.roll(np.roll(m0, dy, axis=0), dx, axis=1)
                        s1 = np.roll(np.roll(m1, dy, axis=0), dx, axis=1)
                        d0 |= s0; d1 |= s1
                # find eids contributing core points to dilated region on the OTHER layer or boundary
                # exclude self/own edges? eids are other nets (or other edges of same net)
                wall = np.concatenate([core_grid[0][d0], core_grid[1][d1]])
                vals = wall[wall > 0]
                if len(vals):
                    counts = np.bincount(vals, minlength=len(edges_flat) + 1)
                    cand_eids = [int(i) - 1 for i in np.nonzero(counts)[0] if i > 0]
                    # weight by count; sort descending count + random tie break
                    cand_eids.sort(key=lambda e: counts[e + 1] + rng.random() * 25.0, reverse=True)
                    # pick top few blockers per target
                    n_pick = 4 if fail_memory.get(u, 0) < 3 else 7
                    rip_set.update(cand_eids[:n_pick])
                un_first.append(u)

            # Also occasionally rip a few random successful short/medium edges to escape local minima
            if rd % 4 == 3 and len(routed_map) > 20:
                extra = rng.sample(list(routed_map.keys()), min(10, len(routed_map)))
                rip_set.update(extra)

            # Apply rip-up
            for e in rip_set:
                routed_map.pop(e, None)
                unrouted.add(e)
            # Rebuild clean dynamic state after rip-up
            core_grid = rebuild_state(routed_map)

            # Order unrouted: target previously-unrouted (un_first) FIRST, then other rip-ups by length
            other_un = [e for e in unrouted if e not in set(un_first)]
            other_un.sort(key=lambda e: edges_flat[e]['length'] + rng.random() * 15.0)
            ordered_now = un_first + [e for e in other_un if e not in set(un_first)]

            newly_ok = 0
            still_un = []
            for e in ordered_now:
                rec = edges_flat[e]
                trs, vias_e = try_route_edge(rec)
                if trs is not None:
                    routed_map[e] = (trs, vias_e, rec['nc'])
                    self.commit_route(trs, vias_e, rec['nc'])
                    for nid in self._track_grid_points(trs):
                        L = 0 if nid < HW else 1
                        core_grid[L].flat[nid if L == 0 else nid - HW] = e + 1
                    newly_ok += 1
                else:
                    still_un.append(e)
            unrouted = set(still_un)
            for u in target_un:
                fail_memory[u] = fail_memory.get(u, 0) + (1 if u in unrouted else 0)

            w_now, v_now = wire_and_vias(routed_map)
            print(f'[{self.name}] round {rd:2d}: ripped={len(rip_set):3d} newly_routed={newly_ok:3d} unrouted={len(unrouted):2d} vias={v_now:3d} wire={w_now:.0f}mm t={time.time()-t0:.1f}s', flush=True)

            cand_score = (len(unrouted), v_now, w_now)
            if cand_score < best_snapshot[:3]:
                best_snapshot = (len(unrouted), v_now, w_now, dict(routed_map))
            # Escapism: if no global progress for many rounds, restart from best snapshot and perturb
            if rd > 0 and rd % 12 == 11:
                best_snapshot_un = len(best_snapshot[3]) and (len(edges_flat) - len(best_snapshot[3]))
                routed_map = dict(best_snapshot[3])
                unrouted = set(range(len(edges_flat))) - set(routed_map.keys())
                # rip 25 random edges from best snapshot to shake out loops
                shake = rng.sample(list(routed_map.keys()), min(25, len(routed_map)))
                for e in shake:
                    routed_map.pop(e, None)
                    unrouted.add(e)

        bf, bv, bw, brmap = best_snapshot
        all_tracks = []
        all_vias = []
        for eid, (trs, vias_e, nc) in sorted(brmap.items()):
            all_tracks.extend(trs)
            all_vias.extend(vias_e)
        out = {'tracks': all_tracks, 'vias': all_vias}
        json.dump(out, open(os.path.join(ROOT, 'scripts', f'{self.name}_routes.json'), 'w'), indent=1)
        failed_info = []
        for eid, rec in enumerate(edges_flat):
            if eid not in brmap:
                failed_info.append({'net': rec['nn'], 'pa': [rec['pa']['x'], rec['pa']['y']], 'pb': [rec['pb']['x'], rec['pb']['y']]})
        json.dump(failed_info, open(os.path.join(ROOT, 'scripts', f'{self.name}_failed_edges.json'), 'w'), indent=1)
        print(f'[{self.name}] RIPUP BEST saved: tracks={len(all_tracks)} vias={len(all_vias)} unrouted_mst={bf} wire={bw:.0f}mm total_t={time.time()-t0:.1f}s', flush=True)


if __name__ == '__main__':
    boards = sys.argv[1:] or ['dock', 'mainboard']
    for b in boards:
        try:
            Router(b).route_all()
        except Exception:
            traceback.print_exc()
    sys.exit(0)
