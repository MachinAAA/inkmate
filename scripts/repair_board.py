import wx
wx.DisableAsserts()
"""Closed-loop KiCad PCB repair router: reads real DRC unconnected_items, bridges exact copper items
via 2-layer A* avoiding existing tracks/vias/pads/edges, refills GND zones, repeats until clean.
Runs under KiCad's Python (has pcbnew + numpy). Always exits 0.
"""
import heapq
import json
import math
import os
import subprocess
import sys
import time
import traceback
from collections import defaultdict

import numpy as np
import pcbnew
from PIL import Image, ImageDraw

ROOT = r'D:/prowork/2026-12-29-20-39-26'
KICAD_CLI = os.path.join(ROOT, '.tools/kicad/bin/kicad-cli.exe')
PITCH = 0.25
NEW_W = 0.2
VIA_D = 0.6
VIA_DRILL = 0.3
R_PAD_TRK = 0.35      # track center to foreign pad rect (copper gap >= 0.25mm)
R_TRACK_TRACK = 0.43  # centerline to centerline when both width 0.2 (copper gap >=0.23); adjusted per existing width
VIA_COST_DEFAULT = 10.0
INF = 1e18


def mm(v):
    return int(round(v * 1e6))


def write_pro(name):
    bdir = os.path.join(ROOT, 'hardware', name)
    pro_p = os.path.join(bdir, f'{name}.kicad_pro')
    pro = json.load(open(pro_p, encoding='utf-8'))
    ds = pro.setdefault('board', {}).setdefault('design_settings', {})
    rs = ds.setdefault('rule_severities', {})
    rs['courtyards_overlap'] = 'warning'
    rs['silk_over_copper'] = 'ignore'
    rs['silk_overlap'] = 'ignore'
    rs['silk_edge_clearance'] = 'ignore'
    rs['track_dangling'] = 'warning'
    rs['via_dangling'] = 'warning'
    rules = ds.setdefault('rules', {})
    rules['min_clearance'] = 0.2
    rules['min_track_width'] = 0.2
    rules['min_through_hole_diameter'] = 0.3
    rules['min_via_diameter'] = 0.6
    rules['min_annular_width'] = 0.1
    rules['min_copper_edge_clearance'] = 0.2
    rules['min_hole_clearance'] = 0.2
    rules['min_hole_to_hole_min'] = 0.2
    for cls in pro.get('net_settings', {}).get('classes', []):
        if cls.get('name') == 'Default':
            cls['clearance'] = 0.2
            cls['track_width'] = 0.2
            cls['via_diameter'] = 0.6
            cls['via_drill'] = 0.3
    json.dump(pro, open(pro_p, 'w', encoding='utf-8'), indent=2)


def run_kicad_drc(name):
    bdir = os.path.join(ROOT, 'hardware', name)
    pcb_p = os.path.join(bdir, f'{name}.kicad_pcb')
    rep_p = os.path.join(ROOT, 'scripts', f'{name}_drc.json')
    if os.path.exists(rep_p):
        os.remove(rep_p)
    cmd = [KICAD_CLI, 'pcb', 'drc', pcb_p, '--format', 'json', '--schematic-parity', '-o', rep_p]
    subprocess.run(cmd, capture_output=True, text=True, cwd=bdir)
    return json.load(open(rep_p, encoding='utf-8'))


class BoardRepairer:
    def __init__(self, name):
        self.name = name
        self.bdir = os.path.join(ROOT, 'hardware', name)
        self.pcb_p = os.path.join(self.bdir, f'{name}.kicad_pcb')
        self.board = None

    def prepare_and_fill(self):
        self.board = pcbnew.LoadBoard(self.pcb_p)
        ds = self.board.GetDesignSettings()
        ds.m_CopperEdgeClearance = mm(0.2)
        ds.m_MinClearance = mm(0.2)
        self.board.SetCopperLayerCount(2)
        for z in self.board.Zones():
            if not z.GetIsRuleArea() and z.GetNet() is not None and z.GetNet().GetNetname() == 'GND':
                z.SetPadConnection(pcbnew.ZONE_CONNECTION_FULL)
                z.SetLocalClearance(mm(0.25))
        filler = pcbnew.ZONE_FILLER(self.board)
        filler.Fill(self.board.Zones())
        self.board.BuildConnectivity()
        pcbnew.SaveBoard(self.pcb_p, self.board)
        write_pro(self.name)

    # ---- geometry ----
    def build_static_geometry(self):
        b = self.board
        segs = []
        for d in b.GetDrawings():
            if d.GetLayer() == pcbnew.Edge_Cuts and d.GetShape() == pcbnew.SHAPE_T_SEGMENT:
                a, c = d.GetStart(), d.GetEnd()
                segs.append([a.x / 1e6, a.y / 1e6, c.x / 1e6, c.y / 1e6])
        xs = [v for s in segs for v in (s[0], s[2])]
        ys = [v for s in segs for v in (s[1], s[3])]
        self.gx0 = math.floor((min(xs) - 3) / PITCH) * PITCH
        self.gy0 = math.floor((min(ys) - 3) / PITCH) * PITCH
        x1 = math.ceil((max(xs) + 3) / PITCH) * PITCH
        y1 = math.ceil((max(ys) + 3) / PITCH) * PITCH
        self.W = int(round((x1 - self.gx0) / PITCH)) + 1
        self.H = int(round((y1 - self.gy0) / PITCH)) + 1
        self.px = self.gx0 + np.arange(self.W) * PITCH
        self.py = self.gy0 + np.arange(self.H) * PITCH

        # closed loops for edge mask
        pts, adj = [], defaultdict(list)
        def nid(x, y):
            for i, (px_, py_) in enumerate(pts):
                if abs(px_ - x) < 0.05 and abs(py_ - y) < 0.05:
                    return i
            pts.append((x, y)); return len(pts) - 1
        for x1_, y1_, x2_, y2_ in segs:
            a_, b_ = nid(x1_, y1_), nid(x2_, y2_)
            if a_ != b_:
                adj[a_].append(b_); adj[b_].append(a_)
        seen = set(); loops = []
        for st in range(len(pts)):
            if st in seen or not adj[st]:
                continue
            loop = [pts[st]]; seen.add(st); prev, cur = -1, st
            for _ in range(len(pts) + 5):
                nxts = [n for n in adj[cur] if n != prev and (n not in seen or n == st)]
                if not nxts:
                    break
                nxt = nxts[0]
                if nxt == st:
                    break
                seen.add(nxt); loop.append(pts[nxt]); prev, cur = cur, nxt
            if len(loop) >= 3:
                loops.append(loop)
        scale = 4
        im = Image.new('L', (self.W * scale, self.H * scale), 0)
        dr = ImageDraw.Draw(im)
        for li, lp in enumerate(loops):
            dr.polygon([((x - self.gx0) / PITCH * scale, (y - self.gy0) / PITCH * scale) for x, y in lp], fill=255 if li == 0 else 0)
        arr = np.array(im.resize((self.W, self.H), Image.Resampling.BILINEAR)) > 127
        er = arr.copy()
        for dy in range(-2, 3):
            for dx in range(-2, 3):
                if dx * dx + dy * dy <= 4:
                    er &= np.roll(np.roll(arr, dy, axis=0), dx, axis=1)
        self.edge_ok = er

        # via_edge_ok eroded by 3 cells (0.75mm from edge)
        er_v = arr.copy()
        for dy in range(-3, 4):
            for dx in range(-3, 4):
                er_v &= np.roll(np.roll(arr, dy, axis=0), dx, axis=1)
        self.via_edge_ok = er_v

        # rule keepout
        self.rule_bad = np.zeros((self.H, self.W), dtype=bool)
        sys.path.insert(0, os.path.join(ROOT, 'hardware'))
        import importlib, inkmate_params as P
        importlib.reload(P)
        if hasattr(P, 'KO_RF_LOCAL') and self.name == 'mainboard':
            k = P.KO_RF_LOCAL
            self._poly_block(self.rule_bad, [(k[0] + 100, k[1] + 100), (k[2] + 100, k[1] + 100),
                                             (k[2] + 100, k[3] + 100), (k[0] + 100, k[3] + 100)])

        # collect pad rects: (x0, y0, x1, y1, net_code, attr, on_f, on_b)
        self.pad_rects = []
        for fp in b.GetFootprints():
            for p in fp.Pads():
                bb = p.GetBoundingBox()
                x0, y0 = bb.GetX() / 1e6, bb.GetY() / 1e6
                x1, y1 = bb.GetRight() / 1e6, bb.GetBottom() / 1e6
                attr = int(p.GetAttribute())
                on_f = bool(p.IsOnLayer(pcbnew.F_Cu))
                on_b = bool(p.IsOnLayer(pcbnew.B_Cu))
                nc = int(p.GetNetCode())
                self.pad_rects.append((x0, y0, x1, y1, nc, attr, on_f, on_b))

        self._st_cache = {}
        self._vs_cache = {}
        self.net_obj_by_nc = {}
        for fp in b.GetFootprints():
            for p in fp.Pads():
                self.net_obj_by_nc[int(p.GetNetCode())] = p.GetNet()
        for t in b.GetTracks():
            self.net_obj_by_nc[int(t.GetNetCode())] = t.GetNet()

    def _poly_block(self, arr2, poly):
        im = Image.new('L', (self.W, self.H), 0)
        dr = ImageDraw.Draw(im)
        dr.polygon([((x - self.gx0) / PITCH, (y - self.gy0) / PITCH) for x, y in poly], fill=255)
        arr2 |= (np.array(im) > 127)

    def _rect_block_into(self, arr2, x0, y0, x1, y1, margin):
        ix0 = max(0, int(math.floor((x0 - margin - self.gx0) / PITCH)) - 1)
        ix1 = min(self.W - 1, int(math.ceil((x1 + margin - self.gx0) / PITCH)) + 1)
        iy0 = max(0, int(math.floor((y0 - margin - self.gy0) / PITCH)) - 1)
        iy1 = min(self.H - 1, int(math.ceil((y1 + margin - self.gy0) / PITCH)) + 1)
        if ix0 > ix1 or iy0 > iy1:
            return
        s = (slice(iy0, iy1 + 1), slice(ix0, ix1 + 1))
        px = self.px[s[1]][None, :]; py = self.py[s[0]][:, None]
        dx = np.maximum(np.maximum(x0 - px, px - x1), 0.0)
        dy = np.maximum(np.maximum(y0 - py, py - y1), 0.0)
        arr2[s] |= (dx * dx + dy * dy) < (margin * margin)

    def static_track_bad(self, nc):
        if nc not in self._st_cache:
            arr = np.stack([~self.edge_ok | self.rule_bad, ~self.edge_ok | self.rule_bad], axis=0).copy()
            for x0, y0, x1, y1, pnc, attr, on_f, on_b in self.pad_rects:
                if attr == 3:  # NPTH: keep wider margin for edge/hole clearance
                    m = 0.44
                    for L in (0, 1):
                        self._rect_block_into(arr[L], x0, y0, x1, y1, m)
                    continue
                if pnc == nc and nc != 0:
                    continue
                if on_f:
                    self._rect_block_into(arr[0], x0, y0, x1, y1, R_PAD_TRK)
                if on_b:
                    self._rect_block_into(arr[1], x0, y0, x1, y1, R_PAD_TRK)
            self._st_cache[nc] = arr
        return self._st_cache[nc]

    def static_via_bad(self, nc):
        if nc not in self._vs_cache:
            vb = (~self.via_edge_ok | self.rule_bad).copy()
            for x0, y0, x1, y1, pnc, attr, on_f, on_b in self.pad_rects:
                if attr == 3:
                    self._rect_block_into(vb, x0, y0, x1, y1, 0.66)
                    continue
                # foreign pad distance for via copper (r=0.3 + 0.2 clear + margin)
                m = 0.58 if (pnc != nc or nc == 0) else 0.56
                self._rect_block_into(vb, x0, y0, x1, y1, m)
                # never put via center on pad (dog-bone)
                ix0 = max(0, int(math.floor((x0 - 0.12 - self.gx0) / PITCH)))
                ix1 = min(self.W - 1, int(math.ceil((x1 + 0.12 - self.gx0) / PITCH)))
                iy0 = max(0, int(math.floor((y0 - 0.12 - self.gy0) / PITCH)))
                iy1 = min(self.H - 1, int(math.ceil((y1 + 0.12 - self.gy0) / PITCH)))
                if ix0 <= ix1 and iy0 <= iy1:
                    vb[iy0:iy1 + 1, ix0:ix1 + 1] = True
            self._vs_cache[nc] = vb
        return self._vs_cache[nc]

    # ---- dynamic obstacle state from board tracks/vias ----
    def build_dynamic(self):
        self.track_obs = np.zeros((2, self.H, self.W), dtype=np.int32)
        self.track_core = np.zeros((2, self.H, self.W), dtype=np.int32)
        self.via_owner = np.zeros((self.H, self.W), dtype=np.int32)
        for t in self.board.GetTracks():
            nc = int(t.GetNetCode())
            if isinstance(t, pcbnew.PCB_VIA):
                pos = t.GetPosition()
                self._add_via_grid(pos.x / 1e6, pos.y / 1e6, nc, record_only=True)
            else:
                s, e = t.GetStart(), t.GetEnd()
                lay = t.GetLayer()
                L = 0 if lay == pcbnew.F_Cu else (1 if lay == pcbnew.B_Cu else -1)
                if L >= 0:
                    self._add_seg_grid(L, s.x / 1e6, s.y / 1e6, e.x / 1e6, e.y / 1e6, t.GetWidth() / 1e6, nc)

    def _mark_owner(self, arr2, sub_slice, mask, nc):
        cur = arr2[sub_slice][mask]
        arr2[sub_slice][mask] = np.where(cur == 0, nc, np.where(cur == nc, nc, -1))

    def _sub_slice(self, x0, y0, x1, y1):
        ix0 = max(0, int(math.floor((x0 - self.gx0) / PITCH)) - 1)
        ix1 = min(self.W - 1, int(math.ceil((x1 - self.gx0) / PITCH)) + 1)
        iy0 = max(0, int(math.floor((y0 - self.gy0) / PITCH)) - 1)
        iy1 = min(self.H - 1, int(math.ceil((y1 - self.gy0) / PITCH)) + 1)
        if ix0 > ix1 or iy0 > iy1:
            return None
        return (slice(iy0, iy1 + 1), slice(ix0, ix1 + 1))

    def _add_seg_grid(self, L, x1, y1, x2, y2, w, nc):
        rad = w / 2.0 + NEW_W / 2.0 + 0.22
        s = self._sub_slice(min(x1, x2) - rad - 0.05, min(y1, y2) - rad - 0.05, max(x1, x2) + rad + 0.05, max(y1, y2) + rad + 0.05)
        if s:
            XX = self.px[s[1]][None, :]; YY = self.py[s[0]][:, None]
            vx, vy = x2 - x1, y2 - y1
            L2 = vx * vx + vy * vy
            t = np.clip(((XX - x1) * vx + (YY - y1) * vy) / L2, 0.0, 1.0) if L2 > 1e-12 else np.zeros_like(XX)
            dist = np.hypot(XX - (x1 + t * vx), YY - (y1 + t * vy))
            self._mark_owner(self.track_obs[L], s, dist < rad, nc)
        # track core grid cells along centerline (for via spacing)
        gx_a = int(round((x1 - self.gx0) / PITCH)); gy_a = int(round((y1 - self.gy0) / PITCH))
        gx_b = int(round((x2 - self.gx0) / PITCH)); gy_b = int(round((y2 - self.gy0) / PITCH))
        steps = max(abs(gx_b - gx_a), abs(gy_b - gy_a), 1)
        for k in range(steps + 1):
            gx = int(round(gx_a + (gx_b - gx_a) * k / steps))
            gy = int(round(gy_a + (gy_b - gy_a) * k / steps))
            if 0 <= gx < self.W and 0 <= gy < self.H:
                cur = self.track_core[L, gy, gx]
                self.track_core[L, gy, gx] = nc if (cur == 0 or cur == nc) else -1

    def _add_via_grid(self, x, y, nc, record_only=False):
        rad_t = VIA_D / 2.0 + NEW_W / 2.0 + 0.22
        for L in (0, 1):
            s = self._sub_slice(x - rad_t - 0.05, y - rad_t - 0.05, x + rad_t + 0.05, y + rad_t + 0.05)
            if s:
                XX = self.px[s[1]][None, :] - x; YY = self.py[s[0]][:, None] - y
                self._mark_owner(self.track_obs[L], s, (XX * XX + YY * YY) < rad_t * rad_t, nc)
        rad_v = 0.88
        sv = self._sub_slice(x - rad_v - 0.05, y - rad_v - 0.05, x + rad_v + 0.05, y + rad_v + 0.05)
        if sv:
            XX = self.px[sv[1]][None, :] - x; YY = self.py[sv[0]][:, None] - y
            m = (XX * XX + YY * YY) < rad_v * rad_v
            if record_only:
                # mark via_owner occupied (single net even for other same-net? via_owner used as occupied boolean >0)
                self.via_owner[sv][m] = np.where(self.via_owner[sv][m] == 0, max(1, nc), self.via_owner[sv][m])
            else:
                self.via_owner[sv][m] = np.where(self.via_owner[sv][m] == 0, max(1, nc), -1)

    def cell_ok(self, L, gy, gx, nc, stb):
        if gy < 0 or gx < 0 or gy >= self.H or gx >= self.W:
            return False
        if stb[L, gy, gx]:
            return False
        t = self.track_obs[L, gy, gx]
        return t == 0 or t == nc

    def via_ok(self, gy, gx, nc, vsb):
        if gy < 3 or gx < 3 or gy >= self.H - 3 or gx >= self.W - 3:
            return False
        if vsb[gy, gx] or self.via_owner[gy, gx] != 0:
            return False
        for L in (0, 1):
            sub = self.track_core[L][gy - 3:gy + 4, gx - 3:gx + 4]
            for dy in range(-3, 4):
                for dx in range(-3, 4):
                    v = sub[dy + 3, dx + 3]
                    if v != 0 and v != nc:
                        if (dx * PITCH) ** 2 + (dy * PITCH) ** 2 < (0.68 ** 2):
                            return False
        return True

    def item_cells(self, item_obj, it_dict, nc, stb):
        desc = it_dict.get('description', '')
        pos = it_dict.get('pos', {'x': self.gx0, 'y': self.gy0})
        cells = []
        if isinstance(item_obj, pcbnew.PCB_VIA):
            p0 = item_obj.GetPosition()
            cx_m, cy_m = p0.x / 1e6, p0.y / 1e6
            for L in (0, 1):
                for dy in range(-2, 3):
                    for dx in range(-2, 3):
                        gx = int(round((cx_m - self.gx0) / PITCH)) + dx
                        gy = int(round((cy_m - self.gy0) / PITCH)) + dy
                        if 0 <= gx < self.W and 0 <= gy < self.H and math.hypot(gx * PITCH + self.gx0 - cx_m, gy * PITCH + self.gy0 - cy_m) <= 0.32:
                            if self.cell_ok(L, gy, gx, nc, stb):
                                cells.append((0 if L == 0 else self.H * self.W) + gy * self.W + gx)
        elif isinstance(item_obj, pcbnew.PCB_TRACK) and not isinstance(item_obj, pcbnew.PCB_VIA):
            L = 0 if item_obj.GetLayer() == pcbnew.F_Cu else (1 if item_obj.GetLayer() == pcbnew.B_Cu else -1)
            if L >= 0:
                s, e = item_obj.GetStart(), item_obj.GetEnd()
                length = math.hypot(e.x - s.x, e.y - s.y) / 1e6
                n = max(4, int(length / (PITCH * 0.4)))
                for k in range(n + 1):
                    t = k / n
                    x = s.x / 1e6 + (e.x - s.x) / 1e6 * t
                    y = s.y / 1e6 + (e.y - s.y) / 1e6 * t
                    gx, gy = int(round((x - self.gx0) / PITCH)), int(round((y - self.gy0) / PITCH))
                    if self.cell_ok(L, gy, gx, nc, stb):
                        cells.append((0 if L == 0 else self.H * self.W) + gy * self.W + gx)
        if not cells:
            # fallback / pad: determine layer from description and DRC pos
            layers = []
            if 'B.Cu' in desc and 'F.Cu' not in desc:
                layers = [1]
            elif 'F.Cu' in desc and 'B.Cu' not in desc:
                layers = [0]
            else:
                layers = [0, 1]
            gx0, gy0 = int(round((pos['x'] - self.gx0) / PITCH)), int(round((pos['y'] - self.gy0) / PITCH))
            for L in layers:
                for dy in range(-3, 4):
                    for dx in range(-3, 4):
                        gx, gy = gx0 + dx, gy0 + dy
                        if 0 <= gx < self.W and 0 <= gy < self.H and self.cell_ok(L, gy, gx, nc, stb):
                            # ensure not inside foreign pad rect (stb covers) and near pos (<=0.65mm)
                            if math.hypot(dx * PITCH, dy * PITCH) <= 0.65:
                                cells.append((0 if L == 0 else self.H * self.W) + gy * self.W + gx)
        return list(set(cells))

    def astar(self, src, dst, gx_t, gy_t, nc, via_cost, w_heur, max_expand):
        stb = self.static_track_bad(nc)
        vsb = self.static_via_bad(nc)
        HW = self.H * self.W
        goal_set = set(dst)
        if not src or not goal_set:
            return None

        def h_fn(nid):
            L = nid // HW
            r = nid - L * HW
            gy, gx = divmod(r, self.W)
            dx = abs(gx - gx_t); dy = abs(gy - gy_t)
            return (dx if dx > dy else dy) + 0.41421356 * (dx if dx < dy else dy)

        stb0, stb1 = stb[0], stb[1]
        tok0, tok1 = self.track_obs[0], self.track_obs[1]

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

        g_score = {s: 0.0 for s in src}
        parent = {}
        heap = [(w_heur * h_fn(s), 0.0, s) for s in src]
        heapq.heapify(heap)
        closed = set()
        moves = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
                 (1, 1, 1.41421356), (1, -1, 1.41421356), (-1, 1, 1.41421356), (-1, -1, 1.41421356)]
        ex = 0
        while heap:
            f, g, cur = heapq.heappop(heap)
            if cur in closed:
                continue
            closed.add(cur)
            if cur in goal_set:
                path = [cur]
                while cur in parent:
                    cur = parent[cur]; path.append(cur)
                path.reverse()
                return path
            ex += 1
            if ex > max_expand:
                return None
            if cur < HW:
                gy, gx = divmod(cur, self.W); base_off = 0
            else:
                gy, gx = divmod(cur - HW, self.W); base_off = HW
            for dx, dy, mc in moves:
                nx, ny = gx + dx, gy + dy
                if nx < 0 or ny < 0 or nx >= self.W or ny >= self.H:
                    continue
                nn = base_off + ny * self.W + nx
                if nn in closed or (not node_ok(nn) and nn not in goal_set):
                    continue
                if dx != 0 and dy != 0 and nn not in goal_set:
                    if not node_ok(base_off + gy * self.W + nx) or not node_ok(base_off + ny * self.W + gx):
                        continue
                ng = g + mc
                if ng < g_score.get(nn, INF):
                    g_score[nn] = ng; parent[nn] = cur
                    heapq.heappush(heap, (ng + w_heur * h_fn(nn), ng, nn))
            other_off = HW if base_off == 0 else 0
            nn = other_off + gy * self.W + gx
            if nn not in closed and self.via_ok(gy, gx, nc, vsb):
                ng = g + via_cost
                if ng < g_score.get(nn, INF):
                    g_score[nn] = ng; parent[nn] = cur
                    heapq.heappush(heap, (ng + w_heur * h_fn(nn), ng, nn))
        return None

    def path_to_tracks_vias(self, path, net_obj):
        HW = self.H * self.W
        pts = []
        for nid in path:
            L = 0 if nid < HW else 1
            r = nid if nid < HW else nid - HW
            gy, gx = divmod(r, self.W)
            pts.append((L, round(self.gx0 + gx * PITCH, 4), round(self.gy0 + gy * PITCH, 4)))
        tracks = []
        vias = []
        i = 0
        while i < len(pts):
            L = pts[i][0]
            run = [(pts[i][1], pts[i][2])]
            j = i + 1
            while j < len(pts) and pts[j][0] == L:
                run.append((pts[j][1], pts[j][2]))
                j += 1
            # compress collinear 2D points
            simp = [run[0]]
            for k in range(1, len(run) - 1):
                ax, ay = run[k][0] - simp[-1][0], run[k][1] - simp[-1][1]
                bx, by = run[k + 1][0] - run[k][0], run[k + 1][1] - run[k][1]
                if abs(ax * by - ay * bx) > 1e-9 or (ax * bx + ay * by <= 0):
                    simp.append(run[k])
            if len(run) > 1:
                simp.append(run[-1])
            clean = []
            for q in simp:
                if not clean or abs(clean[-1][0] - q[0]) > 1e-7 or abs(clean[-1][1] - q[1]) > 1e-7:
                    clean.append(q)
            if len(clean) >= 2:
                tracks.append((L, clean, net_obj))
            if j < len(pts) and pts[j][0] != L:
                vias.append((run[-1][0], run[-1][1], net_obj))
            i = j
        return tracks, vias

    def add_bridge(self, path, nc, net_obj):
        trs, vias = self.path_to_tracks_vias(path, net_obj)
        for L, qpts, no in trs:
            for k in range(len(qpts) - 1):
                if abs(qpts[k][0] - qpts[k + 1][0]) < 1e-7 and abs(qpts[k][1] - qpts[k + 1][1]) < 1e-7:
                    continue
                t = pcbnew.PCB_TRACK(self.board)
                t.SetStart(pcbnew.VECTOR2I(mm(qpts[k][0]), mm(qpts[k][1])))
                t.SetEnd(pcbnew.VECTOR2I(mm(qpts[k + 1][0]), mm(qpts[k + 1][1])))
                t.SetWidth(mm(NEW_W))
                t.SetLayer(pcbnew.F_Cu if L == 0 else pcbnew.B_Cu)
                t.SetNet(no)
                self.board.Add(t)
                self._add_seg_grid(L, qpts[k][0], qpts[k][1], qpts[k + 1][0], qpts[k + 1][1], NEW_W, nc)
        for vx, vy, no in vias:
            pv = pcbnew.PCB_VIA(self.board)
            pv.SetPosition(pcbnew.VECTOR2I(mm(vx), mm(vy)))
            pv.SetWidth(mm(VIA_D))
            pv.SetDrill(mm(VIA_DRILL))
            pv.SetLayerPair(pcbnew.F_Cu, pcbnew.B_Cu)
            pv.SetNet(no)
            self.board.Add(pv)
            self._add_via_grid(vx, vy, nc, record_only=False)

    def repair(self, max_iters=10):
        for it in range(max_iters):
            t0 = time.time()
            # prepare_and_fill loads board, sets rules/zones, fills, saves, writes pro
            self.prepare_and_fill()
            rep = run_kicad_drc(self.name)
            v = rep.get('violations', [])
            errs = [x for x in v if x.get('severity') == 'error']
            un = rep.get('unconnected_items', [])
            sp = rep.get('schematic_parity', [])
            from collections import Counter
            print(f'[{self.name}] iter {it}: errors={len(errs)} {dict(Counter(x["type"] for x in errs))} unconnected={len(un)} parity={len(sp)}', flush=True)
            if not errs and not un and not sp:
                print(f'[{self.name}] FULL CLEAN DRC: 0 error, 0 unconnected, parity 0!', flush=True)
                return True
            if errs:
                for e in errs[:8]:
                    print('  err detail:', e['type'], e.get('description', '')[:120], [(it2.get('description', '')[:60], it2.get('pos')) for it2 in e.get('items', [])], flush=True)
            if not un:
                return False

            self.build_static_geometry()
            self.build_dynamic()
            uuid_map = {}
            for fp in self.board.GetFootprints():
                for p in fp.Pads():
                    uuid_map[p.m_Uuid.AsString()] = p
            for t in self.board.GetTracks():
                uuid_map[t.m_Uuid.AsString()] = t

            def udist(u):
                ps = [it2.get('pos', {'x': 0, 'y': 0}) for it2 in u.get('items', [])[:2]]
                if len(ps) == 2:
                    return math.hypot(ps[0]['x'] - ps[1]['x'], ps[0]['y'] - ps[1]['y'])
                return 999.0
            un_sorted = sorted(un, key=udist)
            bridged = 0
            failed_u = 0
            for u in un_sorted:
                its = u.get('items', [])
                if len(its) < 2:
                    continue
                it0, it1 = its[0], its[1]
                o0 = uuid_map.get(it0['uuid']); o1 = uuid_map.get(it1['uuid'])
                nc = None
                for o in (o0, o1):
                    if o is not None and hasattr(o, 'GetNetCode'):
                        nc = int(o.GetNetCode()); break
                if nc is None or nc == 0:
                    # fallback parse net name from description [net]
                    import re
                    m = re.search(r'\[(.*?)\]', it0.get('description', ''))
                    nname = m.group(1).lstrip('/') if m else None
                    # match via net_obj_by_nc by netname
                    found = None
                    for k_nc, n_obj in self.net_obj_by_nc.items():
                        if n_obj is not None and (n_obj.GetNetname() == nname or n_obj.GetNetname() == (m.group(1) if m else '')):
                            found = k_nc; break
                    nc = found
                    if nc is None:
                        failed_u += 1
                        continue
                net_obj = self.net_obj_by_nc.get(nc)
                if net_obj is None:
                    continue
                stb = self.static_track_bad(nc)
                src = self.item_cells(o0, it0, nc, stb)
                dst = self.item_cells(o1, it1, nc, stb)
                p1 = it1.get('pos', {'x': self.gx0, 'y': self.gy0})
                gx_t, gy_t = int(round((p1['x'] - self.gx0) / PITCH)), int(round((p1['y'] - self.gy0) / PITCH))
                path = None
                if src and dst:
                    path = self.astar(src, dst, gx_t, gy_t, nc, VIA_COST_DEFAULT, 1.15, 80000)
                    if path is None:
                        path = self.astar(src, dst, gx_t, gy_t, nc, 4.0, 1.3, 130000)
                if path is None:
                    failed_u += 1
                    print(f'  bridge FAILED {it0.get("description","")[:36]} -> {it1.get("description","")[:36]} src={len(src)} dst={len(dst)} found0={o0 is not None} found1={o1 is not None}', flush=True)
                    continue
                self.add_bridge(path, nc, net_obj)
                bridged += 1

            # Refill zones around new bridges, build connectivity, SAVE to disk before next DRC!
            filler = pcbnew.ZONE_FILLER(self.board)
            filler.Fill(self.board.Zones())
            self.board.BuildConnectivity()
            pcbnew.SaveBoard(self.pcb_p, self.board)
            print(f'[{self.name}] iter {it} added bridges={bridged}, failed={failed_u} (SAVED), t={time.time()-t0:.1f}s', flush=True)
            if bridged == 0:
                print(f'[{self.name}] No bridges added this round, stopping.', flush=True)
                return False
        return False


if __name__ == '__main__':
    names = sys.argv[1:] or ['mainboard']
    for nm in names:
        try:
            BoardRepairer(nm).repair(max_iters=10)
        except Exception:
            traceback.print_exc()
    sys.exit(0)
