"""Exact continuous-geometry 2-layer bridge router with spatial hash and path string-pulling.
No grid occupancy blur: checks exact distances to foreign tracks, vias, pads, NPTH holes and board edges.
Runs once per invocation in KiCad Python with wx asserts disabled (zero popups).
"""
import heapq
import json
import math
import os
import re
import sys
import time

import wx
wx.DisableAsserts()

import numpy as np
import pcbnew

ROOT = r'D:/prowork/2026-12-29-20-39-26'


def mm(v):
    return int(round(v * 1e6))


def point_seg_dist(px, py, x1, y1, x2, y2):
    vx, vy = x2 - x1, y2 - y1
    L2 = vx * vx + vy * vy
    if L2 < 1e-14:
        return math.hypot(px - x1, py - y1)
    t = ((px - x1) * vx + (py - y1) * vy) / L2
    if t < 0.0:
        t = 0.0
    elif t > 1.0:
        t = 1.0
    return math.hypot(px - (x1 + t * vx), py - (y1 + t * vy))


def seg_seg_dist(x1, y1, x2, y2, x3, y3, x4, y4):
    def cross(ax, ay, bx, by):
        return ax * by - ay * bx
    o1 = cross(x2 - x1, y2 - y1, x3 - x1, y3 - y1)
    o2 = cross(x2 - x1, y2 - y1, x4 - x1, y4 - y1)
    o3 = cross(x4 - x3, y4 - y3, x1 - x3, y1 - y3)
    o4 = cross(x4 - x3, y4 - y3, x2 - x3, y2 - y3)
    if o1 * o2 < 0 and o3 * o4 < 0:
        return 0.0
    return min(point_seg_dist(x1, y1, x3, y3, x4, y4), point_seg_dist(x2, y2, x3, y3, x4, y4),
               point_seg_dist(x3, y3, x1, y1, x2, y2), point_seg_dist(x4, y4, x1, y1, x2, y2))


def seg_rect_dist(x1, y1, x2, y2, x0, y0, xr, yr):
    if (x0 <= x1 <= xr and y0 <= y1 <= yr) or (x0 <= x2 <= xr and y0 <= y2 <= yr):
        return 0.0
    edges = ((x0, y0, xr, y0), (xr, y0, xr, yr), (xr, yr, x0, yr), (x0, yr, x0, y0))
    # also check strict interior crossing via orientation of diagonals: seg_seg_dist returns 0 on edge cross
    return min(seg_seg_dist(x1, y1, x2, y2, e0, e1, e2, e3) for e0, e1, e2, e3 in edges)


class ExactWorld:
    def __init__(self, board, exclude_nc):
        self.board = board
        self.nc = exclude_nc
        self.trk_segs = []   # (L, x1, y1, x2, y2, limit_track_dist)
        self.vias = []       # (x, y, via_center_min_dist_for_track)  via center min dist for track = rv + tw/2 + clear
        self.pads = []       # (L, x0, y0, x1, y1, nc)  rect bbox on layer L
        self.npth = []       # (x, y, hole_r)
        self.edges = []      # (x1, y1, x2, y2) board cut/edge lines
        self.via_all = []    # (x, y) all vias for via-to-via spacing
        self.pad_all = []    # (x0,y0,x1,y1) all pads for dog-bone via placement
        self.pad_on_pad = [] # (x0,y0,x1,y1,nc) for via center clearance

        for t in list(board.GetTracks()):
            tnc = int(t.GetNetCode())
            if isinstance(t, pcbnew.PCB_VIA):
                p = t.GetPosition()
                vx, vy = p.x / 1e6, p.y / 1e6
                rv = t.GetFrontWidth() / 2e6
                if tnc != exclude_nc:
                    self.vias.append((vx, vy, rv + 0.1 + 0.22))
                self.via_all.append((vx, vy))
            else:
                if tnc == exclude_nc:
                    continue
                lay = t.GetLayer()
                L = 0 if lay == pcbnew.F_Cu else (1 if lay == pcbnew.B_Cu else -1)
                if L < 0:
                    continue
                s, e = t.GetStart(), t.GetEnd()
                # track center min dist = half_w + 0.1 (new half) + 0.24 clear = half_w + 0.34
                lim = t.GetWidth() / 2e6 + 0.32
                self.trk_segs.append((L, s.x / 1e6, s.y / 1e6, e.x / 1e6, e.y / 1e6, lim))

        for fp in board.GetFootprints():
            for p in fp.Pads():
                bb = p.GetBoundingBox()
                x0, y0, x1, y1 = bb.GetX() / 1e6, bb.GetY() / 1e6, bb.GetRight() / 1e6, bb.GetBottom() / 1e6
                attr = int(p.GetAttribute())
                if attr == 3:
                    pos = p.GetPosition()
                    hr = max((x1 - x0), (y1 - y0)) / 2.0
                    self.npth.append((pos.x / 1e6, pos.y / 1e6, hr))
                    self.pad_all.append((x0, y0, x1, y1))
                    self.pad_on_pad.append((x0, y0, x1, y1, -1))
                    continue
                self.pad_all.append((x0, y0, x1, y1))
                pnc = int(p.GetNetCode())
                if p.IsOnLayer(pcbnew.F_Cu):
                    self.pads.append((0, x0, y0, x1, y1, pnc))
                if p.IsOnLayer(pcbnew.B_Cu):
                    self.pads.append((1, x0, y0, x1, y1, pnc))
                self.pad_on_pad.append((x0, y0, x1, y1, pnc))

        for d in board.GetDrawings():
            if d.GetLayer() == pcbnew.Edge_Cuts and d.GetShape() == pcbnew.SHAPE_T_SEGMENT:
                a, c = d.GetStart(), d.GetEnd()
                self.edges.append((a.x / 1e6, a.y / 1e6, c.x / 1e6, c.y / 1e6))

        # rule keepout antenna rect (from inkmate_params)
        sys.path.insert(0, os.path.join(ROOT, 'hardware'))
        import inkmate_params as P
        self.ko = (P.KO_RF_LOCAL[0] + 100, P.KO_RF_LOCAL[1] + 100, P.KO_RF_LOCAL[2] + 100, P.KO_RF_LOCAL[3] + 100) if hasattr(P, 'KO_RF_LOCAL') else None

        # Build spatial buckets (cell 3mm) for track obstacles per layer, via centers, pads
        self.B = 3.0
        self.seg_buckets = {0: {}, 1: {}}
        for idx, (L, x1, y1, x2, y2, lim) in enumerate(self.trk_segs):
            self._add_to_buckets(self.seg_buckets[L], (x1, y1, x2, y2), lim, idx)

        self.via_buckets_all = {}
        for idx, (vx, vy) in enumerate(self.via_all):
            self._add_to_buckets(self.via_buckets_all, (vx, vy, vx, vy), 1.0, idx)
        self.via_buckets = {}
        for idx, (vx, vy, lim) in enumerate(self.vias):
            self._add_to_buckets(self.via_buckets, (vx, vy, vx, vy), lim, idx)

        self.pad_buckets = {0: {}, 1: {}}
        for idx, (L, x0, y0, x1, y1, pnc) in enumerate(self.pads):
            self._add_to_buckets(self.pad_buckets[L], (x0, y0, x1, y1), 0.5, idx)
        self.edge_buckets = {}
        for idx, (ex1, ey1, ex2, ey2) in enumerate(self.edges):
            self._add_to_buckets(self.edge_buckets, (ex1, ey1, ex2, ey2), 0.8, idx)
        self.npth_buckets = {}
        for idx, (hx, hy, hr) in enumerate(self.npth):
            self._add_to_buckets(self.npth_buckets, (hx, hy, hx, hy), hr + 0.6, idx)
        self.pad_on_pad_buckets = {}
        for idx, (px0, py0, px1, py1, pnc) in enumerate(self.pad_on_pad):
            self._add_to_buckets(self.pad_on_pad_buckets, (px0, py0, px1, py1), 0.7, idx)

    def _add_to_buckets(self, bmap, bb, pad, oid):
        x0, y0, x1, y1 = bb
        gx0 = int(math.floor((min(x0, x1) - pad) / self.B)); gx1 = int(math.floor((max(x0, x1) + pad) / self.B))
        gy0 = int(math.floor((min(y0, y1) - pad) / self.B)); gy1 = int(math.floor((max(y0, y1) + pad) / self.B))
        for gx in range(gx0, gx1 + 1):
            for gy in range(gy0, gy1 + 1):
                bmap.setdefault((gx, gy), []).append(oid)

    def _bucket_ids(self, bmap, bb):
        x0, y0, x1, y1 = bb
        gx0 = int(math.floor(x0 / self.B)); gx1 = int(math.floor(x1 / self.B))
        gy0 = int(math.floor(y0 / self.B)); gy1 = int(math.floor(y1 / self.B))
        ids = set()
        for gx in range(gx0, gx1 + 1):
            for gy in range(gy0, gy1 + 1):
                ids.update(bmap.get((gx, gy), ()))
        return ids

    def seg_ok(self, L, x1, y1, x2, y2, nc, ignore_first=True):
        # clear of foreign tracks on layer L
        sb = (min(x1, x2) - 0.2, min(y1, y2) - 0.2, max(x1, x2) + 0.2, max(y1, y2) + 0.2)
        for idx in self._bucket_ids(self.seg_buckets[L], sb):
            l2, tx1, ty1, tx2, ty2, lim = self.trk_segs[idx]
            if seg_seg_dist(x1, y1, x2, y2, tx1, ty1, tx2, ty2) < lim - 1e-4:
                return False
        # clear of vias
        vb = (min(x1, x2) - 0.2, min(y1, y2) - 0.2, max(x1, x2) + 0.2, max(y1, y2) + 0.2)
        for idx in self._bucket_ids(self.via_buckets, vb):
            vx, vy, lim = self.vias[idx]
            if point_seg_dist(vx, vy, x1, y1, x2, y2) < lim - 1e-4:
                return False
        # clear of foreign pads on layer L
        pb = (min(x1, x2) - 0.6, min(y1, y2) - 0.6, max(x1, x2) + 0.6, max(y1, y2) + 0.6)
        for idx in self._bucket_ids(self.pad_buckets[L], pb):
            l2, x0, y0, xr, yr, pnc = self.pads[idx]
            if pnc == nc and nc != 0:
                continue
            if seg_rect_dist(x1, y1, x2, y2, x0, y0, xr, yr) < 0.315 - 1e-4:
                return False
        nb = (min(x1, x2) - 1.0, min(y1, y2) - 1.0, max(x1, x2) + 1.0, max(y1, y2) + 1.0)
        for idx in self._bucket_ids(self.npth_buckets, nb):
            hx, hy, hr = self.npth[idx]
            if point_seg_dist(hx, hy, x1, y1, x2, y2) < hr + 0.42:
                return False
        for idx in self._bucket_ids(self.edge_buckets, sb):
            ex1, ey1, ex2, ey2 = self.edges[idx]
            if seg_seg_dist(x1, y1, x2, y2, ex1, ey1, ex2, ey2) < 0.4:
                return False
        # KO_RF antenna keepout: forbid track copper inside box
        if self.ko is not None:
            kx0, ky0, kx1, ky1 = self.ko
            if seg_rect_dist(x1, y1, x2, y2, kx0, ky0, kx1, ky1) < 0.15:
                return False
        return True

    def via_ok(self, x, y, nc):
        # new via copper r=0.3 -> keep clear of foreign tracks on both layers
        for L in (0, 1):
            # check via center against tracks with via-specific limit = trk_half + 0.3 + 0.24
            vb = (x - 1.5, y - 1.5, x + 1.5, y + 1.5)
            for idx in self._bucket_ids(self.seg_buckets[L], vb):
                l2, tx1, ty1, tx2, ty2, lim = self.trk_segs[idx]
                # lim for track was half+0.34 -> convert to half: half = lim - 0.34
                half_trk = lim - 0.32
                if point_seg_dist(x, y, tx1, ty1, tx2, ty2) < half_trk + 0.3 + 0.24 - 1e-4:
                    return False
        vb_all = (x - 1.0, y - 1.0, x + 1.0, y + 1.0)
        for idx in self._bucket_ids(self.via_buckets_all, vb_all):
            vx, vy = self.via_all[idx]
            if math.hypot(vx - x, vy - y) < 0.88:
                return False
        # foreign pads on either layer & dog-bone: not within 0.55mm of pad rect
        vqb = (x - 1.2, y - 1.2, x + 1.2, y + 1.2)
        for idx_p in self._bucket_ids(self.pad_on_pad_buckets, vqb):
            px0, py0, px1, py1, pnc = self.pad_on_pad[idx_p]
            if pnc == nc and nc != 0:
                # still avoid via center on own pad / too close to hole: keep outside rect + 0.12
                if seg_rect_dist(x, y, x, y, px0 - 0.12, py0 - 0.12, px1 + 0.12, py1 + 0.12) == 0.0:
                    return False
                # also own pad bbox copper clearance >=0.25
                if seg_rect_dist(x, y, x, y, px0, py0, px1, py1) < 0.5:
                    return False
                continue
            if seg_rect_dist(x, y, x, y, px0, py0, px1, py1) < 0.58:
                return False
        for idx_h in self._bucket_ids(self.npth_buckets, vqb):
            hx, hy, hr = self.npth[idx_h]
            if math.hypot(x - hx, y - hy) < hr + 0.85:
                return False
        for idx_e in self._bucket_ids(self.edge_buckets, vqb):
            ex1, ey1, ex2, ey2 = self.edges[idx_e]
            if point_seg_dist(x, y, ex1, ey1, ex2, ey2) < 0.62:
                return False
        if self.ko is not None:
            kx0, ky0, kx1, ky1 = self.ko
            if seg_rect_dist(x, y, x, y, kx0, ky0, kx1, ky1) < 0.35:
                return False
        return True


def solve_bridge(world, p0, L0s, p1, L1s, nc):
    """A* over 0.5mm nodes + exact points p0/p1, with via transitions on exact via_ok."""
    # Quantize via/waypoint positions to 0.25mm grid to keep state count bounded
    STEP = 0.25
    sx, sy = round(p0[0] / STEP) * STEP, round(p0[1] / STEP) * STEP
    tx, ty = round(p1[0] / STEP) * STEP, round(p1[1] / STEP) * STEP

    # State: (layer, gx, gy) with exact anchor start/end states for each layer option
    start_states = []
    for L in L0s:
        start_states.append((L, ('pt', round(p0[0], 4), round(p0[1], 4))))
    goal_keys = set()
    for L in L1s:
        goal_keys.add((L, ('pt', round(p1[0], 4), round(p1[1], 4))))

    # Simpler fast A* on pure grid nodes + prepend/append exact anchor segments tested by exact seg_ok
    # Use grid states (L, gx, gy) where x = gx*STEP, y = gy*STEP, plus require exact anchor segment ok
    def pos_of(g):
        return (g[1] * STEP, g[2] * STEP)

    gscore = {}
    parent = {}
    heap = []
    gx_t = round(tx / STEP); gy_t = round(ty / STEP)
    for L in L0s:
        gx0, gy0 = round(sx / STEP), round(sy / STEP)
        # verify exact anchor segment from p0 to grid point is clean
        if world.seg_ok(L, p0[0], p0[1], gx0 * STEP, gy0 * STEP, nc):
            g = (L, gx0, gy0)
            if g not in gscore or gscore[g] > 0:
                gscore[g] = 0.0
                parent[g] = None
                h = math.hypot(gx0 - gx_t, gy0 - gy_t) * STEP
                heapq.heappush(heap, (1.2 * h, 0.0, g))

    # Also allow seeding several grid nodes near p0 that have direct exact segment to p0
    for L in L0s:
        gx0, gy0 = round(sx / STEP), round(sy / STEP)
        for dx in range(-4, 5):
            for dy in range(-4, 5):
                nx, ny = gx0 + dx, gy0 + dy
                px, py = nx * STEP, ny * STEP
                if world.seg_ok(L, p0[0], p0[1], px, py, nc):
                    g = (L, nx, ny)
                    if g not in gscore or gscore[g] > 0.05:
                        gscore[g] = 0.05
                        parent[g] = None
                        h = math.hypot(nx - gx_t, ny - gy_t) * STEP
                        heapq.heappush(heap, (1.2 * h + 0.05, 0.05, g))

    goals = set()
    for L in L1s:
        gx1, gy1 = round(tx / STEP), round(ty / STEP)
        for dx in range(-4, 5):
            for dy in range(-4, 5):
                nx, ny = gx1 + dx, gy1 + dy
                if world.seg_ok(L, nx * STEP, ny * STEP, p1[0], p1[1], nc):
                    goals.add((L, nx, ny))

    if not gscore or not goals:
        return None

    moves = [(1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)]
    closed = set()
    ex = 0
    while heap:
        f, g, cur = heapq.heappop(heap)
        if cur in closed:
            continue
        closed.add(cur)
        if cur in goals:
            # reconstruct
            chain = []
            c = cur
            while c is not None:
                chain.append(c); c = parent[c]
            chain.reverse()
            # convert to waypoints with vias at layer transitions
            segs = []  # list of (L, [(x,y),...])
            vias = []
            # start exact p0
            runs = []
            for node in chain:
                L = node[0]
                if not runs or runs[-1][0] != L:
                    runs.append((L, []))
                runs[-1][1].append(pos_of(node))
            # prepend/append exact anchors and via centers
            for i, (L, qpts) in enumerate(runs):
                if i == 0:
                    qpts.insert(0, p0)
                else:
                    # previous via position = last point of prev run
                    prev_end = runs[i - 1][1][-1]
                    if abs(qpts[0][0] - prev_end[0]) > 1e-6 or abs(qpts[0][1] - prev_end[1]) > 1e-6:
                        qpts.insert(0, prev_end)
                if i == len(runs) - 1:
                    qpts.append(p1)
                # dedup
                dd = []
                for q in qpts:
                    if not dd or abs(dd[-1][0] - q[0]) > 1e-6 or abs(dd[-1][1] - q[1]) > 1e-6:
                        dd.append(q)
                runs[i] = (L, dd)
                if i < len(runs) - 1:
                    vias.append(runs[i][1][-1])

            # String-pulling simplification per run (keep exact endpoints & via anchor points)
            final_tracks = []
            for L, qpts in runs:
                if len(qpts) < 2:
                    continue
                simp = [qpts[0]]
                i = 0
                while i < len(qpts) - 1:
                    # find furthest j that has direct clear line from simp[-1]
                    best_j = i + 1
                    for j in range(len(qpts) - 1, i, -1):
                        if world.seg_ok(L, simp[-1][0], simp[-1][1], qpts[j][0], qpts[j][1], nc):
                            best_j = j; break
                    simp.append(qpts[best_j])
                    i = best_j
                # verify every segment of simplified run passes exact check
                ok_all = True
                for k in range(len(simp) - 1):
                    if not world.seg_ok(L, simp[k][0], simp[k][1], simp[k + 1][0], simp[k + 1][1], nc):
                        ok_all = False; break
                if ok_all:
                    final_tracks.append((L, simp))
                else:
                    # fallback to unsimplified exact segment checks
                    final_tracks.append((L, qpts))

            # verify all segments of all runs pass exact clearance & all via points via_ok
            all_ok = True
            for L, qpts in final_tracks:
                for k in range(len(qpts) - 1):
                    if not world.seg_ok(L, qpts[k][0], qpts[k][1], qpts[k + 1][0], qpts[k + 1][1], nc):
                        all_ok = False; break
            for vx, vy in vias:
                if not world.via_ok(vx, vy, nc):
                    all_ok = False
            if all_ok:
                return final_tracks, vias
            # if anchor/via check failed, continue search for alternative

        ex += 1
        if ex > 20000:
            return None

        L, gx, gy = cur
        for dx, dy in moves:
            nx, ny = gx + dx, gy + dy
            nn = (L, nx, ny)
            if nn in closed:
                continue
            # bounds check
            px, py = nx * STEP, ny * STEP
            if px < 51.3 or px > 148.7 or py < 68.3 or py > 131.7:
                continue
            if dx and dy:
                # check corner-cut steps too
                if not world.seg_ok(L, gx * STEP, gy * STEP, (gx + dx) * STEP, gy * STEP, nc):
                    continue
            if not world.seg_ok(L, gx * STEP, gy * STEP, px, py, nc):
                continue
            mc = math.hypot(dx * STEP, dy * STEP)
            ng = g + mc
            if ng < gscore.get(nn, 1e18):
                gscore[nn] = ng; parent[nn] = cur
                h = math.hypot(nx - gx_t, ny - gy_t) * STEP
                heapq.heappush(heap, (ng + 1.2 * h, ng, nn))

        # via transition
        for nL in ((1 - L,) if L in (0, 1) else ()):
            nn = (nL, gx, gy)
            if nn in closed:
                continue
            if world.via_ok(gx * STEP, gy * STEP, nc):
                ng = g + 2.5
                if ng < gscore.get(nn, 1e18):
                    gscore[nn] = ng; parent[nn] = cur
                    h = math.hypot(gx - gx_t, gy - gy_t) * STEP
                    heapq.heappush(heap, (ng + 1.2 * h, ng, nn))
    return None

goal_set_global = set()


def goal_set_not_ok(nn):
    return False


def apply_tracks(board, tracks, vias, net_obj):
    for L, qpts in tracks:
        for k in range(len(qpts) - 1):
            t = pcbnew.PCB_TRACK(board)
            t.SetStart(pcbnew.VECTOR2I(mm(qpts[k][0]), mm(qpts[k][1])))
            t.SetEnd(pcbnew.VECTOR2I(mm(qpts[k + 1][0]), mm(qpts[k + 1][1])))
            t.SetWidth(mm(0.2))
            t.SetLayer(pcbnew.F_Cu if L == 0 else pcbnew.B_Cu)
            t.SetNet(net_obj)
            board.Add(t)
    for vx, vy in vias:
        pv = pcbnew.PCB_VIA(board)
        pv.SetPosition(pcbnew.VECTOR2I(mm(vx), mm(vy)))
        pv.SetWidth(mm(0.6))
        pv.SetDrill(mm(0.3))
        pv.SetLayerPair(pcbnew.F_Cu, pcbnew.B_Cu)
        pv.SetNet(net_obj)
        board.Add(pv)


def main():
    name = 'mainboard'
    target_idx = int(sys.argv[1]) if len(sys.argv) > 1 else 0
    mode = sys.argv[2] if len(sys.argv) > 2 else 'exact'
    b = pcbnew.LoadBoard(os.path.abspath(f'hardware/{name}/{name}.kicad_pcb'))
    ds = b.GetDesignSettings()
    ds.m_CopperEdgeClearance = mm(0.2)
    ds.m_MinClearance = mm(0.2)

    # save DSN? No: run kicad-cli drc first to get current unconnected
    import subprocess
    subprocess.run(['./.tools/kicad/bin/kicad-cli.exe', 'pcb', 'drc', f'hardware/{name}/{name}.kicad_pcb',
                    '--format', 'json', '--schematic-parity', '-o', f'scripts/{name}_drc.json'],
                   capture_output=True, cwd=os.path.dirname(os.path.abspath(f'hardware/{name}/{name}.kicad_pcb')))
    rep = json.load(open(f'scripts/{name}_drc.json', encoding='utf-8'))
    un = rep.get('unconnected_items', [])
    if not un:
        print('ALREADY 0 unconnected!')
        return
    u = un[target_idx % len(un)]
    its = u['items']
    it0, it1 = its[0], its[1]
    pos0, pos1 = (it0['pos']['x'], it0['pos']['y']), (it1['pos']['x'], it1['pos']['y'])
    print('target pair:', it0['description'], pos0, '<->', it1['description'], pos1, flush=True)

    m = re.search(r'\[([^\]]+)\]', it0['description'])
    nm = m.group(1)
    net_obj = b.FindNet(nm) or b.FindNet(nm.lstrip('/')) or b.FindNet('/' + nm.lstrip('/'))
    nc = int(net_obj.GetNetCode())

    def desc_layers(desc):
        hf, hb = 'F.Cu' in desc, 'B.Cu' in desc
        if hf and not hb: return [0]
        if hb and not hf: return [1]
        return [0, 1]

    # Build candidate anchor points on actual items by uuid
    uuid_map = {}
    for fp in b.GetFootprints():
        for p in fp.Pads():
            uuid_map[p.m_Uuid.AsString()] = p
    for t in list(b.GetTracks()):
        uuid_map[t.m_Uuid.AsString()] = t

    def anchors_for(it):
        o = uuid_map.get(it['uuid'])
        lay_list = desc_layers(it['description'])
        pts = []
        if o is not None and isinstance(o, pcbnew.PCB_TRACK) and not isinstance(o, pcbnew.PCB_VIA):
            s, e = o.GetStart(), o.GetEnd()
            L = 0 if o.GetLayer() == pcbnew.F_Cu else 1
            lay_list = [L]
            for frac in (0.5, 0.0, 1.0, 0.25, 0.75):
                pts.append(((s.x + (e.x - s.x) * frac) / 1e6, (s.y + (e.y - s.y) * frac) / 1e6, L))
        elif o is not None and isinstance(o, pcbnew.PCB_VIA):
            pos = o.GetPosition()
            for l2 in (0, 1):
                pts.append((pos.x / 1e6, pos.y / 1e6, l2))
        else:
            for l2 in lay_list:
                pts.append((it['pos']['x'], it['pos']['y'], l2))
        return pts

    a0 = anchors_for(it0)
    a1 = anchors_for(it1)
    pairs = []
    for x0, y0, l_0 in a0:
        for x1, y1, l_1 in a1:
            pairs.append((math.hypot(x1 - x0, y1 - y0), (x0, y0), [l_0], (x1, y1), [l_1]))
    pairs.sort(key=lambda z: z[0])

    world = ExactWorld(b, nc)
    res = None
    for dist, p0c, l0c, p1c, l1c in pairs[:5]:
        res = solve_bridge(world, p0c, l0c, p1c, l1c, nc)
        if res is not None:
            print(f'exact bridge FOUND using anchors {p0c}->{p1c} (pair span {dist:.1f}mm)', flush=True)
            break
    if res is None:
        print('exact bridge NOT FOUND for this pair', flush=True)
        sys.exit(0)

    tracks, vias = res
    apply_tracks(b, tracks, vias, net_obj)
    b.BuildConnectivity()
    pcbnew.ZONE_FILLER(b).Fill(b.Zones())
    pcbnew.SaveBoard(os.path.abspath(f'hardware/{name}/{name}.kicad_pcb'), b)
    print(f'applied exact bridge tracks={sum(max(0,len(q)-1) for _,q in tracks)} vias={len(vias)} (DRC next)')


if __name__ == '__main__':
    main()
    sys.exit(0)
