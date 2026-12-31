"""Final DRC convergence with soft-cost track-crossing A* and exact colliding-segment removal.
Always keeps vias & pads & board edges hard; only plain tracks can be crossed at high cost and removed.
Saves best DRC-verified state; converges unconnected -> 0 with 0 board errors.
"""
import heapq
import json
import math
import os
import random
import shutil
import sys
import time
from collections import Counter

import numpy as np
import pcbnew

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import repair_board as rb

ROOT = rb.ROOT


class SoftFinish(rb.BoardRepairer):
    def build_via_hard_mask(self):
        # hard obstacle for tracks/vias so we NEVER cross existing vias (and never place bridge tracks on holes)
        self.via_hard = np.zeros((2, self.H, self.W), dtype=bool)
        for t in list(self.board.GetTracks()):
            if isinstance(t, pcbnew.PCB_VIA):
                pos = t.GetPosition()
                x, y = pos.x / 1e6, pos.y / 1e6
                r = 0.3 + 0.1 + 0.22  # via radius + half new track + clearance
                s = self._sub_slice(x - r - 0.05, y - r - 0.05, x + r + 0.05, y + r + 0.05)
                if s:
                    XX = self.px[s[1]][None, :] - x; YY = self.py[s[0]][:, None] - y
                    self.via_hard[0][s] |= (XX * XX + YY * YY) < r * r
                    self.via_hard[1][s] |= (XX * XX + YY * YY) < r * r
        # via_owner is kept for bridge-via placement checks

    def astar_soft(self, src, dst, gx_t, gy_t, nc, soft_cost=25.0, via_cost=12.0, w_heur=1.2, max_expand=150000, del_penalty_map=None):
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
        vh0, vh1 = self.via_hard[0], self.via_hard[1]

        def hard_ok(nid):
            if nid < HW:
                gy, gx = divmod(nid, self.W)
                return (not stb0[gy, gx]) and (not vh0[gy, gx])
            else:
                gy, gx = divmod(nid - HW, self.W)
                return (not stb1[gy, gx]) and (not vh1[gy, gx])

        def step_cost(nid, base_c):
            L = 0 if nid < HW else 1
            r = nid if nid < HW else nid - HW
            gy, gx = divmod(r, self.W)
            t = tok0[gy, gx] if L == 0 else tok1[gy, gx]
            c = base_c
            if t != 0 and t != nc:
                c += soft_cost
                if del_penalty_map is not None:
                    c += del_penalty_map[L][gy, gx]
            return c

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
                if nn in closed:
                    continue
                if not hard_ok(nn) and nn not in goal_set:
                    continue
                if dx != 0 and dy != 0 and nn not in goal_set:
                    if (not hard_ok(base_off + gy * self.W + nx)) or (not hard_ok(base_off + ny * self.W + gx)):
                        continue
                ng = g + step_cost(nn, mc)
                if ng < g_score.get(nn, rb.INF):
                    g_score[nn] = ng; parent[nn] = cur
                    heapq.heappush(heap, (ng + w_heur * h_fn(nn), ng, nn))
            other_off = HW if base_off == 0 else 0
            nn = other_off + gy * self.W + gx
            if nn not in closed and self.via_ok(gy, gx, nc, vsb):
                ng = g + via_cost
                if ng < g_score.get(nn, rb.INF):
                    g_score[nn] = ng; parent[nn] = cur
                    heapq.heappush(heap, (ng + w_heur * h_fn(nn), ng, nn))
        return None

    def seg_dist_to_points(self, px, py, x1, y1, x2, y2):
        vx, vy = x2 - x1, y2 - y1
        L2 = vx * vx + vy * vy
        if L2 < 1e-12:
            return math.hypot(px - x1, py - y1)
        t = max(0.0, min(1.0, ((px - x1) * vx + (py - y1) * vy) / L2))
        return math.hypot(px - (x1 + t * vx), py - (y1 + t * vy))

    def remove_colliding_tracks(self, path, nc, extra_clear=0.22):
        # collect all our new track segments per layer
        trs, _ = self.path_to_tracks_vias(path, None)
        new_segs = []
        for L, qpts, _ in trs:
            for i in range(len(qpts) - 1):
                new_segs.append((L, qpts[i][0], qpts[i][1], qpts[i + 1][0], qpts[i + 1][1]))
        to_del = []
        for tr in list(self.board.GetTracks()):
            if isinstance(tr, pcbnew.PCB_VIA):
                continue
            tnc = int(tr.GetNetCode())
            if tnc == nc:
                continue
            tl = tr.GetLayer()
            L = 0 if tl == pcbnew.F_Cu else (1 if tl == pcbnew.B_Cu else -1)
            if L < 0:
                continue
            s, e = tr.GetStart(), tr.GetEnd()
            x1, y1, x2, y2 = s.x / 1e6, s.y / 1e6, e.x / 1e6, e.y / 1e6
            # conservative: use half diagonal of removed track bbox to ensure overlap removal
            # exact check: sample points along removed segment every 0.1mm and check distance to any new segment
            length = math.hypot(x2 - x1, y2 - y1)
            n = max(2, int(length / 0.12))
            hit = False
            for k in range(n + 1):
                t = k / n
                px_, py_ = x1 + (x2 - x1) * t, y1 + (y2 - y1) * t
                for (nL, ax, ay, bx, by) in new_segs:
                    if nL != L:
                        continue
                    if self.seg_dist_to_points(px_, py_, ax, ay, bx, by) < (tr.GetWidth() / 1e6) / 2.0 + 0.1 + extra_clear:
                        hit = True; break
                if hit:
                    break
            if hit:
                to_del.append(tr)
        for tr in to_del:
            self.board.Remove(tr)
        return len(to_del)

    def run_converge(self, max_rounds=40):
        best_snap = os.path.join(ROOT, 'scripts', f'{self.name}_soft_best.kicad_pcb')
        self.prepare_and_fill()
        rep = rb.run_kicad_drc(self.name)
        def sc_of(r):
            e_cnt = sum(1 for x in r.get('violations', []) if x.get('severity') == 'error')
            return (len(r.get('unconnected_items', [])), e_cnt)
        best_sc = sc_of(rep)
        shutil.copy(self.pcb_p, best_snap)
        rng = random.Random(12345)
        fail_mem = {}
        cur_p = self.pcb_p
        shutil.copy(best_snap, cur_p)

        for rd in range(max_rounds):
            # Fresh LoadBoard from current working pcb_p (prepare_and_fill does LoadBoard + fill + save)
            self.prepare_and_fill()
            rep = rb.run_kicad_drc(self.name)
            sc = sc_of(rep)
            print(f'[{self.name}] soft round {rd:2d} current sc={sc} best={best_sc}', flush=True)
            if sc[0] == 0 and sc[1] == 0:
                print(f'[{self.name}] CONVERGED FULL CLEAN: 0 unconnected, 0 errors, parity={len(rep.get("schematic_parity", []))}', flush=True)
                return True
            if sc[1] == 0 and sc[0] < best_sc[0]:
                best_sc = sc; shutil.copy(self.pcb_p, best_snap)
                print(f'[{self.name}]   -> new best snapshot sc={best_sc}', flush=True)

            self.build_static_geometry()
            self.build_dynamic()
            self.build_via_hard_mask()

            uuid_map = {}
            for fp in self.board.GetFootprints():
                for p in fp.Pads():
                    uuid_map[p.m_Uuid.AsString()] = p
            for t in list(self.board.GetTracks()):
                uuid_map[t.m_Uuid.AsString()] = t

            un = rep.get('unconnected_items', [])
            # prioritize targets we haven't just tried recently; compute a signature string
            def ukey(u):
                return '|'.join(sorted(it.get('uuid', '') for it in u.get('items', [])))
            ukeys = {ukey(u): u for u in un}
            # Choose target: least-failed or random among top few
            sorted_by_fail = sorted(ukeys.keys(), key=lambda k: (fail_mem.get(k, 0), rng.random()))
            target_k = sorted_by_fail[0]
            u = ukeys[target_k]
            fail_mem[target_k] = fail_mem.get(target_k, 0) + 1

            its = u.get('items', [])
            it0, it1 = its[0], its[1]
            o0, o1 = uuid_map.get(it0['uuid']), uuid_map.get(it1['uuid'])
            nc = None
            for o in (o0, o1):
                if o is not None and hasattr(o, 'GetNetCode'):
                    nc = int(o.GetNetCode()); break
            if not nc:
                continue
            net_obj = self.net_obj_by_nc.get(nc)
            if net_obj is None:
                continue
            stb = self.static_track_bad(nc)
            src = self.item_cells(o0, it0, nc, stb)
            dst = self.item_cells(o1, it1, nc, stb)
            p1 = it1.get('pos', {'x': self.gx0, 'y': self.gy0})
            gx_t, gy_t = int(round((p1['x'] - self.gx0) / rb.PITCH)), int(round((p1['y'] - self.gy0) / rb.PITCH))

            # 1) Try strict non-ripping bridge first
            path = self.astar(src, dst, gx_t, gy_t, nc, 10.0, 1.15, 60000) if (src and dst) else None
            mode = 'strict'
            n_del = 0
            if path is None and rd % 2 == 1 or (path is None and fail_mem[target_k] >= 2):
                # Try soft A* rip-up on targets we've already failed to strict-bridge, or odd rounds for exploration
                if path is None and fail_mem[target_k] >= 2:
                    for soft_c in (50.0, 20.0, 8.0):
                        path = self.astar_soft(src, dst, gx_t, gy_t, nc, soft_cost=soft_c, via_cost=12.0, w_heur=1.2, max_expand=150000)
                        if path is not None:
                            mode = f'soft({soft_c})'
                            break

            if path is None:
                print(f'[{self.name}]   target bridge A* failed (mode strict/soft tried), sc kept', flush=True)
                # fall back to best snapshot + random tiny rip of 2 tracks along target corridor? keep simple:
                continue

            if mode.startswith('soft'):
                # IMPORTANT: do NOT call board.GetTracks() inside remove_colliding_tracks after Remove -> it computes to_del first then removes
                n_del = self.remove_colliding_tracks(path, nc)
            self.add_bridge(path, nc, net_obj)
            filler = pcbnew.ZONE_FILLER(self.board)
            filler.Fill(self.board.Zones())
            self.board.BuildConnectivity()
            # SaveBoard after mutations is native and safe
            pcbnew.SaveBoard(self.pcb_p, self.board)
            # Verify this candidate immediately (next loop iteration reloads fresh from self.pcb_p)
            rep_c = rb.run_kicad_drc(self.name)
            sc_c = sc_of(rep_c)
            print(f'[{self.name}]   mode={mode} removed={n_del} -> cand sc={sc_c}', flush=True)
            # If soft made things much worse (unconnected > best_sc[0] + 6), restore best snapshot for next round
            if sc_c[1] != 0 or sc_c[0] > best_sc[0] + 6:
                shutil.copy(best_snap, self.pcb_p)
            else:
                # continue from this candidate (it becomes self.pcb_p); update best if improved
                if sc_c[1] == 0 and sc_c[0] < best_sc[0]:
                    best_sc = sc_c; shutil.copy(self.pcb_p, best_snap)
            fail_mem[target_k] = 0

        shutil.copy(best_snap, self.pcb_p)
        self.prepare_and_fill()
        rep_f = rb.run_kicad_drc(self.name)
        print(f'[{self.name}] FINISH best_sc={sc_of(rep_f)}', flush=True)
        return sc_of(rep_f)[0] == 0 and sc_of(rep_f)[1] == 0


if __name__ == '__main__':
    names = sys.argv[1:] or ['mainboard']
    for nm in names:
        try:
            SoftFinish(nm).run_converge(max_rounds=35)
        except Exception:
            import traceback
            traceback.print_exc()
    sys.exit(0)
