"""Closed-loop DRC rip-up & bridge on real KiCad PCB. Runs in KiCad Python (numpy + pcbnew)."""
import json
import math
import os
import random
import shutil
import sys
import time
from collections import Counter, deque

import numpy as np
import pcbnew

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import repair_board as rb

ROOT = rb.ROOT


class RipupBridge(rb.BoardRepairer):
    def bfs_seen(self, src, nc, stb, cap=22000):
        HW = self.H * self.W
        W = self.W
        seen = set(src)
        q = deque(src)
        steps = 0
        while q and steps < cap:
            cur = q.popleft(); steps += 1
            L = 0 if cur < HW else 1
            gy, gx = divmod(cur if L == 0 else cur - HW, W)
            off = 0 if L == 0 else HW
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                nx, ny = gx + dx, gy + dy
                if nx < 0 or ny < 0 or nx >= W or ny >= self.H:
                    continue
                nn = off + ny * W + nx
                if nn not in seen and self.cell_ok(L, ny, nx, nc, stb):
                    seen.add(nn); q.append(nn)
            if self.via_ok(gy, gx, nc, self.static_via_bad(nc)):
                nn = (HW if L == 0 else 0) + gy * W + gx
                if nn not in seen:
                    seen.add(nn); q.append(nn)
        return seen

    def repair_with_ripup(self, max_iters=35):
        bdir = self.bdir
        best_snap = os.path.join(ROOT, 'scripts', f'{self.name}_best_rip.pcb')
        # Prepare clean current board once and save
        self.prepare_and_fill()
        rep = rb.run_kicad_drc(self.name)
        def score_of(rep):
            errs = sum(1 for x in rep.get('violations', []) if x.get('severity') == 'error')
            return (len(rep.get('unconnected_items', [])), errs, len(rep.get('schematic_parity', [])))
        best_sc = score_of(rep)
        shutil.copy(self.pcb_p, best_snap)
        rng = random.Random(20261230)
        del_freq = {}  # uuid -> times deleted to avoid hammering same spot

        for it in range(max_iters):
            t0 = time.time()
            # Start from best snapshot most of the time (explore from best)
            if it > 0:
                shutil.copy(best_snap, self.pcb_p)
            self.prepare_and_fill()
            rep = rb.run_kicad_drc(self.name)
            sc = score_of(rep)
            if sc[0] == 0 and sc[1] == 0 and sc[2] == 0:
                print(f'[{self.name}] iter {it} FULL CLEAN DRC (0 error, 0 unconnected, parity 0)!', flush=True)
                shutil.copy(self.pcb_p, self.pcb_p + '.final_bak')
                return True

            # Remove track/via items causing DRC errors
            to_del_for_err = set()
            for e in rep.get('violations', []):
                if e.get('severity') == 'error':
                    for it2 in e.get('items', []):
                        to_del_for_err.add(it2.get('uuid'))
            uuid_map = {}
            tracks_by_id = []
            for t in self.board.GetTracks():
                uuid_map[t.m_Uuid.AsString()] = t
                tracks_by_id.append(t)
            removed_err = 0
            for uid in to_del_for_err:
                obj = uuid_map.get(uid)
                if isinstance(obj, (pcbnew.PCB_TRACK, pcbnew.PCB_VIA)):
                    self.board.Remove(obj)
                    removed_err += 1

            for fp in self.board.GetFootprints():
                for p in fp.Pads():
                    uuid_map[p.m_Uuid.AsString()] = p

            self.build_static_geometry()
            self.build_dynamic()

            un = rep.get('unconnected_items', [])
            # Shuffle order of target unconnected slightly after sorting by distance bucket so retries explore different choices
            def udist(u):
                ps = [it2.get('pos', {'x': 0, 'y': 0}) for it2 in u.get('items', [])[:2]]
                return math.hypot(ps[0]['x'] - ps[1]['x'], ps[0]['y'] - ps[1]['y']) if len(ps) == 2 else 999.0
            # random priority bucket (within 5mm bands randomize)
            un_sorted = sorted(un, key=lambda u: (round(udist(u) / 5.0), rng.random()))

            bridged = 0
            rip_added_fail = 0
            removed_for_rip_uuids = set()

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
                    continue
                net_obj = self.net_obj_by_nc.get(nc)
                if net_obj is None:
                    continue
                stb = self.static_track_bad(nc)
                src = self.item_cells(o0, it0, nc, stb)
                dst = self.item_cells(o1, it1, nc, stb)
                p1 = it1.get('pos', {'x': self.gx0, 'y': self.gy0})
                gx_t, gy_t = int(round((p1['x'] - self.gx0) / rb.PITCH)), int(round((p1['y'] - self.gy0) / rb.PITCH))
                path = None
                if src and dst:
                    path = self.astar(src, dst, gx_t, gy_t, nc, rb.VIA_COST_DEFAULT, 1.15, 70000)
                    if path is None:
                        path = self.astar(src, dst, gx_t, gy_t, nc, 4.0, 1.3, 100000)
                if path is not None:
                    self.add_bridge(path, nc, net_obj)
                    bridged += 1
                    continue

                # Rip-up wall around src pocket and retry
                seen = self.bfs_seen(src, nc, stb, cap=25000)
                # dilate mask of seen by 3 cells (~0.75mm)
                m0 = np.zeros((self.H, self.W), dtype=bool)
                m1 = np.zeros((self.H, self.W), dtype=bool)
                HW = self.H * self.W
                for nid in seen:
                    if nid < HW:
                        gy, gx = divmod(nid, self.W); m0[gy, gx] = True
                    else:
                        gy, gx = divmod(nid - HW, self.W); m1[gy, gx] = True
                d0 = m0.copy(); d1 = m1.copy()
                for dy in range(-3, 4):
                    for dx in range(-3, 4):
                        if dx or dy:
                            d0 |= np.roll(np.roll(m0, dy, axis=0), dx, axis=1)
                            d1 |= np.roll(np.roll(m1, dy, axis=0), dx, axis=1)
                # Candidate foreign tracks overlapping dilated pocket boundary
                cand_tracks = []
                for tr in tracks_by_id:
                    if tr.m_Uuid.AsString() in removed_for_rip_uuids:
                        continue
                    tnc = int(tr.GetNetCode())
                    if tnc == nc:
                        continue
                    if isinstance(tr, pcbnew.PCB_VIA):
                        continue  # prefer removing plain track segments over vias (easier to bridge back)
                    if tr.GetLayer() not in (pcbnew.F_Cu, pcbnew.B_Cu):
                        continue
                    # check if track midpoint or endpoints fall near dilated pocket
                    s, e = tr.GetStart(), tr.GetEnd()
                    mx, my = (s.x + e.x) / 2e6, (s.y + e.y) / 2e6
                    gx = int(round((mx - self.gx0) / rb.PITCH))
                    gy = int(round((my - self.gy0) / rb.PITCH))
                    hit = False
                    if 0 <= gx < self.W and 0 <= gy < self.H:
                        if d0[gy, gx] or d1[gy, gx]:
                            hit = True
                    if not hit:
                        # check start/end too
                        for pt in (s, e):
                            px_, py_ = int(round((pt.x/1e6 - self.gx0)/rb.PITCH)), int(round((pt.y/1e6 - self.gy0)/rb.PITCH))
                            if 0 <= px_ < self.W and 0 <= py_ < self.H and (d0[py_, px_] or d1[py_, px_]):
                                hit = True; break
                    if hit:
                        uid = tr.m_Uuid.AsString()
                        length = math.hypot(s.x - e.x, s.y - e.y) / 1e6
                        freq_pen = del_freq.get(uid, 0) * 8.0
                        # prefer medium/long segments (big opening in wall), penalize tiny stubs (<0.8mm) and frequently deleted
                        if length < 0.6:
                            continue
                        sc_ = min(length, 8.0) - freq_pen + rng.random() * 6.0
                        cand_tracks.append((sc_, tr, uid))
                cand_tracks.sort(key=lambda x: x[0], reverse=True)
                n_del = min(len(cand_tracks), 3 if it % 3 != 2 else 6)
                to_remove = [tr for _, tr, uid in cand_tracks[:n_del]]
                uids_rm = [uid for _, _, uid in cand_tracks[:n_del]]
                if not to_remove:
                    rip_added_fail += 1
                    continue
                for tr in to_remove:
                    self.board.Remove(tr)
                    removed_for_rip_uuids.add(tr.m_Uuid.AsString())
                for uid in uids_rm:
                    del_freq[uid] = del_freq.get(uid, 0) + 1
                # rebuild dynamic obstacles without removed tracks (and any failed bridges remain valid)
                self.build_dynamic()
                stb = self.static_track_bad(nc)
                src = self.item_cells(o0, it0, nc, stb)
                dst = self.item_cells(o1, it1, nc, stb)
                path = self.astar(src, dst, gx_t, gy_t, nc, 6.0, 1.2, 110000) if (src and dst) else None
                if path is not None:
                    self.add_bridge(path, nc, net_obj)
                    bridged += 1
                else:
                    rip_added_fail += 1

            # refill zones & save to best candidate then evaluate next iteration via snapshot decision
            filler = pcbnew.ZONE_FILLER(self.board)
            filler.Fill(self.board.Zones())
            self.board.BuildConnectivity()
            cand_p = self.pcb_p
            tmp_cand = os.path.join(ROOT, 'scripts', f'{self.name}_cand.pcb')
            pcbnew.SaveBoard(tmp_cand, self.board)
            # Evaluate candidate DRC quickly
            write_pro_tmp = self.pcb_p
            # run DRC on tmp_cand by copying temporarily? kicad-cli drc works on any path but parity uses project dir
            # safer: save to self.pcb_p then run DRC, and restore best_snap from best copy if worse
            pcbnew.SaveBoard(self.pcb_p, self.board)
            rep2 = rb.run_kicad_drc(self.name)
            sc2 = score_of(rep2)
            if (sc2[0], sc2[1], sc2[2]) < (best_sc[0], best_sc[1], best_sc[2]):
                best_sc = sc2
                shutil.copy(self.pcb_p, best_snap)
            print(f'[{self.name}] iter {it:2d}: best_sc(un,err,par)={best_sc} cand_sc={sc2} bridged={bridged} rip_no_path={rip_added_fail} removed_for_rip={len(removed_for_rip_uuids)} err_del={removed_err} t={time.time()-t0:.1f}s', flush=True)

        # restore best snapshot and fill/save to final pcb_p
        shutil.copy(best_snap, self.pcb_p)
        self.prepare_and_fill()
        rep_f = rb.run_kicad_drc(self.name)
        print(f'[{self.name}] RIPUP DONE best_sc={score_of(rep_f)}', flush=True)
        return score_of(rep_f)[0] == 0 and score_of(rep_f)[1] == 0


if __name__ == '__main__':
    try:
        RipupBridge('mainboard').repair_with_ripup(max_iters=40)
    except Exception:
        import traceback
        traceback.print_exc()
    sys.exit(0)
