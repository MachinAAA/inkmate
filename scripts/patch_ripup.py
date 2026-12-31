p = 'scripts/router2.py'
src = open(p, encoding='utf-8').read()
i0 = src.index("    def route_all(self, max_passes=28):")
i1 = src.index("if __name__ == '__main__':")

new_block = r'''    def _bfs_seen(self, src, nc, stb, vsb, cap=40000):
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
                wall = core_grid[0][d0] + core_grid[1][d1]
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


'''
src = src.replace('import heapq\n', 'import heapq\nfrom collections import deque as collections_deque\n')
open(p, 'w', encoding='utf-8').write(src[:i0] + new_block + src[i1:])
print('patched selective rip-up router OK')
