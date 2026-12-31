p = 'scripts/router2.py'
src = open(p, encoding='utf-8').read()

# 1. Weighted A* support in signature and h value
src = src.replace(
    "def astar(self, src_cells, goal_cells, gx_t, gy_t, nc, via_cost=32.0, max_expand=60000):",
    "def astar(self, src_cells, goal_cells, gx_t, gy_t, nc, via_cost=32.0, max_expand=60000, w_heur=1.3):"
)
src = src.replace(
    "heapq.heappush(heap, (h_fn(s), 0.0, s))",
    "heapq.heappush(heap, (w_heur * h_fn(s), 0.0, s))"
)
src = src.replace(
    "heapq.heappush(heap, (ng + h_fn(nn), ng, nn))",
    "heapq.heappush(heap, (ng + w_heur * h_fn(nn), ng, nn))"
)
# also guard empty src/dst in astar (already there)

# 2. Add pad_cells caching wrapper & replace route_all with multi-pass rip-up & reroute
i0 = src.index("    # ---------- MST & net routing ----------")
i1 = src.index("if __name__ == '__main__':")

new_block = r'''    # ---------- MST & net routing ----------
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

    def route_all(self, max_passes=28):
        import random
        t0 = time.time()
        self._pc_cache = {}
        # Precompute MST edges per net (indexed by (nn, ai, bi))
        net_data = {}
        all_edge_keys = []
        for nn, plist in self.net_pads.items():
            edges = self.mst_edges(plist)
            net_data[nn] = {'plist': plist, 'edges': edges, 'nc': plist[0]['net_code'],
                            'span': sum(e[2] for e in edges)}
            for ei, (ai, bi, ln) in enumerate(edges):
                all_edge_keys.append((nn, ei))
        # Precompute pad cells for every pad once (static per net)
        for nn, nd in net_data.items():
            for p in nd['plist']:
                self.pad_cells_cached(p)

        # Order non-GND edges and GND edges
        non_gnd_edges = [k for k in all_edge_keys if k[0] != 'GND']
        gnd_edges = [k for k in all_edge_keys if k[0] == 'GND']
        base_non_gnd_sorted = sorted(non_gnd_edges, key=lambda k: net_data[k[0]]['edges'][k[1]][2])
        base_gnd_sorted = sorted(gnd_edges, key=lambda k: net_data[k[0]]['edges'][k[1]][2])

        best = None  # (fail_count, total_wire, tracks, vias, failed_keys)
        failed_prev = set()
        rng = random.Random(20261229)

        for it in range(max_passes):
            self.reset_dynamic()
            tracks = []
            vias = []
            failed_keys = []

            # Edge ordering: previously failed edges first (shortest first), then random-jittered non-GND, then GND
            if it == 0:
                ordered_non_gnd = base_non_gnd_sorted
            else:
                pr = set(failed_prev)
                fg = [k for k in base_non_gnd_sorted if k in pr]
                bg = [k for k in non_gnd_edges if k not in pr]
                fg.sort(key=lambda k: net_data[k[0]]['edges'][k[1]][2] + rng.random() * 4.0)
                bg.sort(key=lambda k: net_data[k[0]]['edges'][k[1]][2] + rng.random() * 18.0)
                ordered_non_gnd = fg + bg
            # GND: previously failed GND edges early in GND group, then rest
            fg_g = [k for k in base_gnd_sorted if k in failed_prev]
            bg_g = [k for k in base_gnd_sorted if k not in failed_prev]
            rng.shuffle(bg_g)
            ordered_gnd = fg_g + sorted(bg_g, key=lambda k: net_data[k[0]]['edges'][k[1]][2] + rng.random() * 20.0)

            ordered = ordered_non_gnd + ordered_gnd
            ok_cnt = 0
            for nn, ei in ordered:
                nd = net_data[nn]
                plist = nd['plist']
                ai, bi, elen = nd['edges'][ei]
                pa, pb = plist[ai], plist[bi]
                src = self.pad_cells_cached(pa)
                dst = self.pad_cells_cached(pb)
                if not src or not dst:
                    failed_keys.append((nn, ei))
                    continue
                gx_t, gy_t = self.to_gx(pb['x']), self.to_gy(pb['y'])
                path = self.astar(src, dst, gx_t, gy_t, nd['nc'], via_cost=24.0, max_expand=35000, w_heur=1.3)
                if path is None:
                    path = self.astar(src, dst, gx_t, gy_t, nd['nc'], via_cost=10.0, max_expand=55000, w_heur=1.6)
                if path is None:
                    failed_keys.append((nn, ei))
                    continue
                trs, vias = self.path_to_segments(path, pa, pb)
                self.commit_route(trs, vias, nd['nc'])
                tracks.extend(trs)
                vias.extend(vias)
                ok_cnt += 1

            wire_mm = sum(sum(math.hypot(t['pts'][j+1][0]-t['pts'][j][0], t['pts'][j+1][1]-t['pts'][j][1])
                               for j in range(len(t['pts'])-1)) for t in tracks)
            fail_cnt = len(failed_keys)
            print(f'[{self.name}] pass {it:2d}: routed={ok_cnt}/{len(ordered)} fail_edges={fail_cnt} vias={len(vias)} wire={wire_mm:.0f}mm t={time.time()-t0:.1f}s', flush=True)

            score = fail_cnt
            if best is None or score < best[0] or (score == best[0] and (len(vias), wire_mm) < (best[3] and len(best[3]) or 0, best[1])):
                best = (fail_cnt, wire_mm, list(tracks), list(vias), list(failed_keys))
            failed_prev = set(failed_keys)
            if fail_cnt == 0:
                # Keep going a couple more passes to reduce wire/vias? Already 0 fail -> can break early for speed
                if it >= 2 or best[0] == 0:
                    break

        bf, bw, btracks, bvias, bfailed = best
        out = {'tracks': btracks, 'vias': bvias}
        json.dump(out, open(os.path.join(ROOT, 'scripts', f'{self.name}_routes.json'), 'w'), indent=1)
        failed_info = []
        for nn, ei in bfailed:
            ai, bi, _ = net_data[nn]['edges'][ei]
            pa, pb = net_data[nn]['plist'][ai], net_data[nn]['plist'][bi]
            failed_info.append({'net': nn, 'pa': [pa['x'], pa['y']], 'pb': [pb['x'], pb['y']]})
        json.dump(failed_info, open(os.path.join(ROOT, 'scripts', f'{self.name}_failed_edges.json'), 'w'), indent=1)
        print(f'[{self.name}] BEST routing saved: tracks={len(btracks)} vias={len(bvias)} failed_mst_edges={bf} wire={bw:.0f}mm total_t={time.time()-t0:.1f}s', flush=True)


'''
open(p, 'w', encoding='utf-8').write(src[:i0] + new_block + src[i1:])
print('patched router2.py OK')
