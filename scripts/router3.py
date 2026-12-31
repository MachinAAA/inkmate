"""Component-union two-layer A* router with local rip-up & reroute.
Tracks connected components directly (Kruskal nearest-group-first + UF merging on pad touch).
Output: scripts/<board>_routes.json with net names on every track and via.
"""
import heapq
import json
import math
import os
import sys
import time
import traceback
from collections import defaultdict, deque

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from router2 import Router, PITCH

ROOT = r'D:/prowork/2026-12-29-20-39-26'


class UF:
    def __init__(self, n):
        self.p = list(range(n))

    def find(self, x):
        p = self.p
        while p[x] != x:
            p[x] = p[p[x]]
            x = p[x]
        return x

    def union(self, a, b):
        ra, rb = self.find(a), self.find(b)
        if ra != rb:
            self.p[rb] = ra
            return True
        return False


class ComponentRouter(Router):
    def setup_terminals(self):
        # Build flat terminal list with group-level metadata
        self.terms = []
        self.net_terms = defaultdict(list)
        self.pad_node_sets = {}
        self.term_xy = []
        for nn, plist in self.net_pads.items():
            stb = self.static_track_bad(plist[0]['net_code'])
            for p in plist:
                tid = len(self.terms)
                cells = self.pad_cells(p, stb)
                # Include exact pad interior cells even if track_obs static? pad_cells already cell_ok
                self.terms.append({'tid': tid, 'nn': nn, 'nc': p['net_code'], 'p': p, 'cells': cells})
                self.net_terms[nn].append(tid)
                self.pad_node_sets[tid] = set(cells)
                self.term_xy.append((p['x'], p['y']))
        self.T = len(self.terms)
        # Precompute pairwise distance within each net
        self.net_dists = {}
        for nn, tids in self.net_terms.items():
            d = {}
            for i, ta in enumerate(tids):
                for tb in tids[i + 1:]:
                    dist = math.hypot(self.term_xy[ta][0] - self.term_xy[tb][0], self.term_xy[ta][1] - self.term_xy[tb][1])
                    d[(ta, tb)] = dist
                    d[(tb, ta)] = dist
            self.net_dists[nn] = d

    def cells_of_link(self, trs, vias):
        HW = self.H * self.W
        nodes = set()
        for t in trs:
            L = 0 if t['layer'] == 'F.Cu' else 1
            off = 0 if L == 0 else HW
            pp = t['pts']
            for i in range(len(pp) - 1):
                xa, ya = self.to_gx(pp[i][0]), self.to_gy(pp[i][1])
                xb, yb = self.to_gx(pp[i + 1][0]), self.to_gy(pp[i + 1][1])
                steps = max(abs(xb - xa), abs(yb - ya), 1)
                for k in range(steps + 1):
                    gx = int(round(xa + (xb - xa) * k / steps))
                    gy = int(round(ya + (yb - ya) * k / steps))
                    if 0 <= gx < self.W and 0 <= gy < self.H:
                        nodes.add(off + gy * self.W + gx)
        for v in vias:
            gx, gy = self.to_gx(v['x']), self.to_gy(v['y'])
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    nx, ny = gx + dx, gy + dy
                    if 0 <= nx < self.W and 0 <= ny < self.H:
                        nodes.add(gy * self.W + nx)               # F.Cu via annulus
                        nodes.add(self.H * self.W + ny * self.W + nx)  # B.Cu via annulus
        return nodes

    def build_uf_from_links(self, links):
        uf = UF(self.T)
        # union pads sharing identical node cells (overlap physically) or same ref+num
        by_pin = {}
        for t in self.terms:
            key = (t['p']['ref'], str(t['p']['num']))
            if key in by_pin:
                uf.union(t['tid'], by_pin[key])
            else:
                by_pin[key] = t['tid']
        # index terminals by net for fast intersection
        for lk in links:
            nn = lk['nn']
            nds = lk['nodes']
            touched = [tid for tid in self.net_terms[nn] if self.pad_node_sets[tid] & nds]
            if len(touched) > 1:
                t0 = touched[0]
                for tj in touched[1:]:
                    uf.union(t0, tj)
        # Also merge groups whose terminals overlap via already overlapping pads of same net
        return uf

    def link_dict(self, nn, nc, trs, vias):
        tr_out = []
        for t in trs:
            tr_out.append({'layer': t['layer'], 'width': t['width'], 'pts': t['pts'], 'net': nn})
        via_out = [{'x': v['x'] if isinstance(v, dict) else v[0], 'y': v['y'] if isinstance(v, dict) else v[1],
                    'size': 0.6, 'drill': 0.3, 'net': nn} for v in vias]
        nds = self.cells_of_link(tr_out, via_out)
        return {'nn': nn, 'nc': nc, 'tracks': tr_out, 'vias': via_out, 'nodes': nds}

    def commit_route(self, tracks, vias, nc):
        vt = [(v['x'], v['y']) if isinstance(v, dict) else (v[0], v[1]) for v in vias]
        super().commit_route(tracks, vt, nc)

    def rebuild_dynamic_from_links(self, links):
        self.reset_dynamic()
        for lk in links:
            self.commit_route(lk['tracks'], lk['vias'], lk['nc'])

    def groups_info(self, uf):
        by_net_groups = defaultdict(lambda: defaultdict(list))
        for t in self.terms:
            by_net_groups[t['nn']][uf.find(t['tid'])].append(t['tid'])
        return by_net_groups

    def total_unconnected(self, uf):
        bg = self.groups_info(uf)
        return sum(max(0, len(g) - 1) for g in bg.values())

    def route_group_pair(self, nn, nc, tids_a, tids_b):
        src = []
        for t in tids_a:
            src.extend(self.terms[t]['cells'])
        dst = []
        for t in tids_b:
            dst.extend(self.terms[t]['cells'])
        src = list(set(src)); dst = list(set(dst))
        # representative target center = mean of terminals' positions (weighted toward nearest terminal to src centroid)
        if not src or not dst:
            return None
        # Pick target terminal position closest to any source terminal for tighter heuristic
        best_pair = None; best_d = 1e18
        for ta in tids_a[:20]:
            ax, ay = self.term_xy[ta]
            for tb in tids_b[:20]:
                bx, by = self.term_xy[tb]
                d = (ax - bx) ** 2 + (ay - by) ** 2
                if d < best_d:
                    best_d = d; best_pair = (ax, ay, bx, by)
        _, _, bx, by = best_pair
        gx_t, gy_t = self.to_gx(bx), self.to_gy(by)
        for vc, mx, wh in ((12.0, 60000, 1.15), (4.0, 100000, 1.3)):
            path = self.astar(src, dst, gx_t, gy_t, nc, via_cost=vc, max_expand=mx, w_heur=wh)
            if path is not None:
                # synthetic p_src/p_dst at nearest group terminals to endpoints of path? Use group centroids
                ax, ay = self.term_xy[tids_a[0]]
                # use actual closest pair coords for clean pad-center entry
                trs, vias = self.path_to_segments(path, {'x': best_pair[0], 'y': best_pair[1]},
                                                  {'x': best_pair[2], 'y': best_pair[3]})
                # path starts at a grid cell inside a group-A pad; best_pair[0,1] is one of group A pad centers (may differ slightly)
                # ensure first track segment starts at actual source path cell (already exact grid), and attach to pad by overlap:
                # overwrite first point with actual start grid cell of path to avoid off-pad long jump!
                HW = self.H * self.W
                n0 = path[0]; n0 = n0 if n0 < HW else n0 - HW
                gy0, gx0 = divmod(n0, self.W)
                sx_m, sy_m = self.to_x(gx0), self.to_y(gy0)
                nL = path[-1]; nL = nL if nL < HW else nL - HW
                gyl, gxl = divmod(nL, self.W)
                tx_m, ty_m = self.to_x(gxl), self.to_y(gyl)
                if trs:
                    trs[0]['pts'][0] = (sx_m, sy_m)
                    trs[-1]['pts'][-1] = (tx_m, ty_m)
                return trs, vias
        return None

    def group_pair_distance(self, ga, gb):
        d = self.net_dists_cur
        bd = 1e18
        for ta in ga[:40]:
            for tb in gb[:40]:
                dd = d.get((ta, tb), 1e18)
                if dd < bd:
                    bd = dd
        return bd

    def bfs_seen_cells(self, src_cells, nc, stb, vsb, cap=20000):
        HW = self.H * self.W
        W = self.W
        seen = set(src_cells)
        q = deque(src_cells)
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
            if self.via_ok(gy, gx, nc, vsb):
                nn = (HW if L == 0 else 0) + gy * W + gx
                if nn not in seen:
                    seen.add(nn); q.append(nn)
        return seen

    def kruskal_pass(self, links, uf, allowed_roots=None, route_new=True):
        """Try to merge groups via shortest group pairs. Appends new links to `links`.
        If allowed_roots is given, only merge pairs where at least one group root in pair (or affected terminals) intersects allowed_roots.
        Simpler: caller passes subset of (rootA, rootB) to attempt. Here we do global nearest-first over all distinct root pairs,
        optionally restricted to pairs involving `focus_roots`."""
        bg = self.groups_info(uf)
        for nn, gmap in bg.items():
            if len(gmap) <= 1:
                continue
            roots = list(gmap.keys())
            self.net_dists_cur = self.net_dists[nn]
            heap = []
            pairs = []
            for i in range(len(roots)):
                for j in range(i + 1, len(roots)):
                    ra, rb = roots[i], roots[j]
                    d = self.group_pair_distance(gmap[ra], gmap[rb])
                    pairs.append((d, ra, rb))
            pairs.sort(key=lambda x: x[0])
            max_pairs = 160 if nn == 'GND' else 90
            for d, ra, rb in pairs[:max_pairs]:
                heapq.heappush(heap, (d, ra, rb))
            while heap:
                d, ra0, rb0 = heapq.heappop(heap)
                # Refresh current groups for root ra0 / rb0 (roots may have merged; recompute groups of net nn)
                gmap_now = self.groups_info(uf).get(nn, {})
                # find roots of original group member terminals: ra0 was an old root -> uf.find(ra0)
                ra = uf.find(ra0); rb = uf.find(rb0)
                if ra == rb:
                    continue
                if focus_roots_global is not None and (uf.find(ra) not in focus_roots_global and uf.find(rb) not in focus_roots_global):
                    continue
                # Use all current members of groups ra and rb
                tids_a = gmap_now.get(ra, gmap.get(ra0, []))
                tids_b = gmap_now.get(rb, gmap.get(rb0, []))
                if not tids_a or not tids_b:
                    continue
                res = self.route_group_pair(nn, self.terms[tids_a[0]]['nc'], tids_a, tids_b)
                if res is None:
                    continue
                trs, vias = res
                lk = self.link_dict(nn, self.terms[tids_a[0]]['nc'], trs, vias)
                self.commit_route(lk['tracks'], lk['vias'], lk['nc'])
                links.append(lk)
                touched = [t for t in self.net_terms[nn] if self.pad_node_sets[t] & lk['nodes']]
                if touched:
                    t0 = touched[0]
                    for tj in touched[1:]:
                        uf.union(t0, tj)
        return uf

    def run(self, max_rounds=60):
        global focus_roots_global
        focus_roots_global = None
        t0 = time.time()
        self.setup_terminals()
        links = []
        self.reset_dynamic()
        uf = self.build_uf_from_links(links)
        self.kruskal_pass(links, uf)
        un = self.total_unconnected(uf)
        w, v = self.wire_vias(links)
        print(f'[{self.name}] Kruskal initial: unconnected_groups={un} links={len(links)} vias={v} wire={w:.0f}mm t={time.time()-t0:.1f}s', flush=True)

        best = (un, v, w, list(links))
        focus_roots_global = None
        stagn = 0
        prev_best_un = un

        for rd in range(max_rounds):
            if un == 0:
                break
            uf = self.build_uf_from_links(links)
            bg = self.groups_info(uf)
            # Find unrouted net groups; compute BFS around group roots to identify enclosing wall links
            rip_ids = set()
            focus_roots = set()
            candidates = []  # (nn, rootA, rootB, dist)
            un_root_groups = []
            for nn, gmap in bg.items():
                if len(gmap) <= 1:
                    continue
                roots = list(gmap.keys())
                # pick closest pairs
                for i in range(len(roots)):
                    for j in range(i + 1, len(roots)):
                        ga, gb = gmap[roots[i]], gmap[roots[j]]
                        bd = min(self.net_dists[nn].get((a, b), 1e18) for a in ga[:15] for b in gb[:15])
                        candidates.append((bd, nn, roots[i], roots[j], ga, gb))
            candidates.sort(key=lambda x: x[0] + (hash((x[1], round(x[0], 1), rd)) % 97) * 0.13)

            stb_cache = {}
            n_targets = min(len(candidates), 10)
            for ci in range(n_targets):
                bd, nn, ra, rb, ga, gb = candidates[ci]
                focus_roots.add(ra); focus_roots.add(rb)
                nc = self.terms[ga[0]]['nc']
                stb = self.static_track_bad(nc)
                vsb = self.static_via_bad(nc)
                src = []
                for t in ga[:8]:
                    src.extend(self.terms[t]['cells'])
                seen = self.bfs_seen_cells(src, nc, stb, vsb, cap=15000)
                # dilate seen by ~0.85mm (3 cells) to catch enclosing walls
                HW = self.H * self.W
                m0 = np.zeros((self.H, self.W), dtype=bool)
                m1 = np.zeros((self.H, self.W), dtype=bool)
                for nid in seen:
                    if nid < HW:
                        gy, gx = divmod(nid, self.W); m0[gy, gx] = True
                    else:
                        gy, gx = divmod(nid - HW, self.W); m1[gy, gx] = True
                d0 = m0.copy(); d1 = m1.copy()
                for dy in range(-3, 4):
                    for dx in range(-3, 4):
                        if dx == 0 and dy == 0:
                            continue
                        d0 |= np.roll(np.roll(m0, dy, axis=0), dx, axis=1)
                        d1 |= np.roll(np.roll(m1, dy, axis=0), dx, axis=1)
                # score each link by how many of its nodes fall in dilated region
                counts = []
                for li, lk in enumerate(links):
                    if lk['nn'] == nn:
                        # avoid ripping same-net link right next to group? Ripping same-net links is also fine, but prefer foreign walls
                        pass
                    # count nodes in dilated region
                    c = 0
                    for nid in lk['nodes']:
                        if nid < HW:
                            gy, gx = divmod(nid, self.W)
                            if d0[gy, gx]:
                                c += 1
                        else:
                            gy, gx = divmod(nid - HW, self.W)
                            if d1[gy, gx]:
                                c += 1
                    if c > 0:
                        wgt = 0.6 if lk['nn'] == nn else 1.0
                        counts.append((c * wgt + (hash((li, rd)) % 11), li))
                counts.sort(reverse=True)
                n_rip = 4 if rd % 3 != 2 else 7
                for _, li in counts[:n_rip]:
                    rip_ids.add(li)

            # Occasionally shake extra random links if stagnating
            if stagn >= 6:
                extra = [li for li in range(len(links)) if li not in rip_ids]
                import random
                random.Random(rd * 999 + 7).shuffle(extra)
                rip_ids.update(extra[:25])
                stagn = 0

            new_links = [lk for li, lk in enumerate(links) if li not in rip_ids]
            removed_links = [lk for li, lk in enumerate(links) if li in rip_ids]
            self.rebuild_dynamic_from_links(new_links)
            uf_new = self.build_uf_from_links(new_links)

            # Focused Kruskal: first connect the unconnected groups (including newly split groups from removed links)
            focus_roots_global = None  # allow all groups so split groups get reconnected cleanly
            self.kruskal_pass(new_links, uf_new)
            new_un = self.total_unconnected(uf_new)
            wn, vn = self.wire_vias(new_links)
            print(f'[{self.name}] round {rd:2d}: ripped={len(rip_ids):3d} unconn={new_un:3d} (prev {un}) links={len(new_links)} vias={vn} wire={wn:.0f}mm t={time.time()-t0:.1f}s', flush=True)

            # Acceptance: accept if un improves or equal (to diversify), reject & restore best if much worse
            if new_un <= un:
                links = new_links
                uf = uf_new
                un = new_un
            else:
                # partial restore: revert to old links half the time, else accept to escape local minima
                if rd % 2 == 0:
                    links = [lk for lk in links]  # keep original
                    self.rebuild_dynamic_from_links(links)
                    uf = self.build_uf_from_links(links)
                else:
                    links = new_links
                    uf = uf_new
                    un = new_un

            if (un, vn if un == best[1] else 0) < best[:3]:
                best = (un, self.wire_vias(links)[1], self.wire_vias(links)[0], list(links))
            if un < prev_best_un:
                prev_best_un = un; stagn = 0
            else:
                stagn += 1
            focus_roots_global = None

        # Save best links
        bun, bv, bw, blink = best
        out_tracks = []
        out_vias = []
        for lk in blink:
            out_tracks.extend(lk['tracks'])
            out_vias.extend(lk['vias'])
        json.dump({'tracks': out_tracks, 'vias': out_vias}, open(os.path.join(ROOT, 'scripts', f'{self.name}_routes.json'), 'w'), indent=1)
        print(f'[{self.name}] R3 BEST saved: unconnected_groups={bun} tracks={len(out_tracks)} vias={len(out_vias)} wire={bw:.0f}mm t={time.time()-t0:.1f}s', flush=True)

    def wire_vias(self, links):
        v = sum(len(lk['vias']) for lk in links)
        w = 0.0
        for lk in links:
            for t in lk['tracks']:
                for i in range(len(t['pts']) - 1):
                    w += math.hypot(t['pts'][i + 1][0] - t['pts'][i][0], t['pts'][i + 1][1] - t['pts'][i][1])
        return w, v


focus_roots_global = None


def focus_filter_ok(focus_roots, ra, rb):
    return True


if __name__ == '__main__':
    boards = sys.argv[1:] or ['mainboard']
    for b in boards:
        try:
            ComponentRouter(b).run(max_rounds=60)
        except Exception:
            traceback.print_exc()
    sys.exit(0)
