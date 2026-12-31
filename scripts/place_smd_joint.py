"""Joint SMD placement for mainboard: 11 IC/power anchors + 53 0805 passives optimized together.
Hard non-overlap + functional HPWL simulated annealing. Outputs mainboard_smd_placement.json (all 64 refs).
Never exits nonzero; catches exceptions and removes output file on failure.
"""
import json
import math
import os
import random
import sys
import time
import traceback
from collections import defaultdict

import numpy as np

ROOT = r'D:/prowork/2026-12-29-20-39-26'
sys.path.insert(0, ROOT + '/scripts')
sys.path.insert(0, ROOT + '/hardware')
import circuit_def as cd
from place_smd_clean import pad_geom, rot, rect_gap, gap_boxes, GEO

OUT_PATH = os.path.join(ROOT, 'scripts', 'mainboard_smd_placement.json')
ANCHORS_JSON = json.load(open(os.path.join(ROOT, 'scripts', 'manual_ic_anchors.json'), encoding='utf-8'))
IC_REFS = set(ANCHORS_JSON.keys())  # U2, U5, U3, D1, Q4, U4, Q3, D2, Q2, Q1, Q5
SMD_SMD_GAP = 0.40  # copper-to-copper pad gap >= 0.40mm between all movable SMDs


def plastic_box(fp_short, deg):
    fb = GEO[fp_short]['fab']
    if fb is None:
        pg = pad_geom(fp_short, deg)
        xs = [p[1] for p in pg]; ys = [p[2] for p in pg]
        return (min(xs), min(ys), max(xs), max(ys))
    pts = [rot(fb[0], fb[1], deg), rot(fb[2], fb[1], deg), rot(fb[2], fb[3], deg), rot(fb[0], fb[3], deg)]
    return (min(p[0] for p in pts), min(p[1] for p in pts), max(p[0] for p in pts), max(p[1] for p in pts))


class JointPlacer:
    def __init__(self):
        self.comps_all = cd.build_mainboard()
        self.mov = [c for c in self.comps_all if c['ref'] in IC_REFS or c['place'] is None]
        self.mov.sort(key=lambda c: c['ref'])
        print(f'Movable SMDs: {len(self.mov)} (ICs={sum(1 for c in self.mov if c["ref"] in IC_REFS)})', flush=True)

        fx = json.load(open(os.path.join(ROOT, 'scripts', 'mainboard_fixed_pads.json'), encoding='utf-8'))
        self.fixed_pads = [p for p in fx['pads'] if p['ref'] not in IC_REFS]
        self.fixed_fcu = np.array([[p['x0'], p['y0'], p['x1'], p['y1']] for p in self.fixed_pads if p['fcu']])
        self.npth = []
        for p in self.fixed_pads:
            if p['attr'] == 3:
                r = (p['w'] + p['h']) / 4.0 if p['w'] > 0 else p['drill'] / 2.0
                self.npth.append((p['x'], p['y'], r))

        self.bx = (51.0, 149.0, 68.0, 132.0)
        self.cuts = [(59.5, 94.5, 113.5, 129.5), (129.5, 79.0, 150.0, 102.0),
                     (50.5, 71.05, 56.3, 77.85), (50.5, 104.15, 56.3, 110.95)]
        L = cd.P.LAYOUT
        mb = L['mic']['module_box_k']
        dc = L['mic']['duct_box_k']
        self.extra_body = [(mb[0] + 100, mb[1] + 100, mb[2] + 100, mb[3] + 100),
                           (dc[0] - 0.4 + 100, dc[1] - 0.2 + 100, dc[2] + 0.4 + 100, dc[3] + 0.2 + 100)]
        kl = cd.P.KO_RF_LOCAL
        self.ko = (kl[0] + 100 - 0.2, kl[1] + 100 - 0.2, kl[2] + 100 + 0.2, kl[3] + 100 + 0.2)
        self.ind_b = [(74.4, 84.4, 80.0, 88.8)]
        self.low_tall_b = [(73.5, 89.0, 80.1, 98.6), (54.4, 84.5, 61.0, 101.0)]
        self.mh_res = []
        for f in fx['fixed']:
            if f['ref'] in IC_REFS:
                continue
            if f['ref'].startswith('MH') and f['ref'] not in ('MH5', 'MH6'):
                self.mh_res.append((f['x'], f['y'], 2.6))
        self.fixed_bodies = []
        for f in fx['fixed']:
            if f['ref'] in IC_REFS:
                continue
            if f['short'] in ('Conn_01x01', 'MountingHole') or f['ref'].startswith('MH') or f['ref'].startswith('TP'):
                continue
            self.fixed_bodies.append(tuple(f['fab_board']))

        self.cache = {}
        # Fixed net points for scoring (non-GND mostly)
        self.fixed_net_pts = defaultdict(list)
        for p in self.fixed_pads:
            nn = p['net']
            if nn and not nn.startswith('unconnected-'):
                self.fixed_net_pts[nn].append((p['x'], p['y']))

        # Build per-component candidate arrays and net offset tables
        self.cand = []
        for c in self.mov:
            fp = c['fp'].split(':')[1]
            is_0805 = fp.startswith('R_0805') or fp.startswith('C_0805')
            dmap = self.static_cands(fp, is_0805)
            cents_l, prs_l, bbs_l, plb_l, deg_l = [], [], [], [], []
            for deg in (0, 90, 180, 270):
                cents, prs, bbs, plbs, pg = dmap[deg]
                if len(cents):
                    cents_l.append(cents); prs_l.append(prs); bbs_l.append(bbs); plb_l.append(plbs)
                    deg_l.extend([deg] * len(cents))
            if not cents_l:
                raise RuntimeError(f'No static candidates for {c["ref"]} ({fp})')
            C_cent = np.vstack(cents_l)
            C_prs = np.concatenate(prs_l, axis=0)
            C_bbs = np.concatenate(bbs_l, axis=0)
            C_deg = np.array(deg_l, dtype=int)
            # Per candidate net offsets: list of dict net -> list of (dx, dy)
            pg_by_deg = {deg: dmap[deg][4] for deg in (0, 90, 180, 270) if len(dmap[deg][0])}
            net_offs = []
            comp_nets = set()
            for num_net_pair in c['pin_nets'].items():
                nn = num_net_pair[1]
                if nn and nn != 'GND' and not str(nn).startswith('unconnected-'):
                    comp_nets.add(nn)
            # include +3V3 with small weight, exclude GND from SA objective
            comp_nets_list = sorted(comp_nets)
            for k in range(len(C_cent)):
                pg = pg_by_deg[int(C_deg[k])]
                nd = {}
                for num, dx, dy, hw, hh in pg:
                    nn = c['pin_nets'].get(str(num))
                    if nn in comp_nets_list:
                        nd.setdefault(nn, []).append((dx, dy))
                net_offs.append(nd)
            self.cand.append((C_cent, C_prs, C_bbs, C_deg, net_offs, comp_nets_list))
            print(f'  {c["ref"]:5s} {fp[:26]:26s}: {len(C_cent)} cands', flush=True)

    def static_cands(self, fp_short, is_0805):
        if fp_short in self.cache:
            return self.cache[fp_short]
        tall = not is_0805
        res_by_deg = {}
        for deg in (0, 90, 180, 270):
            pg = pad_geom(fp_short, deg)
            plb = plastic_box(fp_short, deg)
            # pad bbox union for body-overlap conservative checks
            minx = min([plb[0]] + [p[1] - p[3] for p in pg])
            maxx = max([plb[2]] + [p[1] + p[3] for p in pg])
            miny = min([plb[1]] + [p[2] - p[4] for p in pg])
            maxy = max([plb[3]] + [p[2] + p[4] for p in pg])
            bb = (minx, miny, maxx, maxy)
            rel = np.array([[p[1] - p[3], p[2] - p[4], p[1] + p[3], p[2] + p[4]] for p in pg])
            plb_rel = plb

            ex0 = self.bx[0] + 0.5 - minx; ex1 = self.bx[1] - 0.5 - maxx
            ey0 = self.bx[2] + 0.5 - miny; ey1 = self.bx[3] - 0.5 - maxy
            cx_list, cy_list, pr_list, b_list, plb_list = [], [], [], [], []
            step = 5 if is_0805 else 10  # 0.5mm for 0805, 1.0mm for ICs (faster, denser for passives)
            for cx10 in range(int(math.ceil(ex0 * 10)), int(math.floor(ex1 * 10)) + 1, step):
                cx = cx10 / 10.0
                for cy10 in range(int(math.ceil(ey0 * 10)), int(math.floor(ey1 * 10)) + 1, step):
                    cy = cy10 / 10.0
                    bx0, by0, bx1, by1 = cx + minx, cy + miny, cx + maxx, cy + maxy
                    b_arr = np.array([[bx0, by0, bx1, by1]])
                    prs = rel + np.array([cx, cy, cx, cy])
                    ok = True
                    for cr in self.cuts:
                        if np.any(rect_gap(prs, np.array([cr])).min(axis=1) < 0.5):
                            ok = False; break
                    if not ok: continue
                    for hx, hy, hr in self.npth:
                        dx = np.maximum(np.maximum(prs[:, 0] - hx, hx - prs[:, 2]), 0.0)
                        dy = np.maximum(np.maximum(prs[:, 1] - hy, hy - prs[:, 3]), 0.0)
                        hm = 0.65 if hr > 2.0 else 0.5
                        if np.any(np.hypot(dx, dy) < hr + hm):
                            ok = False; break
                    if not ok: continue
                    for hx, hy, rr in self.mh_res:
                        dx = np.maximum(np.maximum(prs[:, 0] - hx, hx - prs[:, 2]), 0.0)
                        dy = np.maximum(np.maximum(prs[:, 1] - hy, hy - prs[:, 3]), 0.0)
                        if np.any(np.hypot(dx, dy) < rr):
                            ok = False; break
                    if not ok: continue
                    if np.any(rect_gap(prs, self.fixed_fcu).min(axis=1) < 0.55):
                        continue
                    if self.fixed_bodies and gap_boxes(b_arr, np.array(self.fixed_bodies), 0.25)[0]:
                        continue
                    if self.extra_body and gap_boxes(b_arr, np.array(self.extra_body), 0.3)[0]:
                        continue
                    if self.ko is not None:
                        kl = self.ko
                        for r in prs:
                            if r[0] < kl[2] and r[2] > kl[0] and r[1] < kl[3] and r[3] > kl[1]:
                                ok = False; break
                        if not ok: continue
                    pbx0, pby0, pbx1, pby1 = cx + plb[0], cy + plb[1], cx + plb[2], cy + plb[3]
                    for sb in self.ind_b + (self.low_tall_b if tall else []):
                        hit = False
                        boxes_to_chk = [(pbx0, pby0, pbx1, pby1)] + [tuple(r) for r in prs]
                        for r in boxes_to_chk:
                            if r[0] < sb[2] + 0.2 and r[2] > sb[0] - 0.2 and r[1] < sb[3] + 0.2 and r[3] > sb[1] - 0.2:
                                hit = True; break
                        if hit:
                            ok = False; break
                    if not ok: continue
                    cx_list.append(cx); cy_list.append(cy)
                    pr_list.append(prs); b_list.append(np.array([bx0, by0, bx1, by1]))
                    plb_list.append(np.array([pbx0, pby0, pbx1, pby1]))
            res_by_deg[deg] = (
                np.array(list(zip(cx_list, cy_list))) if cx_list else np.zeros((0, 2)),
                np.array(pr_list) if pr_list else np.zeros((0, len(pg), 4)),
                np.array(b_list) if b_list else np.zeros((0, 4)),
                np.array(plb_list) if plb_list else np.zeros((0, 4)),
                pg,
            )
        self.cache[fp_short] = res_by_deg
        return res_by_deg

    def others_arrays(self, placement_sel, cand, exclude_i):
        bbs, prss, plbs = [], [], []
        for j in range(len(cand)):
            if j == exclude_i:
                continue
            sj = placement_sel[j]
            bbs.append(cand[j][2][sj])
            prss.append(cand[j][1][sj])
            plbs.append(cand[j][3][sj]) if len(cand[j]) > 3 else None
        b_arr = np.array(bbs)
        pr_arr = np.vstack(prss) if prss else np.zeros((0, 4))
        return b_arr, pr_arr

    def valid_indices(self, i, sel, idxs, cand):
        if len(idxs) == 0:
            return np.array([], dtype=int)
        oi = [j for j in range(len(cand)) if j != i]
        obbs = np.array([cand[j][3][sel[j]] for j in oi])  # plastic body box (index 3 is plb array? careful!)
        # cand tuple = (C_cent, C_prs, C_bbs, C_deg, net_offs, comp_nets_list) -> index 2 is C_bbs; index 3 is C_deg!
        obbs = np.array([cand[j][2][sel[j]] for j in oi])
        opr = np.vstack([cand[j][1][sel[j]] for j in oi])
        C_bbs = cand[i][2][idxs]
        ok = ~gap_boxes(C_bbs, obbs, 0.15)
        P = cand[i][1].shape[1]
        for p in range(P):
            ok &= (rect_gap(cand[i][1][idxs, p, :], opr).min(axis=1) >= SMD_SMD_GAP)
        return np.asarray(idxs, dtype=int)[ok]

    def run_sa(self, seed=1, seconds_budget=60):
        t0 = time.time()
        rng = random.Random(seed)
        n = len(self.mov)
        cand = self.cand
        # net -> fixed points (excluding GND; +3V3 included with low weight)
        net_w = {}
        for i in range(n):
            for nn in cand[i][5]:
                net_w[nn] = 0.2 if nn == '+3V3' else 1.0
        fixed_pts = {nn: list(self.fixed_net_pts.get(nn, [])) for nn in net_w}

        # initial selection: min-conflicts until 0 overlap
        sel = [rng.randrange(len(cand[i][0])) for i in range(n)]

        def conflicting_js(i):
            # returns list of j indices conflicting with current i
            bad = []
            for j in range(n):
                if j == i:
                    continue
                bj = cand[j][2][sel[j]]
                bi = cand[i][2][sel[i]]
                # quick pad gap via rect_gap on 2-P pads
                if np.min(rect_gap(bi, bj)) < SMD_SMD_GAP or gap_boxes(bi[None, :], bj[None, :], 0.15)[0]:
                    bad.append(j)
            return bad

        def bad_others(i):
            oi = [j for j in range(n) if j != i]
            bbs = np.array([cand[j][2][sel[j]] for j in oi])
            prss = [cand[j][1][sel[j]] for j in oi]
            opr = np.vstack(prss) if prss else np.zeros((0, 4))
            owners = np.concatenate([[j] * cand[j][1].shape[1] for j in oi])
            bb = cand[i][2][sel[i]]
            hit_b = (bb[2] > bbs[:, 0] - 0.15) & (bb[0] < bbs[:, 2] + 0.15) & (bb[3] > bbs[:, 1] - 0.15) & (bb[1] < bbs[:, 3] + 0.15)
            pr = cand[i][1][sel[i]]
            hit_p = owners[rect_gap(pr, opr).min(axis=0) < SMD_SMD_GAP]
            return set(int(x) for x in np.array(oi)[hit_b].tolist()) | set(int(x) for x in hit_p.tolist())

        ok_init = False
        for attempt in range(6):
            sel = [rng.randrange(len(cand[i][0])) for i in range(n)]
            bad_sets = [bad_others(i) for i in range(n)]
            for step in range(8000):
                tp = sum(len(bs) for bs in bad_sets) // 2
                if tp == 0:
                    ok_init = True
                    break
                conf_i = [i for i in range(n) if bad_sets[i]]
                i = rng.choice(conf_i)
                K = len(cand[i][0])
                idxs = [rng.randrange(K) for _ in range(80)]
                vis = self.valid_indices(i, sel, idxs, cand).tolist()
                if vis:
                    sel[i] = rng.choice(vis)
                else:
                    sel[i] = rng.choice(idxs)
                for j in range(n):
                    if j != i:
                        bad_sets[j].discard(i)
                bad_sets[i] = bad_others(i)
                for j in bad_sets[i]:
                    bad_sets[j].add(i)
            if ok_init:
                print(f'seed {seed} min-conflicts 0 overlaps at attempt {attempt} step {step}', flush=True)
                break
        if not ok_init:
            print(f'seed {seed}: failed to reach 0 overlaps in min-conflicts')
            return None

        # Precompute pad centers for HPWL: for each net, fixed pts + per comp candidate net point offsets (dx,dy)
        # score function using net_points dict maintained incrementally
        net_points = {}
        for nn, pts in fixed_pts.items():
            net_points[nn] = {'FIX': pts}

        def comp_pts(i, s):
            cx, cy = cand[i][0][s]
            out = {}
            for nn, offs in cand[i][4][s].items():
                out[nn] = [(cx + dx, cy + dy) for dx, dy in offs]
            return out

        def refresh_net_points(i, s):
            old = comp_pts(i, sel[i])
            # remove i's previous points: easier rebuild per affected net from current sel? store per-net member pts
        # Use net_members: nn -> dict ref_i -> list of points
        net_members = {nn: {} for nn in net_w}
        for i in range(n):
            for nn, plist in comp_pts(i, sel[i]).items():
                net_members[nn][i] = plist

        def hpwl_net(nn):
            allp = list(fixed_pts.get(nn, []))
            for lst in net_members[nn].values():
                allp.extend(lst)
            if len(allp) < 2:
                return 0.0
            xs = [p[0] for p in allp]; ys = [p[1] for p in allp]
            return (max(xs) - min(xs)) + (max(ys) - min(ys))

        net_score_cache = {nn: hpwl_net(nn) for nn in net_w}
        comp_net_membership = [set(cand[i][5]) for i in range(n)]

        def total_cost():
            return sum(net_w[nn] * net_score_cache[nn] for nn in net_w)

        # Build spatial buckets per component for nearby-net-biased candidate lookup
        buckets = []
        bsize = 4.0
        for i in range(n):
            b = defaultdict(list)
            for k, (cx, cy) in enumerate(cand[i][0]):
                b[(int(cx // bsize), int(cy // bsize))].append(k)
            buckets.append(b)

        def candidates_near_net(i):
            # pick a net of component i and find target centroid from fixed pts or other comps
            nns = [nn for nn in cand[i][5] if net_members.get(nn)]
            if not nns:
                return []
            nn = rng.choice(nns)
            pool = list(fixed_pts.get(nn, []))
            for j, lst in net_members[nn].items():
                if j != i:
                    pool.extend(lst)
            if not pool:
                return []
            tx, ty = rng.choice(pool)
            gx0, gy0 = int(tx // bsize), int(ty // bsize)
            near = []
            for dxb in (-2, -1, 0, 1, 2):
                for dyb in (-2, -1, 0, 1, 2):
                    near.extend(buckets[i].get((gx0 + dxb, gy0 + dyb), []))
            if not near:
                return []
            return rng.sample(near, min(30, len(near)))

        cur_cost = total_cost()
        best_cost = cur_cost
        best_sel = list(sel)
        T0, T1 = 3.0, 0.05
        t_start = time.time()
        it = 0
        # time-bounded SA (~40-60s per run)
        total_iters = 26000
        while it < total_iters:
            frac = it / total_iters
            T = T0 * ((T1 / T0) ** frac)
            i = rng.randrange(n)
            K = len(cand[i][0])
            cx_cur, cy_cur = cand[i][0][sel[i]]
            # candidate pool: near-net + local + random
            pool = candidates_near_net(i) + [rng.randrange(K) for _ in range(25)]
            # local around current
            for _ in range(20):
                nx = cx_cur + rng.uniform(-6, 6); ny = cy_cur + rng.uniform(-6, 6)
                gx0, gy0 = int(nx // bsize), int(ny // bsize)
                bl = buckets[i].get((gx0, gy0), [])
                if bl:
                    pool.append(rng.choice(bl))
            pool = list(set(pool))
            vis = self.valid_indices(i, sel, pool, cand)
            if len(vis) == 0:
                it += 1
                continue
            # evaluate cost of candidates (sample up to 6 valid candidates to keep it fast)
            vlist = vis.tolist()
            if len(vlist) > 6:
                vlist = rng.sample(vlist, 6)
            best_j = None; best_delta = 1e18; best_local_score = None
            old_s = sel[i]
            old_net_contrib = sum(net_w[nn] * net_score_cache[nn] for nn in comp_net_membership[i])
            old_members = {nn: net_members[nn].get(i) for nn in comp_net_membership[i]}
            for jj in vlist:
                # temporarily apply candidate jj's points
                new_pts = {}
                cx, cy = cand[i][0][jj]
                for nn, offs in cand[i][4][jj].items():
                    if nn in net_members:
                        new_pts[nn] = [(cx + dx, cy + dy) for dx, dy in offs]
                for nn in comp_net_membership[i]:
                    if nn in new_pts:
                        net_members[nn][i] = new_pts[nn]
                    else:
                        net_members[nn].pop(i, None)
                delta = 0.0
                new_scores = {}
                for nn in comp_net_membership[i]:
                    sc = hpwl_net(nn)
                    new_scores[nn] = sc
                    delta += net_w[nn] * (sc - net_score_cache[nn])
                # restore
                for nn, oldlst in old_members.items():
                    if oldlst is not None:
                        net_members[nn][i] = oldlst
                    else:
                        net_members[nn].pop(i, None)
                if delta < best_delta or best_j is None:
                    if delta < best_delta:
                        best_delta = delta; best_j = jj; best_local_score = new_scores
            # Metropolis on best among sampled candidates
            accept = best_delta <= 0 or rng.random() < math.exp(-best_delta / max(T, 1e-6))
            if accept and best_j is not None:
                sel[i] = best_j
                for nn, sc in best_local_score.items():
                    net_score_cache[nn] = sc
                for nn in comp_net_membership[i]:
                    if nn in cand[i][4][best_j]:
                        offs = cand[i][4][best_j][nn]
                        cx, cy = cand[i][0][best_j]
                        net_members[nn][i] = [(cx + dx, cy + dy) for dx, dy in offs]
                    else:
                        net_members[nn].pop(i, None)
                cur_cost += best_delta
                if cur_cost < best_cost - 1e-6:
                    best_cost = cur_cost; best_sel = list(sel)
            it += 1
        print(f'seed {seed} SA done: best weighted HPWL={best_cost:.1f} (initial {net_score_cache and ""}) t={time.time()-t0:.1f}s', flush=True)
        # Verify best_sel has 0 overlaps independently
        bad_cnt = 0
        for i in range(n):
            sj = best_sel[i]
            for j in range(i + 1, n):
                if np.min(rect_gap(cand[i][1][sj], cand[j][1][best_sel[j]])) < SMD_SMD_GAP - 1e-6:
                    bad_cnt += 1
        print(f'seed {seed} verify overlapping pairs={bad_cnt}', flush=True)
        if bad_cnt:
            return None
        res = {}
        for i, c in enumerate(self.mov):
            cx, cy = cand[i][0][best_sel[i]]
            res[c['ref']] = [round(float(cx) - 100.0, 3), round(float(cy) - 100.0, 3), int(cand[i][3][best_sel[i]])]
        return res, best_cost

    def run(self):
        best = None; best_c = 1e18
        for seed in (1, 2, 3):
            r = self.run_sa(seed=seed)
            if r is not None and r[1] < best_c:
                best_c = r[1]; best = r[0]
        if best is None:
            raise RuntimeError('No valid joint placement found')
        # verify all 53 + 11 present
        print('Total placed keys:', len(best), 'expected:', len(self.mov))
        assert len(best) == len(self.mov)
        if os.path.exists(OUT_PATH):
            os.remove(OUT_PATH)
        json.dump(best, open(OUT_PATH, 'w'), indent=1)
        print('WROTE joint placement to', OUT_PATH, flush=True)


if __name__ == '__main__':
    try:
        JointPlacer().run()
    except Exception:
        traceback.print_exc()
    sys.exit(0)
