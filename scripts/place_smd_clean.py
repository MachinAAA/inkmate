"""Clean collision-free SMD passive placement for components with place is None.
Works in KiCad board coords (local + (+100,+100)); saves local (x,y,deg) on success only.
"""
import json, math, random, os, sys
import numpy as np

ROOT = r'D:/prowork/2026-12-29-20-39-26'
sys.path.insert(0, ROOT + '/scripts')
sys.path.insert(0, ROOT + '/hardware')
import circuit_def as cd

GEO = json.load(open(ROOT + '/scripts/inkmate_fp_local.json', encoding='utf-8'))


def rot(x, y, deg):
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    return (x * c + y * s, -x * s + y * c)


def rect_gap(a, b):
    a0, a1, a2, a3 = a[:, 0:1], a[:, 1:2], a[:, 2:3], a[:, 3:4]
    b0, b1, b2, b3 = b[:, 0], b[:, 1], b[:, 2], b[:, 3]
    dx = np.maximum(np.maximum(a0 - b2, b0 - a2), 0.0)
    dy = np.maximum(np.maximum(a1 - b3, b1 - a3), 0.0)
    sep = np.hypot(dx, dy)
    ov = np.minimum(np.minimum(a2, b2) - np.maximum(a0, b0), np.minimum(a3, b3) - np.maximum(a1, b1))
    return np.where(sep > 0, sep, -ov)


def gap_boxes(b, other, gap):
    if len(b) == 0 or len(other) == 0:
        return np.zeros(len(b), dtype=bool)
    o0 = other[:, 0][None, :] - gap
    o1 = other[:, 1][None, :] - gap
    o2 = other[:, 2][None, :] + gap
    o3 = other[:, 3][None, :] + gap
    b0 = b[:, 0][:, None]; b1 = b[:, 1][:, None]; b2 = b[:, 2][:, None]; b3 = b[:, 3][:, None]
    return ((b2 > o0) & (b0 < o2) & (b3 > o1) & (b1 < o3)).any(axis=1)


def pad_geom(fp_short, deg):
    out = []
    for p in GEO[fp_short]['pads']:
        dx, dy = rot(p['x'], p['y'], deg)
        ang = (p['rot'] + deg) % 180
        swap = not (abs(ang) < 1.0 or abs(ang - 180) < 1.0)
        hw, hh = (p['w'] / 2, p['h'] / 2) if not swap else (p['h'] / 2, p['w'] / 2)
        out.append((str(p['num']), dx, dy, hw, hh))
    return out


def body_box(fp_short, deg):
    fb = GEO[fp_short]['fab']
    pg = pad_geom(fp_short, deg)
    pr = (min(p[1] - p[3] for p in pg), min(p[2] - p[4] for p in pg), max(p[1] + p[3] for p in pg), max(p[2] + p[4] for p in pg))
    r = pr if fb is None else fb
    return (min(r[0], pr[0]), min(r[1], pr[1]), max(r[2], pr[2]), max(r[3], pr[3]))


class CleanPlacer:
    def __init__(self, name):
        self.name = name
        self.comps = cd.build_mainboard() if name == 'mainboard' else cd.build_dock()
        self.smd_comps = [c for c in self.comps if c['place'] is None]
        fx = json.load(open(os.path.join(ROOT, 'scripts', f'{name}_fixed_pads.json'), encoding='utf-8'))
        self.fx = fx
        self.fixed_pads = fx['pads']
        self.fixed_fcu_pads = np.array([[p['x0'], p['y0'], p['x1'], p['y1']] for p in self.fixed_pads if p['fcu']])
        self.npth = []
        for p in self.fixed_pads:
            if p['attr'] == 3:
                r = (p['w'] + p['h']) / 4.0 if p['w'] > 0 else p['drill'] / 2.0
                self.npth.append((p['x'], p['y'], r))

        if name == 'mainboard':
            self.bx = (51.0, 149.0, 68.0, 132.0)
            self.cuts = [(59.5, 94.5, 113.5, 129.5), (129.5, 79.0, 150.0, 102.0),
                         (50.5, 71.05, 56.3, 77.85), (50.5, 104.15, 56.3, 110.95)]
            L = cd.P.LAYOUT
            mb = L['mic']['module_box_k']
            self.mic_b = (mb[0] + 100, mb[1] + 100, mb[2] + 100, mb[3] + 100)
            dc = L['mic']['duct_box_k']
            self.duct_b = (dc[0] - 0.4 + 100, dc[1] - 0.2 + 100, dc[2] + 0.4 + 100, dc[3] + 0.2 + 100)
            self.extra_body = [self.mic_b, self.duct_b]
            kl = cd.P.KO_RF_LOCAL
            self.ko = (kl[0] + 100, max(kl[1] + 100, 68.0), kl[2] + 100, min(kl[3] + 100, 132.0))
            scr = [(-25.6, -15.6, -20.0, -11.2), (-26.5, -11.0, -19.9, -1.4), (-45.6, -15.5, -39.0, 1.0)]
            self.ind_b = [(scr[0][0] + 100, scr[0][1] + 100, scr[0][2] + 100, scr[0][3] + 100)]
            self.low_tall_b = [(a + 100, b + 100, c + 100, d + 100) for a, b, c, d in scr[1:]]
        else:
            self.bx = (70.0, 130.0, 66.0, 134.0)
            self.cuts = []
            self.extra_body = [(-22 + 100 - 6.1, -18.5 + 100 - 6.1, -22 + 100 + 6.1, -18.5 + 100 + 6.1),
                               (22 + 100 - 6.1, -18.5 + 100 - 6.1, 22 + 100 + 6.1, -18.5 + 100 + 6.1)]
            self.mic_b = None; self.duct_b = None; self.ko = None
            self.ind_b = []; self.low_tall_b = []

        self.mh_res = []
        for f in fx['fixed']:
            if f['ref'].startswith('MH') and f['ref'] not in ('MH5', 'MH6'):
                self.mh_res.append((f['x'], f['y'], 3.1 if name == 'mainboard' else 3.5))

        self.fixed_bodies = []
        for f in fx['fixed']:
            if f['short'] in ('Conn_01x01', 'MountingHole') or f['ref'].startswith('MH') or f['ref'].startswith('TP'):
                continue
            self.fixed_bodies.append(tuple(f['fab_board']))

        self.cache = {}

    def static_cands(self, fp_short):
        if fp_short in self.cache:
            return self.cache[fp_short]
        tall = fp_short not in ('R_0805_2012Metric_Pad1.20x1.40mm_HandSolder', 'C_0805_2012Metric_Pad1.18x1.45mm_HandSolder')
        res_by_deg = {}
        for deg in (0, 90, 180, 270):
            pg = pad_geom(fp_short, deg)
            bb = body_box(fp_short, deg)
            rel = np.array([[p[1] - p[3], p[2] - p[4], p[1] + p[3], p[2] + p[4]] for p in pg])
            minx = min(bb[0], rel[:, 0].min())
            maxx = max(bb[2], rel[:, 2].max())
            miny = min(bb[1], rel[:, 1].min())
            maxy = max(bb[3], rel[:, 3].max())
            ex0 = self.bx[0] + 0.6 - minx; ex1 = self.bx[1] - 0.6 - maxx
            ey0 = self.bx[2] + 0.6 - miny; ey1 = self.bx[3] - 0.6 - maxy

            cx_list, cy_list, pr_list, body_list = [], [], [], []
            grid_step = 5 if not tall else 10  # 0.5mm grid for 0805, 1.0mm for others
            for cx10 in range(int(math.ceil(ex0 * 10)), int(math.floor(ex1 * 10)) + 1, grid_step):
                cx = cx10 / 10.0
                for cy10 in range(int(math.ceil(ey0 * 10)), int(math.floor(ey1 * 10)) + 1, grid_step):
                    cy = cy10 / 10.0
                    bx0, by0, bx1, by1 = cx + bb[0], cy + bb[1], cx + bb[2], cy + bb[3]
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
                        hm = 0.65 if hr > 2.0 else 0.45
                        if np.any(np.hypot(dx, dy) < hr + hm):
                            ok = False; break
                    if not ok: continue
                    for hx, hy, rr in self.mh_res:
                        rr2 = 2.55 if rr < 3.2 else rr
                        dx = np.maximum(np.maximum(prs[:, 0] - hx, hx - prs[:, 2]), 0.0)
                        dy = np.maximum(np.maximum(prs[:, 1] - hy, hy - prs[:, 3]), 0.0)
                        if np.any(np.hypot(dx, dy) < rr2):
                            ok = False; break
                    if not ok: continue
                    fx_gap = 0.68 if self.name == 'mainboard' else 0.45
                    if np.any(rect_gap(prs, self.fixed_fcu_pads).min(axis=1) < fx_gap):
                        continue
                    if gap_boxes(b_arr, np.array(self.fixed_bodies), 0.15)[0]:
                        continue
                    if self.extra_body and gap_boxes(b_arr, np.array(self.extra_body), 0.25)[0]:
                        continue
                    if self.ko is not None:
                        if self.ko[0] <= cx <= self.ko[2] and self.ko[1] <= cy <= self.ko[3]:
                            continue
                        for r in prs:
                            if r[0] < self.ko[2] + 0.3 and r[2] > self.ko[0] - 0.3 and r[1] < self.ko[3] + 0.3 and r[3] > self.ko[1] - 0.3:
                                ok = False; break
                        if not ok: continue
                    for sb in self.ind_b + (self.low_tall_b if tall else []):
                        for r in list(prs) + [[bx0, by0, bx1, by1]]:
                            if r[0] < sb[2] + 0.2 and r[2] > sb[0] - 0.2 and r[1] < sb[3] + 0.2 and r[3] > sb[1] - 0.2:
                                ok = False; break
                        if not ok: break
                    if not ok: continue
                    cx_list.append(cx); cy_list.append(cy)
                    pr_list.append(prs); body_list.append(b_arr[0])
            res_by_deg[deg] = (np.array(list(zip(cx_list, cy_list))) if cx_list else np.zeros((0, 2)),
                               np.array(pr_list) if pr_list else np.zeros((0, len(pg), 4)),
                               np.array(body_list) if body_list else np.zeros((0, 4)), pg)
        self.cache[fp_short] = res_by_deg
        return res_by_deg

    def run(self):
        best_res = None
        best_hp = 1e18
        ok_count = 0
        for seed in range(1, 13):
            r = self._min_conflict_attempt(seed)
            if r is not None:
                ok_count += 1
                if r[1] < best_hp:
                    best_hp = r[1]; best_res = r[0]
                if ok_count >= 2:
                    break
        if best_res is None:
            raise RuntimeError('All min-conflict placement attempts failed')
        print(f'[{self.name}] multi-start got {ok_count} successes, best HPWL sum={best_hp:.1f}')
        return best_res

    def _min_conflict_attempt(self, seed=1):
        import time
        t0 = time.time()
        rng = random.Random(seed)
        comps = self.smd_comps
        n = len(comps)
        comp_by_ref = {c['ref']: c for c in comps}
        cand = []
        for c in comps:
            dmap = self.static_cands(c['fp'].split(':')[1])
            cents_l, prs_l, bbs_l, deg_l = [], [], [], []
            for deg in (0, 90, 180, 270):
                cents, prs, bbs, pg = dmap[deg]
                if len(cents) == 0:
                    continue
                cents_l.append(cents); prs_l.append(prs); bbs_l.append(bbs)
                deg_l.extend([deg] * len(cents))
            if not cents_l:
                print(f'EMPTY static cands for {c["ref"]}')
                return None
            cand.append((np.vstack(cents_l), np.concatenate(prs_l, axis=0),
                         np.concatenate(bbs_l, axis=0), np.array(deg_l, dtype=int)))

        net_fixed = {}
        for p in self.fixed_pads:
            nn = p['net']
            if nn and not nn.startswith('unconnected-') and nn != 'GND':
                net_fixed.setdefault(nn.lstrip('/'), []).append((p['x'], p['y']))
        net_points = {nn: {'FIX': pts} for nn, pts in net_fixed.items()}

        def comp_net_pts(c, cx, cy, deg):
            pg = pad_geom(c['fp'].split(':')[1], deg)
            res = {}
            for num, dx, dy, hw, hh in pg:
                nn = c['pin_nets'].get(str(num))
                if nn and nn != 'GND' and not str(nn).startswith('unconnected-'):
                    res.setdefault(nn.lstrip('/'), []).append((cx + dx, cy + dy))
            return res

        def refresh_net(ref, c, cx, cy, deg):
            for nn in net_points:
                net_points[nn].pop(ref, None)
            for nn, pts in comp_net_pts(c, cx, cy, deg).items():
                net_points.setdefault(nn, {})[ref] = pts

        def score_of(ref, cand_pts):
            sc = 0.0
            for nn, pts in cand_pts.items():
                op = []
                for oref, plist in net_points.get(nn, {}).items():
                    if oref != ref:
                        op.extend(plist)
                allx = [q[0] for q in pts] + [q[0] for q in op]
                ally = [q[1] for q in pts] + [q[1] for q in op]
                if allx:
                    sc += (max(allx) - min(allx)) + (max(ally) - min(ally))
            return sc

        sel = [rng.randrange(len(cand[i][0])) for i in range(n)]
        all_other_idx = [[j for j in range(n) if j != i] for i in range(n)]

        def others_arrays(i):
            oi = all_other_idx[i]
            bbs = np.array([cand[j][2][sel[j]] for j in oi])
            prs_l = [cand[j][1][sel[j]] for j in oi]
            opr = np.vstack(prs_l) if prs_l else np.zeros((0, 4))
            owners = np.concatenate([[j] * cand[j][1].shape[1] for j in oi]) if prs_l else np.zeros(0, dtype=int)
            return bbs, opr, owners

        def valid_subset(i, idxs):
            if len(idxs) == 0:
                return np.zeros(0, dtype=bool)
            idxs = np.asarray(idxs, dtype=int)
            bbs, opr, _ = others_arrays(i)
            C_bbs = cand[i][2][idxs]
            ok = ~gap_boxes(C_bbs, bbs, 0.12)
            P = cand[i][1].shape[1]
            for p in range(P):
                ok &= (rect_gap(cand[i][1][idxs, p, :], opr).min(axis=1) >= 0.26)
            return ok

        def conflicting_others(i):
            oi = all_other_idx[i]
            bbs = np.array([cand[j][2][sel[j]] for j in oi])
            prs_l = [cand[j][1][sel[j]] for j in oi]
            opr = np.vstack(prs_l) if prs_l else np.zeros((0, 4))
            owners = np.concatenate([[j] * cand[j][1].shape[1] for j in oi]) if prs_l else np.zeros(0, dtype=int)
            bb = cand[i][2][sel[i]]
            hit_b = (bb[2] > bbs[:, 0] - 0.12) & (bb[0] < bbs[:, 2] + 0.12) & (bb[3] > bbs[:, 1] - 0.12) & (bb[1] < bbs[:, 3] + 0.12)
            pr = cand[i][1][sel[i]]
            hit_p_owners = owners[rect_gap(pr, opr).min(axis=0) < 0.26] if opr.shape[0] else np.zeros(0, dtype=int)
            bad = set(np.array(oi)[hit_b].tolist()) | set(int(x) for x in hit_p_owners.tolist())
            return bad

        # Phase 1: min-conflicts repair to reach 0 conflicting pairs
        bad_sets = [conflicting_others(i) for i in range(n)]
        def total_pairs(bs):
            return sum(len(s) for s in bs) // 2

        cur_tp = total_pairs(bad_sets)
        max_steps = 15000
        for step in range(max_steps):
            if cur_tp == 0:
                break
            conflicted = [i for i in range(n) if bad_sets[i]]
            i = rng.choice(conflicted)
            K = len(cand[i][0])
            idxs = [rng.randrange(K) for _ in range(80)]
            vmask = valid_subset(i, idxs)
            best_j = None
            if np.any(vmask):
                vidx = np.asarray(idxs, dtype=int)[vmask].tolist()
                # among valid positions pick one minimizing HPWL among 12 sampled
                sub = vidx[:12] if len(vidx) <= 12 else rng.sample(vidx, 12)
                best_sc = 1e18
                c = comps[i]
                for jj in sub:
                    cx, cy = float(cand[i][0][jj][0]), float(cand[i][0][jj][1])
                    dg = int(cand[i][3][jj])
                    sc = score_of(c['ref'], comp_net_pts(c, cx, cy, dg)) + rng.random() * 4.0
                    if sc < best_sc:
                        best_sc = sc; best_j = jj
            else:
                # pick least-conflicting among random candidates
                best_nb = 10**9
                for jj in idxs[:30]:
                    saved = sel[i]
                    sel[i] = jj
                    nb = len(conflicting_others(i))
                    sel[i] = saved
                    if nb < best_nb:
                        best_nb = nb; best_j = jj
                    if nb <= 1:
                        break
                if best_j is None:
                    best_j = rng.randrange(K)
            sel[i] = best_j
            # recompute bad sets involving i (and others since state changed only for i)
            new_bad = [set() for _ in range(n)]
            # faster: only neighbors of old/new conflicts can change, but full recompute of i's conflicts is enough for bad_sets symmetry
            for j in list(bad_sets[i]) + list(conflicting_others(i)):
                bad_sets[j].discard(i)
            bad_sets[i] = conflicting_others(i)
            for j in bad_sets[i]:
                bad_sets[j].add(i)
            cur_tp = total_pairs(bad_sets)

        print(f'[{self.name}] seed={seed} phase1 after {step} steps conflicts={cur_tp} t={time.time()-t0:.1f}s', flush=True)
        if cur_tp != 0:
            return None

        # Phase 2: HPWL optimization under hard non-overlap
        for it in range(7):
            moves = 0
            order = list(range(n))
            rng.shuffle(order)
            for i in order:
                c = comps[i]
                K = len(cand[i][0])
                cx_cur, cy_cur = cand[i][0][sel[i]]
                dist = np.hypot(cand[i][0][:, 0] - cx_cur, cand[i][0][:, 1] - cy_cur)
                idx_near = np.argsort(dist)[:50].tolist()
                idx_rand = [rng.randrange(K) for _ in range(140)]
                idxs = list(set(idx_near + idx_rand))
                vmask = valid_subset(i, idxs)
                if not np.any(vmask):
                    continue
                vidx = np.asarray(idxs, dtype=int)[vmask].tolist()
                best_j = sel[i]
                best_sc = score_of(c['ref'], comp_net_pts(c, float(cx_cur), float(cy_cur), int(cand[i][3][sel[i]])))
                for jj in vidx:
                    cx, cy = float(cand[i][0][jj][0]), float(cand[i][0][jj][1])
                    dg = int(cand[i][3][jj])
                    sc = score_of(c['ref'], comp_net_pts(c, cx, cy, dg))
                    if sc < best_sc - 0.05:
                        best_sc = sc; best_j = jj
                if best_j != sel[i]:
                    sel[i] = best_j
                    refresh_net(c['ref'], c, float(cand[i][0][best_j][0]), float(cand[i][0][best_j][1]), int(cand[i][3][best_j]))
                    moves += 1
            print(f'[{self.name}] pass {it} moves={moves}', flush=True)

        placement = {}
        for i, c in enumerate(comps):
            cx, cy = float(cand[i][0][sel[i]][0]), float(cand[i][0][sel[i]][1])
            dg = int(cand[i][3][sel[i]])
            placement[c['ref']] = [cx, cy, dg, cand[i][1][sel[i]].copy(), cand[i][2][sel[i]].copy()]
            refresh_net(c['ref'], c, cx, cy, dg)

        # Final independent verification
        min_gap_ss = 1e9
        refs = list(placement.keys())
        for a_i, r1 in enumerate(refs):
            for r2 in refs[a_i + 1:]:
                g = float(rect_gap(placement[r1][3], placement[r2][3]).min())
                min_gap_ss = min(min_gap_ss, g)
        all_smd_pr = np.vstack([v[3] for v in placement.values()])
        min_gap_sf = float(rect_gap(all_smd_pr, self.fixed_fcu_pads).min()) if len(self.fixed_fcu_pads) else 1e9
        # body-body non-overlap check
        min_body_gap = 1e9
        bbs_all = np.array([placement[r][4] for r in refs])
        for a_i in range(len(refs)):
            for b_i in range(a_i + 1, len(refs)):
                g = float(rect_gap(bbs_all[a_i:a_i+1], bbs_all[b_i:b_i+1]).min())
                min_body_gap = min(min_body_gap, g)
        print(f'[{self.name}] VERIFY min SMD-SMD pad gap={min_gap_ss:.3f}mm, min body gap={min_body_gap:.3f}mm, min SMD-fixed gap={min_gap_sf:.3f}mm')
        if not (min_gap_ss >= 0.25 and min_gap_sf >= 0.30 and min_body_gap >= 0.10):
            print('VERIFY failed clearance assertion')
            return None

        res_local = {ref: [round(v[0] - 100.0, 3), round(v[1] - 100.0, 3), v[2]] for ref, v in placement.items()}
        hp_sum = 0.0
        for nn, owners in net_points.items():
            allp = []
            for plist in owners.values():
                allp.extend(plist)
            if len(allp) >= 2:
                xs = [q[0] for q in allp]; ys = [q[1] for q in allp]
                hp_sum += (max(xs) - min(xs)) + (max(ys) - min(ys))
        return res_local, hp_sum


if __name__ == '__main__':
    import traceback
    for nm in ('mainboard', 'dock'):
        outp = os.path.join(ROOT, 'scripts', f'{nm}_smd_placement.json')
        if os.path.exists(outp):
            os.remove(outp)
        try:
            res = CleanPlacer(nm).run()
            json.dump(res, open(outp, 'w'), indent=1)
            print(f'[{nm}] WROTE {len(res)} placements successfully.')
        except Exception:
            traceback.print_exc()
            print(f'[{nm}] FAILED - file left absent.')
    sys.exit(0)
