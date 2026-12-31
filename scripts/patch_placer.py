import io

p = 'scripts/place_smd_clean.py'
src = open(p, encoding='utf-8').read()
i0 = src.index('    def run(self):')
i1 = src.index("if __name__ == '__main__':")

new_block = r'''    def run(self):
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
                net_fixed.setdefault(nn, []).append((p['x'], p['y']))
        net_points = {nn: {'FIX': pts} for nn, pts in net_fixed.items()}

        def comp_net_pts(c, cx, cy, deg):
            pg = pad_geom(c['fp'].split(':')[1], deg)
            res = {}
            for num, dx, dy, hw, hh in pg:
                nn = c['pin_nets'].get(str(num))
                if nn and nn != 'GND' and not str(nn).startswith('unconnected-'):
                    res.setdefault(nn, []).append((cx + dx, cy + dy))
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
            bb = cand[i][2][sel[i]][None, :]
            hit_b = gap_boxes(bb, bbs, 0.12)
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


'''

open(p, 'w', encoding='utf-8').write(src[:i0] + new_block + src[i1:])
print('Patched place_smd_clean.py OK')
