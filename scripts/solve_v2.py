"""Two-phase fast placement: Phase A collect complete 6-part states (fast Ctx.ok only),
Phase B vectorized extras (wire pads, mounting holes, test pads)."""
import json
import math
import random
import time
import numpy as np
import sys

sys.path.insert(0, r'D:/prowork/2026-12-29-20-39-26/scripts')
import solve_layout as sl
import joint_search as js

CUT, P1N, USLOT_RECTS = sl.CUT, sl.P1N, sl.USLOT_RECTS
NPTH_LIST = sl.NPTH_LIST
BX0, BX1, BY0, BY1 = sl.BX0, sl.BX1, sl.BY0, sl.BY1


def precompute_extra_tables(mic_box, xc):
    # 1. Wire pad groups: single row (pitch 8 or 6) and 2x2 blocks (spacing 6) on 2mm grid
    w_pads = []  # list of list of (x,y)
    for pitch in (8.0, 6.0):
        for ox in range(-38, 22, 2):
            for oy in range(-30, -8, 2):
                w_pads.append([(float(ox + i * pitch), float(oy)) for i in range(4)])
    for bx in range(-38, 28, 2):
        for by in range(-30, -6, 2):
            w_pads.append([(float(bx), float(by)), (float(bx + 6), float(by)), (float(bx), float(by + 6)), (float(bx + 6), float(by + 6))])
    # filter statically vs CUT/P1N/USLOTS/NPTH/board (ignoring dynamic pads)
    w_static = []
    for grp in w_pads:
        c = {'pads': [('1', x, y, 1.05, 1.05, 0.5, 'tht') for x, y in grp], 'bodies': [], 'channels': [], 'npths': []}
        pr = sl.np.array([[x - 1.05, y - 1.05, x + 1.05, y + 1.05] for x, y in grp])
        ok = True
        for r in pr:
            if r[0] < BX0 + 1.0 or r[2] > BX1 - 1.0 or r[1] < BY0 + 1.0 or r[3] > BY1 - 1.0: ok = False; break
        if not ok: continue
        for o in (np.array([CUT]), np.array([P1N]), USLOT_RECTS):
            if np.any(js.rect_gap_vec(pr, o) < 1.2): ok = False; break
        if not ok: continue
        for hx, hy, hr in NPTH_LIST:
            if np.any(np.hypot(np.maximum(np.maximum(pr[:, 0]-hx, hx-pr[:, 2]), 0), np.maximum(np.maximum(pr[:, 1]-hy, hy-pr[:, 3]), 0)) < hr + 1.2):
                ok = False; break
        if not ok: continue
        # avoid MIC duct area (pads soldered inside duct bad)
        duct_b = np.array([[xc - 6.4, -32.6, xc + 6.4, -22.2]])
        if js.overlap_vec(pr, duct_b).any(): continue
        w_static.append(grp)
    # precompute rect arrays (N,4)
    w_arr = np.array([[[x - 1.05, y - 1.05, x + 1.05, y + 1.05] for x, y in grp] for grp in w_static])  # (N,4,4)

    # 2. Mount hole candidates on whole board (NPTH r=1.25, copper clearance 1.2 -> r_c=2.45)
    mh_list = []
    for mx in np.arange(-45.5, 45.6, 1.0):
        for my in np.arange(-29.5, 29.6, 1.0):
            mx, my = round(float(mx), 1), round(float(my), 1)
            r = (mx - 2.4, my - 2.4, mx + 2.4, my + 2.4)
            if r[0] < BX0 + 1.6 or r[2] > BX1 - 1.6 or r[1] < BY0 + 1.6 or r[3] > BY1 - 1.6: continue
            ok = True
            for o in (CUT, P1N):
                dx = max(o[0] - r[2], r[0] - o[2], 0); dy = max(o[1] - r[3], r[1] - o[3], 0)
                if math.hypot(dx, dy) < 2.5: ok = False; break
            if not ok: continue
            for ur in USLOT_RECTS:
                dx = max(ur[0] - r[2], r[0] - ur[2], 0); dy = max(ur[1] - r[3], r[1] - ur[3], 0)
                if math.hypot(dx, dy) < 2.4: ok = False; break
            if not ok: continue
            for hx, hy, hr in NPTH_LIST:
                if math.hypot(mx - hx, my - hy) < hr + 4.6: ok = False; break
            if not ok: continue
            # avoid MIC duct and module
            duct_b = (xc - 6.6, -32.7, xc + 6.6, -22.1)
            if sl.rects_gap(r, duct_b, 0): continue
            sb = (mx - 3.0, my - 3.0, mx + 3.0, my + 3.0)
            if sl.rects_gap(sb, mic_box, 0.2): continue
            mh_list.append((mx, my))
    mh_arr = np.array([[mx - 2.4, my - 2.4, mx + 2.4, my + 2.4] for mx, my in mh_list]) if mh_list else np.zeros((0, 4))

    # 3. Test pad candidate points (Ø2.0, hw=1.0) on whole board
    tp_list = []
    for tx in np.arange(-46.0, 46.1, 2.0):
        for ty in np.arange(-29.0, 29.1, 2.0):
            r = (tx - 1.0, ty - 1.0, tx + 1.0, ty + 1.0)
            if r[0] < BX0 + 1.2 or r[2] > BX1 - 1.2 or r[1] < BY0 + 1.2 or r[3] > BY1 - 1.2: continue
            ok = True
            for o in (CUT, P1N):
                dx = max(o[0] - r[2], r[0] - o[2], 0); dy = max(o[1] - r[3], r[1] - o[3], 0)
                if math.hypot(dx, dy) < 1.2: ok = False; break
            if not ok: continue
            for ur in USLOT_RECTS:
                dx = max(ur[0] - r[2], r[0] - ur[2], 0); dy = max(ur[1] - r[3], r[1] - ur[3], 0)
                if math.hypot(dx, dy) < 1.2: ok = False; break
            if not ok: continue
            tp_list.append((float(tx), float(ty)))
    tp_arr = np.array([[x - 1.0, y - 1.0, x + 1.0, y + 1.0] for x, y in tp_list]) if tp_list else np.zeros((0, 4))

    return {'w_list': w_static, 'w_arr': w_arr, 'mh_list': mh_list, 'mh_arr': mh_arr, 'tp_list': tp_list, 'tp_arr': tp_arr}


def check_extras(ctx, tables, rng):
    ko = ctx.esp_ko
    # Wire pads vectorized over all groups: (N,4,4) flatten to (-1,4)
    N = tables['w_arr'].shape[0]
    pr_flat = tables['w_arr'].reshape(N * 4, 4)
    # gap to existing pads >= 0.95: rect_gap_vec returns (N*4, M) matrix; too big if M~400 -> 2000x400 = 800k floats ok (~6MB) fine!
    g = js.rect_gap_vec(pr_flat, ctx.pad_r).min(axis=1).reshape(N, 4)
    ok_g = np.all(g >= 0.95, axis=1)
    # check against channels & body_b & slots using overlap/gap on each pad
    if len(ctx.body_b):
        # pad rect vs body inflated 0.3
        for k in range(4):
            sub = pr_flat[k::4]
            bad = js.gap_vec(sub, ctx.body_b, 0.25).any(axis=1)
            ok_g &= ~bad
    if len(ctx.slots):
        for k in range(4):
            sub = pr_flat[k::4]
            ok_g &= np.all(js.rect_gap_vec(sub, ctx.slots) >= 1.0, axis=1)
    valid_w_idx = np.where(ok_g)[0]
    if len(valid_w_idx) == 0:
        return None
    # order by closeness to back nuts center (-8,-27.5) + jitter
    rng_idx = list(valid_w_idx)
    rng.shuffle(rng_idx)
    rng_idx.sort(key=lambda i: math.hypot(np.mean([p[0] for p in tables['w_list'][i]]), -(-8)) + abs(tables['w_list'][i][0][1] + 27.5) + rng.uniform(0, 25))

    for wi in rng_idx[:25]:
        grp = tables['w_list'][wi]
        wpr = tables['w_arr'][wi]
        new_pad_r = np.vstack([ctx.pad_r, wpr])

        # Mount holes vectorized
        mh_arr = tables['mh_arr']
        if len(mh_arr) == 0: continue
        # Note js.overlap_vec(a,b) broadcasts (N,4) vs (M,4) -> requires matching shape! Fix: use gap_vec with gap=0.0
        ok_m = ~js.gap_vec(mh_arr, new_pad_r, 0.0).any(axis=1)
        ok_m &= ~js.gap_vec(mh_arr, ctx.body_b, 0.4).any(axis=1)
        if len(ctx.channels):
            ok_m &= ~js.gap_vec(mh_arr, ctx.channels, 0.0).any(axis=1)
        if len(ctx.slots):
            ok_m &= ~js.gap_vec(mh_arr, ctx.slots, 0.0).any(axis=1)
        if ko:
            ok_m &= ~js.gap_vec(np.array([[tables['mh_list'][i][0]-3, tables['mh_list'][i][1]-3, tables['mh_list'][i][0]+3, tables['mh_list'][i][1]+3] for i in range(len(tables['mh_list']))]), np.array([ko]), 0.0)[:, 0]
        # pairwise hole distance check done on selection below
        avail_mh = [tables['mh_list'][i] for i in np.where(ok_m)[0]]
        # prefer perimeter holes first
        avail_mh.sort(key=lambda p: min(p[0] + 49, 49 - p[0], p[1] + 32, 32 - p[1]) + rng.uniform(0, 3))
        mh_sel = []
        for cx, cy in [(-45, -29), (45, -29), (-45, 29), (45, 29)]:
            near = sorted(avail_mh, key=lambda p: math.hypot(p[0] - cx, p[1] - cy) + rng.uniform(0, 4))
            for p in near:
                if all(math.hypot(p[0] - q[0], p[1] - q[1]) >= 20 for q in mh_sel):
                    mh_sel.append(p); break
        if len(mh_sel) < 4:
            # allow any 4 far apart from avail_mh
            mh_sel = []
            pool = avail_mh[:]
            rng.shuffle(pool)
            pool.sort(key=lambda p: min(p[0] + 49, 49 - p[0], p[1] + 32, 32 - p[1]))
            for p in pool:
                if all(math.hypot(p[0] - q[0], p[1] - q[1]) >= 20 for q in mh_sel):
                    mh_sel.append(p)
                    if len(mh_sel) == 4: break
        if len(mh_sel) < 4:
            continue

        # Test pads (2 pads IO16/IO42): avoid module body, ko, ducts, holes, pads, bodies, channels
        es_body = ctx.esp_body or (0, 0, 0, 0)
        tp_arr = tables['tp_arr']
        ok_t = ~js.gap_vec(tp_arr, new_pad_r, 1.1).any(axis=1)
        ok_t &= ~js.gap_vec(tp_arr, ctx.body_b, 0.4).any(axis=1)
        ok_t &= ~js.gap_vec(tp_arr, np.array([es_body]), 1.5).any(axis=1)
        # outside MIC duct & module
        duct_b = np.array([[ctx.mic_box[0] - 0.5, ctx.mic_box[1] - 0.5, ctx.mic_box[2] + 0.5, ctx.mic_box[3] + 0.5]])
        ok_t &= ~js.gap_vec(tp_arr, duct_b, 0.0).any(axis=1)
        mh_boxes = np.array([[mx - 3.2, my - 3.2, mx + 3.2, my + 3.2] for mx, my in mh_sel])
        ok_t &= ~js.gap_vec(tp_arr, mh_boxes, 0.0).any(axis=1)
        if ko:
            ok_t &= ~js.gap_vec(tp_arr, np.array([ko]), 0.5).any(axis=1)
        # prefer near ESP32 module (within 20mm) and away from NPTH/screen standoffs
        tp_pts = [tables['tp_list'][i] for i in np.where(ok_t)[0]]
        tp_pts = [p for p in tp_pts if all(math.hypot(p[0] - hx, p[1] - hy) > hr + 1.6 for hx, hy, hr in NPTH_LIST)]
        if len(tp_pts) < 2:
            continue
        # sort by distance to ESP center + jitter
        ecx, ecy = (es_body[0] + es_body[2]) / 2, (es_body[1] + es_body[3]) / 2
        tp_pts.sort(key=lambda p: math.hypot(p[0] - ecx, p[1] - ecy) + rng.uniform(0, 15))
        t1 = tp_pts[0]
        t2 = next((p for p in tp_pts[1:] if math.hypot(p[0] - t1[0], p[1] - t1[1]) >= 4.0), None)
        if t2 is None:
            continue
        return {'wire_pads': grp, 'mount_holes': mh_sel, 'test_pads': [list(t1), list(t2)]}
    return None


def main():
    t0 = time.time()
    raw_ec = sl.gen_ec11_05(); raw_jb = sl.gen_jbat_05()
    raw_ep = sl.gen_ph_05(8, 'H')
    raw_mp = sl.gen_ph_05(7, 'H')
    raw_mp_nc = [dict(c, channels=[]) for c in raw_mp]
    raw_bt = sl.gen_ph_05(3, 'V')
    raw_es = sl.gen_esp_05()
    print(f'Generated pools in {time.time()-t0:.1f}s', flush=True)

    rng = random.Random(42)

    for xc in [-21.0, 20.0, -25.0, -15.0]:
        mic_box = (xc - 9.6, -33.0, xc + 9.6, -20.5)
        ctx0 = sl.Ctx(mic_box)
        if np.any(js.gap_vec(np.array([mic_box]), ctx0.body_b, 0.4)) or np.any(js.gap_vec(np.array([mic_box]), ctx0.pad_r, 0.4)):
            continue
        if any(js.overlap_vec(np.array([mic_box]), np.array([[sx0, sy0, sx1, sy1]])) for sx0, sy0, sx1, sy1, _ in js.SCREEN_SMD):
            continue

        es_ok = [c for c in raw_es if ctx0.ok(c, is_esp=True) and not sl.rects_gap(c['body'], mic_box, 0.4)]
        ec_ok = [c for c in raw_ec if ctx0.ok(c)]
        jb_ok = [c for c in raw_jb if ctx0.ok(c)]
        ep_ok = [c for c in raw_ep if ctx0.ok(c)]
        # MIC header pool: mix channel and no-channel candidates (label which)
        mp_mix = [(c, False) for c in raw_mp if ctx0.ok(c)] + [(c, True) for c in raw_mp_nc if ctx0.ok(c)]
        bt_ok = [c for c in raw_bt if ctx0.ok(c)]
        print(f'MIC xc={xc}: ES={len(es_ok)} EC={len(ec_ok)} JB={len(jb_ok)} EPD={len(ep_ok)} MPmix={len(mp_mix)} BT={len(bt_ok)}', flush=True)

        seeds = []
        for e in ec_ok:
            ec_ctx = ctx0.clone(); ec_ctx.apply(e)
            for j in jb_ok:
                if ec_ctx.ok(j):
                    c2 = ec_ctx.clone(); c2.apply(j)
                    seeds.append((e, j, c2))
        print(f'  seeds={len(seeds)}', flush=True)
        tables = precompute_extra_tables(mic_box, xc)

        # For each seed, explore ESP positions, then EPD positions, then MIC positions, trying extras early!
        # Randomized search across seeds fairly: for round-robin over seeds and candidate indices.
        t_mic_end = min(t0 + 35.0, time.time() + 45.0)
        # Build candidate lists shuffled per round for round-robin fairness
        found = None
        total_states_checked = 0

        # Pre-filter top ESP per seed once (with random shuffling inside preference tiers)
        def run_round(round_seed):
            rr = random.Random(round_seed)
            # Shuffle seeds order
            seed_order = list(seeds)
            rr.shuffle(seed_order)
            for e, j, sctx in seed_order:
                if time.time() > t_mic_end:
                    return None
                es_list = sorted(es_ok, key=lambda c: rr.random())
                # prefer antenna off board: sort by random score mixing keepout outside area
                def es_sc(c):
                    ko = c['ko']
                    ix0, iy0 = max(ko[0], BX0), max(ko[1], BY0)
                    ix1, iy1 = min(ko[2], BX1), min(ko[3], BY1)
                    in_a = max(0, ix1 - ix0) * max(0, iy1 - iy0)
                    return in_a * 0.5 + rr.uniform(0, 800)
                es_list = sorted(es_ok, key=es_sc)
                for es in es_list[:30]:
                    if not sctx.ok(es, is_esp=True):
                        continue
                    c_es = sctx.clone(); c_es.apply(es); c_es.esp_ko = es['ko']; c_es.esp_body = es['body']
                    # EPD candidates
                    ep_sample = rr.sample(ep_ok, min(len(ep_ok), 260))
                    # sort half by closeness to P1
                    ep_sample.sort(key=lambda c: rr.random())
                    ep_tried = 0
                    for ep in ep_sample:
                        if not c_es.ok(ep): continue
                        ep_tried += 1
                        if ep_tried > 35: break
                        c_ep = c_es.clone(); c_ep.apply(ep)
                        # MIC candidates
                        mp_sample = rr.sample(mp_mix, min(len(mp_mix), 300))
                        mp_tried = 0
                        for mp, is_soldered in mp_sample:
                            if not c_ep.ok(mp): continue
                            mp_tried += 1
                            if mp_tried > 25: break
                            c_mp = c_ep.clone(); c_mp.apply(mp)
                            # pick a few BOOT candidates and check extras
                            bt_sample = rr.sample(bt_ok, min(len(bt_ok), 30))
                            bt_found = []
                            for bt in bt_sample:
                                if c_mp.ok(bt):
                                    bt_found.append(bt)
                                    if len(bt_found) >= 3: break
                            for bt in bt_found:
                                c_bt = c_mp.clone(); c_bt.apply(bt)
                                total_states_checked_local = 1
                                ex = check_extras(c_bt, tables, rr)
                                if ex is not None:
                                    return (e, j, es, ep, mp, is_soldered, bt, ex)
                # end for ep/es
            return None

        for attempt in range(4):
            if time.time() > t_mic_end:
                break
            res = run_round(1000 * attempt + int(xc))
            if res is not None:
                e, j, es, ep, mp, is_soldered, bt, ex = res
                print(f'*** COMPLETE SOLUTION! xc={xc} attempt={attempt} t={time.time()-t0:.1f}s MIC_soldered={is_soldered}', flush=True)
                out = {
                    'mic': {'xc_dev': xc, 'module_box_k': list(mic_box), 'duct_box_k': [xc - 6.0, -32.3, xc + 6.0, -22.5]},
                    'J_MIC_soldered_wire': is_soldered,
                    'EC11': {'ox': e['ox'], 'oy': e['oy'], 'deg': e['deg'], 'shaft_dev': list(e['shaft_dev'])},
                    'J_BAT': {'ox': j['ox'], 'oy': j['oy'], 'deg': j['deg']},
                    'ESP32': {'ox': es['ox'], 'oy': es['oy'], 'deg': es['deg'], 'ko': list(es['ko']), 'body': list(es['body'])},
                    'J_EPD': {'ox': ep['ox'], 'oy': ep['oy'], 'deg': ep['deg']},
                    'J_MIC': {'ox': mp['ox'], 'oy': mp['oy'], 'deg': mp['deg']},
                    'J_BOOT': {'ox': bt['ox'], 'oy': bt['oy'], 'deg': bt['deg']},
                    'extras': ex,
                }
                out['EC11']['pads'] = [(p[0], p[1], p[2]) for p in sl.get_pads_abs([('1', -2.5, 0, 2.0, 2.0, 0.5), ('2', 0, 0, 2.0, 2.0, 0.5), ('3', 2.5, 0, 2.0, 2.0, 0.5), ('4', -2.5, -14.5, 2.0, 2.0, 0.5), ('5', 2.5, -14.5, 2.0, 2.0, 0.5)], e['ox'], e['oy'], e['deg'])]
                out['J_BAT']['pads'] = [(p[0], p[1], p[2]) for p in sl.get_pads_abs([('1', 0, 0, 1.2, 1.75, 0.375), ('2', 2.0, 0, 1.2, 1.75, 0.375)], j['ox'], j['oy'], j['deg'])]
                out['J_EPD']['pads'] = [(p[0], p[1], p[2]) for p in sl.get_pads_abs([(str(k+1), 0.0, k*2.54, 1.7, 1.7, 0.5) for k in range(8)], ep['ox'], ep['oy'], ep['deg'])]
                out['J_MIC']['pads'] = [(p[0], p[1], p[2]) for p in sl.get_pads_abs([(str(k+1), 0.0, k*2.54, 1.7, 1.7, 0.5) for k in range(7)], mp['ox'], mp['oy'], mp['deg'])]
                out['J_BOOT']['pads'] = [(p[0], p[1], p[2]) for p in sl.get_pads_abs([(str(k+1), 0.0, k*2.54, 1.7, 1.7, 0.5) for k in range(3)], bt['ox'], bt['oy'], bt['deg'])]
                out['ESP32']['pads'] = [(p[0], p[1], p[2]) for p in es['pads']]
                json.dump(out, open(r'D:/prowork/2026-12-29-20-39-26/scripts/tht_solution.json', 'w'), indent=2)
                sl.plot_full(out)
                print('Saved tht_solution.json and map.', flush=True)
                print(json.dumps({k: v for k, v in out.items() if k != 'extras'}, ensure_ascii=False, indent=1), flush=True)
                print('EXTRAS', json.dumps(ex), flush=True)
                return out
        print(f'MIC xc={xc} no solution within slice, moving on ({time.time()-t0:.1f}s)', flush=True)

    print('All MIC options exhausted.', flush=True)
    return None


if __name__ == '__main__':
    main()
