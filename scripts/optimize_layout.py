"""Multi-trial quality-optimizing MRV solver producing the best assembly-friendly layout."""
import json, math, random, time, sys
import numpy as np
sys.path.insert(0, r'D:/prowork/2026-12-29-20-39-26/scripts')
import fast_layout as fl
import joint_search as js


def precompute_tables_q(mic_box, xc):
    # wire pads: 1x4 rows pitch 8 or 6.5 and compact 2x2 spacing 6.5, positions on 1mm grid; must be outside MIC box & duct by 1.5mm
    w_groups = []
    for pitch in (8.0, 6.5):
        for ox in range(-34, 24, 1):
            for oy in range(-30, -8, 1):
                w_groups.append([(float(ox + i * pitch), float(oy)) for i in range(4)])
    for bx in range(-34, 26, 2):
        for by in range(-30, -8, 2):
            w_groups.append([(float(bx), float(by)), (float(bx + 6.5), float(by)), (float(bx), float(by + 6.5)), (float(bx + 6.5), float(by + 6.5))])
    duct_b = (xc - 6.5, -32.6, xc + 6.5, -22.2)
    w_static = []
    for grp in w_groups:
        pr = np.array([[x - 1.0, y - 1.0, x + 1.0, y + 1.0] for x, y in grp])
        ok = True
        for r in pr:
            if r[0] < fl.BX0 + 1.0 or r[2] > fl.BX1 - 1.0 or r[1] < fl.BY0 + 1.0 or r[3] > fl.BY1 - 1.0: ok = False; break
            for o in (fl.CUT, fl.P1N):
                if not fl.gap_ok(tuple(r), o, 1.0): ok = False; break
            if not ok: break
        if not ok: continue
        for ur in fl.USLOT_RECTS:
            if any(not fl.gap_ok(tuple(r), ur, 1.0) for r in pr): ok = False; break
        if not ok: continue
        for hx, hy, hr in fl.NPTH:
            if any(fl.pt_rect_dist(hx, hy, tuple(r)) < hr + 1.2 for r in pr): ok = False; break
        if not ok: continue
        # avoid MIC module box & duct by 1.5mm
        for o in (mic_box, duct_b):
            if any(not fl.gap_ok(tuple(r), o, 1.5) for r in pr): ok = False; break
        if not ok: continue
        w_static.append(grp)
    w_arr = np.array([[[x-1.0, y-1.0, x+1.0, y+1.0] for x,y in grp] for grp in w_static]) if w_static else np.zeros((0,4,4))

    mh_list = []
    for mx in np.arange(-46.0, 46.1, 1.0):
        for my in np.arange(-30.0, 30.1, 1.0):
            mx, my = round(float(mx), 1), round(float(my), 1)
            r = (mx - 2.2, my - 2.2, mx + 2.2, my + 2.2)
            if r[0] < fl.BX0 + 1.5 or r[2] > fl.BX1 - 1.5 or r[1] < fl.BY0 + 1.5 or r[3] > fl.BY1 - 1.5: continue
            if any(not fl.gap_ok(r, o, 2.5) for o in (fl.CUT, fl.P1N)): continue
            if any(not fl.gap_ok(r, ur, 2.3) for ur in fl.USLOT_RECTS): continue
            if any(math.hypot(mx - hx, my - hy) < hr + 4.5 for hx, hy, hr in fl.NPTH): continue
            if not fl.gap_ok(r, duct_b, 0): continue
            ok_s = True
            for sx0, sy0, sx1, sy1, _ in fl.SCREEN_SMD:
                if not fl.gap_ok(r, (sx0-0.6, sy0-0.6, sx1+0.6, sy1+0.6), 0):
                    ok_s = False; break
            if not ok_s: continue
            mh_list.append((mx, my))
    mh_arr = np.array([[mx - 2.2, my - 2.2, mx + 2.2, my + 2.2] for mx, my in mh_list]) if mh_list else np.zeros((0, 4))

    tp_list = []
    for tx in np.arange(-46.0, 46.1, 2.0):
        for ty in np.arange(-29.0, 29.1, 2.0):
            r = (tx - 1.0, ty - 1.0, tx + 1.0, ty + 1.0)
            if r[0] < fl.BX0 + 1.2 or r[2] > fl.BX1 - 1.2 or r[1] < fl.BY0 + 1.2 or r[3] > fl.BY1 - 1.2: continue
            if any(not fl.gap_ok(r, o, 1.2) for o in (fl.CUT, fl.P1N)): continue
            if any(not fl.gap_ok(r, ur, 1.2) for ur in fl.USLOT_RECTS): continue
            tp_list.append((float(tx), float(ty)))
    tp_arr = np.array([[x-1, y-1, x+1, y+1] for x,y in tp_list]) if tp_list else np.zeros((0, 4))
    return {'w_list': w_static, 'w_arr': w_arr, 'mh_list': mh_list, 'mh_arr': mh_arr, 'tp_list': tp_list, 'tp_arr': tp_arr,
            'duct_b': duct_b}


def check_extras_q(ctx, tables, rng, min_mh_dist=24.0):
    ko = ctx.ko
    N = tables['w_arr'].shape[0]
    if N == 0: return None
    w_arr = tables['w_arr']
    pr_flat = w_arr.reshape(N * 4, 4)
    cpads = np.array(ctx.pads) if ctx.pads else np.zeros((0, 4))
    g = js.rect_gap_vec(pr_flat, cpads).min(axis=1).reshape(N, 4)
    ok_g = np.all(g >= 0.95, axis=1)
    cbs_b = np.array([b for b, _ in ctx.bodies])
    for k in range(4):
        sub = pr_flat[k::4]
        ok_g &= ~js.gap_vec(sub, cbs_b, 0.3).any(axis=1)
        if ctx.chs: ok_g &= ~js.gap_vec(sub, np.array(ctx.chs), 0.1).any(axis=1)
        if ctx.sls: ok_g &= np.all(js.rect_gap_vec(sub, np.array(ctx.sls)) >= 1.0, axis=1)
        if ko: ok_g &= ~js.gap_vec(sub, np.array([ko]), 0.5).any(axis=1)
    valid_w = np.where(ok_g)[0]
    if len(valid_w) == 0: return None

    # order wire pad groups by closeness to back nuts (X=-20,-12,-4,4, Y=-27.5)
    nuts = [(-20, -27.5), (-12, -27.5), (-4, -27.5), (4, -27.5)]
    def w_cost(i):
        grp = tables['w_list'][i]
        # match pads sorted by x to nuts sorted by x for straight rows; for 2x2 use min assignment approx by sorted x then y
        gp = sorted(grp, key=lambda p: (round(p[0], 1), p[1]))
        # cost = average distance to nearest nut + spacing regularity bonus
        cost = sum(min(math.hypot(x - nx, y - ny) for nx, ny in nuts) for x, y in grp) / 4
        xs = sorted(p[0] for p in grp)
        # prefer horizontal 1x4 row (all y equal)
        if len(set(p[1] for p in grp)) == 1:
            cost -= 6.0
        return cost + rng.uniform(0, 8)
    order_w = sorted(valid_w.tolist(), key=w_cost)

    mh_arr = tables['mh_arr']
    mh_head = np.array([[mx-2.8, my-2.8, mx+2.8, my+2.8] for mx, my in tables['mh_list']])

    for wi in order_w[:25]:
        grp = tables['w_list'][wi]
        new_pad_r = np.vstack([cpads, w_arr[wi]])
        ok_m = ~js.gap_vec(mh_arr, new_pad_r, 0.3).any(axis=1)
        ok_m &= ~js.gap_vec(mh_head, cbs_b, 0.25).any(axis=1)
        if ctx.chs: ok_m &= ~js.gap_vec(mh_arr, np.array(ctx.chs), 0.0).any(axis=1)
        if ctx.sls: ok_m &= ~js.gap_vec(mh_arr, np.array(ctx.sls), 0.0).any(axis=1)
        if ko: ok_m &= ~js.gap_vec(mh_head, np.array([ko]), 0.5)[:, 0]
        ok_m &= ~js.gap_vec(mh_head, np.array([tables['duct_b']]), 0.2)[:, 0]
        avail = [tables['mh_list'][i] for i in np.where(ok_m)[0]]
        if len(avail) < 4: continue

        for mdist in (min_mh_dist, min_mh_dist - 4):
            # farthest-point greedy from best perimeter seed candidates
            best_sel = None
            for attempt in range(10):
                start = avail[rng.randrange(len(avail))]
                # bias start toward perimeter
                per = [p for p in avail if min(p[0]+49, 49-p[0], p[1]+32, 32-p[1]) < 6]
                if per and attempt < 8: start = per[rng.randrange(len(per))]
                sel = [start]
                while len(sel) < 4:
                    cand = max(avail, key=lambda p: min(math.hypot(p[0]-q[0], p[1]-q[1]) for q in sel) + rng.uniform(0, 5))
                    if all(math.hypot(cand[0]-q[0], cand[1]-q[1]) >= mdist for q in sel):
                        sel.append(cand)
                    else:
                        # try explicit farthest without jitter that satisfies
                        far = sorted(avail, key=lambda p: -min(math.hypot(p[0]-q[0], p[1]-q[1]) for q in sel))
                        pick = next((p for p in far if all(math.hypot(p[0]-q[0], p[1]-q[1]) >= mdist for q in sel)), None)
                        if pick is None: break
                        sel.append(pick)
                if len(sel) == 4:
                    # check spread across quadrants bonus
                    best_sel = sel
                    break
            if best_sel:
                break
        if not best_sel:
            continue

        tp_arr = tables['tp_arr']
        ok_t = ~js.gap_vec(tp_arr, new_pad_r, 1.1).any(axis=1)
        ok_t &= ~js.gap_vec(tp_arr, cbs_b, 0.3).any(axis=1)
        es_b = ctx.esp_body
        if es_b: ok_t &= ~js.gap_vec(tp_arr, np.array([es_b]), 1.5).any(axis=1)
        ok_t &= ~js.gap_vec(tp_arr, np.array([tables['duct_b']]), 0.5).any(axis=1)
        ok_t &= ~js.gap_vec(tp_arr, np.array([[mx-3.0,my-3.0,mx+3.0,my+3.0] for mx,my in best_sel]), 0.0).any(axis=1)
        if ko: ok_t &= ~js.gap_vec(tp_arr, np.array([ko]), 0.5).any(axis=1)
        pts = [tables['tp_list'][i] for i in np.where(ok_t)[0]]
        pts = [p for p in pts if all(math.hypot(p[0] - hx, p[1] - hy) > hr + 1.6 for hx, hy, hr in fl.NPTH)]
        if len(pts) < 2: continue
        ecx, ecy = ((es_b[0]+es_b[2])/2, (es_b[1]+es_b[3])/2) if es_b else (0, -20)
        pts.sort(key=lambda p: math.hypot(p[0] - ecx, p[1] - ecy) + rng.uniform(0, 15))
        t1 = pts[0]
        t2 = next((p for p in pts[1:] if math.hypot(p[0]-t1[0], p[1]-t1[1]) >= 4.0), None)
        if t2 is None: continue
        return {'wire_pads': grp, 'mount_holes': best_sel, 'test_pads': [list(t1), list(t2)]}
    return None


def centroid(pads):
    return (sum(p[1] for p in pads) / len(pads), sum(p[2] for p in pads) / len(pads))


def quality_score(sol):
    s = 0.0
    c1 = (sum(p[1] for p in sol['EP1']['pads'])/4, sum(p[2] for p in sol['EP1']['pads'])/4)
    c2 = (sum(p[1] for p in sol['EP2']['pads'])/4, sum(p[2] for p in sol['EP2']['pads'])/4)
    d12 = math.hypot(c1[0] - c2[0], c1[1] - c2[1])
    s -= d12 * 6.0
    # prefer collinear or L-close neat arrangement: penalize huge distance > 25 extra
    if d12 > 28: s -= (d12 - 28) * 8
    d1p = math.hypot(c1[0] - 35.0, c1[1] - (-10.0))
    d2p = math.hypot(c2[0] - 35.0, c2[1] - (-10.0))
    s -= (d1p + d2p) * 3.0

    cm = (sum(p[1] for p in sol['J_MIC']['pads'])/7, sum(p[2] for p in sol['J_MIC']['pads'])/7)
    dm_mic = math.hypot(cm[0] - sol['mic']['xc_dev'], cm[1] - (-26.5))
    s -= dm_mic * 5.0

    mh = sol['extras']['mount_holes']
    ds = [math.hypot(mh[i][0]-mh[j][0], mh[i][1]-mh[j][1]) for i in range(4) for j in range(i+1, 4)]
    s += sum(ds) * 1.0
    for x, y in mh:
        edge_d = min(x+49, 49-x, y+32, 32-y)
        s -= edge_d * 2.5

    xd, yd = sol['EC11']['shaft_dev']
    s -= abs(xd - 23.0) * 1.2 + abs(yd - (-21.0)) * 1.2

    ko = sol['ESP32']['ko']
    ix0, iy0 = max(ko[0], -49), max(ko[1], -32)
    ix1, iy1 = min(ko[2], 49), min(ko[3], 32)
    ka_in = max(0, ix1-ix0) * max(0, iy1-iy0)
    s -= ka_in * 0.6

    # wire pads neatness & proximity to nuts
    wp = sol['extras']['wire_pads']
    if len(set(p[1] for p in wp)) == 1:
        s += 30.0
    wp_cx = sum(p[0] for p in wp)/4; wp_cy = sum(p[1] for p in wp)/4
    s -= (math.hypot(wp_cx - (-8.0), wp_cy - (-27.5))) * 1.5

    if sol.get('ep1_no_ch'): s -= 120
    if sol.get('ep2_no_ch'): s -= 120
    if sol.get('mp_no_ch'): s -= 150
    return s


def main():
    t0 = time.time()
    raw_es = fl.gen_esp(5)
    raw_ec = fl.gen_ec11(5)
    raw_jb = fl.gen_jbat(5)
    raw_ep4 = fl.gen_ph(4, 'H', 'std')
    raw_ep4_nc = []
    for c in raw_ep4:
        d = dict(c); d['clist'] = []; d['channels'] = []; d['ep_soldered'] = True; raw_ep4_nc.append(d)
    for c in raw_ep4: c['ep_soldered'] = False

    mp_std = fl.gen_ph(7, 'H', 'std')
    for c in mp_std: c['mp_soldered'] = False
    mp_nc = []
    for c in mp_std:
        d = dict(c); d['clist'] = []; d['channels'] = []; d['mp_soldered'] = True; mp_nc.append(d)
    raw_mp = mp_std + mp_nc
    raw_bt = fl.gen_ph(3, 'V')
    print('Pools ready.', flush=True)

    best_sol = None
    best_q = -1e18
    solutions_found = 0
    t_deadline = time.time() + 170.0
    trial = 0

    while time.time() < t_deadline and solutions_found < 220:
        xc = [20.0, -21.0, -15.0, -25.0][trial % 4]
        trial += 1
        mic_box = (xc - 9.6, -33.0, xc + 9.6, -20.5)
        ctx0 = fl.FC(mic_box)
        bad_mic = False
        for b, _ in ctx0.bodies:
            if not fl.gap_ok(mic_box, b, 0.4): bad_mic = True
        for rp in ctx0.pads:
            if not fl.gap_ok(mic_box, rp, 0.4): bad_mic = True
        for sx0, sy0, sx1, sy1, _ in fl.SCREEN_SMD:
            if not fl.gap_ok(mic_box, (sx0, sy0, sx1, sy1), 0): bad_mic = True
        if bad_mic: continue

        rng = random.Random(trial * 7919 + 13)
        pools = {
            'ESP': [c for c in raw_es if ctx0.ok(c, is_esp=True)],
            'EP1': [c for c in raw_ep4 if ctx0.ok(c)] + [c for c in raw_ep4_nc if ctx0.ok(c)],
            'MP': [c for c in raw_mp if ctx0.ok(c)],
            'BT': [c for c in raw_bt if ctx0.ok(c)],
        }
        pools['EP2'] = pools['EP1']
        # random subsample pools to diversify between trials (keep channel-mode ones prominent)
        ep_full = [c for c in pools['EP1'] if not c.get('ep_soldered')]
        ep_nc = [c for c in pools['EP1'] if c.get('ep_soldered')]
        rng.shuffle(ep_full); rng.shuffle(ep_nc)
        pools['EP1'] = (ep_full[:700] + ep_nc[:120])
        pools['EP2'] = pools['EP1']
        mp_full = [c for c in pools['MP'] if not c.get('mp_soldered')]
        mp_nc2 = [c for c in pools['MP'] if c.get('mp_soldered')]
        rng.shuffle(mp_full); rng.shuffle(mp_nc2)
        pools['MP'] = mp_full[:800] + mp_nc2[:100]
        pools['BT'] = pools['BT'][:600]

        ec_ok = [c for c in raw_ec if ctx0.ok(c)]
        jb_ok = [c for c in raw_jb if ctx0.ok(c)]
        seeds = []
        for e in ec_ok:
            c1 = ctx0.copy(); c1.add(e)
            for j in jb_ok:
                if c1.ok(j):
                    c2 = c1.copy(); c2.add(j)
                    seeds.append((e, j, c2))
        rng.shuffle(seeds)
        tables = precompute_tables_q(mic_box, xc)
        t_trial_end = min(t_deadline, time.time() + 3.0)

        found_list = []

        def dfs(rem, ctx, ch):
            if time.time() > t_trial_end or len(found_list) >= 6:
                return
            if not rem:
                ex = check_extras_q(ctx, tables, rng, min_mh_dist=21.0)
                if ex is not None:
                    found_list.append((dict(ch), ex))
                return
            best_var = None; best_list = None
            for v in rem:
                vc = [c for c in pools[v] if ctx.ok(c, is_esp=(v == 'ESP'))]
                if not vc: return
                if best_list is None or len(vc) < len(best_list):
                    best_list = vc; best_var = v
                    if len(best_list) == 1: break
            # branch ordering
            cand = best_list[:]
            rng.shuffle(cand)
            cand = cand[:22]
            for c in cand:
                nctx = ctx.copy(); nctx.add(c)
                nch = dict(ch); nch[best_var] = c
                nrem = [v for v in rem if v != best_var]
                dfs(nrem, nctx, nch)
                if len(found_list) >= 6 or time.time() > t_trial_end:
                    return

        # choose seed order preferring right-bottom EC11
        seeds.sort(key=lambda s: -s[0]['shaft_dev'][0]*0.5 - abs(s[0]['shaft_dev'][1]+22)*0.3 + rng.uniform(0, 25))
        for e, j, sctx in seeds:
            if time.time() > t_trial_end: break
            dfs(['ESP', 'EP1', 'EP2', 'MP', 'BT'], sctx, {'EC': e, 'JB': j})

        for ch, ex in found_list:
            out = {
                'mic': {'xc_dev': xc, 'module_box_k': list(mic_box), 'duct_box_k': [xc - 6.0, -32.3, xc + 6.0, -22.5]},
                'EC11': {'ox': ch['EC']['ox'], 'oy': ch['EC']['oy'], 'deg': ch['EC']['deg'], 'shaft_dev': list(ch['EC']['shaft_dev']), 'pads': [(p[0], p[1], p[2]) for p in ch['EC']['pads']]},
                'J_BAT': {'ox': ch['JB']['ox'], 'oy': ch['JB']['oy'], 'deg': ch['JB']['deg'], 'pads': [(p[0], p[1], p[2]) for p in ch['JB']['pads']]},
                'ESP32': {'ox': ch['ESP']['ox'], 'oy': ch['ESP']['oy'], 'deg': ch['ESP']['deg'], 'ko': list(ch['ESP']['ko']), 'body': list(ch['ESP']['body']), 'pads': [(p[0], p[1], p[2]) for p in ch['ESP']['pads']]},
                'EP1': {'ox': ch['EP1']['ox'], 'oy': ch['EP1']['oy'], 'deg': ch['EP1']['deg'], 'pads': [(str(i+1), p[1], p[2]) for i, p in enumerate(ch['EP1']['pads'])]},
                'EP2': {'ox': ch['EP2']['ox'], 'oy': ch['EP2']['oy'], 'deg': ch['EP2']['deg'], 'pads': [(str(i+1), p[1], p[2]) for i, p in enumerate(ch['EP2']['pads'])]},
                'J_MIC': {'ox': ch['MP']['ox'], 'oy': ch['MP']['oy'], 'deg': ch['MP']['deg'], 'pads': [(p[0], p[1], p[2]) for p in ch['MP']['pads']]},
                'J_BOOT': {'ox': ch['BT']['ox'], 'oy': ch['BT']['oy'], 'deg': ch['BT']['deg'], 'pads': [(p[0], p[1], p[2]) for p in ch['BT']['pads']]},
                'extras': ex,
                'ep1_no_ch': bool(ch['EP1'].get('ep_soldered')),
                'ep2_no_ch': bool(ch['EP2'].get('ep_soldered')),
                'mp_no_ch': bool(ch['MP'].get('mp_soldered')),
                'ep1_ch': [list(x) for x in ch['EP1']['clist']], 'ep2_ch': [list(x) for x in ch['EP2']['clist']],
                'mp_ch': [list(x) for x in ch['MP']['clist']], 'jb_ch': [list(x) for x in ch['JB']['clist']],
            }
            q = quality_score(out)
            solutions_found += 1
            if q > best_q:
                best_q = q
                best_sol = out
                json.dump(best_sol, open(r'D:/prowork/2026-12-29-20-39-26/scripts/tht_solution.json', 'w'), indent=2)
                print(f'New BEST q={q:.1f} at trial {trial}, found_total={solutions_found}, t={time.time()-t0:.1f}s', flush=True)

    print(f'Done optimization: {solutions_found} complete solutions evaluated, best_q={best_q:.1f}', flush=True)
    if best_sol:
        draw_best(best_sol)
        print('Best key positions:')
        for k in ('mic', 'EC11', 'J_BAT', 'ESP32', 'EP1', 'EP2', 'J_MIC', 'J_BOOT', 'extras'):
            v = best_sol[k]
            print(' ', k, {kk: vv for kk, vv in v.items() if kk != 'pads'} if isinstance(v, dict) else v)


def draw_best(out):
    from PIL import Image, ImageDraw
    S = 16
    im = Image.new('RGB', (int(112*S), int(80*S)), (250,250,250))
    d = ImageDraw.Draw(im)
    def px(x,y): return ((x+56)*S, (y+40)*S)
    def rect(r, fill=None, outline=None, w=2): d.rectangle([px(r[0],r[1]), px(r[2],r[3])], fill=fill, outline=outline, width=w)
    rect((-49,-32,49,32), fill=(225,242,225), outline=(0,100,0), w=3)
    for x in range(-45,46,5):
        d.line([px(x,-32),px(x,32)], fill=(195,215,195)); d.text(px(x-2,-35.5), str(x), fill=(0,0,0))
    for y in range(-30,31,5):
        d.line([px(-49,y),px(49,y)], fill=(195,215,195)); d.text(px(-55,y-1), str(y), fill=(0,0,0))
    rect(fl.CUT, fill=(255,255,255), outline=(200,0,0), w=2)
    d.text(px(-20, 10), 'BAT CUTOUT', fill=(180,0,0))
    rect(fl.P1N, fill=(255,255,255), outline=(200,0,0), w=2)
    d.text(px(33, -10), 'P1 NOTCH', fill=(180,0,0))
    for x0,y0,x1,y1,zb in fl.SCREEN_SMD:
        rect((x0,y0,x1,y1), fill=(255,228,205), outline=(230,150,80), w=1)
    rect(fl.SCR_PCB, outline=(80,140,255), w=1)
    d.text(px(-48, -9), 'Screen PCB Z=11.7', fill=(40,90,220))
    rect(out['mic']['module_box_k'], fill=(255,244,175), outline=(160,130,0), w=2)
    rect(out['mic']['duct_box_k'], fill=(250,220,130), outline=(150,100,0), w=2)
    d.text(px(out['mic']['module_box_k'][0]+2, out['mic']['module_box_k'][1]+2), 'MIC MOD', fill=(110,80,0))
    ko = out['ESP32']['ko']
    d.rectangle([px(max(ko[0],-49), max(ko[1],-32)), px(min(ko[2],49), min(ko[3],32))], outline=(255,0,255), width=2)
    eb = out['ESP32']['body']
    rect(eb, fill=(180,215,250), outline=(40,80,180), w=2)
    for num,x,y in out['ESP32']['pads']:
        rect((x-0.45, y-0.65, x+0.45, y+0.65), fill=(180,40,40))
    d.text(px((eb[0]+eb[2])/2-5, (eb[1]+eb[3])/2-1), 'ESP32', fill=(20,40,140))
    for chkey in ('ep1_ch', 'ep2_ch', 'mp_ch', 'jb_ch'):
        for ch in out.get(chkey, []):
            d.rectangle([px(ch[0],ch[1]), px(ch[2],ch[3])], outline=(0,180,180), width=2)
    for f in fl.FIXED.values():
        for b, _ in f['blist']:
            d.rectangle([px(b[0],b[1]), px(b[2],b[3])], outline=(120,80,180), width=1)
        for r in f['prects']:
            rect(r, fill=(170,50,50))
    for k in ('EC11','J_BAT','EP1','EP2','J_MIC','J_BOOT'):
        for num,x,y in out[k]['pads']:
            d.ellipse([px(x-0.85,y-0.85),px(x+0.85,y+0.85)], fill=(220,50,50), outline=(100,0,0))
            d.text(px(x-1.2, y-0.7), str(num), fill=(255,255,255))
        xs=[p[1] for p in out[k]['pads']]; ys=[p[2] for p in out[k]['pads']]
        d.text(px(min(xs)-2, max(ys)+1.2), k, fill=(0,0,170))
    sx, sy = out['EC11']['shaft_dev']
    d.ellipse([px(sx-7.9,-sy-7.9),px(sx+7.9,-sy+7.9)], outline=(220,0,120), width=2)
    d.text(px(sx-3.5, -sy-1), 'KNOB', fill=(200,0,100))
    ex = out['extras']
    for i,(mx,my) in enumerate(ex['mount_holes']):
        d.ellipse([px(mx-1.25,my-1.25),px(mx+1.25,my+1.25)], fill=(255,255,255), outline=(0,0,0), width=3)
        d.text(px(mx-1.5, my-5.5), f'MH{i+1}', fill=(0,0,0))
    for wx,wy in ex['wire_pads']:
        d.ellipse([px(wx-1.0,wy-1.0),px(wx+1.0,wy+1.0)], fill=(230,190,50), outline=(120,80,0))
    for i,(tx,ty) in enumerate(ex['test_pads']):
        d.ellipse([px(tx-1.0,ty-1.0),px(tx+1.0,ty+1.0)], fill=(0,200,200), outline=(0,100,100))
        d.text(px(tx+1,ty-1), 'TP'+str(i+1), fill=(0,110,110))
    im.save(r'D:/prowork/2026-12-29-20-39-26/.research/tht_solution_best.png')
    print('Saved .research/tht_solution_best.png', flush=True)


if __name__ == '__main__':
    main()
