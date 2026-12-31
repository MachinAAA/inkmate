"""Final consolidated mainboard large-component placement with ko pad exclusion and full extras."""
import json, math, random, time, sys
import numpy as np
sys.path.insert(0, r'D:/prowork/2026-12-29-20-39-26/scripts')
import fast_layout as fl
import joint_search as js

# Patch FC.ok to also forbid candidate pads in self.ko (ESP32 antenna copper keepout)
_orig_ok = fl.FC.ok
def patched_ok(self, c, is_esp=False, pad_gap=0.85):
    if not _orig_ok(self, c, is_esp=is_esp, pad_gap=pad_gap):
        return False
    if self.ko is not None:
        ko = self.ko
        for r in c['prects']:
            if not fl.gap_ok(r, ko, 0.2):
                return False
        for sr in c['srects']:
            if not fl.gap_ok(sr, ko, 0.3):
                return False
    return True
fl.FC.ok = patched_ok


def solve_extras_for(ctx, xc, duct_b, rng):
    mic_box = ctx.mic
    ko = ctx.ko
    cpads = np.array(ctx.pads)
    cbs_b = np.array([b for b, _ in ctx.bodies])
    chs_a = np.array(ctx.chs) if ctx.chs else np.zeros((0, 4))
    sls_a = np.array(ctx.sls) if ctx.sls else np.zeros((0, 4))
    sds = np.array([(sx0, sy0, sx1, sy1) for sx0, sy0, sx1, sy1, szb in fl.SCREEN_SMD if szb < 9.7])  # low screen metal boxes

    # --- 1. Mount hole candidates (M2: NPTH Ø2.2 -> r=1.1, head r=1.95) ---
    mh_list = []
    for mx in np.arange(-46.0, 46.01, 1.0):
        for my in np.arange(-30.0, 30.01, 1.0):
            mx, my = round(float(mx), 1), round(float(my), 1)
            hole_res = (mx - 1.75, my - 1.75, mx + 1.75, my + 1.75)
            head = (mx - 2.0, my - 2.0, mx + 2.0, my + 2.0)
            if mx - 1.1 < fl.BX0 + 1.2 or mx + 1.1 > fl.BX1 - 1.2 or my - 1.1 < fl.BY0 + 1.2 or my + 1.1 > fl.BY1 - 1.2:
                continue
            if not fl.gap_ok(hole_res, fl.CUT, 1.0) or not fl.gap_ok(hole_res, fl.P1N, 1.0): continue
            if any(not fl.gap_ok(hole_res, ur, 1.0) for ur in fl.USLOT_RECTS): continue
            if any(math.hypot(mx - hx, my - hy) < hr + 3.6 for hx, hy, hr in fl.NPTH): continue
            ha = np.array([head])
            if js.gap_vec(ha, cpads, 0.15).any(): continue
            if js.gap_vec(ha, cbs_b, 0.2).any(): continue
            if len(chs_a) and js.gap_vec(ha, chs_a, 0.1).any(): continue
            if len(sls_a) and js.gap_vec(ha, sls_a, 0.1).any(): continue
            if ko and not fl.gap_ok(head, tuple(ko), 0.4): continue
            # head (top Z~9.6) avoid low screen boxes sds
            if any(not fl.gap_ok(head, (float(r[0]), float(r[1]), float(r[2]), float(r[3])), 0.2) for r in sds): continue
            mh_list.append((mx, my))

    # Choose 4 well-spread mount holes (maximize min pairwise distance + perimeter closeness) via random multi-start
    mh_sel = None
    best_mh_sc = -1e9
    for _ in range(1200):
        if len(mh_list) < 4: break
        pool = mh_list[:]
        rng.shuffle(pool)
        sel = [pool[0]]
        for p in pool[1:]:
            if all(math.hypot(p[0]-q[0], p[1]-q[1]) >= 18.0 for q in sel):
                sel.append(p)
                if len(sel) == 4: break
        if len(sel) < 4: continue
        ds = sum(math.hypot(sel[i][0]-sel[j][0], sel[i][1]-sel[j][1]) for i in range(4) for j in range(i+1, 4))
        per_d = sum(min(x+49, 49-x, y+32, 32-y) for x, y in sel)
        sc = ds - per_d * 5.0
        if sc > best_mh_sc:
            best_mh_sc = sc; mh_sel = sel
    if mh_sel is None:
        return None

    mh_res_arr = np.array([[mx-1.75, my-1.75, mx+1.75, my+1.75] for mx, my in mh_sel])
    mh_head_arr = np.array([[mx-2.1, my-2.1, mx+2.1, my+2.1] for mx, my in mh_sel])

    # --- 2. Wire pads (4 THT Ø2.2 pad drill 1.0, hw=1.1) ---
    w_groups = []
    for pitch in (8.0, 7.0, 6.5):
        for ox in range(-34, 26, 1):
            for oy in range(-30, -9, 1):
                w_groups.append((1, [(float(ox + i*pitch), float(oy)) for i in range(4)]))
    for bx in range(-34, 24, 2):
        for by in range(-30, -10, 2):
            w_groups.append((2, [(float(bx), float(by)), (float(bx+6.5), float(by)), (float(bx), float(by+6.5)), (float(bx+6.5), float(by+6.5))]))

    nuts = [(-20.0, -27.5), (-12.0, -27.5), (-4.0, -27.5), (4.0, -27.5)]
    import itertools
    best_wp = None; best_wp_cost = 1e9
    for kind, grp in w_groups:
        pr = np.array([[x-1.1, y-1.1, x+1.1, y+1.1] for x, y in grp])
        if np.any(pr[:,0] < fl.BX0+1) or np.any(pr[:,2] > fl.BX1-1) or np.any(pr[:,1] < fl.BY0+1) or np.any(pr[:,3] > fl.BY1-1): continue
        if np.any(js.rect_gap_vec(pr, cpads) < 0.9): continue
        if np.any(js.gap_vec(pr, cbs_b, 0.3).any(axis=1)): continue
        if len(chs_a) and np.any(js.gap_vec(pr, chs_a, 0.2).any(axis=1)): continue
        if len(sls_a) and np.any(js.rect_gap_vec(pr, sls_a) < 1.0): continue
        if np.any(js.gap_vec(pr, mh_res_arr, 0.2).any(axis=1)) or np.any(js.gap_vec(pr, mh_head_arr, 0.0).any(axis=1)): continue
        if ko and np.any(js.gap_vec(pr, np.array([ko]), 0.4).any(axis=1)): continue
        if any(not fl.gap_ok(tuple(r), fl.CUT, 1.0) or not fl.gap_ok(tuple(r), fl.P1N, 1.0) for r in pr): continue
        # avoid MIC box & duct
        if any(not fl.gap_ok(tuple(r), mic_box, 1.0) or not fl.gap_ok(tuple(r), duct_b, 1.0) for r in pr): continue
        if any(not fl.gap_ok(tuple(r), (float(sr[0]),float(sr[1]),float(sr[2]),float(sr[3])), 0.3) for r in pr for sr in sds): continue

        if kind == 1:
            pts_x = sorted(grp, key=lambda p: p[0])
            wl = sum(math.hypot(px-nx, py-ny) for (px,py),(nx,ny) in zip(pts_x, nuts))
        else:
            wl = min(sum(math.hypot(px-nx, py-ny) for (px,py),(nx,ny) in zip(perm, nuts)) for perm in itertools.permutations(grp))
        cost = wl - (12.0 if kind == 1 else 0.0) + rng.uniform(0, 4)
        if cost < best_wp_cost:
            best_wp_cost = cost; best_wp = grp
    if best_wp is None:
        return None
    best_perm = min(itertools.permutations(best_wp), key=lambda perm: sum(math.hypot(px-nx, py-ny) for (px,py),(nx,ny) in zip(perm, nuts)))
    wire_net_map = [[net, [round(float(p[0]), 2), round(float(p[1]), 2)]] for net, p in zip(['5V_DOCK', 'GND', 'USB_DP_RAW', 'USB_DM_RAW'], best_perm)]

    wp_pr = np.array([[p[1][0]-1.1, p[1][1]-1.1, p[1][0]+1.1, p[1][1]+1.1] for p in wire_net_map])
    all_pads2 = np.vstack([cpads, wp_pr, mh_res_arr])

    # --- 3. Two test pads (Ø2.0 drill 1.0, hw=1.0) near ESP32 but clean ---
    es_b = ctx.esp_body
    tp_cands = []
    for tx in np.arange(-46.0, 46.01, 1.0):
        for ty in np.arange(-30.0, 30.01, 1.0):
            r = (tx-1.0, ty-1.0, tx+1.0, ty+1.0)
            if r[0] < fl.BX0+1.2 or r[2] > fl.BX1-1.2 or r[1] < fl.BY0+1.2 or r[3] > fl.BY1-1.2: continue
            if not fl.gap_ok(r, fl.CUT, 1.2) or not fl.gap_ok(r, fl.P1N, 1.2): continue
            if any(not fl.gap_ok(r, ur, 1.2) for ur in fl.USLOT_RECTS): continue
            if ko and not fl.gap_ok(r, tuple(ko), 0.5): continue
            if es_b and not fl.gap_ok(r, tuple(es_b), 1.0): continue
            ta = np.array([r])
            if js.gap_vec(ta, all_pads2, 0.5).any(): continue
            if js.gap_vec(ta, cbs_b, 0.3).any(): continue
            if len(chs_a) and js.gap_vec(ta, chs_a, 0.2).any(): continue
            if len(sls_a) and js.rect_gap_vec(ta, sls_a)[0][0] < 1.0: continue
            if any(not fl.gap_ok(r, (mx-2.3,my-2.3,mx+2.3,my+2.3), 0.2) for mx,my in mh_sel): continue
            ecx, ecy = (es_b[0]+es_b[2])/2, (es_b[1]+es_b[3])/2 if es_b else (0, -20)
            tp_cands.append((math.hypot(tx-ecx, ty-ecy), (round(float(tx),1), round(float(ty),1))))
    tp_cands.sort()
    tp_pair = None
    for i in range(min(len(tp_cands), 30)):
        for j in range(i+1, min(len(tp_cands), 100)):
            a, b = tp_cands[i][1], tp_cands[j][1]
            if math.hypot(a[0]-b[0], a[1]-b[1]) >= 5.0:
                tp_pair = (list(a), list(b)); break
        if tp_pair: break
    if tp_pair is None:
        return None
    return {'mount_holes_m2': [list(p) for p in mh_sel], 'wire_pad_nets': wire_net_map,
            'test_pad_nets': [['TP_IO16', tp_pair[0]], ['TP_IO42', tp_pair[1]]]}


def quality(sol):
    s = 0.0
    c1 = (sum(p[1] for p in sol['EP1']['pads'])/4, sum(p[2] for p in sol['EP1']['pads'])/4)
    c2 = (sum(p[1] for p in sol['EP2']['pads'])/4, sum(p[2] for p in sol['EP2']['pads'])/4)
    d12 = math.hypot(c1[0]-c2[0], c1[1]-c2[1])
    d1p = math.hypot(c1[0]-35.0, c1[1]+10.0)
    d2p = math.hypot(c2[0]-35.0, c2[1]+10.0)
    s -= (d12 * 4.0 + (d1p + d2p) * 2.5)
    # J_MIC pads closeness to MIC duct (for soldered wires shorter is better)
    cm = (sum(p[1] for p in sol['J_MIC']['pads'])/7, sum(p[2] for p in sol['J_MIC']['pads'])/7)
    s -= math.hypot(cm[0] - sol['mic']['xc_dev'], cm[1] - (-22.0)) * 2.5
    # mount spread
    mh = sol['mount_holes_m2']
    ds = sum(math.hypot(mh[i][0]-mh[j][0], mh[i][1]-mh[j][1]) for i in range(4) for j in range(i+1, 4))
    s += ds * 1.2
    per_d = sum(min(x+49, 49-x, y+32, 32-y) for x, y in mh)
    s -= per_d * 6.0
    # wire length to nuts
    wp = sol['wire_pad_nets']
    s -= sum(math.hypot(pos[0]-nx, pos[1]-(-27.5)) for (_, pos), nx in zip(wp, [-20, -12, -4, 4])) * 1.0
    # EC shaft pos
    xd, yd = sol['EC11']['shaft_dev']
    s -= abs(xd - 22.0) + abs(yd - (-18.0)) * 0.8
    # antenna ko inside board penalty
    ko = sol['ESP32']['ko']
    ix0, iy0 = max(ko[0], -49), max(ko[1], -32)
    ix1, iy1 = min(ko[2], 49), min(ko[3], 32)
    s -= max(0, ix1-ix0) * max(0, iy1-iy0) * 0.15
    return s


def main():
    t0 = time.time()
    raw_es = fl.gen_esp(5)
    raw_ec = fl.gen_ec11(5)
    raw_jb = fl.gen_jbat(5)
    raw_ep4 = fl.gen_ph(4, 'H', 'std')
    mp_std = fl.gen_ph(7, 'H', 'std')
    mp_nc = [dict(c, clist=[], channels=[], mp_soldered=True) for c in mp_std]
    raw_mp = mp_std + mp_nc
    raw_bt = fl.gen_ph(3, 'V')

    best_sol = None; best_q = -1e18
    collected = 0
    t_dead = time.time() + 155.0
    rng = random.Random(20261230)
    xc_opts = [20.0, -21.0, -25.0, -15.0]

    for trial in range(40):
        if time.time() > t_dead or collected >= 35: break
        xc = xc_opts[trial % len(xc_opts)]
        mic_box = (xc - 9.6, -33.0, xc + 9.6, -20.5)
        duct_b = (xc - 6.0, -32.3, xc + 6.0, -22.5)
        ctx0 = fl.FC(mic_box)
        bad_mic = False
        for b, _ in ctx0.bodies:
            if not fl.gap_ok(mic_box, b, 0.4): bad_mic = True
        for rp in ctx0.pads:
            if not fl.gap_ok(mic_box, rp, 0.4): bad_mic = True
        for sx0, sy0, sx1, sy1, _ in fl.SCREEN_SMD:
            if not fl.gap_ok(mic_box, (sx0, sy0, sx1, sy1), 0): bad_mic = True
        if bad_mic: continue

        pools = {
            'ESP': [c for c in raw_es if ctx0.ok(c, is_esp=True)],
            'EP1': [c for c in raw_ep4 if ctx0.ok(c)],
            'MP': [c for c in raw_mp if ctx0.ok(c)],
            'BT': [c for c in raw_bt if ctx0.ok(c)],
        }
        pools['EP2'] = pools['EP1']
        ec_ok = [c for c in raw_ec if ctx0.ok(c)]
        jb_ok = [c for c in raw_jb if ctx0.ok(c)]
        seeds = []
        for e in ec_ok:
            c1 = ctx0.copy(); c1.add(e)
            for j in jb_ok:
                if c1.ok(j):
                    c2 = c1.copy(); c2.add(j); seeds.append((e, j, c2))
        rng.shuffle(seeds)
        if not pools['ESP'] or not seeds: continue

        t_end_t = min(t_dead, time.time() + 7.0)
        found = []

        def dfs(rem, ctx, ch):
            if time.time() > t_end_t or len(found) >= 3:
                return
            if not rem:
                ex = solve_extras_for(ctx, xc, duct_b, rng)
                if ex is not None:
                    found.append((dict(ch), ex))
                return
            best_var = None; best_list = None
            for v in rem:
                vc = [c for c in pools[v] if ctx.ok(c, is_esp=(v == 'ESP'))]
                if not vc: return
                if v == 'MP':
                    w = [c for c in vc if not c.get('mp_soldered')]
                    nw = [c for c in vc if c.get('mp_soldered')]
                    rng.shuffle(w); rng.shuffle(nw)
                    vc = w + nw[:max(20, len(nw)//6)]
                else:
                    rng.shuffle(vc)
                if best_list is None or len(vc) < len(best_list):
                    best_list = vc; best_var = v
                    if len(best_list) <= 2: break
            cand = best_list[:24]
            for c in cand:
                nctx = ctx.copy(); nctx.add(c)
                nch = dict(ch); nch[best_var] = c
                nrem = [v for v in rem if v != best_var]
                dfs(nrem, nctx, nch)
                if len(found) >= 3 or time.time() > t_end_t:
                    return

        for e, j, sctx in seeds[:18]:
            if time.time() > t_end_t: break
            dfs(['ESP', 'EP1', 'EP2', 'MP', 'BT'], sctx, {'EC': e, 'JB': j})

        for ch, ex in found:
            mp = ch['MP']
            out = {
                'mic': {'xc_dev': xc, 'module_box_k': list(mic_box), 'duct_box_k': list(duct_b)},
                'J_MIC_use_soldered_wires': True,  # we will use a 7-hole THT solder pad row for J_MIC regardless (no plastic body/pins)
                'J_MIC_header_geom': bool(mp['clist']),  # False means current placement had no plug channel
                'EC11': {'ox': ch['EC']['ox'], 'oy': ch['EC']['oy'], 'deg': ch['EC']['deg'], 'shaft_dev': list(ch['EC']['shaft_dev']), 'pads': [(p[0], p[1], p[2]) for p in ch['EC']['pads']]},
                'J_BAT': {'ox': ch['JB']['ox'], 'oy': ch['JB']['oy'], 'deg': ch['JB']['deg'], 'pads': [(p[0], p[1], p[2]) for p in ch['JB']['pads']]},
                'ESP32': {'ox': ch['ESP']['ox'], 'oy': ch['ESP']['oy'], 'deg': ch['ESP']['deg'], 'ko': list(ch['ESP']['ko']), 'body': list(ch['ESP']['body']), 'pads': [(p[0], p[1], p[2]) for p in ch['ESP']['pads']]},
                'EP1': {'ox': ch['EP1']['ox'], 'oy': ch['EP1']['oy'], 'deg': ch['EP1']['deg'], 'pads': [(str(i+1), p[1], p[2]) for i, p in enumerate(ch['EP1']['pads'])]},
                'EP2': {'ox': ch['EP2']['ox'], 'oy': ch['EP2']['oy'], 'deg': ch['EP2']['deg'], 'pads': [(str(i+1), p[1], p[2]) for i, p in enumerate(ch['EP2']['pads'])]},
                'J_MIC': {'ox': mp['ox'], 'oy': mp['oy'], 'deg': mp['deg'], 'pads': [(str(i+1), p[1], p[2]) for i, p in enumerate(mp['pads'])]},
                'J_BOOT': {'ox': ch['BT']['ox'], 'oy': ch['BT']['oy'], 'deg': ch['BT']['deg'], 'pads': [(p[0], p[1], p[2]) for p in ch['BT']['pads']]},
                'ep1_ch': [list(x) for x in ch['EP1']['clist']], 'ep2_ch': [list(x) for x in ch['EP2']['clist']], 'jb_ch': [list(x) for x in ch['JB']['clist']],
            }
            out.update(ex)
            # note: J_MIC positions from mp (7P header) work as 7-hole solder pads WITHOUT plastic body too (removing body only relaxes!)
            q = quality(out)
            collected += 1
            if q > best_q:
                best_q = q; best_sol = out
                json.dump(best_sol, open(r'D:/prowork/2026-12-29-20-39-26/scripts/tht_solution.json', 'w'), indent=2)
                print(f'New best q={q:.1f} trial {trial} collected {collected} t={time.time()-t0:.1f}s', flush=True)

    print(f'FINISHED: evaluated {collected} full solutions, best_q={best_q:.1f}', flush=True)
    if best_sol:
        # draw map
        draw_final(best_sol)


def draw_final(sol):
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
    rect(fl.CUT, fill=(255,255,255), outline=(200,0,0), w=2); d.text(px(-20, 10), 'BAT CUTOUT', fill=(180,0,0))
    rect(fl.P1N, fill=(255,255,255), outline=(200,0,0), w=2); d.text(px(33, -10), 'P1 NOTCH', fill=(180,0,0))
    for x0,y0,x1,y1,zb in fl.SCREEN_SMD:
        rect((x0,y0,x1,y1), fill=(255,238,222), outline=(235,180,130), w=1)
    rect(fl.SCR_PCB, outline=(80,140,255), w=1)
    for ur in fl.USLOT_RECTS: rect(ur, fill=(255,255,255), outline=(80,80,80), w=1)
    for hx, hy, hr in fl.NPTH: d.ellipse([px(hx-hr,hy-hr), px(hx+hr,hy+hr)], fill=(255,255,255), outline=(60,60,60), width=2)
    rect(sol['mic']['module_box_k'], fill=(255,244,175), outline=(160,130,0), w=2)
    rect(sol['mic']['duct_box_k'], fill=(250,220,130), outline=(150,100,0), w=2)
    d.text(px(sol['mic']['module_box_k'][0]+1, sol['mic']['module_box_k'][1]+1), 'MIC MOD', fill=(110,80,0))
    ko = sol['ESP32']['ko']
    d.rectangle([px(max(ko[0],-49), max(ko[1],-32)), px(min(ko[2],49), min(ko[3],32))], outline=(255,0,255), width=2)
    eb = sol['ESP32']['body']
    rect(eb, fill=(180,215,250), outline=(40,80,180), w=2)
    d.text(px((eb[0]+eb[2])/2-5, (eb[1]+eb[3])/2-1), 'ESP32', fill=(20,40,140))
    for num,x,y in sol['ESP32']['pads']:
        rect((x-0.45, y-0.6, x+0.45, y+0.6), fill=(180,40,40))
    for ch in sol.get('ep1_ch',[]) + sol.get('ep2_ch',[]) + sol.get('jb_ch',[]):
        d.rectangle([px(ch[0],ch[1]), px(ch[2],ch[3])], outline=(0,180,180), width=2)
    for f in fl.FIXED.values():
        for b, _ in f['blist']: d.rectangle([px(b[0],b[1]), px(b[2],b[3])], outline=(120,80,180), width=1)
        for r in f['prects']: rect(r, fill=(170,50,50))
    for k in ('EC11','J_BAT','EP1','EP2','J_MIC','J_BOOT'):
        for num,x,y in sol[k]['pads']:
            d.ellipse([px(x-0.85,y-0.85),px(x+0.85,y+0.85)], fill=(220,50,50), outline=(100,0,0))
        xs=[p[1] for p in sol[k]['pads']]; ys=[p[2] for p in sol[k]['pads']]
        d.text(px(min(xs)-2, max(ys)+1.2), k, fill=(0,0,170))
    sx, sy = sol['EC11']['shaft_dev']
    d.ellipse([px(sx-7.9,-sy-7.9),px(sx+7.9,-sy+7.9)], outline=(220,0,120), width=2)
    d.text(px(sx-3.5, -sy-1), 'KNOB', fill=(200,0,100))
    for i,(mx,my) in enumerate(sol['mount_holes_m2']):
        d.ellipse([px(mx-2.0,my-2.0),px(mx+2.0,my+2.0)], outline=(0,120,0), width=1)
        d.ellipse([px(mx-1.1,my-1.1),px(mx+1.1,my+1.1)], fill=(255,255,255), outline=(0,0,0), width=3)
        d.text(px(mx-2, my-5.0), f'H{i+1}', fill=(0,90,0))
    for net,(wx,wy) in sol['wire_pad_nets']:
        d.ellipse([px(wx-1.1,wy-1.1),px(wx+1.1,wy+1.1)], fill=(240,200,60), outline=(120,80,0), width=2)
        d.text(px(wx-2.5, wy-4.0), net.replace('_RAW',''), fill=(140,80,0))
    for lbl,(tx,ty) in sol['test_pad_nets']:
        d.ellipse([px(tx-1.0,ty-1.0),px(tx+1.0,ty+1.0)], fill=(0,200,200), outline=(0,100,100))
        d.text(px(tx+1.2,ty-1.2), lbl.replace('TP_',''), fill=(0,110,110))
    im.save(r'D:/prowork/2026-12-29-20-39-26/.research/tht_final_map.png')
    print('Saved .research/tht_final_map.png', flush=True)


if __name__ == '__main__':
    main()
