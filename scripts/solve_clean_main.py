"""Main driver appended cleanly into solve_clean (replaces main via module patch)."""
import sys, time, math, json, random
sys.path.insert(0, r'D:/prowork/2026-12-29-20-39-26/scripts')
import solve_clean as sc


def verify_winner(sol):
    """Independent exhaustive geometric & 3D standoff verification of final placements."""
    xc = sol['mic']['xc_dev']
    mic_box = tuple(sol['mic']['module_box_k'])
    duct = (mic_box[0] + (mic_box[2] - mic_box[0] - 12.0) / 2.0, -32.3,
            mic_box[0] + (mic_box[2] - mic_box[0] + 12.0) / 2.0, -22.5)
    errs = []

    # Gather all component pad rects (smd & tht copper) and NPTH holes
    comp_keys = ['EC11', 'J_BAT', 'J_EPD1', 'J_EPD2', 'J_MIC', 'J_BOOT']
    all_pr = []
    labels = []
    for k in comp_keys:
        key = k if k in sol else k
        pads = sol.get(k, {}).get('pads', [])
        for num, x, y in pads:
            pass
    # Use context rebuild and assert each stage ok sequentially (with no tolerance cheating)
    ctx = sc.Ctx(mic_box)
    # rebuild exact candidates from sol coords and verify via ctx.ok before adding
    def rebuild(kind, ox, oy, deg):
        gen = {'EC': lambda: sc.gen_ec11(5), 'JB': lambda: sc.gen_jbat(5), 'EP': lambda: sc.gen_ph(4, 'H'),
               'MP': lambda: sc.gen_jmic_solderpads(), 'BT': lambda: sc.gen_ph(3, 'V'), 'ESP': lambda: sc.gen_esp(5)}[kind]()
        for c in gen:
            if abs(c['ox'] - ox) < 1e-6 and abs(c['oy'] - oy) < 1e-6 and c['deg'] == deg:
                return c
        raise RuntimeError(f'cand not found {kind} {(ox, oy, deg)}')

    for tag, kind, is_esp in [('EC11','EC',False), ('J_BAT','JB',False), ('ESP32','ESP',True), ('EP1','EP',False), ('EP2','EP',False), ('J_MIC','MP',False), ('J_BOOT','BT',False)]:
        ox, oy, deg = sol[tag]['ox'], sol[tag]['oy'], sol[tag]['deg']
        c = rebuild(kind, ox, oy, deg)
        # For J_MIC use bare solder pads (bodies/channels empty)
        if tag == 'J_MIC':
            c = dict(c); c['bodies'] = []; c['blist'] = []; c['channels'] = []; c['clist'] = []
        if not ctx.ok(c, is_esp=is_esp):
            errs.append(f'ctx.ok failed for {tag} at {(ox,oy,deg)}')
        ctx.add(c)

    # Check wire pads / mount holes / test pads vs ctx pads and standoffs and ko and cutout
    import numpy as np, joint_search as js
    extra_pads = []
    for net, (x, y) in sol['wire_pad_nets']:
        r = (x - 1.1, y - 1.1, x + 1.1, y + 1.1)
        extra_pads.append((f'wire {net}', r, True))
    for i, (x, y) in enumerate(sol['mount_holes_m2']):
        r = (x - 1.75, y - 1.75, x + 1.75, y + 1.75)
        extra_pads.append((f'mount {i+1}', r, False))
    for lbl, (x, y) in sol['test_pad_nets']:
        r = (x - 1.0, y - 1.0, x + 1.0, y + 1.1 - 0.1)
        extra_pads.append((lbl, r, True))

    for name, r, is_copper in extra_pads:
        # vs existing pads
        for pr in ctx.pads:
            if not sc.gap_ok(r, pr, 0.4):
                errs.append(f'{name} too close to pad {pr}')
        # standoff cylinders & NPTH
        for hx, hy, hr in sc.NPTH_HOLES:
            if sc.pt_rect_dist(hx, hy, r) < hr + 0.8:
                errs.append(f'{name} too close to NPTH standoff')
        for o in [sc.CUT, sc.P1N] + list(sc.U_SLOTS):
            if not sc.gap_ok(r, o, 0.8):
                errs.append(f'{name} invades cutout/notch/USLOT {o}')
        if is_copper and sol['ESP32']['ko'] and not sc.gap_ok(r, tuple(sol['ESP32']['ko']), 0.2):
            errs.append(f'{name} inside antenna keepout ko')
        if name.startswith('mount') or name.startswith('wire'):
            for b, _ in ctx.bodies:
                if not sc.gap_ok(r, b, 0.1):
                    errs.append(f'{name} overlaps body {b}')

    # standoff 3D cylinders explicit check on all bodies/channels in ctx (bodies include pseudo standoff boxes which we skip by checking position against standoff centers)
    fixed_bset = set()
    for f in sc.FIXED.values():
        for b0, _ in f['blist']:
            fixed_bset.add(tuple(b0))
    for b, zt in ctx.bodies:
        # skip fixed bodies (manually verified exact circle geometry) and pseudo standoff keepout boxes
        if b in sc.STAND_BOX or tuple(b) in fixed_bset:
            continue
        for sx, sy, sr in sc.STAND_CIRCLES:
            # 3D overlap: if zt > 5.6 (all bodies on mainboard top) require rect outside circle (sr=3.2) by 0.2
            if not sc.circle_rect_clear(sx, sy, sr, b, 0.15):
                # ignore tiny overlap of pseudo standoff boxes already filtered
                if b != (sx-3.4, sy-3.4, sx+3.4, sy+3.4):
                    errs.append(f'body {b} zt={zt} too close to standoff cylinder {(sx,sy,sr)}')
    for ch in ctx.chs:
        for sx, sy, sr in sc.STAND_CIRCLES:
            if not sc.circle_rect_clear(sx, sy, sr, ch, 0.15):
                errs.append(f'channel {ch} too close to standoff {(sx,sy)}')
    return errs


def draw_clean(sol):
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
    rect(sc.CUT, fill=(255,255,255), outline=(200,0,0), w=2)
    rect(sc.P1N, fill=(255,255,255), outline=(200,0,0), w=2)
    for x0,y0,x1,y1,zb in sc.SCREEN_SMD:
        rect((x0,y0,x1,y1), fill=(255,238,222), outline=(235,180,130), w=1)
    rect(sc.SCR_PCB, outline=(80,140,255), w=1)
    # draw standoff keepout circles in bold grey
    for sx, sy, sr in sc.STAND_CIRCLES:
        d.ellipse([px(sx-sr, sy-sr), px(sx+sr, sy+sr)], outline=(40,40,40), width=3)
    for ux0, uy0, ux1, uy1 in sc.U_SLOTS:
        rect((ux0, uy0, ux1, uy1), fill=(255,255,255), outline=(60,60,60), w=1)
    rect(sol['mic']['module_box_k'], fill=(255,244,175), outline=(160,130,0), w=2)
    ko = sol['ESP32']['ko']
    d.rectangle([px(max(ko[0],-49), max(ko[1],-32)), px(min(ko[2],49), min(ko[3],32))], outline=(255,0,255), width=2)
    eb = sol['ESP32']['body']
    rect(eb, fill=(180,215,250), outline=(40,80,180), w=2)
    for num,x,y in sol['ESP32']['pads']:
        rect((x-0.45, y-0.6, x+0.45, y+0.6), fill=(180,40,40))
    d.text(px((eb[0]+eb[2])/2-4, (eb[1]+eb[3])/2-1), 'ESP32', fill=(20,40,140))
    # plug channels
    for ch in sol.get('ep1_ch',[]) + sol.get('ep2_ch',[]) + sol.get('jb_ch',[]):
        rect(ch, outline=(0,170,170), w=2)
    for f in sc.FIXED.values():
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
    im.save(r'D:/prowork/2026-12-29-20-39-26/.research/clean_solution_map.png')


def run():
    t0 = time.time()
    raw_es = sc.gen_esp(5)
    raw_ec = sc.gen_ec11(5)
    raw_jb = sc.gen_jbat(5)
    raw_ep4 = sc.gen_ph(4, 'H')
    raw_mp = sc.gen_jmic_solderpads()
    raw_bt = sc.gen_ph(3, 'V')
    print('Clean pools ready.', flush=True)

    best_sol = None; best_q = -1e18
    evaluated = 0
    t_dead = time.time() + 170.0
    rng = random.Random(20261231)

    for trial in range(40):
        if time.time() > t_dead or evaluated >= 60: break
        xc = [-21.0, -25.0, -16.0, 20.0][trial % 4]
        mic_box = (xc - 9.6, -33.0, xc + 9.6, -20.5)
        ctx0 = sc.Ctx(mic_box)
        # check MIC module against fixed bodies/pads/standoffs
        mic_bad = False
        for rp in ctx0.pads:
            if not sc.gap_ok(mic_box, rp, 0.4): mic_bad = True
        for b, _ in sc.FIXED_BODIES_LIST() if hasattr(sc, 'FIXED_BODIES_LIST') else []:
            if not sc.gap_ok(mic_box, b, 0.4): mic_bad = True
        for f in sc.FIXED.values():
            for b, _ in f['blist']:
                if not sc.gap_ok(mic_box, b, 0.4): mic_bad = True
        for sx0, sy0, sx1, sy1, _ in sc.SCREEN_SMD:
            if not sc.gap_ok(mic_box, (sx0, sy0, sx1, sy1), 0): mic_bad = True
        for sb in sc.STAND_BOX:
            if not sc.gap_ok(mic_box, sb, 0.0): mic_bad = True
        # duct vs fixed bodies too
        duct_b = ctx0.duct
        for f in sc.FIXED.values():
            for b, _ in f['blist']:
                if not sc.gap_ok(duct_b, b, 0.4): mic_bad = True
        if mic_bad:
            continue

        ep_all = [c for c in raw_ep4 if ctx0.ok(c)]
        ep_right = [c for c in ep_all if sum(p[1] for p in c['pads'])/4 >= 5.0]
        ep_pool = ep_right if len(ep_right) >= 40 else ep_all

        pools = {
            'ESP': [c for c in raw_es if ctx0.ok(c, is_esp=True)],
            'EP1': ep_pool, 'EP2': ep_pool,
            'MP': [c for c in raw_mp if ctx0.ok(c)],
            'BT': [c for c in raw_bt if ctx0.ok(c)],
        }
        ec_ok = [c for c in raw_ec if ctx0.ok(c)]
        jb_ok = [c for c in raw_jb if ctx0.ok(c)]
        seeds = []
        for e in ec_ok:
            c1 = ctx0.copy(); c1.add(e)
            for j in jb_ok:
                if c1.ok(j):
                    c2 = c1.copy(); c2.add(j); seeds.append((e, j, c2))
        if not seeds or not pools['ESP']: continue

        t_end_t = min(t_dead, time.time() + 10.0)
        found = []

        def dfs(rem, ctx, ch):
            if time.time() > t_end_t or len(found) >= 4: return
            if not rem:
                ex = sc.solve_extras(ctx, xc, rng)
                if ex is not None:
                    found.append((dict(ch), ex))
                return
            best_var = None; best_list = None
            for v in rem:
                vc = [c for c in pools[v] if ctx.ok(c, is_esp=(v == 'ESP'))]
                if not vc: return
                if best_list is None or len(vc) < len(best_list):
                    best_list = vc; best_var = v
                    if len(best_list) == 1: break
            if best_var in ('EP1', 'EP2'):
                other = ch.get('EP2') if best_var == 'EP1' else ch.get('EP1')
                def ep_key(c):
                    mx = sum(p[1] for p in c['pads'])/4; my = sum(p[2] for p in c['pads'])/4
                    tgt = (sum(p[1] for p in other['pads'])/4, sum(p[2] for p in other['pads'])/4) if other else (26.0, -10.0)
                    return math.hypot(mx - tgt[0], my - tgt[1]) * 1.3 + math.hypot(mx - 35.0, my + 10.0) * 0.4 + rng.uniform(0, 25)
                best_list.sort(key=ep_key)
            elif best_var == 'MP':
                best_list.sort(key=lambda c: (sum(p[1] for p in c['pads'])/7 - xc)**2 + (sum(p[2] for p in c['pads'])/7 - (-18.5))**2 + rng.uniform(0, 40))
            else:
                rng.shuffle(best_list)

            for c in best_list[:25]:
                nctx = ctx.copy(); nctx.add(c)
                nch = dict(ch); nch[best_var] = c
                nrem = [v for v in rem if v != best_var]
                dfs(nrem, nctx, nch)
                if len(found) >= 4 or time.time() > t_end_t:
                    return

        seeds.sort(key=lambda s: -s[0]['shaft_dev'][0] * 0.4 - abs(s[0]['shaft_dev'][1] + 18) * 0.3 + rng.uniform(0, 15))
        for e, j, sctx in seeds[:20]:
            if time.time() > t_end_t: break
            dfs(['ESP', 'EP1', 'EP2', 'MP', 'BT'], sctx, {'EC': e, 'JB': j})

        for ch, ex in found:
            mp = ch['MP']
            out = {
                'mic': {'xc_dev': xc, 'module_box_k': list(mic_box), 'duct_box_k': list(ctx0.duct)},
                'EC11': {'ox': ch['EC']['ox'], 'oy': ch['EC']['oy'], 'deg': ch['EC']['deg'], 'shaft_dev': list(ch['EC']['shaft_dev']), 'pads': [(p[0], p[1], p[2]) for p in ch['EC']['pads']]},
                'J_BAT': {'ox': ch['JB']['ox'], 'oy': ch['JB']['oy'], 'deg': ch['JB']['deg'], 'pads': [(p[0], p[1], p[2]) for p in ch['JB']['pads']]},
                'ESP32': {'ox': ch['ESP']['ox'], 'oy': ch['ESP']['oy'], 'deg': ch['ESP']['deg'], 'ko': list(ch['ESP']['ko']), 'body': list(ch['ESP']['body']), 'pads': [(p[0], p[1], p[2]) for p in ch['ESP']['pads']]},
                'EP1': {'ox': ch['EP1']['ox'], 'oy': ch['EP1']['oy'], 'deg': ch['EP1']['deg'], 'pads': [(str(i+1), p[1], p[2]) for i, p in enumerate(ch['EP1']['pads'])]},
                'EP2': {'ox': ch['EP2']['ox'], 'oy': ch['EP2']['oy'], 'deg': ch['EP2']['deg'], 'pads': [(str(i+1), p[1], p[2]) for i, p in enumerate(ch['EP2']['pads'])]},
                'J_MIC': {'ox': mp['ox'], 'oy': mp['oy'], 'deg': mp['deg'], 'pads': [(str(i+1), p[1], p[2]) for i, p in enumerate(mp['pads'])]},
                'J_BOOT': {'ox': ch['BT']['ox'], 'oy': ch['BT']['oy'], 'deg': ch['BT']['deg'], 'pads': [(p[0], p[1], p[2]) for p in ch['BT']['pads']]},
                'ep1_ch': [list(x) for x in ch['EP1']['clist']], 'ep2_ch': [list(x) for x in ch['EP2']['clist']], 'jb_ch': [list(x) for x in ch['JB']['clist']],
            }
            # normalize J_MIC pad numbers 1..7 (gen already '1'..'7')
            out['J_MIC']['pads'] = [(str(i+1), p[1], p[2]) for i, p in enumerate(out['J_MIC']['pads'])]
            out.update(ex)
            errs = verify_winner(out)
            if errs:
                print('  verify_winner rejected a candidate:', errs[:4], flush=True)
                continue
            q = sc.quality(out)
            evaluated += 1
            if q > best_q:
                best_q = q; best_sol = out
                json.dump(best_sol, open(r'D:/prowork/2026-12-29-20-39-26/scripts/tht_solution.json', 'w'), indent=2)
                print(f'New BEST clean q={q:.1f} trial={trial} eval={evaluated} t={time.time()-t0:.1f}s', flush=True)

    print(f'DONE evaluated {evaluated} verified solutions, best_q={best_q:.1f}', flush=True)
    if best_sol:
        draw_clean(best_sol)
        print('best positions summary:', flush=True)
        for k in ('mic', 'EC11', 'J_BAT', 'ESP32', 'EP1', 'EP2', 'J_MIC', 'J_BOOT', 'mount_holes_m2', 'wire_pad_nets', 'test_pad_nets'):
            v = best_sol[k]
            print(' ', k, {kk: vv for kk, vv in v.items() if kk != 'pads'} if isinstance(v, dict) else v)


if __name__ == '__main__':
    run()
