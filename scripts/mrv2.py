"""MRV CSP solver with J_EPD split into two 4P headers (EP1: pins1-4, EP2: pins5-8)."""
import json, math, random, time, sys
sys.path.insert(0, r'D:/prowork/2026-12-29-20-39-26/scripts')
import fast_layout as fl


def draw_map(out):
    from PIL import Image, ImageDraw
    S = 14
    im = Image.new('RGB', (int(110*S), int(78*S)), (245,245,245))
    d = ImageDraw.Draw(im)
    def px(x,y): return ((x+55)*S, (y+38)*S)
    def rect(r, fill=None, outline=None, w=2): d.rectangle([px(r[0],r[1]), px(r[2],r[3])], fill=fill, outline=outline, width=w)
    rect((-49,-32,49,32), fill=(220,240,220), outline=(0,100,0), w=3)
    for x in range(-45,46,5):
        d.line([px(x,-32),px(x,32)], fill=(190,210,190)); d.text(px(x-2,-35), str(x), fill=(0,0,0))
    for y in range(-30,31,5):
        d.line([px(-49,y),px(49,y)], fill=(190,210,190)); d.text(px(-54,y-1), str(y), fill=(0,0,0))
    rect(fl.CUT, fill=(255,255,255), outline=(200,0,0))
    rect(fl.P1N, fill=(255,255,255), outline=(200,0,0))
    for x0,y0,x1,y1,zb in fl.SCREEN_SMD:
        rect((x0,y0,x1,y1), fill=(255,225,200), outline=(230,150,80), w=1)
    rect(fl.SCR_PCB, outline=(80,140,255), w=1)
    rect(out['mic']['module_box_k'], fill=(255,240,160), outline=(160,130,0))
    rect(out['mic']['duct_box_k'], fill=(255,215,120), outline=(150,100,0))
    ko = out['ESP32']['ko']
    d.rectangle([px(max(ko[0],-49), max(ko[1],-32)), px(min(ko[2],49), min(ko[3],32))], outline=(255,0,255), width=2)
    eb = out['ESP32']['body']
    rect(eb, fill=(180,215,250), outline=(40,80,180))
    for chkey in ('ep1_ch', 'ep2_ch', 'mp_ch', 'jb_ch'):
        for ch in out.get(chkey, []):
            d.rectangle([px(ch[0],ch[1]), px(ch[2],ch[3])], outline=(0,170,170), width=2)
    for f in fl.FIXED.values():
        for b, _ in f['blist']:
            d.rectangle([px(b[0],b[1]), px(b[2],b[3])], outline=(120,80,180), width=2)
        for r in f['prects']:
            rect(r, fill=(180,50,50))
    for k in ('EC11','J_BAT','EP1','EP2','J_MIC','J_BOOT'):
        for num,x,y in out[k]['pads']:
            d.ellipse([px(x-0.85,y-0.85),px(x+0.85,y+0.85)], fill=(220,50,50), outline=(100,0,0))
        xs=[p[1] for p in out[k]['pads']]; ys=[p[2] for p in out[k]['pads']]
        d.text(px(sum(xs)/len(xs)-3, sum(ys)/len(ys)-3), k, fill=(0,0,170))
    sx, sy = out['EC11']['shaft_dev']
    d.ellipse([px(sx-7.9,-sy-7.9),px(sx+7.9,-sy+7.9)], outline=(220,0,120), width=2)
    ex = out['extras']
    for mx,my in ex['mount_holes']:
        d.ellipse([px(mx-1.25,my-1.25),px(mx+1.25,my+1.25)], fill=(255,255,255), outline=(0,0,0), width=3)
    for wx,wy in ex['wire_pads']:
        d.ellipse([px(wx-1.05,wy-1.05),px(wx+1.05,wy+1.05)], fill=(230,190,50), outline=(120,80,0))
    for tx,ty in ex['test_pads']:
        d.ellipse([px(tx-1.0,ty-1.0),px(tx+1.0,ty+1.0)], fill=(0,200,200), outline=(0,100,100))
    im.save(r'D:/prowork/2026-12-29-20-39-26/.research/tht_solution_map.png')
    print('saved map .research/tht_solution_map.png', flush=True)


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
    print(f'Pools generated {time.time()-t0:.1f}s', flush=True)

    t_global_end = time.time() + 110.0
    for pass_no in range(3):
        for xc in [20.0, -21.0, -15.0, -25.0, 14.0]:
            if time.time() > t_global_end: break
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

            rng = random.Random(1000 * pass_no + int(xc * 10) + 5)
            pools = {
                'ESP': [c for c in raw_es if ctx0.ok(c, is_esp=True)],
                'EP1': [c for c in raw_ep4 if ctx0.ok(c)],
                'EP2': [c for c in raw_ep4 if ctx0.ok(c)],
                'MP': [c for c in raw_mp if ctx0.ok(c)],
                'BT': [c for c in raw_bt if ctx0.ok(c)],
            }
            # fallback pools without EPD plug channels appended with penalty (prefer with-channel first via sort)
            ep_nc_pool = [c for c in raw_ep4_nc if ctx0.ok(c)]
            pools_nc = {'EP1_nc': ep_nc_pool, 'EP2_nc': ep_nc_pool}
            ec_ok = [c for c in raw_ec if ctx0.ok(c)]
            jb_ok = [c for c in raw_jb if ctx0.ok(c)]
            seeds = []
            for e in ec_ok:
                c1 = ctx0.copy(); c1.add(e)
                for j in jb_ok:
                    if c1.ok(j):
                        c2 = c1.copy(); c2.add(j)
                        seeds.append((e, j, c2))
            print(f'pass {pass_no} MIC {xc}: ESP={len(pools["ESP"])} EP4={len(pools["EP1"])} seeds={len(seeds)}', flush=True)
            if not pools['ESP'] or not seeds: continue
            tables = fl.extras_tables(mic_box, xc)

            # keep pool sizes manageable for MRV: pre-shuffle EP4 pool once per pass (keep top ~600 by preference toward P1 + random)
            def ep_pref(c):
                mx = sum(p[1] for p in c['pads'])/4; my = sum(p[2] for p in c['pads'])/4
                # prefer closer to P1 socket KiCad (35,-10) or close to ESP module
                return math.hypot(mx - 35, my - (-10)) + rng.uniform(0, 45)
            pools['EP1'] = sorted(pools['EP1'], key=ep_pref)[:650]
            pools['EP2'] = pools['EP1'][:]
            pools['MP'] = pools['MP'][:1200]
            pools['BT'] = pools['BT'][:800]

            nodes = [0]
            slice_end = min(t_global_end, time.time() + 12.0)

            def dfs(rem, ctx, ch):
                if time.time() > slice_end:
                    return None
                if not rem:
                    nodes[0] += 1
                    ex = fl.check_extras_fast(ctx, tables, rng)
                    if ex is not None:
                        return dict(ch), ex
                    return None
                best_var = None; best_list = None
                for v in rem:
                    vc = [c for c in pools[v] if ctx.ok(c, is_esp=(v == 'ESP'))]
                    if not vc:
                        return None
                    # for MP / EP prefer non-soldered-header (with channels) versions
                    if v in ('EP1', 'EP2'):
                        with_c = [c for c in vc if not c.get('ep_soldered')]
                        no_c = [c for c in vc if c.get('ep_soldered')]
                        # allow 15% solder-wire options in pool to help
                        vc = with_c + (no_c[:max(2, len(with_c)//5)] if no_c else [])
                    if best_list is None or len(vc) < len(best_list):
                        best_list = vc; best_var = v
                        if len(best_list) <= 2: break
                # score children by wire reach / preference
                if best_var in ('EP1', 'EP2'):
                    def e_sc(c):
                        mx = sum(p[1] for p in c['pads'])/4; my = sum(p[2] for p in c['pads'])/4
                        pen = 25.0 if c.get('ep_soldered') else 0.0
                        # also keep EP1 and EP2 close to each other if other one placed
                        other = ch.get('EP1') or ch.get('EP2')
                        extra = 0
                        if other is not None:
                            ox_ = sum(p[1] for p in other['pads'])/4; oy_ = sum(p[2] for p in other['pads'])/4
                            extra = math.hypot(mx - ox_, my - oy_) * 1.2
                        return math.hypot(mx - 30.0, my - (-10.0)) * 0.6 + extra + pen + rng.uniform(0, 20)
                    best_list.sort(key=e_sc)
                    cand_branch = best_list[:28]
                elif best_var == 'MP':
                    def m_sc(c):
                        pen = 20.0 if c.get('mp_soldered') else 0.0
                        mx = sum(p[1] for p in c['pads'])/7; my = sum(p[2] for p in c['pads'])/7
                        return math.hypot(mx - xc, my - (-20.0)) * 0.5 + pen + rng.uniform(0, 25)
                    best_list.sort(key=m_sc)
                    cand_branch = best_list[:28]
                else:
                    rng.shuffle(best_list)
                    cand_branch = best_list[:25]

                for c in cand_branch:
                    nctx = ctx.copy(); nctx.add(c)
                    nch = dict(ch); nch[best_var] = c
                    nrem = [v for v in rem if v != best_var]
                    r = dfs(nrem, nctx, nch)
                    if r is not None:
                        return r
                    if time.time() > slice_end:
                        return None
                return None

            found = None
            # iterate seeds in shuffled order
            seeds_sh = seeds[:]
            rng.shuffle(seeds_sh)
            for e, j, sctx in seeds_sh:
                if time.time() > slice_end: break
                found = dfs(['ESP', 'EP1', 'EP2', 'MP', 'BT'], sctx, {'EC': e, 'JB': j})
                if found: break
            if found:
                ch, ex = found
                print(f'*** MRV2 SOLUTION FOUND! pass={pass_no} xc={xc} time={time.time()-t0:.1f}s leaf_nodes={nodes[0]}', flush=True)
                ep1_s = ch['EP1'].get('ep_soldered', False); ep2_s = ch['EP2'].get('ep_soldered', False)
                # if one is soldered-wire (no channel), both should use pin header footprint anyway (same 4P horizontal header!) -> J_MIC too: we always use physical 4P/7P horizontal headers, only wiring method differs (Dupont plug or solder wires)!
                out = {
                    'mic': {'xc_dev': xc, 'module_box_k': list(mic_box), 'duct_box_k': [xc - 6.0, -32.3, xc + 6.0, -22.5]},
                    'EC11': {'ox': ch['EC']['ox'], 'oy': ch['EC']['oy'], 'deg': ch['EC']['deg'], 'shaft_dev': list(ch['EC']['shaft_dev'])},
                    'J_BAT': {'ox': ch['JB']['ox'], 'oy': ch['JB']['oy'], 'deg': ch['JB']['deg']},
                    'ESP32': {'ox': ch['ESP']['ox'], 'oy': ch['ESP']['oy'], 'deg': ch['ESP']['deg'], 'ko': list(ch['ESP']['ko']), 'body': list(ch['ESP']['body'])},
                    'EP1': {'ox': ch['EP1']['ox'], 'oy': ch['EP1']['oy'], 'deg': ch['EP1']['deg']},
                    'EP2': {'ox': ch['EP2']['ox'], 'oy': ch['EP2']['oy'], 'deg': ch['EP2']['deg']},
                    'J_MIC': {'ox': mp_ox(mp:=ch['MP']), 'oy': mp['oy'], 'deg': mp['deg']},
                    'J_BOOT': {'ox': ch['BT']['ox'], 'oy': ch['BT']['oy'], 'deg': ch['BT']['deg']},
                    'extras': ex,
                    'ep1_ch': [list(x) for x in ch['EP1']['clist']], 'ep2_ch': [list(x) for x in ch['EP2']['clist']],
                    'mp_ch': [list(x) for x in mp['clist']], 'jb_ch': [list(x) for x in ch['JB']['clist']],
                }
                for key, pads in [('EC11', fl.get_pads([('1', -2.5, 0, 2.0, 2.0, 0.5), ('2', 0, 0, 2.0, 2.0, 0.5), ('3', 2.5, 0, 2.0, 2.0, 0.5), ('4', -2.5, -14.5, 2.0, 2.0, 0.5), ('5', 2.5, -14.5, 2.0, 2.0, 0.5)], ch['EC']['ox'], ch['EC']['oy'], ch['EC']['deg'])),
                                  ('J_BAT', fl.get_pads([('1', 0, 0, 1.2, 1.75, 0.375), ('2', 2.0, 0, 1.2, 1.75, 0.375)], ch['JB']['ox'], ch['JB']['oy'], ch['JB']['deg'])),
                                  ('EP1', fl.get_pads([(str(k+1), 0.0, k*2.54, 1.7, 1.7, 0.5) for k in range(4)], ch['EP1']['ox'], ch['EP1']['oy'], ch['EP1']['deg'])),
                                  ('EP2', fl.get_pads([(str(k+5), 0.0, k*2.54, 1.7, 1.7, 0.5) for k in range(4)], ch['EP2']['ox'], ch['EP2']['oy'], ch['EP2']['deg'])),
                                  ('J_MIC', fl.get_pads([(str(k+1), 0.0, k*2.54, 1.7, 1.7, 0.5) for k in range(7)], mp['ox'], mp['oy'], mp['deg'])),
                                  ('J_BOOT', fl.get_pads([(str(k+1), 0.0, k*2.54, 1.7, 1.7, 0.5) for k in range(3)], ch['BT']['ox'], ch['BT']['oy'], ch['BT']['deg']))]:
                    # Note EP2 symbol pin numbers must match physical 4P header pad numbers "1".."4"!
                    # For EP2 header symbol Conn_01x04_Pin pins 1..4 connect to nets EPD_CS/DC/RST/BUSY -> keep pad nums 1..4 in footprint and map nets accordingly!
                    out[key]['pads'] = [(p[0], p[1], p[2]) for p in pads]
                # Fix EP2 pad numbers to 1..4 (footprint 1x04 header pads are 1,2,3,4)
                out['EP2']['pads'] = [(str(i+1), p[1], p[2]) for i, p in enumerate(out['EP2']['pads'])]
                out['ESP32']['pads'] = [(p[0], p[1], p[2]) for p in ch['ESP']['pads']]
                json.dump(out, open(r'D:/prowork/2026-12-29-20-39-26/scripts/tht_solution.json', 'w'), indent=2)
                draw_map(out)
                print(json.dumps({k: v for k, v in out.items() if k != 'extras'}, ensure_ascii=False, indent=1), flush=True)
                print('EXTRAS:', json.dumps(ex), flush=True)
                return True
    print('NO SOLUTION AFTER MRV2', flush=True)
    return False


def mp_ox(m): return m['ox']

if __name__ == '__main__':
    main()
