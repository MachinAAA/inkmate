"""MRV + forward-checking CSP solver for mainboard large components."""
import json, math, random, time, sys
sys.path.insert(0, r'D:/prowork/2026-12-29-20-39-26/scripts')
import fast_layout as fl

def main():
    t0 = time.time()
    raw_es = fl.gen_esp(5)
    raw_ec = fl.gen_ec11(5)
    raw_jb = fl.gen_jbat(5)
    raw_ep = fl.gen_ph(8, 'H', 'std')
    mp_std = fl.gen_ph(7, 'H', 'std')
    mp_cmp = fl.gen_ph(7, 'H', 'compact')
    mp_nc = []
    for c in mp_cmp:
        d = dict(c); d['clist'] = []; d['channels'] = []; d['solder_wire'] = True; mp_nc.append(d)
    for c in mp_std: c['solder_wire'] = False
    for c in mp_cmp: c['solder_wire'] = False
    raw_mp = mp_std + mp_cmp
    raw_bt = fl.gen_ph(3, 'V')
    print(f'Pools ready {time.time()-t0:.1f}s', flush=True)

    rng = random.Random(777)
    t_deadline = time.time() + 105.0
    total_nodes = [0]

    for xc in [-21.0, 20.0, -25.0, -15.0, 14.0]:
        if time.time() > t_deadline: break
        mic_box = (xc - 9.6, -33.0, xc + 9.6, -20.5)
        ctx0 = fl.FC(mic_box)
        # check mic vs fixed
        bad_mic = False
        for b, _ in ctx0.bodies:
            if not fl.gap_ok(mic_box, b, 0.4): bad_mic = True
        for rp in ctx0.pads:
            if not fl.gap_ok(mic_box, rp, 0.4): bad_mic = True
        for sx0, sy0, sx1, sy1, _ in fl.SCREEN_SMD:
            if not fl.gap_ok(mic_box, (sx0, sy0, sx1, sy1), 0): bad_mic = True
        if bad_mic:
            print(f'MIC {xc} invalid static box -> skip', flush=True); continue

        pools = {
            'ESP': [c for c in raw_es if ctx0.ok(c, is_esp=True)],
            'EP': [c for c in raw_ep if ctx0.ok(c)],
            'MP': [c for c in raw_mp if ctx0.ok(c)] + [c for c in mp_nc if ctx0.ok(c)],
            'BT': [c for c in raw_bt if ctx0.ok(c)],
        }
        ec_ok = [c for c in raw_ec if ctx0.ok(c)]
        jb_ok = [c for c in raw_jb if ctx0.ok(c)]
        print(f'MIC {xc} pools:', {k: len(v) for k, v in pools.items()}, 'EC', len(ec_ok), 'JB', len(jb_ok), flush=True)
        if not pools['ESP']: continue

        seeds = []
        for e in ec_ok:
            c1 = ctx0.copy(); c1.add(e)
            for j in jb_ok:
                if c1.ok(j):
                    c2 = c1.copy(); c2.add(j)
                    seeds.append((e, j, c2))
        rng.shuffle(seeds)
        tables = fl.extras_tables(mic_box, xc)

        def dfs(rem, ctx, ch):
            if time.time() > t_deadline:
                return None
            if not rem:
                total_nodes[0] += 1
                ex = fl.check_extras_fast(ctx, tables, rng)
                if ex is not None:
                    return dict(ch), ex
                return None
            # MRV: compute valid children for each remaining var
            best_var = None; best_list = None
            for v in rem:
                is_esp = (v == 'ESP')
                valid_c = [c for c in pools[v] if ctx.ok(c, is_esp=is_esp)]
                if not valid_c:
                    return None
                if best_list is None or len(valid_c) < len(best_list):
                    best_list = valid_c; best_var = v
                    if len(best_list) == 1:
                        break
            # order best_list: prefer non-solder-wire MP first, randomize among similar
            if best_var == 'MP':
                ch_with = [c for c in best_list if not c.get('solder_wire')]
                ch_without = [c for c in best_list if c.get('solder_wire')]
                rng.shuffle(ch_with); rng.shuffle(ch_without)
                best_list = ch_with[:40] + ch_without[:20]
            else:
                rng.shuffle(best_list)
                best_list = best_list[:35]
            for c in best_list:
                nctx = ctx.copy(); nctx.add(c)
                nch = dict(ch); nch[best_var] = c
                nrem = [v for v in rem if v != best_var]
                r = dfs(nrem, nctx, nch)
                if r is not None:
                    return r
            return None

        # iterate all seeds with DFS (time-budgeted)
        for si, (e, j, sctx) in enumerate(seeds):
            if time.time() > t_deadline:
                print('time budget reached', flush=True); break
            res = dfs(['ESP', 'EP', 'MP', 'BT'], sctx, {'EC': e, 'JB': j})
            if res is not None:
                ch, ex = res
                print(f'*** MRV CSP SOLUTION FOUND! xc={xc} seed#{si} time={time.time()-t0:.1f}s leaf_nodes={total_nodes[0]}', flush=True)
                mp = ch['MP']
                out = {
                    'mic': {'xc_dev': xc, 'module_box_k': list(mic_box), 'duct_box_k': [xc - 6.0, -32.3, xc + 6.0, -22.5]},
                    'J_MIC_soldered_wire': bool(mp.get('solder_wire')),
                    'EC11': {'ox': ch['EC']['ox'], 'oy': ch['EC']['oy'], 'deg': ch['EC']['deg'], 'shaft_dev': list(ch['EC']['shaft_dev']), 'pads': [(p[0], p[1], p[2]) for p in ch['EC']['pads']]},
                    'J_BAT': {'ox': ch['JB']['ox'], 'oy': ch['JB']['oy'], 'deg': ch['JB']['deg'], 'pads': [(p[0], p[1], p[2]) for p in ch['JB']['pads']]},
                    'ESP32': {'ox': ch['ESP']['ox'], 'oy': ch['ESP']['oy'], 'deg': ch['ESP']['deg'], 'ko': list(ch['ESP']['ko']), 'body': list(ch['ESP']['body']), 'pads': [(p[0], p[1], p[2]) for p in ch['ESP']['pads']]},
                    'J_EPD': {'ox': ch['EP']['ox'], 'oy': ch['EP']['oy'], 'deg': ch['EP']['deg'], 'pads': [(p[0], p[1], p[2]) for p in ch['EP']['pads']]},
                    'J_MIC': {'ox': mp['ox'], 'oy': mp['oy'], 'deg': mp['deg'], 'pads': [(p[0], p[1], p[2]) for p in mp['pads']]},
                    'J_BOOT': {'ox': ch['BT']['ox'], 'oy': ch['BT']['oy'], 'deg': ch['BT']['deg'], 'pads': [(p[0], p[1], p[2]) for p in ch['BT']['pads']]},
                    'extras': ex,
                    'epd_ch': [list(x) for x in ch['EP']['clist']], 'mp_ch': [list(x) for x in mp['clist']], 'jb_ch': [list(x) for x in ch['JB']['clist']],
                }
                json.dump(out, open(r'D:/prowork/2026-12-29-20-39-26/scripts/tht_solution.json', 'w'), indent=2)
                draw_map(out)
                print(json.dumps({k: v for k, v in out.items() if k != 'extras'}, ensure_ascii=False, indent=1), flush=True)
                print('EXTRAS:', json.dumps(ex), flush=True)
                return True
        print(f'MIC {xc} MRV search exhausted seeds within slice ({time.time()-t0:.1f}s)', flush=True)
    print('NO SOLUTION FOUND BY MRV', flush=True)
    return False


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
    # draw plug channels of EPD/JB/MP in cyan outline
    for chkey in ('epd_ch', 'mp_ch', 'jb_ch'):
        for ch in out.get(chkey, []):
            d.rectangle([px(ch[0],ch[1]), px(ch[2],ch[3])], outline=(0,170,170), width=2)
    for f in fl.FIXED.values():
        for b, _ in f['blist']:
            d.rectangle([px(b[0],b[1]), px(b[2],b[3])], outline=(120,80,180), width=2)
        for r in f['prects']:
            rect(r, fill=(180,50,50))
    for k in ('EC11','J_BAT','J_EPD','J_MIC','J_BOOT'):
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
    print('saved map', flush=True)


if __name__ == '__main__':
    main()
