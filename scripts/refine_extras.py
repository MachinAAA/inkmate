import json, math, sys
import numpy as np
sys.path.insert(0, r'D:/prowork/2026-12-29-20-39-26/scripts')
import fast_layout as fl

sol = json.load(open(r'D:/prowork/2026-12-29-20-39-26/scripts/tht_solution.json', encoding='utf-8'))
xc = sol['mic']['xc_dev']
mic_box = tuple(sol['mic']['module_box_k'])
duct_box = tuple(sol['mic']['duct_box_k'])

ctx = fl.FC(mic_box)

def rebuild_cand(key, n, kind='H'):
    d = sol[key]
    # find matching candidate from generator at exact ox,oy,deg
    for c in fl.gen_ph(n, kind, 'std'):
        if abs(c['ox'] - d['ox']) < 1e-6 and abs(c['oy'] - d['oy']) < 1e-6 and c['deg'] == d['deg']:
            return c
    raise RuntimeError(f'not found {key}')

# rebuild exact candidates (EP1/EP2 may be channel-less; recover channels from generator regardless)
ec_c = [c for c in fl.gen_ec11(5) if c['ox']==sol['EC11']['ox'] and c['oy']==sol['EC11']['oy'] and c['deg']==sol['EC11']['deg']][0]
jb_c = [c for c in fl.gen_jbat(5) if c['ox']==sol['J_BAT']['ox'] and c['oy']==sol['J_BAT']['oy'] and c['deg']==sol['J_BAT']['deg']][0]
es_c = [c for c in fl.gen_esp(5) if c['ox']==sol['ESP32']['ox'] and c['oy']==sol['ESP32']['oy'] and c['deg']==sol['ESP32']['deg']][0]
ep1_c = rebuild_cand('EP1', 4, 'H')
ep2_c = rebuild_cand('EP2', 4, 'H')
mp_c = rebuild_cand('J_MIC', 7, 'H')
bt_c = rebuild_cand('J_BOOT', 3, 'V')

# Use stored channel lists from sol (if ep/mp had no channel, sol has empty)
ep1_c = dict(ep1_c); ep1_c['clist'] = sol.get('ep1_ch', []); ep1_c['channels'] = ep1_c['clist']
ep2_c = dict(ep2_c); ep2_c['clist'] = sol.get('ep2_ch', []); ep2_c['channels'] = ep2_c['clist']
mp_c = dict(mp_c); mp_c['clist'] = sol.get('mp_ch', []); mp_c['channels'] = mp_c['clist']
jb_c = dict(jb_c); jb_c['clist'] = sol.get('jb_ch', []); jb_c['channels'] = jb_c['clist']

for c in (ec_c, jb_c, es_c, ep1_c, ep2_c, mp_c, bt_c):
    ctx.add(c)

# Also treat MIC duct+module as body (so mount holes/screw heads/wire solder bumps never invade it)
mic_keep_body = (mic_box[0], mic_box[1], mic_box[2], mic_box[3])
duct_body = duct_box
ctx.bodies.append((mic_keep_body, 11.3))
ctx.bodies.append((duct_body, 8.4))

ko = sol['ESP32']['ko']
cpads = np.array(ctx.pads)
cbs_b = np.array([b for b, _ in ctx.bodies])
chs_a = np.array(ctx.chs) if ctx.chs else np.zeros((0, 4))
sls_a = np.array(ctx.sls) if ctx.sls else np.zeros((0, 4))

# Precompute fixed obstacles including screen SMD boxes (avoid mounting heads & wire pads inside tall screen boxes for clean access)
smd_rects = [(sx0, sy0, sx1, sy1) for sx0, sy0, sx1, sy1, szb in fl.SCREEN_SMD if szb < 10.0]

# 1. Search MOUNT HOLES FIRST: NPTH Ø2.5 (hole r=1.25, reserve copper circle r=2.25), screw head r=2.75 at Z 7.4..9.2
mh_cands = []
for mx in np.arange(-46.0, 46.01, 0.5):
    for my in np.arange(-30.0, 30.01, 0.5):
        mx, my = round(float(mx), 2), round(float(my), 2)
        hole_res = (mx - 2.2, my - 2.2, mx + 2.2, my + 2.2)
        head = (mx - 2.8, my - 2.8, mx + 2.8, my + 2.8)
        # hole inside board with >= 1.5mm margin to outer board edge
        if mx - 1.25 < fl.BX0 + 1.5 or mx + 1.25 > fl.BX1 - 1.5 or my - 1.25 < fl.BY0 + 1.5 or my + 1.25 > fl.BY1 - 1.5:
            continue
        # hole to CUT/P1N/USLOTS >= 1.5mm
        if not fl.gap_ok(hole_res, fl.CUT, 1.5) or not fl.gap_ok(hole_res, fl.P1N, 1.5): continue
        if any(not fl.gap_ok(hole_res, ur, 1.5) for ur in fl.USLOT_RECTS): continue
        # standoff NPTH holes distance
        if any(math.hypot(mx - hx, my - hy) < hr + 4.5 for hx, hy, hr in fl.NPTH): continue
        # head clear of existing pads, bodies, channels, slots
        ha = np.array([head])
        import joint_search as js
        if js.gap_vec(ha, cpads, 0.0).any(): continue
        if js.gap_vec(ha, cbs_b, 0.2).any(): continue
        if len(chs_a) and js.gap_vec(ha, chs_a, 0.2).any(): continue
        if len(sls_a) and js.gap_vec(ha, sls_a, 0.0).any(): continue
        if ko and js.gap_vec(ha, np.array([ko]), 0.3)[0][0]: continue
        # avoid screen SMD boxes where z_bot < 10.8 (head top ~9.2 -> 0.6mm margin)
        if any(not fl.gap_ok(head, r, 0.4) for r in smd_rects): continue
        # avoid MIC box done via bodies
        edge_d = min(mx - fl.BX0, fl.BX1 - mx, my - fl.BY0, fl.BY1 - my)
        mh_cands.append((mx, my, edge_d))
print('candidate mount positions:', len(mh_cands))

# Find best set of 4 maximizing spread & edge proximity: try combinations via randomized multi-start (fast)
import random
rng = random.Random(2026)
best_mh = None
best_mh_sc = -1e9
mh_arr = np.array([(p[0], p[1]) for p in mh_cands])
# precompute pairwise distance matrix? N~hundreds -> fine
for trial in range(20000):
    # pick first near one of 4 corners with randomness
    corners = [(-43, -29), (43, -28), (-43, 28), (43, 28)]
    sel = []
    ok = True
    for cx, cy in corners:
        # candidate within 16mm of corner target
        pool = [p for p in mh_cands if math.hypot(p[0] - cx, p[1] - cy) < 26.0]
        rng.shuffle(pool)
        pool.sort(key=lambda p: math.hypot(p[0] - cx, p[1] - cy) + rng.uniform(0, 6) + p[2] * 0.6)
        found = False
        for p in pool:
            if all(math.hypot(p[0] - q[0], p[1] - q[1]) >= 16.0 for q in sel):
                sel.append((p[0], p[1])); found = True; break
        if not found:
            ok = False; break
    if not ok:
        continue
    # score: sum pairwise dist + closeness to perimeter
    ds = sum(math.hypot(sel[i][0]-sel[j][0], sel[i][1]-sel[j][1]) for i in range(4) for j in range(i+1, 4))
    per_d = sum(min(x + 49, 49 - x, y + 32, 32 - y) for x, y in sel)
    sc = ds * 1.0 - per_d * 6.0
    if sc > best_mh_sc:
        best_mh_sc = sc; best_mh = sel

print('best mount holes:', best_mh, 'score', round(best_mh_sc, 1))
if best_mh is None:
    # fallback any 4 far apart
    raise RuntimeError('no mount holes found')

# add mount holes to ctx pad/body obstacles for wire pads & test pads (head zone r=3.2)
mh_res_arr = np.array([[mx - 2.8, my - 2.8, mx + 2.8, my + 2.8] for mx, my in best_mh])
mh_copper_arr = np.array([[mx - 2.2, my - 2.2, mx + 2.2, my + 2.2] for mx, my in best_mh])

# 2. Search WIRE PADS (4 single pads Ø2.0 drill 1.0 -> hw=1.0) as 1x4 rows pitch 8 or 6 or 2x2 (pitch 6), near nuts
w_groups = []
for pitch in (8.0, 7.0, 6.0):
    for ox in np.arange(-36, 26, 0.5):
        for oy in np.arange(-30.5, -8, 0.5):
            w_groups.append((pitch, [(round(float(ox + i * pitch), 2), round(float(oy), 2)) for i in range(4)]))
for bx in np.arange(-34, 24, 1.0):
    for by in np.arange(-30, -10, 1.0):
        w_groups.append(('2x2', [(float(bx), float(by)), (float(bx+6), float(by)), (float(bx), float(by+6)), (float(bx+6), float(by+6))]))

best_wp = None
best_wp_sc = -1e9
for tag, grp in w_groups:
    pr = np.array([[x - 1.0, y - 1.0, x + 1.0, y + 1.0] for x, y in grp])
    if np.any(js.rect_gap_vec(pr, cpads) < 1.0): continue
    if np.any(js.gap_vec(pr, cbs_b, 0.4).any(axis=1)): continue
    if len(chs_a) and np.any(js.gap_vec(pr, chs_a, 0.3).any(axis=1)): continue
    if len(sls_a) and np.any(js.rect_gap_vec(pr, sls_a) < 1.0): continue
    if np.any(js.gap_vec(pr, mh_copper_arr, 0.0).any(axis=1)): continue
    if np.any(js.gap_vec(pr, mh_res_arr, 0.3).any(axis=1)): continue
    if ko and np.any(js.gap_vec(pr, np.array([ko]), 0.5).any(axis=1)): continue
    # avoid screen SMD boxes with z_bot < 10.0 (wire solder bump top ~8.5 on top or wires below) and standoffs
    bad = False
    for r in pr:
        for hx, hy, hr in fl.NPTH:
            if math.hypot(float(r[0]+r[2])/2 - hx, float(r[1]+r[3])/2 - hy) < hr + 2.5: bad = True
        for sx0, sy0, sx1, sy1, szb in fl.SCREEN_SMD:
            if szb < 9.7 and not fl.gap_ok(tuple(r), (sx0, sy0, sx1, sy1), 0.5): bad = True
    if bad: continue
    # cost: proximity to nuts (each wire length from its matched nut in x order)
    nuts_x = [-20.0, -12.0, -4.0, 4.0]
    pts_sorted_x = sorted(grp, key=lambda p: p[0])
    # assign wires sorted by x to nuts sorted by x (no crossing)
    wire_len = 0.0
    for (px, py), nx in zip(pts_sorted_x, nuts_x):
        # wire goes from nut (nx, Y=-27.5) below board to pad (px, py) -> approximate 3D path length
        wire_len += math.hypot(px - nx, py - (-27.5)) + 8.0  # +8mm slack for soldering bends
    # penalty for spreading horizontally wide if beyond nuts, bonus for neat row at same Y
    sc = -wire_len
    if tag != '2x2':
        sc += 10.0  # prefer straight 4-hole row
    if sc > best_wp_sc:
        best_wp_sc = sc
        best_wp = (tag, grp, round(wire_len, 1))

print('best wire pads:', best_wp)
if best_wp is None:
    raise RuntimeError('no wire pads found')

wp_pr = np.array([[x - 1.0, y - 1.0, x + 1.0, y + 1.0] for x, y in best_wp[1]])
all_pads2 = np.vstack([cpads, wp_pr, mh_copper_arr])

# 3. Search 2 TEST PADS (IO16, IO42, Ø2.0 drill 1.0) near ESP32 but outside ko and bodies
es_body = tuple(sol['ESP32']['body'])
tp_cands = []
for tx in np.arange(-46.0, 46.1, 1.0):
    for ty in np.arange(-30.0, 30.1, 1.0):
        r = (tx - 1.05, ty - 1.05, tx + 1.05, ty + 1.05)
        if r[0] < fl.BX0 + 1.5 or r[2] > fl.BX1 - 1.5 or r[1] < fl.BY0 + 1.5 or r[3] > fl.BY1 - 1.5: continue
        if not fl.gap_ok(r, fl.CUT, 1.5) or not fl.gap_ok(r, fl.P1N, 1.5): continue
        if any(not fl.gap_ok(r, ur, 1.5) for ur in fl.USLOT_RECTS): continue
        if ko and not fl.gap_ok(r, tuple(ko), 0.5): continue
        # keep 1.5mm outside ESP module body for solder access
        if not fl.gap_ok(r, es_body, 1.2): continue
        ta = np.array([r])
        if js.gap_vec(ta, all_pads2, 0.3).any(): continue
        if js.gap_vec(ta, cbs_b, 0.4).any(): continue
        if len(chs_a) and js.gap_vec(ta, chs_a, 0.2).any(): continue
        if len(sls_a) and js.rect_gap_vec(ta, sls_a)[0][0] < 1.0: continue
        if any(not fl.gap_ok(r, (mx-3.0,my-3.0,mx+3.0,my+3.0), 0.3) for mx,my in best_mh): continue
        ecx = (es_body[0] + es_body[2]) / 2
        ecy = (es_body[1] + es_body[3]) / 2
        tp_cands.append((math.hypot(tx - ecx, ty - ecy), (float(tx), float(ty))))
tp_cands.sort()
t1 = tp_cands[0][1]
t2 = next(c[1] for c in tp_cands if math.hypot(c[1][0] - t1[0], c[1][1] - t1[1]) >= 5.0)
print('test pads:', t1, t2)

# Save finalized big placement
sol['extras'] = {
    'mount_holes': [list(p) for p in best_mh],
    'wire_pads': [list(p) for p in best_wp[1]],
    'test_pads': [list(t1), list(t2)],
}
# add fixed items into json for completeness
for name, f in fl.FIXED.items():
    sol[name] = {'ox': f['ox'], 'oy': f['oy'], 'deg': f['deg'], 'pads': [(p[0], p[1], p[2]) for p in f['pads']]}

json.dump(sol, open(r'D:/prowork/2026-12-29-20-39-26/scripts/tht_solution.json', 'w'), indent=2)

# Draw polished final map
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
    rect((x0,y0,x1,y1), fill=(255,235,218), outline=(235,175,120), w=1)
rect(fl.SCR_PCB, outline=(80,140,255), w=1)
# U slots & NPTH standoffs
for ur in fl.USLOT_RECTS:
    rect(ur, fill=(255,255,255), outline=(80,80,80), w=1)
for hx, hy, hr in fl.NPTH:
    d.ellipse([px(hx-hr,hy-hr), px(hx+hr,hy+hr)], fill=(255,255,255), outline=(60,60,60), width=2)

rect(sol['mic']['module_box_k'], fill=(255,244,175), outline=(160,130,0), w=2)
rect(sol['mic']['duct_box_k'], fill=(250,220,130), outline=(150,100,0), w=2)
d.text(px(sol['mic']['module_box_k'][0]+2, sol['mic']['module_box_k'][1]+2), 'MIC MOD', fill=(110,80,0))
ko = sol['ESP32']['ko']
d.rectangle([px(max(ko[0],-49), max(ko[1],-32)), px(min(ko[2],49), min(ko[3],32))], outline=(255,0,255), width=2)
eb = sol['ESP32']['body']
rect(eb, fill=(180,215,250), outline=(40,80,180), w=2)
d.text(px((eb[0]+eb[2])/2-5, (eb[1]+eb[3])/2-1), 'ESP32', fill=(20,40,140))
for num,x,y in sol['ESP32']['pads']:
    rect((x-0.45, y-0.6, x+0.45, y+0.6), fill=(180,40,40))

for ch in ctx.chs:
    d.rectangle([px(ch[0],ch[1]), px(ch[2],ch[3])], outline=(0,180,180), width=2)
for f in fl.FIXED.values():
    for b, _ in f['blist']:
        d.rectangle([px(b[0],b[1]), px(b[2],b[3])], outline=(120,80,180), width=1)
    for r in f['prects']:
        rect(r, fill=(170,50,50))
for k in ('EC11','J_BAT','EP1','EP2','J_MIC','J_BOOT'):
    for num,x,y in sol[k]['pads']:
        d.ellipse([px(x-0.85,y-0.85),px(x+0.85,y+0.85)], fill=(220,50,50), outline=(100,0,0))
    xs=[p[1] for p in sol[k]['pads']]; ys=[p[2] for p in sol[k]['pads']]
    d.text(px(min(xs)-2, max(ys)+1.2), k, fill=(0,0,170))
sx, sy = sol['EC11']['shaft_dev']
d.ellipse([px(sx-7.9,-sy-7.9),px(sx+7.9,-sy+7.9)], outline=(220,0,120), width=2)
d.text(px(sx-3.5, -sy-1), 'KNOB', fill=(200,0,100))
for i,(mx,my) in enumerate(best_mh):
    d.ellipse([px(mx-2.75,my-2.75),px(mx+2.75,my+2.75)], outline=(0,120,0), width=1)
    d.ellipse([px(mx-1.25,my-1.25),px(mx+1.25,my+1.25)], fill=(255,255,255), outline=(0,0,0), width=3)
    d.text(px(mx-2, my-6.5), f'MH{i+1}', fill=(0,90,0))
wire_lbl = ['5V', 'G', 'D+', 'D-']
ws = sorted(sol['extras']['wire_pads'], key=lambda p: p[0])
# for 2x2 order custom; store explicit net map later
for wx,wy in sol['extras']['wire_pads']:
    d.ellipse([px(wx-1.0,wy-1.0),px(wx+1.0,wy+1.0)], fill=(230,190,50), outline=(120,80,0))
for i,(tx,ty) in enumerate(sol['extras']['test_pads']):
    d.ellipse([px(tx-1.0,ty-1.0),px(tx+1.0,ty+1.0)], fill=(0,200,200), outline=(0,100,100))
    d.text(px(tx+1,ty-1), 'TP'+str(i+1), fill=(0,110,110))
im.save(r'D:/prowork/2026-12-29-20-39-26/.research/tht_final_map.png')
print('saved .research/tht_final_map.png')
