import json, math, sys
import numpy as np
import random
sys.path.insert(0, r'D:/prowork/2026-12-29-20-39-26/scripts')
import fast_layout as fl
import joint_search as js

sol = json.load(open(r'D:/prowork/2026-12-29-20-39-26/scripts/tht_solution.json', encoding='utf-8'))
mic_box = tuple(sol['mic']['module_box_k'])
duct_box = tuple(sol['mic']['duct_box_k'])
ctx = fl.FC(mic_box)

def get_cand_from(key, n, kind='H', ch_key=None):
    d = sol[key]
    gen = fl.gen_ph(n, kind, 'std') if kind else None
    for c in gen:
        if c['ox'] == d['ox'] and c['oy'] == d['oy'] and c['deg'] == d['deg']:
            cc = dict(c)
            chs = sol.get(ch_key, []) if ch_key else c['clist']
            cc['clist'] = chs; cc['channels'] = chs
            return cc
    raise RuntimeError('missing ' + key)

ec_c = [c for c in fl.gen_ec11(5) if c['ox']==sol['EC11']['ox'] and c['oy']==sol['EC11']['oy'] and c['deg']==sol['EC11']['deg']][0]
jb_c = get_cand_from('J_BAT', 2, None, 'jb_ch') if False else None
for c in fl.gen_jbat(5):
    if c['ox']==sol['J_BAT']['ox'] and c['oy']==sol['J_BAT']['oy'] and c['deg']==sol['J_BAT']['deg']:
        jb_c = dict(c); jb_c['clist'] = sol.get('jb_ch', c['clist']); jb_c['channels'] = jb_c['clist']; break
es_c = [c for c in fl.gen_esp(5) if c['ox']==sol['ESP32']['ox'] and c['oy']==sol['ESP32']['oy'] and c['deg']==sol['ESP32']['deg']][0]
ep1_c = get_cand_from('EP1', 4, 'H', 'ep1_ch')
ep2_c = get_cand_from('EP2', 4, 'H', 'ep2_ch')
mp_c = get_cand_from('J_MIC', 7, 'H', 'mp_ch')
bt_c = get_cand_from('J_BOOT', 3, 'V', None)

for c in (ec_c, jb_c, es_c, ep1_c, ep2_c, mp_c, bt_c):
    ctx.add(c)
# MIC module & duct bodies (so wire/test/mount avoid them)
ctx.bodies.append((mic_box, 11.3))
ctx.bodies.append((duct_box, 8.4))

# Chosen 4 M2 mounting hole centers (KiCad coords) - verify clean
MH = [(-41.0, -26.0), (-44.0, 6.5), (27.5, -28.5), (30.5, 6.5)]
MH_NPTH_DRILL = 2.2  # M2.2 clearance for M2 screw, use MountingHole_2.2mm footprint or custom NPTH 2.2

cpads = np.array(ctx.pads)
cbs_b = np.array([b for b, _ in ctx.bodies])
chs_a = np.array(ctx.chs) if ctx.chs else np.zeros((0, 4))
sls_a = np.array(ctx.sls) if ctx.sls else np.zeros((0, 4))
ko = sol['ESP32']['ko']

# Verify each M2 mount hole clearances: NPTH hole r=1.1, reserve copper r=1.85; head r=1.95 clear of pads/bodies
for mx, my in MH:
    hr = (mx-1.85, my-1.85, mx+1.85, my+1.85)
    hd = (mx-1.95, my-1.95, mx+1.95, my+1.95)
    assert mx-1.1 > fl.BX0 and mx+1.1 < fl.BX1 and my-1.1 > fl.BY0 and my+1.1 < fl.BY1, f'MH edge {mx},{my}'
    assert fl.gap_ok(hr, fl.CUT, 0.8) and fl.gap_ok(hr, fl.P1N, 0.8), f'MH cutout {mx},{my}'
    for ur in fl.USLOT_RECTS: assert fl.gap_ok(hr, ur, 0.8)
    for hx, hy, r0 in fl.NPTH: assert math.hypot(mx-hx, my-hy) > r0 + 1.85 + 0.5
    ha = np.array([hd])
    assert not js.gap_vec(ha, cpads, 0.2).any(), f'MH pad conflict {(mx,my)}'
    assert not js.gap_vec(ha, cbs_b, 0.15).any(), f'MH body conflict {(mx,my)}'
    if len(chs_a): assert not js.gap_vec(ha, chs_a, 0.1).any(), f'MH ch conflict {(mx,my)}'
    if len(sls_a): assert not js.gap_vec(ha, sls_a, 0.1).any(), f'MH slot conflict {(mx,my)}'
print('All 4 M2 mount holes VERIFIED clean.')

# Reserve mount holes in context for wire/test pads
mh_res_pads = np.array([[mx-1.85, my-1.85, mx+1.85, my+1.85] for mx, my in MH])
mh_heads = np.array([[mx-2.1, my-2.1, mx+2.1, my+2.1] for mx, my in MH])

# Wire pads: 4 single THT pads Ø2.1 (drill 1.0, pad Ø2.2 -> hw=1.1), 1x4 row pitch 8 or 6.5 or 2x2 pitch 6.5
w_groups = []
for pitch in (8.0, 7.0, 6.5):
    for ox in np.arange(-36, 28, 0.5):
        for oy in np.arange(-30.5, -8.0, 0.5):
            w_groups.append(('row', round(float(pitch),1), [(round(float(ox + i * pitch), 2), round(float(oy), 2)) for i in range(4)]))
for bx in np.arange(-34, 24, 0.5):
    for by in np.arange(-30, -10, 0.5):
        w_groups.append(('2x2', 6.5, [(round(float(bx),2), round(float(by),2)), (round(float(bx+6.5),2), round(float(by),2)), (round(float(bx),2), round(float(by+6.5),2)), (round(float(bx+6.5),2), round(float(by+6.5),2))]))

nuts = [(-20.0, -27.5), (-12.0, -27.5), (-4.0, -27.5), (4.0, -27.5)]
best_wp = None; best_wp_sc = -1e9
smd_low = [(sx0, sy0, sx1, sy1) for sx0, sy0, sx1, sy1, szb in fl.SCREEN_SMD if szb < 9.7]

for kind, pitch, grp in w_groups:
    pr = np.array([[x - 1.1, y - 1.1, x + 1.1, y + 1.1] for x, y in grp])
    if np.any(pr[:, 0] < fl.BX0 + 1.0) or np.any(pr[:, 2] > fl.BX1 - 1.0) or np.any(pr[:, 1] < fl.BY0 + 1.0) or np.any(pr[:, 3] > fl.BY1 - 1.0): continue
    if np.any(js.rect_gap_vec(pr, cpads) < 0.95): continue
    if np.any(js.gap_vec(pr, cbs_b, 0.4).any(axis=1)): continue
    if len(chs_a) and np.any(js.gap_vec(pr, chs_a, 0.3).any(axis=1)): continue
    if len(sls_a) and np.any(js.rect_gap_vec(pr, sls_a) < 1.0): continue
    if np.any(js.gap_vec(pr, mh_res_pads, 0.2).any(axis=1)) or np.any(js.gap_vec(pr, mh_heads, 0.0).any(axis=1)): continue
    if ko and np.any(js.gap_vec(pr, np.array([ko]), 0.5).any(axis=1)): continue
    # CUT & P1N clearance for hole Ø1.0 (r=0.5) -> pad edge to cut >= 1.0 (already pad rect r check) use 1.0 gap to cut
    if any(not fl.gap_ok(tuple(r), fl.CUT, 1.0) or not fl.gap_ok(tuple(r), fl.P1N, 1.0) for r in pr): continue
    # screen SMD low boxes avoid (wire solder bumps)
    if any(any(not fl.gap_ok(tuple(r), sr, 0.3) for sr in smd_low) for r in pr): continue
    # also avoid all screen SMD boxes? Wire pads are THT on mainboard; solder bump top ~8.3 -> only boxes with z_bot<8.6 (inductor 8.2) matter; smd_low 9.7 is extra conservative and fine.
    # cost: total wire length from 4 nuts (sorted by x assignment to avoid crossing)
    pts_x = sorted(grp, key=lambda p: p[0])
    if len(set(p[1] for p in grp)) == 4:  # 2x2 -> assign by closest permutation brute (24 perms)
        import itertools
        best_len = 1e9
        for perm in itertools.permutations(grp):
            l = sum(math.hypot(px - nx, py - ny) for (px, py), (nx, ny) in zip(perm, nuts))
            best_len = min(best_len, l)
        total_wire = best_len
    else:
        total_wire = sum(math.hypot(px - nx, py - ny) for (px, py), (nx, ny) in zip(pts_x, nuts))
    sc = -total_wire + (15.0 if kind == 'row' else 0.0)
    if sc > best_wp_sc:
        best_wp_sc = sc; best_wp = (kind, pitch, grp, round(total_wire, 1))

print('Best wire pads:', best_wp)
assert best_wp is not None
# Order wire pads to correspond to nets [5V, GND, DP, DM]: match each nut by optimal assignment
import itertools
best_perm = min(itertools.permutations(best_wp[2]), key=lambda perm: sum(math.hypot(px-nx, py-ny) for (px,py),(nx,ny) in zip(perm, nuts)))
# perm[0]->nut 5V(-20,-27.5), perm[1]->GND(-12), perm[2]->D+(-4), perm[3]->D-(+4)
wire_net_map = list(zip(['5V_DOCK', 'GND', 'USB_DP_RAW', 'USB_DM_RAW'], [list(p) for p in best_perm]))
print('Wire pad net mapping (net -> (Xk,Yk)):', wire_net_map)

wp_pr = np.array([[p[1][0] - 1.1, p[1][1] - 1.1, p[1][0] + 1.1, p[1][1] + 1.1] for p in wire_net_map])
all_pads2 = np.vstack([cpads, wp_pr, mh_res_pads])

# Test pads 2 (IO16, IO42): Ø2.0 pad drill 1.0 (hw=1.0)
es_body = tuple(sol['ESP32']['body'])
tp_cands = []
for tx in np.arange(-46.0, 46.1, 0.5):
    for ty in np.arange(-30.0, 30.1, 0.5):
        r = (tx - 1.0, ty - 1.0, tx + 1.0, ty + 1.0)
        if r[0] < fl.BX0 + 1.2 or r[2] > fl.BX1 - 1.2 or r[1] < fl.BY0 + 1.2 or r[3] > fl.BY1 - 1.2: continue
        if not fl.gap_ok(r, fl.CUT, 1.2) or not fl.gap_ok(r, fl.P1N, 1.2): continue
        if any(not fl.gap_ok(r, ur, 1.2) for ur in fl.USLOT_RECTS): continue
        if ko and not fl.gap_ok(r, tuple(ko), 0.5): continue
        if not fl.gap_ok(r, es_body, 1.0): continue
        if not fl.gap_ok(r, mic_box, 1.0): continue
        ta = np.array([r])
        if js.gap_vec(ta, all_pads2, 0.4).any(): continue
        if js.gap_vec(ta, cbs_b, 0.3).any(): continue
        if len(chs_a) and js.gap_vec(ta, chs_a, 0.2).any(): continue
        if len(sls_a) and js.rect_gap_vec(ta, sls_a)[0][0] < 1.0: continue
        if any(math.hypot(tx - mx, ty - my) < 4.5 for mx, my in MH): continue
        ecx, ecy = (es_body[0]+es_body[2])/2, (es_body[1]+es_body[3])/2
        tp_cands.append((math.hypot(tx - ecx, ty - ecy), (round(float(tx),2), round(float(ty),2))))
tp_cands.sort()
t1 = tp_cands[0][1]
t2 = next(c[1] for c in tp_cands if math.hypot(c[1][0]-t1[0], c[1][1]-t1[1]) >= 4.5)
print('Test pads IO16 / IO42:', t1, t2)

sol['mount_holes_m2'] = [list(p) for p in MH]  # NPTH drill 2.2mm
sol['wire_pad_nets'] = wire_net_map            # [['5V_DOCK',[x,y]],...]
sol['test_pad_nets'] = [['TP_IO16', list(t1)], ['TP_IO42', list(t2)]]
for name, f in fl.FIXED.items():
    sol[name] = {'ox': f['ox'], 'oy': f['oy'], 'deg': f['deg'], 'pads': [(p[0], p[1], p[2]) for p in f['pads']]}
json.dump(sol, open(r'D:/prowork/2026-12-29-20-39-26/scripts/tht_solution.json', 'w'), indent=2)

# Plot final map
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
for ur in fl.USLOT_RECTS:
    rect(ur, fill=(255,255,255), outline=(80,80,80), w=1)
for hx, hy, hr in fl.NPTH:
    d.ellipse([px(hx-hr,hy-hr), px(hx+hr,hy+hr)], fill=(255,255,255), outline=(60,60,60), width=2)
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
for i,(mx,my) in enumerate(MH):
    d.ellipse([px(mx-2.0,my-2.0),px(mx+2.0,my+2.0)], outline=(0,120,0), width=1)
    d.ellipse([px(mx-1.1,my-1.1),px(mx+1.1,my+1.1)], fill=(255,255,255), outline=(0,0,0), width=3)
    d.text(px(mx-2, my-5.2), f'H{i+1}', fill=(0,90,0))
for net, (wx, wy) in wire_net_map:
    d.ellipse([px(wx-1.1,wy-1.1),px(wx+1.1,wy+1.1)], fill=(240,200,60), outline=(120,80,0), width=2)
    d.text(px(wx-2.5, wy-4.2), net.replace('_RAW',''), fill=(140,80,0))
for lbl,(tx,ty) in sol['test_pad_nets']:
    d.ellipse([px(tx-1.0,ty-1.0),px(tx+1.0,ty+1.0)], fill=(0,200,200), outline=(0,100,100))
    d.text(px(tx+1.2,ty-1.2), lbl.replace('TP_',''), fill=(0,110,110))
im.save(r'D:/prowork/2026-12-29-20-39-26/.research/tht_final_map.png')
print('Saved final map .research/tht_final_map.png')
