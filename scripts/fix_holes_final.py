import json, math, sys, random, itertools
import numpy as np
sys.path.insert(0, r'D:/prowork/2026-12-29-20-39-26/scripts')
import fast_layout as fl
import joint_search as js

p = r'D:/prowork/2026-12-29-20-39-26/scripts/tht_solution.json'
sol = json.load(open(p))
mic_box = tuple(sol['mic']['module_box_k'])
duct_box = tuple(sol['mic']['duct_box_k'])
xc = sol['mic']['xc_dev']

ctx = fl.FC(mic_box)
# rebuild big components into context (J_MIC as bare THT pads: no plastic body, only prects!)
ec_c = [c for c in fl.gen_ec11(5) if c['ox']==sol['EC11']['ox'] and c['oy']==sol['EC11']['oy'] and c['deg']==sol['EC11']['deg']][0]
jb_c = [c for c in fl.gen_jbat(5) if c['ox']==sol['J_BAT']['ox'] and c['oy']==sol['J_BAT']['oy'] and c['deg']==sol['J_BAT']['deg']][0]
es_c = [c for c in fl.gen_esp(5) if c['ox']==sol['ESP32']['ox'] and c['oy']==sol['ESP32']['oy'] and c['deg']==sol['ESP32']['deg']][0]
ep1_c = [c for c in fl.gen_ph(4,'H') if c['ox']==sol['EP1']['ox'] and c['oy']==sol['EP1']['oy'] and c['deg']==sol['EP1']['deg']][0]
ep2_c = [c for c in fl.gen_ph(4,'H') if c['ox']==sol['EP2']['ox'] and c['oy']==sol['EP2']['oy'] and c['deg']==sol['EP2']['deg']][0]
bt_c = [c for c in fl.gen_ph(3,'V') if c['ox']==sol['J_BOOT']['ox'] and c['oy']==sol['J_BOOT']['oy'] and c['deg']==sol['J_BOOT']['deg']][0]

for c in (ec_c, jb_c, es_c, ep1_c, ep2_c, bt_c):
    ctx.add(c)
# J_MIC: only add its 7 pads (bare solder pad row, no plastic body!)
jmic_pr = []
for num, x, y in sol['J_MIC']['pads']:
    jmic_pr.append((x-0.9, y-0.9, x+0.9, y+0.9))
ctx.pads.extend(jmic_pr)
# MIC module & duct bodies
ctx.bodies.append((mic_box, 11.3))
ctx.bodies.append((duct_box, 8.4))

cpads = np.array(ctx.pads); cbs_b = np.array([b for b,_ in ctx.bodies])
chs_a = np.array(ctx.chs) if ctx.chs else np.zeros((0,4)); sls_a = np.array(ctx.sls) if ctx.sls else np.zeros((0,4))
ko = sol['ESP32']['ko']
sds_low = [(sx0,sy0,sx1,sy1) for sx0,sy0,sx1,sy1,szb in fl.SCREEN_SMD if szb < 9.7]

# --- Mount holes: M2 (hole r=1.1, reserve r=1.75, head r=2.0) explicitly clear of MIC & duct by 1.5mm ---
mh_list = []
for mx in np.arange(-46.0, 46.01, 1.0):
    for my in np.arange(-30.0, 30.01, 1.0):
        mx, my = round(float(mx),1), round(float(my),1)
        hr = (mx-1.75, my-1.75, mx+1.75, my+1.75)
        hd = (mx-2.0, my-2.0, mx+2.0, my+2.0)
        if mx-1.1 < fl.BX0+1.2 or mx+1.1 > fl.BX1-1.2 or my-1.1 < fl.BY0+1.2 or my+1.1 > fl.BY1-1.2: continue
        if not fl.gap_ok(hr, fl.CUT, 1.0) or not fl.gap_ok(hr, fl.P1N, 1.0): continue
        if any(not fl.gap_ok(hr, ur, 1.0) for ur in fl.USLOT_RECTS): continue
        if any(math.hypot(mx-hx,my-hy) < hr0+3.6 for hx,hy,hr0 in fl.NPTH): continue
        if not fl.gap_ok(hd, mic_box, 1.2) or not fl.gap_ok(hd, duct_box, 1.5): continue
        ha = np.array([hd])
        if js.gap_vec(ha, cpads, 0.15).any(): continue
        if js.gap_vec(ha, cbs_b, 0.2).any(): continue
        if len(chs_a) and js.gap_vec(ha, chs_a, 0.1).any(): continue
        if len(sls_a) and js.gap_vec(ha, sls_a, 0.1).any(): continue
        if ko and not fl.gap_ok(hd, tuple(ko), 0.4): continue
        if any(not fl.gap_ok(hd, r, 0.2) for r in sds_low): continue
        mh_list.append((mx, my))
print('valid M2 mount positions (excl MIC/duct):', len(mh_list))

rng = random.Random(99)
mh_sel = None; best_sc = -1e9
for _ in range(4000):
    pool = mh_list[:]; rng.shuffle(pool)
    sel = [pool[0]]
    for pt in pool[1:]:
        if all(math.hypot(pt[0]-q[0], pt[1]-q[1]) >= 22.0 for q in sel):
            sel.append(pt)
            if len(sel) == 4: break
    if len(sel) < 4: continue
    ds = sum(math.hypot(sel[i][0]-sel[j][0], sel[i][1]-sel[j][1]) for i in range(4) for j in range(i+1, 4))
    per_d = sum(min(x+49, 49-x, y+32, 32-y) for x, y in sel)
    # penalize holes far from board edges heavily to encourage perimeter placement
    sc = ds - per_d * 7.0
    if sc > best_sc: best_sc = sc; mh_sel = sel
assert mh_sel is not None, 'no 4 mount holes'
print('Selected 4 M2 mount holes:', mh_sel)

mh_res_arr = np.array([[mx-1.75, my-1.75, mx+1.75, my+1.75] for mx, my in mh_sel])
mh_head_arr = np.array([[mx-2.2, my-2.2, mx+2.2, my+2.2] for mx, my in mh_sel])

# --- Wire pads: 4 pads hw=1.1, prefer neat row or compact block, outside ko & MIC & duct ---
w_groups = []
for pitch in (8.0, 7.0, 6.5):
    for ox in range(-36, 26, 1):
        for oy in range(-30, -8, 1):
            w_groups.append((1, [(float(ox + i*pitch), float(oy)) for i in range(4)]))
for bx in range(-34, 24, 2):
    for by in range(-30, -10, 2):
        w_groups.append((2, [(float(bx), float(by)), (float(bx+6.5), float(by)), (float(bx), float(by+6.5)), (float(bx+6.5), float(by+6.5))]))

nuts = [(-20.0, -27.5), (-12.0, -27.5), (-4.0, -27.5), (4.0, -27.5)]
best_wp = None; best_wc = 1e9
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
    if any(not fl.gap_ok(tuple(r), mic_box, 1.0) or not fl.gap_ok(tuple(r), duct_box, 1.0) for r in pr): continue
    if any(not fl.gap_ok(tuple(r), r_s, 0.3) for r in pr for r_s in sds_low): continue
    if kind == 1:
        pts_x = sorted(grp, key=lambda pt: pt[0])
        wl = sum(math.hypot(x-nx, y-ny) for (x,y),(nx,ny) in zip(pts_x, nuts))
    else:
        wl = min(sum(math.hypot(x-nx, y-ny) for (x,y),(nx,ny) in zip(perm, nuts)) for perm in itertools.permutations(grp))
    cost = wl - (14.0 if kind == 1 else 0.0)
    if cost < best_wc: best_wc = cost; best_wp = grp
assert best_wp is not None
best_perm = min(itertools.permutations(best_wp), key=lambda perm: sum(math.hypot(x-nx, y-ny) for (x,y),(nx,ny) in zip(perm, nuts)))
wire_net_map = [[net, [round(float(pt[0]),2), round(float(pt[1]),2)]] for net, pt in zip(['5V_DOCK','GND','USB_DP_RAW','USB_DM_RAW'], best_perm)]
wp_pr = np.array([[p[1][0]-1.1, p[1][1]-1.1, p[1][0]+1.1, p[1][1]+1.1] for p in wire_net_map])

# --- Test pads: pick pair first (5~9mm apart), then verify against wire pads etc. Avoid interleaving wire row by keeping >=6mm from every wire pad ---
all_pads_no_tp = np.vstack([cpads, wp_pr, mh_res_arr])
tp_pts = []
for tx in np.arange(-45.5, 45.51, 0.5):
    for ty in np.arange(-29.5, 29.51, 0.5):
        r = (tx-1.0, ty-1.0, tx+1.0, ty+1.0)
        if r[0] < fl.BX0+1.3 or r[2] > fl.BX1-1.3 or r[1] < fl.BY0+1.3 or r[3] > fl.BY1-1.3: continue
        if not fl.gap_ok(r, fl.CUT, 1.2) or not fl.gap_ok(r, fl.P1N, 1.2): continue
        if any(not fl.gap_ok(r, ur, 1.2) for ur in fl.USLOT_RECTS): continue
        if ko and not fl.gap_ok(r, tuple(ko), 0.6): continue
        if not fl.gap_ok(r, mic_box, 1.2) or not fl.gap_ok(r, duct_box, 1.5): continue
        if any(math.hypot(tx-wx, ty-wy) < 6.0 for _, (wx, wy) in wire_net_map): continue
        ta = np.array([r])
        if js.gap_vec(ta, all_pads_no_tp, 0.5).any(): continue
        if js.gap_vec(ta, cbs_b, 0.3).any(): continue
        if len(chs_a) and js.gap_vec(ta, chs_a, 0.2).any(): continue
        if len(sls_a) and js.rect_gap_vec(ta, sls_a)[0][0] < 1.0: continue
        if any(math.hypot(tx-mx, ty-my) < 4.5 for mx,my in mh_sel): continue
        tp_pts.append((round(float(tx),1), round(float(ty),1)))
es_b = tuple(sol['ESP32']['body'])
ecx, ecy = (es_b[0]+es_b[2])/2, (es_b[1]+es_b[3])/2
tp_pts.sort(key=lambda pt: math.hypot(pt[0]-ecx, pt[1]-ecy))
tp_pair = None
for i in range(len(tp_pts)):
    for j in range(i+1, len(tp_pts)):
        a, b = tp_pts[i], tp_pts[j]
        dd = math.hypot(a[0]-b[0], a[1]-b[1])
        if 6.0 <= dd <= 12.0:
            # both pads mutually clear (check pad-to-pad gap >=0.8 already ensured by dd>=6 vs r=1)
            tp_pair = [list(a), list(b)]; break
    if tp_pair: break
assert tp_pair is not None
print('Test pads:', tp_pair)

sol['mount_holes_m2'] = [list(pt) for pt in mh_sel]
sol['wire_pad_nets'] = wire_net_map
sol['test_pad_nets'] = [['TP_IO16', tp_pair[0]], ['TP_IO42', tp_pair[1]]]
for name, f in fl.FIXED.items():
    sol[name] = {'ox': f['ox'], 'oy': f['oy'], 'deg': f['deg'], 'pads': [(p[0], p[1], p[2]) for p in f['pads']]}
json.dump(sol, open(p, 'w'), indent=2)
print('Saved updated tht_solution.json')
