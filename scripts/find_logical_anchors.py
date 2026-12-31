import json
import math
import os
import sys

import numpy as np

ROOT = r'D:/prowork/2026-12-29-20-39-26'
sys.path.insert(0, ROOT + '/scripts')
sys.path.insert(0, ROOT + '/hardware')
import circuit_def as cd
from place_smd_clean import pad_geom, body_box, rect_gap, gap_boxes, GEO


def plastic_box(fp_short, deg):
    fb = GEO[fp_short]['fab']
    if fb is None:
        pg = pad_geom(fp_short, deg)
        xs = [p[1] for p in pg]; ys = [p[2] for p in pg]
        return (min(xs), min(ys), max(xs), max(ys))
    r = math.radians(deg); c, s = math.cos(r), math.sin(r)
    corners = [(fb[0]*c + fb[1]*s, -fb[0]*s + fb[1]*c), (fb[2]*c + fb[1]*s, -fb[2]*s + fb[1]*c),
               (fb[2]*c + fb[3]*s, -fb[2]*s + fb[3]*c), (fb[0]*c + fb[3]*s, -fb[0]*s + fb[3]*c)]
    return (min(p[0] for p in corners), min(p[1] for p in corners), max(p[0] for p in corners), max(p[1] for p in corners))


L = cd.P.LAYOUT
comps = cd.build_mainboard()
comp_by_ref = {c['ref']: c for c in comps}

fx = json.load(open(ROOT + '/scripts/mainboard_fixed_pads.json', encoding='utf-8'))
IC_REFS = ['U2', 'U5', 'U3', 'Q1', 'Q2', 'D1', 'U4', 'Q4', 'Q3', 'Q5', 'D2']
fixed_pad_list = [p for p in fx['pads'] if p['ref'] not in IC_REFS and p['ref'] not in ('J7', 'J8', 'J9', 'J10', 'TP1', 'TP2')]
fixed_fcu = np.array([[p['x0'], p['y0'], p['x1'], p['y1']] for p in fixed_pad_list if p['fcu']])
npth = []
for p in fixed_pad_list:
    if p['attr'] == 3:
        r = (p['w'] + p['h']) / 4.0 if p['w'] > 0 else p['drill'] / 2.0
        npth.append((p['x'], p['y'], r))

cuts = [(59.5, 94.5, 113.5, 129.5), (129.5, 79.0, 150.0, 102.0), (50.5, 71.05, 56.3, 77.85), (50.5, 104.15, 56.3, 110.95)]
mb = L['mic']['module_box_k']; dc = L['mic']['duct_box_k']
extra_body = [(mb[0]+100, mb[1]+100, mb[2]+100, mb[3]+100), (dc[0]-0.4+100, dc[1]-0.2+100, dc[2]+0.4+100, dc[3]+0.2+100)]
kl = cd.P.KO_RF_LOCAL
ko = (kl[0]+100-0.2, kl[1]+100-0.2, kl[2]+100+0.2, kl[3]+100+0.2)
ind_b = [(74.4, 84.4, 80.0, 88.8)]
low_tall_b = [(73.5, 89.0, 80.1, 98.6), (54.4, 84.5, 61.0, 101.0)]
mh_res = []
for f in fx['fixed']:
    if f['ref'] in IC_REFS or f['ref'] in ('J7','J8','J9','J10'):
        continue
    if f['ref'].startswith('MH') and f['ref'] not in ('MH5', 'MH6'):
        mh_res.append((f['x'], f['y'], 2.6))

fixed_bodies = []
for f in fx['fixed']:
    if f['ref'] in IC_REFS or f['ref'] in ('J7','J8','J9','J10','TP1','TP2'):
        continue
    if f['short'] in ('Conn_01x01', 'MountingHole') or f['ref'].startswith('MH') or f['ref'].startswith('TP'):
        continue
    fixed_bodies.append(tuple(f['fab_board']))

# Also forbid ICs overlapping U1 body box even under-module (already in fixed_bodies via U1 fab)
NECK_CORRIDOR = (66.0, 89.5, 115.0, 93.6)  # keep main horizontal artery free of IC bodies


def check_candidate(fp_short, cx, cy, deg, placed_pr_list, placed_body_list, use_neck=True, fx_pad_gap=0.55):
    pg = pad_geom(fp_short, deg)
    bb_body = body_box(fp_short, deg)
    pb = plastic_box(fp_short, deg)
    minx = min([pb[0]] + [p[1]-p[3] for p in pg]); maxx = max([pb[2]] + [p[1]+p[3] for p in pg])
    miny = min([pb[1]] + [p[2]-p[4] for p in pg]); maxy = max([pb[3]] + [p[2]+p[4] for p in pg])
    prs = np.array([[cx + p[1]-p[3], cy + p[2]-p[4], cx + p[1]+p[3], cy + p[2]+p[4]] for p in pg])
    b_arr = np.array([[cx+minx, cy+miny, cx+maxx, cy+maxy]])
    pb_arr = np.array([[cx+pb[0], cy+pb[1], cx+pb[2], cy+pb[3]]])
    if minx + cx < 51.6 or maxx + cx > 148.4 or miny + cy < 68.6 or maxy + cy > 131.4:
        return False
    for cr in cuts:
        if np.min(rect_gap(prs, np.array([cr]))) < 0.5:
            return False
    for hx, hy, hr in npth:
        dx = np.maximum(np.maximum(prs[:,0]-hx, hx-prs[:,2]), 0.0)
        dy = np.maximum(np.maximum(prs[:,1]-hy, hy-prs[:,3]), 0.0)
        hm = 0.65 if hr > 2.0 else 0.5
        if np.any(np.hypot(dx, dy) < hr + hm):
            return False
    for hx, hy, rr in mh_res:
        dx = np.maximum(np.maximum(prs[:,0]-hx, hx-prs[:,2]), 0.0)
        dy = np.maximum(np.maximum(prs[:,1]-hy, hy-prs[:,3]), 0.0)
        if np.any(np.hypot(dx, dy) < rr):
            return False
    if np.min(rect_gap(prs, fixed_fcu)) < fx_pad_gap:
        return False
    if gap_boxes(b_arr, np.array(fixed_bodies), 0.25)[0]:
        return False
    if gap_boxes(b_arr, np.array(extra_body), 0.3)[0]:
        return False
    # KO_RF pads
    for r in prs:
        if r[0] < ko[2] and r[2] > ko[0] and r[1] < ko[3] and r[3] > ko[1]:
            return False
    for sb in ind_b + low_tall_b:
        boxes = [tuple(pb_arr[0])] + [tuple(r) for r in prs]
        for r in boxes:
            if r[0] < sb[2]+0.2 and r[2] > sb[0]-0.2 and r[1] < sb[3]+0.2 and r[3] > sb[1]-0.2:
                return False
    if use_neck and pb_arr[0][0] < NECK_CORRIDOR[2] and pb_arr[0][2] > NECK_CORRIDOR[0] and pb_arr[0][1] < NECK_CORRIDOR[3] and pb_arr[0][3] > NECK_CORRIDOR[1]:
        return False
    if placed_pr_list:
        all_p = np.vstack(placed_pr_list)
        if np.min(rect_gap(prs, all_p)) < 0.6:
            return False
        if gap_boxes(pb_arr, np.array(placed_body_list), 0.3)[0]:
            return False
    return True


# Step 1: choose wire_pad_nets first so ICs avoid them
def wire_ok_base(x, y, used_w):
    r = 1.05
    pr = np.array([[x-r, y-r, x+r, y+r]])
    if np.min(rect_gap(pr, fixed_fcu)) < 1.2:
        return False
    for cr in cuts:
        if np.min(rect_gap(pr, np.array([cr]))) < 1.2:
            return False
    for hx, hy, hr in npth:
        if math.hypot(x-hx, y-hy) < hr + r + 0.8:
            return False
    for hx, hy, rr in mh_res:
        if math.hypot(x-hx, y-hy) < rr + 0.5:
            return False
    if x-r < 51.6 or x+r > 148.4 or y-r < 68.6 or y+r > 131.4:
        return False
    if any(math.hypot(x - ux, y - uy) < 4.3 for ux, uy in used_w):
        return False
    return True

wire_targets = [('5V_DOCK', (66.5, 74.0)), ('USB_DP_RAW', (66.5, 78.5)), ('USB_DM_RAW', (66.5, 83.5)), ('GND', (66.5, 88.0))]
wire_out = []
used_w = []
for nn, (wx0, wy0) in wire_targets:
    found = None
    for rad in np.arange(0, 12.1, 0.5):
        for dx in np.arange(-rad, rad + 0.01, 0.5):
            for dy in (-rad, rad) if rad > 0 else (0.0,):
                wx, wy = round(wx0 + dx, 3), round(wy0 + dy, 3)
                if wire_ok_base(wx, wy, used_w):
                    found = (wx, wy); break
            if found: break
        if found: break
    if not found:
        raise RuntimeError(f'No wire pad pos for {nn}')
    used_w.append(found)
    wire_out.append([nn, [round(found[0] - 100, 3), round(found[1] - 100, 3)]])
print('wire_pad_nets local:', wire_out, 'board:', used_w)

# Add wire pads to fixed obstacles for IC search
w_rects = []
for (wx, wy) in used_w:
    w_rects.append([wx - 1.05, wy - 1.05, wx + 1.05, wy + 1.05])
fixed_fcu = np.vstack([fixed_fcu, np.array(w_rects)])
for b in w_rects:
    fixed_bodies.append((b[0], b[1], b[2], b[3]))
# also forbid IC pads within 1.0mm of wire pads (we added fixed_bodies margin 0.25, add explicit pad check below via fx_pad_gap bump)
# Rebuild fixed_fcu to include wire rects with fx_pad_gap 0.55 -> wire pad-to-IC-pad gap >=0.55 OK for PCB traces, hand-solder wires sit on outer side.

targets = {
    'U5': ((70.8, 81.2), 0),
    'U2': ((77.0, 81.5), 0),
    'U3': ((63.5, 85.5), 270),
    'Q1': ((62.5, 77.5), 0),
    'Q2': ((73.5, 91.2), 0),
    'D1': ((72.0, 87.5), 0),
    'U4': ((59.0, 80.0), 0),
    'Q4': ((112.0, 81.5), 0),
    'Q3': ((111.0, 86.5), 0),
    'Q5': ((138.0, 100.5), 0),
    'D2': ((134.0, 99.0), 0),
}

placed_pr_list = []
placed_body_list = []
chosen = {}
order = ['U5', 'U2', 'U3', 'Q1', 'Q2', 'D1', 'U4', 'Q4', 'Q3', 'Q5', 'D2']
for ref in order:
    c = comp_by_ref[ref]
    fp = c['fp'].split(':')[1]
    (tx, ty), pd = targets[ref]
    best = None; best_cost = 1e18
    for rad in range(0, 165, 5):
        for dx in np.arange(-rad/10.0, rad/10.0 + 0.01, 0.5):
            for dy in np.arange(-rad/10.0, rad/10.0 + 0.01, 0.5):
                if rad > 0 and math.hypot(dx, dy) > rad/10.0 + 0.35:
                    continue
                cx, cy = round(tx + dx, 3), round(ty + dy, 3)
                for deg in (0, 90, 180, 270):
                    deg_pen = 0.0 if deg == pd else 1.5
                    cost = math.hypot(cx - tx, cy - ty) + deg_pen
                    if cost >= best_cost:
                        continue
                    if check_candidate(fp, cx, cy, deg, placed_pr_list, placed_body_list, use_neck=(ref not in ('Q2',))):
                        best_cost = cost
                        best = (cx, cy, deg)
        if best is not None and rad/10.0 >= best_cost + 3:
            break
    if best is None:
        raise RuntimeError(f'Could not find logical position for {ref} near {targets[ref]}')
    cx, cy, deg = best
    pg = pad_geom(fp, deg)
    prs = np.array([[cx + p[1]-p[3], cy + p[2]-p[4], cx + p[1]+p[3], cy + p[2]+p[4]] for p in pg])
    pb = plastic_box(fp, deg)
    pb_arr = (cx+pb[0], cy+pb[1], cx+pb[2], cy+pb[3])
    placed_pr_list.append(prs)
    placed_body_list.append(pb_arr)
    chosen[ref] = [round(cx - 100, 4), round(cy - 100, 4), int(deg)]
    print(f'{ref:4s} chosen board=({cx:.2f},{cy:.2f}) local=({cx-100:.2f},{cy-100:.2f}) deg={deg} (target {targets[ref][0]})')

# Test pads near U1 pins, outside module can, also avoid wire pads
def test_pad_ok(x, y):
    r = 1.05
    pr = np.array([[x-r, y-r, x+r, y+r]])
    if x > 81.7 - 1.05 - 0.3 and x < 107.3 + 1.05 + 0.3 and y > 70.0 - 1.05 - 0.3 and y < 88.0 + 1.05 + 0.3:
        return False
    if np.min(rect_gap(pr, fixed_fcu)) < 0.8:
        return False
    if placed_pr_list and np.min(rect_gap(pr, np.vstack(placed_pr_list))) < 0.8:
        return False
    for cr in cuts:
        if np.min(rect_gap(pr, np.array([cr]))) < 1.2:
            return False
    for hx, hy, hr in npth:
        if math.hypot(x-hx, y-hy) < hr + r + 0.8:
            return False
    for hx, hy, rr in mh_res:
        if math.hypot(x-hx, y-hy) < rr + r:
            return False
    if x-r < 51.6 or x+r > 148.4 or y-r < 68.6 or y+r > 131.4:
        return False
    # test pad bbox must also stay clear of KO_RF antenna keepout with 0.5mm margin
    if not (x + r + 0.5 < kl[0] + 100 or x - r - 0.5 > kl[2] + 100 or y + r + 0.5 < kl[1] + 100 or y - r - 0.5 > kl[3] + 100):
        return False
    for pb_arr in placed_body_list:
        if pb_arr[0]-0.6 < x < pb_arr[2]+0.6 and pb_arr[1]-0.6 < y < pb_arr[3]+0.6:
            return False
    return True

t_out = {}
used_tp = []
for key, (px_t, py_t) in [('TP_IO42', (95.59, 70.25)), ('TP_IO16', (99.40, 87.75))]:
    cands = []
    for x in np.arange(52, 148, 0.5):
        for y in np.arange(69, 131, 0.5):
            d = math.hypot(x - px_t, y - py_t)
            if d > 18.0:
                continue
            if any(math.hypot(x - ux, y - uy) < 3.5 for ux, uy in used_tp):
                continue
            if test_pad_ok(x, y):
                cands.append((d, round(x, 2), round(y, 2)))
    cands.sort()
    if not cands:
        raise RuntimeError(f'No test pad position near {key}')
    d, bx, by = cands[0]
    used_tp.append((bx, by))
    t_out[key] = [round(bx - 100, 3), round(by - 100, 3)]
    print(f'{key} chosen board=({bx},{by}) dist to pin = {d:.2f}mm local={t_out[key]}')

json.dump(chosen, open(ROOT + '/scripts/manual_ic_anchors.json', 'w'), indent=1)
overrides = {'wire_pad_nets': wire_out, 'test_pad_nets': [['TP_IO16', t_out['TP_IO16']], ['TP_IO42', t_out['TP_IO42']]]}
json.dump(overrides, open(ROOT + '/scripts/logical_overrides.json', 'w'), indent=1)
print('Wrote manual_ic_anchors.json and logical_overrides.json')
