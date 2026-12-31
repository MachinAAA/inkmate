import sys, os, json, math
import numpy as np
ROOT = r'D:/prowork/2026-12-29-20-39-26'
sys.path.insert(0, ROOT + '/scripts')
import place_smd as ps

# Build placer object with same inputs as mainboard by monkey-calling run_smd_place pieces:
# replicate minimal init data
import circuit_def as cd
L = cd.P.LAYOUT
fx = json.load(open(ROOT + '/scripts/mainboard_fixed_pads.json', encoding='utf-8'))
bx = (51.0, 149.0, 68.0, 132.0)
cut = (59.5, 94.5, 113.5, 129.5)
notch = (129.5, 79.0, 150.0, 102.0)
uslots = [(50.5, -25.55 - 3.4 + 100, 52.9, -25.55 + 3.4 + 100), (50.5, 7.55 - 3.4 + 100, 52.9, 7.55 + 3.4 + 100)]
npth_all = []
for p in fx['pads']:
    if p['attr'] == 3:
        r = p['drill']/2 if p['drill'] > 0 else max(p['w'], p['h'])/2
        npth_all.append((p['x'], p['y'], r))
mh_holes = [(f['x'], f['y'], 3.2) for f in fx['fixed'] if f['ref'] in ('MH1','MH2','MH3','MH4')]
mic_b = L['mic']['module_box_k']
mic_board = (mic_b[0]+100, mic_b[1]+100, mic_b[2]+100, mic_b[3]+100)
fixed_bodies_local = [(f['fab_box'][0]+100, f['fab_box'][1]+100, f['fab_box'][2]+100, f['fab_box'][3]+100) for f in fx['fixed'] if not f['ref'].startswith('MH')]
ko_l = L['ESP32']['ko']
ko = (ko_l[0]+100, max(ko_l[1]+100, bx[2]), ko_l[2]+100, min(ko_l[3]+100, bx[3]))

placer = ps.SMDPlacer('mainboard', cd.build_mainboard(), bx, cut, notch, uslots, npth_all, mh_holes, [mic_board], [], [], ko, fixed_bodies_local, [])
fixed_fcu = placer.fixed_fcu_pads_arr

fp_short = 'SOIC-16_3.9x9.9mm_P1.27mm'
deg = 0
pg = ps.pad_geom_for_deg(fp_short, deg)
bb = ps.body_box_for_deg(fp_short, deg)
print('SOIC pad bbox extent local x/y, body bb:', bb, 'n pads', len(pg))
rects_local = np.array([[p['dx']-p['hw'], p['dy']-p['hh'], p['dx']+p['hw'], p['dy']+p['hh']] for p in pg])

counts = {k: 0 for k in ['board', 'cut_uslot_npth', 'mh', 'fixed_pads', 'fixed_bodies', 'mic', 'ko', 'screen']}
examples = {}
for cx10 in range(600, 1450, 10):
    for cy10 in range(760, 1290, 10):
        cx, cy = cx10/10, cy10/10
        prs = np.array([[cx+r[0], cy+r[1], cx+r[2], cy+r[3]] for r in rects_local])
        bbr = (cx+bb[0], cy+bb[1], cx+bb[2], cy+bb[3])
        if prs[:,0].min() < bx[0]+0.5 or prs[:,2].max() > bx[1]-0.5 or prs[:,1].min() < bx[2]+0.5 or prs[:,3].max() > bx[3]-0.5: continue
        counts['board'] += 1
        ok = True
        for o in (cut, notch):
            if np.any(ps.rect_gap_matrix(prs, np.array([o])) < 0.6): ok = False
        if ok:
            for u in uslots:
                if np.any(ps.rect_gap_matrix(prs, np.array([u])) < 0.6): ok = False
        if ok:
            for hx,hy,hr in npth_all:
                for r in prs:
                    if math.hypot(max(r[0]-hx,hx-r[2],0), max(r[1]-hy,hy-r[3],0)) < hr+1.0: ok=False; break
                if not ok: break
        if not ok: continue
        counts['cut_uslot_npth'] += 1
        ok = True
        for hx,hy,res_r in mh_holes:
            for r in prs:
                if math.hypot(max(r[0]-hx,hx-r[2],0), max(r[1]-hy,hy-r[3],0)) < res_r: ok=False; break
        if not ok: continue
        counts['mh'] += 1
        if np.any(ps.rect_gap_matrix(prs, fixed_fcu) < 0.45): continue
        counts['fixed_pads'] += 1
        ok = True
        for fb in fixed_bodies_local:
            if not (bbr[2]+0.15 <= fb[0] or fb[2]+0.15 <= bbr[0] or bbr[3]+0.15 <= fb[1] or fb[3]+0.15 <= bbr[1]): ok=False
        if not ok:
            if 'fixed_bodies' not in examples: examples['fixed_bodies'] = (cx, cy, bbr, fb)
            continue
        counts['fixed_bodies'] += 1
        if bbr[2]+0.3 > mic_board[0] and bbr[0]-0.3 < mic_board[2] and bbr[3]+0.3 > mic_board[1] and bbr[1]-0.3 < mic_board[3]: continue
        counts['mic'] += 1
        if any(r[0] < ko[2]+0.3 and r[2] > ko[0]-0.3 and r[1] < ko[3]+0.3 and r[3] > ko[1]-0.3 for r in prs) or (ko[0] <= cx <= ko[2] and ko[1] <= cy <= ko[3]): continue
        counts['ko'] += 1
        counts['screen'] += 1
print('funnel counts (deg=0):', counts)
if 'fixed_bodies' in examples: print('example fixed body block:', examples['fixed_bodies'])
