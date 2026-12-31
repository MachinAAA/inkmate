import json, math
import numpy as np

ROOT = r'D:/prowork/2026-12-29-20-39-26'
GEO = json.load(open(ROOT + '/scripts/inkmate_fp_local.json', encoding='utf-8'))
fx = json.load(open(ROOT + '/scripts/mainboard_fixed_pads.json', encoding='utf-8'))

def rot(x, y, deg):
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    return (x*c + y*s, -x*s + y*c)

def rect_gap(a, b):
    # (N,4) vs (M,4)
    a0, a1, a2, a3 = a[:,0:1], a[:,1:2], a[:,2:3], a[:,3:4]
    b0, b1, b2, b3 = b[:,0], b[:,1], b[:,2], b[:,3]
    dx = np.maximum(np.maximum(a0-b2, b0-a2), 0)
    dy = np.maximum(np.maximum(a1-b3, b1-a3), 0)
    sep = np.hypot(dx, dy)
    ov = np.minimum(np.minimum(a2,b2)-np.maximum(a0,b0), np.minimum(a3,b3)-np.maximum(a1,b1))
    return np.where(sep>0, sep, -ov)

L = fx  # fixed dump has fixed footprints & pads
# fixed SMD/THT copper pad rects
fixed_pads = np.array([[p['x0'], p['y0'], p['x1'], p['y1']] for p in fx['pads'] if p['attr'] != 3])
npth_holes = [(p['x'], p['y'], (p['w']+p['h'])/4) for p in fx['pads'] if p['attr'] == 3]  # circle approx radius w/2
# fixed body boxes (fab) in board coords (fab_box in fixed dump is local -> +100)
fixed_bodies = [(f['fab_box'][0]+100, f['fab_box'][1]+100, f['fab_box'][2]+100, f['fab_box'][3]+100) for f in fx['fixed'] if not f['ref'].startswith('MH')]

import sys
sys.path.insert(0, ROOT + '/scripts')
import solve_clean as sc

for fp_name, ztop, label in [('SOIC-16_3.9x9.9mm_P1.27mm', 9.3, 'CH340'), ('SOIC-8-1EP_3.9x4.9mm_P1.27mm_EP2.41x3.3mm', 9.2, 'TP4056'), ('SOT-23-6_Handsoldering', 8.9, 'USBLC6')]:
    res = {d: [] for d in (0, 90, 180, 270)}
    for deg in (0, 90, 180, 270):
        pg = []
        for p in GEO[fp_name]['pads']:
            if p['attr'] == 3: continue
            dx, dy = rot(p['x'], p['y'], deg)
            ang = (p['rot'] + deg) % 180
            swap = not (abs(ang) < 1 or abs(ang-180) < 1)
            hw, hh = (p['w']/2, p['h']/2) if not swap else (p['h']/2, p['w']/2)
            pg.append((dx, dy, hw, hh))
        for cx10 in range(540, 1460, 5):
            cx = cx10 / 10.0
            for cy10 in range(710, 1290, 5):
                cy = cy10 / 10.0
                prs = np.array([[cx+dx-hw, cy+dy-hh, cx+dx+hw, cy+dy+hh] for dx,dy,hw,hh in pg])
                if prs[:,0].min() < 51.5 or prs[:,2].max() > 148.5 or prs[:,1].min() < 68.5 or prs[:,3].max() > 131.5: continue
                # cutout / notch / uslot pad edge >= 0.7mm
                ok = True
                for o in [ (59.5,94.5,113.5,129.5), (129.5,79.0,150.0,102.0) ] + [(50.5,71.05,56.3,77.85), (50.5,104.15,56.3,110.95)]:
                    if np.any(rect_gap(prs, np.array([o])) < 0.7): ok = False; break
                if not ok: continue
                for hx, hy, hr in npth_holes:
                    if np.any(np.hypot(np.maximum(np.maximum(prs[:,0]-hx, hx-prs[:,2]), 0), np.maximum(np.maximum(prs[:,1]-hy, hy-prs[:,3]), 0)) < hr + 1.0):
                        ok = False; break
                if not ok: continue
                if np.any(rect_gap(prs, fixed_pads) < 0.35): continue
                # antenna keepout pads + anchor
                Lk = {'x0': 66.75 if False else None}
                # compute ko from LAYOUT
                import sys
                # use P.LAYOUT ko
                kl = json.load(open(ROOT + '/scripts/tht_solution.json', encoding='utf-8'))['ESP32']['ko']
                ko = (kl[0]+100, max(kl[1]+100, 68), kl[2]+100, min(kl[3]+100, 132))
                if cx >= ko[0] and cx <= ko[2] and cy >= ko[1] and cy <= ko[3]: continue
                if np.any(np.array([[r[0]<ko[2]+0.3 and r[2]>ko[0]-0.3 and r[1]<ko[3]+0.3 and r[3]>ko[1]-0.3] for r in prs]).any(axis=1)): continue
                # body box vs fixed THT bodies (only collision-relevant bodies: headers/switches/TF/EC11/BUZ/LEDs)
                body_x0, body_y0, body_x1, body_y1 = cx-2.6, cy-5.2, cx+2.6, cy+5.2  # conservative incl pins (SOIC-8 narrower y)
                if 'SOIC-8' in fp_name:
                    body_x0, body_x1 = cx-2.4, cx+2.4
                if deg in (90, 270):
                    body_x0, body_y0, body_x1, body_y1 = cx-5.2, cy-2.6, cx+5.2, cy+2.6
                    if 'SOIC-8' in fp_name:
                        body_x0, body_x1 = cx-2.5, cx+2.5  # half length 2.5, width 2.4
                for fb in fixed_bodies:
                    if not (body_x1 + 0.2 <= fb[0] or fb[2] + 0.2 <= body_x0 or body_y1 + 0.2 <= fb[1] or fb[3] + 0.2 <= body_y1):
                        ok = False; break
                if not ok: continue
                # screen back boxes for body height ztop (avoid boxes z_bot < ztop + 0.4)
                scr_boxes = []
                for sx0, sy0, sx1, sy1, szb in sc.SCREEN_SMD:
                    if szb < ztop + 0.4:
                        scr_boxes.append((sx0+100, sy0+100, sx1+100, sy1+100))
                for sb in scr_boxes:
                    if not (body_x1 + 0.2 <= sb[0] or sb[2] + 0.2 <= body_x0 or body_y1 + 0.2 <= sb[1] or sb[3] + 0.2 <= body_y1):
                        ok = False; break
                if not ok: continue
                # MIC module box avoid for body (module bottom Z=8.7)
                mb = json.load(open(ROOT + '/scripts/tht_solution.json', encoding='utf-8'))['mic']['module_box_k']
                mbb = (mb[0]+100, mb[1]+100, mb[2]+100, mb[3]+100)
                if not (body_x1 + 0.3 <= mbb[0] or mbb[2] + 0.3 <= body_x0 or body_y1 + 0.3 <= mbb[1] or mbb[3] + 0.3 <= body_y1):
                    continue
                res[deg].append((round(cx-100, 1), round(cy-100, 1)))
    print(label, 'valid local positions count per deg:', {d: len(v) for d, v in res.items()})
    for d, v in res.items():
        if v:
            xs = sorted(set(p[0] for p in v)); ys = sorted(set(p[1] for p in v))
            print(f'  deg {d}: X range [{min(xs)},{max(xs)}], Y range [{min(ys)},{max(ys)}], sample {v[:8]}')
