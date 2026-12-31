import math, json

geo = json.load(open(r'D:/prowork/2026-12-29-20-39-26/scripts/fp_geometry_full.json'))
pads_all = [p for p in geo['RF_Module:ESP32-S3-WROOM-1']['pads'] if p['num'] != '' and p['num'] != '41']
print('signal pads count', len(pads_all))

BX0, BX1, BY0, BY1 = -49.0, 49.0, -32.0, 32.0
CUT = (-40.5, -5.5, 13.5, 29.5)
P1N = (29.5, -20.5, 50.0, 1.5)
STAND_HOLES = [(37.6, -25.55, 3.0), (37.6, 7.55, 3.0)]
U_SLOTS = [(-47.1, -25.55, 3.4), (-47.1, 7.55, 3.4)]

# Screen back obstacles where module shield (top Z=10.7) cannot overlap (device coords X_d, Y_d)
SCR_SMD_OBS = [
    (-37.5, -0.5, -19.0, 17.5),   # C: SMD+inductor cluster (convert to KiCad below)
    (-1.5, 0.5, 8.5, 12.5),       # B: TSSOP cluster
    (11.0, 0.0, 23.8, 12.8),      # A: left-image SMD cluster -> device right
    (-45.8, -2.8, -38.5, 17.5),   # D: J2 FPC connector
    (-13.8, 10.2, -7.0, 13.8),    # BS resistor 0805 on screen back (Z bottom ~10.9)
    (32.0, -1.0, 40.2, 20.8),     # P1 white socket (though notch already covers most)
]
SCR_OBS_K = [(x0, -y1, x1, -y0) for (x0,y0,x1,y1) in SCR_SMD_OBS]

def rot(x, y, deg):
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    return (x*c - y*s, x*s + y*c)

def circle_rect_dist(px, py, rad, r):
    x0,y0,x1,y1 = r
    dx = max(x0-px, 0, px-x1)
    dy = max(y0-py, 0, py-y1)
    if dx==0 and dy==0:
        return -min(px-x0, x1-px, py-y0, y1-py) - rad
    return math.hypot(dx,dy) - rad

def box_overlap(a, b, gap=0):
    return not (a[2]+gap <= b[0] or b[2]+gap <= a[0] or a[3]+gap <= b[1] or b[3]+gap <= a[1])

results = []
for deg in [0, 90, 180, 270]:
    for cx10 in range(-380, 381, 5):
        for cy10 in range(-270, 271, 5):
            cx, cy = cx10/10, cy10/10
            # pads check
            ok = True
            pad_pts = []
            for p in pads_all:
                # pad local w,h already axis-aligned before pad rot; footprint rotation deg rotates both center and size
                dx, dy = rot(p['x'], p['y'], deg)
                px, py = cx+dx, cy+dy
                # pad w/h effective
                ang = (p['rot'] + deg) % 180
                hw = p['w']/2 if abs(ang) < 1 else p['h']/2
                hh = p['h']/2 if abs(ang) < 1 else p['w']/2
                if px-hw < BX0+0.6 or px+hw > BX1-0.6 or py-hh < BY0+0.6 or py+hh > BY1-0.6:
                    ok=False; break
                if circle_rect_dist(px,py,max(hw,hh),CUT) < 0.9:
                    # use rect overlap instead of circle for pads
                    pass
                pr = (px-hw, py-hh, px+hw, py+hh)
                if box_overlap(pr, CUT, 1.0) or box_overlap(pr, P1N, 1.0):
                    ok=False; break
                for hx,hy,hr in STAND_HOLES:
                    if box_overlap(pr, (hx-hr,hy-hr,hx+hr,hy+hr), 1.5): ok=False; break
                for ux,uy,ur in U_SLOTS:
                    if box_overlap(pr, (ux-ur,uy-ur,ux+ur,uy+ur), 1.5): ok=False; break
                if not ok: break
                pad_pts.append((px,py))
            if not ok: continue
            # body box
            corners = [rot(x,y,deg) for x,y in [(-9,-12.75),(9,-12.75),(9,12.75),(-9,12.75)]]
            xs=[c[0] for c in corners]; ys=[c[1] for c in corners]
            body = (cx+min(xs), cy+min(ys), cx+max(xs), cy+max(ys))
            # body inside inner shell X_d[-49.5,49.5] -> X_k same, Y_k[-32.5,32.5]
            if body[0] < -49.0 or body[2] > 49.0 or body[1] < -32.4 or body[3] > 32.4:
                continue
            for so in SCR_OBS_K:
                if box_overlap(body, so, 0.2): ok=False; break
            if not ok: continue
            # antenna keepout rect
            kc = [rot(x,y,deg) for x,y in [(-24,-27.75),(24,-27.75),(24,-6.75),(-24,-6.75)]]
            xs=[c[0] for c in kc]; ys=[c[1] for c in kc]
            ko = (cx+min(xs), cy+min(ys), cx+max(xs), cy+max(ys))
            # intersect keepout with board rect -> area
            ix0, iy0 = max(ko[0], BX0), max(ko[1], BY0)
            ix1, iy1 = min(ko[2], BX1), min(ko[3], BY1)
            ko_area_in = max(0, ix1-ix0)*max(0, iy1-iy0)
            results.append((ko_area_in, cx, cy, deg, body, ko))

results.sort()
print('valid ESP32 positions:', len(results))
for r in results[:30]:
    print('ko_in=%.1f cx=%.2f cy=%.2f (Xd=%.2f,Yd=%.2f) deg=%d body_k=[%.2f,%.2f,%.2f,%.2f] ko_k=[%.2f,%.2f,%.2f,%.2f]' % (
        r[0], r[1], r[2], r[1], -r[2], r[3], *r[4], *r[5]))
