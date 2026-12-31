import math, random

# KiCad coords: X_k = X_d, Y_k = -Y_d. Board X[-49,49], Y[-32,32].
BX0, BX1, BY0, BY1 = -49.0, 49.0, -32.0, 32.0
# Battery cutout rect in KiCad (R3 corners): X[-40.5,13.5], Y[-5.5,29.5]
CUT = (-40.5, -5.5, 13.5, 29.5)
# P1 right-edge open notch: X[29.5,49.5], Y[-20.5,1.5] (R2 inner corners)
P1N = (29.5, -20.5, 50.0, 1.5)
# Standoff holes NPTH Ø6 at (37.6,-25.55),(37.6,7.55); left U slots center (-47.1,-25.55),(-47.1,7.55) r3.4
STAND_HOLES = [(37.6, -25.55, 3.0), (37.6, 7.55, 3.0)]
U_SLOTS = [(-47.1, -25.55, 3.4), (-47.1, 7.55, 3.4)]

def rect_dist(px, py, r):
    x0,y0,x1,y1 = r
    dx = max(x0-px, 0, px-x1)
    dy = max(y0-py, 0, py-y1)
    if dx==0 and dy==0:
        return -min(px-x0, x1-px, py-y0, y1-py)
    return math.hypot(dx,dy)

def circle_rect_dist(cx, cy, rad, r):
    # signed distance from circle edge to rect (positive = separated)
    x0,y0,x1,y1 = r
    dx = max(x0-cx, 0, cx-x1)
    dy = max(y0-cy, 0, cy-y1)
    if dx==0 and dy==0:
        return -min(cx-x0, x1-cx, cy-y0, y1-cy) - rad
    return math.hypot(dx,dy) - rad

def rot(x, y, deg):
    r = math.radians(deg)
    c, s = round(math.cos(r)), round(math.sin(r))
    return (x*c - y*s, x*s + y*c)

def pad_rects_for_ec11(ax, ay, deg):
    # local pads: A=1(-2.5,0), C=2(0,0), B=3(2.5,0), D=4(-2.5,-14.5), E=5(2.5,-14.5)
    loc = [('1',-2.5,0),('2',0,0),('3',2.5,0),('4',-2.5,-14.5),('5',2.5,-14.5)]
    out=[]
    for n,x,y in loc:
        dx,dy = rot(x,y,deg)
        out.append((n, ax+dx, ay+dy, 1.0)) # pad radius 1.0 (Ø2.0, drill 1.0)
    for sx,sy in [(-5.5,-7.5),(5.5,-7.5)]:
        dx,dy = rot(sx,sy,deg)
        # slot 2.2 (x) x 3.0 (y), rotated
        w,h = (2.2,3.0) if abs(deg)%180==0 else (3.0,2.2)
        out.append(('slot', ax+dx, ay+dy, (w/2,h/2)))
    return out

def body_box_ec11(ax, ay, deg):
    # local body keepout x[-6.2,6.2], y[-11.8,4.5] -> transform corners to KiCad bbox
    pts = [rot(x,y,deg) for x,y in [(-6.2,-11.8),(6.2,-11.8),(6.2,4.5),(-6.2,4.5)]]
    xs=[p[0] for p in pts]; ys=[p[1] for p in pts]
    return (ax+min(xs), ay+min(ys), ax+max(xs), ay+max(ys))

def box_overlap(a, b, gap=0):
    return not (a[2]+gap <= b[0] or b[2]+gap <= a[0] or a[3]+gap <= b[1] or b[3]+gap <= a[1])

# TF fixed body KiCad box
TF_BODY = (31.3, 11.625, 45.8, 26.375)
TF_PADS = [(31.3, 15.81+1.1*i, 0.8, 0.3) for i in range(9)] # x half 0.8, y half 0.3
# Screen projection in KiCad (no tall parts/shaft inside): X[-49.5,40], Y[-28,10]
SCR_PROJ = (-49.5, -28.0, 40.0, 10.0)

# Window in device coords X[-35.3,31.9], Y[-5.65,23.65] -> KiCad X same, Y[-23.65,5.65]
WIN_K = (-35.3, -23.65, 31.9, 5.65)

cands = []
for deg in [0, 90, 180, 270]:
    for ax10 in range(145, 465, 5):
        for ay10 in range(50, 295, 5):
            ax, ay = ax10/10.0, ay10/10.0
            # device Y_d = -ay
            # knob center must avoid screen proj? knob cap is on front cover Z>18, screen is Z<=15.7! Knob cap CAN overlap screen XY? NO, screen board is Z=11.7..15.7 and front cover is Z=16.5..18 -> knob cap sits on front cover outer Z=18+, doesn't touch screen! Only front cover hole (Ø7.4) must not hit screen board, and knob cap shouldn't cover window glass visually.
            bb = body_box_ec11(ax, ay, deg)
            # 1. body box inside board and outside cutout, P1N, TF_BODY, standoffs, screen standoff keepouts
            if bb[0] < BX0+0.8 or bb[2] > BX1-0.8 or bb[1] < BY0+0.8 or bb[3] > BY1-0.8:
                continue
            if box_overlap(bb, CUT, 1.2) or box_overlap(bb, P1N, 1.2) or box_overlap(bb, TF_BODY, 0.6):
                continue
            # 2. EC11 metal body/shaft must not hit screen board projection (shaft r<=4.5 keepout)
            if box_overlap(bb, SCR_PROJ, 0.5):
                continue
            # 3. pads and slots clearance to board edges, cutout, notch, standoff holes
            ok = True
            for item in pad_rects_for_ec11(ax, ay, deg):
                if item[0] == 'slot':
                    _, cx, cy, (hw,hh) = item
                    rr = (cx-hw, cy-hh, cx+hw, cy+hh)
                    if rr[0] < BX0+1.3 or rr[2] > BX1-1.3 or rr[1] < BY0+1.3 or rr[3] > BY1-1.3:
                        ok=False; break
                    if rect_dist(0,0,(0,0,0,0)): pass
                    # distance from slot box to cutout & notch & standoff holes
                    for obs in (CUT, P1N):
                        if box_overlap(rr, obs, 1.3): ok=False; break
                    if not ok: break
                    for hx,hy,hr in STAND_HOLES:
                        if box_overlap(rr, (hx-hr,hy-hr,hx+hr,hy+hr), 1.3): ok=False; break
                    for ux,uy,ur in U_SLOTS:
                        if box_overlap(rr, (ux-ur,uy-ur,ux+ur,uy+ur), 1.3): ok=False; break
                    # distance to TF SMD pads
                    for tx,ty,thw,thh in TF_PADS:
                        if box_overlap(rr, (tx-thw,ty-thh,tx+thw,ty+thh), 1.3): ok=False; break
                else:
                    _, px, py, pr = item
                    if px-pr < BX0+1.0 or px+pr > BX1-1.0 or py-pr < BY0+1.0 or py+pr > BY1-1.0:
                        ok=False; break
                    # circle vs cutout / notch with 1.2mm gap from pad edge
                    if circle_rect_dist(px,py,pr,CUT) < 1.2 or circle_rect_dist(px,py,pr,P1N) < 1.2:
                        ok=False; break
                    for hx,hy,hr in STAND_HOLES:
                        if math.hypot(px-hx,py-hy) < pr+hr+1.3: ok=False; break
                    for ux,uy,ur in U_SLOTS:
                        if math.hypot(px-ux,py-uy) < pr+ur+1.3: ok=False; break
                    for tx,ty,thw,thh in TF_PADS:
                        if circle_rect_dist(px,py,pr,(tx-thw,ty-thh,tx+thw,ty+thh)) < 1.3: ok=False; break
                if not ok: break
            if not ok: continue
            # 4. knob cap Ø15.5mm on front cover (device coords) clearance to outer edge and window and standoffs
            xd, yd = ax, -ay
            rknob = 7.75
            # check circle inside rounded rect 104x70 R8: sample 72 angles
            for k in range(72):
                a = 2*math.pi*k/72
                px, py = xd + rknob*math.cos(a), yd + rknob*math.sin(a)
                # inside X[-50.5,50.5]? want at least 2.5mm from outer edge -> inside [-49.5,49.5]x[-32.5,32.5] with R6.5
                if abs(px) > 49.5 or abs(py) > 32.5: ok=False; break
                if abs(px)>44.5 and abs(py)>24.5:
                    if math.hypot(abs(px)-44.5, abs(py)-24.5) > 6.5: ok=False; break
            if not ok: continue
            # knob cap must not overlap window (+1.5mm margin)
            if circle_rect_dist(xd, yd, rknob, (-35.3, -5.65, 31.9, 23.65)) < 1.5:
                continue
            # front cover hole (Ø7.4) must not hit screen projection (screen right edge 40, bottom -10)
            if circle_rect_dist(xd, yd, 3.7, (-49.5, -10.0, 40.0, 28.0)) < 0.8:
                continue
            # score: prefer bottom-right region xd high, yd moderate (-26..-15), shorter distance from screen center
            score = xd*1.0 - abs(yd - (-21.0))*1.5
            cands.append((score, xd, yd, deg, bb))

cands.sort(reverse=True)
print('EC11 candidates:', len(cands))
for c in cands[:25]:
    print('score=%.1f Xd=%.1f Yd=%.1f deg=%d body_k=[%.2f,%.2f,%.2f,%.2f]' % (c[0],c[1],c[2],c[3],*c[4]))
