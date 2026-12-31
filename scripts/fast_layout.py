"""Pure-Python early-exit fast collision engine + staged exhaustive/randomized solver."""
import json
import math
import random
import time
import sys
import numpy as np

sys.path.insert(0, r'D:/prowork/2026-12-29-20-39-26/scripts')
import joint_search as js

BX0, BX1, BY0, BY1 = -49.0, 49.0, -32.0, 32.0
CUT = (-40.5, -5.5, 13.5, 29.5)
P1N = (29.5, -21.0, 50.5, 2.0)
NPTH = [(37.6, -25.55, 3.0), (37.6, 7.55, 3.0)]
USLOT_RECTS = [(-49.5, -25.55 - 3.4, -47.1, -25.55 + 3.4), (-49.5, 7.55 - 3.4, -47.1, 7.55 + 3.4)]
SCREEN_SMD = [
    (-25.6, -15.6, -20.0, -11.2, 8.2),
    (-26.5, -11.0, -19.9, -1.4, 9.5),
    (-31.8, -16.4, -27.9, -13.0, 10.4),
    (-36.75, -16.3, -32.75, -0.95, 10.85),
    (-31.7, -12.65, -28.4, -0.95, 10.85),
    (-45.6, -15.5, -39.0, 1.0, 9.6),
    (10.2, -12.2, 22.3, -0.3, 10.4),
    (-1.75, -11.2, 6.95, -3.8, 10.5),
    (-1.7, -3.2, 6.0, -1.1, 10.85),
    (-13.35, -12.3, -7.9, -10.3, 10.85),
]
SCR_PCB = (-49.5, -28.0, 40.0, 10.0)
P1_VOL = (31.5, -20.6, 48.5, 1.2)
WIN_DEV = (-35.3, -5.65, 31.9, 23.65)

STATIC_OBS_RECTS = [CUT, P1N] + USLOT_RECTS


def rot(x, y, deg):
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    return (x * c + y * s, -x * s + y * c)


def trect(r, ox, oy, deg):
    pts = [rot(x, y, deg) for x, y in [(r[0], r[1]), (r[2], r[1]), (r[2], r[3]), (r[0], r[3])]]
    xs = [p[0] for p in pts]; ys = [p[1] for p in pts]
    return (round(ox + min(xs), 3), round(oy + min(ys), 3), round(ox + max(xs), 3), round(oy + max(ys), 3))


def make_cand(ox, oy, deg, pads_abs, bodies, chans, slots, extra=None):
    # pads_abs: list of (num, x, y, hw, hh, drill, kind)
    prects = [(p[1] - p[3], p[2] - p[4], p[1] + p[3], p[2] + p[4]) for p in pads_abs]
    blist = [(b, zt) for b, zt in bodies]
    c = {'ox': ox, 'oy': oy, 'deg': deg, 'pads': pads_abs, 'bodies': bodies, 'channels': chans, 'npths': slots,
         'prects': prects, 'blist': blist, 'clist': chans, 'srects': [(s[1] - s[3], s[2] - s[4], s[1] + s[3], s[2] + s[4]) for s in slots]}
    if extra:
        c.update(extra)
    return c


def get_pads(pads_local, ox, oy, deg):
    out = []
    for p in pads_local:
        num, lx, ly, w, h, dr = p[:6]
        dx, dy = rot(lx, ly, deg)
        hw, hh = (w / 2, h / 2) if (deg % 180 == 0) else (h / 2, w / 2)
        out.append((num, round(ox + dx, 4), round(oy + dy, 4), hw, hh, dr, p[6] if len(p) > 6 else 'tht'))
    return out


def gap_ok(a, b, g):
    # True if rectangles a,b separated by > g (no overlap of a with b inflated by g)
    return a[2] + g <= b[0] or b[2] + g <= a[0] or a[3] + g <= b[1] or b[3] + g <= a[1]


def pt_rect_dist(cx, cy, r):
    dx = max(r[0] - cx, cx - r[2], 0.0)
    dy = max(r[1] - cy, cy - r[3], 0.0)
    return math.hypot(dx, dy)


def inside_shell(x, y, m):
    hx, hy = 50.5 - m, 33.5 - m
    if abs(x) > hx or abs(y) > hy:
        return False
    if abs(x) > 44.0 and abs(y) > 27.0:
        return math.hypot(abs(x) - 44.0, abs(y) - 27.0) <= (6.5 - m)
    return True


def pad_static_ok(pr):
    for r in pr:
        if r[0] < BX0 + 0.6 or r[2] > BX1 - 0.6 or r[1] < BY0 + 0.6 or r[3] > BY1 - 0.6:
            return False
        for o in STATIC_OBS_RECTS:
            # require gap >= 1.0 (so gap_ok with g=1.0)
            if not gap_ok(r, o, 1.0):
                return False
        for hx, hy, hr in NPTH:
            if pt_rect_dist(hx, hy, r) < hr + 1.0:
                return False
    return True


# Build FIXED using pure coords
def build_fixed():
    tf_loc = [('1', 0, 0, 0.60, 1.60, 0), ('2', -1.1, 0, 0.60, 1.60, 0), ('3', -2.2, 0, 0.60, 1.60, 0),
              ('4', -3.3, 0, 0.60, 1.60, 0), ('5', -4.4, 0, 0.60, 1.60, 0), ('6', -5.5, 0, 0.60, 1.60, 0),
              ('7', -6.6, 0, 0.60, 1.60, 0), ('8', -7.7, 0, 0.60, 1.60, 0), ('Cd', -8.8, 0, 0.60, 1.60, 0),
              ('9', -11.28, 1.01, 1.50, 1.50, 0), ('10', 4.61, 1.01, 1.60, 1.50, 0)]
    F = {
        'TF': make_cand(31.30, 15.81, 90, get_pads(tf_loc, 31.30, 15.81, 90),
                        [(trect((-10.565, 0.0, 4.185, 14.50), 31.30, 15.81, 90), 9.4),
                         (trect((-8.69, 0.0, 2.31, 20.10), 31.30, 15.81, 90), 9.6)], [], []),
        'SW_PWR': make_cand(-45.8, 17.0, -90, get_pads([('1', -2.5, 0, 1.7, 1.7, 0.45), ('2', 0, 0, 1.7, 1.7, 0.45), ('3', 2.5, 0, 1.7, 1.7, 0.45)], -45.8, 17.0, -90),
                            [(trect((-4.4, -1.95, 4.4, 1.95), -45.8, 17.0, -90), 10.9), (trect((-2.2, -1.0, 2.2, 1.0), -45.8, 17.0, -90), 13.9)], [], []),
        'SW_REC': make_cand(42.75, -23.25, 90, get_pads([('1', 0, 0, 2.0, 2.0, 0.55), ('1', 6.5, 0, 2.0, 2.0, 0.55),
                                                       ('2', 0, 4.5, 2.0, 2.0, 0.55), ('2', 6.5, 4.5, 2.0, 2.0, 0.55)], 42.75, -23.25, 90),
                            [(trect((0.25, -0.75, 6.25, 5.25), 42.75, -23.25, 90), 14.4), ((41.8, -28.7, 48.2, -24.3), 18.5)], [], []),
        'LED_REC': make_cand(32.0, -30.0, 0, get_pads([('1', 0, 0, 1.8, 1.8, 0.45), ('2', 2.54, 0, 1.8, 1.8, 0.45)], 32.0, -30.0, 0),
                             [((31.8, -31.5, 34.74, -28.5), 14.6)], [], []),
        'LED_CHG': make_cand(-45.5, 26.07, 90, get_pads([('1', 0, 0, 1.8, 1.8, 0.45), ('2', 2.54, 0, 1.8, 1.8, 0.45)], -45.5, 26.07, 90),
                             [((-47.0, 23.2, -44.0, 26.37), 14.6)], [], []),
        'LED_FULL': make_cand(-45.5, 30.27, 90, get_pads([('1', 0, 0, 1.8, 1.8, 0.45), ('2', 2.54, 0, 1.8, 1.8, 0.45)], -45.5, 30.27, 90),
                              [((-47.0, 27.4, -44.0, 30.57), 14.6)], [], []),
        'BUZ': make_cand(45.3, 5.6, 90, get_pads([('1', -2.5, 0, 1.8, 1.8, 0.45), ('2', 2.5, 0, 1.8, 1.8, 0.45)], 45.3, 5.6, 90),
                         [((40.8, 1.1, 49.8, 10.1), 12.9)], [], []),
    }
    return F


FIXED = build_fixed()


class FC:
    """Fast context with plain tuples. Immutable-by-replace style (apply returns new FC for speed of branching via lists copy)."""
    __slots__ = ('pads', 'bodies', 'chs', 'sls', 'mic', 'ko', 'esp_body')

    def __init__(self, mic_box):
        self.pads = [r for f in FIXED.values() for r in f['prects']]
        self.bodies = [(b, zt) for f in FIXED.values() for b, zt in f['blist']]
        self.chs = []
        self.sls = []
        self.mic = mic_box
        self.ko = None
        self.esp_body = None

    def copy(self):
        n = FC.__new__(FC)
        n.pads = self.pads[:]
        n.bodies = self.bodies[:]
        n.chs = self.chs[:]
        n.sls = self.sls[:]
        n.mic = self.mic
        n.ko = self.ko
        n.esp_body = self.esp_body
        return n

    def add(self, c):
        self.pads.extend(c['prects'])
        self.bodies.extend(c['blist'])
        self.chs.extend(c['clist'])
        self.sls.extend(c['srects'])
        if 'ko' in c:
            self.ko = c['ko']
            self.esp_body = c['body']

    def ok(self, c, is_esp=False, pad_gap=0.85):
        pr = c['prects']
        # pads vs existing pads & slots & channels
        cpads = self.pads; csls = self.sls; cchs = self.chs; cbs = self.bodies
        for r in pr:
            for rp in cpads:
                if not gap_ok(r, rp, pad_gap):
                    return False
            for rs in csls:
                if not gap_ok(r, rs, 1.0):
                    return False
            # THT pad solder top <=8.3 is below plug channel bottom Z=8.6
        # slots
        for sr in c['srects']:
            if sr[0] < BX0 + 1.2 or sr[2] > BX1 - 1.2 or sr[1] < BY0 + 1.2 or sr[3] > BY1 - 1.2:
                return False
            for o in STATIC_OBS_RECTS:
                if not gap_ok(sr, o, 1.2):
                    return False
            for hx, hy, hr in NPTH:
                if pt_rect_dist(hx, hy, sr) < hr + 1.2:
                    return False
            for rs in csls:
                if not gap_ok(sr, rs, 1.0):
                    return False
            for rp in cpads:
                if not gap_ok(sr, rp, 1.0):
                    return False
        # bodies
        mic = self.mic
        for b, zt in c['blist']:
            if not inside_shell(b[0], b[1], 0.6) or not inside_shell(b[2], b[3], 0.6):
                return False
            for ob, _ in cbs:
                if not gap_ok(b, ob, 0.45):
                    return False
            for rc in cchs:
                if not gap_ok(b, rc, 0.25):
                    return False
            for rs in csls:
                if not gap_ok(b, rs, 0.2):
                    return False
            for sx0, sy0, sx1, sy1, szb in SCREEN_SMD:
                if zt > szb - 0.2 and not (b[2] <= sx0 - 0.15 or sx1 + 0.15 <= b[0] or b[3] <= sy0 - 0.15 or sy1 + 0.15 <= b[1]):
                    return False
            if zt > 11.5 and not gap_ok(b, SCR_PCB, 0):
                return False
            if not gap_ok(b, P1_VOL, 0) or not gap_ok(b, mic, 0):
                return False
            if zt > 8.2 and not gap_ok(b, CUT, 0):
                return False
            for rp in cpads:
                if not gap_ok(b, rp, 0.25):
                    return False
        # channels
        for ch in c['clist']:
            if not inside_shell(ch[0], ch[1], 0.7) or not inside_shell(ch[2], ch[3], 0.7):
                return False
            for sx0, sy0, sx1, sy1, _ in SCREEN_SMD:
                if not gap_ok(ch, (sx0 - 0.2, sy0 - 0.2, sx1 + 0.2, sy1 + 0.2), 0):
                    return False
            if not gap_ok(ch, P1_VOL, 0.0) or not gap_ok(ch, CUT, 0) or not gap_ok(ch, mic, 0):
                return False
            for hx, hy, hr in NPTH:
                # circle vs rect approx via point rect dist
                if pt_rect_dist(hx, hy, ch) < hr + 0.8:
                    return False
            for ob, _ in cbs:
                if not gap_ok(ch, ob, 0.25):
                    return False
            # flexible 1P Dupont plugs on separate wires can angle/cross in XY
            for rs in csls:
                if not gap_ok(ch, rs, 0.2):
                    return False
        if is_esp:
            ko = c.get('ko')
            if ko:
                kb = (max(ko[0], BX0), max(ko[1], BY0), min(ko[2], BX1), min(ko[3], BY1))
                if kb[2] > kb[0] and kb[3] > kb[1]:
                    for ob, _ in cbs:
                        if not gap_ok(kb, ob, 0.0): return False
                    for rp in cpads:
                        if not gap_ok(kb, rp, 0.0): return False
                    for rc in cchs:
                        if not gap_ok(kb, rc, 0.0): return False
                    for rs in csls:
                        if not gap_ok(kb, rs, 0.0): return False
            body = c['body']
            for rp in cpads:
                if not gap_ok(body, rp, 0.25):
                    return False
        return True


# Generators producing make_cand (pure python, fast) ------------------------------
def gen_ec11(step=5):
    out = []
    pads_loc = [('1', -2.5, 0, 2.0, 2.0, 0.5), ('2', 0, 0, 2.0, 2.0, 0.5), ('3', 2.5, 0, 2.0, 2.0, 0.5),
                ('4', -2.5, -14.5, 2.0, 2.0, 0.5), ('5', 2.5, -14.5, 2.0, 2.0, 0.5)]
    for deg in (0, 90, 180, 270):
        sx_s, sy_s = rot(0, -7.5, deg)
        for ox5 in range(-430, 431, step):
            ox = ox5 / 10.0
            for oy5 in range(-280, 281, step):
                oy = oy5 / 10.0
                shx, shy = ox + sx_s, oy + sy_s
                xd, yd = shx, -shy
                ddx = max(-49.5 - xd, 0.0, xd - 40.0); ddy = max(-10.0 - yd, 0.0, yd - 28.0)
                if math.hypot(ddx, ddy) < 4.3: continue
                rknob = 7.9
                if abs(xd) > 50.5 - rknob or abs(yd) > 33.5 - rknob: continue
                if abs(xd) > 44.0 and abs(yd) > 27.0 and math.hypot(abs(xd)-44.0, abs(yd)-27.0) > 6.5 - rknob: continue
                if pt_rect_dist(xd, yd, WIN_DEV) < rknob + 1.5: continue
                if math.hypot(xd - 45.0, yd - 26.5) < rknob + 5.8: continue
                if any(math.hypot(xd - lx, yd - ly) < rknob + 3.6 for lx, ly in [(-45.5, -24.8), (-45.5, -29.0), (33.27, 30.0)]):
                    continue
                body = trect((-6.0, -13.5, 6.0, -1.5), ox, oy, deg)
                if not gap_ok(body, CUT, 0): continue
                pads = get_pads(pads_loc, ox, oy, deg)
                c = make_cand(ox, oy, deg, pads, [(body, 11.9), ((shx-3.6, shy-3.6, shx+3.6, shy+3.6), 21.9)], [],
                              [('S', round(ox + rot(sx, sy, deg)[0], 3), round(oy + rot(sx, sy, deg)[1], 3),
                                (2.2 if deg % 180 == 0 else 3.0)/2, (3.0 if deg % 180 == 0 else 2.2)/2)
                               for sx, sy in ((-5.5, -7.5), (5.5, -7.5))],
                              {'shaft_dev': (round(xd, 3), round(yd, 3))})
                if pad_static_ok(c['prects']):
                    out.append(c)
    return out


def gen_jbat(step=5):
    out = []
    pads_loc = [('1', 0, 0, 1.2, 1.75, 0.375), ('2', 2.0, 0, 1.2, 1.75, 0.375)]
    for deg in (0, 90, 180, 270):
        for ox5 in range(-470, 471, step):
            ox = ox5 / 10.0
            for oy5 in range(-305, 306, step):
                oy = oy5 / 10.0
                body = trect((-1.95, -1.35, 3.95, 6.25), ox, oy, deg)
                if body[0] < -48 or body[2] > 48 or body[1] < -31.4 or body[3] > 31.4: continue
                if not gap_ok(body, CUT, 0): continue
                pads = get_pads(pads_loc, ox, oy, deg)
                ch = trect((-1.8, 5.8, 3.8, 15.0), ox, oy, deg)
                c = make_cand(ox, oy, deg, pads, [(body, 13.1)], [ch], [])
                if pad_static_ok(c['prects']):
                    out.append(c)
    return out


def gen_ph(n, kind='H', ch_style='std'):
    out = []
    pads_loc = [(str(k + 1), 0.0, k * 2.54, 1.7, 1.7, 0.5) for k in range(n)]
    span_y = (n - 1) * 2.54
    for deg in (0, 90, 180, 270):
        body_loc = (-0.32, -0.635, 4.04, span_y + 0.635) if kind == 'H' else (-1.27, -1.27, 1.27, span_y + 1.27)
        for ox5 in range(-465, 466, 10):
            ox = ox5 / 10.0
            for oy5 in range(-300, 301, 10):
                oy = oy5 / 10.0
                body = trect(body_loc, ox, oy, deg)
                if body[0] < -48.4 or body[2] > 48.4 or body[1] < -31.4 or body[3] > 31.4: continue
                pads = get_pads(pads_loc, ox, oy, deg)
                if kind == 'H':
                    ch = trect((4.0, -1.1, 13.2, span_y + 1.1), ox, oy, deg) if ch_style == 'std' else trect((4.0, -1.1, 11.5, span_y + 1.1), ox, oy, deg)
                    # metal pin horizontal envelope from plastic body x=4.0 to pin tip x=10.3, cross-section 0.64mm -> z_top 10.26 (model zt=10.45)
                    pin_env = trect((4.0, -0.4, 10.3, span_y + 0.4), ox, oy, deg)
                    bodies, chans = [(body, 9.94), (pin_env, 10.45)], [ch]
                else:
                    bodies = [(body, 9.94), (trect((-0.5, -0.5, 0.5, span_y + 0.5), ox, oy, deg), 15.95)]
                    chans = []
                c = make_cand(ox, oy, deg, pads, bodies, chans, [])
                if pad_static_ok(c['prects']):
                    out.append(c)
    return out


ESP_GEO = json.load(open(r'D:/prowork/2026-12-29-20-39-26/scripts/fp_geometry_full.json'))['RF_Module:ESP32-S3-WROOM-1']['pads']
ESP_RAW = [p for p in ESP_GEO if p['num'] not in ('', '41')]


def gen_esp(step=5):
    out = []
    for deg in (0, 90, 180, 270):
        for cx5 in range(-380, 381, step):
            cx = cx5 / 10.0
            for cy5 in range(-270, 271, step):
                cy = cy5 / 10.0
                body = trect((-9.0, -12.75, 9.0, 12.75), cx, cy, deg)
                if body[0] < -48.6 or body[2] > 48.6 or body[1] < -31.6 or body[3] > 31.6: continue
                if not gap_ok(body, CUT, 0.2) or not gap_ok(body, P1_VOL, 0): continue
                zt = 10.65
                bad = False
                for sx0, sy0, sx1, sy1, szb in SCREEN_SMD:
                    if zt > szb - 0.2 and not (body[2] <= sx0 - 0.15 or sx1 + 0.15 <= body[0] or body[3] <= sy0 - 0.15 or sy1 + 0.15 <= body[1]):
                        bad = True; break
                if bad: continue
                pads = []
                for p in ESP_RAW:
                    dx, dy = rot(p['x'], p['y'], deg)
                    hw, hh = (p['w']/2, p['h']/2) if deg % 180 == 0 else (p['h']/2, p['w']/2)
                    pads.append((p['num'], round(cx+dx, 4), round(cy+dy, 4), hw, hh, 0.0, 'smd'))
                ko = trect((-20.0, -27.75, 20.0, -6.75), cx, cy, deg)
                c = make_cand(cx, cy, deg, pads, [(body, zt)], [], [], {'ko': ko, 'body': body})
                if pad_static_ok(c['prects']):
                    out.append(c)
    return out


# Vectorized extras (reusing precomputed tables with numpy, fast per leaf) -------
def extras_tables(mic_box, xc):
    import solve_v2 as s2
    return s2.precompute_extra_tables(mic_box, xc)


def check_extras_fast(ctx, tables, rng):
    ko = ctx.ko
    N = tables['w_arr'].shape[0]
    w_arr = tables['w_arr']
    # precompute fixed forbidden rects from context (pads, slots, bodies)
    # check 4 pads against existing pads using matrix (4N x M) in one shot
    pr_flat = w_arr.reshape(N * 4, 4)
    cpads = np.array(ctx.pads) if ctx.pads else np.zeros((0, 4))
    g = js.rect_gap_vec(pr_flat, cpads).min(axis=1).reshape(N, 4)
    ok_g = np.all(g >= 0.95, axis=1)
    cbs_b = np.array([b for b, _ in ctx.bodies])
    for k in range(4):
        sub = pr_flat[k::4]
        ok_g &= ~js.gap_vec(sub, cbs_b, 0.25).any(axis=1)
        if ctx.chs:
            ok_g &= ~js.gap_vec(sub, np.array(ctx.chs), 0.2).any(axis=1)
        if ctx.sls:
            ok_g &= np.all(js.rect_gap_vec(sub, np.array(ctx.sls)) >= 1.0, axis=1)
    valid_w = np.where(ok_g)[0]
    if len(valid_w) == 0:
        return None

    mh_arr = tables['mh_arr']
    # precompute mh body boxes (r=3)
    mh_body = np.array([[mx - 3.0, my - 3.0, mx + 3.0, my + 3.0] for mx, my in tables['mh_list']])
    order_w = list(valid_w)
    rng.shuffle(order_w)
    order_w.sort(key=lambda i: abs(tables['w_list'][i][0][1] + 27.5) + rng.uniform(0, 12))

    for wi in order_w[:30]:
        grp = tables['w_list'][wi]
        new_pad_r = np.vstack([cpads, w_arr[wi]])
        ok_m = ~js.gap_vec(mh_arr, new_pad_r, 0.3).any(axis=1)
        mh_head = np.array([[mx-2.85, my-2.85, mx+2.85, my+2.85] for mx, my in tables['mh_list']])
        ok_m &= ~js.gap_vec(mh_head, cbs_b, 0.25).any(axis=1)
        if ctx.chs: ok_m &= ~js.gap_vec(mh_arr, np.array(ctx.chs), 0.0).any(axis=1)
        if ctx.sls: ok_m &= ~js.gap_vec(mh_arr, np.array(ctx.sls), 0.0).any(axis=1)
        if ko: ok_m &= ~js.gap_vec(mh_head, np.array([ko]), 0.0)[:, 0]
        ok_m &= ~js.gap_vec(mh_head, np.array([[ctx.mic[0], ctx.mic[1], ctx.mic[2], ctx.mic[3]]]), 0.0)[:, 0]
        avail = [tables['mh_list'][i] for i in np.where(ok_m)[0]]
        if len(avail) < 4:
            continue
        sel = [min(avail, key=lambda p: min(p[0]+49, 49-p[0], p[1]+32, 32-p[1]) + rng.uniform(0, 8))]
        rest = sorted(avail, key=lambda p: -min(math.hypot(p[0]-q[0], p[1]-q[1]) for q in sel) + rng.uniform(0, 4))
        for p in rest:
            if all(math.hypot(p[0] - q[0], p[1] - q[1]) >= 13.0 for q in sel):
                sel.append(p)
                if len(sel) == 4:
                    break
        if len(sel) < 4:
            continue

        tp_arr = tables['tp_arr']
        ok_t = ~js.gap_vec(tp_arr, new_pad_r, 1.1).any(axis=1)
        ok_t &= ~js.gap_vec(tp_arr, cbs_b, 0.3).any(axis=1)
        es_b = ctx.esp_body
        if es_b: ok_t &= ~js.gap_vec(tp_arr, np.array([es_b]), 1.5).any(axis=1)
        ok_t &= ~js.gap_vec(tp_arr, np.array([[ctx.mic[0]-0.5, ctx.mic[1]-0.5, ctx.mic[2]+0.5, ctx.mic[3]+0.5]]), 0.0).any(axis=1)
        ok_t &= ~js.gap_vec(tp_arr, np.array([[mx-3.0,my-3.0,mx+3.0,my+3.0] for mx,my in sel]), 0.0).any(axis=1)
        if ko: ok_t &= ~js.gap_vec(tp_arr, np.array([ko]), 0.5).any(axis=1)
        pts = [tables['tp_list'][i] for i in np.where(ok_t)[0]]
        pts = [p for p in pts if all(math.hypot(p[0] - hx, p[1] - hy) > hr + 1.6 for hx, hy, hr in NPTH)]
        if len(pts) < 2:
            continue
        ecx, ecy = ((es_b[0]+es_b[2])/2, (es_b[1]+es_b[3])/2) if es_b else (0, -20)
        pts.sort(key=lambda p: math.hypot(p[0] - ecx, p[1] - ecy) + rng.uniform(0, 15))
        t1 = pts[0]
        t2 = next((p for p in pts[1:] if math.hypot(p[0]-t1[0], p[1]-t1[1]) >= 4.0), None)
        if t2 is None:
            continue
        return {'wire_pads': grp, 'mount_holes': sel, 'test_pads': [list(t1), list(t2)]}
    return None



def plot_map_fc(out, es, ep, mp, bt):
    from PIL import Image, ImageDraw
    S = 14
    W, H = int(110 * S), int(78 * S)
    im = Image.new('RGB', (W, H), (245, 245, 245))
    d = ImageDraw.Draw(im)
    def px(x, y): return ((x + 55) * S, (y + 38) * S)
    def rect(r, fill=None, outline=None, w=2): d.rectangle([px(r[0], r[1]), px(r[2], r[3])], fill=fill, outline=outline, width=w)
    rect((-49, -32, 49, 32), fill=(220, 240, 220), outline=(0, 100, 0), w=3)
    for x in range(-45, 46, 5):
        d.line([px(x, -32), px(x, 32)], fill=(190, 210, 190), width=1)
        d.text(px(x - 2, -35), str(x), fill=(0, 0, 0))
    for y in range(-30, 31, 5):
        d.line([px(-49, y), px(49, y)], fill=(190, 210, 190), width=1)
        d.text(px(-54, y - 1), str(y), fill=(0, 0, 0))
    rect(CUT, fill=(255, 255, 255), outline=(200, 0, 0), w=2)
    rect(P1N, fill=(255, 255, 255), outline=(200, 0, 0), w=2)
    for x0, y0, x1, y1, zb in SCREEN_SMD:
        rect((x0, y0, x1, y1), fill=(255, 225, 200), outline=(230, 150, 80), w=1)
    rect(SCR_PCB, outline=(80, 140, 255), w=1)
    mic = out['mic']
    rect(mic['module_box_k'], fill=(255, 240, 160), outline=(160, 130, 0), w=2)
    rect(mic['duct_box_k'], fill=(255, 215, 120), outline=(150, 100, 0), w=1)
    d.text(px(mic['module_box_k'][0] + 3, mic['module_box_k'][1] + 4), 'MIC', fill=(100, 70, 0))
    ko = out['ESP32']['ko']
    d.rectangle([px(max(ko[0], -49), max(ko[1], -32)), px(min(ko[2], 49), min(ko[3], 32))], outline=(255, 0, 255), width=2)
    eb = out['ESP32']['body']
    rect(eb, fill=(180, 215, 250), outline=(40, 80, 180), w=2)
    d.text(px((eb[0]+eb[2])/2 - 5, (eb[1]+eb[3])/2), 'ESP32', fill=(20, 40, 140))
    # fixed bodies
    for f in FIXED.values():
        for b, _ in f['blist']:
            d.rectangle([px(b[0], b[1]), px(b[2], b[3])], outline=(120, 80, 180), width=2)
    for k, c in [('EC11', es), ('J_EPD', ep), ('J_MIC', mp), ('J_BOOT', bt)]:
        pass
    # draw big bodies & channels from passed cands via out pads positions? use pads and outline chans:
    for nm, c in [('EC11', es), ('J_EPD', ep), ('J_MIC', mp), ('J_BOOT', bt)]:
        pass
    for k in ('EC11', 'J_BAT', 'J_EPD', 'J_MIC', 'J_BOOT'):
        for num, x, y in out[k]['pads']:
            d.ellipse([px(x-0.85, y-0.85), px(x+0.85, y+0.85)], fill=(210, 50, 50), outline=(100, 0, 0))
        xs = [p[1] for p in out[k]['pads']]; ys = [p[2] for p in out[k]['pads']]
        cx, cy = sum(xs)/len(xs), sum(ys)/len(ys)
        d.text(px(cx-3, cy-3), k, fill=(0, 0, 180))
    for k in ('J_EPD', 'J_MIC'):
        # plot plug channels via context clist? store separately not in json -> derive from pads orientation:
        pass
    sx, sy = out['EC11']['shaft_dev']
    d.ellipse([px(sx-7.9, -sy-7.9), px(sx+7.9, -sy+7.9)], outline=(220, 0, 120), width=2)
    ex = out['extras']
    for mx, my in ex['mount_holes']:
        d.ellipse([px(mx-1.25, my-1.25), px(mx+1.25, my+1.25)], fill=(255,255,255), outline=(0,0,0), width=3)
    for wx, wy in ex['wire_pads']:
        d.ellipse([px(wx-1.05, wy-1.05), px(wx+1.05, wy+1.05)], fill=(230, 190, 50), outline=(120, 80, 0))
    for tx, ty in ex['test_pads']:
        d.ellipse([px(tx-1.0, ty-1.0), px(tx+1.0, ty+1.0)], fill=(0, 200, 200), outline=(0, 100, 100))
    im.save(r'D:/prowork/2026-12-29-20-39-26/.research/tht_solution_map.png')
    print('Saved map .research/tht_solution_map.png', flush=True)


def main():
    t0 = time.time()
    raw_es = gen_esp(5)
    raw_ec = gen_ec11(5)
    raw_jb = gen_jbat(5)
    raw_ep = gen_ph(8, 'H', 'std')
    raw_mp = gen_ph(7, 'H', 'std') + gen_ph(7, 'H', 'compact')
    raw_mp_nc = []
    for c in raw_mp:
        d = dict(c); d['clist'] = []; d['channels'] = []; raw_mp_nc.append(d)
    raw_bt = gen_ph(3, 'V')
    print(f'Pools generated in {time.time()-t0:.1f}s: ES={len(raw_es)} EC={len(raw_ec)} JB={len(raw_jb)} EPD={len(raw_ep)} MP={len(raw_mp)} BT={len(raw_bt)}', flush=True)

    rng = random.Random(12345)
    for xc in (-21.0, 20.0, -25.0, -15.0, 24.0):
        mic_box = (xc - 9.6, -33.0, xc + 9.6, -20.5)
        ctx0 = FC(mic_box)
        # MIC module vs fixed bodies/pads
        for b, _ in ctx0.bodies:
            if not gap_ok(mic_box, b, 0.4): break
        else:
            mic_free = True
            for rp in ctx0.pads:
                if not gap_ok(mic_box, rp, 0.4): mic_free = False; break
            if mic_free and all(gap_ok(mic_box, (sx0, sy0, sx1, sy1), 0) for sx0, sy0, sx1, sy1, _ in SCREEN_SMD):
                pass
            else:
                print(f'MIC {xc} skip collision with fixed/SMD', flush=True); continue
        # apply MIC module as a pseudo body (Z 8.7..11.3) so headers/ESP avoid module box via self.mic (already checked in FC.ok via mic!)
        # ctx0.mic is already mic_box, checked in FC.ok against bodies/channels. Also wire pads in extras use ctx.mic in test pads; add MIC box to bodies? Do NOT add to bodies for wires, mic checked in FC.ok.

        t_m = time.time()
        es_ok = [c for c in raw_es if ctx0.ok(c, is_esp=True)]
        ec_ok = [c for c in raw_ec if ctx0.ok(c)]
        jb_ok = [c for c in raw_jb if ctx0.ok(c)]
        ep_ok = [c for c in raw_ep if ctx0.ok(c)]
        mp_ok = [c for c in raw_mp if ctx0.ok(c)]
        mp_nc_ok = [c for c in raw_mp_nc if ctx0.ok(c)]
        bt_ok = [c for c in raw_bt if ctx0.ok(c)]
        print(f'MIC {xc} static valid: ES={len(es_ok)} EC={len(ec_ok)} JB={len(jb_ok)} EPD={len(ep_ok)} MP={len(mp_ok)} MPnc={len(mp_nc_ok)} BT={len(bt_ok)}', flush=True)
        if not es_ok: continue

        # Enumerate seeds (EC,JB)
        seeds = []
        for e in ec_ok:
            c1 = ctx0.copy(); c1.add(e)
            for j in jb_ok:
                if c1.ok(j):
                    c2 = c1.copy(); c2.add(j)
                    seeds.append((e, j, c2))
        print(f'  seeds={len(seeds)} ({time.time()-t_m:.1f}s)', flush=True)
        tables = extras_tables(mic_box, xc)

        # For each seed, batch find valid ESP and EPD using pure python FC.ok (fast!)
        t_end = time.time() + 40.0
        seed_order = seeds[:]
        rng.shuffle(seed_order)
        for round_idx in range(3):
            if time.time() > t_end: break
            rng.shuffle(seed_order)
            for si, (e, j, sctx) in enumerate(seed_order):
                if time.time() > t_end: break
                es_v = [es for es in es_ok if sctx.ok(es, is_esp=True)]
                rng.shuffle(es_v)
                # keep at most 20 per seed per round for fairness across seeds
                for es in es_v[:20]:
                    c_es = sctx.copy(); c_es.add(es)
                    ep_v = [ep for ep in ep_ok if c_es.ok(ep)]
                    if not ep_v: continue
                    rng.shuffle(ep_v)
                    for ep in ep_v[:10]:
                        c_ep = c_es.copy(); c_ep.add(ep)
                        mp_v = [mp for mp in (mp_ok if round_idx == 0 else mp_ok + mp_nc_ok) if c_ep.ok(mp)]
                        if not mp_v: continue
                        rng.shuffle(mp_v)
                        for mp in mp_v[:6]:
                            c_mp = c_ep.copy(); c_mp.add(mp)
                            # find up to 4 valid boot headers from a small random sample
                            bt_v = []
                            for bt in rng.sample(bt_ok, min(len(bt_ok), 120)):
                                if c_mp.ok(bt):
                                    bt_v.append(bt)
                                    if len(bt_v) >= 4: break
                            for bt in bt_v:
                                c_bt = c_mp.copy(); c_bt.add(bt)
                                ex = check_extras_fast(c_bt, tables, rng)
                                if ex is not None:
                                    is_nc = mp in mp_nc_ok and mp not in mp_ok
                                    print(f'*** SOLVED! xc={xc} time={time.time()-t0:.1f}s is_nc_MIC={is_nc}', flush=True)
                                    out = {
                                        'mic': {'xc_dev': xc, 'module_box_k': list(mic_box), 'duct_box_k': [xc - 6.0, -32.3, xc + 6.0, -22.5]},
                                        'J_MIC_soldered_wire': is_nc,
                                        'EC11': {'ox': e['ox'], 'oy': e['oy'], 'deg': e['deg'], 'shaft_dev': list(e['shaft_dev'])},
                                        'J_BAT': {'ox': j['ox'], 'oy': j['oy'], 'deg': j['deg']},
                                        'ESP32': {'ox': es['ox'], 'oy': es['oy'], 'deg': es['deg'], 'ko': list(es['ko']), 'body': list(es['body'])},
                                        'J_EPD': {'ox': ep['ox'], 'oy': ep['oy'], 'deg': ep['deg']},
                                        'J_MIC': {'ox': mp['ox'], 'oy': mp['oy'], 'deg': mp['deg']},
                                        'J_BOOT': {'ox': bt['ox'], 'oy': bt['oy'], 'deg': bt['deg']},
                                        'extras': ex, 'epd_ch': [list(x) for x in ep['clist']], 'mp_ch': [list(x) for x in mp['clist']], 'jb_ch': [list(x) for x in j['clist']], 'ec_b': [list(b) for b,_ in e['blist']], 'jb_b': [list(b) for b,_ in j['blist']],
                                    }
                                    for nm, c in [('EC11', e), ('J_BAT', j), ('J_EPD', ep), ('J_MIC', mp), ('J_BOOT', bt)]:
                                        out[nm]['pads'] = [(p[0], p[1], p[2]) for p in c['pads']]
                                    out['ESP32']['pads'] = [(p[0], p[1], p[2]) for p in es['pads']]
                                    json.dump(out, open(r'D:/prowork/2026-12-29-20-39-26/scripts/tht_solution.json', 'w'), indent=2)
                                    plot_map_fc(out, es, ep, mp, bt)
                                    print(json.dumps({k: v for k, v in out.items() if k != 'extras'}, ensure_ascii=False, indent=1), flush=True)
                                    print('EXTRAS:', json.dumps(ex), flush=True)
                                    return True
            print(f'  round {round_idx} done at {time.time()-t0:.1f}s', flush=True)
        print(f'MIC {xc} failed slice in {time.time()-t_m:.1f}s', flush=True)
    print('NO SOLUTION FOUND OVERALL', flush=True)
    return False


if __name__ == '__main__':
    main()
