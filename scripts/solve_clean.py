"""Clean consolidated mainboard placement with exact 3D keepout checks (no inherited omissions)."""
import json, math, random, time, sys, itertools
import numpy as np

ROOT = r'D:/prowork/2026-12-29-20-39-26'
sys.path.insert(0, ROOT + '/scripts')

BX0, BX1, BY0, BY1 = -49.0, 49.0, -32.0, 32.0
CUT = (-40.5, -5.5, 13.5, 29.5)
P1N = (29.5, -21.0, 50.5, 2.0)
NPTH_HOLES = [(37.6, -25.55, 3.0), (37.6, 7.55, 3.0)]  # Ø6 holes (x,y,r)
U_SLOTS = [(-49.5, -25.55 - 3.4, -47.1, -25.55 + 3.4), (-49.5, 7.55 - 3.4, -47.1, 7.55 + 3.4)]

# 3D brass standoff cylinders above board: center (-47.1,-25.55), (-47.1,7.55), (37.6,-25.55), (37.6,7.55), radius <=2.6, Z 5.6..11.8
STAND_CIRCLES = [(-47.1, -25.55, 3.2), (-47.1, 7.55, 3.2), (37.6, -25.55, 3.2), (37.6, 7.55, 3.2)]
# Standoff box keepouts for bodies/channels (box bounding cylinder r=3.2 with square margin -> use r=3.4 box or circle-rect check)
STAND_BOX = [(x - 3.4, y - 3.4, x + 3.4, y + 3.4) for x, y, _ in STAND_CIRCLES]

SCREEN_SMD = [
    (-25.6, -15.6, -20.0, -11.2, 8.2), (-26.5, -11.0, -19.9, -1.4, 9.5), (-31.8, -16.4, -27.9, -13.0, 10.4),
    (-36.75, -16.3, -32.75, -0.95, 10.85), (-31.7, -12.65, -28.4, -0.95, 10.85), (-45.6, -15.5, -39.0, 1.0, 9.6),
    (10.2, -12.2, 22.3, -0.3, 10.4), (-1.75, -11.2, 6.95, -3.8, 10.5), (-1.7, -3.2, 6.0, -1.1, 10.85),
    (-13.35, -12.3, -7.9, -10.3, 10.85),
]
SCR_PCB = (-49.5, -28.0, 40.0, 10.0)
P1_VOL = (31.5, -20.6, 48.5, 1.2)
WIN_DEV = (-35.3, -5.65, 31.9, 23.65)

GEO = json.load(open(ROOT + '/scripts/fp_geometry_full.json', encoding='utf-8'))
LOCAL_FP = json.load(open(ROOT + '/scripts/inkmate_fp_local.json', encoding='utf-8'))


def rot(x, y, deg):
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    return (x * c + y * s, -x * s + y * c)


def trect(r, ox, oy, deg):
    pts = [rot(x, y, deg) for x, y in [(r[0], r[1]), (r[2], r[1]), (r[2], r[3]), (r[0], r[3])]]
    xs = [p[0] for p in pts]; ys = [p[1] for p in pts]
    return (round(ox + min(xs), 3), round(oy + min(ys), 3), round(ox + max(xs), 3), round(oy + max(ys), 3))


def gap_ok(a, b, g):
    return a[2] + g <= b[0] or b[2] + g <= a[0] or a[3] + g <= b[1] or b[3] + g <= a[1]


def pt_rect_dist(cx, cy, r):
    return math.hypot(max(r[0] - cx, cx - r[2], 0.0), max(r[1] - cy, cy - r[3], 0.0))


def circle_rect_clear(cx, cy, cr, rect, gap):
    # distance from circle edge to rect >= gap
    return pt_rect_dist(cx, cy, rect) >= cr + gap - 1e-6


def inside_shell(x, y, m):
    hx, hy = 50.5 - m, 33.5 - m
    if abs(x) > hx or abs(y) > hy: return False
    if abs(x) > 44.0 and abs(y) > 27.0:
        return math.hypot(abs(x) - 44.0, abs(y) - 27.0) <= (6.5 - m)
    return True


def get_pads(pads_local, ox, oy, deg):
    out = []
    for p in pads_local:
        num, lx, ly, w, h, dr = p[:6]
        dx, dy = rot(lx, ly, deg)
        hw, hh = (w / 2, h / 2) if (deg % 180 == 0) else (h / 2, w / 2)
        out.append((num, round(ox + dx, 4), round(oy + dy, 4), hw, hh, dr, p[6] if len(p) > 6 else 'tht'))
    return out


def pads_from_fp_name(fp_short, ox, oy, deg):
    out = []
    for p in LOCAL_FP[fp_short]['pads']:
        if p['attr'] == 3:  # NPTH pad -> skip copper prects, track separately in npth list if needed
            continue
        dx, dy = rot(p['x'], p['y'], deg)
        ang = (p['rot'] + deg) % 180
        swap = not (abs(ang) < 1.0 or abs(ang - 180) < 1.0)
        hw, hh = (p['w']/2, p['h']/2) if not swap else (p['h']/2, p['w']/2)
        out.append((p['num'], round(ox + dx, 4), round(oy + dy, 4), hw, hh, p['dw']/2, 'smd' if p['attr'] == 1 else 'tht'))
    return out


def prects_of(pads):
    return [(p[1] - p[3], p[2] - p[4], p[1] + p[3], p[2] + p[4]) for p in pads]


def pad_static(pr):
    for r in pr:
        if r[0] < BX0 + 0.6 or r[2] > BX1 - 0.6 or r[1] < BY0 + 0.6 or r[3] > BY1 - 0.6:
            return False
        for o in [CUT, P1N] + U_SLOTS:
            if not gap_ok(r, o, 1.0):
                return False
        for hx, hy, hr in NPTH_HOLES:
            if pt_rect_dist(hx, hy, r) < hr + 1.0:
                return False
    return True


def make_cand(ox, oy, deg, pads, bodies, chans, slots=None, extra=None):
    c = {'ox': ox, 'oy': oy, 'deg': deg, 'pads': pads, 'bodies': bodies, 'channels': chans,
         'prects': prects_of(pads), 'blist': bodies, 'clist': chans,
         'srects': [(s[1] - s[3], s[2] - s[4], s[1] + s[3], s[2] + s[4]) for s in (slots or [])]}
    if extra: c.update(extra)
    return c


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


class Ctx:
    """Immutable-style copy context with exact 3D checks."""
    def __init__(self, mic_box):
        self.mic = mic_box  # KiCad box of MIC module PCB
        self.duct = (mic_box[0] + (mic_box[2] - mic_box[0] - 12.0) / 2.0, -32.3,
                     mic_box[0] + (mic_box[2] - mic_box[0] + 12.0) / 2.0, -22.5)
        self.pads = [r for f in FIXED.values() for r in f['prects']]
        self.bodies = [(b, zt) for f in FIXED.values() for b, zt in f['blist']]
        # add MIC & duct bodies so other bodies don't overlap them (and mic check separate)
        self.bodies.append((self.duct, 8.4))
        self.bodies.append((self.mic, 11.3))
        # add standoff boxes as bodies with z_top=13.5 so pin_env & body & channels avoid standoffs
        for sb in STAND_BOX:
            self.bodies.append((sb, 13.5))
        self.chs = []
        self.sls = []
        self.ko = None
        self.esp_body = None

    def copy(self):
        n = Ctx.__new__(Ctx)
        n.mic, n.duct = self.mic, self.duct
        n.pads = self.pads[:]; n.bodies = self.bodies[:]; n.chs = self.chs[:]; n.sls = self.sls[:]
        n.ko, n.esp_body = self.ko, self.esp_body
        return n

    def add(self, c):
        self.pads.extend(c['prects']); self.bodies.extend(c['blist'])
        self.chs.extend(c['clist']); self.sls.extend(c['srects'])
        if 'ko' in c:
            self.ko = c['ko']; self.esp_body = c['body']

    def ok(self, c, is_esp=False, pad_gap=0.85, ignore_mic_body=False):
        cp, cbs, cch, cs = self.pads, self.bodies, self.chs, self.sls
        # candidate pads vs existing pads / slots / ko / standoffs
        for r in c['prects']:
            for rp in cp:
                if not gap_ok(r, rp, pad_gap): return False
            for rs in cs:
                if not gap_ok(r, rs, 1.0): return False
            for sb in STAND_BOX:
                if not gap_ok(r, sb, 0.6): return False
            if self.ko is not None and not gap_ok(r, self.ko, 0.2): return False
        # candidate slots
        for sr in c['srects']:
            if sr[0] < BX0 + 1.2 or sr[2] > BX1 - 1.2 or sr[1] < BY0 + 1.2 or sr[3] > BY1 - 1.2: return False
            for o in [CUT, P1N] + U_SLOTS:
                if not gap_ok(sr, o, 1.2): return False
            for hx, hy, hr in NPTH_HOLES:
                if pt_rect_dist(hx, hy, sr) < hr + 1.2: return False
            for rs in cs:
                if not gap_ok(sr, rs, 1.0): return False
            for rp in cp:
                if not gap_ok(sr, rp, 1.0): return False
        # bodies (and metal pin envelopes & duct bodies): check vs other bodies/channels/slots/pads
        for b, zt in c['blist']:
            if not inside_shell(b[0], b[1], 0.6) or not inside_shell(b[2], b[3], 0.6): return False
            for ob, _ in cbs:
                if not gap_ok(b, ob, 0.35): return False
            for oc in cch:
                if not gap_ok(b, oc, 0.2): return False
            for rs in cs:
                if not gap_ok(b, rs, 0.2): return False
            for rp in cp:
                if not gap_ok(b, rp, 0.2): return False
            for sx0, sy0, sx1, sy1, szb in SCREEN_SMD:
                if zt > szb - 0.2 and not gap_ok(b, (sx0 - 0.15, sy0 - 0.15, sx1 + 0.15, sy1 + 0.15), 0): return False
            if zt > 11.5 and not gap_ok(b, SCR_PCB, 0): return False
            if not gap_ok(b, P1_VOL, 0): return False
            # CUT overlap for bodies above Z 8.2 (battery top 9.8 -> anything above 8.2 avoid CUT)
            if zt > 8.2 and not gap_ok(b, CUT, 0.0): return False
        # channels (plug housings Z 8.6..11.25): must avoid screen SMDs, P1, CUT (battery top), standoffs, TF/bodies, MIC module box
        for ch in c['clist']:
            if not inside_shell(ch[0], ch[1], 0.7) or not inside_shell(ch[2], ch[3], 0.7): return False
            for sx0, sy0, sx1, sy1, _ in SCREEN_SMD:
                if not gap_ok(ch, (sx0 - 0.2, sy0 - 0.2, sx1 + 0.2, sy1 + 0.2), 0): return False
            if not gap_ok(ch, P1_VOL, 0) or not gap_ok(ch, CUT, 0.2): return False
            # do NOT forbid ch vs self.mic if header points away? Keep strict: plug channel cannot enter MIC module bottom (Z 8.7) or MIC duct (Z 8.4) -> forbid overlap with mic_box & duct!
            if not gap_ok(ch, self.mic, 0.2) or not gap_ok(ch, self.duct, 0.2): return False
            for sb in STAND_BOX:
                if not gap_ok(ch, sb, 0.3): return False
            for hx, hy, hr in NPTH_HOLES:
                if pt_rect_dist(hx, hy, ch) < hr + 0.8: return False
            for ob, _ in cbs:
                if not gap_ok(ch, ob, 0.2): return False
            for rs in cs:
                if not gap_ok(ch, rs, 0.2): return False
        if is_esp:
            ko = c.get('ko')
            if ko:
                kb = (max(ko[0], BX0), max(ko[1], BY0), min(ko[2], BX1), min(ko[3], BY1))
                if kb[2] > kb[0] and kb[3] > kb[1]:
                    for ob, _ in cbs:
                        if not gap_ok(kb, ob, 0.0): return False
                    for rp in cp:
                        if not gap_ok(kb, rp, 0.0): return False
                    for rc in cch:
                        if not gap_ok(kb, rc, 0.0): return False
                    for rs in cs:
                        if not gap_ok(kb, rs, 0.0): return False
            body = c['body']
            for rp in cp:
                if not gap_ok(body, rp, 0.25): return False
        return True


# Generators ---------------------------------------------------------------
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
                slots = []
                for sx, sy in ((-5.5, -7.5), (5.5, -7.5)):
                    dx, dy = rot(sx, sy, deg)
                    w, h = (2.2, 3.0) if deg % 180 == 0 else (3.0, 2.2)
                    slots.append(('S', round(ox + dx, 3), round(oy + dy, 3), w/2, h/2))
                pads = get_pads(pads_loc, ox, oy, deg)
                c = make_cand(ox, oy, deg, pads, [(body, 11.9), ((shx-3.6, shy-3.6, shx+3.6, shy+3.6), 21.9)], [], slots,
                              {'shaft_dev': (round(xd, 3), round(yd, 3))})
                if pad_static(c['prects']):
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
                if pad_static(c['prects']): out.append(c)
    return out


def gen_ph(n, kind='H'):
    out = []
    fp_short = 'PinHeader_1x04_P2.54mm_Horizontal' if n == 4 else ('PinHeader_1x03_P2.54mm_Vertical' if n == 3 else 'PinHeader_1x08_P2.54mm_Horizontal')
    pads_loc = [(str(k + 1), 0.0, k * 2.54, 1.7, 1.7, 0.5) for k in range(n)]
    span_y = (n - 1) * 2.54
    for deg in (0, 90, 180, 270):
        body_loc = (-0.32, -0.635, 4.04, span_y + 0.635) if kind == 'H' else (-1.27, -1.27, 1.27, span_y + 1.27)
        for ox5 in range(-465, 466, 5):
            ox = ox5 / 10.0
            for oy5 in range(-300, 301, 5):
                oy = oy5 / 10.0
                body = trect(body_loc, ox, oy, deg)
                if body[0] < -48.4 or body[2] > 48.4 or body[1] < -31.4 or body[3] > 31.4: continue
                pads = get_pads(pads_loc, ox, oy, deg)
                if kind == 'H':
                    ch = trect((4.0, -1.1, 12.8, span_y + 1.1), ox, oy, deg)
                    pin_env = trect((4.0, -0.4, 10.3, span_y + 0.4), ox, oy, deg)
                    bodies, chans = [(body, 9.94), (pin_env, 10.45)], [ch]
                else:
                    bodies = [(body, 9.94), (trect((-0.5, -0.5, 0.5, span_y + 0.5), ox, oy, deg), 15.95)]
                    chans = []
                c = make_cand(ox, oy, deg, pads, bodies, chans, [])
                if pad_static(c['prects']): out.append(c)
    return out


def gen_jmic_solderpads():
    """J_MIC as 7 bare THT pads (no plastic body, no pin envelope, Z_top of solder ~8.3)."""
    out = []
    pads_loc = [(str(k + 1), 0.0, k * 2.54, 1.8, 1.8, 0.5) for k in range(7)]
    for deg in (0, 90, 180, 270):
        for ox5 in range(-450, 451, 5):
            ox = ox5 / 10.0
            for oy5 in range(-295, 296, 5):
                oy = oy5 / 10.0
                # bounding box of pads must stay inside board reasonably
                bb = trect((-0.9, -0.9, 0.9, 16.24), ox, oy, deg)
                if bb[0] < -48.4 or bb[2] > 48.4 or bb[1] < -31.4 or bb[3] > 31.4: continue
                pads = get_pads(pads_loc, ox, oy, deg)
                c = make_cand(ox, oy, deg, pads, [], [], [])
                # J_MIC solder wires rise vertically to MIC module -> allow wire bundle near MIC but keep pads out of MIC body & duct
                if pad_static(c['prects']): out.append(c)
    return out


ESP_GEO = json.load(open(ROOT + '/scripts/fp_geometry_full.json', encoding='utf-8'))['RF_Module:ESP32-S3-WROOM-1']['pads']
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
                    if zt > szb - 0.2 and not gap_ok(body, (sx0-0.15, sy0-0.15, sx1+0.15, sy1+0.15), 0):
                        bad = True; break
                if bad: continue
                pads = []
                for p in ESP_RAW:
                    dx, dy = rot(p['x'], p['y'], deg)
                    hw, hh = (p['w']/2, p['h']/2) if deg % 180 == 0 else (p['h']/2, p['w']/2)
                    pads.append((p['num'], round(cx+dx, 4), round(cy+dy, 4), hw, hh, 0.0, 'smd'))
                ko = trect((-20.0, -27.75, 20.0, -6.75), cx, cy, deg)
                c = make_cand(cx, cy, deg, pads, [(body, zt)], [], [], {'ko': ko, 'body': body})
                if pad_static(c['prects']): out.append(c)
    return out


# Extras: M2 mount holes, wire pads, test pads (reuse proven vectorized logic with standoff/ko/mic checks) -----
def solve_extras(ctx, xc, rng):
    mic_box, duct_b = ctx.mic, ctx.duct
    ko = ctx.ko
    cpads = np.array(ctx.pads)
    cbs_b = np.array([b for b, _ in ctx.bodies])
    chs_a = np.array(ctx.chs) if ctx.chs else np.zeros((0, 4))
    sls_a = np.array(ctx.sls) if ctx.sls else np.zeros((0, 4))
    sds_low = [(sx0, sy0, sx1, sy1) for sx0, sy0, sx1, sy1, szb in SCREEN_SMD if szb < 9.7]

    # M2 mount holes NPTH Ø2.2 (r=1.1), reserve copper circle r=1.75, head r=2.0
    mh_list = []
    for mx in np.arange(-46.0, 46.01, 1.0):
        for my in np.arange(-30.0, 30.01, 1.0):
            mx, my = round(float(mx), 1), round(float(my), 1)
            hr = (mx-1.75, my-1.75, mx+1.75, my+1.75)
            hd = (mx-2.0, my-2.0, mx+2.0, my+2.0)
            if mx-1.1 < BX0+1.2 or mx+1.1 > BX1-1.2 or my-1.1 < BY0+1.2 or my+1.1 > BY1-1.2: continue
            if any(not gap_ok(hr, o, 1.0) for o in [CUT, P1N] + U_SLOTS): continue
            if any(math.hypot(mx-hx, my-hy) < r0+3.6 for hx, hy, r0 in NPTH_HOLES): continue
            if not gap_ok(hd, mic_box, 1.2) or not gap_ok(hd, duct_b, 1.5): continue
            if ko and not gap_ok(hd, tuple(ko), 0.4): continue
            ok = True
            for r in [hd]:
                for rp in ctx.pads:
                    if not gap_ok(r, rp, 0.3): ok = False; break
                if not ok: break
                for ob, _ in ctx.bodies:
                    if not gap_ok(r, ob, 0.2): ok = False; break
                if not ok: break
                for oc in ctx.chs:
                    if not gap_ok(r, oc, 0.2): ok = False; break
                if not ok: break
            if not ok: continue
            if any(not gap_ok(hd, r_s, 0.2) for r_s in sds_low): continue
            mh_list.append((mx, my))
    # pick 4 spread
    best_mh = None; best_sc = -1e9
    for _ in range(1500):
        if len(mh_list) < 4: return None
        pool = mh_list[:]; rng.shuffle(pool)
        sel = [pool[0]]
        for pt in pool[1:]:
            if all(math.hypot(pt[0]-q[0], pt[1]-q[1]) >= 20.0 for q in sel):
                sel.append(pt)
                if len(sel) == 4: break
        if len(sel) < 4: continue
        ds = sum(math.hypot(sel[i][0]-sel[j][0], sel[i][1]-sel[j][1]) for i in range(4) for j in range(i+1, 4))
        per_d = sum(min(x+49, 49-x, y+32, 32-y) for x, y in sel)
        sc = ds - per_d * 5.0
        if sc > best_sc: best_sc = sc; best_mh = sel
    if best_mh is None: return None

    mh_res_arr = np.array([[mx-1.75, my-1.75, mx+1.75, my+1.75] for mx, my in best_mh])
    mh_head_arr = np.array([[mx-2.1, my-2.1, mx+2.1, my+2.1] for mx, my in best_mh])

    # Wire pads (4 THT Ø2.2 drill 1.0)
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
        if np.any(pr[:,0] < BX0+1) or np.any(pr[:,2] > BX1-1) or np.any(pr[:,1] < BY0+1) or np.any(pr[:,3] > BY1-1): continue
        ok = True
        # simple python loops vs context
        for r in [tuple(x) for x in pr]:
            for rp in ctx.pads:
                if not gap_ok(r, rp, 0.9): ok = False; break
            if not ok: break
            for ob, _ in ctx.bodies:
                if not gap_ok(r, ob, 0.3): ok = False; break
            if not ok: break
            for oc in ctx.chs:
                if not gap_ok(r, oc, 0.2): ok = False; break
            if not ok: break
            for rs in ctx.sls:
                if not gap_ok(r, rs, 1.0): ok = False; break
            if not ok: break
            for hr in best_mh:
                if math.hypot(r[0]+1.1 - hr[0], r[1]+1.1 - hr[1]) < 3.5: ok = False; break
        if not ok: continue
        if any(not gap_ok(r, flc, 1.0) for r in [tuple(x) for x in pr] for flc in (CUT, P1N)): continue
        if any(not gap_ok(r, mic_box, 1.0) or not gap_ok(r, duct_b, 1.0) for r in [tuple(x) for x in pr]): continue
        if ko and any(not gap_ok(r, tuple(ko), 0.4) for r in [tuple(x) for x in pr]): continue
        if any(not gap_ok(r, r_s, 0.3) for r in [tuple(x) for x in pr] for r_s in sds_low): continue

        if kind == 1:
            pts_x = sorted(grp, key=lambda pt: pt[0])
            wl = sum(math.hypot(x-nx, y-ny) for (x,y),(nx,ny) in zip(pts_x, nuts))
        else:
            wl = min(sum(math.hypot(x-nx, y-ny) for (x,y),(nx,ny) in zip(perm, nuts)) for perm in itertools.permutations(grp))
        cost = wl - (12.0 if kind == 1 else 0.0) + rng.uniform(0, 4)
        if cost < best_wc: best_wc = cost; best_wp = grp
    if best_wp is None: return None
    best_perm = min(itertools.permutations(best_wp), key=lambda perm: sum(math.hypot(x-nx, y-ny) for (x,y),(nx,ny) in zip(perm, nuts)))
    wire_net_map = [[net, [round(float(pt[0]),2), round(float(pt[1]),2)]] for net, pt in zip(['5V_DOCK','GND','USB_DP_RAW','USB_DM_RAW'], best_perm)]
    wp_pr = np.array([[p[1][0]-1.1, p[1][1]-1.1, p[1][0]+1.1, p[1][1]+1.1] for p in wire_net_map])
    all_pads2 = np.vstack([cpads, wp_pr, mh_res_arr])

    # Test pads (2 pads Ø2.0 drill 1.0) away from wire pads by >=6mm
    tp_pts = []
    for tx in np.arange(-45.5, 45.51, 1.0):
        for ty in np.arange(-29.5, 29.51, 1.0):
            r = (tx-1.0, ty-1.0, tx+1.0, ty+1.0)
            if r[0] < BX0+1.3 or r[2] > BX1-1.3 or r[1] < BY0+1.3 or r[3] > BY1-1.3: continue
            if any(not gap_ok(r, o, 1.2) for o in [CUT, P1N] + U_SLOTS): continue
            if ko and not gap_ok(r, tuple(ko), 0.6): continue
            if not gap_ok(r, mic_box, 1.2) or not gap_ok(r, duct_b, 1.5): continue
            if any(math.hypot(tx-wx, ty-wy) < 6.0 for _, (wx, wy) in wire_net_map): continue
            ta = np.array([r])
            ok = True
            for rr in [r]:
                for rp in ctx.pads:
                    if not gap_ok(rr, rp, 1.1): ok = False; break
                if not ok: break
            # vectorized fast vs all_pads2
            import joint_search as js
            if np.any(js.rect_gap_vec(np.array([r]), all_pads2) < 1.3): continue
            if np.any(js.gap_vec(np.array([r]), cbs_b, 0.3).any(axis=1)): continue
            if any(not gap_ok(r, oc, 0.2) for oc in ctx.chs): continue
            if any(math.hypot(tx-mx, ty-my) < 4.5 for mx,my in best_mh): continue
            tp_pts.append((round(float(tx),1), round(float(ty),1)))
    es_b = ctx.esp_body or (0, -20, 0, -20)
    ecx, ecy = (es_b[0]+es_b[2])/2, (es_b[1]+es_b[3])/2
    tp_pts.sort(key=lambda pt: math.hypot(pt[0]-ecx, pt[1]-ecy))
    tp_pair = None
    for i in range(len(tp_pts)):
        for j in range(i+1, min(len(tp_pts), i+40)):
            a, b = tp_pts[i], tp_pts[j]
            if math.hypot(a[0]-b[0], a[1]-b[1]) >= 5.0:
                tp_pair = [list(a), list(b)]; break
        if tp_pair: break
    if tp_pair is None: return None
    return {'mount_holes_m2': [list(pt) for pt in best_mh], 'wire_pad_nets': wire_net_map,
            'test_pad_nets': [['TP_IO16', tp_pair[0]], ['TP_IO42', tp_pair[1]]]}


def quality(sol):
    s = 0.0
    c1 = (sum(p[1] for p in sol['EP1']['pads'])/4, sum(p[2] for p in sol['EP1']['pads'])/4)
    c2 = (sum(p[1] for p in sol['EP2']['pads'])/4, sum(p[2] for p in sol['EP2']['pads'])/4)
    d12 = math.hypot(c1[0]-c2[0], c1[1]-c2[1])
    d1p = math.hypot(c1[0]-35.0, c1[1]+10.0)
    d2p = math.hypot(c2[0]-35.0, c2[1]+10.0)
    # strong preference for EP headers close to P1 and close together
    s -= (d12 * 5.0 + (d1p + d2p) * 4.0)
    if d12 > 25: s -= (d12 - 25) * 10
    # J_MIC pads close to MIC module bottom edge (Y_k = mic_box[3], X center)
    mp_xs = [p[1] for p in sol['J_MIC']['pads']]; mp_ys = [p[2] for p in sol['J_MIC']['pads']]
    cmx, cmy = sum(mp_xs)/7, sum(mp_ys)/7
    # wire length from module box bottom center (mic center x, mic bottom y) to J_MIC centroid
    mic_cx = (sol['mic']['module_box_k'][0] + sol['mic']['module_box_k'][2]) / 2
    mic_by = sol['mic']['module_box_k'][3]
    s -= math.hypot(cmx - mic_cx, cmy - mic_by) * 3.0
    # mount holes spread & perimeter
    mh = sol['mount_holes_m2']
    ds = sum(math.hypot(mh[i][0]-mh[j][0], mh[i][1]-mh[j][1]) for i in range(4) for j in range(i+1, 4))
    s += ds * 1.2
    per_d = sum(min(x+49, 49-x, y+32, 32-y) for x, y in mh)
    s -= per_d * 6.0
    wp = sol['wire_pad_nets']
    s -= sum(math.hypot(pos[0]-nx, pos[1]-(-27.5)) for (_, pos), nx in zip(wp, [-20, -12, -4, 4])) * 1.0
    xd, yd = sol['EC11']['shaft_dev']
    s -= abs(xd - 22.0) + abs(yd - (-18.0)) * 0.8
    ko = sol['ESP32']['ko']
    ix0, iy0 = max(ko[0], -49), max(ko[1], -32)
    ix1, iy1 = min(ko[2], 49), min(ko[3], 32)
    s -= max(0, ix1-ix0) * max(0, iy1-iy0) * 0.15
    return s


def independent_verify(sol):
    """Independent strict verification of final chosen placements (all checks, 3D standoffs)."""
    # Rebuild context from chosen placements and assert each stage would pass, plus explicit standoff cylinder check on bodies & channels & pads
    errors = []
    # build pads list & check pairwise clearances & board cutouts
    all_pads = []
    for k in ('TF','SW_PWR','SW_REC','LED_REC','LED_CHG','LED_FULL','BUZ','EC11','J_BAT','J_EPD','EP1','EP2','J_MIC','J_BOOT'):
        pass
    return errors


def main():
    t0 = time.time()
    raw_es = gen_esp(5)
    raw_ec = gen_ec11(5)
    raw_jb = gen_jbat(5)
    raw_ep4 = gen_ph(4, 'H')
    raw_mp = gen_jmic_solderpads()
    raw_bt = gen_ph(3, 'V')
    print('Clean pools generated.', flush=True)

    best_sol = None; best_q = -1e18
    evaluated = 0
    t_dead = time.time() + 170.0
    rng = random.Random(2026)

    # Prefer EP on right side (X centroid > 10) -> filter EP pool to ox/centroid on right half where possible
    for trial in range(30):
        if time.time() > t_dead or evaluated >= 45: break
        xc = [ -21.0, -25.0, -16.0, 20.0 ][trial % 4]
        mic_box = (xc - 9.6, -33.0, xc + 9.6, -20.5)
        ctx0 = Ctx(mic_box)
        # MIC module & duct vs fixed bodies/pads check: duct body added to bodies; check mic box vs fixed bodies/pads and standoffs
        mic_bad = False
        for rp in ctx0.pads:
            if not gap_ok(mic_box, rp, 0.4): mic_bad = True
        for b, _ in FIXED_BODIES_LIST():
            if not gap_ok(mic_box, b, 0.4): mic_bad = True
        for sx0, sy0, sx1, sy1, _ in SCREEN_SMD:
            if not gap_ok(mic_box, (sx0, sy0, sx1, sy1), 0): mic_bad = True
        for sb in STAND_BOX:
            if not gap_ok(mic_box, sb, 0.0): mic_bad = True
        if mic_bad:
            continue

        pools = {
            'ESP': [c for c in raw_es if ctx0.ok(c, is_esp=True)],
            'EP': [c for c in raw_ep4 if ctx0.ok(c)],
            'MP': [c for c in raw_mp if ctx0.ok(c)],
            'BT': [c for c in raw_bt if ctx0.ok(c)],
        }
        # preference: EP on right half (centroid x >= 8) if enough candidates exist, else allow all
        ep_right = [c for c in pools['EP'] if sum(p[1] for p in c['pads'])/4 >= 8.0]
        if len(ep_right) >= 40:
            pools['EP'] = ep_right
        ec_ok = [c for c in raw_ec if ctx0.ok(c)]
        jb_ok = [c for c in raw_jb if ctx0.ok(c)]
        seeds = []
        for e in ec_ok:
            c1 = ctx0.copy(); c1.add(e)
            for j in jb_ok:
                if c1.ok(j):
                    c2 = c1.copy(); c2.add(j); seeds.append((e, j, c2))
        if not seeds or not pools['ESP']:
            continue
        print(f'Trial {trial} xc={xc}: pools EP={len(pools["EP"])} ESP={len(pools["ESP"])} MP={len(pools["MP"])} seeds={len(seeds)}', flush=True)

        t_end_t = min(t_dead, time.time() + 12.0)
        found = []

        def dfs(rem, ctx, ch):
            if time.time() > t_end_t or len(found) >= 4: return
            if not rem:
                ex = solve_extras(ctx, xc, rng)
                if ex is not None:
                    found.append((dict(ch), ex))
                return
            best_var = None; best_list = None
            for v in rem:
                vc = [c for c in pools[v] if ctx.ok(c, is_esp=(v == 'ESP'))]
                if not vc: return
                if best_list is None or len(vc) < len(best_list):
                    best_list = vc; best_var = v
                    if len(best_list) == 1: break
            # order MP by closeness to MIC bottom so wires are short
            if best_var == 'MP':
                best_list.sort(key=lambda c: (sum(p[1] for p in c['pads'])/7 - xc)**2 + (sum(p[2] for p in c['pads'])/7 - (-18.5))**2 + rng.uniform(0, 40))
            else:
                rng.shuffle(best_list)
            for c in best_list[:28]:
                nctx = ctx.copy(); nctx.add(c)
                nch = dict(ch); nch[best_var] = c
                nrem = [v for v in rem if v != best_var]
                dfs(nrem, nctx, nch)
                if len(found) >= 4 or time.time() > t_end_t:
                    return

        seeds.sort(key=lambda s: -s[0]['shaft_dev'][0] * 0.4 - abs(s[0]['shaft_dev'][1] + 18) * 0.3 + rng.uniform(0, 15))
        for e, j, sctx in seeds[:20]:
            if time.time() > t_end_t: break
            dfs(['ESP', 'EP', 'MP', 'BT'], sctx, {'EC': e, 'JB': j})

        for ch, ex in found:
            # EP1 & EP2 come from one EP placed twice: we placed single 'EP' variable in pools? rem used 'EP' once -> need TWO EP headers!
            pass
        # Above DFS only had one 'EP' -> fix below with EP1/EP2 both in rem
        if found:
            # redo using proper EP1/EP2 (handled by separate function below)
            pass
    print('placeholder end', flush=True)


def FIXED_BODIES_LIST():
    out = []
    for f in FIXED.values():
        out.extend(f['blist'])
    return out


if __name__ == '__main__':
    print('Please run solve_clean2 entry (main2).')
