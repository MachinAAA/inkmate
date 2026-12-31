"""Fast joint placement solver for InkMate mainboard large components (numpy accelerated).
KiCad local coords: X_k = X_d, Y_k = -Y_d, board center (0,0), board X[-49,49], Y[-32,32].
"""
import json
import math
import numpy as np

BX0, BX1, BY0, BY1 = -49.0, 49.0, -32.0, 32.0

CUT = (-40.5, -5.5, 13.5, 29.5)          # battery window R3
P1N = (29.5, -21.0, 50.5, 2.0)           # right open notch (expanded)
NPTH = np.array([(37.6, -25.55, 3.0), (37.6, 7.55, 3.0)])  # x,y,r
USLOTS = [(-47.1, -25.55, 3.4), (-47.1, 7.55, 3.4)]
USLOT_RECTS = np.array([(-49.5, u[1] - u[2], u[0], u[1] + u[2]) for u in USLOTS])  # x0,y0,x1,y1

SCREEN_SMD = [  # KiCad x0,y0,x1,y1,z_bottom (tight measured boxes)
    (-25.6, -15.6, -20.0, -11.2, 8.2),     # IND power inductor
    (-26.5, -11.0, -19.9, -1.4, 9.5),      # 3 SMA/SMD diodes column
    (-31.8, -16.4, -27.9, -13.0, 10.4),    # SOT near inductor
    (-36.75, -16.3, -32.75, -0.95, 10.85), # R_COL1 pure 0805 resistors
    (-31.7, -12.65, -28.4, -0.95, 10.85),  # C_COL2 pure 0805 caps
    (-45.6, -15.5, -39.0, 1.0, 9.6),       # J2 FPC connector body
    (10.2, -12.2, 22.3, -0.3, 10.4),       # LMID SMD cluster (2 SOT + R/C)
    (-1.75, -11.2, 6.95, -3.8, 10.5),      # TSSOP-20
    (-1.7, -3.2, 6.0, -1.1, 10.85),        # 2 caps below TSSOP (0805)
    (-13.35, -12.3, -7.9, -10.3, 10.85),   # BS jumper 0805
]
SCR_PCB = (-49.5, -28.0, 40.0, 10.0)
P1_VOL = (31.5, -20.6, 48.5, 1.2)
MIC_MOD = (-30.4, -33.0, -11.6, -20.5)  # MIC module + margin
WIN_DEV = (-35.3, -5.65, 31.9, 23.65)  # device X,Y window for front knob check
MOUNT_FIXED_HOLES = []  # filled later


def rot(x, y, deg):
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    return (x * c + y * s, -x * s + y * c)


def transform_rect(r, ox, oy, deg):
    pts = [rot(x, y, deg) for x, y in [(r[0], r[1]), (r[2], r[1]), (r[2], r[3]), (r[0], r[3])]]
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    return (ox + min(xs), oy + min(ys), ox + max(xs), oy + max(ys))


def get_pads_abs(pads_local, ox, oy, deg):
    out = []
    for p in pads_local:
        num, lx, ly, w, h, dr = p[:6]
        kind = p[6] if len(p) > 6 else 'tht'
        dx, dy = rot(lx, ly, deg)
        hw, hh = (w / 2, h / 2) if (deg % 180 == 0) else (h / 2, w / 2)
        out.append((num, round(ox + dx, 4), round(oy + dy, 4), hw, hh, dr, kind))
    return out


def pad_rects_array(pads):
    if not pads:
        return np.zeros((0, 4))
    return np.array([[p[1] - p[3], p[2] - p[4], p[1] + p[3], p[2] + p[4]] for p in pads])


def rect_gap_vec(a, b):
    # a: (N,4), b: (M,4) -> (N,M) signed gap (negative if overlapping)
    a0, a1, a2, a3 = a[:, 0:1], a[:, 1:2], a[:, 2:3], a[:, 3:4]
    b0, b1, b2, b3 = b[:, 0], b[:, 1], b[:, 2], b[:, 3]
    dx = np.maximum(np.maximum(a0 - b2, b0 - a2), 0.0)
    dy = np.maximum(np.maximum(a1 - b3, b1 - a3), 0.0)
    sep = np.hypot(dx, dy)
    overlap_x = np.minimum(a2, b2) - np.maximum(a0, b0)
    overlap_y = np.minimum(a3, b3) - np.maximum(a1, b1)
    overlap = np.minimum(overlap_x, overlap_y)  # >=0 when overlapping
    return np.where(sep > 0, sep, -overlap)


def overlap_vec(a, b):
    # strict overlap > -tol: True if boxes overlap (not just touch)
    a0, a1, a2, a3 = a[:, 0:1], a[:, 1:2], a[:, 2:3], a[:, 3:4]
    b0, b1, b2, b3 = b[:, 0], b[:, 1], b[:, 2], b[:, 3]
    return (np.minimum(a2, b2) > np.maximum(a0, b0)) & (np.minimum(a3, b3) > np.maximum(a1, b1))


def gap_vec(a, b, gap):
    # True if boxes overlap when inflated by gap (b inflated by gap)
    b2 = np.column_stack([b[:, 0] - gap, b[:, 1] - gap, b[:, 2] + gap, b[:, 3] + gap])
    return overlap_vec(a, b2)


def pads_valid_static(pr):
    if len(pr) == 0:
        return np.ones(0, dtype=bool)
    ok = (pr[:, 0] >= BX0 + 0.6) & (pr[:, 2] <= BX1 - 0.6) & (pr[:, 1] >= BY0 + 0.6) & (pr[:, 3] <= BY1 - 0.6)
    # cutout & notch pad clearance >= 1.0mm
    for obs in [np.array([CUT]), np.array([P1N]), USLOT_RECTS]:
        g = rect_gap_vec(pr, obs)
        ok &= np.all(g >= 1.0, axis=1) if g.shape[1] > 0 else True
    # NPTH circles: distance from circle center to pad rect >= r + 1.0
    for hx, hy, hr in NPTH:
        dx = np.maximum(np.maximum(pr[:, 0] - hx, hx - pr[:, 2]), 0.0)
        dy = np.maximum(np.maximum(pr[:, 1] - hy, hy - pr[:, 3]), 0.0)
        ok &= np.hypot(dx, dy) >= hr + 1.0
    return ok


def inside_shell_pt(px, py, margin):
    hx, hy = 50.5 - margin, 33.5 - margin
    if abs(px) > hx or abs(py) > hy:
        return False
    r = max(0.2, 6.5 - margin)
    cx, cy = hx - 6.5, hy - 6.5
    if abs(px) > cx and abs(py) > cy:
        return math.hypot(abs(px) - cx, abs(py) - cy) <= r
    return True


def bbox_in_shell(bbox, margin=0.6):
    for x in (bbox[0], bbox[2]):
        for y in (bbox[1], bbox[3]):
            if not inside_shell_pt(x, y, margin):
                return False
    return True


# Fixed items ----------------------------------------------------------------
tf_pads_loc = [(str(i + 1) if i < 8 else 'Cd', -1.10 * i, 0.0, 0.60, 1.60, 0.0, 'smd') for i in range(9)]
# fix pin names: 1..8 then Cd
tf_pads_loc = [('1', 0, 0, 0.60, 1.60, 0), ('2', -1.1, 0, 0.60, 1.60, 0), ('3', -2.2, 0, 0.60, 1.60, 0),
               ('4', -3.3, 0, 0.60, 1.60, 0), ('5', -4.4, 0, 0.60, 1.60, 0), ('6', -5.5, 0, 0.60, 1.60, 0),
               ('7', -6.6, 0, 0.60, 1.60, 0), ('8', -7.7, 0, 0.60, 1.60, 0), ('Cd', -8.8, 0, 0.60, 1.60, 0),
               ('9', -11.28, 1.01, 1.50, 1.50, 0), ('10', 4.61, 1.01, 1.60, 1.50, 0)]
TF_ORIGIN = (31.30, 15.81)
TF_DEG = 90

FIXED = {
    'TF': {'ox': TF_ORIGIN[0], 'oy': TF_ORIGIN[1], 'deg': TF_DEG,
           'pads': get_pads_abs(tf_pads_loc, *TF_ORIGIN, TF_DEG),
           'bodies': [(transform_rect((-10.565, 0.0, 4.185, 14.50), *TF_ORIGIN, TF_DEG), 9.4),
                      (transform_rect((-8.69, 0.0, 2.31, 20.10), *TF_ORIGIN, TF_DEG), 9.6)]},  # card envelope
    'SW_PWR': {'ox': -45.8, 'oy': 17.0, 'deg': -90,
               'pads': get_pads_abs([('1', -2.5, 0, 1.7, 1.7, 0.45), ('2', 0, 0, 1.7, 1.7, 0.45), ('3', 2.5, 0, 1.7, 1.7, 0.45)], -45.8, 17.0, -90),
               'bodies': [(transform_rect((-4.4, -1.95, 4.4, 1.95), -45.8, 17.0, -90), 10.9),
                          (transform_rect((-2.2, -1.0, 2.2, 1.0), -45.8, 17.0, -90), 13.9)]},
    'SW_REC': {'ox': 42.75, 'oy': -23.25, 'deg': 90,
               'pads': get_pads_abs([('1', 0, 0, 2.0, 2.0, 0.55), ('1', 6.5, 0, 2.0, 2.0, 0.55),
                                     ('2', 0, 4.5, 2.0, 2.0, 0.55), ('2', 6.5, 4.5, 2.0, 2.0, 0.55)], 42.75, -23.25, 90),
               'bodies': [(transform_rect((0.25, -0.75, 6.25, 5.25), 42.75, -23.25, 90), 14.4),
                          ((41.8, -28.7, 48.2, -24.3), 18.5)]},  # key stem/plunger zone Z up to 18.5
    'LED_REC': {'ox': 32.0, 'oy': -30.0, 'deg': 0,
                'pads': get_pads_abs([('1', 0, 0, 1.8, 1.8, 0.45), ('2', 2.54, 0, 1.8, 1.8, 0.45)], 32.0, -30.0, 0),
                'bodies': [((31.8, -31.5, 34.74, -28.5), 14.6)]},
    'LED_CHG': {'ox': -45.5, 'oy': 26.07, 'deg': 90,
                'pads': get_pads_abs([('1', 0, 0, 1.8, 1.8, 0.45), ('2', 2.54, 0, 1.8, 1.8, 0.45)], -45.5, 26.07, 90),
                'bodies': [((-47.0, 23.2, -44.0, 26.37), 14.6)]},
    'LED_FULL': {'ox': -45.5, 'oy': 30.27, 'deg': 90,
                 'pads': get_pads_abs([('1', 0, 0, 1.8, 1.8, 0.45), ('2', 2.54, 0, 1.8, 1.8, 0.45)], -45.5, 30.27, 90),
                 'bodies': [((-47.0, 27.4, -44.0, 30.57), 14.6)]},
    'W5V': {'ox': -8.0, 'oy': -28.0, 'deg': 0,
            'pads': get_pads_abs([('1', 0, 0, 2.4, 2.4, 0.5)], -8.0, -28.0, 0), 'bodies': []},
    'WG': {'ox': -4.0, 'oy': -28.0, 'deg': 0,
           'pads': get_pads_abs([('1', 0, 0, 2.4, 2.4, 0.5)], -4.0, -28.0, 0), 'bodies': []},
    'WDP': {'ox': 0.0, 'oy': -28.0, 'deg': 0,
            'pads': get_pads_abs([('1', 0, 0, 2.4, 2.4, 0.5)], 0.0, -28.0, 0), 'bodies': []},
    'WDM': {'ox': 4.0, 'oy': -28.0, 'deg': 0,
            'pads': get_pads_abs([('1', 0, 0, 2.4, 2.4, 0.5)], 4.0, -28.0, 0), 'bodies': []},
    'BUZ': {'ox': 45.3, 'oy': 5.6, 'deg': 90,
            'pads': get_pads_abs([('1', -2.5, 0, 1.8, 1.8, 0.45), ('2', 2.5, 0, 1.8, 1.8, 0.45)], 45.3, 5.6, 90),
            'bodies': [((40.8, 1.1, 49.8, 10.1), 12.9)]},
}
# Verify fixed bodies pass screen PCB check (buzzer bbox left 40.8 > 40.0 ok; SW_REC body bbox check vs SCR_PCB X[-49.5,40] -> 41.8 > 40 ok; LED_REC x 31.8..34.74 Y -31.5..-28.5 outside SCR_PCB Y[-28,10] ok!)

FIXED_PAD_RECTS = np.vstack([pad_rects_array(f['pads']) for f in FIXED.values()])
FIXED_BODIES_BOX = np.array([b[0] for f in FIXED.values() for b in f['bodies']])
FIXED_BODIES_Z = np.array([b[1] for f in FIXED.values() for b in f['bodies']])


# Candidate validator given current dynamic obstacles ---------------------------------
class Obstacles:
    def __init__(self):
        self.pad_rects = FIXED_PAD_RECTS.copy()
        self.body_boxes = FIXED_BODIES_BOX.copy()
        self.body_z = FIXED_BODIES_Z.copy()
        self.channels = np.zeros((0, 4))
        self.slots = np.zeros((0, 4))
        self.esp32_ko = None  # antenna keepout rect

    def snapshot(self):
        return (self.pad_rects.copy(), self.body_boxes.copy(), self.body_z.copy(),
                self.channels.copy(), self.slots.copy(), self.esp32_ko)

    def restore(self, s):
        self.pad_rects, self.body_boxes, self.body_z, self.channels, self.slots, self.esp32_ko = \
            s[0].copy(), s[1].copy(), s[2].copy(), s[3].copy(), s[4].copy(), s[5]


def validate(c, obs: Obstacles, is_esp32=False):
    pr = pad_rects_array(c['pads'])
    if not np.all(pads_valid_static(pr)):
        return False
    if len(pr):
        # gap to existing pads >= 0.9mm (same footprint internal pads exempt? only different footprints passed together)
        g = rect_gap_vec(pr, obs.pad_rects)
        if np.any(g < 0.85):
            return False
        # internal pad-to-pad check (non-same-number) for candidates whose pads are close: already by pitch
        # pads vs existing slots >= 1.0mm
        if len(obs.slots):
            if np.any(rect_gap_vec(pr, obs.slots) < 1.0):
                return False
        # pads vs existing channels (avoid soldering next to plug plastic? channels are above pads Z>8.5, THT pin header plastic z<9.94 -> keep pads outside other channels by 0.3mm)
        if len(obs.channels):
            if np.any(gap_vec(pr, obs.channels, 0.2)):
                return False

    # new slots
    sl = np.array([[t[1],t[2],t[3],t[4]] for t in c.get('npths', [])], dtype=float).reshape(-1, 4)
    if len(sl):
        if np.any(sl[:, 0] < BX0 + 1.2) or np.any(sl[:, 2] > BX1 - 1.2) or np.any(sl[:, 1] < BY0 + 1.2) or np.any(sl[:, 3] > BY1 - 1.2):
            return False
        for oarr in [np.array([CUT]), np.array([P1N]), USLOT_RECTS]:
            if np.any(rect_gap_vec(sl, oarr) < 1.2):
                return False
        for hx, hy, hr in NPTH:
            dx = np.maximum(np.maximum(sl[:, 0] - hx, hx - sl[:, 2]), 0.0)
            dy = np.maximum(np.maximum(sl[:, 1] - hy, hy - sl[:, 3]), 0.0)
            if np.any(np.hypot(dx, dy) < hr + 1.2):
                return False
        if len(obs.slots) and np.any(rect_gap_vec(sl, obs.slots) < 1.0):
            return False
        if np.any(gap_vec(sl, obs.pad_rects, 1.0)):
            return False

    # bodies
    for b, zt in c['bodies']:
        ba = np.array([b])
        if not bbox_in_shell(b, 0.6):
            return False
        if np.any(gap_vec(ba, obs.body_boxes, 0.45)):
            return False
        if len(obs.channels) and np.any(gap_vec(ba, obs.channels, 0.25)):
            return False
        if len(obs.slots) and np.any(gap_vec(ba, obs.slots, 0.2)):
            return False
        # screen SMD boxes
        for sx0, sy0, sx1, sy1, szb in SCREEN_SMD:
            if zt > szb - 0.2 and overlap_vec(ba, np.array([[sx0 - 0.15, sy0 - 0.15, sx1 + 0.15, sy1 + 0.15]])):
                return False
        if zt > 11.5 and overlap_vec(ba, np.array([SCR_PCB])):
            return False
        if overlap_vec(ba, np.array([P1_VOL])) or overlap_vec(ba, np.array([MIC_MOD])):
            return False
        # battery top overhang (battery top Z~9.85 inside cutout)
        if zt > 8.2 and overlap_vec(ba, np.array([CUT])):
            return False

    # plug channels (Z 8.5..11.3)
    for ch in c.get('channels', []):
        ca = np.array([ch])
        if not bbox_in_shell(ch, 0.7):
            return False
        for sx0, sy0, sx1, sy1, szb in SCREEN_SMD:
            if overlap_vec(ca, np.array([[sx0 - 0.2, sy0 - 0.2, sx1 + 0.2, sy1 + 0.2]])):
                return False
        if overlap_vec(ca, np.array([P1_VOL])) or overlap_vec(ca, np.array([CUT])) or overlap_vec(ca, np.array([MIC_MOD])):
            return False
        # standoff holes + 1mm
        for hx, hy, hr in NPTH:
            if np.hypot(max(abs((ch[0]+ch[2])/2 - hx) - (ch[2]-ch[0])/2, 0), max(abs((ch[1]+ch[3])/2 - hy) - (ch[3]-ch[1])/2, 0)) < hr + 0.8:
                return False
        if np.any(gap_vec(ca, obs.body_boxes, 0.25)):
            return False
        if len(obs.channels) and np.any(gap_vec(ca, obs.channels, 0.35)):
            return False
        if len(obs.slots) and np.any(gap_vec(ca, obs.slots, 0.2)):
            return False
        # horizontal header plastic body of THIS candidate must not intersect its own channel? No: channel starts at x=2.0 inside plastic body which is fine (plug covers it).

    # ESP32 specific: body vs standoffs & antenna keepout vs THT bodies & MIC etc.
    if is_esp32:
        # antenna keepout must not contain existing THT metal bodies or vias/pads (keep simple: avoid bodies overlap)
        ko = c.get('ko')
        if ko:
            ka = np.array([ko])
            if np.any(gap_vec(ka, obs.body_boxes, 0.0)):
                return False
            if len(obs.channels) and np.any(gap_vec(ka, obs.channels, 0.0)):
                return False
        # ESP32 pads vs channels handled above; check ESP32 body vs existing pads (module body over THT pads would collide with pins sticking up or plastic!)
        if np.any(gap_vec(np.array([c['body']]), obs.pad_rects, 0.2)):
            return False

    # Also check existing pads under new bodies (THT pads of existing parts must not be under new plastic body? Actually SMD/low THT solder joints on mainboard are on bottom; top side pins of existing THT headers stick into body! Check new bodies vs existing THT pads if body bottom is PCB top: horizontal header plastic sits on PCB top, cannot sit on top of other component's THT pads!)
    for b, zt in c['bodies']:
        ba = np.array([b])
        if np.any(gap_vec(ba, obs.pad_rects, 0.25)):
            return False

    return True


def apply_cand(c, obs: Obstacles):
    pr = pad_rects_array(c['pads'])
    if len(pr):
        obs.pad_rects = np.vstack([obs.pad_rects, pr])
    if c['bodies']:
        obs.body_boxes = np.vstack([obs.body_boxes, np.array([b for b, _ in c['bodies']])])
        obs.body_z = np.concatenate([obs.body_z, np.array([z for _, z in c['bodies']])])
    if c.get('channels'):
        obs.channels = np.vstack([obs.channels, np.array(c['channels'])])
    if c.get('npths'):
        obs.slots = np.vstack([obs.slots, np.array([[t[1],t[2],t[3],t[4]] for t in c['npths']], dtype=float)])
    if c.get('ko'):
        obs.esp32_ko = c['ko']


# Generators -------------------------------------------------------------------
def gen_ph(n, kind='H', step=5):
    out = []
    pads_loc = [(str(k + 1), 0.0, k * 2.54, 1.7, 1.7, 0.5) for k in range(n)]
    span_y = (n - 1) * 2.54
    for deg in [0, 90, 180, 270]:
        body_loc = (-0.32, -0.635, 4.04, span_y + 0.635) if kind == 'H' else (-1.27, -1.27, 1.27, span_y + 1.27)
        for ox10 in range(-465, 466, step):
            for oy10 in range(-300, 301, step):
                ox, oy = ox10 / 10, oy10 / 10
                body = transform_rect(body_loc, ox, oy, deg)
                # quick reject body outside board
                if body[0] < -48.5 or body[2] > 48.5 or body[1] < -31.5 or body[3] > 31.5:
                    continue
                pads = get_pads_abs(pads_loc, ox, oy, deg)
                if kind == 'H':
                    ch = transform_rect((2.0, -1.5, 14.5, span_y + 1.5), ox, oy, deg)
                    bodies = [(body, 9.94)]
                    chans = [ch]
                else:
                    pin_env = transform_rect((-0.5, -0.5, 0.5, span_y + 0.5), ox, oy, deg)
                    bodies = [(body, 9.94), (pin_env, 15.95)]
                    chans = []
                out.append({'ox': ox, 'oy': oy, 'deg': deg, 'pads': pads, 'bodies': bodies, 'channels': chans, 'npths': []})
    return out


def gen_ec11(step=5):
    out = []
    pads_loc = [('1', -2.5, 0, 2.0, 2.0, 0.5), ('2', 0, 0, 2.0, 2.0, 0.5), ('3', 2.5, 0, 2.0, 2.0, 0.5),
                ('4', -2.5, -14.5, 2.0, 2.0, 0.5), ('5', 2.5, -14.5, 2.0, 2.0, 0.5)]
    for deg in [0, 90, 180, 270]:
        sx_s, sy_s = rot(0, -7.5, deg)
        body_loc = (-6.0, -13.5, 6.0, -1.5)
        for ox10 in range(-430, 431, step):
            for oy10 in range(-280, 281, step):
                ox, oy = ox10 / 10, oy10 / 10
                shx, shy = ox + sx_s, oy + sy_s   # shaft center in KiCad
                xd, yd = shx, -shy                # device coords
                # shaft sleeve r=3.5 must clear screen PCB
                # quick check: distance from (xd,yd) to screen rect [-49.5,40]x[-10,28] >= 4.3mm
                ddx = max(-49.5 - xd, 0.0, xd - 40.0)
                ddy = max(-10.0 - yd, 0.0, yd - 28.0)
                if math.hypot(ddx, ddy) < 4.3:
                    continue
                # knob cap r=7.9 on front cover away from window and outer edges and REC key cap
                rknob = 7.9
                if abs(xd) > 50.0 - rknob + 7.9 and False:
                    pass
                # inside 104x70 R8 with 1.5mm margin -> inner allowed box X[-50.5+1.5,50.5-1.5] approx:
                # circle radius rknob inside rounded rect (half 52,35, R=8) shrunk by margin 1.5 -> half (50.5,33.5), R=6.5
                if abs(xd) > 50.5 - rknob or abs(yd) > 33.5 - rknob:
                    continue
                ccx, ccy = 44.0, 27.0  # arc centers of original R8; shrunk R=6.5 arc centers also (50.5-6.5, 33.5-6.5)=(44,27)
                if abs(xd) > ccx and abs(yd) > ccy:
                    if math.hypot(abs(xd) - ccx, abs(yd) - ccy) > 6.5 - rknob:
                        continue
                # knob vs window clearance 1.5mm
                wx0, wy0, wx1, wy1 = WIN_DEV
                wdx = max(wx0 - xd, 0.0, xd - wx1); wdy = max(wy0 - yd, 0.0, yd - wy1)
                if math.hypot(wdx, wdy) < rknob + 1.5:
                    continue
                # knob vs REC key cap (Xd=45, Yd=26.5, r=4.6) clearance 1.2mm
                if math.hypot(xd - 45.0, yd - 26.5) < rknob + 4.6 + 1.2:
                    continue
                # knob vs front LEDs: LED_CHG(-45.5,-24.8), LED_FULL(-45.5,-29.0), LED_REC(33.27,30.0) with r=2.8 lens ring
                for lx, ly in [(-45.5, -24.8), (-45.5, -29.0), (33.27, 30.0)]:
                    if math.hypot(xd - lx, yd - ly) < rknob + 2.6 + 1.0:
                        continue
                body = transform_rect(body_loc, ox, oy, deg)
                pads = get_pads_abs(pads_loc, ox, oy, deg)
                slots = []
                for sx, sy in [(-5.5, -7.5), (5.5, -7.5)]:
                    dx, dy = rot(sx, sy, deg)
                    w, h = (2.2, 3.0) if deg % 180 == 0 else (3.0, 2.2)
                    slots.append((sx, round(ox + dx, 3), round(oy + dy, 3), w / 2, h / 2))
                sleeve = (shx - 3.6, shy - 3.6, shx + 3.6, shy + 3.6)
                out.append({'ox': ox, 'oy': oy, 'deg': deg, 'pads': pads, 'bodies': [(body, 11.9), (sleeve, 21.9)],
                            'channels': [], 'npths': slots, 'shaft_dev': (round(xd, 3), round(yd, 3))})
    return out


def gen_jbat(step=5):
    out = []
    # anchor by body center: use ox,oy = pad1 position
    pads_loc = [('1', 0, 0, 1.2, 1.75, 0.375), ('2', 2.0, 0, 1.2, 1.75, 0.375)]
    for deg in [0, 90, 180, 270]:
        for ox10 in range(-470, 471, step):
            for oy10 in range(-305, 306, step):
                ox, oy = ox10 / 10, oy10 / 10
                body = transform_rect((-1.95, -1.35, 3.95, 6.25), ox, oy, deg)
                if body[0] < -48 or body[2] > 48 or body[1] < -31.4 or body[3] > 31.4:
                    continue
                pads = get_pads_abs(pads_loc, ox, oy, deg)
                ch = transform_rect((-1.8, 5.8, 3.8, 15.5), ox, oy, deg)
                out.append({'ox': ox, 'oy': oy, 'deg': deg, 'pads': pads, 'bodies': [(body, 13.1)],
                            'channels': [ch], 'npths': []})
    return out


def gen_esp32():
    out = []
    # ESP32-S3-WROOM-1 local pads (load from geo json)
    geo = json.load(open(r'D:/prowork/2026-12-29-20-39-26/scripts/fp_geometry_full.json'))
    raw_pads = [p for p in geo['RF_Module:ESP32-S3-WROOM-1']['pads'] if p['num'] not in ('', '41')]
    for deg in [0, 90, 180, 270]:
        for cx10 in range(-380, 381, 10):
            for cy10 in range(-270, 271, 10):
                cx, cy = cx10 / 10, cy10 / 10
                body = transform_rect((-9.0, -12.75, 9.0, 12.75), cx, cy, deg)
                if body[0] < -48.6 or body[2] > 48.6 or body[1] < -31.6 or body[3] > 31.6:
                    continue
                pads = []
                for p in raw_pads:
                    dx, dy = rot(p['x'], p['y'], deg)
                    hw, hh = (p['w']/2, p['h']/2) if deg % 180 == 0 else (p['h']/2, p['w']/2)
                    pads.append((p['num'], round(cx + dx, 4), round(cy + dy, 4), hw, hh, 0.0, 'smd'))
                ko = transform_rect((-20.0, -27.75, 20.0, -6.75), cx, cy, deg)  # 40mm x 21mm antenna keepout around antenna end y=-12.75 (local antenna end at y=-12.75? module spans y -12.75..12.75; antenna is on y=-12.75 side!)
                out.append({'ox': cx, 'oy': cy, 'deg': deg, 'pads': pads, 'bodies': [(body, 10.8)], 'channels': [],
                            'npths': [], 'ko': ko, 'body': body})
    return out


def main():
    obs = Obstacles()

    # Pre-filter static valid candidates (against fixed only)
    ep_c = [c for c in gen_ph(8, 'H') if validate(c, obs)]
    mp_c = [c for c in gen_ph(7, 'H') if validate(c, obs)]
    ec_c = [c for c in gen_ec11() if validate(c, obs)]
    bt_c = [c for c in gen_ph(3, 'V') if validate(c, obs)]
    jb_c = [c for c in gen_jbat() if validate(c, obs)]
    esp_c = [c for c in gen_esp32() if validate(c, obs, is_esp32=True)]
    print('static valid counts: EP', len(ep_c), 'MIC', len(mp_c), 'EC', len(ec_c), 'BOOT', len(bt_c), 'JBAT', len(jb_c), 'ESP', len(esp_c))

    # Sort by preferences
    def mean_xy(c):
        xs = [p[1] for p in c['pads']]; ys = [p[2] for p in c['pads']]
        return sum(xs)/len(xs), sum(ys)/len(ys)

    ec_c.sort(key=lambda c: -abs(c['shaft_dev'][0] - 23.0) * 1.2 - abs(c['shaft_dev'][1] - (-22.0)) * 1.2)
    ep_c.sort(key=lambda c: -math.hypot(mean_xy(c)[0] - 24.0, mean_xy(c)[1] - (-6.0)))
    mp_c.sort(key=lambda c: -min(math.hypot(mean_xy(c)[0] - (-6.0), mean_xy(c)[1] - (-26.0)),
                                 math.hypot(mean_xy(c)[0] - 24.0, mean_xy(c)[1] - (-26.0))))
    jb_c.sort(key=lambda c: -math.hypot(mean_xy(c)[0] - 20.0, mean_xy(c)[1] - 25.0))
    bt_c.sort(key=lambda c: -math.hypot(mean_xy(c)[0] - (-35.0), mean_xy(c)[1] - (-29.0)))
    # ESP prefer center-top-left open area away from busy right side, antenna keepout mostly off board:
    esp_c.sort(key=lambda c: (-abs(mean_xy(c)[0] + 20.0) * 0.5 - abs(mean_xy(c)[1] - (-15.0)) * 0.5))

    print('after sort tops:', [(c['ox'], c['oy'], c['deg']) for c in ec_c[:5]])

    # Limit candidate pools per branch to keep search bounded
    ec_pool = ec_c[:120]
    ep_pool = ep_c[:150]
    mp_pool = mp_c[:150]
    jb_pool = jb_c[:120]
    bt_pool = bt_c[:120]
    esp_pool = esp_c[:120]

    import time
    t0 = time.time()
    sol = {}

    def dfs(stage):
        if time.time() - t0 > 90:
            return False
        if stage == 6:
            # try place 4 mounting holes greedily on perimeter
            mh = []
            # perimeter candidates on 2mm grid where screw boss circle r=3.4 is free of bodies/pads/channels
            cands_mh = []
            for mx in range(-46, 47, 2):
                for my in range(-30, 31, 2):
                    # near board edge (within 8mm) preferred
                    edge_d = min(mx + 49, 49 - mx, my + 32, 32 - my)
                    if edge_d > 7.5 or edge_d < 3.5:
                        continue
                    r_hole = 1.25  # NPTH 2.5
                    b = (mx - 2.4, my - 2.4, mx + 2.4, my + 2.4)  # keep pads 1.15mm away from hole edge
                    if rect_gap_vec(np.array([b]), np.array([CUT, P1N]))[0][0] < 1.0:
                        continue
                    if np.any(gap_vec(np.array([b]), obs.pad_rects, 0.0)) or np.any(gap_vec(np.array([b]), obs.body_boxes, 0.4)) or np.any(gap_vec(np.array([b]), obs.channels, 0.0)) or np.any(gap_vec(np.array([b]), obs.slots, 0.0)):
                        continue
                    for hx, hy, hr in NPTH:
                        if math.hypot(mx - hx, my - hy) < hr + 5.0:
                            continue
                    for ux, uy, ur in USLOTS:
                        if math.hypot(mx - ux, my - uy) < ur + 4.5:
                            continue
                    # keep antenna keepout free of metal screws! (important RF rule)
                    if obs.esp32_ko:
                        if overlap_vec(np.array([b]), np.array([obs.esp32_ko])):
                            continue
                    cands_mh.append((edge_d, mx, my))
            # spread out the 4 corners: pick one near each corner quadrant
            quads = [[], [], [], []]
            for d, mx, my in cands_mh:
                qi = (0 if mx < 0 else 1) + (0 if my < 0 else 2)
                quads[qi].append((d, mx, my))
            if any(len(q) == 0 for q in quads):
                return False
            # pick closest to corner in each quad
            chosen = []
            for qi, q in enumerate(quads):
                q.sort(key=lambda t: (abs(t[1]) * -1 + abs(t[2]) * -1))
                # sort by closeness to corner (-46,-30) etc
                sx = -46 if qi % 2 == 0 else 46
                sy = -29 if qi < 2 else 29
                q.sort(key=lambda t: math.hypot(t[1] - sx, t[2] - sy))
                # check pairwise distance >= 30mm
                for pick in q:
                    if all(math.hypot(pick[1] - c[0], pick[2] - c[1]) > 30 for c in chosen):
                        chosen.append((pick[1], pick[2]))
                        break
            if len(chosen) < 4:
                return False
            sol['mount_holes'] = chosen
            return True

        pool = [ec_pool, ep_pool, mp_pool, jb_pool, bt_pool, esp_pool][stage]
        names = ['EC11', 'J_EPD', 'J_MIC', 'J_BAT', 'J_BOOT', 'ESP32'][stage]
        is_esp = (names == 'ESP32')
        count = 0
        for c in pool:
            if validate(c, obs, is_esp32=is_esp):
                snap = obs.snapshot()
                apply_cand(c, obs)
                sol[names] = c
                if dfs(stage + 1):
                    return True
                obs.restore(snap)
                del sol[names]
                count += 1
                max_try = [30, 40, 40, 30, 30, 120][stage]
                if count >= max_try:
                    break
        return False

    # Order stages: EC11 first (tightest), then JBAT, EPD, MIC, BOOT, ESP32? Let's reorder pools dynamically
    # We defined pools in order [ec, ep, mp, jb, bt, esp] -> use order EC, J_BAT, J_EPD, J_MIC, J_BOOT, ESP
    order = [0, 3, 1, 2, 4, 5]
    pool_map = [ec_pool, jb_pool, ep_pool, mp_pool, bt_pool, esp_pool]
    names_map = ['EC11', 'J_BAT', 'J_EPD', 'J_MIC', 'J_BOOT', 'ESP32']

    def run_stage(idx):
        if time.time() - t0 > 100:
            return False
        if idx == 6:
            # mounting holes as above
            cands_mh = []
            for mx in range(-46, 47, 2):
                for my in range(-30, 31, 2):
                    edge_d = min(mx + 49, 49 - mx, my + 32, 32 - my)
                    if edge_d > 7.5 or edge_d < 3.2:
                        continue
                    b = (mx - 2.3, my - 2.3, mx + 2.3, my + 2.3)
                    if rect_gap_vec(np.array([b]), np.array([CUT, P1N]))[0][0] < 1.0:
                        continue
                    if np.any(gap_vec(np.array([b]), obs.pad_rects, 0.0)) or np.any(gap_vec(np.array([b]), obs.body_boxes, 0.4)) or np.any(gap_vec(np.array([b]), obs.channels, 0.0)) or np.any(gap_vec(np.array([b]), obs.slots, 0.0)):
                        continue
                    for hx, hy, hr in NPTH:
                        if math.hypot(mx - hx, my - hy) < hr + 5.0:
                            continue
                    for ux, uy, ur in USLOTS:
                        if math.hypot(mx - ux, my - uy) < ur + 4.5:
                            continue
                    if obs.esp32_ko and overlap_vec(np.array([b]), np.array([obs.esp32_ko])):
                        continue
                    cands_mh.append((mx, my))
            chosen = []
            for sx, sy in [(-45, -29), (45, -29), (-45, 29), (45, 29)]:
                cand_sorted = sorted(cands_mh, key=lambda p: math.hypot(p[0] - sx, p[1] - sy))
                for p in cand_sorted:
                    if all(math.hypot(p[0] - c[0], p[1] - c[1]) > 25 for c in chosen):
                        chosen.append(p)
                        break
            if len(chosen) < 4:
                return False
            sol['mount_holes'] = chosen
            return True

        pool = pool_map[idx]
        name = names_map[idx]
        is_esp = (name == 'ESP32')
        tried = 0
        max_try = [35, 40, 50, 50, 40, 160][idx]
        for c in pool:
            if validate(c, obs, is_esp32=is_esp):
                snap = obs.snapshot()
                apply_cand(c, obs)
                sol[name] = c
                if run_stage(idx + 1):
                    return True
                obs.restore(snap)
                del sol[name]
                tried += 1
                if tried >= max_try:
                    break
        return False

    ok = run_stage(0)
    print('search ok =', ok, 'time =', round(time.time() - t0, 2), 's')
    if not ok:
        return False

    out = {'mount_holes': sol['mount_holes']}
    for name in ['EC11', 'J_BAT', 'J_EPD', 'J_MIC', 'J_BOOT', 'ESP32']:
        c = sol[name]
        out[name] = {
            'ox': c['ox'], 'oy': c['oy'], 'deg': c['deg'],
            'pads': [(p[0], round(p[1], 4), round(p[2], 4)) for p in c['pads']],
        }
        if 'shaft_dev' in c:
            out[name]['shaft_dev'] = c['shaft_dev']
        if name == 'ESP32':
            out[name]['ko'] = [round(v, 3) for v in c['ko']]
            out[name]['body'] = [round(v, 3) for v in c['body']]
    json.dump(out, open(r'D:/prowork/2026-12-29-20-39-26/scripts/tht_solution.json', 'w'), indent=2)
    print(json.dumps(out, indent=1))
    return True


if __name__ == '__main__':
    main()
