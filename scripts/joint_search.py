"""Randomized multi-start joint placement solver for InkMate mainboard large components.
Outputs scripts/tht_solution.json and a visual verification map PNG.
"""
import json
import math
import random
import time
import numpy as np
from PIL import Image, ImageDraw

# --- constants (KiCad local coords: X_k = X_d, Y_k = -Y_d) ---
BX0, BX1, BY0, BY1 = -49.0, 49.0, -32.0, 32.0
CUT = (-40.5, -5.5, 13.5, 29.5)
P1N = (29.5, -21.0, 50.5, 2.0)     # expanded P1 notch
NPTH = np.array([(37.6, -25.55, 3.0), (37.6, 7.55, 3.0)])
USLOTS = [(-47.1, -25.55, 3.4), (-47.1, 7.55, 3.4)]
USLOT_RECTS = np.array([(-49.5, u[1] - u[2], u[0], u[1] + u[2]) for u in USLOTS])

# Screen back boxes in KiCad (x0,y0,x1,y1,z_bottom); pure 0805 have z_bot 10.85
SCREEN_SMD = [
    (-25.6, -15.6, -20.0, -11.2, 8.2),     # inductor (avoid ALL)
    (-26.5, -11.0, -19.9, -1.4, 9.5),      # 3 diodes
    (-31.8, -16.4, -27.9, -13.0, 10.4),    # SOT near inductor
    (-36.75, -16.3, -32.75, -0.95, 10.85), # 0805 col (pure)
    (-31.7, -12.65, -28.4, -0.95, 10.85),  # 0805 col (pure)
    (-45.6, -15.5, -39.0, 1.0, 9.6),       # J2 FPC
    (10.2, -12.2, 22.3, -0.3, 10.4),       # LMID SOT cluster
    (-1.75, -11.2, 6.95, -3.8, 10.5),      # TSSOP
    (-1.7, -3.2, 6.0, -1.1, 10.85),        # 2 caps (0805)
    (-13.35, -12.3, -7.9, -10.3, 10.85),   # BS 0805
]
SCR_PCB = (-49.5, -28.0, 40.0, 10.0)
P1_VOL = (31.5, -20.6, 48.5, 1.2)
WIN_DEV = (-35.3, -5.65, 31.9, 23.65)


def rot(x, y, deg):
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    return (x * c + y * s, -x * s + y * c)


def transform_rect(r, ox, oy, deg):
    pts = [rot(x, y, deg) for x, y in [(r[0], r[1]), (r[2], r[1]), (r[2], r[3]), (r[0], r[3])]]
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    return (round(ox + min(xs), 4), round(oy + min(ys), 4), round(ox + max(xs), 4), round(oy + max(ys), 4))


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
    return np.array([[p[1] - p[3], p[2] - p[4], p[1] + p[3], p[2] + p[4]] for p in pads], dtype=float)


def rect_gap_vec(a, b):
    a0, a1, a2, a3 = a[:, 0:1], a[:, 1:2], a[:, 2:3], a[:, 3:4]
    b0, b1, b2, b3 = b[:, 0], b[:, 1], b[:, 2], b[:, 3]
    dx = np.maximum(np.maximum(a0 - b2, b0 - a2), 0.0)
    dy = np.maximum(np.maximum(a1 - b3, b1 - a3), 0.0)
    sep = np.hypot(dx, dy)
    overlap = np.minimum(np.minimum(a2, b2) - np.maximum(a0, b0), np.minimum(a3, b3) - np.maximum(a1, b1))
    return np.where(sep > 0, sep, -overlap)


def overlap_vec(a, b):
    return (np.minimum(a[:, 2:3], b[:, 2]) > np.maximum(a[:, 0:1], b[:, 0])) & \
           (np.minimum(a[:, 3:4], b[:, 3]) > np.maximum(a[:, 1:2], b[:, 1]))


def gap_vec(a, b, gap):
    if len(b) == 0:
        return np.zeros((len(a), 0), dtype=bool)
    b2 = np.column_stack([b[:, 0] - gap, b[:, 1] - gap, b[:, 2] + gap, b[:, 3] + gap])
    return overlap_vec(a, b2)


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
    return all(inside_shell_pt(x, y, margin) for x in (bbox[0], bbox[2]) for y in (bbox[1], bbox[3]))


def pads_valid_static(pr):
    ok = (pr[:, 0] >= BX0 + 0.6) & (pr[:, 2] <= BX1 - 0.6) & (pr[:, 1] >= BY0 + 0.6) & (pr[:, 3] <= BY1 - 0.6)
    for obs in (np.array([CUT]), np.array([P1N]), USLOT_RECTS):
        ok &= np.all(rect_gap_vec(pr, obs) >= 1.0, axis=1)
    for hx, hy, hr in NPTH:
        dx = np.maximum(np.maximum(pr[:, 0] - hx, hx - pr[:, 2]), 0.0)
        dy = np.maximum(np.maximum(pr[:, 1] - hy, hy - pr[:, 3]), 0.0)
        ok &= np.hypot(dx, dy) >= hr + 1.0
    return ok


# Fixed structural parts ------------------------------------------------------
def make_fixed():
    tf_loc = [('1', 0, 0, 0.60, 1.60, 0), ('2', -1.1, 0, 0.60, 1.60, 0), ('3', -2.2, 0, 0.60, 1.60, 0),
              ('4', -3.3, 0, 0.60, 1.60, 0), ('5', -4.4, 0, 0.60, 1.60, 0), ('6', -5.5, 0, 0.60, 1.60, 0),
              ('7', -6.6, 0, 0.60, 1.60, 0), ('8', -7.7, 0, 0.60, 1.60, 0), ('Cd', -8.8, 0, 0.60, 1.60, 0),
              ('9', -11.28, 1.01, 1.50, 1.50, 0), ('10', 4.61, 1.01, 1.60, 1.50, 0)]
    F = {
        'TF': {'ox': 31.30, 'oy': 15.81, 'deg': 90, 'pads': get_pads_abs(tf_loc, 31.30, 15.81, 90),
               'bodies': [(transform_rect((-10.565, 0.0, 4.185, 14.50), 31.30, 15.81, 90), 9.4),
                          (transform_rect((-8.69, 0.0, 2.31, 20.10), 31.30, 15.81, 90), 9.6)]},
        'SW_PWR': {'ox': -45.8, 'oy': 17.0, 'deg': -90,
                   'pads': get_pads_abs([('1', -2.5, 0, 1.7, 1.7, 0.45), ('2', 0, 0, 1.7, 1.7, 0.45), ('3', 2.5, 0, 1.7, 1.7, 0.45)], -45.8, 17.0, -90),
                   'bodies': [(transform_rect((-4.4, -1.95, 4.4, 1.95), -45.8, 17.0, -90), 10.9),
                              (transform_rect((-2.2, -1.0, 2.2, 1.0), -45.8, 17.0, -90), 13.9)]},
        'SW_REC': {'ox': 42.75, 'oy': -23.25, 'deg': 90,
                   'pads': get_pads_abs([('1', 0, 0, 2.0, 2.0, 0.55), ('1', 6.5, 0, 2.0, 2.0, 0.55),
                                         ('2', 0, 4.5, 2.0, 2.0, 0.55), ('2', 6.5, 4.5, 2.0, 2.0, 0.55)], 42.75, -23.25, 90),
                   'bodies': [(transform_rect((0.25, -0.75, 6.25, 5.25), 42.75, -23.25, 90), 14.4),
                              ((41.8, -28.7, 48.2, -24.3), 18.5)]},
        'LED_REC': {'ox': 32.0, 'oy': -30.0, 'deg': 0,
                    'pads': get_pads_abs([('1', 0, 0, 1.8, 1.8, 0.45), ('2', 2.54, 0, 1.8, 1.8, 0.45)], 32.0, -30.0, 0),
                    'bodies': [((31.8, -31.5, 34.74, -28.5), 14.6)]},
        'LED_CHG': {'ox': -45.5, 'oy': 26.07, 'deg': 90,
                    'pads': get_pads_abs([('1', 0, 0, 1.8, 1.8, 0.45), ('2', 2.54, 0, 1.8, 1.8, 0.45)], -45.5, 26.07, 90),
                    'bodies': [((-47.0, 23.2, -44.0, 26.37), 14.6)]},
        'LED_FULL': {'ox': -45.5, 'oy': 30.27, 'deg': 90,
                     'pads': get_pads_abs([('1', 0, 0, 1.8, 1.8, 0.45), ('2', 2.54, 0, 1.8, 1.8, 0.45)], -45.5, 30.27, 90),
                     'bodies': [((-47.0, 27.4, -44.0, 30.57), 14.6)]},
        'BUZ': {'ox': 45.3, 'oy': 5.6, 'deg': 90,
                'pads': get_pads_abs([('1', -2.5, 0, 1.8, 1.8, 0.45), ('2', 2.5, 0, 1.8, 1.8, 0.45)], 45.3, 5.6, 90),
                'bodies': [((40.8, 1.1, 49.8, 10.1), 12.9)]},
    }
    # sanity check fixed bodies do not hit screen SMD boxes (ZT check)
    for k, f in F.items():
        for b, zt in f['bodies']:
            for sx0, sy0, sx1, sy1, szb in SCREEN_SMD:
                if zt > szb - 0.2 and overlap_vec(np.array([b]), np.array([[sx0, sy0, sx1, sy1]])):
                    print('WARNING fixed body hits screen SMD:', k, b, zt, (sx0, sy0, sx1, sy1, szb))
    return F


FIXED = make_fixed()


def build_obs(fixed, mic_box, npth_extra=None):
    pad_r = np.vstack([pad_rects_array(f['pads']) for f in fixed.values()])
    body_b = np.array([b for f in fixed.values() for b, _ in f['bodies']], dtype=float)
    body_z = np.array([z for f in fixed.values() for _, z in f['bodies']], dtype=float)
    holes_r = list(NPTH)  # circles x,y,r
    if npth_extra:
        for x, y, r in npth_extra:
            holes_r.append((x, y, r))
    return {'pad_r': pad_r, 'body_b': body_b, 'body_z': body_z,
            'channels': np.zeros((0, 4)), 'slots': np.zeros((0, 4)),
            'mic_box': np.array([mic_box]), 'esp_ko': None, 'holes_r': np.array(holes_r, dtype=float)}


def validate(c, obs, is_esp=False, pad_gap=0.85):
    pr = pad_rects_array(c['pads'])
    if len(pr) == 0:
        return False
    # board bounds + CUT/P1N/USLOTS/NPTH + extra holes
    ok = (pr[:, 0] >= BX0 + 0.6) & (pr[:, 2] <= BX1 - 0.6) & (pr[:, 1] >= BY0 + 0.6) & (pr[:, 3] <= BY1 - 0.6)
    for o in (np.array([CUT]), np.array([P1N]), USLOT_RECTS):
        if np.any(np.all(rect_gap_vec(pr, o) >= 1.0, axis=1) == False):
            return False
    for hx, hy, hr in obs['holes_r']:
        dx = np.maximum(np.maximum(pr[:, 0] - hx, hx - pr[:, 2]), 0.0)
        dy = np.maximum(np.maximum(pr[:, 1] - hy, hy - pr[:, 3]), 0.0)
        if np.any(np.hypot(dx, dy) < hr + 1.0):
            return False
    if np.any(rect_gap_vec(pr, obs['pad_r']) < pad_gap):
        return False
    if len(obs['slots']) and np.any(rect_gap_vec(pr, obs['slots']) < 1.0):
        return False
    # New candidate internal non-same-number pads min gap (by footprint design fine; skip for same num)

    sl = np.array([[t[1], t[2], t[3], t[4]] for t in c.get('npths', [])], dtype=float).reshape(-1, 4)
    if len(sl):
        if np.any(sl[:, 0] < BX0 + 1.2) or np.any(sl[:, 2] > BX1 - 1.2) or np.any(sl[:, 1] < BY0 + 1.2) or np.any(sl[:, 3] > BY1 - 1.2):
            return False
        for o in (np.array([CUT]), np.array([P1N]), USLOT_RECTS):
            if np.any(rect_gap_vec(sl, o) < 1.2):
                return False
        for hx, hy, hr in obs['holes_r']:
            dx = np.maximum(np.maximum(sl[:, 0] - hx, hx - sl[:, 2]), 0.0)
            dy = np.maximum(np.maximum(sl[:, 1] - hy, hy - sl[:, 3]), 0.0)
            if np.any(np.hypot(dx, dy) < hr + 1.2):
                return False
        if len(obs['slots']) and np.any(rect_gap_vec(sl, obs['slots']) < 1.0):
            return False
        if np.any(gap_vec(sl, obs['pad_r'], 1.0)):
            return False

    for b, zt in c['bodies']:
        ba = np.array([b])
        if not bbox_in_shell(b, 0.6):
            return False
        if np.any(gap_vec(ba, obs['body_b'], 0.45)):
            return False
        if len(obs['channels']) and np.any(gap_vec(ba, obs['channels'], 0.25)):
            return False
        if len(obs['slots']) and np.any(gap_vec(ba, obs['slots'], 0.2)):
            return False
        for sx0, sy0, sx1, sy1, szb in SCREEN_SMD:
            if zt > szb - 0.2 and overlap_vec(ba, np.array([[sx0 - 0.15, sy0 - 0.15, sx1 + 0.15, sy1 + 0.15]])):
                return False
        if zt > 11.5 and overlap_vec(ba, np.array([SCR_PCB])):
            return False
        if overlap_vec(ba, np.array([P1_VOL])) or overlap_vec(ba, obs['mic_box']):
            return False
        if zt > 8.2 and overlap_vec(ba, np.array([CUT])):
            return False
        if np.any(gap_vec(ba, obs['pad_r'], 0.25)):
            return False
        if len(obs['slots']) and np.any(gap_vec(ba, obs['slots'], 0.2)):
            return False

    for ch in c.get('channels', []):
        ca = np.array([ch])
        if not bbox_in_shell(ch, 0.7):
            return False
        for sx0, sy0, sx1, sy1, szb in SCREEN_SMD:
            if overlap_vec(ca, np.array([[sx0 - 0.2, sy0 - 0.2, sx1 + 0.2, sy1 + 0.2]])):
                return False
        if overlap_vec(ca, np.array([P1_VOL])) or overlap_vec(ca, np.array([CUT])) or overlap_vec(ca, obs['mic_box']):
            return False
        # standoff holes keepout
        for hx, hy, hr in obs['holes_r']:
            dx = max(abs((ch[0] + ch[2]) / 2 - hx) - (ch[2] - ch[0]) / 2, 0)
            dy = max(abs((ch[1] + ch[3]) / 2 - hy) - (ch[3] - ch[1]) / 2, 0)
            if math.hypot(dx, dy) < hr + 0.8:
                return False
        if np.any(gap_vec(ca, obs['body_b'], 0.25)):
            return False
        if len(obs['channels']) and np.any(gap_vec(ca, obs['channels'], 0.35)):
            return False
        if len(obs['slots']) and np.any(gap_vec(ca, obs['slots'], 0.2)):
            return False

    if is_esp:
        ko = c.get('ko')
        if ko:
            ka = np.array([ko])
            # antenna keepout must avoid tall bodies, THT pads, channels inside board (clip ka to board rect)
            kb = np.array([[max(ka[0, 0], BX0), max(ka[0, 1], BY0), min(ka[0, 2], BX1), min(ka[0, 3], BY1)]])
            if kb[0, 2] > kb[0, 0] and kb[0, 3] > kb[0, 1]:
                if np.any(gap_vec(kb, obs['body_b'], 0.0)):
                    return False
                if np.any(gap_vec(kb, obs['pad_r'], 0.0)):
                    return False
                if len(obs['channels']) and np.any(gap_vec(kb, obs['channels'], 0.0)):
                    return False
                if len(obs['slots']) and np.any(gap_vec(kb, obs['slots'], 0.0)):
                    return False
        # module body must not sit over existing pads
        if np.any(gap_vec(np.array([c['body']]), obs['pad_r'], 0.25)):
            return False
    return True


def apply_cand(c, obs):
    pr = pad_rects_array(c['pads'])
    obs['pad_r'] = np.vstack([obs['pad_r'], pr])
    if c['bodies']:
        obs['body_b'] = np.vstack([obs['body_b'], np.array([b for b, _ in c['bodies']])])
        obs['body_z'] = np.concatenate([obs['body_z'], np.array([z for _, z in c['bodies']])])
    if c.get('channels'):
        obs['channels'] = np.vstack([obs['channels'], np.array(c['channels'])])
    if c.get('npths'):
        obs['slots'] = np.vstack([obs['slots'], np.array([[t[1], t[2], t[3], t[4]] for t in c['npths']], dtype=float)])
    if c.get('ko'):
        obs['esp_ko'] = c['ko']


# Candidate generators (1.0mm grid for speed, refine later if desired) -----------
def gen_ph(n, kind='H'):
    out = []
    pads_loc = [(str(k + 1), 0.0, k * 2.54, 1.7, 1.7, 0.5) for k in range(n)]
    span_y = (n - 1) * 2.54
    for deg in [0, 90, 180, 270]:
        body_loc = (-0.32, -0.635, 4.04, span_y + 0.635) if kind == 'H' else (-1.27, -1.27, 1.27, span_y + 1.27)
        for ox10 in range(-465, 466, 10):
            for oy10 in range(-300, 301, 10):
                ox, oy = ox10 / 10, oy10 / 10
                body = transform_rect(body_loc, ox, oy, deg)
                if body[0] < -48.4 or body[2] > 48.4 or body[1] < -31.4 or body[3] > 31.4:
                    continue
                pads = get_pads_abs(pads_loc, ox, oy, deg)
                if kind == 'H':
                    ch = transform_rect((2.0, -1.5, 14.5, span_y + 1.5), ox, oy, deg)
                    bodies, chans = [(body, 9.94)], [ch]
                else:
                    pin_env = transform_rect((-0.5, -0.5, 0.5, span_y + 0.5), ox, oy, deg)
                    bodies, chans = [(body, 9.94), (pin_env, 15.95)], []
                out.append({'ox': ox, 'oy': oy, 'deg': deg, 'pads': pads, 'bodies': bodies, 'channels': chans, 'npths': []})
    return out


def gen_ec11():
    out = []
    pads_loc = [('1', -2.5, 0, 2.0, 2.0, 0.5), ('2', 0, 0, 2.0, 2.0, 0.5), ('3', 2.5, 0, 2.0, 2.0, 0.5),
                ('4', -2.5, -14.5, 2.0, 2.0, 0.5), ('5', 2.5, -14.5, 2.0, 2.0, 0.5)]
    for deg in [0, 90, 180, 270]:
        sx_s, sy_s = rot(0, -7.5, deg)
        for ox10 in range(-430, 431, 10):
            for oy10 in range(-280, 281, 10):
                ox, oy = ox10 / 10, oy10 / 10
                shx, shy = ox + sx_s, oy + sy_s
                xd, yd = shx, -shy
                # shaft sleeve r=3.5 clears screen PCB device [-49.5,40]x[-10,28] by >=0.8
                ddx = max(-49.5 - xd, 0.0, xd - 40.0)
                ddy = max(-10.0 - yd, 0.0, yd - 28.0)
                if math.hypot(ddx, ddy) < 4.3:
                    continue
                rknob = 7.9
                # inside front shell R8 shrunk by 1.5mm -> half (50.5, 33.5), corner arc center (44,27), R=6.5
                if abs(xd) > 50.5 - rknob or abs(yd) > 33.5 - rknob:
                    continue
                if abs(xd) > 44.0 and abs(yd) > 27.0 and math.hypot(abs(xd) - 44.0, abs(yd) - 27.0) > 6.5 - rknob:
                    continue
                wx0, wy0, wx1, wy1 = WIN_DEV
                wdx = max(wx0 - xd, 0.0, xd - wx1)
                wdy = max(wy0 - yd, 0.0, yd - wy1)
                if math.hypot(wdx, wdy) < rknob + 1.5:
                    continue
                if math.hypot(xd - 45.0, yd - 26.5) < rknob + 4.6 + 1.2:
                    continue
                for lx, ly in [(-45.5, -24.8), (-45.5, -29.0), (33.27, 30.0)]:
                    if math.hypot(xd - lx, yd - ly) < rknob + 2.6 + 1.0:
                        continue
                body = transform_rect((-6.0, -13.5, 6.0, -1.5), ox, oy, deg)
                pads = get_pads_abs(pads_loc, ox, oy, deg)
                slots = []
                for sx, sy in [(-5.5, -7.5), (5.5, -7.5)]:
                    dx, dy = rot(sx, sy, deg)
                    w, h = (2.2, 3.0) if deg % 180 == 0 else (3.0, 2.2)
                    slots.append(('S', round(ox + dx, 3), round(oy + dy, 3), w / 2, h / 2))
                sleeve = (shx - 3.6, shy - 3.6, shx + 3.6, shy + 3.6)
                out.append({'ox': ox, 'oy': oy, 'deg': deg, 'pads': pads, 'bodies': [(body, 11.9), (sleeve, 21.9)],
                            'channels': [], 'npths': slots, 'shaft_dev': (round(xd, 3), round(yd, 3))})
    return out


def gen_jbat():
    out = []
    pads_loc = [('1', 0, 0, 1.2, 1.75, 0.375), ('2', 2.0, 0, 1.2, 1.75, 0.375)]
    for deg in [0, 90, 180, 270]:
        for ox10 in range(-470, 471, 10):
            for oy10 in range(-305, 306, 10):
                ox, oy = ox10 / 10, oy10 / 10
                body = transform_rect((-1.95, -1.35, 3.95, 6.25), ox, oy, deg)
                if body[0] < -48 or body[2] > 48 or body[1] < -31.4 or body[3] > 31.4:
                    continue
                pads = get_pads_abs(pads_loc, ox, oy, deg)
                ch = transform_rect((-1.8, 5.8, 3.8, 15.5), ox, oy, deg)
                out.append({'ox': ox, 'oy': oy, 'deg': deg, 'pads': pads, 'bodies': [(body, 13.1)],
                            'channels': [ch], 'npths': []})
    return out


ESP_GEO = json.load(open(r'D:/prowork/2026-12-29-20-39-26/scripts/fp_geometry_full.json'))['RF_Module:ESP32-S3-WROOM-1']['pads']
ESP_RAW_PADS = [p for p in ESP_GEO if p['num'] not in ('', '41')]


def gen_esp32():
    out = []
    for deg in [0, 90, 180, 270]:
        for cx10 in range(-380, 381, 10):
            for cy10 in range(-270, 271, 10):
                cx, cy = cx10 / 10, cy10 / 10
                body = transform_rect((-9.0, -12.75, 9.0, 12.75), cx, cy, deg)
                if body[0] < -48.6 or body[2] > 48.6 or body[1] < -31.6 or body[3] > 31.6:
                    continue
                pads = []
                for p in ESP_RAW_PADS:
                    dx, dy = rot(p['x'], p['y'], deg)
                    hw, hh = (p['w'] / 2, p['h'] / 2) if deg % 180 == 0 else (p['h'] / 2, p['w'] / 2)
                    pads.append((p['num'], round(cx + dx, 4), round(cy + dy, 4), hw, hh, 0.0, 'smd'))
                ko = transform_rect((-20.0, -27.75, 20.0, -6.75), cx, cy, deg)
                out.append({'ox': cx, 'oy': cy, 'deg': deg, 'pads': pads, 'bodies': [(body, 10.65)], 'channels': [],
                            'npths': [], 'ko': ko, 'body': body})
    return out


def place_wire_pads(obs, rng):
    # 4 wire pads at ~8mm spacing near back contacts (nuts device Y_d=27.5 -> KiCad Y=-27.5, X=-20,-12,-4,4)
    # Allow flexible positions on 1mm grid within radius 26mm of group center (-8,-27.5), horizontal or vertical 8mm pitch or compact 2x2? Single row of 4 spaced 8mm preferred for solder access, also allow 2 rows of 2.
    cands = []
    for pitch in [8.0, 6.0]:
        for ox in range(-36, 21, 2):
            for oy in range(-31, -12, 1):
                xs = [ox + i * pitch for i in range(4)]
                pads = []
                ok = True
                for i, px in enumerate(xs):
                    # pad Ø2.2 (hw=1.1) drill 1.0
                    pads.append(('1', float(px), float(oy), 1.1, 1.1, 0.5, 'tht'))
                c = {'pads': pads, 'bodies': [], 'channels': [], 'npths': []}
                if validate(c, obs, pad_gap=0.9):
                    # also keep wire pads away from MIC body region and each other (pitch>=6 ok), prefer closeness to nuts center (-8,-27.5)
                    mx = sum(p[1] for p in pads) / 4
                    d = math.hypot(mx - (-8.0), oy - (-27.5))
                    cands.append((d + rng.uniform(0, 12), c))
    cands.sort(key=lambda t: t[0])
    for _, c in cands[:400]:
        if validate(c, obs, pad_gap=0.9):
            apply_cand(c, obs)
            return c
    return None


def place_mount_holes(obs, rng):
    # choose 4 NPTH 2.5mm near 4 corners of board on solid area, avoiding antenna keepout and pads/bodies
    cands = []
    for mx in np.arange(-45.0, 45.1, 1.0):
        for my in np.arange(-29.0, 29.1, 1.0):
            mx, my = round(float(mx), 1), round(float(my), 1)
            # hole r=1.25; keep copper 1.2mm away -> reserve circle r=2.45; screw head Ø5.5 above board -> body circle r=3.0
            reserve = (mx - 2.45, my - 2.45, mx + 2.45, my + 2.45)
            ra = np.array([reserve])
            # inside board with hole edge >= 1.5mm from board edge -> mx in [-46.5,46.5], my in [-29.5,29.5] ok
            if mx - 1.25 < -47.5 or mx + 1.25 > 47.5 or my - 1.25 < -30.5 or my + 1.25 > 30.5:
                continue
            # distance to CUT, P1N >= 2.45+0.8
            from layout_planner import rect_gap_vec as _r
            for o in (np.array([CUT]), np.array([P1N]), USLOT_RECTS):
                if rect_gap_vec(ra, o)[0][0] < 2.4:
                    break
            else:
                if np.any(gap_vec(ra, obs['pad_r'], 0.0)) or np.any(gap_vec(ra, obs['body_b'], 0.6)) or np.any(gap_vec(ra, obs['channels'], 0.0)) or np.any(gap_vec(ra, obs['slots'], 0.0)):
                    continue
                ok_h = True
                for hx, hy, hr in obs['holes_r']:
                    if math.hypot(mx - hx, my - hy) < hr + 4.8:
                        ok_h = False
                if not ok_h:
                    continue
                if obs['esp_ko']:
                    # screw boss (r=3.0) must not enter antenna keepout
                    sb = (mx - 3.0, my - 3.0, mx + 3.0, my + 3.0)
                    if overlap_vec(np.array([sb]), np.array([obs['esp_ko']])):
                        continue
                    # also keep out of MIC module box
                    if overlap_vec(np.array([sb]), obs['mic_box']):
                        continue
                cands.append((mx, my))
    # pick 4 corners spread far apart
    chosen = []
    corners = [(-44, -28), (44, -28), (-44, 28), (44, 28)]
    rng.shuffle(corners)
    for cx, cy in corners:
        near = sorted(cands, key=lambda p: math.hypot(p[0] - cx, p[1] - cy) + rng.uniform(0, 5))
        for p in near:
            if all(math.hypot(p[0] - q[0], p[1] - q[1]) >= 24.0 for q in chosen):
                chosen.append(p)
                break
    return chosen if len(chosen) == 4 else None


def run():
    rng = random.Random(20261229)
    t0 = time.time()

    # Pre-generate pools and filter static valid against base fixed (without MIC)
    print('generating pools...')
    pools_all = {
        'EC11': gen_ec11(),
        'J_EPD': gen_ph(8, 'H'),
        'J_MIC': gen_ph(7, 'H'),
        'J_BAT': gen_jbat(),
        'J_BOOT': gen_ph(3, 'V'),
        'ESP32': gen_esp32(),
    }
    print('raw pools:', {k: len(v) for k, v in pools_all.items()})

    # MIC position options: center X_d = Xc, module KiCad box X[Xc-9, Xc+9], Y[-32.9, -20.9]
    mic_xc_options = [-21.0, -25.0, -16.0, 20.0, 24.0, 14.0]

    for trial in range(60):
        xc = mic_xc_options[trial % len(mic_xc_options)]
        mic_box = (xc - 9.6, -33.0, xc + 9.6, -20.5)
        # check MIC module body does not overlap fixed bodies/pads
        obs0 = build_obs(FIXED, mic_box)
        # MIC body vs fixed body/pad overlap check
        mb = np.array([mic_box])
        if np.any(gap_vec(mb, obs0['body_b'], 0.4)) or np.any(gap_vec(mb, obs0['pad_r'], 0.4)):
            continue
        # also MIC module vs screen SMD boxes (module chip top Z=11.3 -> must avoid boxes with z_bot<11.5)
        if any(overlap_vec(mb, np.array([[sx0, sy0, sx1, sy1]])) for sx0, sy0, sx1, sy1, _ in SCREEN_SMD):
            continue

        # static valid pools for this MIC
        sv = {}
        for k, lst in pools_all.items():
            obs_s = build_obs(FIXED, mic_box)
            sv[k] = [c for c in lst if validate(c, obs_s, is_esp=(k == 'ESP32'))]
        if trial % 6 == 0:
            print(f'trial {trial} MIC xc={xc} static valid:', {k: len(v) for k, v in sv.items()})

        # DFS with randomized candidate order weighted by preference
        # Stage order: ESP32 (biggest), EC11, J_EPD, J_BAT, J_MIC, J_BOOT
        order = ['ESP32', 'EC11', 'J_EPD', 'J_BAT', 'J_MIC', 'J_BOOT']
        max_tries_per_level = [18, 25, 25, 25, 25, 20]

        def pref_score(name, c):
            mx = sum(p[1] for p in c['pads']) / len(c['pads'])
            my = sum(p[2] for p in c['pads']) / len(c['pads'])
            if name == 'ESP32':
                # antenna keepout inside board area minimized -> antenna pointing outward/off edge preferred
                ko = c['ko']
                ix0, iy0 = max(ko[0], BX0), max(ko[1], BY0)
                ix1, iy1 = min(ko[2], BX1), min(ko[3], BY1)
                ka_in = max(0, ix1 - ix0) * max(0, iy1 - iy0)
                return -ka_in * 0.5 - abs(mx) * 0.5 - abs(my + 15.0) * 0.3
            if name == 'EC11':
                xd, yd = c['shaft_dev']
                return -abs(xd - 23.0) * 1.2 - abs(yd - (-22.0)) * 1.2
            if name == 'J_EPD':
                return -math.hypot(mx - 25.0, my - (-4.0))
            if name == 'J_MIC':
                # near MIC module (xc, -27)
                return -min(math.hypot(mx - (xc - 15), my - (-26.0)), math.hypot(mx - (xc + 15), my - (-26.0)))
            if name == 'J_BAT':
                return -math.hypot(mx - 19.0, my - 20.0)
            return -math.hypot(mx - (-35.0), my - (-29.0))

        # shuffle with random jitter on score each restart
        def dfs(idx, obs, chosen):
            if time.time() - t0 > 150:
                return None
            if idx == len(order):
                # wire pads
                wp_obs = obs
                wp_snap = (wp_obs['pad_r'].copy(), wp_obs['body_b'].copy(), wp_obs['body_z'].copy(),
                           wp_obs['channels'].copy(), wp_obs['slots'].copy(), wp_obs['esp_ko'])
                wp = place_wire_pads(wp_obs, rng)
                if wp is None:
                    wp_obs['pad_r'], wp_obs['body_b'], wp_obs['body_z'], wp_obs['channels'], wp_obs['slots'], wp_obs['esp_ko'] = wp_snap
                    return None
                mh = place_mount_holes(wp_obs, rng)
                if mh is None:
                    wp_obs['pad_r'], wp_obs['body_b'], wp_obs['body_z'], wp_obs['channels'], wp_obs['slots'], wp_obs['esp_ko'] = wp_snap
                    return None
                return dict(chosen), wp, mh, xc

            name = order[idx]
            pool = sv[name]
            scored = [(pref_score(name, c) + rng.uniform(0, 18.0), i, c) for i, c in enumerate(pool)]
            scored.sort(key=lambda t: -t[0])
            # take top candidates without repeating same rounded position too much
            tried = 0
            seen_sig = set()
            for _, _, c in scored:
                sig = (c['ox'], c['oy'], c['deg'])
                if sig in seen_sig:
                    continue
                seen_sig.add(sig)
                if validate(c, obs, is_esp=(name == 'ESP32')):
                    # snapshot arrays by reference replacement (apply_cand replaces arrays with new vstack objects!)
                    snap = {k: obs[k] for k in ('pad_r', 'body_b', 'body_z', 'channels', 'slots')}
                    snap_ko = obs['esp_ko']
                    apply_cand(c, obs)
                    chosen[name] = c
                    r = dfs(idx + 1, obs, chosen)
                    if r is not None:
                        return r
                    # restore (note arrays replaced, so restoring references works!)
                    obs['pad_r'], obs['body_b'], obs['body_z'] = snap['pad_r'], snap['body_b'], snap['body_z']
                    obs['channels'], obs['slots'], obs['esp_ko'] = snap['channels'], snap['slots'], snap_ko
                    del chosen[name]
                    tried += 1
                    if tried >= max_tries_per_level[idx]:
                        break
            return None

        res = dfs(0, obs0, {})
        if res is not None:
            chosen, wp, mh, xc = res
            print(f'SUCCESS on trial {trial} (MIC xc={xc}) in {time.time()-t0:.1f}s!')
            # pack wire pads and mic info
            wire_xs = sorted(set(round(p[1], 2) for p in wp['pads']))
            wire_y = wp['pads'][0][2]
            # map order of pads left-to-right: assign nets later based on x order
            out = {
                'mic': {'xc_dev': xc, 'module_box_k': list(mic_box),
                        'duct_box_k': [xc - 6.0, -32.3, xc + 6.0, -22.5]},
                'wire_pads': {'xs': wire_xs, 'y': wire_y},
                'mount_holes': mh,
            }
            for name in order:
                c = chosen[name]
                out[name] = {
                    'ox': c['ox'], 'oy': c['oy'], 'deg': c['deg'],
                    'pads': [(p[0], p[1], p[2]) for p in c['pads']],
                }
                if 'shaft_dev' in c:
                    out[name]['shaft_dev'] = list(c['shaft_dev'])
                if name == 'ESP32':
                    out[name]['ko'] = list(c['ko'])
                    out[name]['body'] = list(c['body'])
            # include fixed too
            for name, f in FIXED.items():
                out[name] = {'ox': f['ox'], 'oy': f['oy'], 'deg': f['deg'], 'fixed': True,
                             'pads': [(p[0], p[1], p[2]) for p in f['pads']]}
            json.dump(out, open(r'D:/prowork/2026-12-29-20-39-26/scripts/tht_solution.json', 'w'), indent=2)
            plot_solution(out)
            print(json.dumps({k: (v if k == 'mount_holes' else {kk: v[kk] for kk in v if kk != 'pads'}) for k, v in out.items() if isinstance(v, dict)}, ensure_ascii=False, indent=1))
            return out
    print('FAILED to find solution within time budget')
    return None


def plot_solution(out):
    S = 14
    W, H = int(110 * S), int(78 * S)
    im = Image.new('RGB', (W, H), (245, 245, 245))
    d = ImageDraw.Draw(im)

    def px(x, y):
        return ((x + 55) * S, (y + 38) * S)

    def rect(r, fill=None, outline=None, w=2):
        d.rectangle([px(r[0], r[1]), px(r[2], r[3])], fill=fill, outline=outline, width=w)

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
        rect((x0, y0, x1, y1), fill=(255, 215, 185), outline=(220, 130, 0), w=1)
    rect(SCR_PCB, outline=(80, 140, 255), w=1)

    mic = out['mic']
    rect(mic['module_box_k'], fill=(255, 240, 160), outline=(160, 130, 0), w=2)
    d.text(px(mic['module_box_k'][0] + 2, mic['module_box_k'][1] + 3), 'MIC', fill=(100, 70, 0))

    colors = {'ESP32': (150, 200, 255), 'EC11': (255, 170, 200), 'J_EPD': (190, 255, 190),
              'J_MIC': (200, 230, 255), 'J_BAT': (255, 230, 170), 'J_BOOT': (220, 200, 255)}
    for k, c in colors.items():
        pads = out[k]['pads']
        xs = [p[1] for p in pads]; ys = [p[2] for p in pads]
        body = None
        # draw body bbox from ox,oy known? approximate via pads bbox + margin
        for p in pads:
            pr = (p[1] - 0.9, p[2] - 0.9, p[1] + 0.9, p[2] + 0.9)
            rect(pr, fill=(200, 30, 30), outline=(100, 0, 0), w=1)
        cx, cy = sum(xs) / len(xs), sum(ys) / len(ys)
        d.text(px(cx - 4, cy - 2), f"{k}({out[k]['ox']},{out[k]['oy']},{out[k]['deg']})", fill=(0, 0, 150))

    for mx, my in out['mount_holes']:
        d.ellipse([px(mx - 1.25, my - 1.25), px(mx + 1.25, my + 1.25)], fill=(255, 255, 255), outline=(0, 0, 0), width=3)
    if 'ko' in out.get('ESP32', {}):
        ko = out['ESP32']['ko']
        d.rectangle([px(max(ko[0], -49), max(ko[1], -32)), px(min(ko[2], 49), min(ko[3], 32))], outline=(255, 0, 255), width=3)

    for k, f in FIXED.items():
        for p in f['pads']:
            rect((p[1] - p[3], p[2] - p[4], p[1] + p[3], p[2] + p[4]), fill=(180, 40, 40), outline=(90, 0, 0), w=1)
        for b, _ in f['bodies']:
            d.rectangle([px(b[0], b[1]), px(b[2], b[3])], outline=(120, 80, 180), width=2)

    for x in out['wire_pads']['xs']:
        y = out['wire_pads']['y']
        d.ellipse([px(x - 1.1, y - 1.1), px(x + 1.1, y + 1.1)], fill=(230, 180, 40), outline=(120, 80, 0))

    im.save(r'D:/prowork/2026-12-29-20-39-26/.research/tht_solution_map.png')
    print('saved map to .research/tht_solution_map.png')


if __name__ == '__main__':
    run()
