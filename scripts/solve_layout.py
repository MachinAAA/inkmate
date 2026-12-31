"""Complete joint placement DFS with 0.5mm grid & fast prefilter for InkMate mainboard."""
import json
import math
import random
import time
import numpy as np
import sys

sys.path.insert(0, r'D:/prowork/2026-12-29-20-39-26/scripts')
import joint_search as js

BX0, BX1, BY0, BY1 = -49.0, 49.0, -32.0, 32.0
CUT, P1N = js.CUT, js.P1N
USLOT_RECTS = js.USLOT_RECTS
NPTH_LIST = [(37.6, -25.55, 3.0), (37.6, 7.55, 3.0)]
SCREEN_SMD = js.SCREEN_SMD
SCR_PCB = js.SCR_PCB
P1_VOL = js.P1_VOL

FIXED_PAD_RECTS = np.vstack([js.pad_rects_array(f['pads']) for f in js.FIXED.values()])
FIXED_BODY_BOX = np.array([b for f in js.FIXED.values() for b, _ in f['bodies']], dtype=float)
FIXED_BODY_Z = np.array([z for f in js.FIXED.values() for _, z in f['bodies']], dtype=float)


def rot(x, y, deg):
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    return (x * c + y * s, -x * s + y * c)


def transform_rect(r, ox, oy, deg):
    pts = [rot(x, y, deg) for x, y in [(r[0], r[1]), (r[2], r[1]), (r[2], r[3]), (r[0], r[3])]]
    xs = [p[0] for p in pts]; ys = [p[1] for p in pts]
    return (round(ox + min(xs), 4), round(oy + min(ys), 4), round(ox + max(xs), 4), round(oy + max(ys), 4))


def get_pads_abs(pads_local, ox, oy, deg):
    out = []
    for p in pads_local:
        num, lx, ly, w, h, dr = p[:6]
        dx, dy = rot(lx, ly, deg)
        hw, hh = (w / 2, h / 2) if (deg % 180 == 0) else (h / 2, w / 2)
        out.append((num, round(ox + dx, 4), round(oy + dy, 4), hw, hh, dr, 'tht'))
    return out


def fast_static_check(pr):
    # pr: list of (x0,y0,x1,y1) floats. Pure python fast check vs board & cutouts.
    x_min = min(r[0] for r in pr); x_max = max(r[2] for r in pr)
    y_min = min(r[1] for r in pr); y_max = max(r[3] for r in pr)
    if x_min < BX0 + 0.6 or x_max > BX1 - 0.6 or y_min < BY0 + 0.6 or y_max > BY1 - 0.6:
        return False
    for r in pr:
        x0, y0, x1, y1 = r
        # CUT rect gap >= 1.0
        dx = max(CUT[0] - x1, x0 - CUT[2], 0.0); dy = max(CUT[1] - y1, y0 - CUT[3], 0.0)
        if dx == 0 and dy == 0: return False
        if math.hypot(dx, dy) < 1.0: return False
        # P1N
        dx = max(P1N[0] - x1, x0 - P1N[2], 0.0); dy = max(P1N[1] - y1, y0 - P1N[3], 0.0)
        if dx == 0 and dy == 0: return False
        if math.hypot(dx, dy) < 1.0: return False
        # NPTH circles
        for hx, hy, hr in NPTH_LIST:
            hdx = max(x0 - hx, hx - x1, 0.0); hdy = max(y0 - hy, hy - y1, 0.0)
            if math.hypot(hdx, hdy) < hr + 1.0: return False
    # USLOT rects
    for ur in USLOT_RECTS:
        for r in pr:
            dx = max(ur[0] - r[2], r[0] - ur[2], 0.0); dy = max(ur[1] - r[3], r[1] - ur[3], 0.0)
            if dx == 0 and dy == 0: return False
            if math.hypot(dx, dy) < 1.0: return False
    return True


def rects_gap(a, b, gap):
    # overlap of a and b inflated by gap (any overlap -> True)
    return not (a[2] + gap <= b[0] or b[2] + gap <= a[0] or a[3] + gap <= b[1] or b[3] + gap <= a[1])


class Ctx:
    def __init__(self, mic_box):
        self.mic_box = mic_box
        self.pad_r = FIXED_PAD_RECTS.copy()
        self.body_b = FIXED_BODY_BOX.copy()
        self.channels = np.zeros((0, 4))
        self.slots = np.zeros((0, 4))
        self.esp_ko = None
        self.esp_body = None

    def clone(self):
        c = Ctx.__new__(Ctx)
        c.esp_ko = self.esp_ko; c.esp_body = self.esp_body
        c.mic_box = self.mic_box
        c.pad_r = self.pad_r; c.body_b = self.body_b; c.channels = self.channels; c.slots = self.slots
        return c

    def apply(self, cand):
        pr = np.array([[p[1]-p[3], p[2]-p[4], p[1]+p[3], p[2]+p[4]] for p in cand['pads']], dtype=float)
        if len(pr):
            self.pad_r = np.vstack([self.pad_r, pr])
        if cand.get('bodies'):
            self.body_b = np.vstack([self.body_b, np.array([b for b, _ in cand['bodies']])])
        if cand.get('channels'):
            self.channels = np.vstack([self.channels, np.array(cand['channels'], dtype=float)])
        if cand.get('npths'):
            self.slots = np.vstack([self.slots, np.array([[t[1], t[2], t[3], t[4]] for t in cand['npths']], dtype=float)])

    def ok(self, cand, is_esp=False):
        pr = np.array([[p[1]-p[3], p[2]-p[4], p[1]+p[3], p[2]+p[4]] for p in cand['pads']], dtype=float)
        if len(pr):
            if np.any(js.rect_gap_vec(pr, self.pad_r) < 0.85): return False
            if len(self.slots) and np.any(js.rect_gap_vec(pr, self.slots) < 1.0): return False
            if len(self.channels) and np.any(js.gap_vec(pr, self.channels, 0.2)): return False

        sl = np.array([[t[1], t[2], t[3], t[4]] for t in cand.get('npths', [])], dtype=float).reshape(-1, 4)
        if len(sl):
            if np.any(sl[:, 0] < BX0 + 1.2) or np.any(sl[:, 2] > BX1 - 1.2) or np.any(sl[:, 1] < BY0 + 1.2) or np.any(sl[:, 3] > BY1 - 1.2):
                return False
            for o in (np.array([CUT]), np.array([P1N]), USLOT_RECTS):
                if np.any(js.rect_gap_vec(sl, o) < 1.2): return False
            for hx, hy, hr in NPTH_LIST:
                dx = np.maximum(np.maximum(sl[:, 0] - hx, hx - sl[:, 2]), 0.0)
                dy = np.maximum(np.maximum(sl[:, 1] - hy, hy - sl[:, 3]), 0.0)
                if np.any(np.hypot(dx, dy) < hr + 1.2): return False
            if len(self.slots) and np.any(js.rect_gap_vec(sl, self.slots) < 1.0): return False
            if np.any(js.gap_vec(sl, self.pad_r, 1.0)): return False

        mb = np.array([self.mic_box])
        for b, zt in cand['bodies']:
            ba = np.array([b])
            # inside shell
            hx = 50.5 - 0.6; hy = 33.5 - 0.6
            for px in (b[0], b[2]):
                for py in (b[1], b[3]):
                    if abs(px) > hx or abs(py) > hy: return False
                    if abs(px) > 44.0 and abs(py) > 27.0 and math.hypot(abs(px)-44.0, abs(py)-27.0) > (6.5 - 0.6):
                        return False
            if np.any(js.gap_vec(ba, self.body_b, 0.45)): return False
            if len(self.channels) and np.any(js.gap_vec(ba, self.channels, 0.25)): return False
            if len(self.slots) and np.any(js.gap_vec(ba, self.slots, 0.2)): return False
            for sx0, sy0, sx1, sy1, szb in SCREEN_SMD:
                if zt > szb - 0.2 and js.overlap_vec(ba, np.array([[sx0 - 0.15, sy0 - 0.15, sx1 + 0.15, sy1 + 0.15]])):
                    return False
            if zt > 11.5 and js.overlap_vec(ba, np.array([SCR_PCB])): return False
            if js.overlap_vec(ba, np.array([P1_VOL])) or js.overlap_vec(ba, mb): return False
            if zt > 8.2 and js.overlap_vec(ba, np.array([CUT])): return False
            if np.any(js.gap_vec(ba, self.pad_r, 0.25)): return False

        for ch in cand.get('channels', []):
            ca = np.array([ch])
            hx = 50.5 - 0.7; hy = 33.5 - 0.7
            for px in (ch[0], ch[2]):
                for py in (ch[1], ch[3]):
                    if abs(px) > hx or abs(py) > hy: return False
                    if abs(px) > 44.0 and abs(py) > 27.0 and math.hypot(abs(px)-44.0, abs(py)-27.0) > (6.5 - 0.7):
                        return False
            for sx0, sy0, sx1, sy1, szb in SCREEN_SMD:
                if js.overlap_vec(ca, np.array([[sx0 - 0.2, sy0 - 0.2, sx1 + 0.2, sy1 + 0.2]])): return False
            if js.overlap_vec(ca, np.array([P1_VOL])) or js.overlap_vec(ca, np.array([CUT])) or js.overlap_vec(ca, mb):
                return False
            for hx0, hy0, hr in NPTH_LIST:
                dx = max(abs((ch[0] + ch[2]) / 2 - hx0) - (ch[2] - ch[0]) / 2, 0)
                dy = max(abs((ch[1] + ch[3]) / 2 - hy0) - (ch[3] - ch[1]) / 2, 0)
                if math.hypot(dx, dy) < hr + 0.8: return False
            if np.any(js.gap_vec(ca, self.body_b, 0.25)): return False
            if len(self.channels) and np.any(js.gap_vec(ca, self.channels, 0.35)): return False
            if len(self.slots) and np.any(js.gap_vec(ca, self.slots, 0.2)): return False

        if is_esp:
            # module body vs own antenna keepout pads (own pads excluded from self.pad_r so ok)
            ko = c_ko = cand.get('ko')
            if ko:
                kb = np.array([[max(ko[0], BX0), max(ko[1], BY0), min(ko[2], BX1), min(ko[3], BY1)]])
                if kb[0, 2] > kb[0, 0] and kb[0, 3] > kb[0, 1]:
                    # only avoid fixed/mainboard THT bodies (tall >9.5) & channels & slots; pads (THT holes) avoid too
                    if np.any(js.gap_vec(kb, self.body_b, 0.0)): return False
                    if np.any(js.gap_vec(kb, self.pad_r, 0.0)): return False
                    if len(self.channels) and np.any(js.gap_vec(kb, self.channels, 0.0)): return False
                    if len(self.slots) and np.any(js.gap_vec(kb, self.slots, 0.0)): return False
            # module body must not cover existing THT pads (solder bumps)
            if np.any(js.gap_vec(np.array([cand['body']]), self.pad_r, 0.25)): return False
        return True


# Generators (0.5mm grid via step 5 in tenths) ---------------------------------
def gen_ec11_05():
    out = []
    pads_loc = [('1', -2.5, 0, 2.0, 2.0, 0.5), ('2', 0, 0, 2.0, 2.0, 0.5), ('3', 2.5, 0, 2.0, 2.0, 0.5),
                ('4', -2.5, -14.5, 2.0, 2.0, 0.5), ('5', 2.5, -14.5, 2.0, 2.0, 0.5)]
    WIN = (-35.3, -5.65, 31.9, 23.65)
    for deg in [0, 90, 180, 270]:
        sx_s, sy_s = rot(0, -7.5, deg)
        for ox5 in range(-430, 431, 5):
            ox = ox5 / 10.0
            for oy5 in range(-280, 281, 5):
                oy = oy5 / 10.0
                shx, shy = ox + sx_s, oy + sy_s
                xd, yd = shx, -shy
                ddx = max(-49.5 - xd, 0.0, xd - 40.0); ddy = max(-10.0 - yd, 0.0, yd - 28.0)
                if math.hypot(ddx, ddy) < 4.3: continue
                rknob = 7.9
                if abs(xd) > 50.5 - rknob or abs(yd) > 33.5 - rknob: continue
                if abs(xd) > 44.0 and abs(yd) > 27.0 and math.hypot(abs(xd)-44.0, abs(yd)-27.0) > 6.5 - rknob: continue
                wdx = max(WIN[0] - xd, 0.0, xd - WIN[2]); wdy = max(WIN[1] - yd, 0.0, yd - WIN[3])
                if math.hypot(wdx, wdy) < rknob + 1.5: continue
                if math.hypot(xd - 45.0, yd - 26.5) < rknob + 5.8: continue
                skip = False
                for lx, ly in [(-45.5, -24.8), (-45.5, -29.0), (33.27, 30.0)]:
                    if math.hypot(xd - lx, yd - ly) < rknob + 3.6: skip = True; break
                if skip: continue
                body = transform_rect((-6.0, -13.5, 6.0, -1.5), ox, oy, deg)
                # quick CUT body reject
                if rects_gap(body, CUT, 0): continue
                pads = get_pads_abs(pads_loc, ox, oy, deg)
                pr = [(p[1]-p[3], p[2]-p[4], p[1]+p[3], p[2]+p[4]) for p in pads]
                if not fast_static_check(pr): continue
                slots = []
                for sx, sy in [(-5.5, -7.5), (5.5, -7.5)]:
                    dx, dy = rot(sx, sy, deg)
                    w, h = (2.2, 3.0) if deg % 180 == 0 else (3.0, 2.2)
                    slots.append(('S', round(ox + dx, 3), round(oy + dy, 3), w / 2, h / 2))
                sleeve = (shx - 3.6, shy - 3.6, shx + 3.6, shy + 3.6)
                out.append({'ox': ox, 'oy': oy, 'deg': deg, 'pads': pads, 'bodies': [(body, 11.9), (sleeve, 21.9)],
                            'channels': [], 'npths': slots, 'shaft_dev': (round(xd, 3), round(yd, 3))})
    return out


def gen_jbat_05():
    out = []
    pads_loc = [('1', 0, 0, 1.2, 1.75, 0.375), ('2', 2.0, 0, 1.2, 1.75, 0.375)]
    for deg in [0, 90, 180, 270]:
        for ox5 in range(-470, 471, 5):
            ox = ox5 / 10.0
            for oy5 in range(-305, 306, 5):
                oy = oy5 / 10.0
                body = transform_rect((-1.95, -1.35, 3.95, 6.25), ox, oy, deg)
                if body[0] < -48 or body[2] > 48 or body[1] < -31.4 or body[3] > 31.4: continue
                if rects_gap(body, CUT, 0): continue
                pads = get_pads_abs(pads_loc, ox, oy, deg)
                pr = [(p[1]-p[3], p[2]-p[4], p[1]+p[3], p[2]+p[4]) for p in pads]
                if not fast_static_check(pr): continue
                ch = transform_rect((-1.8, 5.8, 3.8, 15.0), ox, oy, deg)
                out.append({'ox': ox, 'oy': oy, 'deg': deg, 'pads': pads, 'bodies': [(body, 13.1)], 'channels': [ch], 'npths': []})
    return out


def gen_ph_05(n, kind='H', compact_ch=False):
    out = []
    pads_loc = [(str(k + 1), 0.0, k * 2.54, 1.7, 1.7, 0.5) for k in range(n)]
    span_y = (n - 1) * 2.54
    for deg in [0, 90, 180, 270]:
        body_loc = (-0.32, -0.635, 4.04, span_y + 0.635) if kind == 'H' else (-1.27, -1.27, 1.27, span_y + 1.27)
        for ox5 in range(-465, 466, 5):
            ox = ox5 / 10.0
            for oy5 in range(-300, 301, 5):
                oy = oy5 / 10.0
                body = transform_rect(body_loc, ox, oy, deg)
                if body[0] < -48.4 or body[2] > 48.4 or body[1] < -31.4 or body[3] > 31.4: continue
                pads = get_pads_abs(pads_loc, ox, oy, deg)
                pr = [(p[1]-p[3], p[2]-p[4], p[1]+p[3], p[2]+p[4]) for p in pads]
                if not fast_static_check(pr): continue
                if kind == 'H':
                    if compact_ch:
                        ch = transform_rect((3.6, -1.3, 11.8, span_y + 1.3), ox, oy, deg)
                    else:
                        ch = transform_rect((3.6, -1.4, 13.5, span_y + 1.4), ox, oy, deg)
                    bodies, chans = [(body, 9.94)], [ch]
                else:
                    pin_env = transform_rect((-0.5, -0.5, 0.5, span_y + 0.5), ox, oy, deg)
                    bodies, chans = [(body, 9.94), (pin_env, 15.95)], []
                out.append({'ox': ox, 'oy': oy, 'deg': deg, 'pads': pads, 'bodies': bodies, 'channels': chans, 'npths': []})
    return out


ESP_GEO = json.load(open(r'D:/prowork/2026-12-29-20-39-26/scripts/fp_geometry_full.json'))['RF_Module:ESP32-S3-WROOM-1']['pads']
ESP_RAW_PADS = [p for p in ESP_GEO if p['num'] not in ('', '41')]


def gen_esp_05():
    out = []
    for deg in [0, 90, 180, 270]:
        for cx5 in range(-380, 381, 5):
            cx = cx5 / 10.0
            for cy5 in range(-270, 271, 5):
                cy = cy5 / 10.0
                body = transform_rect((-9.0, -12.75, 9.0, 12.75), cx, cy, deg)
                if body[0] < -48.6 or body[2] > 48.6 or body[1] < -31.6 or body[3] > 31.6: continue
                if rects_gap(body, CUT, 0.2): continue
                # screen SMD quick reject for body zt=10.65
                zt = 10.65
                bad = False
                for sx0, sy0, sx1, sy1, szb in SCREEN_SMD:
                    if zt > szb - 0.2 and body[0] < sx1 + 0.15 and body[2] > sx0 - 0.15 and body[1] < sy1 + 0.15 and body[3] > sy0 - 0.15:
                        bad = True; break
                if bad: continue
                if rects_gap(body, P1_VOL, 0): continue
                pads = []
                pr = []
                for p in ESP_RAW_PADS:
                    dx, dy = rot(p['x'], p['y'], deg)
                    hw, hh = (p['w'] / 2, p['h'] / 2) if deg % 180 == 0 else (p['h'] / 2, p['w'] / 2)
                    px, py = round(cx + dx, 4), round(cy + dy, 4)
                    pads.append((p['num'], px, py, hw, hh, 0.0, 'smd'))
                    pr.append((px - hw, py - hh, px + hw, py + hh))
                if not fast_static_check(pr): continue
                ko = transform_rect((-20.0, -27.75, 20.0, -6.75), cx, cy, deg)
                out.append({'ox': cx, 'oy': cy, 'deg': deg, 'pads': pads, 'bodies': [(body, zt)], 'channels': [],
                            'npths': [], 'ko': ko, 'body': body})
    return out


def main():
    t0 = time.time()
    print('Generating 0.5mm pools...', flush=True)
    raw_ec = gen_ec11_05(); print(' raw EC', len(raw_ec), f'{time.time()-t0:.1f}s', flush=True)
    raw_jb = gen_jbat_05(); print(' raw JB', len(raw_jb), f'{time.time()-t0:.1f}s', flush=True)
    raw_ep = gen_ph_05(8, 'H'); print(' raw EPD', len(raw_ep), f'{time.time()-t0:.1f}s', flush=True)
    raw_mp = gen_ph_05(7, 'H'); print(' raw MICp', len(raw_mp), f'{time.time()-t0:.1f}s', flush=True)
    raw_mp_nc = [dict(c, channels=[]) for c in gen_ph_05(7, 'H', compact_ch=True)]  # wire-soldered on header option
    raw_bt = gen_ph_05(3, 'V'); print(' raw BOOT', len(raw_bt), f'{time.time()-t0:.1f}s', flush=True)
    raw_es = gen_esp_05(); print(' raw ESP', len(raw_es), f'{time.time()-t0:.1f}s', flush=True)

    # MIC options: left top or right top
    for xc in [-21.0, 20.0, -25.0, -15.0]:
        mic_box = (xc - 9.6, -33.0, xc + 9.6, -20.5)
        ctx0 = Ctx(mic_box)
        # MIC body vs fixed bodies/pads
        if np.any(js.gap_vec(np.array([mic_box]), ctx0.body_b, 0.4)) or np.any(js.gap_vec(np.array([mic_box]), ctx0.pad_r, 0.4)):
            print(f'MIC xc={xc} collides fixed', flush=True); continue
        if any(js.overlap_vec(np.array([mic_box]), np.array([[sx0, sy0, sx1, sy1]])) for sx0, sy0, sx1, sy1, _ in SCREEN_SMD):
            print(f'MIC xc={xc} collides screen SMD', flush=True); continue

        # Filter pools by Ctx.ok on empty ctx
        es_ok = [c for c in raw_es if ctx0.ok(c, is_esp=True) and not rects_gap(c['body'], mic_box, 0.4)]
        ec_ok = [c for c in raw_ec if ctx0.ok(c)]
        jb_ok = [c for c in raw_jb if ctx0.ok(c)]
        ep_ok = [c for c in raw_ep if ctx0.ok(c)]
        mp_ok = [c for c in raw_mp if ctx0.ok(c)]
        mp_nc_ok = [c for c in raw_mp_nc if ctx0.ok(c)]
        bt_ok = [c for c in raw_bt if ctx0.ok(c)]
        print(f'MIC xc={xc} ctx0 valid: ES={len(es_ok)} EC={len(ec_ok)} JB={len(jb_ok)} EPD={len(ep_ok)} MP={len(mp_ok)} MPnc={len(mp_nc_ok)} BT={len(bt_ok)}', flush=True)
        if not es_ok:
            continue

        # Build compatible (EC, JB) seeds
        seeds = []
        for e in ec_ok:
            ec_ctx = ctx0.clone(); ec_ctx.apply(e)
            for j in jb_ok:
                if ec_ctx.ok(j):
                    c2 = ec_ctx.clone(); c2.apply(j)
                    seeds.append((e, j, c2))
        print(f'  EC+JB seeds: {len(seeds)}', flush=True)

        # Precompute wire pad & mount & test pad candidate spots for final check
        def finish_extras(ctx, rng):
            # 4 wire pads: horizontal row pitch 8 or 6 near (-8,-27.5) OR 2x2 grid! Allow 2x2 compact block (spacing 5.5mm x 5.5mm) too for easy wiring.
            wgroups = []
            for pitch in (8.0, 6.0):
                for ox in np.arange(-38, 25, 2.0):
                    for oy in np.arange(-30.5, -10.0, 1.0):
                        ox, oy = round(float(ox), 1), round(float(oy), 1)
                        c = {'pads': [('1', ox + i * pitch, oy, 1.1, 1.1, 0.5, 'tht') for i in range(4)], 'bodies': [], 'channels': [], 'npths': []}
                        wgroups.append(c)
            # 2x2 blocks for wire pads (spacing 6mm)
            for bx in range(-38, 26, 2):
                for by in range(-30, -8, 2):
                    pts = [(bx, by), (bx + 6, by), (bx, by + 6), (bx + 6, by + 6)]
                    wgroups.append({'pads': [('1', float(px), float(py), 1.1, 1.1, 0.5, 'tht') for px, py in pts], 'bodies': [], 'channels': [], 'npths': []})

            def pad_c_ok(c):
                pr = np.array([[p[1]-p[3], p[2]-p[4], p[1]+p[3], p[2]+p[4]] for p in c['pads']])
                if np.any(js.rect_gap_vec(pr, ctx.pad_r) < 0.95): return False
                if len(ctx.slots) and np.any(js.rect_gap_vec(pr, ctx.slots) < 1.0): return False
                if np.any(js.gap_vec(pr, ctx.body_b, 0.3)): return False
                if np.any(js.gap_vec(pr, ctx.channels, 0.2)): return False
                # inside solid board
                for p in c['pads']:
                    x, y, hw, hh = p[1], p[2], p[3], p[4]
                    if x - hw < BX0 + 0.8 or x + hw > BX1 - 0.8 or y - hh < BY0 + 0.8 or y + hh > BY1 - 0.8: return False
                    for o in (CUT, P1N):
                        if rects_gap((x-hw, y-hh, x+hw, y+hh), o, 0.8): return False
                    for hx, hy, hr in NPTH_LIST:
                        if math.hypot(x - hx, y - hy) < hr + hw + 1.0: return False
                return True

            valid_w = [c for c in wgroups if pad_c_ok(c)]
            rng.shuffle(valid_w)
            valid_w.sort(key=lambda c: sum(math.hypot(p[1] - nx, p[2] - ny) for p, nx in zip(c['pads'], (-20, -12, -4, 4))) / 4)
            for wc in valid_w[:120]:
                ctx_w = ctx.clone(); ctx_w.apply(wc)
                # mount holes: NPTH 2.5, 4 around corners
                mh_cands = []
                for mx in range(-45, 46, 2):
                    for my in range(-29, 30, 2):
                        if mx - 1.25 < -47.5 or mx + 1.25 > 47.5 or my - 1.25 < -30.5 or my + 1.25 > 30.5: continue
                        res = (mx - 2.45, my - 2.45, mx + 2.45, my + 2.45)
                        if rects_gap(res, CUT, 0.8) or rects_gap(res, P1N, 0.8): continue
                        if any(rects_gap(res, ur, 0.8) for ur in USLOT_RECTS): continue
                        sb = (mx - 3.0, my - 3.0, mx + 3.0, my + 3.0)
                        if js.overlap_vec(np.array([sb]), ctx_w.body_b).any() or js.gap_vec(np.array([sb]), ctx_w.body_b, 0.4).any(): continue
                        if js.gap_vec(np.array([sb]), ctx_w.pad_r, 0.0).any(): continue
                        if len(ctx_w.channels) and js.gap_vec(np.array([sb]), ctx_w.channels, 0.0).any(): continue
                        if len(ctx_w.slots) and js.gap_vec(np.array([sb]), ctx_w.slots, 0.0).any(): continue
                        if js.overlap_vec(np.array([sb]), np.array([mic_box])).any(): continue
                        if js.overlap_vec(np.array([sb]), np.array([ctx_w.mic_box])).any(): continue
                        # avoid MIC duct box
                        duct_b = (xc - 6.4, -32.5, xc + 6.4, -22.3)
                        if rects_gap(sb, duct_b, 0): continue
                        # avoid ESP32 antenna keepout (screw metal) using stored ko in ctx? pass via outer list
                        ko = getattr(ctx, 'esp_ko', None)
                        if ko and rects_gap(sb, ko, 0): continue
                        ok_h = True
                        for hx, hy, hr in NPTH_LIST:
                            if math.hypot(mx - hx, my - hy) < hr + 4.8: ok_h = False
                        if not ok_h: continue
                        mh_cands.append((mx, my))
                corners = [(-44, -28), (44, -28), (-44, 28), (44, 28)]
                rng.shuffle(corners)
                sel = []
                for cx, cy in corners:
                    near = sorted(mh_cands, key=lambda p: math.hypot(p[0] - cx, p[1] - cy) + rng.uniform(0, 5))
                    for p in near:
                        if all(math.hypot(p[0] - q[0], p[1] - q[1]) >= 20 for q in sel):
                            sel.append(p); break
                if len(sel) == 4:
                    # test pads IO16 & IO42: 2 single pads Ø2.0 (hw=1.0) near ESP32 module perimeter
                    ko = getattr(ctx, 'esp_ko', None)
                    es_body = getattr(ctx, 'esp_body', (-10, -30, 0, -10))
                    tpad_list = []
                    for px in range(int(es_body[0]) - 6, int(es_body[2]) + 7, 2):
                        for py in range(int(es_body[1]) - 6, int(es_body[3]) + 7, 2):
                            r = (px - 1.0, py - 1.0, px + 1.0, py + 1.0)
                            if px - 1.0 < BX0 + 1.2 or px + 1.0 > BX1 - 1.2 or py - 1.0 < BY0 + 1.2 or py + 1.0 > BY1 - 1.2: continue
                            if rects_gap(r, CUT, 1.2) or rects_gap(r, P1N, 1.2) or rects_gap(r, duct_b, 0.5): continue
                            if any(rects_gap(r, ur, 1.2) for ur in USLOT_RECTS): continue
                            # keep outside module body by 1.2mm
                            if rects_gap(r, es_body, 1.2): continue
                            if ko and rects_gap(r, ko, 0.5): continue
                            if np.any(js.rect_gap_vec(np.array([r]), ctx_w.pad_r) < 1.1): continue
                            if np.any(js.gap_vec(np.array([r]), ctx_w.body_b, 0.5)): continue
                            if np.any(js.gap_vec(np.array([r]), np.array([[mx-3,my-3,mx+3,my+3] for mx,my in sel]), 0.5)): continue
                            tpad_list.append((float(px), float(py)))
                    rng.shuffle(tpad_list)
                    if len(tpad_list) < 2:
                        continue
                    t1 = tpad_list[0]
                    t2 = next((p for p in tpad_list[1:] if math.hypot(p[0] - t1[0], p[1] - t1[1]) >= 4.0), None)
                    if t2 is None:
                        continue
                    return {'wire_pads': [(p[1], p[2]) for p in wc['pads']], 'mount_holes': sel, 'test_pads': [list(t1), list(t2)]}
            return None

        # DFS with randomized order over ESP and EPD etc.
        rng = random.Random(int(xc * 100) + 7)
        # Sort seeds by preference shaft near right-bottom
        seeds.sort(key=lambda s: -abs(s[0]['shaft_dev'][0] - 22.0) * 0.8 - abs(s[0]['shaft_dev'][1] - (-22.0)) * 0.5 + rng.uniform(0, 10))

        t_end = t0 + 115.0
        node_count = [0]

        def pref(c, kind):
            if kind == 'ESP':
                # antenna direction: for deg=90 antenna left (-X), deg=270 antenna right (+X); prefer antenna toward open area / off board:
                # score by keepout outside board portion
                ko = c['ko']
                area_tot = (ko[2]-ko[0])*(ko[3]-ko[1])
                ix0, iy0 = max(ko[0], BX0), max(ko[1], BY0)
                ix1, iy1 = min(ko[2], BX1), min(ko[3], BY1)
                in_a = max(0, ix1-ix0)*max(0, iy1-iy0)
                # prefer keepout overlapping P1 notch or outside board, and module away from inductor
                return -in_a * 0.3 + rng.uniform(0, 40)
            if kind == 'EPD':
                mx = sum(p[1] for p in c['pads'])/len(c['pads']); my = sum(p[2] for p in c['pads'])/len(c['pads'])
                # prefer closer to P1 notch (X~30, Y~-8)
                return -math.hypot(mx - 30, my + 8) * 0.8 + rng.uniform(0, 35)
            if kind == 'MIC':
                mx = sum(p[1] for p in c['pads'])/len(c['pads']); my = sum(p[2] for p in c['pads'])/len(c['pads'])
                return -math.hypot(mx - xc, my - (-18.0)) * 0.5 + rng.uniform(0, 35)
            return rng.uniform(0, 50)

        # Pre-sort ESP/EPD pools per restart partially by preference
        es_sorted = sorted(es_ok, key=lambda c: pref(c, 'ESP'))
        ep_sorted_base = ep_ok[:]

        max_seed_try = len(seeds)
        for si, (ec, jb, base_ctx) in enumerate(seeds):
            if time.time() > t_end: break
            # Try several random permutations of ESP for this seed
            for attempt in range(6):
                if time.time() > t_end: break
                es_order = es_sorted[:]
                rng.shuffle(es_order[:max(1, len(es_order)//2)] if False else es_order)
                # partial shuffle: keep preference bias by sorting with fresh jitter
                es_order = sorted(es_ok, key=lambda c: pref(c, 'ESP'))
                for es in es_order[:35]:
                    if time.time() > t_end: break
                    if not base_ctx.ok(es, is_esp=True): continue
                    ctx3 = base_ctx.clone(); ctx3.apply(es)
                    ctx3.esp_ko = es['ko']; ctx3.esp_body = es['body']
                    ep_order = sorted(ep_sorted_base, key=lambda c: pref(c, 'EPD'))
                    ep_tried = 0
                    for ep in ep_order:
                        if ep_tried >= 40: break
                        if not ctx3.ok(ep): continue
                        ep_tried += 1
                        ctx4 = ctx3.clone(); ctx4.apply(ep)
                        # Try MIC with channels first, then without channels (soldered wires on header)
                        for mp_list in (mp_ok, mp_nc_ok):
                            mp_order = sorted(mp_list, key=lambda c: pref(c, 'MIC'))
                            mp_tried = 0
                            for mp in mp_order:
                                if mp_tried >= 45: break
                                if not ctx4.ok(mp): continue
                                mp_tried += 1
                                ctx5 = ctx4.clone(); ctx5.apply(mp)
                                # BOOT: pick a few random valid ones and run extras
                                bt_cands = []
                                for bt in bt_ok[:600]:
                                    if ctx5.ok(bt):
                                        bt_cands.append(bt)
                                        if len(bt_cands) >= 12: break
                                for bt in bt_cands:
                                    ctx6 = ctx5.clone(); ctx6.apply(bt)
                                    node_count[0] += 1
                                    ex = finish_extras(ctx6, rng)
                                    if ex is not None:
                                        print(f'*** FULL LAYOUT SOLVED! xc={xc} seed#{si} attempt={attempt} t={time.time()-t0:.1f}s nodes={node_count[0]}', flush=True)
                                        out = {
                                            'mic': {'xc_dev': xc, 'module_box_k': list(mic_box),
                                                    'duct_box_k': [xc - 6.0, -32.3, xc + 6.0, -22.5]},
                                            'J_MIC_soldered_wire': (mp_list is mp_nc_ok),
                                            'EC11': {'ox': ec['ox'], 'oy': ec['oy'], 'deg': ec['deg'], 'shaft_dev': list(ec['shaft_dev'])},
                                            'J_BAT': {'ox': jb['ox'], 'oy': jb['oy'], 'deg': jb['deg']},
                                            'ESP32': {'ox': es['ox'], 'oy': es['oy'], 'deg': es['deg'], 'ko': list(es['ko']), 'body': list(es['body'])},
                                            'J_EPD': {'ox': ep['ox'], 'oy': ep['oy'], 'deg': ep['deg']},
                                            'J_MIC': {'ox': mp['ox'], 'oy': mp['oy'], 'deg': mp['deg']},
                                            'J_BOOT': {'ox': bt['ox'], 'oy': bt['oy'], 'deg': bt['deg']},
                                            'extras': ex,
                                        }
                                        # attach pads computed for verification
                                        pads_map = {
                                            'EC11': get_pads_abs([('1', -2.5, 0, 2.0, 2.0, 0.5), ('2', 0, 0, 2.0, 2.0, 0.5), ('3', 2.5, 0, 2.0, 2.0, 0.5), ('4', -2.5, -14.5, 2.0, 2.0, 0.5), ('5', 2.5, -14.5, 2.0, 2.0, 0.5)], ec['ox'], ec['oy'], ec['deg']),
                                            'J_BAT': get_pads_abs([('1', 0, 0, 1.2, 1.75, 0.375), ('2', 2.0, 0, 1.2, 1.75, 0.375)], jb['ox'], jb['oy'], jb['deg']),
                                            'J_EPD': get_pads_abs([(str(k+1), 0.0, k*2.54, 1.7, 1.7, 0.5) for k in range(8)], ep['ox'], ep['oy'], ep['deg']),
                                            'J_MIC': get_pads_abs([(str(k+1), 0.0, k*2.54, 1.7, 1.7, 0.5) for k in range(7)], mp['ox'], mp['oy'], mp['deg']),
                                            'J_BOOT': get_pads_abs([(str(k+1), 0.0, k*2.54, 1.7, 1.7, 0.5) for k in range(3)], bt['ox'], bt['oy'], bt['deg']),
                                        }
                                        for k, v in pads_map.items():
                                            out[k]['pads'] = [(p[0], p[1], p[2]) for p in v]
                                        # ESP pads from es['pads']
                                        out['ESP32']['pads'] = [(p[0], p[1], p[2]) for p in es['pads']]
                                        # plot using compatible function
                                        plot_full(out)
                                        json.dump(out, open(r'D:/prowork/2026-12-29-20-39-26/scripts/tht_solution.json', 'w'), indent=2)
                                        print(json.dumps({k: v for k, v in out.items() if k not in ('extras',)}, ensure_ascii=False, indent=1)[:2500], flush=True)
                                        print('EXTRAS:', ex, flush=True)
                                        return True
        print(f'MIC xc={xc} finished without complete solution ({time.time()-t0:.1f}s)', flush=True)
    print('ALL FAILED', flush=True)
    return False


def plot_full(out):
    S = 14
    W, H = int(110 * S), int(78 * S)
    from PIL import Image, ImageDraw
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
        rect((x0, y0, x1, y1), fill=(255, 215, 185), outline=(220, 130, 0), w=1)
    rect(SCR_PCB, outline=(80, 140, 255), w=1)
    mic = out['mic']
    rect(mic['module_box_k'], fill=(255, 240, 160), outline=(160, 130, 0), w=2)
    rect(mic['duct_box_k'], fill=(255, 215, 120), outline=(150, 100, 0), w=1)
    d.text(px(mic['module_box_k'][0] + 3, mic['module_box_k'][1] + 4), 'MIC', fill=(100, 70, 0))
    if 'ko' in out.get('ESP32', {}):
        ko = out['ESP32']['ko']
        d.rectangle([px(max(ko[0], -49), max(ko[1], -32)), px(min(ko[2], 49), min(ko[3], 32))], outline=(255, 0, 255), width=3)
    # ESP body
    eb = out['ESP32']['body']
    rect(eb, fill=(180, 215, 250), outline=(40, 80, 180), w=2)
    d.text(px((eb[0]+eb[2])/2 - 5, (eb[1]+eb[3])/2), 'ESP32', fill=(20, 40, 140))
    for k, f in js.FIXED.items():
        for b, _ in f['bodies']:
            d.rectangle([px(b[0], b[1]), px(b[2], b[3])], outline=(120, 80, 180), width=2)
        for p in f['pads']:
            rect((p[1]-p[3], p[2]-p[4], p[1]+p[3], p[2]+p[4]), fill=(170, 40, 40))
    for k in ('EC11', 'J_BAT', 'J_EPD', 'J_MIC', 'J_BOOT'):
        for px_, py_ in out[k]['pads']:
            d.ellipse([px(px_-0.9, py_-0.9), px(px_+0.9, py_+0.9)], fill=(210, 50, 50), outline=(100, 0, 0))
        xs = [p[0] for p in out[k]['pads']]; ys = [p[1] for p in out[k]['pads']]
        cx, cy = sum(xs)/len(xs), sum(ys)/len(ys)
        d.text(px(cx-3, cy-4), k, fill=(0, 0, 180))
    if 'shaft_dev' in out['EC11']:
        sx, sy = out['EC11']['shaft_dev']
        # device shaft -> KiCad (sx, -sy)
        d.ellipse([px(sx-7.9, -sy-7.9), px(sx+7.9, -sy+7.9)], outline=(220, 0, 120), width=2)
    ex = out['extras']
    for mx, my in ex['mount_holes']:
        d.ellipse([px(mx-1.25, my-1.25), px(mx+1.25, my+1.25)], fill=(255,255,255), outline=(0,0,0), width=3)
    for wx, wy in ex['wire_pads']:
        d.ellipse([px(wx-1.1, wy-1.1), px(wx+1.1, wy+1.1)], fill=(230, 190, 50), outline=(120, 80, 0))
    for tx, ty in ex['test_pads']:
        d.ellipse([px(tx-1.0, ty-1.0), px(tx+1.0, ty+1.0)], fill=(0, 200, 200), outline=(0, 100, 100))
    im.save(r'D:/prowork/2026-12-29-20-39-26/.research/tht_solution_map.png')
    print('Saved map .research/tht_solution_map.png', flush=True)


if __name__ == '__main__':
    main()
