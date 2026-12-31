"""Clean anchor placement of 11 key SMD ICs/transistors/diodes using exact pad geometry & full U-slot clearance."""
import json, math, random, sys, os
import numpy as np

ROOT = r'D:/prowork/2026-12-29-20-39-26'
sys.path.insert(0, ROOT + '/scripts')
sys.path.insert(0, ROOT + '/hardware')
import circuit_def as cd
import solve_clean as sc

GEO = json.load(open(ROOT + '/scripts/inkmate_fp_local.json', encoding='utf-8'))
fx = json.load(open(ROOT + '/scripts/mainboard_fixed_pads.json', encoding='utf-8'))
L = json.load(open(ROOT + '/scripts/tht_solution.json', encoding='utf-8'))


def rot(x, y, deg):
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    return (x*c + y*s, -x*s + y*c)


def rect_gap(a, b):
    a0, a1, a2, a3 = a[:, 0:1], a[:, 1:2], a[:, 2:3], a[:, 3:4]
    b0, b1, b2, b3 = b[:, 0], b[:, 1], b[:, 2], b[:, 3]
    dx = np.maximum(np.maximum(a0 - b2, b0 - a2), 0.0)
    dy = np.maximum(np.maximum(a1 - b3, b1 - a3), 0.0)
    sep = np.hypot(dx, dy)
    ov = np.minimum(np.minimum(a2, b2) - np.maximum(a0, b0), np.minimum(a3, b3) - np.maximum(a1, b1))
    return np.where(sep > 0, sep, -ov)


# Board coordinate obstacles (+100 offset applied to local coords)
CUT_B = (59.5, 94.5, 113.5, 129.5)
P1N_B = (129.5, 79.0, 150.0, 102.0)
USLOT_B = [(50.5, 71.05, 56.3, 77.85), (50.5, 104.15, 56.3, 110.95)]  # full U envelope incl semicircle to board X 56.3
mb = L['mic']['module_box_k']
MIC_B = (mb[0] + 100, mb[1] + 100, mb[2] + 100, mb[3] + 100)
dc = L['mic']['duct_box_k']
DUCT_B = (dc[0] + 100, dc[1] + 100, dc[2] + 100, dc[3] + 100)
kl = L['ESP32']['ko']
KO_B = (kl[0] + 100, max(kl[1] + 100, 68.0), kl[2] + 100, min(kl[3] + 100, 132.0))
SCR_SMD_B = [(x0+100, y0+100, x1+100, y1+100, zb) for x0, y0, x1, y1, zb in sc.SCREEN_SMD]
PLUG_CHS = [[(ch[0]+100, ch[1]+100, ch[2]+100, ch[3]+100)] for ck in ('ep1_ch', 'ep2_ch', 'jb_ch') for ch in L.get(ck, [])]

fixed_pads_np = np.array([[p['x0'], p['y0'], p['x1'], p['y1']] for p in fx['pads'] if p['attr'] != 3])
npth_list = [(p['x'], p['y'], (p['w']+p['h'])/4.0) for p in fx['pads'] if p['attr'] == 3]
mh2_centers = [(f['x'], f['y']) for f in fx['fixed'] if f['ref'] in ('MH1', 'MH2', 'MH3', 'MH4')]
fixed_bodies = []
for f in fx['fixed']:
    if f['short'] in ('Conn_01x01', 'MountingHole') or f['ref'].startswith('MH') or f['ref'].startswith('TP'):
        continue
    if 'PinHeader' in f['fp'] and 'Horizontal' in f['fp']:
        # tight plastic body: local x[-0.32,4.04], y[-0.64, span_y+0.64], placed at place_local
        ox, oy, deg = f['place_local']
        span_y = (7.62 if '1x04' in f['fp'] else 15.24)
        pts = [rot(x, y, deg) for x, y in [(-0.32, -0.64), (4.04, -0.64), (4.04, span_y + 0.64), (-0.32, span_y + 0.64)]]
        xs = [p[0] + ox + 100 for p in pts]; ys = [p[1] + oy + 100 for p in pts]
        fixed_bodies.append((min(xs), min(ys), max(xs), max(ys)))
    elif f['ref'] == 'U1':
        # ESP32 module body from place_local local (-9,-12.75,9,12.75) rotated
        ox, oy, deg = f['place_local']
        pts = [rot(x, y, deg) for x, y in [(-9, -12.75), (9, -12.75), (9, 12.75), (-9, 12.75)]]
        xs = [p[0] + ox + 100 for p in pts]; ys = [p[1] + oy + 100 for p in pts]
        fixed_bodies.append((min(xs), min(ys), max(xs), max(ys)))
    else:
        fixed_bodies.append(tuple(f['fab_board']))

ZTOP_MAP = {
    'SOIC-16_3.9x9.9mm_P1.27mm': 9.4,
    'SOIC-8-1EP_3.9x4.9mm_P1.27mm_EP2.41x3.3mm': 9.3,
    'SOT-23_Handsoldering': 9.0,
    'SOT-23-5_HandSoldering': 9.0,
    'SOT-23-6_Handsoldering': 9.0,
    'D_SMA_Handsoldering': 9.6,
    'D_SOD-123': 8.8,
}


def precompute(fp_short):
    ztop = ZTOP_MAP[fp_short]
    cands = []
    for deg in (0, 90, 180, 270):
        pg = []
        for p in GEO[fp_short]['pads']:
            if p['attr'] == 3:
                continue
            dx, dy = rot(p['x'], p['y'], deg)
            ang = (p['rot'] + deg) % 180
            swap = not (abs(ang) < 1 or abs(ang - 180) < 1)
            hw, hh = (p['w']/2, p['h']/2) if not swap else (p['h']/2, p['w']/2)
            pg.append((str(p['num']), dx, dy, hw, hh))
        # body box from fab or pads extent
        fb = GEO[fp_short]['fab']
        xs_p = [p[1] - p[3] for p in pg]; ys_p = [p[2] - p[4] for p in pg]
        xs_q = [p[1] + p[3] for p in pg]; ys_q = [p[2] + p[4] for p in pg]
        pr_ext = (min(xs_p), min(ys_p), max(xs_q), max(ys_q))
        if fb:
            # use local fab box rotated by deg (approx bbox in rotated frame via corners)
            bpts = [rot(x, y, deg) for x, y in [(fb[0], fb[1]), (fb[2], fb[1]), (fb[2], fb[3]), (fb[0], fb[3])]]
            bxs = [q[0] for q in bpts]; bys = [q[1] for q in bpts]
            bbf = (min(bxs), min(bys), max(bxs), max(bys))
            bb = bbf  # plastic package body box (F.Fab), NOT pad span extent (pads checked via prs)
        else:
            bb = pr_ext
        for cx10 in range(int(math.ceil((51.5 - bb[0]) * 10)), int(math.floor((148.5 - bb[2]) * 10)) + 1, 5):
            cx = cx10 / 10.0
            for cy10 in range(int(math.ceil((68.5 - bb[1]) * 10)), int(math.floor((131.5 - bb[3]) * 10)) + 1, 5):
                cy = cy10 / 10.0
                prs = np.array([[cx + p[1] - p[3], cy + p[2] - p[4], cx + p[1] + p[3], cy + p[2] + p[4]] for p in pg])
                bbr = (cx + bb[0], cy + bb[1], cx + bb[2], cy + bb[3])
                # board edge margin for pads >= 0.6mm
                if prs[:, 0].min() < 51.6 or prs[:, 2].max() > 148.4 or prs[:, 1].min() < 68.6 or prs[:, 3].max() > 131.4:
                    continue
                # cutout & notch & U-slot pad clearance >= 0.8mm; body also clear of U slots (standoff brass!) & notch by 0.4
                ok = True
                for o in (CUT_B, P1N_B) + tuple(USLOT_B):
                    if np.any(rect_gap(prs, np.array([o])) < 0.8):
                        ok = False; break
                if not ok: continue
                # body clear of U slot brass standoffs and P1 socket/plug solid volume (NOT open notch airspace)
                P1V_B = (131.5, 79.4, 148.5, 101.2)
                for uo in USLOT_B + [P1V_B]:
                    if not (bbr[2] + 0.4 <= uo[0] or uo[2] + 0.4 <= bbr[0] or bbr[3] + 0.4 <= uo[1] or uo[3] + 0.4 <= bbr[1]):
                        ok = False; break
                if not ok: continue
                # NPTH holes: pad edge >= hr + 1.0
                for hx, hy, hr in npth_list:
                    dx = np.maximum(np.maximum(prs[:, 0] - hx, hx - prs[:, 2]), 0.0)
                    dy = np.maximum(np.maximum(prs[:, 1] - hy, hy - prs[:, 3]), 0.0)
                    if np.any(np.hypot(dx, dy) < hr + 1.0):
                        ok = False; break
                if not ok: continue
                # M2 screw head clearance
                for hx, hy in mh2_centers:
                    dx = np.maximum(np.maximum(prs[:, 0] - hx, hx - prs[:, 2]), 0.0)
                    dy = np.maximum(np.maximum(prs[:, 1] - hy, hy - prs[:, 3]), 0.0)
                    if np.any(np.hypot(dx, dy) < 2.8):
                        ok = False; break
                if not ok: continue
                # antenna keepout: anchor outside, pads outside +0.3 margin
                if KO_B[0] <= cx <= KO_B[2] and KO_B[1] <= cy <= KO_B[3]:
                    continue
                for r in prs:
                    if r[0] < KO_B[2] + 0.3 and r[2] > KO_B[0] - 0.3 and r[1] < KO_B[3] + 0.3 and r[3] > KO_B[1] - 0.3:
                        ok = False; break
                if not ok: continue
                # MIC module & duct body clear by 0.4mm
                for mb_ in (MIC_B, DUCT_B):
                    if not (bbr[2] + 0.4 <= mb_[0] or mb_[2] + 0.4 <= bbr[0] or bbr[3] + 0.4 <= mb_[1] or mb_[3] + 0.4 <= bbr[1]):
                        ok = False; break
                if not ok: continue
                # screen back SMD boxes (body clear if screen part bottom < ztop + 0.4)
                for sx0, sy0, sx1, sy1, szb in SCR_SMD_B:
                    if szb < ztop + 0.4 and not (bbr[2] + 0.2 <= sx0 or sx1 + 0.2 <= bbr[0] or bbr[3] + 0.2 <= sy0 or sy1 + 0.2 <= bbr[1]):
                        ok = False; break
                if not ok: continue
                # (flexible Dupont plug wires can bend around low SMD bodies, so no rigid plug-channel body filter here)
                cands.append((cx, cy, deg, prs, bbr, pg))
    return cands


def main():
    comps = cd.build_mainboard()
    ic_comps = [c for c in comps if c['place'] is None and c['fp'].split(':')[1] in ZTOP_MAP]
    ccache = {}
    for c in ic_comps:
        fp_s = c['fp'].split(':')[1]
        if fp_s not in ccache:
            lst = precompute(fp_s)
            # filter against fixed copper pads (0.45mm) and fixed bodies (0.3mm)
            kept = []
            for it in lst:
                prs, bbr = it[3], it[4]
                if np.any(rect_gap(prs, fixed_pads_np) < 0.4):
                    continue
                ok = True
                for fb in fixed_bodies:
                    if not (bbr[2] + 0.25 <= fb[0] or fb[2] + 0.25 <= bbr[0] or bbr[3] + 0.25 <= fb[1] or fb[3] + 0.25 <= bbr[1]):
                        ok = False; break
                if ok:
                    kept.append(it)
            ccache[fp_s] = kept
            print(f'{fp_s} static valid after fixed: {len(kept)}')

    # Net fixed pad positions
    net_fixed = {}
    for p in fx['pads']:
        n = p['net']
        if n and not n.startswith('unconnected-') and n != 'GND':
            net_fixed.setdefault(n, []).append((p['x'], p['y']))

    # Order ICs: put CH340 & USBLC6 & TP4056 first among a few constrained orders, vary by random priority
    best_total = None
    best_assign = None
    for trial in range(60):
        rng = random.Random(1000 + trial)
        pr_placed = fixed_pads_np.copy()
        b_placed = fixed_bodies[:]
        net_pts = {n: { 'FIX': pts[:] } for n, pts in net_fixed.items()}

        def comp_pts(c, item):
            cx, cy, deg, prs, bbr, pg = item
            res = {}
            for num, dx, dy, hw, hh in pg:
                n = c['pin_nets'].get(num)
                if n and n != 'GND':
                    res.setdefault(n, []).append((cx + dx, cy + dy))
            return res

        # score candidate as HPWL increase for its non-GND nets given other net points
        def item_score(ref, nmap):
            sc_ = 0.0
            for n, pts in nmap.items():
                others = []
                for oref, plist in net_pts.get(n, {}).items():
                    if oref != ref: others.extend(plist)
                allx = [p[0] for p in pts] + [p[0] for p in others]
                ally = [p[1] for p in pts] + [p[1] for p in others]
                if allx:
                    sc_ += (max(allx) - min(allx)) + (max(ally) - min(ally))
            return sc_

        order = ic_comps[:]
        rng.shuffle(order)
        # pin constrained ICs early: U2, U5, U3 near front of order with random tiebreak
        pri = {'U2': -3, 'U5': -2, 'U3': -1}
        order.sort(key=lambda c: pri.get(c['ref'], 0) + rng.uniform(-2, 2))

        assign = {}
        ok_all = True
        for c in order:
            ref = c['ref']
            meta = ccache[c['fp'].split(':')[1]]
            valid = []
            for it in meta:
                prs, bbr = it[3], it[4]
                if np.any(rect_gap(prs, pr_placed) < 0.45):
                    continue
                ok = True
                for pb in b_placed:
                    if not (bbr[2] + 0.35 <= pb[0] or pb[2] + 0.35 <= bbr[0] or bbr[3] + 0.35 <= pb[1] or pb[3] + 0.35 <= bbr[1]):
                        ok = False; break
                if ok:
                    valid.append(it)
            if not valid:
                ok_all = False; break
            # sample up to 350 candidates randomly from valid for speed, include diverse choices
            sub = rng.sample(valid, min(len(valid), 350))
            scored = []
            for it in sub:
                nm = comp_pts(c, it)
                sc_ = item_score(ref, nm)
                scored.append((sc_ + rng.uniform(0, 6.0), it, nm))
            scored.sort(key=lambda t: t[0])
            _, chosen, nmap = scored[0]
            cx, cy, deg = chosen[0], chosen[1], chosen[2]
            assign[ref] = (round(cx - 100.0, 3), round(cy - 100.0, 3), deg)
            pr_placed = np.vstack([pr_placed, chosen[3]])
            b_placed.append(chosen[4])
            for n, pts in nmap.items():
                net_pts.setdefault(n, {})[ref] = pts

        if not ok_all:
            continue
        # total HPWL of non-GND nets to judge layout compactness
        tot_hpwl = 0.0
        for n, owners in net_pts.items():
            allp = []
            for plist in owners.values(): allp.extend(plist)
            if len(allp) >= 2:
                xs = [p[0] for p in allp]; ys = [p[1] for p in allp]
                tot_hpwl += (max(xs) - min(xs)) + (max(ys) - min(ys))
        if best_total is None or tot_hpwl < best_total:
            best_total = tot_hpwl; best_assign = assign
            print(f'  new best trial {trial}: total net HPWL sum = {round(tot_hpwl, 1)}')

    assert best_assign is not None and len(best_assign) == 11, f'Failed IC anchor placement: {best_assign}'
    json.dump(best_assign, open(ROOT + '/scripts/manual_ic_anchors.json', 'w'), indent=1)
    print('Saved 11 IC anchors:', json.dumps(best_assign, indent=1))


if __name__ == '__main__':
    main()
