"""Anchor 11 key SMD ICs/transistors/diodes cleanly using exact KiCad fixed-pad geometry."""
import json, math, random, os, sys
import numpy as np

ROOT = r'D:/prowork/2026-12-29-20-39-26'
sys.path.insert(0, ROOT + '/scripts')
sys.path.insert(0, ROOT + '/hardware')
import circuit_def as cd
import solve_clean as sc

GEO = json.load(open(ROOT + '/scripts/inkmate_fp_local.json', encoding='utf-8'))
fx = json.load(open(ROOT + '/scripts/mainboard_fixed_pads.json', encoding='utf-8'))

L = json.load(open(ROOT + '/scripts/tht_solution.json', encoding='utf-8'))
mb = L['mic']['module_box_k']
MIC_BOX = (mb[0] + 100, mb[1] + 100, mb[2] + 100, mb[3] + 100)
DUCT_L = (sc.Ctx(mic_box=mb).duct)
DUCT_BOX = (DUCT_L[0] + 100, DUCT_L[1] + 100, DUCT_L[2] + 100, DUCT_L[3] + 100)
kl = L['ESP32']['ko']
KO = (kl[0] + 100, max(kl[1] + 100, 68.0), kl[2] + 100, min(kl[3] + 100, 132.0))

# Board obstacles in board coords (offset +100)
CUT_B = (-40.5 + 100, -5.5 + 100, 13.5 + 100, 29.5 + 100)
P1N_B = (29.5 + 100, -21.0 + 100, 150.0, 2.0 + 100)
USLOT_B = [(-49.5 + 100, u - 3.4 + 100, -43.7 + 100, u + 3.4 + 100) for u in (-25.55, 7.55)]  # include semicircle to Xk=-43.7 (board 56.3)
SCR_SMD_B = [(x0+100, y0+100, x1+100, y1+100, zb) for x0, y0, x1, y1, zb in sc.SCREEN_SMD]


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


FP_ZTOP = {
    'SOIC-16_3.9x9.9mm_P1.27mm': 9.4,
    'SOIC-8-1EP_3.9x4.9mm_P1.27mm_EP2.41x3.3mm': 9.3,
    'SOT-23_Handsoldering': 9.0,
    'SOT-23-5_HandSoldering': 9.0,
    'SOT-23-6_Handsoldering': 9.0,
    'D_SMA_Handsoldering': 9.6,
    'D_SOD-123': 8.8,
}

TARGET_FP = set(FP_ZTOP.keys())


def local_geom(fp_short, deg):
    pg = []
    for p in GEO[fp_short]['pads']:
        dx, dy = rot(p['x'], p['y'], deg)
        ang = (p['rot'] + deg) % 180
        swap = not (abs(ang) < 1 or abs(ang - 180) < 1)
        hw, hh = (p['w']/2, p['h']/2) if not swap else (p['h']/2, p['w']/2)
        pg.append({'num': str(p['num']), 'dx': dx, 'dy': dy, 'hw': hw, 'hh': hh})
    fb = GEO[fp_short]['fab']
    if fb is None:
        xs = [p['dx'] for p in pg]; ys = [p['dy'] for p in pg]
        fb = (-max(abs(x) for x in xs)-1, -max(abs(y) for y in ys)-1, max(xs)+1, max(ys)+1)
    bpts = [rot(x, y, deg) for x, y in [(fb[0], fb[1]), (fb[2], fb[1]), (fb[2], fb[3]), (fb[0], fb[3])]]
    xs = [p[0] for p in bpts]; ys = [p[1] for p in bpts]
    bb = (min(xs), min(ys), max(xs), max(ys))
    return pg, bb


def precompute_cands(fp_short):
    pg_by_deg = {d: local_geom(fp_short, d) for d in (0, 90, 180, 270)}
    ztop = FP_ZTOP[fp_short]
    out = []
    for deg, (pg, bb) in pg_by_deg.items():
        prs_rel = np.array([[p['dx']-p['hw'], p['dy']-p['hh'], p['dx']+p['hw'], p['dy']+p['hh']] for p in pg])
        for cx10 in range(int(round((51.5 - bb[0]) * 10)), int(round((148.5 - bb[2]) * 10)) + 1, 10):
            cx = cx10 / 10.0
            for cy10 in range(int(round((68.5 - bb[1]) * 10)), int(round((131.5 - bb[3]) * 10)) + 1, 10):
                cy = cy10 / 10.0
                # quick bbox check of pads vs board edge 0.6
                prs = np.array([[cx + r[0], cy + r[1], cx + r[2], cy + r[3]] for r in prs_rel])
                if prs[:, 0].min() < 51.6 or prs[:, 2].max() > 148.4 or prs[:, 1].min() < 68.6 or prs[:, 3].max() > 131.4:
                    continue
                # cut/notch/uslots >= 0.8mm from pad edge
                ok = True
                for o in (CUT_B, P1N_B, USLOT_B[0], USLOT_B[1]):
                    if np.any(rect_gap(prs, np.array([o])) < 0.8):
                        ok = False; break
                if not ok: continue
                # body box (avoid CUT over battery top by body margin 0.3)
                bx0, by0, bx1, by1 = cx + bb[0], cy + bb[1], cx + bb[2], cy + bb[3]
                # antenna keepout: anchor & pads outside ko (+0.3 pad margin)
                if KO[0] <= cx <= KO[2] and KO[1] <= cy <= KO[3]:
                    continue
                if np.any(prs[:, 0] < KO[2] + 0.3) and False:
                    pass
                if any(r[0] < KO[2] + 0.3 and r[2] > KO[0] - 0.3 and r[1] < KO[3] + 0.3 and r[3] > KO[1] - 0.3 for r in prs):
                    continue
                # body avoid CUT battery region by 0.2
                if not (bx1 + 0.2 <= CUT_B[0] or CUT_B[2] + 0.2 <= bx0 or by1 + 0.2 <= CUT_B[1] or CUT_B[3] + 0.2 <= by0):
                    continue
                # MIC module & duct body avoid by 0.4
                for mb in (MIC_BOX, DUCT_BOX):
                    if not (bx1 + 0.4 <= mb[0] or mb[2] + 0.4 <= bx0 or by1 + 0.4 <= mb[1] or mb[3] + 0.4 <= by0):
                        ok = False; break
                if not ok: continue
                # screen back SMD boxes based on ztop + 0.4 margin
                for sx0, sy0, sx1, sy1, szb in SCR_SMD_B:
                    if szb < ztop + 0.4 and not (bx1 + 0.2 <= sx0 or sx1 + 0.2 <= bx0 or by1 + 0.2 <= sy0 or sy1 + 0.2 <= by0):
                        ok = False; break
                if not ok: continue
                # plug channel avoidance for header plug Z space: J_BAT channel etc. avoid bodies inside channels (channels Z 8.6..11.3)
                # approximate channels from LAYOUT: ep1_ch & ep2_ch & jb_ch not in tht_solution? They are stored as ep1_ch etc in tht_solution!
                for ck in ('ep1_ch', 'ep2_ch', 'jb_ch'):
                    for ch in L.get(ck, []):
                        chb = (ch[0]+100, ch[1]+100, ch[2]+100, ch[3]+100)
                        if not (bx1 + 0.2 <= chb[0] or chb[2] + 0.2 <= bx0 or by1 + 0.2 <= chb[1] or chb[3] + 0.2 <= by0):
                            ok = False; break
                    if not ok: break
                if not ok: continue
                # NPTH holes clearance: pad edge >= hr + 1.0mm
                npth_ok = True
                # checked dynamically against placed NPTH too; static NPTH from fx:
                for p in fx['pads']:
                    if p['attr'] == 3:
                        hx, hy = p['x'], p['y']
                        hr = (p['w'] + p['h']) / 4.0
                        for r in prs:
                            dx = max(r[0] - hx, hx - r[2], 0); dy = max(r[1] - hy, hy - r[3], 0)
                            if math.hypot(dx, dy) < hr + 1.0:
                                npth_ok = False; break
                        if not npth_ok: break
                if not npth_ok: continue
                # M2 mount hole screw head reserve (head r=2.2 + clearance -> keep body/pad >=3.0 from M2 center for SMDs to allow screwdriving)
                for f in fx['fixed']:
                    if f['ref'] in ('MH1', 'MH2', 'MH3', 'MH4'):
                        hx, hy = f['x'], f['y']
                        if math.hypot(cx - hx, cy - hy) < 5.0:
                            for r in prs:
                                dx = max(r[0] - hx, hx - r[2], 0); dy = max(r[1] - hy, hy - r[3], 0)
                                if math.hypot(dx, dy) < 2.6:
                                    npth_ok = False
                if not npth_ok: continue
                out.append((cx, cy, deg, prs, (bx0, by0, bx1, by1), pg))
    return out


def main():
    comps = cd.build_mainboard()
    ic_comps = [c for c in comps if c['place'] is None and c['fp'].split(':')[1] in TARGET_FP]
    print('IC anchor comps:', len(ic_comps), [(c['ref'], c['value']) for c in ic_comps])

    # static candidates per fp type
    ccache = {}
    for c in ic_comps:
        fp_s = c['fp'].split(':')[1]
        if fp_s not in ccache:
            ccache[fp_s] = precompute_cands(fp_s)
        print(f'  static cands {c["ref"]} ({fp_s}): {len(ccache[fp_s])}')

    fixed_pad_rects = np.array([[p['x0'], p['y0'], p['x1'], p['y1']] for p in fx['pads'] if p['attr'] != 3])
    fixed_bodies = [tuple(f['fab_board']) for f in fx['fixed'] if not (f['short'] in ('Conn_01x01', 'MountingHole') or f['ref'].startswith('MH') or f['ref'].startswith('TP'))]

    # filter static candidates against fixed bodies & fixed pads once
    for fp_s, lst in ccache.items():
        kept = []
        for item in lst:
            cx, cy, deg, prs, bbr, pg = item
            if np.any(rect_gap(prs, fixed_pad_rects) < 0.45):
                continue
            bba = np.array([bbr])
            ok = True
            for fb in fixed_bodies:
                if not (bbr[2] + 0.25 <= fb[0] or fb[2] + 0.25 <= bbr[0] or bbr[3] + 0.25 <= fb[1] or fb[3] + 0.25 <= bbr[1]):
                    ok = False; break
            if ok:
                kept.append(item)
        ccache[fp_s] = kept
        print(f'  after fixed filter {fp_s}: {len(kept)}')

    # order ICs by anchorability (nets with fixed pads first, and prefer U2/U3 early)
    ref_index = {c['ref']: i for i, c in enumerate(ic_comps)}
    rng = random.Random(1234)
    best_assignment = None
    best_cost = 1e18

    # Precompute candidate numpy arrays for fast overlap filtering
    fp_arrays = {}
    for fp_s, lst in ccache.items():
        fp_arrays[fp_s] = {
            'cand_meta': lst,
            'n': len(lst),
        }

    def run_trial(seed):
        rr = random.Random(seed)
        placed_pr = fixed_pad_rects.copy()
        placed_bodies = fixed_bodies[:]
        # net points map (net -> list of (x, y))
        net_pts = {}
        for p in fx['pads']:
            n = p['net']
            if n and not n.startswith('unconnected-'):
                net_pts.setdefault(n, []).append((p['x'], p['y']))

        # extra attraction targets for specific chains (USB D+/D- wire pads -> U2 -> U1):
        # find wire pad positions from L['wire_pad_nets']
        wire_p = {net: (pos[0]+100, pos[1]+100) for net, pos in L['wire_pad_nets']}
        # bias anchor target points for U2 CH340C toward average of USB_DP/DM wire pads & ESP UART pins
        uart_pts = [pt for pt in net_pts.get('UART_TX', []) + net_pts.get('UART_RX', [])]
        usb_pts = [wire_p.get('USB_DP_RAW'), wire_p.get('USB_DM_RAW')]
        usb_pts = [p for p in usb_pts if p]

        order = ic_comps[:]
        # put U5 and U2 early so USB cluster forms together
        pri = {'U5': 0, 'U2': 1, 'U3': 2, 'U4': 3}
        order.sort(key=lambda c: (pri.get(c['ref'], 10 + rr.random()*8), -len(c['pin_nets'])))

        assignment = {}
        for c in order:
            fp_s = c['fp'].split(':')[1]
            meta = ccache[fp_s]
            if not meta:
                return None
            # sample up to 250 random candidates + check collision vectorized in chunks
            idxs = list(range(len(meta)))
            rr.shuffle(idxs)
            scored_cands = []
            # vectorized overlap filter on first 500 random candidates
            sub_meta = [meta[i] for i in idxs[:1500]]
            # check pad overlap & body overlap with placed
            valid_sub = []
            for item in sub_meta:
                prs = item[3]; bbr = item[4]
                if np.any(rect_gap(prs, placed_pr) < 0.45):
                    continue
                bb_ok = True
                for pb in placed_bodies:
                    if not (bbr[2] + 0.35 <= pb[0] or pb[2] + 0.35 <= bbr[0] or bbr[3] + 0.35 <= pb[1] or pb[3] + 0.35 <= bbr[1]):
                        bb_ok = False; break
                if not bb_ok: continue
                valid_sub.append(item)
            if not valid_sub:
                # search full meta list
                for item in meta:
                    prs = item[3]; bbr = item[4]
                    if np.any(rect_gap(prs, placed_pr) < 0.45): continue
                    bb_ok = True
                    for pb in placed_bodies:
                        if not (bbr[2] + 0.35 <= pb[0] or pb[2] + 0.35 <= bbr[0] or bbr[3] + 0.35 <= pb[1] or pb[3] + 0.35 <= bbr[1]):
                            bb_ok = False; break
                    if bb_ok: valid_sub.append(item)
            if not valid_sub:
                return None

            scored_list = []
            for item in valid_sub:
                cx, cy, deg, prs, bbr, pg = item
                sc_cost = 0.0
                cnt = 0
                for p in pg:
                    n = c['pin_nets'].get(p['num'])
                    if n and n != 'GND':
                        px_, py_ = cx + p['dx'], cy + p['dy']
                        ex_pts = net_pts.get(n, [])
                        if ex_pts:
                            dmin = min(math.hypot(px_ - ex[0], py_ - ex[1]) for ex in ex_pts)
                            sc_cost += dmin * (1.5 if len(ex_pts) <= 2 else 0.5)
                            cnt += 1
                sc_cost = sc_cost / max(cnt, 1)
                scored_list.append((sc_cost, item))
            scored_list.sort(key=lambda t: t[0])
            # pick among top 15 with slight randomness for diverse clusters
            item = scored_list[rr.randrange(min(15, len(scored_list)))][1]
            cx, cy, deg = item[0], item[1], item[2]
            assignment[c['ref']] = (round(cx - 100, 3), round(cy - 100, 3), deg)
            placed_pr = np.vstack([placed_pr, item[3]])
            placed_bodies.append(item[4])
            # update net_pts from candidate pads
            for p in item[5]:
                n = c['pin_nets'].get(p['num'])
                if n and not n.startswith('unconnected-'):
                    net_pts.setdefault(n, []).append((cx + p['dx'], cy + p['dy']))
        # compute total pairwise span cost for power rails to evaluate trial quality
        power_pen = 0.0
        for net in ('5V_IN', 'VSYS', 'VBAT', 'BAT_RAW', '5V_DOCK', 'CH340_DP', 'CH340_DM', 'UART_TX', 'UART_RX'):
            pts = net_pts.get(net, [])
            if pts:
                xs = [p[0] for p in pts]; ys = [p[1] for p in pts]
                power_pen += (max(xs) - min(xs)) + (max(ys) - min(ys))
        return assignment, power_pen

    best_pair = None
    for s in range(120):
        r = run_trial(s)
        if r is None: continue
        a, cost = r
        if best_pair is None or cost < best_pair[1]:
            best_pair = (a, cost)

    assert best_pair is not None, 'Could not place IC anchors!'
    anchors, cost = best_pair
    json.dump(anchors, open(ROOT + '/scripts/manual_ic_anchors.json', 'w'), indent=1)
    print('Saved IC anchors, total power/comm span metric:', round(cost, 1))
    for ref in sorted(anchors):
        print(' ', ref, anchors[ref])


if __name__ == '__main__':
    main()
