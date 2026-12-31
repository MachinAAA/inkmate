import sys
sys.path.insert(0, r'D:/prowork/2026-12-29-20-39-26/scripts')
import anchor_11_clean as a

# instrument precompute by executing its code with counting hooks: simplest re-run a copy of loop conditions with counters
fp_short = 'SOIC-16_3.9x9.9mm_P1.27mm'
ztop = a.ZTOP_MAP[fp_short]
import numpy as np, math
from kisexp import *
counters = {'start': 0, 'board': 0, 'cut_pad': 0, 'body_u_p1v': 0, 'npth': 0, 'mh2': 0, 'ko': 0, 'mic_duct': 0, 'screen': 0}
samples_last = []
for deg in (0,):
    pg = []
    for p in a.GEO[fp_short]['pads']:
        if p['attr'] == 3: continue
        dx, dy = a.rot(p['x'], p['y'], deg)
        ang = (p['rot'] + deg) % 180
        swap = not (abs(ang) < 1 or abs(ang - 180) < 1)
        hw, hh = (p['w']/2, p['h']/2) if not swap else (p['h']/2, p['w']/2)
        pg.append((str(p['num']), dx, dy, hw, hh))
    fb = a.GEO[fp_short]['fab']
    xs_p = [p[1] - p[3] for p in pg]; ys_p = [p[2] - p[4] for p in pg]
    xs_q = [p[1] + p[3] for p in pg]; ys_q = [p[2] + p[4] for p in pg]
    pr_ext = (min(xs_p), min(ys_p), max(xs_q), max(ys_q))
    bpts = [a.rot(x, y, deg) for x, y in [(fb[0], fb[1]), (fb[2], fb[1]), (fb[2], fb[3]), (fb[0], fb[3])]]
    bxs = [q[0] for q in bpts]; bys = [q[1] for q in bpts]
    bbf = (min(bxs), min(bys), max(bxs), max(bys))
    bb = (min(bbf[0], pr_ext[0]), min(bbf[1], pr_ext[1]), max(bbf[2], pr_ext[2]), max(bbf[3], pr_ext[3]))
    print('bb local:', bb, 'pr_ext:', pr_ext)
    for cx10 in range(int(math.ceil((51.5 - bb[0]) * 10)), int(math.floor((148.5 - bb[2]) * 10)) + 1, 5):
        cx = cx10 / 10.0
        for cy10 in range(int(math.ceil((68.5 - bb[1]) * 10)), int(math.floor((131.5 - bb[3]) * 10)) + 1, 5):
            cy = cy10 / 10.0
            prs = np.array([[cx + p[1] - p[3], cy + p[2] - p[4], cx + p[1] + p[3], cy + p[2] + p[4]] for p in pg])
            bbr = (cx + bb[0], cy + bb[1], cx + bb[2], cy + bb[3])
            counters['start'] += 1
            if prs[:, 0].min() < 51.6 or prs[:, 2].max() > 148.4 or prs[:, 1].min() < 68.6 or prs[:, 3].max() > 131.4: continue
            counters['board'] += 1
            ok = True
            for o in (a.CUT_B, a.P1N_B) + tuple(a.USLOT_B):
                if np.any(a.rect_gap(prs, np.array([o])) < 0.8): ok = False; break
            if not ok: continue
            counters['cut_pad'] += 1
            P1V_B = (131.5, 79.4, 148.5, 101.2)
            for uo in a.USLOT_B + [P1V_B]:
                if not (bbr[2] + 0.4 <= uo[0] or uo[2] + 0.4 <= bbr[0] or bbr[3] + 0.4 <= uo[1] or uo[3] + 0.4 <= bbr[1]): ok = False; break
            if not ok: continue
            counters['body_u_p1v'] += 1
            for hx, hy, hr in a.npth_list:
                dx = np.maximum(np.maximum(prs[:, 0] - hx, hx - prs[:, 2]), 0.0)
                dy = np.maximum(np.maximum(prs[:, 1] - hy, hy - prs[:, 3]), 0.0)
                if np.any(np.hypot(dx, dy) < hr + 1.0): ok = False; break
            if not ok: continue
            counters['npth'] += 1
            for hx, hy in a.mh2_centers:
                dx = np.maximum(np.maximum(prs[:, 0] - hx, hx - prs[:, 2]), 0.0)
                dy = np.maximum(np.maximum(prs[:, 1] - hy, hy - prs[:, 3]), 0.0)
                if np.any(np.hypot(dx, dy) < 2.8): ok = False; break
            if not ok: continue
            counters['mh2'] += 1
            if a.KO_B[0] <= cx <= a.KO_B[2] and a.KO_B[1] <= cy <= a.KO_B[3]: continue
            for r in prs:
                if r[0] < a.KO_B[2] + 0.3 and r[2] > a.KO_B[0] - 0.3 and r[1] < a.KO_B[3] + 0.3 and r[3] > a.KO_B[1] - 0.3: ok = False; break
            if not ok: continue
            counters['ko'] += 1
            for mb_ in (a.MIC_B, a.DUCT_B):
                if not (bbr[2] + 0.4 <= mb_[0] or mb_[2] + 0.4 <= bbr[0] or bbr[3] + 0.4 <= mb_[1] or mb_[3] + 0.4 <= bbr[1]): ok = False; break
            if not ok: continue
            counters['mic_duct'] += 1
            for sx0, sy0, sx1, sy1, szb in a.SCR_SMD_B:
                if szb < ztop + 0.4 and not (bbr[2] + 0.2 <= sx0 or sx1 + 0.2 <= bbr[0] or bbr[3] + 0.2 <= sy0 or sy1 + 0.2 <= bbr[1]): ok = False; break
            if not ok: continue
            counters['screen'] += 1
            samples_last.append((cx-100, cy-100))
print('funnel:', counters)
print('survivors local coords sample:', samples_last[:30])

n_pad_ok = 0; n_body_ok = 0; n_both = 0
for cx_l, cy_l in samples_last:
    cx, cy = cx_l + 100, cy_l + 100
    deg = 0
    # rebuild prs & bbr
    pg = []
    for p in a.GEO[fp_short]['pads']:
        if p['attr'] == 3: continue
        pg.append((p['x'], p['y'], p['w']/2, p['h']/2))
    prs = np.array([[cx + dx - hw, cy + dy - hh, cx + dx + hw, cy + dy + hh] for dx, dy, hw, hh in pg])
    bbr = (cx + bb[0], cy + bb[1], cx + bb[2], cy + bb[3])
    pok = not np.any(a.rect_gap(prs, a.fixed_pads_np) < 0.45)
    bok = True
    for fb in a.fixed_bodies:
        if not (bbr[2] + 0.3 <= fb[0] or fb[2] + 0.3 <= bbr[0] or bbr[3] + 0.3 <= fb[1] or fb[3] + 0.3 <= bbr[1]):
            bok = False; break
    n_pad_ok += int(pok); n_body_ok += int(bok); n_both += int(pok and bok)
print('separate pass on survivors: pad_ok=', n_pad_ok, 'body_ok=', n_body_ok, 'both=', n_both)
# find culprit fb for first survivor failing body
cx, cy = samples_last[0][0]+100, samples_last[0][1]+100
bbr = (cx + bb[0], cy + bb[1], cx + bb[2], cy + bb[3])
for f in fx_list if False else []: pass
fx = a.fx
for f in a.fx['fixed']:
    fb = f['fab_board']
    bbr2 = bbr
    if not (bbr2[2] + 0.3 <= fb[0] or fb[2] + 0.3 <= bbr2[0] or bbr2[3] + 0.3 <= fb[1] or fb[3] + 0.3 <= bbr2[1]):
        print('blocking fb for first survivor:', f['ref'], fb, 'bbr=', bbr2)
        break
