"""SMD small-component auto placement for mainboard and dock (.venv Python + numpy)."""
import json, math, random, os, sys
import numpy as np

ROOT = r'D:/prowork/2026-12-29-20-39-26'
sys.path.insert(0, os.path.join(ROOT, 'scripts'))
sys.path.insert(0, os.path.join(ROOT, 'hardware'))
import circuit_def as cd

GEO = json.load(open(os.path.join(ROOT, 'scripts/inkmate_fp_local.json'), encoding='utf-8'))
P = None
import inkmate_params as P


def rot(x, y, deg):
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    return (x * c + y * s, -x * s + y * c)


def rect_gap_matrix(a, b):
    """a: (N,4), b: (M,4) -> signed gap (N,M) (negative if overlap)."""
    a0, a1, a2, a3 = a[:, 0:1], a[:, 1:2], a[:, 2:3], a[:, 3:4]
    b0, b1, b2, b3 = b[:, 0], b[:, 1], b[:, 2], b[:, 3]
    dx = np.maximum(np.maximum(a0 - b2, b0 - a2), 0.0)
    dy = np.maximum(np.maximum(a1 - b3, b1 - a3), 0.0)
    sep = np.hypot(dx, dy)
    ov = np.minimum(np.minimum(a2, b2) - np.maximum(a0, b0), np.minimum(a3, b3) - np.maximum(a1, b1))
    return np.where(sep > 0, sep, -ov)


def gap_vec_to_boxes(a, b, g):
    # returns (N, M) bool: True if a[i] overlaps b[j] inflated by g
    if len(b) == 0:
        return np.zeros((len(a), 0), dtype=bool)
    b2 = np.column_stack([b[:, 0] - g, b[:, 1] - g, b[:, 2] + g, b[:, 3] + g])
    a0, a1, a2, a3 = a[:, 0:1], a[:, 1:2], a[:, 2:3], a[:, 3:4]
    b0, b1, b2, b3 = b2[:, 0], b2[:, 1], b2[:, 2], b2[:, 3]
    return (np.minimum(a2, b2) > np.maximum(a0, b0)) & (np.minimum(a3, b3) > np.maximum(a1, b1))


def pad_geom_for_deg(fp_short, deg):
    info = GEO[fp_short]
    out = []
    for p in info['pads']:
        dx, dy = rot(p['x'], p['y'], deg)
        ang = (p['rot'] + deg) % 180
        swap = not (abs(ang) < 1.0 or abs(ang - 180) < 1.0)
        hw, hh = (p['w'] / 2, p['h'] / 2) if not swap else (p['h'] / 2, p['w'] / 2)
        out.append({'num': p['num'], 'dx': dx, 'dy': dy, 'hw': hw, 'hh': hh,
                    'attr': p['attr'], 'fcu': p['fcu'], 'bcu': p['bcu']})
    return out


def body_box_for_deg(fp_short, deg):
    fb = GEO[fp_short]['fab']
    if fb is None:
        # fallback bounding box of pads
        pg = pad_geom_for_deg(fp_short, 0)
        xs = [p['dx'] for p in pg]; ys = [p['dy'] for p in pg]
        r = (-min(xs) - 1, -min(ys) - 1, max(xs) + 1, max(ys) + 1)
    else:
        r = (fb[0], fb[1], fb[2], fb[3])
    pts = [rot(x, y, deg) for x, y in [(r[0], r[1]), (r[2], r[1]), (r[2], r[3]), (r[0], r[3])]]
    xs = [p[0] for p in pts]; ys = [p[1] for p in pts]
    return (min(xs), min(ys), max(xs), max(ys))


class SMDPlacer:
    def __init__(self, name, comps, board_bounds, cut_rect, notch_rect, uslot_rects, npth_holes, mh_holes, extra_body_forbid, smd_screen_boxes, tall_boxes, ant_ko, fixed_bodies_local, plug_chs_board, fixed_pad_min_gap=0.4):
        self.name = name
        self.comps = [c for c in comps if c['place'] is None]
        self.fx_path = os.path.join(ROOT, 'scripts', f'{name}_fixed_pads.json')
        fx = json.load(open(self.fx_path, encoding='utf-8'))
        self.fixed_pads = fx['pads']
        self.bx0, self.bx1, self.by0, self.by1 = board_bounds
        self.cut = cut_rect
        self.notch = notch_rect
        self.uslots = uslot_rects
        self.npth = npth_holes  # list of (x,y,r)
        self.mh_holes = mh_holes  # list of (x,y,reserve_r_for_smd_pad)
        self.extra_body_forbid = extra_body_forbid
        self.smd_screen = smd_screen_boxes  # boxes z_bot<9.0 -> all SMD avoid
        self.tall_boxes = tall_boxes  # extra boxes avoided by taller SMDs
        self.ko = ant_ko
        self.fixed_bodies_board = []
        for b in fixed_bodies_local:
            self.fixed_bodies_board.append((b[0], b[1], b[2], b[3]))  # already in board coords from fx['fixed']['fab_box']
        self.plug_chs = plug_chs_board

        self.fixed_fcu_pads_arr = np.array([[p['x0'], p['y0'], p['x1'], p['y1']] for p in self.fixed_pads if p['fcu']]) \
            if any(p['fcu'] for p in self.fixed_pads) else np.zeros((0, 4))
        self.fixed_tht_arr = np.array([[p['x0'], p['y0'], p['x1'], p['y1']] for p in self.fixed_pads if p['attr'] == 0]) \
            if any(p['attr'] == 0 for p in self.fixed_pads) else np.zeros((0, 4))

        self.cand_cache = {}

    def static_candidates(self, fp_short):
        if fp_short in self.cand_cache:
            return self.cand_cache[fp_short]
        info = GEO[fp_short]
        tall = fp_short not in (cd.FP_R.split(':')[1], cd.FP_C.split(':')[1])  # non-0805 -> taller
        cand_by_deg = {}
        all_centers = []
        for deg in (0, 90, 180, 270):
            pg = pad_geom_for_deg(fp_short, deg)
            bb = body_box_for_deg(fp_short, deg)
            # use body box + pads union for body footprint
            k_minx = min([p['dx'] - p['hw'] for p in pg] + [bb[0]])
            k_maxx = max([p['dx'] + p['hw'] for p in pg] + [bb[2]])
            k_miny = min([p['dy'] - p['hh'] for p in pg] + [bb[1]])
            k_maxy = max([p['dy'] + p['hh'] for p in pg] + [bb[3]])
            rects_local = np.array([[p['dx'] - p['hw'], p['dy'] - p['hh'], p['dx'] + p['hw'], p['dy'] + p['hh']] for p in pg])
            npr = len(pg)
            all_cx, all_cy = [], []
            valid_pr = []
            valid_body = []
            valid_cent = []
            # grid 1.0mm positions (align SMD pad positions nicely on 0.5mm grid -> centers on 0.5 grid, use 1.0 grid on integer offsets)
            for cx10 in range(int(round((self.bx0 - k_minx + 0.4) * 10)), int(round((self.bx1 - k_maxx - 0.4) * 10)) + 1, 10):
                cx = cx10 / 10.0
                for cy10 in range(int(round((self.by0 - k_miny + 0.4) * 10)), int(round((self.by1 - k_maxy - 0.4) * 10)) + 1, 10):
                    cy = cy10 / 10.0
                    # quick board edge check for pads
                    prs = np.array([[cx + r[0], cy + r[1], cx + r[2], cy + r[3]] for r in rects_local])
                    bbr = np.array([[cx + bb[0], cy + bb[1], cx + bb[2], cy + bb[3]]])
                    if prs[:, 0].min() < self.bx0 + 0.5 or prs[:, 2].max() > self.bx1 - 0.5 or prs[:, 1].min() < self.by0 + 0.5 or prs[:, 3].max() > self.by1 - 0.5:
                        continue
                    # cutout/notch/uslot clearances (0.6mm pad edge)
                    ok = True
                    for o in [self.cut, self.notch] + self.uslots:
                        # vectorized
                        dx = max(o[0] - prs[:, 2].max(), prs[:, 0].min() - o[2], 0)  # conservative bbox gap check via rect matrix below
                    # exact using rect_gap_matrix
                    from place_smd import rect_gap_matrix as _rg
                    for o in [np.array([self.cut]), np.array([self.notch]), np.array(self.uslots)]:
                        if np.any(_rg(prs, o) < 0.6):
                            ok = False; break
                    if not ok: continue
                    # NPTH circle keepout
                    for hx, hy, hr in self.npth:
                        for r in prs:
                            dx = max(r[0] - hx, hx - r[2], 0); dy = max(r[1] - hy, hy - r[3], 0)
                            if math.hypot(dx, dy) < hr + 1.0: ok = False; break
                        if not ok: break
                    if not ok: continue
                    # mounting hole reserve circles
                    for hx, hy, res_r in self.mh_holes:
                        if bbr[0, 0] < hx + res_r and bbr[0, 2] > hx - res_r and bbr[0, 1] < hy + res_r and bbr[0, 3] > hy - res_r:
                            # check each pad rect distance to center >= res_r
                            for r in prs:
                                dx = max(r[0] - hx, hx - r[2], 0); dy = max(r[1] - hy, hy - r[3], 0)
                                if math.hypot(dx, dy) < res_r: ok = False; break
                            if not ok: break
                    if not ok: continue
                    # gap to fixed copper pads (F.Cu and THT)
                    if len(self.fixed_fcu_pads_arr) and np.any(rect_gap_matrix(prs, self.fixed_fcu_pads_arr) < 0.45):
                        continue
                    # avoid fixed body boxes (plastic bodies) inflated 0.2mm (except LED THT body? fab_box covers body only)
                    for fb in self.fixed_bodies_board:
                        if not (bbr[0, 2] + 0.15 <= fb[0] or fb[2] + 0.15 <= bbr[0, 0] or bbr[0, 3] + 0.15 <= fb[1] or fb[3] + 0.15 <= bbr[0, 1]):
                            # allow pads outside body box if body box overlaps? Require whole body box clear of fixed body boxes
                            ok = False; break
                    if not ok: continue
                    # avoid plug channels for tall SMDs
                    if tall:
                        for ch in self.plug_chs:
                            if not (bbr[0, 2] + 0.3 <= ch[0] or ch[2] + 0.3 <= bbr[0, 0] or bbr[0, 3] + 0.3 <= ch[1] or ch[3] + 0.3 <= bbr[0, 1]):
                                ok = False; break
                        if not ok: continue
                    # extra body forbid (MIC module/duct)
                    for eb in self.extra_body_forbid:
                        if not (bbr[0, 2] + 0.3 <= eb[0] or eb[2] + 0.3 <= bbr[0, 0] or bbr[0, 3] + 0.3 <= eb[1] or eb[3] + 0.3 <= bbr[0, 1]):
                            ok = False; break
                    if not ok: continue
                    # antenna keepout: forbid pads inside ko (margin 0.3) and component anchor inside ko
                    if self.ko is not None:
                        if self.ko[0] <= cx <= self.ko[2] and self.ko[1] <= cy <= self.ko[3]:
                            ok = False
                        for r in prs:
                            if r[0] < self.ko[2] + 0.3 and r[2] > self.ko[0] - 0.3 and r[1] < self.ko[3] + 0.3 and r[3] > self.ko[1] - 0.3:
                                ok = False; break
                        if not ok: continue
                    # screen SMD boxes
                    for sb in self.smd_screen + (self.tall_boxes if tall else []):
                        for r in list(prs) + [bbr[0]]:
                            if r[0] < sb[2] + 0.25 and r[2] > sb[0] - 0.25 and r[1] < sb[3] + 0.25 and r[3] > sb[1] - 0.25:
                                ok = False; break
                        if not ok: break
                    if not ok: continue
                    all_cx.append(cx); all_cy.append(cy)
                    valid_pr.append(prs); valid_body.append(bbr[0])
            arr_cent = np.array(list(zip(all_cx, all_cy))) if all_cx else np.zeros((0, 2))
            cand_by_deg[deg] = {'cent': arr_cent, 'pr': np.array(valid_pr) if valid_pr else np.zeros((0, 0, 4)),
                                'body': np.array(valid_body) if valid_body else np.zeros((0, 4)),
                                'pg': pg}
        self.cand_cache[fp_short] = cand_by_deg
        return cand_by_deg


def run_smd_place(name):
    import circuit_def as cd
    if name == 'mainboard':
        comps = cd.build_mainboard()
        bx = (51.0, 149.0, 68.0, 132.0)
        cut = (59.5, 94.5, 113.5, 129.5)
        notch = (129.5, 79.0, 150.0, 102.0)
        uslots = [(50.5, -25.55 - 3.4 + 100, 52.9, -25.55 + 3.4 + 100), (50.5, 7.55 - 3.4 + 100, 52.9, 7.55 + 3.4 + 100)]
        npth = [(137.6, -25.55 + 100, 3.0), (137.6, 7.55 + 100, 3.0)]
        L = P.LAYOUT
        # M2 mount holes from fixed file MH1..4 (drill 2.2 -> reserve center dist >= 3.3mm for SMD pads)
        fx = json.load(open(os.path.join(ROOT, 'scripts/mainboard_fixed_pads.json'), encoding='utf-8'))
        mh_holes = []
        for f in fx['fixed']:
            if f['ref'] in ('MH1', 'MH2', 'MH3', 'MH4'):
                mh_holes.append((f['x'], f['y'], 3.2))
            elif f['ref'] in ('MH5', 'MH6'):
                pass  # handled in npth
        mic_b = [v for v in L['mic']['module_box_k']]
        mic_board = (mic_b[0] + 100, mic_b[1] + 100, mic_b[2] + 100, mic_b[3] + 100)
        extra_body = [mic_board]
        # screen SMD boxes in local -> board (+100)
        scr_local = [
            (-25.6, -15.6, -20.0, -11.2, 8.2), (-26.5, -11.0, -19.9, -1.4, 9.5), (-31.8, -16.4, -27.9, -13.0, 10.4),
            (-36.75, -16.3, -32.75, -0.95, 10.85), (-31.7, -12.65, -28.4, -0.95, 10.85), (-45.6, -15.5, -39.0, 1.0, 9.6),
            (10.2, -12.2, 22.3, -0.3, 10.4), (-1.75, -11.2, 6.95, -3.8, 10.5), (-1.7, -3.2, 6.0, -1.1, 10.85),
            (-13.35, -12.3, -7.9, -10.3, 10.85),
        ]
        smd_boxes = [(a + 100, b + 100, c + 100, d + 100) for a, b, c, d, z in scr_local if z < 9.0]
        tall_boxes = [(a + 100, b + 100, c + 100, d + 100) for a, b, c, d, z in scr_local if 9.0 <= z < 10.0]
        ko_l = L['ESP32']['ko']
        ko = (ko_l[0] + 100, max(ko_l[1] + 100, bx[2]), ko_l[2] + 100, min(ko_l[3] + 100, bx[3]))
        fixed_bodies_local = [tuple(f['fab_box']) for f in fx['fixed'] if f['ref'] not in ('MH1','MH2','MH3','MH4','MH5','MH6')]
        # fab_box in dump was local (without +100) -> add 100
        fixed_bodies_local = [(a + 100, b + 100, c + 100, d + 100) for a, b, c, d in fixed_bodies_local]
        plug_chs_board = []
        for chs in ('ep1_ch', 'ep2_ch', 'jb_ch'):
            for ch in L.get(chs, []):
                pass
        # get ep1_ch etc from L if present (L doesn't have ch, compute approximate from placed headers? skip plug ch for 0805, include for tall via bodies already)
    else:
        comps = cd.build_dock()
        # dock board local center (0,0) size 60x68 -> board coords X[70,130], Y[66,134]
        bx = (70.0, 130.0, 66.0, 134.0)
        cut = (-1000.0, -1000.0, -999.0, -999.0); notch = (-1000.0, -1000.0, -999.0, -999.0)
        uslots = [(-1000.0, -1000.0, -999.0, -999.0)]
        npth = []
        # NPTH mount holes MH1..4 at local (±24,-30),(±24,22) -> board (+100,+100)
        mh_holes = [(76.0, 70.0, 3.5), (124.0, 70.0, 3.5), (76.0, 122.0, 3.5), (124.0, 122.0, 3.5)]
        # magnet windows in dock local (u=±22, v=-18.5) 11.2x11.2 -> forbid SMDs inside magnet windows!
        mw1 = (-22 + 100 - 6.0, -18.5 + 100 - 6.0, -22 + 100 + 6.0, -18.5 + 100 + 6.0)
        mw2 = (22 + 100 - 6.0, -18.5 + 100 - 6.0, 22 + 100 + 6.0, -18.5 + 100 + 6.0)
        extra_body = [mw1, mw2]
        smd_boxes = []; tall_boxes = []; ko = None
        fx = json.load(open(os.path.join(ROOT, 'scripts/dock_fixed_pads.json'), encoding='utf-8'))
        fixed_bodies_local = [(f['fab_box'][0]+100, f['fab_box'][1]+100, f['fab_box'][2]+100, f['fab_box'][3]+100) for f in fx['fixed'] if not f['ref'].startswith('MH') and not f['ref'].startswith('J2') and not f['ref'].startswith('J3') and not f['ref'].startswith('J4') and not f['ref'].startswith('J5') and not f['ref'].startswith('J6') and not f['ref'].startswith('J7') and not f['ref'].startswith('J8') and not f['ref'].startswith('J9')]
        # Actually dock fixed pads from Pogo/wire pads have no F.Fab body or tiny box; simpler only avoid USB-C body box:
        fixed_bodies_local = [tuple(f['fab_box']) for f in fx['fixed'] if f['ref'] == 'J1']
        fixed_bodies_local = [(a+100 if f['fab_box'][0] < 50 else a, b+100 if f['fab_box'][1] < 40 else b, c+100 if f['fab_box'][2] < 50 else c, d+100 if f['fab_box'][3] < 40 else d) for f in fx['fixed'] if f['ref'] == 'J1' for a,b,c,d in [f['fab_box']]]
        # check fab_box units in dock_fixed_pads.json (we subtracted OFFSET in prepare_fixed so fab_box is LOCAL)
        fab = fx['fixed'][ [i for i,f in enumerate(fx['fixed']) if f['ref']=='J1'][0] ]['fab_box']
        fixed_bodies_local = [(fab[0]+100, fab[1]+100, fab[2]+100, fab[3]+100)]
        plug_chs_board = []

    # clean body boxes from fx['fixed'] using fab_board (board coords), only for components with physical bodies (skip WirePad, MH, test pads)
    fixed_bodies_local = []
    for f in fx['fixed']:
        if f['short'] in ('Conn_01x01', 'MountingHole') or f['ref'].startswith('MH') or f['ref'].startswith('TP'):
            continue
        fb = f['fab_board']
        fixed_bodies_local.append(tuple(fb))
    npth_all = []
    for p in fx['pads']:
        if p['attr'] == 3:
            hr = (p['w'] + p['h']) / 4.0 if p['w'] > 0 else p['drill'] / 2.0
            npth_all.append((p['x'], p['y'], hr))
    placer = SMDPlacer(name, comps, bx, cut, notch, uslots, npth_all, mh_holes, extra_body, smd_boxes, tall_boxes,
                       ko, fixed_bodies_local, plug_chs_board)

    # For mainboard SMD candidate static check: fix cut/notch rect empty case
    placer.cut = cut if cut[2] > cut[0] else (-1000, -1000, -999, -999)
    placer.notch = notch if notch[2] > notch[0] else (-1000, -1000, -999, -999)

    rng = random.Random(20261230 + (0 if name == 'mainboard' else 1))

    # Precompute candidate lists per component footprint
    comp_cands = []
    for c in placer.comps:
        fp_short = c['fp'].split(':')[1]
        cdg = placer.static_candidates(fp_short)
        comp_cands.append((c, fp_short, cdg))
        print(f'  {c["ref"]} ({c["value"]}) fp={fp_short}: static cand counts', {d: len(cdg[d]['cent']) for d in (0,90,180,270)})

    # Initial placement: place near net fixed-pad centroid or board center random
    net_fixed = {}
    for p in placer.fixed_pads:
        n = p['net']
        if n and not n.startswith('unconnected-') and n != 'GND':
            net_fixed.setdefault(n, []).append((p['x'], p['y']))

    placement = {}  # ref -> (cx, cy, deg, pr_arr(N,4), body_arr(4,), pads_info(list of (num,x,y)))
    for c, fp_short, cdg in comp_cands:
        # target anchor = mean of fixed pad positions of its nets
        nets = [n for n in c['pin_nets'].values() if n and n != 'GND' and n in net_fixed]
        if nets:
            pts = [pt for n in nets for pt in net_fixed[n]]
            tx = sum(p[0] for p in pts) / len(pts); ty = sum(p[1] for p in pts) / len(pts)
        else:
            tx, ty = (bx[0]+bx[1])/2, (bx[2]+bx[3])/2
        # pick random valid initial among candidates within 15mm of target (or all if none)
        pool = []
        for deg, d in cdg.items():
            if len(d['cent']):
                dists = np.hypot(d['cent'][:, 0] - tx, d['cent'][:, 1] - ty)
                idx = np.where(dists < 22.0)[0]
                if len(idx):
                    for i in idx[:400]:
                        pool.append((tx * 0 + float(d['cent'][i][0]), float(d['cent'][i][1]), deg, i))
        if not pool:
            # fallback any candidate
            for deg, d in cdg.items():
                for i in range(min(200, len(d['cent']))):
                    pool.append((float(d['cent'][i][0]), float(d['cent'][i][1]), deg, i))
        cx, cy, deg, idx = rng.choice(pool)
        d = cdg[deg]
        placement[c['ref']] = [cx, cy, deg, d['pr'][idx].copy(), d['body'][idx].copy()]

    def pad_pts_for(ref, cx, cy, pr):
        # derive pad centers from pr rects & map to net by matching pin net list order
        pass

    # build mapping ref -> list of (pin_num, net) unique non-None non-GND nets with count
    def net_hpwl_with(ref, cand_cents_by_net):
        # compute sum HPWL for all nets of ref given candidate points per net and all other points (fixed + placed)
        total = 0.0
        for n, cpts in cand_cents_by_net.items():
            if n == 'GND' or not n: continue
            pts = []
            # fixed pads on net n
            pts.extend(net_fixed.get(n, []))
            # other placed SMD pads on net n
            for oref, (ocx, ocy, odeg, opr, ob) in placement.items():
                if oref == ref: continue
                oc = comp_by_ref[oref]
                # compute other pad centers from opr
                for idxp, p in enumerate(pad_order_cache[oref]):
                    pass
            # faster: maintain global net_points dict computed outside
        return total

    # Simpler: maintain net_points dict net -> list of (owner_ref, x, y) updated on each move!
    comp_by_ref = {c['ref']: c for c in placer.comps}
    fp_pads_local_cache = {}

    def points_of_placement(ref, cx, cy, deg):
        fp_short = comp_by_ref[ref]['fp'].split(':')[1]
        key = (fp_short, deg)
        if key not in fp_pads_local_cache:
            pg = pad_geom_for_deg(fp_short, deg)
            # merge by pin net: list of (pin_num, dx, dy)
            fp_pads_local_cache[key] = pg
        pg = fp_pads_local_cache[key]
        res = {}
        for p in pg:
            net = comp_by_ref[ref]['pin_nets'].get(str(p['num']), None)
            # for Conn_01x07? SMD comps don't include connectors; R/C/SOT have 1:1 pin nets
            if net and net != 'GND':
                res.setdefault(net, []).append((cx + p['dx'], cy + p['dy']))
        return res

    # maintain net_points: dict net -> dict owner_ref -> list of (x,y)
    net_points = {}
    for n, pts in net_fixed.items():
        net_points[n] = {'FIXED': pts}
    net_pads_rects = {}  # ref -> pr array

    def refresh_owner_points(ref):
        cx, cy, deg, pr, b = placement[ref]
        pts_map = points_of_placement(ref, cx, cy, deg)
        for n in list(net_points.keys()):
            net_points[n].pop(ref, None)
        for n, pts in pts_map.items():
            net_points.setdefault(n, {})[ref] = pts
        # also GND for collision? collision uses placement pr directly

    for ref in placement:
        refresh_owner_points(ref)

    def candidate_valid_mask(ref, pr_cands, body_cands):
        # vectorized: pr_cands (K, P, 4), body_cands (K,4)
        K = pr_cands.shape[0]
        ok = np.ones(K, dtype=bool)
        # check against other placed SMD pads and bodies
        other_pr = []
        other_bodies = []
        for oref, (ocx, ocy, odeg, opr, ob) in placement.items():
            if oref == ref: continue
            other_pr.append(opr)
            other_bodies.append(ob)
        if other_pr:
            opr_all = np.vstack(other_pr)  # (M,4)
            ob_all = np.array(other_bodies)
            # for each candidate k compute min rect_gap to any other pad
            # K*P*M can be ~300*16*400=1.9M -> fine via chunking
            chunk = 100
            for k0 in range(0, K, chunk):
                k1 = min(K, k0 + chunk)
                sub = pr_cands[k0:k1].reshape((k1 - k0) * pr_cands.shape[1], 4)
                # min signed gap per candidate over all other pads: max overlap? min gap across pads:
                gm = rect_gap_matrix(sub, opr_all).min(axis=1).reshape(k1 - k0, -1).min(axis=1)
                ok[k0:k1] &= (gm >= 0.35)
            # body overlap check (bodies shouldn't overlap)
            if len(ob_all):
                bad_b = np.zeros(K, dtype=bool)
                for j in range(len(ob_all)):
                    b = ob_all[j]
                    bad_b |= (body_cands[:, 2] + 0.25 > b[0]) & (body_cands[:, 0] - 0.25 < b[2]) & \
                             (body_cands[:, 3] + 0.25 > b[1]) & (body_cands[:, 1] - 0.25 < b[3])
                ok &= ~bad_b
        return ok

    def score_candidates(ref, cands_sub, pr_sub):
        # cands_sub: (S,2), compute total HPWL after placing ref
        # precompute other points lists per net (excluding ref)
        other_net_xy = {}
        c_nets = list(c['pin_nets'].values()) if False else None
        cobj = comp_by_ref[ref]
        # determine candidate pad offsets per net for current deg computed outside? Pass deg too!
        return 0.0

    # Run iterative optimization passes (5 passes)
    for it in range(6):
        order = list(placement.keys())
        rng.shuffle(order)
        moves = 0
        for ref in order:
            cobj = comp_by_ref[ref]
            fp_short = cobj['fp'].split(':')[1]
            cdg = placer.cand_cache[fp_short]
            cx_cur, cy_cur, deg_cur, pr_cur, b_cur = placement[ref]
            best_score = None
            best_choice = None

            # evaluate up to 450 candidates per deg (subset near current or random global)
            cand_entries = []  # (cx, cy, deg, idx_in_cand)
            for deg, d in cdg.items():
                cents = d['cent']
                if len(cents) == 0: continue
                dist = np.hypot(cents[:, 0] - cx_cur, cents[:, 1] - cy_cur)
                idx_near = np.argsort(dist)[:60]
                idx_rand = rng.sample(range(len(cents)), min(40, len(cents)))
                idxs = list(set(idx_near.tolist() + list(idx_rand)))
                for i in idxs:
                    cand_entries.append((float(cents[i][0]), float(cents[i][1]), deg, i))
            # precompute other points per net once
            other_np = {}
            for n, owners in net_points.items():
                if n == 'GND': continue
                pts = []
                for oref, plist in owners.items():
                    if oref != ref: pts.extend(plist)
                other_np[n] = pts

            # compute for chunks of candidates of same deg to vectorize collision
            # group indices by deg
            by_deg = {}
            for ci, entry in enumerate(cand_entries):
                by_deg.setdefault(entry[2], []).append(ci)
            valid_flags = np.zeros(len(cand_entries), dtype=bool)
            for deg, cis in by_deg.items():
                pr_c = np.array([cdg[deg]['pr'][cand_entries[ci][3]] for ci in cis])
                b_c = np.array([cdg[deg]['body'][cand_entries[ci][3]] for ci in cis])
                vm = candidate_valid_mask(ref, pr_c, b_c)
                for j, ci in enumerate(cis):
                    valid_flags[ci] = vm[j]

            for ci, (cx, cy, deg, di) in enumerate(cand_entries):
                if not valid_flags[ci]:
                    continue
                # compute pad positions for candidate via local offsets
                pg = pad_geom_for_deg(fp_short, deg)
                cand_pts = {}
                for p in pg:
                    net = cobj['pin_nets'].get(str(p['num']), None)
                    if net and net != 'GND':
                        cand_pts.setdefault(net, []).append((cx + p['dx'], cy + p['dy']))
                sc = 0.0
                for n, cpts in cand_pts.items():
                    allx = [pt[0] for pt in cpts] + [pt[0] for pt in other_np.get(n, [])]
                    ally = [pt[1] for pt in cpts] + [pt[1] for pt in other_np.get(n, [])]
                    if allx:
                        sc += (max(allx) - min(allx)) + (max(ally) - min(ally))
                # tiny distance tiebreaker to current for stability + decoupling closeness bonus
                sc += 0.05 * math.hypot(cx - cx_cur, cy - cy_cur)
                if best_score is None or sc < best_score:
                    best_score = sc
                    best_choice = (cx, cy, deg)
            if best_choice is not None and best_choice != (cx_cur, cy_cur, deg_cur):
                ncx, ncy, ndeg = best_choice
                cd_obj = cdg[ndeg]
                # find exact index for chosen coords
                cents = cd_obj['cent']
                idx = int(np.argmin(np.hypot(cents[:, 0] - ncx, cents[:, 1] - ncy)))
                placement[ref] = [ncx, ncy, ndeg, cd_obj['pr'][idx].copy(), cd_obj['body'][idx].copy()]
                refresh_owner_points(ref)
                moves += 1
        print(f'[{name}] SMD opt pass {it}: {moves} moves')

    # Output placements in LOCAL coords (subtract +100 offset) for both boards
    out_local = {}
    for ref, (cx, cy, deg, pr, b) in placement.items():
        out_local[ref] = [round(cx - 100.0, 3), round(cy - 100.0, 3), deg]
    json.dump(out_local, open(os.path.join(ROOT, 'scripts', f'{name}_smd_placement.json'), 'w'), indent=1)
    print(f'[{name}] saved {len(out_local)} SMD placements to {name}_smd_placement.json')
    return out_local


if __name__ == '__main__':
    import traceback
    for nm in ('mainboard', 'dock'):
        out_p = os.path.join(ROOT, 'scripts', f'{nm}_smd_placement.json')
        if os.path.exists(out_p):
            os.remove(out_p)
        try:
            run_smd_place(nm)
        except Exception as e:
            traceback.print_exc()
            print(f'FAILED {nm}: {e}')
    for nm in ('mainboard', 'dock'):
        pth = os.path.join(ROOT, 'scripts', f'{nm}_smd_placement.json')
        print('EXISTS_CHECK', nm, os.path.exists(pth))
    sys.exit(0)
