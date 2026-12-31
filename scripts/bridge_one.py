import wx
wx.DisableAsserts()
"""One stateless bridge attempt on current board .kicad_pcb (fresh KiCad python process).
Args: name target_idx soft_flag(0/1) seed soft_cost
Writes scripts/bridge_one_result.json and never exits nonzero.
"""
import heapq
import json
import math
import os
import re
import sys

import numpy as np
import pcbnew

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import repair_board as rb

ROOT = rb.ROOT


def point_seg_dist(px, py, x1, y1, x2, y2):
    vx, vy = x2 - x1, y2 - y1
    L2 = vx * vx + vy * vy
    if L2 < 1e-14:
        return math.hypot(px - x1, py - y1)
    t = max(0.0, min(1.0, ((px - x1) * vx + (py - y1) * vy) / L2))
    return math.hypot(px - (x1 + t * vx), py - (y1 + t * vy))


def exact_seg_dist(x1, y1, x2, y2, x3, y3, x4, y4):
    def cross(ax, ay, bx, by):
        return ax * by - ay * bx
    o1 = cross(x2 - x1, y2 - y1, x3 - x1, y3 - y1)
    o2 = cross(x2 - x1, y2 - y1, x4 - x1, y4 - y1)
    o3 = cross(x4 - x3, y4 - y3, x1 - x3, y1 - y3)
    o4 = cross(x4 - x3, y4 - y3, x2 - x3, y2 - y3)
    if o1 * o2 < 0 and o3 * o4 < 0:
        return 0.0
    return min(point_seg_dist(x1, y1, x3, y3, x4, y4), point_seg_dist(x2, y2, x3, y3, x4, y4),
               point_seg_dist(x3, y3, x1, y1, x2, y2), point_seg_dist(x4, y4, x1, y1, x2, y2))


def net_code_from_desc(desc, r):
    m = re.search(r'\[([^\]]+)\]', desc)
    if not m:
        return None
    nm = m.group(1)
    for nc, no in r.net_obj_by_nc.items():
        if no is not None and (no.GetNetname() == nm or no.GetNetname().lstrip('/') == nm.lstrip('/')):
            return nc
    return None


def layers_from_desc(desc):
    has_f = 'F.Cu' in desc
    has_b = 'B.Cu' in desc
    if has_f and not has_b:
        return [0]
    if has_b and not has_f:
        return [1]
    return [0, 1]


def cells_near_pos(r, pos, layers, nc, stb, max_cells=30):
    gx0, gy0 = int(round((pos['x'] - r.gx0) / rb.PITCH)), int(round((pos['y'] - r.gy0) / rb.PITCH))
    cand = []
    for dy in range(-4, 5):
        for dx in range(-4, 5):
            gx, gy = gx0 + dx, gy0 + dy
            d = math.hypot(dx * rb.PITCH, dy * rb.PITCH)
            if d > 0.6:
                continue
            for L in layers:
                if r.cell_ok(L, gy, gx, nc, stb):
                    cand.append((d, (0 if L == 0 else r.H * r.W) + gy * r.W + gx))
    cand.sort(key=lambda x: x[0])
    cells = [nid for _, nid in cand]
    if len(cells) < 6:
        # Fallback: pos is guaranteed on item copper by KiCad DRC, allow nearby grid cells directly
        fallback = []
        for L in layers:
            for dy in range(-3, 4):
                for dx in range(-3, 4):
                    if math.hypot(dx * rb.PITCH, dy * rb.PITCH) <= 0.55:
                        gx, gy = gx0 + dx, gy0 + dy
                        if 0 <= gx < r.W and 0 <= gy < r.H:
                            fallback.append((math.hypot(dx, dy), (0 if L == 0 else r.H * r.W) + gy * r.W + gx))
        fallback.sort(key=lambda x: x[0])
        cells = list(dict.fromkeys([nid for _, nid in fallback] + cells))[:40]
    return cells


def build_paths_from_astar(r, path):
    # Returns runs as (L, [(x,y),...]) in mm (pure x,y!)
    HW = r.H * r.W
    pts = []
    for nid in path:
        L = 0 if nid < HW else 1
        rr = nid if nid < HW else nid - HW
        gy, gx = divmod(rr, r.W)
        pts.append((L, round(r.gx0 + gx * rb.PITCH, 4), round(r.gy0 + gy * rb.PITCH, 4)))
    runs = []
    vias = []
    i = 0
    while i < len(pts):
        L = pts[i][0]
        run = [(pts[i][1], pts[i][2])]
        j = i + 1
        while j < len(pts) and pts[j][0] == L:
            run.append((pts[j][1], pts[j][2])); j += 1
        simp = [run[0]]
        for k in range(1, len(run) - 1):
            ax, ay = run[k][0] - simp[-1][0], run[k][1] - simp[-1][1]
            bx, by = run[k + 1][0] - run[k][0], run[k + 1][1] - run[k][1]
            if abs(ax * by - ay * bx) > 1e-9 or (ax * bx + ay * by <= 0):
                simp.append(run[k])
        if len(run) > 1:
            simp.append(run[-1])
        clean = []
        for q in run if False else simp:
            if not clean or abs(clean[-1][0] - q[0]) > 1e-7 or abs(clean[-1][1] - q[1]) > 1e-7:
                clean.append(q)
        runs.append((L, clean))
        if j < len(pts) and pts[j][0] != L:
            vias.append((run[-1][0], run[-1][1]))
        i = j
    return runs, vias


def astar_bridge(r, src, dst, gx_t, gy_t, nc, via_cost, w_heur, max_expand, soft_cost=0.0):
    stb = r.static_track_bad(nc)
    vsb = r.static_via_bad(nc)
    HW = r.H * r.W
    W = r.W
    goal_set = set(dst)
    if not src or not goal_set:
        return None

    # Flat 1D python lists: index = layer*HW + gy*W + gx -> fast native indexing
    stb_l0 = stb[0].ravel().tolist(); stb_l1 = stb[1].ravel().tolist()
    tok_l0 = r.track_obs[0].ravel().tolist(); tok_l1 = r.track_obs[1].ravel().tolist()

    if not hasattr(r, '_via_hard_track_mask'):
        vm = np.zeros((2, r.H, r.W), dtype=bool)
        for tr in list(r.board.GetTracks()):
            if isinstance(tr, pcbnew.PCB_VIA):
                pos = tr.GetPosition()
                vx_m, vy_m = pos.x / 1e6, pos.y / 1e6
                rad = (tr.GetWidth() / 1e6) / 2.0 + 0.1 + 0.22
                ix0 = max(0, int(math.floor((vx_m - rad - r.gx0) / rb.PITCH)) - 1)
                ix1 = min(r.W - 1, int(math.ceil((vx_m + rad - r.gx0) / rb.PITCH)) + 1)
                iy0 = max(0, int(math.floor((vy_m - rad - r.gy0) / rb.PITCH)) - 1)
                iy1 = min(r.H - 1, int(math.ceil((vy_m + rad - r.gy0) / rb.PITCH)) + 1)
                if ix0 <= ix1 and iy0 <= iy1:
                    s = (slice(iy0, iy1 + 1), slice(ix0, ix1 + 1))
                    XX = r.px[s[1]][None, :] - vx_m; YY = r.py[s[0]][:, None] - vy_m
                    m = (XX * XX + YY * YY) < rad * rad
                    vm[0][s] |= m; vm[1][s] |= m
        r._via_hard_track_mask = vm
    vh_l0 = r._via_hard_track_mask[0].ravel().tolist()
    vh_l1 = r._via_hard_track_mask[1].ravel().tolist()

    def h_fn(nid):
        off = nid if nid < HW else nid - HW
        gy, gx = divmod(off, W)
        dx = abs(gx - gx_t); dy = abs(gy - gy_t)
        return (dx if dx > dy else dy) + 0.41421356 * (dx if dx < dy else dy)

    vsb_flat = vsb.ravel().tolist()

    g_score = {}
    parent = {}
    heap = []
    for s in src:
        g_score[s] = 0.0
        heap.append((w_heur * h_fn(s), 0.0, s))
    heapq.heapify(heap)
    closed = set()
    SQ2 = 1.41421356
    ex = 0
    while heap:
        f, g, cur = heapq.heappop(heap)
        if cur in closed:
            continue
        closed.add(cur)
        if cur in goal_set:
            out = [cur]
            while cur in parent:
                cur = parent[cur]; out.append(cur)
            out.reverse()
            return out
        ex += 1
        if ex > max_expand:
            return None
        is_l0 = cur < HW
        base = 0 if is_l0 else HW
        stb_l = stb_l0 if is_l0 else stb_l1
        tok_l = tok_l0 if is_l0 else tok_l1
        vh_l = vh_l0 if is_l0 else vh_l1
        off = cur - base
        gy, gx = divmod(off, W)

        for dx, dy, mc in ((1,0,1.0),(-1,0,1.0),(0,1,1.0),(0,-1,1.0),(1,1,SQ2),(1,-1,SQ2),(-1,1,SQ2),(-1,-1,SQ2)):
            nx, ny = gx + dx, gy + dy
            if nx < 0 or ny < 0 or nx >= W or ny >= r.H:
                continue
            noff = ny * W + nx
            nn = base + noff
            if nn in closed or stb_l[noff] or vh_l[noff]:
                continue
            t = tok_l[noff]
            tr_ok = (t == 0 or t == nc)
            if not tr_ok and soft_cost <= 0:
                continue
            if dx and dy:
                side1 = gy * W + nx
                side2 = ny * W + gx
                if stb_l[side1] or stb_l[side2] or vh_l[side1] or vh_l[side2]:
                    continue
            extra = 0.0 if (tr_ok or nn in goal_set) else soft_cost
            ng = g + mc + extra
            if ng < g_score.get(nn, 1e18):
                g_score[nn] = ng; parent[nn] = cur
                heapq.heappush(heap, (ng + w_heur * h_fn(nn), ng, nn))

        # via change
        other_base = HW if is_l0 else 0
        nn = other_base + off
        if nn not in closed and not vsb_flat[off]:
            # via ok via method (uses numpy in via_ok - cache ok, or only call on subset? call r.via_ok)
            if r.via_ok(gy, gx, nc, vsb):
                ng = g + via_cost
                if ng < g_score.get(nn, 1e18):
                    g_score[nn] = ng; parent[nn] = cur
                    heapq.heappush(heap, (ng + w_heur * h_fn(nn), ng, nn))
    return None


def main():
    name = sys.argv[1]
    target_idx = int(sys.argv[2])
    mode = sys.argv[3]  # 'strict' or 'soft'
    soft_cost = float(sys.argv[4])
    seed = int(sys.argv[5])

    r = rb.BoardRepairer(name)
    r.prepare_and_fill()
    rep = rb.run_kicad_drc(name)
    un = rep.get('unconnected_items', [])
    errs = [x for x in rep.get('violations', []) if x.get('severity') == 'error']
    sp = rep.get('schematic_parity', [])
    out_res = {'start_un': len(un), 'start_err': len(errs), 'start_par': len(sp), 'clean': False}

    if not errs and not un and not sp:
        out_res['clean'] = True
        json.dump(out_res, open(os.path.join(ROOT, 'scripts/bridge_one_result.json'), 'w'))
        sys.exit(0)

    if not un:
        json.dump(out_res, open(os.path.join(ROOT, 'scripts/bridge_one_result.json'), 'w'))
        sys.exit(0)

    # remove any error-causing tracks first
    if errs:
        err_u = set(it.get('uuid') for e in errs for it in e.get('items', []))
        for t in list(r.board.GetTracks()):
            if t.m_Uuid.AsString() in err_u:
                r.board.Remove(t)
        pcbnew.SaveBoard(r.pcb_p, r.board)
        r.prepare_and_fill()
        rep = rb.run_kicad_drc(name)
        un = rep.get('unconnected_items', [])
        if not un:
            out_res['clean'] = (not [x for x in rep.get('violations', []) if x.get('severity') == 'error'])
            json.dump(out_res, open(os.path.join(ROOT, 'scripts/bridge_one_result.json'), 'w'))
            sys.exit(0)

    u = un[target_idx % len(un)]
    its = u.get('items', [])
    it0, it1 = its[0], its[1]
    net_obj = None
    for desc in (it0.get('description', ''), it1.get('description', '')):
        m = re.search(r'\[([^\]]+)\]', desc)
        if m:
            nm = m.group(1)
            cand = r.board.FindNet(nm) or r.board.FindNet(nm.lstrip('/')) or r.board.FindNet('/' + nm.lstrip('/'))
            if cand is not None:
                net_obj = cand
                break
    if net_obj is None:
        out_res['fail_reason'] = 'no net_obj from desc: ' + it0.get('description', '')[:60]
        json.dump(out_res, open(os.path.join(ROOT, 'scripts/bridge_one_result.json'), 'w'))
        sys.exit(0)
    nc = int(net_obj.GetNetCode())

    r.build_static_geometry()
    r.build_dynamic()
    stb = r.static_track_bad(nc)
    l0, l1 = layers_from_desc(it0.get('description', '')), layers_from_desc(it1.get('description', ''))
    src = cells_near_pos(r, it0['pos'], l0, nc, stb)
    dst = cells_near_pos(r, it1['pos'], l1, nc, stb)

    gx_t = int(round((it1['pos']['x'] - r.gx0) / rb.PITCH))
    gy_t = int(round((it1['pos']['y'] - r.gy0) / rb.PITCH))

    path = None
    used_soft = False
    if mode == 'strict':
        for vc in (10.0, 4.0, 2.0):
            path = astar_bridge(r, src, dst, gx_t, gy_t, nc, via_cost=vc, w_heur=1.15, max_expand=110000, soft_cost=0.0)
            if path is not None:
                break
    if path is None and mode == 'soft':
        path = astar_bridge(r, src, dst, gx_t, gy_t, nc, via_cost=10.0, w_heur=1.2, max_expand=160000, soft_cost=soft_cost)
        used_soft = path is not None

    out_res['path_found'] = path is not None
    out_res['used_soft'] = used_soft
    if path is None:
        json.dump(out_res, open(os.path.join(ROOT, 'scripts/bridge_one_result.json'), 'w'))
        sys.exit(0)

    runs, vias = build_paths_from_astar(r, path)
    # attach exact DRC pos endpoints on matching layer (only prepend if first run layer in l0, etc.)
    if runs:
        if runs[0][0] in l0:
            runs[0][1].insert(0, (round(it0['pos']['x'], 4), round(it0['pos']['y'], 4)))
        if runs[-1][0] in l1:
            runs[-1][1].append((round(it1['pos']['x'], 4), round(it1['pos']['y'], 4)))
        # dedup consecutive points
        new_runs = []
        for L, qpts in runs:
            ded = []
            for q in qpts:
                if not ded or abs(ded[-1][0] - q[0]) > 1e-7 or abs(ded[-1][1] - q[1]) > 1e-7:
                    ded.append(q)
            if len(ded) >= 2:
                new_runs.append((L, ded))

    # Remove colliding foreign plain tracks if soft (or even strict should not collide except endpoint segments)
    removed = 0
    new_segs = []
    for L, qpts in new_runs:
        for i in range(len(qpts) - 1):
            new_segs.append((L, qpts[i][0], qpts[i][1], qpts[i + 1][0], qpts[i + 1][1]))
    to_del = []
    for tr in list(r.board.GetTracks()):
        if isinstance(tr, pcbnew.PCB_VIA):
            continue
        tnc = int(tr.GetNetCode())
        if tnc == nc:
            continue
        lay = tr.GetLayer()
        L = 0 if lay == pcbnew.F_Cu else (1 if lay == pcbnew.B_Cu else -1)
        if L < 0:
            continue
        s, e = tr.GetStart(), tr.GetEnd()
        lim = (tr.GetWidth() / 1e6) / 2.0 + 0.1 + 0.22
        for (nL, ax, ay, bx, by) in new_segs:
            if nL == L and exact_seg_dist(s.x / 1e6, s.y / 1e6, e.x / 1e6, e.y / 1e6, ax, ay, bx, by) < lim:
                to_del.append(tr)
                break
    if used_soft or True:
        # for strict, don't remove unless tiny endpoint touch? Only remove when used_soft is True to keep strict pure.
        if used_soft:
            for tr in to_del:
                r.board.Remove(tr)
                removed += 1
            # Also rebuild path check: if strict path touched foreign tracks (to_del nonempty) skip it to avoid shorts!
    if not used_soft and to_del:
        out_res['fail_reason'] = f'strict endpoint crossed {len(to_del)} foreign tracks'
        json.dump(out_res, open(os.path.join(ROOT, 'scripts/bridge_one_result.json'), 'w'))
        sys.exit(0)

    for L, qpts in new_runs:
        for i in range(len(qpts) - 1):
            t = pcbnew.PCB_TRACK(r.board)
            t.SetStart(pcbnew.VECTOR2I(int(round(qpts[i][0] * 1e6)), int(round(qpts[i][1] * 1e6))))
            t.SetEnd(pcbnew.VECTOR2I(int(round(qpts[i + 1][0] * 1e6)), int(round(qpts[i + 1][1] * 1e6))))
            t.SetWidth(int(round(0.2 * 1e6)))
            t.SetLayer(pcbnew.F_Cu if L == 0 else pcbnew.B_Cu)
            t.SetNet(net_obj)
            r.board.Add(t)
    for vx, vy in vias:
        pv = pcbnew.PCB_VIA(r.board)
        pv.SetPosition(pcbnew.VECTOR2I(int(round(vx * 1e6)), int(round(vy * 1e6))))
        pv.SetWidth(int(round(0.6 * 1e6)))
        pv.SetDrill(int(round(0.3 * 1e6)))
        pv.SetLayerPair(pcbnew.F_Cu, pcbnew.B_Cu)
        pv.SetNet(net_obj)
        r.board.Add(pv)

    filler = pcbnew.ZONE_FILLER(r.board)
    filler.Fill(r.board.Zones())
    r.board.BuildConnectivity()
    pcbnew.SaveBoard(r.pcb_p, r.board)

    rep2 = rb.run_kicad_drc(name)
    out_res['end_un'] = len(rep2.get('unconnected_items', []))
    out_res['end_err'] = sum(1 for x in rep2.get('violations', []) if x.get('severity') == 'error')
    out_res['end_par'] = len(rep2.get('schematic_parity', []))
    out_res['removed'] = removed
    out_res['clean'] = (out_res['end_un'] == 0 and out_res['end_err'] == 0 and out_res['end_par'] == 0)
    json.dump(out_res, open(os.path.join(ROOT, 'scripts/bridge_one_result.json'), 'w'))
    sys.exit(0)


if __name__ == '__main__':
    try:
        main()
    except Exception:
        import traceback
        traceback.print_exc()
    sys.exit(0)
