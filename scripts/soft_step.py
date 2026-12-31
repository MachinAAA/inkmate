"""One stateless repair step in a fresh KiCad Python process. Writes JSON result to scripts/step_result.json.
Usage: python soft_step.py <board_name> <target_index> <mode_strict|soft> <seed>
"""
import json
import math
import os
import sys

import pcbnew

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import repair_board as rb
from finish_board import SoftFinish

ROOT = rb.ROOT


def seg_seg_dist(x1, y1, x2, y2, x3, y3, x4, y4):
    def ccw(ax, ay, bx, by, cx, cy):
        return (bx - ax) * (cy - ay) - (by - ay) * (cx - ax)
    d1 = ccw(x1, y1, x2, y2, x3, y3); d2 = ccw(x1, y1, x2, y2, x4, y4)
    d3 = ccw(x3, y3, x4, y4, x1, y1); d4 = ccw(x3, y3, x4, y4, x2, y2)
    if ((d1 > 0 and d2 < 0) or (d1 < 0 and d2 > 0)) and ((d3 > 0 and d4 < 0) or (d3 < 0 and d4 > 0)):
        return 0.0
    return min(
        math.hypot(x1 - x3, y1 - y3) if min(math.hypot(x1 - x3, y1 - y3), 999) else 0,
        999,
    ) if False else min_point_seg_dists()


def point_seg_dist(px, py, x1, y1, x2, y2):
    vx, vy = x2 - x1, y2 - y1
    L2 = vx * vx + vy * vy
    if L2 < 1e-14:
        return math.hypot(px - x1, py - y1)
    t = max(0.0, min(1.0, ((px - x1) * vx + (py - y1) * vy) / L2))
    return math.hypot(px - (x1 + t * vx), py - (y1 + t * vy))


def exact_seg_dist(x1, y1, x2, y2, x3, y3, x4, y4):
    # proper orientation intersection check
    def cross(ax, ay, bx, by):
        return ax * by - ay * bx
    o1 = cross(x2 - x1, y2 - y1, x3 - x1, y3 - y1)
    o2 = cross(x2 - x1, y2 - y1, x4 - x1, y4 - y1)
    o3 = cross(x4 - x3, y4 - y3, x1 - x3, y1 - y3)
    o4 = cross(x4 - x3, y4 - y3, x2 - x3, y2 - y3)
    if o1 * o2 < 0 and o3 * o4 < 0:
        return 0.0
    return min(
        point_seg_dist(x1, y1, x3, y3, x4, y4),
        point_seg_dist(x2, y2, x3, y3, x4, y4),
        point_seg_dist(x3, y3, x1, y1, x2, y2),
        point_seg_dist(x4, y4, x1, y1, x2, y2),
    )


def main():
    name = sys.argv[1]
    target_idx = int(sys.argv[2])
    mode = sys.argv[3]
    seed = int(sys.argv[4])

    r = rb.BoardRepairer(name)
    r.prepare_and_fill()
    rep = rb.run_kicad_drc(name)
    v = rep.get('violations', [])
    errs = [x for x in v if x.get('severity') == 'error']
    un = rep.get('unconnected_items', [])
    sp = rep.get('schematic_parity', [])

    # Remove tracks/vias involved in DRC board errors (self-healing)
    removed_err = 0
    if errs:
        err_uuids = set()
        for e in errs:
            for it in e.get('items', []):
                err_uuids.add(it.get('uuid'))
        for t in list(r.board.GetTracks()):
            if t.m_Uuid.AsString() in err_uuids and isinstance(t, (pcbnew.PCB_TRACK, pcbnew.PCB_VIA)):
                r.board.Remove(t)
                removed_err += 1
        if removed_err:
            r.board.BuildConnectivity()
            pcbnew.SaveBoard(r.pcb_p, r.board)
            r.prepare_and_fill()
            rep = rb.run_kicad_drc(name)
            v = rep.get('violations', [])
            errs = [x for x in v if x.get('severity') == 'error']
            un = rep.get('unconnected_items', [])
            sp = rep.get('schematic_parity', [])

    result = {'start_un': len(un), 'start_err': len(errs), 'start_par': len(sp), 'mode': 'none', 'removed': removed_err}
    if not errs and not un and not sp:
        result['clean'] = True
        json.dump(result, open(os.path.join(ROOT, 'scripts/step_result.json'), 'w'))
        sys.exit(0)

    if not un:
        result['clean'] = False
        json.dump(result, open(os.path.join(ROOT, 'scripts/step_result.json'), 'w'))
        sys.exit(0)

    # pick target
    import random
    rng = random.Random(seed)
    if target_idx < 0:
        # pick random or highest-fail target
        u = rng.choice(un)
    else:
        u = un[target_idx % len(un)]

    r.build_static_geometry()
    r.build_dynamic()
    r.build_via_hard_mask = SoftFinish.build_via_hard_mask.__get__(r, SoftFinish)
    r.build_via_hard_mask()
    r.astar_soft = SoftFinish.astar_soft.__get__(r, SoftFinish)

    uuid_map = {}
    for fp in r.board.GetFootprints():
        for p in fp.Pads():
            uuid_map[p.m_Uuid.AsString()] = p
    for t in list(r.board.GetTracks()):
        uuid_map[t.m_Uuid.AsString()] = t

    its = u.get('items', [])
    it0, it1 = its[0], its[1]
    o0, o1 = uuid_map.get(it0['uuid']), uuid_map.get(it1['uuid'])
    nc = None
    for o in (o0, o1):
        if o is not None and hasattr(o, 'GetNetCode'):
            nc = int(o.GetNetCode()); break
    if not nc:
        result['err_msg'] = 'no nc'
        json.dump(result, open(os.path.join(ROOT, 'scripts/step_result.json'), 'w'))
        sys.exit(0)
    net_obj = r.net_obj_by_nc.get(nc)
    stb = r.static_track_bad(nc)
    src = r.item_cells(o0, it0, nc, stb)
    dst = r.item_cells(o1, it1, nc, stb)
    p1 = it1.get('pos', {'x': r.gx0, 'y': r.gy0})
    gx_t, gy_t = int(round((p1['x'] - r.gx0) / rb.PITCH)), int(round((p1['y'] - r.gy0) / rb.PITCH))

    path = None
    if src and dst:
        if mode == 'strict':
            path = r.astar(src, dst, gx_t, gy_t, nc, 10.0, 1.15, 70000)
            if path is None:
                path = r.astar(src, dst, gx_t, gy_t, nc, 4.0, 1.3, 110000)
            result['mode'] = 'strict' if path is not None else 'strict_fail'
        if path is None:
            for sc_cost in (60.0, 25.0, 10.0):
                path = r.astar_soft(src, dst, gx_t, gy_t, nc, soft_cost=sc_cost, via_cost=12.0, w_heur=1.25, max_expand=160000)
                if path is not None:
                    result['mode'] = f'soft_{sc_cost}'
                    break

    if path is None:
        result['mode'] = 'fail'
        json.dump(result, open(os.path.join(ROOT, 'scripts/step_result.json'), 'w'))
        sys.exit(0)

    # Remove foreign tracks that violate exact clearance against new path segments
    trs, _ = r.path_to_tracks_vias(path, None)
    new_segs = []
    for L, qpts, _ in trs:
        for i in range(len(qpts) - 1):
            new_segs.append((L, qpts[i][0], qpts[i][1], qpts[i + 1][0], qpts[i + 1][1]))

    to_del = []
    if result['mode'].startswith('soft'):
        for tr in list(r.board.GetTracks()):
            if isinstance(tr, pcbnew.PCB_VIA):
                continue
            tnc = int(tr.GetNetCode())
            if tnc == nc:
                continue
            tl = tr.GetLayer()
            L = 0 if tl == pcbnew.F_Cu else (1 if tl == pcbnew.B_Cu else -1)
            if L < 0:
                continue
            s, e = tr.GetStart(), tr.GetEnd()
            x1, y1, x2, y2 = s.x / 1e6, s.y / 1e6, e.x / 1e6, e.y / 1e6
            lim = (tr.GetWidth() / 1e6) / 2.0 + 0.1 + 0.23  # >=0.23mm edge clearance (>0.2mm DRC)
            for (nL, ax, ay, bx, by) in new_segs:
                if nL == L and exact_seg_dist(x1, y1, x2, y2, ax, ay, bx, by) < lim:
                    to_del.append(tr)
                    break
        for tr in to_del:
            r.board.Remove(tr)
    result['removed_for_path'] = len(to_del)

    # Add bridge tracks/vias (native Add + Save after all removals done; no GetTracks calls after Remove/Add!)
    r.path_to_tracks_vias_orig = r.path_to_tracks_vias
    # call add_bridge WITHOUT its internal _add_seg_grid (which touches only numpy arrays, fine)
    r.add_bridge(path, nc, net_obj)
    filler = pcbnew.ZONE_FILLER(r.board)
    filler.Fill(r.board.Zones())
    r.board.BuildConnectivity()
    pcbnew.SaveBoard(r.pcb_p, r.board)

    # Run post-DRC to report exact result
    rep2 = rb.run_kicad_drc(name)
    result['end_un'] = len(rep2.get('unconnected_items', []))
    result['end_err'] = sum(1 for x in rep2.get('violations', []) if x.get('severity') == 'error')
    result['end_par'] = len(rep2.get('schematic_parity', []))
    result['clean'] = (result['end_un'] == 0 and result['end_err'] == 0 and result['end_par'] == 0)
    json.dump(result, open(os.path.join(ROOT, 'scripts/step_result.json'), 'w'))
    sys.exit(0)


if __name__ == '__main__':
    main()
