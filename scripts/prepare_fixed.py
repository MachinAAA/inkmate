"""Run with KiCad python.exe: place fixed footprints, assign nets from netmap, dump exact pad geometry JSON."""
import os, sys, json
import pcbnew

ROOT = r'D:/prowork/2026-12-29-20-39-26'
sys.path.insert(0, os.path.join(ROOT, 'scripts'))
sys.path.insert(0, os.path.join(ROOT, 'hardware'))
import circuit_def as cd
import inkmate_params as P

PRETTY = P.PRETTY_DIR
OFFSET = P.KICAD_OFFSET  # (+100, +100)


def load_netmap(name):
    nm = json.load(open(os.path.join(ROOT, 'scripts', f'{name}_netmap.json'), encoding='utf-8'))
    pin_net = {}
    for k, v in nm['pin_net'].items():
        if v.startswith('unconnected-'):
            continue
        r, p = k.split('|', 1)
        pin_net[(r, str(p))] = v
    return pin_net, nm['footprints']


def dump_board_pads(board):
    pads_info = []
    for fp in board.Footprints():
        ref = fp.Reference().GetText()
        for p in fp.Pads():
            bb = p.GetBoundingBox()
            pos = p.GetPosition()
            dr = p.GetDrillSize()
            attr = int(p.GetAttribute())
            net = p.GetNetname()
            pads_info.append({
                'ref': ref, 'num': str(p.GetNumber()),
                'x': round(pos.x / 1e6, 4), 'y': round(pos.y / 1e6, 4),
                'x0': round(bb.GetX() / 1e6, 4), 'y0': round(bb.GetY() / 1e6, 4),
                'x1': round(bb.GetRight() / 1e6, 4), 'y1': round(bb.GetBottom() / 1e6, 4),
                'w': round(bb.GetWidth() / 1e6, 4), 'h': round(bb.GetHeight() / 1e6, 4),
                'attr': attr, 'drill': round(max(dr.x, dr.y) / 1e6, 4),
                'fcu': bool(p.IsOnLayer(pcbnew.F_Cu)), 'bcu': bool(p.IsOnLayer(pcbnew.B_Cu)),
                'net': net,
            })
    return pads_info


def run_for(name, comps):
    board = pcbnew.BOARD()
    board.SetCopperLayerCount(2)
    # set net classes default clearance etc. (done in pro; board tracks carry explicit widths)
    pin_net, _ = load_netmap(name)

    # Create net objects on board as needed
    net_objs = {}
    for net_name in set(pin_net.values()):
        if net_name in ('GND', '+3V3'):
            pass
        ni = pcbnew.NETINFO_ITEM(board, net_name)
        board.Add(ni)
        net_objs[net_name] = ni

    fixed_dump = []
    placed_count = 0
    for c in comps:
        if c['place'] is None:
            continue
        x, y, deg = c['place']
        fp_short = c['fp'].split(':', 1)[1]
        fp = pcbnew.FootprintLoad(PRETTY, fp_short)
        assert fp is not None, f'load footprint failed: {fp_short}'
        fp.SetPosition(pcbnew.VECTOR2I(int(round((x + OFFSET[0]) * 1e6)), int(round((y + OFFSET[1]) * 1e6))))
        fp.SetOrientationDegrees(deg)
        fp.Reference().SetText(c['ref'])
        fp.Value().SetText(c['value'])
        # assign pad nets by pad number matching schematic pin number
        for p in fp.Pads():
            pn = str(p.GetNumber())
            if pn == '':
                continue
            key = (c['ref'], pn)
            if key in pin_net:
                nn = pin_net[key]
                p.SetNet(net_objs[nn])
        board.Add(fp)
        placed_count += 1

        # record body / courtyard bbox (use F.Fab graphical items bbox union)
        fx0, fy0, fx1, fy1 = 1e9, 1e9, -1e9, -1e9
        for g in fp.GraphicalItems():
            if g.GetLayer() == pcbnew.F_Fab:
                bb = g.GetBoundingBox()
                fx0 = min(fx0, bb.GetX() / 1e6); fy0 = min(fy0, bb.GetY() / 1e6)
                fx1 = max(fx1, bb.GetRight() / 1e6); fy1 = max(fy1, bb.GetBottom() / 1e6)
        has_fab = (fx0 < 1e8)
        if not has_fab:
            fx0, fy0, fx1, fy1 = x - 1.0, y - 1.0, x + 1.0, y + 1.0
        fb_board = [round(fx0 - OFFSET[0] + OFFSET[0], 3), round(fy0, 3), round(fx1, 3), round(fy1, 3)]
        # Note fx0 came from g.GetBoundingBox() which is in BOARD coords -> fx0 is board coord directly!
        # Check: bb.GetX()/1e6 is board coord (includes footprint position). So fx0,fy0,fx1,fy1 are ALREADY board coords!
        fb_local = [round(fx0 - OFFSET[0], 3), round(fy0 - OFFSET[1], 3), round(fx1 - OFFSET[0], 3), round(fy1 - OFFSET[1], 3)]
        if not has_fab:
            fb_local = [round(x - 1.0, 3), round(y - 1.0, 3), round(x + 1.0, 3), round(y + 1.0, 3)]
        fixed_dump.append({
            'ref': c['ref'], 'short': c['short'], 'fp': fp_short, 'value': c['value'],
            'group': c.get('group', 'misc'),
            'x': x + OFFSET[0], 'y': y + OFFSET[1], 'deg': deg, 'place_local': [x, y, deg],
            'has_fab': has_fab,
            'fab_box': fb_local,
            'fab_board': [round(fb_local[0] + OFFSET[0], 3), round(fb_local[1] + OFFSET[1], 3), round(fb_local[2] + OFFSET[0], 3), round(fb_local[3] + OFFSET[1], 3)],
            'pin_nets': c['pin_nets'],
        })

    # Verify expected pad positions from LAYOUT/tht_solution for mainboard fixed parts
    if name == 'mainboard':
        # check J1 (EP1) and J2 (EP2) pad positions vs LAYOUT
        L = P.LAYOUT
        checks = [('J1', 'EP1'), ('J2', 'EP2'), ('J5', 'J_BAT'), ('ENC1', 'EC11'), ('J3', 'J_MIC'), ('J6', 'TF')]
        for ref, lkey in checks:
            exp_pads = L[lkey]['pads']
            got = [p for p in dump_board_pads(board) if p['ref'] == ref]
            max_err = 0.0
            for num, ex, ey in exp_pads:
                match = [p for p in got if p['num'] == str(num)]
                for mp in match:
                    err = abs(mp['x'] - (ex + OFFSET[0])) + abs(mp['y'] - (ey + OFFSET[1]))
                    max_err = max(max_err, err)
            print(f'  position check {ref} ({lkey}) max err mm: {round(max_err, 4)}')
            assert max_err < 0.05, f'PAD POSITION MISMATCH for {ref}: {max_err}'

    out_json = os.path.join(ROOT, 'scripts', f'{name}_fixed_pads.json')
    json.dump({'fixed': fixed_dump, 'pads': dump_board_pads(board)}, open(out_json, 'w', encoding='utf-8'), ensure_ascii=False, indent=1)
    save_tmp = os.path.join(ROOT, 'hardware', name, f'{name}_fixed_only.kicad_pcb')
    board.Save(save_tmp)
    print(f'[{name}] placed {placed_count} fixed footprints, dumped {len(dump_board_pads(board))} pads -> {out_json}')


if __name__ == '__main__':
    run_for('mainboard', cd.build_mainboard())
    run_for('dock', cd.build_dock())
