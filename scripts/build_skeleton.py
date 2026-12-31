"""Run with KiCad python.exe: build placed & net-assigned skeleton .kicad_pcb + route_input.json."""
import os, sys, json, math
import pcbnew

ROOT = r'D:/prowork/2026-12-29-20-39-26'
sys.path.insert(0, os.path.join(ROOT, 'scripts'))
sys.path.insert(0, os.path.join(ROOT, 'hardware'))
import circuit_def as cd
import inkmate_params as P

PRETTY = P.PRETTY_DIR
OFF = P.KICAD_OFFSET


def mm(v): return int(round(v * 1e6))


def load_netmap(name):
    nm = json.load(open(os.path.join(ROOT, 'scripts', f'{name}_netmap.json'), encoding='utf-8'))
    pin_net = {}
    for k, v in nm['pin_net'].items():
        r, p = k.split('|', 1)
        pin_net[(r, str(p))] = v  # includes unconnected-(...) net names for NC pads
    return pin_net


def arc_pts(cx, cy, r, a0_deg, a1_deg, n=10):
    # angles in screen coords (y down), degrees: 0 -> +x, 90 -> +y
    out = []
    for i in range(n + 1):
        a = math.radians(a0_deg + (a1_deg - a0_deg) * i / n)
        out.append((cx + r * math.cos(a), cy + r * math.sin(a)))
    return out


def add_outline_poly(board, pts_local):
    # pts_local in KiCad local coords (relative to board center), offset added
    vs = [pcbnew.VECTOR2I(mm(x + OFF[0]), mm(y + OFF[1])) for x, y in pts_local]
    for i in range(len(vs)):
        a = vs[i]; b = vs[(i + 1) % len(vs)]
        if a == b:
            continue
        s = pcbnew.PCB_SHAPE(board)
        s.SetShape(pcbnew.SHAPE_T_SEGMENT)
        s.SetStart(a); s.SetEnd(b)
        s.SetWidth(mm(0.05))
        s.SetLayer(pcbnew.Edge_Cuts)
        board.Add(s)


def rounded_rect_pts(x0, y0, x1, y1, r, n_arc=8):
    # CCW or CW closed boundary starting at (x0+r, y0)
    pts = []
    # top-left corner arc center (x0+r, y0+r) angles 180..270
    pts.extend(arc_pts(x0 + r, y0 + r, r, 180, 270, n_arc)[:-1])
    # top-right center (x1-r, y0+r) angles 270..360
    pts.extend(arc_pts(x1 - r, y0 + r, r, 270, 360, n_arc)[:-1])
    # bottom-right center (x1-r, y1-r) angles 0..90
    pts.extend(arc_pts(x1 - r, y1 - r, r, 0, 90, n_arc)[:-1])
    # bottom-left center (x0+r, y1-r) angles 90..180
    pts.extend(arc_pts(x0 + r, y1 - r, r, 90, 180, n_arc)[:-1])
    return pts


def build_mainboard_outline(board):
    # Single closed outer loop starting (-49, 32) going up left edge
    pts = []
    # (-49,32) up to (-49, 10.95)
    pts.append((-49.0, 32.0))
    pts.append((-49.0, 7.55 + 3.4))
    # U slot at center (-47.1, 7.55): from (-47.1, 10.95) arc via (-43.7, 7.55) to (-47.1, 4.15)
    pts.extend(arc_pts(-47.1, 7.55, 3.4, 90, -90, 12)[1:])  # angle 90 is (+0,+r) bottom, -90 top, via 0 (+r,0) right -> sweep 90 down to -90 goes via 0? 90->0->-90 decreasing passes 0 ✓
    # fix: arc_pts with a0=90, a1=-90 decreasing linear passes 0 ✓ good.
    pts.append((-49.0, 7.55 - 3.4))
    # up to second U slot bottom (-49, -22.15)
    pts.append((-49.0, -25.55 + 3.4))
    pts.extend(arc_pts(-47.1, -25.55, 3.4, 90, -90, 12)[1:])
    pts.append((-49.0, -25.55 - 3.4))
    # continue to top-left & top edge
    pts.append((-49.0, -32.0))
    pts.append((49.0, -32.0))
    # down right edge to P1 notch top (49, -21.0)
    pts.append((49.0, -21.0))
    # notch R2 inner corners: from (49,-21) left to (31.5,-21), arc center (31.5,-19) from 270 to 180 (i.e. top (-21) to left (-19)): angle of (31.5,-21) relative center (31.5,-19) is -90=270; angle of (29.5,-19) is 180 -> sweep 270 to 180 decreasing passes 225 (top-left) ✓
    pts.append((31.5, -21.0))
    pts.extend(arc_pts(31.5, -19.0, 2.0, 270, 180, 8)[1:])
    # straight down to (29.5, 0.0) then arc center (31.5, 0.0) from angle 180 to 90 (left (29.5,0) to bottom (31.5,2))
    pts.append((29.5, 0.0))
    pts.extend(arc_pts(31.5, 0.0, 2.0, 180, 90, 8)[1:])
    pts.append((49.0, 2.0))
    pts.append((49.0, 32.0))
    # close back to (-49,32) automatically
    add_outline_poly(board, pts)
    # Inner battery cutout R3 closed loop
    cut_pts = rounded_rect_pts(-40.5, -5.5, 13.5, 29.5, 3.0, n_arc=8)
    add_outline_poly(board, cut_pts)


def build_dock_outline(board):
    pts = [(-30.0, -34.0), (30.0, -34.0), (30.0, 34.0), (-30.0, 34.0)]
    add_outline_poly(board, pts)
    # 2 magnet windows 11.2x11.2 R1 centered (±22, -18.5)
    for mx in (-22.0, 22.0):
        pts_w = rounded_rect_pts(mx - 5.6, -18.5 - 5.6, mx + 5.6, -18.5 + 5.6, 1.0, n_arc=6)
        add_outline_poly(board, pts_w)


def add_silk(board, x_l, y_l, text, size=1.0, layer=pcbnew.F_SilkS):
    t = pcbnew.PCB_TEXT(board)
    t.SetText(text)
    t.SetPosition(pcbnew.VECTOR2I(mm(x_l + OFF[0]), mm(y_l + OFF[1])))
    t.SetLayer(layer)
    t.SetTextSize(pcbnew.VECTOR2I(mm(size), mm(size)))
    t.SetTextThickness(mm(0.15))
    board.Add(t)
    return t


def add_antenna_keepout(board, ko_local):
    # Rule areas on both copper layers: forbid tracks, vias, copper pour; allow pads & footprints.
    x0, y0, x1, y1 = ko_local
    for lay in (pcbnew.F_Cu, pcbnew.B_Cu):
        z = pcbnew.ZONE(board)
        z.SetIsRuleArea(True)
        z.SetDoNotAllowTracks(True)
        z.SetDoNotAllowVias(True)
        z.SetDoNotAllowCopperPour(True)
        z.SetDoNotAllowPads(False)
        z.SetDoNotAllowFootprints(False)
        corners = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
        lc = pcbnew.SHAPE_LINE_CHAIN()
        for x, y in corners:
            lc.Append(mm(x + OFF[0]), mm(y + OFF[1]))
        lc.SetClosed(True)
        z.AddPolygon(lc)
        z.SetLayer(lay)
        board.Add(z)


def main():
    L = P.LAYOUT
    for name, comps in [('mainboard', cd.build_mainboard()), ('dock', cd.build_dock())]:
        smd_path = os.path.join(ROOT, 'scripts', f'{name}_smd_placement.json')
        smd = json.load(open(smd_path, encoding='utf-8')) if os.path.exists(smd_path) else {}
        pin_net = load_netmap(name)

        board = pcbnew.BOARD()
        board.SetCopperLayerCount(2)
        ds = board.GetDesignSettings()
        ds.m_CopperEdgeClearance = mm(0.3)
        ds.m_MinClearance = mm(0.2)
        ds.m_HoleClearance = mm(0.2)
        # create net objects for all nets in netmap (including unconnected- names for NC pads)
        net_objs = {}
        for nn in set(pin_net.values()):
            ni = pcbnew.NETINFO_ITEM(board, nn)
            board.Add(ni)
            net_objs[nn] = ni

        # place all footprints
        all_places = {}
        for c in comps:
            if c['place'] is not None:
                all_places[c['ref']] = tuple(c['place'])
        all_places.update({k: tuple(v) for k, v in smd.items()})

        missing_place = []
        for c in comps:
            ref = c['ref']
            if ref not in all_places:
                missing_place.append(ref)
                continue
            x, y, deg = all_places[ref]
            fp_short = c['fp'].split(':', 1)[1]
            fp = pcbnew.FootprintLoad(PRETTY, fp_short)
            assert fp is not None, f'fp load failed {fp_short}'
            try:
                fp.SetFPIDAsString('InkMate:' + fp_short)
            except Exception:
                pass
            fp.SetPosition(pcbnew.VECTOR2I(mm(x + OFF[0]), mm(y + OFF[1])))
            fp.SetOrientationDegrees(deg)
            fp.Reference().SetText(ref)
            fp.Value().SetText(c['value'])
            # clean silk: ref size 0.8, value hidden on silk
            fp.Reference().SetTextSize(pcbnew.VECTOR2I(mm(0.8), mm(0.8)))
            fp.Reference().SetTextThickness(mm(0.14))
            fp.Value().SetVisible(False)
            for p in fp.Pads():
                pn = str(p.GetNumber())
                if pn == '':
                    continue
                nn = pin_net.get((ref, pn), None)
                if nn and nn in net_objs:
                    p.SetNet(net_objs[nn])
            board.Add(fp)
        assert not missing_place, f'missing placements: {missing_place}'

        if name == 'mainboard':
            build_mainboard_outline(board)
        else:
            build_dock_outline(board)

        # Silk labels for connectors & interfaces
        if name == 'mainboard':
            # EPD headers J1 (P1.1~P1.4) and J2 (P1.5~P1.8): label each pad with its P1 pin number on free side
            for key, ref, nums in [('EP1', 'J1', ['P1.1', 'P1.2', 'P1.3', 'P1.4']), ('EP2', 'J2', ['P1.5', 'P1.6', 'P1.7', 'P1.8'])]:
                pads = L[key]['pads']
                # find pad number 1..4 positions from placed board footprints
                fp_obj = next(fp for fp in board.Footprints() if fp.Reference().GetText() == ref)
                pad_map = {str(p.GetNumber()): (p.GetPosition().x/1e6 - OFF[0], p.GetPosition().y/1e6 - OFF[1]) for p in fp_obj.Pads()}
                deg = L[key]['deg']
                # outward label direction: place label at offset away from header pins/body center
                cx = sum(p[1] for p in pads)/4; cy = sum(p[2] for p in pads)/4
                for i, pn in enumerate(['1', '2', '3', '4']):
                    px_, py_ = pad_map[pn]
                    # place label offset perpendicular away from other header centroid slightly
                    lx = round(px_ + (1.8 if px_ >= cx else -1.8), 2)
                    ly = round(py_, 2)
                    add_silk(board, lx, ly, nums[i], size=0.85)
            # J_MIC pads labels
            mic_labels = ['VDD', 'G', 'SCK', 'WS', 'SD', 'LR', 'G']
            fp_j3 = next(fp for fp in board.Footprints() if fp.Reference().GetText() == 'J3')
            jm = sorted([(str(p.GetNumber()), p.GetPosition().x/1e6 - OFF[0], p.GetPosition().y/1e6 - OFF[1]) for p in fp_j3.Pads()], key=lambda t: int(t[0]))
            for (num, px_, py_), lbl in zip(jm, mic_labels):
                add_silk(board, round(px_ - 2.2, 2), round(py_, 2), lbl, size=0.85)
            # J_BOOT EN G IO0
            add_silk(board, L['J_BOOT']['ox'], L['J_BOOT']['oy'] + 2.4, 'EN G IO0', size=0.9)
            # J_BAT BAT+ polarity
            add_silk(board, L['J_BAT']['ox'] + 2.5, L['J_BAT']['oy'], 'BAT+', size=1.0)
            add_silk(board, L['J_BAT']['ox'] + 2.5, L['J_BAT']['oy'] + 2.0, 'GND', size=0.9)
            # Wire pads labels near wire_pad_nets
            fp_list = {fp.Reference().GetText(): fp for fp in board.Footprints()}
            for c in comps:
                if c['short'] == 'Conn_01x01' and c['group'] == 'mech' and c['ref'] not in ('TP1', 'TP2'):
                    fp_o = fp_list[c['ref']]
                    px_ = fp_o.GetPosition().x/1e6 - OFF[0]; py_ = fp_o.GetPosition().y/1e6 - OFF[1]
                    net = list(c['pin_nets'].values())[0]
                    short_lbl = {'5V_DOCK': '5V', 'GND': 'G', 'USB_DP_RAW': 'D+', 'USB_DM_RAW': 'D-'}.get(net, net)
                    add_silk(board, round(px_, 2), round(py_ + 2.0, 2), short_lbl, size=0.85)
            add_silk(board, round(L['test_pad_nets'][0][1][0], 2), round(L['test_pad_nets'][0][1][1] - 1.8, 2), 'IO16', size=0.8)
            add_silk(board, round(L['test_pad_nets'][1][1][0], 2), round(L['test_pad_nets'][1][1][1] + 1.8, 2), 'IO42', size=0.8)
            # Switch ON/OFF hint
            add_silk(board, -43.0, 13.5, 'ON', size=0.9)
            add_silk(board, -43.0, 20.5, 'OFF', size=0.9)
            # Antenna keepout rule zone
            ko_l = P.KO_RF_LOCAL
            add_antenna_keepout(board, (ko_l[0], max(ko_l[1], -32.0), ko_l[2], min(ko_l[3], 32.0)))
            # TP4056 / TF silk text
            add_silk(board, 31.0, 9.5, 'TF CARD', size=1.0)
        else:
            # dock silk: Pogo labels & fallback labels
            for net, u in [('5V', -12.0), ('G', -4.0), ('D+', 4.0), ('D-', 12.0)]:
                add_silk(board, u, -15.5, net, size=1.0)
            for i, lbl in enumerate(['5V', 'G', 'D+', 'D-']):
                add_silk(board, -3.81 + i * 2.54, 4.0, lbl, size=0.9)
            add_silk(board, 0.0, 26.5, 'USB-C', size=1.0)

        out_pcb = os.path.join(ROOT, 'hardware', name, f'{name}.kicad_pcb')
        board.Save(out_pcb)
        print(f'[{name}] saved skeleton PCB: {out_pcb}, footprints={len(list(board.Footprints()))}')

        # Dump routing input from board
        pads_json = []
        for fp in board.Footprints():
            ref = fp.Reference().GetText()
            for p in fp.Pads():
                bb = p.GetBoundingBox()
                pos = p.GetPosition()
                dr = p.GetDrillSize()
                pads_json.append({
                    'ref': ref, 'num': str(p.GetNumber()),
                    'x': round(pos.x/1e6, 4), 'y': round(pos.y/1e6, 4),
                    'x0': round(bb.GetX()/1e6, 4), 'y0': round(bb.GetY()/1e6, 4),
                    'x1': round(bb.GetRight()/1e6, 4), 'y1': round(bb.GetBottom()/1e6, 4),
                    'w': round(bb.GetWidth()/1e6, 4), 'h': round(bb.GetHeight()/1e6, 4),
                    'attr': int(p.GetAttribute()), 'drill': round(dr.x/1e6, 4),
                    'fcu': bool(p.IsOnLayer(pcbnew.F_Cu)), 'bcu': bool(p.IsOnLayer(pcbnew.B_Cu)),
                    'net': p.GetNetname(), 'net_code': p.GetNetCode(),
                })
        net_names = sorted(set(nn for nn in pin_net.values() if not nn.startswith('unconnected-')))
        rj = {'board': name, 'pads': pads_json, 'nets': net_names}
        json.dump(rj, open(os.path.join(ROOT, 'scripts', f'{name}_route_input.json'), 'w'), ensure_ascii=False, indent=1)
        print(f'[{name}] route_input.json written, pads={len(pads_json)}, nets={len(net_names)}')


if __name__ == '__main__':
    main()
