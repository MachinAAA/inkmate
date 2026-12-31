"""Apply routes JSON onto freshly built skeleton PCB, add B.Cu GND zone, fill zones, save."""
import json
import os
import sys
import traceback

import pcbnew

ROOT = r'D:/prowork/2026-12-29-20-39-26'


def mm(v):
    return int(round(v * 1e6))


def apply(name):
    bdir = os.path.join(ROOT, 'hardware', name)
    pcb_p = os.path.join(bdir, f'{name}.kicad_pcb')
    board = pcbnew.LoadBoard(pcb_p)
    rt = json.load(open(os.path.join(ROOT, 'scripts', f'{name}_routes.json'), encoding='utf-8'))

    # Remove any existing tracks, vias, and non-rule copper zones (idempotent)
    for t in list(board.GetTracks()):
        board.Remove(t)
    for z in list(board.Zones()):
        if not z.GetIsRuleArea():
            board.Remove(z)

    net_cache = {}

    def get_net(nname):
        if nname not in net_cache:
            ni = board.FindNet(nname)
            if ni is None:
                raise RuntimeError(f'Net not found in board: {nname!r}')
            net_cache[nname] = ni
        return net_cache[nname]

    ntr = 0
    nvia = 0
    for tr in rt['tracks']:
        pts = tr['pts']
        for i in range(len(pts) - 1):
            if pts[i] == pts[i + 1]:
                continue
            t = pcbnew.PCB_TRACK(board)
            t.SetStart(pcbnew.VECTOR2I(mm(pts[i][0]), mm(pts[i][1])))
            t.SetEnd(pcbnew.VECTOR2I(mm(pts[i + 1][0]), mm(pts[i + 1][1])))
            t.SetWidth(mm(tr.get('width', 0.25)))
            t.SetLayer(pcbnew.F_Cu if tr['layer'] == 'F.Cu' else pcbnew.B_Cu)
            t.SetNet(get_net(tr['net']))
            board.Add(t)
            ntr += 1

    for v in rt['vias']:
        pv = pcbnew.PCB_VIA(board)
        pv.SetPosition(pcbnew.VECTOR2I(mm(v['x']), mm(v['y'])))
        pv.SetWidth(mm(v.get('size', 0.6)))
        pv.SetDrill(mm(v.get('drill', 0.3)))
        pv.SetLayerPair(pcbnew.F_Cu, pcbnew.B_Cu)
        pv.SetNet(get_net(v['net']))
        board.Add(pv)
        nvia += 1

    # Add GND copper pour on B.Cu (thermal relief default) covering board area, clipped by Edge.Cuts
    gnd = get_net('GND')
    z = pcbnew.ZONE(board)
    z.SetIsRuleArea(False)
    z.SetNet(gnd)
    z.SetLayer(pcbnew.B_Cu)
    z.SetLocalClearance(mm(0.25))
    z.SetMinThickness(mm(0.25))
    try:
        z.SetThermalReliefGap(mm(0.4))
        z.SetThermalReliefSpokeWidth(mm(0.45))
        z.SetPadConnection(pcbnew.ZONE_CONNECTION_THERMAL)
    except Exception:
        pass
    if name == 'mainboard':
        corners = [(51.4, 68.4), (148.6, 68.4), (148.6, 131.6), (51.4, 131.6)]
    else:
        corners = [(70.4, 66.4), (129.6, 66.4), (129.6, 133.6), (70.4, 133.6)]
    lc = pcbnew.SHAPE_LINE_CHAIN()
    for x, y in corners:
        lc.Append(mm(x), mm(y))
    lc.SetClosed(True)
    z.AddPolygon(lc)
    board.Add(z)

    # Fill all copper zones
    filler = pcbnew.ZONE_FILLER(board)
    filler.Fill(board.Zones())
    board.BuildConnectivity()
    pcbnew.SaveBoard(pcb_p, board)
    print(f'[{name}] applied tracks={ntr} vias={nvia}, zones filled & saved to {pcb_p}', flush=True)


if __name__ == '__main__':
    boards = sys.argv[1:] or ['mainboard', 'dock']
    for b in boards:
        try:
            apply(b)
        except Exception:
            traceback.print_exc()
    sys.exit(0)
