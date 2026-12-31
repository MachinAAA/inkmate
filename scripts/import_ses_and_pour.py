import json
import os
import sys
import traceback

import pcbnew

ROOT = r'D:/prowork/2026-12-29-20-39-26'


def mm(v):
    return int(round(v * 1e6))


def add_gnd_zone(board, layer, corners, net_obj):
    z = pcbnew.ZONE(board)
    z.SetIsRuleArea(False)
    z.SetNet(net_obj)
    z.SetLayer(layer)
    try:
        z.SetLocalClearance(mm(0.25))
    except Exception:
        pass
    z.SetMinThickness(mm(0.25))
    try:
        z.SetThermalReliefGap(mm(0.4))
        z.SetThermalReliefSpokeWidth(mm(0.45))
        z.SetPadConnection(pcbnew.ZONE_CONNECTION_THERMAL)
    except Exception:
        pass
    lc = pcbnew.SHAPE_LINE_CHAIN()
    for x, y in corners:
        lc.Append(mm(x), mm(y))
    lc.SetClosed(True)
    z.AddPolygon(lc)
    board.Add(z)
    return z


def main():
    names = sys.argv[1:] or ['mainboard', 'dock']
    for name in names:
        try:
            bdir = os.path.join(ROOT, 'hardware', name)
            pcb_p = os.path.join(bdir, f'{name}.kicad_pcb')
            ses_p = os.path.join(ROOT, '.tools/freerouting/run', f'{name}.ses')
            board = pcbnew.LoadBoard(pcb_p)
            # remove existing tracks & non-rule zones before import
            for t in list(board.GetTracks()):
                board.Remove(t)
            for z in list(board.Zones()):
                if not z.GetIsRuleArea():
                    board.Remove(z)
            ok = pcbnew.ImportSpecctraSES(board, ses_p)
            ntr = len(list(board.GetTracks()))
            gnd = board.FindNet('GND')
            if name == 'mainboard':
                corners = [(51.4, 68.4), (148.6, 68.4), (148.6, 131.6), (51.4, 131.6)]
            else:
                corners = [(70.4, 66.4), (129.6, 66.4), (129.6, 133.6), (70.4, 133.6)]
            if gnd is not None:
                add_gnd_zone(board, pcbnew.B_Cu, corners, gnd)
                add_gnd_zone(board, pcbnew.F_Cu, corners, gnd)
            filler = pcbnew.ZONE_FILLER(board)
            filler.Fill(board.Zones())
            board.BuildConnectivity()
            pcbnew.SaveBoard(pcb_p, board)
            print(f'[{name}] SES import ok={ok}, tracks+vias={ntr}, zones filled, saved', flush=True)
        except Exception:
            traceback.print_exc()
    sys.exit(0)


if __name__ == '__main__':
    main()
