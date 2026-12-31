"""KiCad python: dump exact local pad geometry and F.Fab boxes from InkMate.pretty."""
import os, sys, json
import pcbnew

ROOT = r'D:/prowork/2026-12-29-20-39-26'
PRETTY = os.path.join(ROOT, 'hardware/lib/InkMate.pretty')
out = {}
for fn in sorted(os.listdir(PRETTY)):
    if not fn.endswith('.kicad_mod'):
        continue
    name = fn[:-10]
    fp = pcbnew.FootprintLoad(PRETTY, name)
    # ensure position at 0,0 orientation 0 for local dump
    fp.SetPosition(pcbnew.VECTOR2I(0, 0))
    fp.SetOrientationDegrees(0)
    pads = []
    for p in fp.Pads():
        pos = p.GetPosition()
        sz = p.GetSize()
        dr = p.GetDrillSize()
        pads.append({
            'num': str(p.GetNumber()), 'x': pos.x / 1e6, 'y': pos.y / 1e6,
            'w': sz.x / 1e6, 'h': sz.y / 1e6,
            'dw': dr.x / 1e6, 'dh': dr.y / 1e6,
            'attr': int(p.GetAttribute()), 'rot': float(p.GetOrientationDegrees()),
            'fcu': bool(p.IsOnLayer(pcbnew.F_Cu)), 'bcu': bool(p.IsOnLayer(pcbnew.B_Cu)),
        })
    fx0, fy0, fx1, fy1 = 1e9, 1e9, -1e9, -1e9
    for g in fp.GraphicalItems():
        if g.GetLayer() == pcbnew.F_Fab:
            bb = g.GetBoundingBox()
            fx0 = min(fx0, bb.GetX() / 1e6); fy0 = min(fy0, bb.GetY() / 1e6)
            fx1 = max(fx1, bb.GetRight() / 1e6); fy1 = max(fy1, bb.GetBottom() / 1e6)
    out[name] = {'pads': pads, 'fab': None if fx0 > 1e8 else [round(fx0, 3), round(fy0, 3), round(fx1, 3), round(fy1, 3)]}

json.dump(out, open(os.path.join(ROOT, 'scripts/inkmate_fp_local.json'), 'w'), indent=1)
print('Dumped local geometry for', len(out), 'footprints')
