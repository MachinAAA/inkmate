import json, os, sys
import pcbnew

ROOT = r'D:/prowork/2026-12-29-20-39-26'
for name in ('mainboard', 'dock'):
    b = pcbnew.LoadBoard(os.path.join(ROOT, 'hardware', name, f'{name}.kicad_pcb'))
    segs = []
    polys = []
    for d in b.GetDrawings():
        if d.GetLayer() == pcbnew.Edge_Cuts:
            if d.GetShape() == pcbnew.SHAPE_T_SEGMENT:
                a, c = d.GetStart(), d.GetEnd()
                segs.append([a.x / 1e6, a.y / 1e6, c.x / 1e6, c.y / 1e6])
    if name == 'mainboard':
        sys.path.insert(0, os.path.join(ROOT, 'hardware'))
        import inkmate_params as P
        k = P.KO_RF_LOCAL
        polys.append([[k[0] + 100, k[1] + 100], [k[2] + 100, k[1] + 100], [k[2] + 100, k[3] + 100], [k[0] + 100, k[3] + 100]])
    json.dump({'segs': segs, 'rule_polys': polys}, open(os.path.join(ROOT, 'scripts', f'{name}_edges.json'), 'w'), indent=1)
    print(name, 'edge segs:', len(segs), 'rule polys:', len(polys))
sys.exit(0)
