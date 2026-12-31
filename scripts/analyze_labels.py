import json, sys
sys.path.insert(0, r'D:/prowork/2026-12-29-20-39-26/scripts')
from kisexp import parse_sexp, children

d = r'D:/prowork/2026-12-29-20-39-26/.research/sch_smoke'
data = json.load(open(d + '/smoke_erc.json', encoding='utf-8'))
sch = parse_sexp(open(d + '/smoke.kicad_sch', encoding='utf-8').read())

dangling_pos = set()
for sh in data.get('sheets', []):
    for v in sh.get('violations', []):
        if v.get('type') == 'label_dangling':
            for it in v.get('items', []):
                dangling_pos.add((round(it['pos']['x'] * 100, 2), round(it['pos']['y'] * 100, 2)))

wires = []
for w in children(sch, 'wire'):
    pts = children(children(w, 'pts')[0], 'xy')
    wires.append([(round(float(p[1]), 3), round(float(p[2]), 3)) for p in pts])

print('total dangling set size', len(dangling_pos))
for l in children(sch, 'label'):
    at = children(l, 'at')[0]
    x, y = float(at[1]), float(at[2])
    just = children(l, 'effects')
    jstr = ''
    for j in just:
        if isinstance(j, list) and j[0] == 'justify':
            jstr = str(j[1:])
    on_end = False; on_mid = False
    for seg in wires:
        (x1, y1), (x2, y2) = seg
        if abs(x - x1) < 0.02 and abs(y - y1) < 0.02: on_end = True
        if abs(x - x2) < 0.02 and abs(y - y2) < 0.02: on_end = True
        if min(x1, x2) - 0.01 <= x <= max(x1, x2) + 0.01 and min(y1, y2) - 0.01 <= y <= max(y1, y2) + 0.01:
            on_mid = True
    flag = (round(x, 2), round(y, 2)) in dangling_pos
    print(f'label {str(l[1]):10s} at ({x:.3f},{y:.3f}) just={jstr:22s} on_end={on_end} on_seg={on_mid} DANGLING={flag}')
