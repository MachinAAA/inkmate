import os

ROOT = r'D:/prowork/2026-12-29-20-39-26'

# 1. Fix prepare_fixed.py fab_box / fab_board
p = os.path.join(ROOT, 'scripts/prepare_fixed.py')
s = open(p, encoding='utf-8').read()
old_fb = """        if fx0 > 1e8:
            fx0, fy0, fx1, fy1 = x - 2, y - 2, x + 2, y + 2
        fixed_dump.append({
            'ref': c['ref'], 'short': c['short'], 'fp': fp_short, 'value': c['value'],
            'group': c.get('group', 'misc'),
            'x': x + OFFSET[0], 'y': y + OFFSET[1], 'deg': deg, 'place_local': [x, y, deg],
            'fab_box': [round(fx0 - OFFSET[0], 3), round(fy0 - OFFSET[1], 3), round(fx1 - OFFSET[0], 3), round(fy1 - OFFSET[1], 3)],
            'pin_nets': c['pin_nets'],
        })"""
new_fb = """        has_fab = (fx0 < 1e8)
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
        })"""
assert old_fb in s
s = s.replace(old_fb, new_fb)
open(p, 'w', encoding='utf-8').write(s)

# 2. circuit_def.py: apply manual_ic_anchors.json at end of build_mainboard before return
p2 = os.path.join(ROOT, 'scripts/circuit_def.py')
s2 = open(p2, encoding='utf-8').read()
s2 = s2.replace('    return b.comps\n\n\ndef build_dock():', '''    # apply precomputed IC anchor positions if available
    anchor_path = os.path.join(ROOT, 'scripts/manual_ic_anchors.json')
    if os.path.exists(anchor_path):
        anchors = json.load(open(anchor_path, encoding='utf-8'))
        for c in b.comps:
            if c['ref'] in anchors:
                c['place'] = tuple(anchors[c['ref']])
    return b.comps


def build_dock():''', 1)
open(p2, 'w', encoding='utf-8').write(s2)

# 3. place_smd.py: use fx['fixed'] fab_board clean boxes (skip WirePad single pads & MH holes for body checks; keep bodies for connectors/TF/ICs)
p3 = os.path.join(ROOT, 'scripts/place_smd.py')
s3 = open(p3, encoding='utf-8').read()
old_fb_block = s3[s3.index('    # handle mainboard fixed_bodies_local double offset check'):s3.index('    placer = SMDPlacer(')]
new_fb_block = '''    # clean body boxes from fx['fixed'] using fab_board (board coords), only for components with physical bodies (skip WirePad, MH, test pads)
    fixed_bodies_local = []
    for f in fx['fixed']:
        if f['short'] in ('Conn_01x01', 'MountingHole') or f['ref'].startswith('MH') or f['ref'].startswith('TP'):
            continue
        fb = f['fab_board']
        fixed_bodies_local.append(tuple(fb))
'''
s3 = s3.replace(old_fb_block, new_fb_block)
open(p3, 'w', encoding='utf-8').write(s3)

# 4. place_ic_anchors.py: use fab_board from fx['fixed'] and skip WirePad/MH bodies, so anchors chosen on clean bodies
p4 = os.path.join(ROOT, 'scripts/place_ic_anchors.py')
s4 = open(p4, encoding='utf-8').read()
s4 = s4.replace("fixed_bodies = [(f['fab_box'][0]+100, f['fab_box'][1]+100, f['fab_box'][2]+100, f['fab_box'][3]+100)\n                    for f in fx['fixed'] if not f['ref'].startswith('MH')]",
                "fixed_bodies = [tuple(f['fab_board']) for f in fx['fixed'] if not (f['short'] in ('Conn_01x01', 'MountingHole') or f['ref'].startswith('MH') or f['ref'].startswith('TP'))]")
open(p4, 'w', encoding='utf-8').write(s4)
print('Patched prepare_fixed, circuit_def, place_smd, place_ic_anchors.')
