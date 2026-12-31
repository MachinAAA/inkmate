import json, sys
from PIL import Image, ImageDraw

fx = json.load(open('scripts/mainboard_fixed_pads.json'))
smd = json.load(open('scripts/mainboard_smd_placement.json'))
edges = json.load(open('scripts/mainboard_edges.json'))

scale = 14
W, H = int((152 - 48) * scale), int((136 - 64) * scale)
img = Image.new('RGB', (W, H), (248, 250, 252))
dr = ImageDraw.Draw(img)

def px(x, y):
    return ((x - 48) * scale, (y - 64) * scale)

def rect(b, fill, outline=None):
    x0, y0 = px(b[0], b[1]); x1, y1 = px(b[2], b[3])
    dr.rectangle([x0, y0, x1, y1], fill=fill, outline=outline)

for seg in edges['segs']:
    x0, y0 = px(seg[0], seg[1]); x1, y1 = px(seg[2], seg[3])
    dr.line([x0, y0, x1, y1], fill=(30, 30, 30), width=3)

for f in fx['fixed']:
    b = f['fab_board']
    if f['short'] not in ('Conn_01x01', 'MountingHole'):
        rect(b, (225, 232, 240), (120, 130, 160))
    # label
    cx, cy = f['x'], f['y']
    tx, ty = px(cx, cy)
    dr.text((tx - 8, ty - 5), f['ref'], fill=(20, 20, 90))

for p in fx['pads']:
    fill = (255, 190, 90) if p['attr'] == 0 else (200, 160, 110)
    if p['attr'] == 3:
        fill = (110, 110, 110)
    rect((p['x0'], p['y0'], p['x1'], p['y1']), fill, (120, 70, 20))

# draw SMD placements from pad geom
sys.path.insert(0, 'scripts')
import place_smd_clean as ps
for ref, (lx, ly, deg) in smd.items():
    cx, cy = lx + 100, ly + 100
    fp = 'R_0805_2012Metric_Pad1.20x1.40mm_HandSolder'
    bb = ps.body_box(fp, deg)
    rect((cx + bb[0], cy + bb[1], cx + bb[2], cy + bb[3]), (210, 245, 210), (40, 130, 40))
    for num, dx, dy, hw, hh in ps.pad_geom(fp, deg):
        rect((cx + dx - hw, cy + dy - hh, cx + dx + hw, cy + dy + hh), (240, 150, 70), None)
    tx, ty = px(cx, cy)
    dr.rectangle([tx-13, ty-6, tx+14, ty+5], fill=(255, 255, 255))
    dr.text((tx - 12, ty - 5), ref, fill=(0, 90, 0))

# KO_RF
k = edges['rule_polys'][0]
rect((k[0][0], k[0][1], k[2][0], k[2][1]), (255, 225, 225), (255, 0, 0))

img.save('scripts/layout_now.png')
print('Saved scripts/layout_now.png')
sys.exit(0)
