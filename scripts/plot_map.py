from PIL import Image, ImageDraw
import sys
sys.path.insert(0, r'D:/prowork/2026-12-29-20-39-26/scripts')
import layout_planner as lp

S = 14  # px per mm
W, H = int(110 * S), int(76 * S)
im = Image.new('RGB', (W, H), (245, 245, 245))
d = ImageDraw.Draw(im)

def px(x, y):
    # map KiCad X in [-55,55], Y in [-38,38]
    return ((x + 55) * S, (y + 38) * S)

def rect(r, fill=None, outline=None, width=2):
    p0 = px(r[0], r[1]); p1 = px(r[2], r[3])
    d.rectangle([p0, p1], fill=fill, outline=outline, width=width)

# board rect
rect((-49, -32, 49, 32), fill=(220, 240, 220), outline=(0, 100, 0), width=3)
# grid every 5mm
for x in range(-50, 51, 5):
    d.line([px(x, -32), px(x, 32)], fill=(180, 205, 180), width=1)
    d.text(px(x + 0.2, -34.5), str(x), fill=(0, 0, 0))
for y in range(-30, 31, 5):
    d.line([px(-49, y), px(49, y)], fill=(180, 205, 180), width=1)
    d.text(px(-55, y - 1), str(y), fill=(0, 0, 0))

# cutouts
rect(lp.CUT, fill=(255, 255, 255), outline=(200, 0, 0), width=3)
d.text(px(-20, 10), 'BAT CUTOUT', fill=(200, 0, 0))
rect(lp.P1N, fill=(255, 255, 255), outline=(200, 0, 0), width=3)
d.text(px(33, -10), 'P1 NOTCH', fill=(200, 0, 0))

# screen PCB projection outline (blue dashed)
r = lp.SCR_PCB
d.rectangle([px(r[0], r[1]), px(r[2], r[3])], outline=(0, 80, 255), width=2)
d.text(px(-48, -27.5), 'SCREEN PCB (Z=11.7)', fill=(0, 80, 255))

# screen SMD boxes
for x0, y0, x1, y1, zb in lp.SCREEN_SMD:
    rect((x0, y0, x1, y1), fill=(255, 210, 180), outline=(220, 120, 0), width=2)
    d.text(px(x0 + 0.3, (y0+y1)/2 - 1), f'Z{zb}', fill=(150, 60, 0))

# MIC module
rect(lp.MIC_MOD, fill=(255, 240, 150), outline=(180, 150, 0), width=2)
d.text(px(3, -28), 'MIC MODULE', fill=(120, 90, 0))

# fixed pads & bodies
for k, f in lp.FIXED.items():
    for b, zt in f['bodies']:
        rect(b, fill=(200, 190, 230), outline=(100, 80, 180), width=1)
    for p in f['pads']:
        pr = (p[1]-p[3], p[2]-p[4], p[1]+p[3], p[2]+p[4])
        rect(pr, fill=(200, 40, 40), outline=(120, 0, 0), width=1)
    if f['body' if 'body' in f else 'bodies']:
        b0 = f['bodies'][0][0]
        cx, cy = (b0[0]+b0[2])/2, (b0[1]+b0[3])/2
        d.text(px(cx-2.5, cy-1), k, fill=(60, 0, 120))

# NPTH & U slots
for hx, hy, hr in lp.NPTH:
    d.ellipse([px(hx-hr, hy-hr), px(hx+hr, hy+hr)], fill=(255, 255, 255), outline=(0, 0, 0), width=3)
for ux, uy, ur in lp.USLOTS:
    d.rectangle([px(-49, uy-ur), px(ux, uy+ur)], fill=(255, 255, 255), outline=(0, 0, 0), width=2)

im.save(r'D:/prowork/2026-12-29-20-39-26/.research/mainboard_map_kicad.png')
print('saved map')
