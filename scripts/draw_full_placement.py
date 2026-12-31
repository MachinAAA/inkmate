"""Draw full placement (fixed + SMD) in KiCad local coords for visual check."""
import json, math, sys, os
from PIL import Image, ImageDraw

ROOT = r'D:/prowork/2026-12-29-20-39-26'
sys.path.insert(0, os.path.join(ROOT, 'scripts'))
sys.path.insert(0, os.path.join(ROOT, 'hardware'))
import circuit_def as cd

GEO = json.load(open(os.path.join(ROOT, 'scripts/inkmate_fp_local.json'), encoding='utf-8'))


def rot(x, y, deg):
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    return (x * c + y * s, -x * s + y * c)


def draw_board(name, comps):
    L = cd.P.LAYOUT
    fx = json.load(open(os.path.join(ROOT, 'scripts', f'{name}_fixed_pads.json'), encoding='utf-8'))
    smd = json.load(open(os.path.join(ROOT, 'scripts', f'{name}_smd_placement.json'), encoding='utf-8'))
    smd_by_ref = {}
    for c in comps:
        if c['ref'] in smd:
            smd_by_ref[c['ref']] = (c, smd[c['ref']])

    fixed_by_ref = {}
    for c in comps:
        if c['place'] is not None:
            fixed_by_ref[c['ref']] = c

    S = 16 if name == 'mainboard' else 18
    if name == 'mainboard':
        xmin, xmax, ymin, ymax = -55, 55, -38, 38
    else:
        xmin, xmax, ymin, ymax = -36, 36, -40, 40
    W, H = int((xmax - xmin) * S), int((ymax - ymin) * S)
    im = Image.new('RGB', (W, H), (250, 250, 250))
    d = ImageDraw.Draw(im)

    def px(x, y):
        return ((x - xmin) * S, (y - ymin) * S)

    def rect(r, fill=None, outline=None, w=1):
        d.rectangle([px(r[0], r[1]), px(r[2], r[3])], fill=fill, outline=outline, width=w)

    # board outline
    if name == 'mainboard':
        rect((-49, -32, 49, 32), fill=(232, 246, 232), outline=(0, 100, 0), w=3)
        rect((-40.5, -5.5, 13.5, 29.5), fill=(255, 255, 255), outline=(200, 0, 0), w=2)
        rect((29.5, -21.0, 50.5, 2.0), fill=(255, 255, 255), outline=(200, 0, 0), w=2)
        ko = L['ESP32']['ko']
        rect((max(ko[0], -49), max(ko[1], -32), min(ko[2], 49), min(ko[3], 32)), outline=(255, 0, 255), w=2)
        for x0, y0, x1, y1 in [(u[0]-3.4, u[1]-3.4, -49.5, u[1]+3.4) for u in []]:
            pass
        for ux, uy, ur in [(-47.1, -25.55, 3.4), (-47.1, 7.55, 3.4)]:
            rect((-49.5, uy - ur, ux, uy + ur), fill=(255, 255, 255), outline=(60, 60, 60), w=1)
        for hx, hy, r0 in [(37.6, -25.55, 3.0), (37.6, 7.55, 3.0)]:
            d.ellipse([px(hx-r0, hy-r0), px(hx+r0, hy+r0)], fill=(255,255,255), outline=(60,60,60), width=2)
        # MIC module outline
        mb = L['mic']['module_box_k']
        rect(mb, outline=(200, 160, 0), w=2)
        d.text(px(mb[0] + 1, mb[1] + 1), 'MIC ZONE', fill=(160, 120, 0))
    else:
        rect((-30, -34, 30, 34), fill=(232, 246, 232), outline=(0, 100, 0), w=3)
        for mx in (-22, 22):
            rect((mx - 5.6, -18.5 - 5.6, mx + 5.6, -18.5 + 5.6), fill=(255, 255, 255), outline=(200, 0, 0), w=2)
            d.text(px(mx - 3, -19), 'MAG', fill=(180, 0, 0))

    # draw footprints helper
    def draw_fp(ref, short_name, ox, oy, deg, is_smd, label=None):
        info = GEO[short_name]
        fab = info['fab']
        if fab:
            pts = [rot(x, y, deg) for x, y in [(fab[0], fab[1]), (fab[2], fab[1]), (fab[2], fab[3]), (fab[0], fab[3])]]
            xs = [p[0] for p in pts]; ys = [p[1] for p in pts]
            bb = (ox + min(xs), oy + min(ys), ox + max(xs), oy + max(ys))
            d.rectangle([px(bb[0], bb[1]), px(bb[2], bb[3])], outline=(140, 110, 170) if not is_smd else (90, 130, 90), width=1)
        for p in info['pads']:
            dx, dy = rot(p['x'], p['y'], deg)
            ang = (p['rot'] + deg) % 180
            swap = not (abs(ang) < 1 or abs(ang - 180) < 1)
            hw, hh = (p['w']/2, p['h']/2) if not swap else (p['h']/2, p['w']/2)
            if p['attr'] == 3:
                col = (245, 245, 245)
            elif p['attr'] == 1:
                col = (200, 70, 50) if p['num'] != '1' else (180, 30, 30)
            else:
                col = (170, 110, 40)
            rect((ox + dx - hw, oy + dy - hh, ox + dx + hw, oy + dy + hh), fill=col, outline=(90, 30, 20), w=1)
        # label
        txt = label or ref
        d.rectangle([px(ox - 2.5, oy - 1.6), px(ox + 2.5, oy + 1.6)], fill=(255, 255, 230))
        d.text(px(ox - 2.2, oy - 1.2), txt, fill=(0, 40, 120))

    for ref, c in fixed_by_ref.items():
        ox, oy, deg = c['place']
        draw_fp(ref, c['fp'].split(':')[1], ox, oy, deg, False)
    for ref, (c, (ox, oy, deg)) in smd_by_ref.items():
        draw_fp(ref, c['fp'].split(':')[1], ox, oy, deg, True)

    # U1 ESP32 body outline
    if name == 'mainboard':
        e = L['ESP32']
        eb = e['body']
        rect(eb, outline=(40, 80, 200), w=2)
        d.text(px((eb[0]+eb[2])/2 - 4, (eb[1]+eb[3])/2), 'ESP32', fill=(20, 40, 180))
        sx, sy = L['EC11']['shaft_dev']
        d.ellipse([px(sx-7.9, -sy-7.9), px(sx+7.9, -sy+7.9)], outline=(220, 0, 120), width=2)

    out = os.path.join(ROOT, '.research', f'{name}_full_placement.png')
    im.save(out)
    print('saved', out)


if __name__ == '__main__':
    draw_board('mainboard', cd.build_mainboard())
    draw_board('dock', cd.build_dock())
