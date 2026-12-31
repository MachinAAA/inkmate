import sys, numpy as np
from PIL import Image, ImageDraw
sys.path.insert(0, 'scripts')
import place_smd_clean as ps

cp = ps.CleanPlacer('mainboard')
deg = 0
fp = 'R_0805_2012Metric_Pad1.20x1.40mm_HandSolder'
pg = ps.pad_geom(fp, deg)
bb = ps.body_box(fp, deg)
rel = np.array([[p[1]-p[3], p[2]-p[4], p[1]+p[3], p[2]+p[4]] for p in pg])
xs = np.arange(52.0, 148.01, 0.5)
ys = np.arange(68.5, 131.51, 0.5)
XX, YY = np.meshgrid(xs, ys)
cxs = XX.ravel(); cys = YY.ravel()
b_arr = np.column_stack([cxs+bb[0], cys+bb[1], cxs+bb[2], cys+bb[3]])
prs = np.zeros((len(cxs), len(pg), 4))
for k in range(len(pg)):
    prs[:, k, :] = rel[k] + np.column_stack([cxs, cys, cxs, cys])

m = np.ones(len(cxs), dtype=bool)
def rep(label):
    print(f'{label:32s}: {m.sum():7d} / {len(m)}  ({100*m.mean():.2f}%)')

rep('start')
for cr in cp.cuts:
    ok = np.ones(len(cxs), dtype=bool)
    for k in range(len(pg)):
        ok &= ps.rect_gap(prs[:, k, :], np.array([cr])).min(axis=1) >= 0.7
    m &= ok
rep('cuts +0.7')
ok = np.ones(len(cxs), dtype=bool)
for hx, hy, hr in cp.npth:
    dx = np.maximum(np.maximum(prs[:,:,0]-hx, hx-prs[:,:,2]), 0)
    dy = np.maximum(np.maximum(prs[:,:,1]-hy, hy-prs[:,:,3]), 0)
    ok &= (np.hypot(dx, dy).min(axis=1) >= hr + 1.0)
m &= ok
rep('npth +1.0')
ok = np.ones(len(cxs), dtype=bool)
for hx, hy, rr in cp.mh_res:
    dx = np.maximum(np.maximum(prs[:,:,0]-hx, hx-prs[:,:,2]), 0)
    dy = np.maximum(np.maximum(prs[:,:,1]-hy, hy-prs[:,:,3]), 0)
    ok &= (np.hypot(dx, dy).min(axis=1) >= rr)
m &= ok
rep('mh_res')
ok = np.ones(len(cxs), dtype=bool)
for k in range(len(pg)):
    ok &= ps.rect_gap(prs[:, k, :], cp.fixed_fcu_pads).min(axis=1) >= 0.5
m &= ok
rep('fixed_fcu_pads +0.5')
m &= ~ps.gap_boxes(b_arr, np.array(cp.fixed_bodies), 0.25)
rep('fixed_bodies +0.25')
m &= ~ps.gap_boxes(b_arr, np.array(cp.extra_body), 0.35)
rep('extra_body +0.35')
kl = cp.ko
ok = np.ones(len(cxs), dtype=bool)
for k in range(len(pg)):
    r = prs[:, k, :]
    ok &= ~((r[:,0] < kl[2]+0.3) & (r[:,2] > kl[0]-0.3) & (r[:,1] < kl[3]+0.3) & (r[:,3] > kl[1]-0.3))
ok &= ~((cxs >= kl[0]) & (cxs <= kl[2]) & (cys >= kl[1]) & (cys <= kl[3]))
m &= ok
rep('ko')
for sb in cp.ind_b:
    ok = np.ones(len(cxs), dtype=bool)
    for r in list(prs) + [b_arr]:
        pass
    for k in range(len(pg)):
        r = prs[:, k, :]
        ok &= ~((r[:,0] < sb[2]+0.2) & (r[:,2] > sb[0]-0.2) & (r[:,1] < sb[3]+0.2) & (r[:,3] > sb[1]-0.2))
    ok &= ~((b_arr[:,0] < sb[2]+0.2) & (b_arr[:,2] > sb[0]-0.2) & (b_arr[:,1] < sb[3]+0.2) & (b_arr[:,3] > sb[1]-0.2))
    m &= ok
rep('ind_b')

# Render map
scale = 10
W = int((150-50)*scale); H = int((134-66)*scale)
img = Image.new('RGB', (W, H), (230, 230, 230))
dr = ImageDraw.Draw(img)
def rect_px(r, fill, outline=None):
    x0 = (r[0]-50)*scale; y0 = (r[1]-66)*scale
    x1 = (r[2]-50)*scale; y1 = (r[3]-66)*scale
    dr.rectangle([x0, y0, x1, y1], fill=fill, outline=outline)
for cr in cp.cuts: rect_px(cr, (180,180,220))
for b in cp.fixed_bodies: rect_px(b, (170,170,170), (100,100,100))
for p in cp.fixed_fcu_pads: rect_px(p, (220,180,120))
for hx,hy,hr in cp.npth:
    rect_px((hx-hr,hy-hr,hx+hr,hy+hr), (120,120,120))
rect_px(cp.ko, (255,200,200), (255,0,0))
for sb in cp.extra_body + cp.ind_b: rect_px(sb, (200,160,220), (120,0,160))
for x, y, okk in zip(cxs, cys, m):
    if okk:
        dr.point(((x-50)*scale, (y-66)*scale), fill=(0, 170, 60))
img.save('scripts/diag_smd_free.png')
print('Saved scripts/diag_smd_free.png, free points at 0.5mm grid (deg=0):', m.sum())
sys.exit(0)
