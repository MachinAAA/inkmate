"""Clean pixel-level Z-buffer software renderer for InkMate previews (pure numpy + PIL, no OpenGL/matplotlib artifacts)."""
import json
import math
import os

import numpy as np
from PIL import Image, ImageDraw, ImageFont

import sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import build_enclosure as be
import cadquery as cq

ROOT = be.ROOT
ENCL = be.ENCL_DIR


def tess(shape, tol=0.12, ang=0.2):
    vs, ts = shape.tessellate(tol, ang)
    v = np.array([[p.x, p.y, p.z] for p in vs], dtype=np.float64)
    t = np.array(ts, dtype=np.int32)
    return v, t


def render_scene(items, out_path, eye, target, up=(0, 0, 1), size=(1100, 900), margin=1.10, title='', ground_z=None):
    eye = np.array(eye, dtype=np.float64)
    target = np.array(target, dtype=np.float64)
    up = np.array(up, dtype=np.float64)
    fwd = target - eye
    fwd /= np.linalg.norm(fwd)
    right = np.cross(fwd, up)
    right /= np.linalg.norm(right)
    cup = np.cross(right, fwd)

    meshes = []
    all_uv = []
    light_dir = np.array([-0.35, -0.55, 0.85])
    light_dir /= np.linalg.norm(light_dir)
    view_dir = -fwd

    for shape, color in items:
        v, t = tess(shape)
        if len(t) == 0:
            continue
        rel = v - target
        px = rel @ right
        py = rel @ cup
        pz = rel @ fwd  # larger = closer to eye? fwd = target-eye points away from eye -> smaller dot = closer to eye
        uv = np.stack([px, -py], axis=1)
        all_uv.append(uv)
        # face normals & shading
        p0, p1, p2 = v[t[:, 0]], v[t[:, 1]], v[t[:, 2]]
        n = np.cross(p1 - p0, p2 - p0)
        ln = np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
        n = n / ln
        ndotl = np.clip(n @ light_dir, 0, 1)
        # also allow two-sided lighting in case of inverted faces on booleans
        ndotl2 = np.clip(-n @ light_dir, 0, 1)
        nd = np.maximum(ndotl, ndotl2 * 0.85)
        shade = 0.38 + 0.62 * nd
        base = np.array(color, dtype=np.float64)
        cols = np.clip(base[None, :] * shade[:, None], 0, 1)
        meshes.append((uv, pz, t, cols))

    all_uv_cat = np.vstack(all_uv)
    mn = all_uv_cat.min(axis=0)
    mx = all_uv_cat.max(axis=0)
    span = (mx - mn).max() * margin
    scale = min(size[0], size[1]) / span
    center_uv = (mn + mx) / 2

    W, H = size
    img = np.ones((H, W, 3), dtype=np.float64) * np.array([0.955, 0.948, 0.928])
    zbuf = np.full((H, W), -np.inf, dtype=np.float64)

    # subtle floor shadow ellipse in background
    if ground_z is not None:
        # project center shadow on ground
        sh_col = np.array([0.90, 0.89, 0.86])
        # draw soft shadow via PIL before main raster? Add elliptical gradient directly on img
        yy, xx = np.mgrid[0:H, 0:W]
        ex, ey_ = W * 0.5, H * 0.83
        ell = ((xx - ex) / (W * 0.34)) ** 2 + ((yy - ey_) / (H * 0.10)) ** 2
        a = np.exp(-ell * 2.2) * 0.45
        img = img * (1 - a[:, :, None]) + sh_col * a[:, :, None]

    for uv, pz, t, cols in meshes:
        s_uv = np.empty_like(uv)
        s_uv[:, 0] = (uv[:, 0] - center_uv[0]) * scale + W / 2
        s_uv[:, 1] = (uv[:, 1] - center_uv[1]) * scale + H / 2
        for ti in range(len(t)):
            i0, i1, i2 = t[ti]
            x0, y0 = s_uv[i0]; x1, y1 = s_uv[i1]; x2, y2 = s_uv[i2]
            # depth: smaller pz (along fwd from eye to target) is closer -> store -pz as closeness
            d0, d1, d2 = -pz[i0], -pz[i1], -pz[i2]
            xmin = max(0, int(math.floor(min(x0, x1, x2))))
            xmax = min(W - 1, int(math.ceil(max(x0, x1, x2))))
            ymin = max(0, int(math.floor(min(y0, y1, y2))))
            ymax = min(H - 1, int(math.ceil(max(y0, y1, y2))))
            if xmin > xmax or ymin > ymax:
                continue
            den = (y1 - y2) * (x0 - x2) + (x2 - x1) * (y0 - y2)
            if abs(den) < 1e-9:
                continue
            yy, xx = np.mgrid[ymin:ymax + 1, xmin:xmax + 1]
            xx = xx + 0.5; yy = yy + 0.5
            w0 = ((y1 - y2) * (xx - x2) + (x2 - x1) * (yy - y2)) / den
            w1 = ((y2 - y0) * (xx - x2) + (x0 - x2) * (yy - y2)) / den
            w2 = 1.0 - w0 - w1
            inside = (w0 >= -1e-5) & (w1 >= -1e-5) & (w2 >= -1e-5)
            if not inside.any():
                continue
            dep = w0 * d0 + w1 * d1 + w2 * d2
            sub_z = zbuf[ymin:ymax + 1, xmin:xmax + 1]
            upd = inside & (dep > sub_z)
            if upd.any():
                sub_z[upd] = dep[upd]
                sub_img = img[ymin:ymax + 1, xmin:xmax + 1]
                sub_img[upd] = cols[ti]

    out = Image.fromarray((np.clip(img, 0, 1) * 255).astype(np.uint8), 'RGB')
    if title:
        try:
            font = ImageFont.truetype('C:/Windows/Fonts/msyh.ttc', 24)
        except Exception:
            font = ImageFont.load_default()
        dr = ImageDraw.Draw(out)
        dr.text((28, 22), title, fill=(60, 58, 55), font=font)
    out.save(out_path)


def main():
    front = be.build_front_shell()
    back = be.build_back_shell()
    knob_local = be.build_knob_cap()
    knob = be.knob_assembly_placement_shape(knob_local)
    rec_local = be.build_rec_key_cap()
    rec = be.rec_key_assembly_shape(rec_local)
    slider = be.build_slider_cap()
    dock_local = be.build_dock_body()
    w0 = be.compute_w0_z(dock_local)
    dock_world = be.place_in_world(dock_local, w0)

    envs = dict(be.component_envelopes())
    # screen display face inside window
    screen_face = be.rrect_prism(66.6, 28.7, 15.68, 15.72, 0.8, cx=-1.70, cy=9.0)
    # brass contact heads on back face (Z=0) and iron plates visible in recess
    brass_heads = [be.cone_z(cx, cy, 0.0, 1.2, 3.15, 2.4) for cx, cy in be.BACK_CONTACTS]
    irons = [be.cyl(ix, iy, 0.1, 0.3, 4.95) for ix, iy in be.IRON_POS]

    cream_f = (0.96, 0.935, 0.89)
    cream_b = (0.93, 0.91, 0.86)
    orange = (0.96, 0.46, 0.16)
    dark_screen = (0.80, 0.81, 0.79)
    brass = (0.80, 0.62, 0.24)
    iron_c = (0.72, 0.74, 0.76)

    # 1 front iso (camera looking from front (+Y in device? Screen window is on +Z face; front of device faces +Z; user looks from +Z and slight +Y/-Y)
    # Note device 'front face' is Z=18 plane (top Z); knob is on Z=18 face; user sees Z+ side with X right, Y up -> view from (X+, Y-, Z+)
    render_scene([(back, cream_b), (front, cream_f), (knob, (0.95, 0.93, 0.89)), (rec, orange), (slider, (0.45, 0.46, 0.48)), (screen_face, dark_screen)],
                 os.path.join(ENCL, 'preview_device_front_iso.png'),
                 eye=(-85, -110, 175), target=(0, 0, 12), up=(0, 1, 0), size=(1100, 900), margin=1.14,
                 title='InkMate 墨伴 — 前壳装配正视（奶油白 R8 圆润外壳 / 橙色录音键 / EC11 旋钮）')

    # 2 back iso (from -Z looking back with brass contacts and iron circles)
    render_scene([(back, cream_b), (front, cream_f), (knob, (0.95, 0.93, 0.89))] +
                 [(h, brass) for h in brass_heads] + [(ic, iron_c) for ic in irons],
                 os.path.join(ENCL, 'preview_device_back_iso.png'),
                 eye=(95, -115, -165), target=(0, 4, 4), up=(0, 1, 0), size=(1100, 900), margin=1.12,
                 title='后壳外观 — 4 颗 M3 黄铜沉头背触点 + 2 片 Ø10 铁片沉槽')

    # 3 Exploded stack along Z
    dz_pcb = 18.0
    dz_scr = 40.0
    dz_front = 76.0
    dz_knob = 92.0
    items_ex = [
        (back, cream_b),
        (envs['battery_cell'], (0.24, 0.25, 0.28)),
        (envs['mainboard_pcb'].translate((0, 0, dz_pcb)), (0.16, 0.45, 0.28)),
        (envs['esp32_module'].translate((0, 0, dz_pcb)), (0.80, 0.80, 0.83)),
        (envs['ec11_enc'].translate((0, 0, dz_pcb)), (0.68, 0.70, 0.73)),
        (envs['tf_card_assy'].translate((0, 0, dz_pcb)), (0.55, 0.56, 0.58)),
        (envs['buzzer'].translate((0, 0, dz_pcb)), (0.30, 0.30, 0.32)),
        (envs['screen_pcb'].translate((0, 0, dz_scr)), (0.18, 0.48, 0.30)),
        (envs['screen_glass'].translate((0, 0, dz_scr)), (0.80, 0.81, 0.80)),
        (front.translate((0, 0, dz_front)), cream_f),
        (rec.translate((0, 0, dz_front + 6)), orange),
        (knob.translate((0, 0, dz_knob)), (0.95, 0.93, 0.89)),
    ]
    render_scene(items_ex, os.path.join(ENCL, 'preview_exploded_stack.png'),
                 eye=(-135, -165, 150), target=(0, 0, 62), up=(0, 1, 0), size=(1100, 1050), margin=1.12,
                 title='内部堆叠爆炸图（后壳 / 电池 / 主板 / 屏幕总成 / 前壳与旋钮键帽）')

    # 4 Device on dock in world coords (dock tilted 65 deg; front of device faces +Z transformed by rotation about X +65 -> local z_l direction becomes (0, -sin65, cos65))
    # After rotation about X by +65°, body front (local z_l = 25) points toward (0, -0.906, +0.423) -> device front faces -Y and slightly +Z!
    # So user stands at -Y looking toward +Y: camera eye at (120, -190, 140)
    scr_face_dk = be.place_in_world(be.rrect_prism(66.6, 28.7, 15.70, 15.76, 0.8, cx=-1.70, cy=9.0).translate((0, 35, 7)), w0)
    scr_pcb_dk = be.place_in_world(envs['screen_pcb'].translate((0, 35, 7)), w0)
    render_scene([(dock_world, (0.94, 0.92, 0.87)), (scr_pcb_dk, (0.2, 0.4, 0.28)), (scr_face_dk, dark_screen),
                  (be.place_in_world(be.build_front_shell().translate((0, 35, 7)), w0), cream_f),
                  (be.place_in_world(be.build_back_shell().translate((0, 35, 7)), w0), cream_b),
                  (be.place_in_world(knob.translate((0, 35, 7)), w0), (0.95, 0.93, 0.89)),
                  (be.place_in_world(rec.translate((0, 35, 7)), w0), orange)],
                 os.path.join(ENCL, 'preview_device_on_dock.png'),
                 eye=(135, -210, 155), target=(-6, 25, 58), up=(0, 0, 1), size=(1100, 980), margin=1.12, ground_z=0.0,
                 title='整机吸附在磁吸充电通讯底座上（底座斜靠角 65°，Type-C 出线口距桌面充足）')

    # 5 Dock alone + loaded PCB/Pogo/magnets view
    render_scene([(dock_world, (0.94, 0.92, 0.87))],
                 os.path.join(ENCL, 'preview_dock_alone.png'),
                 eye=(-115, -195, 170), target=(-8, 25, 45), up=(0, 0, 1), size=(1100, 900), margin=1.12, ground_z=0.0,
                 title='底座打印件（4 根 Ø5 硬限位柱 + 2 个磁铁穿孔凸台 + 前托唇让线槽）')

    # 5b Dock loaded with PCB + Pogo + USB-C + magnets (transform each dock-local envelope to world)
    dl_items = [(dock_world, (0.94, 0.92, 0.87))]
    col_map = {'dock_pcb': (0.15, 0.43, 0.28), 'usb_c_shell': (0.75, 0.77, 0.80)}
    for nm, shp in be.dock_local_envelopes():
        col = col_map.get(nm, (0.88, 0.72, 0.25) if 'pogo' in nm else (0.82, 0.82, 0.86))
        dl_items.append((be.place_in_world(shp, w0), col))
    render_scene(dl_items, os.path.join(ENCL, 'preview_dock_loaded.png'),
                 eye=(110, -190, 185), target=(-8, 25, 40), up=(0, 0, 1), size=(1100, 950), margin=1.12,
                 title='底座装入 PCB 与 Pogo 顶针、磁铁示意（磁铁凸台顶 z_l=6.75 低于硬限位 0.25mm）')

    # Also update wall-thickness report with groove bridge thickness measured beside mic hole (X=20, Z=10.3)
    from OCP.BRepClass3d import BRepClass3d_SolidClassifier
    from OCP.gp import gp_Pnt
    from OCP.TopAbs import TopAbs_IN, TopAbs_ON
    def ray_y_wall(shape, x, z):
        inside = []
        y = 33.0
        while y <= 35.2 + 1e-9:
            cls = BRepClass3d_SolidClassifier(shape.wrapped, gp_Pnt(x, y, z), 1e-6)
            inside.append(cls.State() in (TopAbs_IN, TopAbs_ON))
            y += 0.01
        runs = []
        st = None
        for i, v in enumerate(inside + [False]):
            if v and st is None: st = i
            elif not v and st is not None:
                runs.append(round((i - st) * 0.01, 2)); st = None
        return runs
    rep_p = os.path.join(ENCL, 'interference_and_wall_report.json')
    rep = json.load(open(rep_p, encoding='utf-8'))
    rep['wall_thickness']['mic_groove_residual_wall_Y_thickness_mm'] = ray_y_wall(front, 20.0, 10.3)
    json.dump(rep, open(rep_p, 'w', encoding='utf-8'), ensure_ascii=False, indent=1)
    print('mic groove residual wall thickness mm:', rep['wall_thickness']['mic_groove_residual_wall_Y_thickness_mm'])
    print('All clean previews rendered.')


if __name__ == '__main__':
    main()
