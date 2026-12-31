"""
InkMate 墨伴 — Parametric CadQuery 3D model of cream-white rounded enclosure & magnetic charging dock.
Outputs STL (print-ready local coords) and STEP (assembly device coords) to enclosure/stl & enclosure/step,
plus interference / wall-thickness report JSON and shaded assembly preview PNGs (matplotlib Agg, no GUI).
"""
import json
import math
import os
import sys
import traceback

import numpy as np
import cadquery as cq
from cadquery import Vector

ROOT = r'D:/prowork/2026-12-29-20-39-26'
sys.path.insert(0, os.path.join(ROOT, 'hardware'))
import inkmate_params as P

ENCL_DIR = os.path.join(ROOT, 'enclosure')
STL_DIR = os.path.join(ENCL_DIR, 'stl')
STEP_DIR = os.path.join(ENCL_DIR, 'step')
for d in (STL_DIR, STEP_DIR):
    os.makedirs(d, exist_ok=True)

# ---------------- parameters (mm, device coords Z=0 back outer face, Z=18 front outer face) ----------------
W, H, D = 104.0, 70.0, 18.0
R_OUT = 8.0
WALL = 1.5
Z_SPLIT = 5.8
Z_FRONT_IN = 16.5
Z_REAR_IN = 1.5
PCB_W, PCB_H, PCB_T = 98.0, 64.0, 1.6
Z_PCB_BOT, Z_PCB_TOP = 5.8, 7.4

# Derived hole positions from inkmate_params (device coords)
KNOB_X, KNOB_Y = P.KNOB_SHAFT_DEV          # (22.0, -16.5)
BUZ_X, BUZ_Y = P.BUZ_SOUND_HOLE_DEV        # (45.3, -6.2)
LED_POS = list(P.LED_HOLES_DEV.values())   # 3 tuples
LED_REC_HOLE = P.LED_HOLES_DEV['LED_REC']
REC_KEY_X, REC_KEY_Y = P.SW_REC_CENTER_DEV # (45.0, 26.5)
MIC_X = P.LAYOUT['mic']['xc_dev']          # 20.0

# PCB M2 mounting holes: KiCad local -> device (X_k, -Y_k)
MH_LOCAL = [(-36.0, -9.0), (12.0, -15.0), (46.0, 29.0), (-39.0, -29.0)]
MH_DEV = [(x, -y) for x, y in MH_LOCAL]
STANDOFF_DEV = [(-47.10, 25.55), (-47.10, -7.55), (37.60, 25.55), (37.60, -7.55)]
BACK_CONTACTS = list(P.BACK_CONTACTS_DEV)
IRON_POS = [(P.BACK_IRON_XD[0], P.BACK_IRON_YD), (P.BACK_IRON_XD[1], P.BACK_IRON_YD)]
BAT_BOX = P.BAT_CELL_DEV                    # (-39.2, -29.0, 10.8, 5.0)


# ---------------- CadQuery helpers (return cq.Shape) ----------------
def rrect_prism(w, h, z0, z1, r, cx=0.0, cy=0.0):
    s = cq.Workplane('XY').workplane(offset=z0).rect(w, h).extrude(z1 - z0)
    if r > 0:
        try:
            s = s.edges('|Z').fillet(min(r, min(w, h) / 2.0 - 0.05))
        except Exception:
            pass
    return s.translate((cx, cy, 0)).val()


def box(x0, y0, z0, x1, y1, z1):
    return cq.Workplane('XY').workplane(offset=z0).center((x0 + x1) / 2, (y0 + y1) / 2).rect(x1 - x0, y1 - y0).extrude(z1 - z0).val()


def cyl(cx, cy, z0, z1, r):
    return cq.Workplane('XY').workplane(offset=z0).center(cx, cy).circle(r).extrude(z1 - z0).val()


def cone_z(cx, cy, z0, z1, r0, r1):
    s = cq.Solid.makeCone(r0, r1, z1 - z0, Vector(cx, cy, z0), Vector(0, 0, 1))
    return s


def cyl_y(cx, y0, y1, cz, r):
    s = cq.Solid.makeCylinder(r, y1 - y0, Vector(cx, y0, cz), Vector(0, 1, 0))
    return s


def cyl_x(x0, x1, cy, cz, r):
    s = cq.Solid.makeCylinder(r, x1 - x0, Vector(x0, cy, cz), Vector(1, 0, 0))
    return s


def hex_prism(cx, cy, z0, z1, across_flats):
    d_circ = across_flats / math.cos(math.radians(30.0))
    return cq.Workplane('XY').workplane(offset=z0).center(cx, cy).polygon(6, d_circ).extrude(z1 - z0).val()


def fillet_edges_safe(shape, selector, r):
    try:
        wp = cq.Workplane(obj=shape).edges(selector).fillet(r)
        return wp.val()
    except Exception:
        return shape


# ---------------- Build Front Shell (assembly device coords) ----------------
def build_front_shell():
    outer = rrect_prism(W, H, Z_SPLIT, D, R_OUT)
    outer = fillet_edges_safe(outer, '>Z', 1.2)
    inner = rrect_prism(W - 2 * WALL, H - 2 * WALL, Z_SPLIT - 0.1, Z_FRONT_IN, R_OUT - WALL)
    s = outer.cut(inner)

    # Screen window 67.2 x 29.3 center (-1.70, 9.0)
    win = P.SCREEN_WINDOW_DEV
    ww, wh = win[2] - win[0], win[3] - win[1]
    wcx, wcy = (win[0] + win[2]) / 2, (win[1] + win[3]) / 2
    s = s.cut(rrect_prism(ww, wh, 13.5, 20.0, 1.0, wcx, wcy))

    # 3 LED holes (diameter 3.2) and inner flared light-guide cones (support-free 45 deg slope)
    for lx, ly in LED_POS:
        s = s.cut(cyl(lx, ly, 14.0, 20.0, 1.6))
        collar_out = cone_z(lx, ly, 15.2, Z_FRONT_IN + 0.1, 2.45, 2.2)
        s = s.fuse(collar_out)
    for lx, ly in LED_POS:
        s = s.cut(cyl(lx, ly, 14.0, 20.0, 1.6))

    # Knob shaft hole dia 7.4
    s = s.cut(cyl(KNOB_X, KNOB_Y, 14.0, 20.0, 3.7))

    # Rec key hole dia 5.8 + inner guide collar
    s = s.cut(cyl(REC_KEY_X, REC_KEY_Y, 14.0, 20.0, P.SW_REC_HOLE_D / 2))
    s = s.fuse(cone_z(REC_KEY_X, REC_KEY_Y, 15.0, Z_FRONT_IN + 0.1, 3.9, 3.4))
    s = s.cut(cyl(REC_KEY_X, REC_KEY_Y, 14.5, 20.0, P.SW_REC_HOLE_D / 2))

    # Buzzer sound hole dia 4.0 + acoustic cone
    s = s.cut(cyl(BUZ_X, BUZ_Y, 14.0, 20.0, 2.0))
    s = s.fuse(cone_z(BUZ_X, BUZ_Y, 14.8, Z_FRONT_IN + 0.1, 3.3, 3.0))
    s = s.cut(cyl(BUZ_X, BUZ_Y, 14.0, 20.0, 2.0))

    # Top wall mic pickup hole (along Y) at X=MIC_X, Z=9.0 dia 2.4, plus inner-wall shallow pocket
    s = s.cut(cyl_y(MIC_X, 32.5, 35.5, 9.0, 1.2))
    s = s.cut(box(MIC_X - 1.6, 33.0, 8.1, MIC_X + 1.6, 33.85, 10.4))

    # Power switch left wall slot: Y_d in [-20.8,-13.2], Z in [10.1,14.7]
    sy0, sy1, sz0, sz1 = P.SW_POWER_SLOT_DEV
    s = s.cut(box(-53.5, sy0, sz0, -50.0, sy1, sz1))

    # TF card slot on right wall: clear opening for card tail (X up to 51.4) and finger access
    ty0, ty1, tz0, tz1 = P.TF_SLOT_DEV
    s = s.cut(box(49.0, -28.6, 6.6, 53.6, -9.6, 11.6))

    # Rabbet relief at front shell bottom edge so back shell lip seats cleanly (front cavity already wider)
    # Small brand-less clean look, no external text.
    return s


# ---------------- Build Back Shell (assembly device coords) ----------------
def build_back_shell():
    outer = rrect_prism(W, H, 0.0, Z_SPLIT, R_OUT)
    outer = fillet_edges_safe(outer, '<Z', 1.2)
    inner = rrect_prism(W - 2 * WALL, H - 2 * WALL, Z_REAR_IN, Z_SPLIT + 0.1, R_OUT - WALL)
    s = outer.cut(inner)

    # Perimeter alignment/PCB locating rim: outer +-50.35/+-33.35, inner +-49.35/+-32.35, Z=1.5..6.6
    rim_out = rrect_prism(100.7, 66.7, Z_REAR_IN - 0.05, 6.6, R_OUT - WALL + 0.15)
    rim_in = rrect_prism(98.7, 64.7, Z_REAR_IN - 0.05, 6.65, 0.4)
    rim = rim_out.cut(rim_in)
    s = s.fuse(rim)

    # 4 M2 PCB bosses (OD 5.6, top Z=5.8, blind pilot hole dia 1.6 down to Z=2.0)
    for bx, by in MH_DEV:
        boss = cyl(bx, by, Z_REAR_IN - 0.05, Z_PCB_BOT, 2.8)
        s = s.fuse(boss)
        s = s.cut(cyl(bx, by, 2.0, Z_PCB_BOT + 0.2, 0.8))

    # 4 screen standoff support pads (OD 5.4, top Z=5.6)
    for sx, sy in STANDOFF_DEV:
        s = s.fuse(cyl(sx, sy, Z_REAR_IN - 0.05, 5.6, 2.7))
    # Cut rim clearance above support pads so copper standoffs (from Z=5.6 up) never touch rim
    for sx, sy in STANDOFF_DEV:
        s = s.cut(cyl(sx, sy, 5.5, 7.0, 2.65))

    # 4 back-contact M3 brass screw bosses (countersunk from Z=0, nut seat top Z=2.9, side wire slot)
    for cx, cy in BACK_CONTACTS:
        boss = cyl(cx, cy, Z_REAR_IN - 0.05, 2.9, 3.5)
        s = s.fuse(boss)
        # countersunk cone opening from Z=-0.1 to Z=1.45 (r 3.25 -> r 1.65)
        s = s.cut(cone_z(cx, cy, -0.1, 1.55, 3.3, 1.65))
        s = s.cut(cyl(cx, cy, 0.0, 3.05, 1.6))
        # wire side notch toward +Y at Z 3.4..5.4, width 1.8
        s = s.cut(box(cx - 0.9, cy, 3.35, cx + 0.9, cy + 4.0, 5.4))

    # 2 iron sheet recesses on outer face Z=0 (depth 1.15) + internal reinforcement boss OD 11.6 to Z=3.6
    for ix, iy in IRON_POS:
        s = s.fuse(cyl(ix, iy, Z_REAR_IN - 0.05, 3.6, 5.8))
        s = s.cut(cyl(ix, iy, -0.1, 1.15, 5.1))
        # also cut reinforcement boss interior above pocket? Keep solid pillar above Z=1.15 (floor 3.6-1.15=2.45mm)

    # Battery bottom foam cradle pads (2 low rounded pads at Z=1.5..1.8 under battery, height 0.3 so cell sits Z=1.8)
    for px in (-24.0, 0.0):
        s = s.fuse(rrect_prism(14.0, 20.0, Z_REAR_IN - 0.05, 1.8, 2.0, px, -12.0))

    return s


# ---------------- Other small parts (local print coordinates) ----------------
def build_knob_cap():
    # Local Z=0 bottom, height 11.0, OD 15.8 with 12 grip flutes
    h = 11.0
    body = cyl(0, 0, 0, h, 7.9)
    body = fillet_edges_safe(body, '>Z', 0.8)
    # 12 vertical grip grooves on outer side
    for k in range(12):
        a = 2 * math.pi * k / 12.0
        gx, gy = 7.95 * math.cos(a), 7.95 * math.sin(a)
        body = body.cut(cyl(gx, gy, -0.2, h + 0.2, 0.75))
    # Bottom M7 hex nut pocket (across flats 11.4 -> diam circ ~13.15), depth 4.2 (Z=0..4.2)
    body = body.cut(hex_prism(0, 0, -0.1, 4.2, 11.4))
    # Shaft clearance bore from Z=4.2 to Z=10.7 (blind leaving 0.3mm top skin? Leave 0.5mm top skin Z=10.5)
    # Shaft flat orientation D cut on bore
    bore_wp = cyl(0, 0, 4.2, h - 0.5, 3.15)
    body = body.cut(bore_wp)
    # Side radial M2.5 set-screw hole at Z=6.2 along X
    body = body.cut(cyl_x(-9.0, 9.0, 0.0, 6.2, 1.05))
    # Top indicator line groove
    body = body.cut(box(-0.5, 4.2, h - 0.5, 0.5, 7.0, h + 0.1))
    return body


def build_rec_key_cap():
    # Print orientation: cap disc on bed Z=0..2.2, stem pointing up Z=2.2..6.3
    disc = cyl(0, 0, 0, 2.2, 4.25)
    disc = fillet_edges_safe(disc, '<Z', 0.6)
    stem = cyl(0, 0, 2.15, 6.3, 2.6)
    return disc.fuse(stem)


def knob_assembly_placement_shape(knob_local):
    # Bottom of knob at device Z=21.6 (cap spans Z=21.6..32.6), centered at (KNOB_X, KNOB_Y)
    return knob_local.translate((KNOB_X, KNOB_Y, 21.6))


def rec_key_assembly_shape(cap_local):
    # Local disc bottom Z_local=0 -> place disc bottom at Z=18.5 with stem pointing DOWN:
    # mirror around XY plane (scale Z -1) via rotate 180 around X then translate
    flipped = cap_local.rotate((0, 0, 0), (1, 0, 0), 180.0)
    # After flip local Z range is [-6.3, -2.2]; want stem bottom at Z=14.4 -> offset Z = 14.4 + 6.3 = 20.7? Let's compute:
    # flipped stem originally [2.2,6.3] becomes [-6.3,-2.2]; want stem bottom = 14.4 -> dz = 14.4 + 6.3 = 20.7 => disc bottom becomes 20.7-2.2=18.5. Exact!
    return flipped.translate((REC_KEY_X, REC_KEY_Y, 20.7))


def build_slider_cap():
    # Local print orientation: flat on bed (Z print). Build in device orientation first then orient.
    # Left wall X=-52..-50.5, slot Y[-20.8,-13.2] Z[10.1,14.7]
    # Outer paddle outside wall X[-53.5,-51.8], Y[-20.2,-13.8] (6.4 wide), Z[10.5,14.3] (3.8 high)
    paddle = box(-53.5, -20.2, 10.5, -51.8, -13.8, 14.3)
    # Inner linkage tongue through slot center X[-52.2,-47.6], Y[-18.4,-15.6] (2.8 wide), Z[11.4,13.4] (2.0 high)
    tongue = box(-52.2, -18.4, 11.4, -48.05, -15.6, 13.4)
    s = paddle.fuse(tongue)
    return s


def build_mic_duct_ring():
    # Device coords on PCB top Z=7.4..8.62 ring around X[14,26], Y[22.5,32.3] + rear arm to inner wall Y=33.5
    ring_out = box(14.0, 22.5, Z_PCB_TOP, 26.0, 32.3, 8.62)
    ring_in = box(15.6, 24.1, Z_PCB_TOP - 0.1, 24.4, 30.6, 8.7)
    s = ring_out.cut(ring_in)
    # Rear channel arm (passes below module bottom Z=8.7 with top at 8.55)
    arm = box(18.4, 32.0, Z_PCB_TOP, 21.6, 33.42, 8.52)
    s = s.fuse(arm)
    # Hollow center of arm continuing air channel
    s = s.cut(box(19.2, 31.5, Z_PCB_TOP - 0.05, 20.8, 33.3, 8.55))
    return s


# ---------------- Dock body in dock-local coords (x_l, y_l, z_l) ----------------
# Mapping to device/world: x_l = X_d_body, y_l = Y_d_body + 35, z_l = 7.0 + Z_d_body (body back on posts z_l=7.0)
DOCK_Z_POST_TOP = 7.0
DOCK_MAG_TOP = 6.75
DOCK_POGO_TIP_Z = 7.0  # Pogo flange on PCB top z_l=1.0 + working height 6.0
DOCK_TYPEC_XL = -8.0   # x_l = -8 + u_k with J1 u_k=0
DOCK_POGO_XL = [-20.0, -12.0, -4.0, 4.0]
DOCK_POGO_YL = 62.5
DOCK_STOPS = [(-41.0, 23.0), (25.0, 23.0), (-41.0, 63.0), (25.0, 63.0)]
DOCK_MOUNT_XY = [(-32.0, 74.0), (16.0, 74.0), (-32.0, 22.0), (16.0, 22.0)]  # u=+-24 -> x_l=-32/16; v=-30/22 -> y_l=74/22


def build_dock_body():
    # Back plate z_l in [-3, 0], x_l [-46.5, 30.5], y_l [-4, 80], R4 corners
    plate = rrect_prism(77.0, 80.5, -3.0, 0.0, 4.0, cx=(-46.5 + 30.5) / 2, cy=(-4 + 76.5) / 2)

    s = plate
    # 4 hard limit posts dia 5.0 from z_l=0 to z_l=7.0
    for x, y in DOCK_STOPS:
        s = s.fuse(cyl(x, y, -0.05, DOCK_Z_POST_TOP, 2.5))

    # 2 magnet bosses OD 11.0 from z_l=0 to 6.75 with pocket dia 10.15 depth 3.05 (floor z_l=3.7)
    for mx in (-30.0, 14.0):
        s = s.fuse(cyl(mx, DOCK_POGO_YL, -0.05, DOCK_MAG_TOP, 5.5))
        s = s.cut(cyl(mx, DOCK_POGO_YL, 3.7, DOCK_MAG_TOP + 0.1, 5.075))
        # bottom small relief to avoid air pocket under magnet
        s = s.cut(cyl(mx, DOCK_POGO_YL, -0.1, 1.4, 4.6))

    # Shelf wings y_l in [-4, 0], z_l in [-3, 25.4] leaving center notch x_l in [-15, -1] for Type-C cable
    shelf_l = box(-46.5, -4.0, -3.0, -15.0, 0.0, 25.4)
    shelf_r = box(-1.0, -4.0, -3.0, 30.5, 0.0, 25.4)
    s = s.fuse(shelf_l).fuse(shelf_r)

    # Front lip z_l in [25.4, 28.0], y_l in [-4, 5.5], full width
    lip = box(-46.5, -4.0, 25.4, 30.5, 5.5, 28.0)
    lip = fillet_edges_safe(lip, '|X', 0.6)
    s = s.fuse(lip)

    # 4 pilot holes in back plate for M2.5 self-tap screws through PCB NPTH 2.5 holes (blind from z_l=0 down to -2.4)
    for hx, hy in DOCK_MOUNT_XY:
        s = s.cut(cyl(hx, hy, -2.4, 0.2, 1.0))

    # Cable exit bottom slot on back plate beneath Type-C (optional small slot near y_l 2..8 x_l -12..-4 through z_l -3..0 so cable can pass close to plate)
    s = s.cut(box(DOCK_TYPEC_XL - 3.0, -1.5, -3.2, DOCK_TYPEC_XL + 3.0, 3.0, 0.2))

    return s


def export_part(shape_local, shape_assembly, name):
    stl_p = os.path.join(STL_DIR, f'{name}.stl')
    step_p = os.path.join(STEP_DIR, f'{name}.step')
    cq.exporters.export(cq.Workplane(obj=shape_local), stl_p, exportType='STL')
    cq.exporters.export(cq.Workplane(obj=shape_assembly), step_p, exportType='STEP')
    # STEP of assembly placement in STL? Keep STEP in print local coords too or assembly? Export STEP local for printing + assembly combined STEP later
    return stl_p, step_p


# ---------------- Component envelopes (device coords) for interference check ----------------
def component_envelopes():
    env = []
    def add(name, shp):
        env.append((name, shp))

    # Mainboard PCB with cutouts & notches (X[-49,49], Y[-32,32], Z[5.8,7.4])
    pcb = rrect_prism(PCB_W, PCB_H, Z_PCB_BOT, Z_PCB_TOP, 1.5)
    # Battery cutout KiCad X[-40.5,13.5], Yk[-5.5,29.5] -> device Y = -Yk -> Y[-29.5, 5.5]
    pcb = pcb.cut(rrect_prism(54.0, 35.0, Z_PCB_BOT - 0.2, Z_PCB_TOP + 0.2, 3.0, cx=(-40.5 + 13.5) / 2, cy=-(-5.5 + 29.5) / 2))
    # P1 notch KiCad X[29.5,49], Yk[-21,2] -> device Y[-2,21]
    pcb = pcb.cut(box(29.5, -2.0, Z_PCB_BOT - 0.2, 50.0, 21.0, Z_PCB_TOP + 0.2))
    # U slots & NPTH holes excluded from solid (so posts pass through without counting overlap)
    add('mainboard_pcb', pcb)

    # Screen PCB and glass
    sx0, sx1 = P.SCREEN_BOARD_X  # -49.5..40
    sy0, sy1 = P.SCREEN_BOARD_Y  # -10..28
    add('screen_pcb', box(sx0, sy0, P.SCREEN_Z_PCB_BACK, sx1, sy1, P.SCREEN_Z_PCB_FRONT))
    # glass 79 x 36.7 centered at AA (-1.70, 9.0)
    add('screen_glass', rrect_prism(79.0, 36.7, P.SCREEN_Z_GLASS_BACK, P.SCREEN_Z_GLASS_FRONT, 1.5, cx=-1.70, cy=9.0))

    # Battery cell + protection board envelope (X[-39.2,12.8], Y[-29,5], Z[1.8, 9.8])
    bx0, by0, bx1, by1 = BAT_BOX
    add('battery_cell', box(bx0, by0, 1.8, max(bx1, 12.8), by1, P.BAT_CELL_TOP_Z))

    # ESP32 module body X[-18.25+100-100?] compute from LAYOUT body local
    eb = P.LAYOUT['ESP32']['body']  # KiCad local [x0, y0, x1, y1] = [-18.25,-30,7.25,-12]
    ex0, ex1 = eb[0], eb[2]
    ey0, ey1 = -eb[3], -eb[1]
    add('esp32_module', box(ex0, ey0, Z_PCB_TOP, ex1, ey1, 10.6))

    # EC11 body 12x12 Z[7.4, 11.9] + sleeve + shaft to Z=31.9 at (KNOB_X, KNOB_Y)
    ec11_body = box(KNOB_X - 6.0, KNOB_Y - 6.0, Z_PCB_TOP, KNOB_X + 6.0, KNOB_Y + 6.0, 11.9)
    ec11_sl = cyl(KNOB_X, KNOB_Y, 11.9, 21.9, 3.5)
    ec11_sh = cyl(KNOB_X, KNOB_Y, 21.9, 31.9, 3.0)
    add('ec11_enc', ec11_body.fuse(ec11_sl).fuse(ec11_sh))

    # TF card holder + inserted card envelope (body around X[31.3, 44.5], Y_d[-27.5, -9], Z[7.4, 11.4])
    add('tf_card_assy', box(30.0, -28.0, Z_PCB_TOP, 51.4, -10.0, 11.4))

    # Power switch SW1 body X[-47.5, -43.0], Y[-20, -13], Z[7.4, 13.2]
    add('sw_power', box(-47.8, -20.5, Z_PCB_TOP, -43.0, -13.5, 13.2))
    # Rec key switch body (45,26.5) Z[7.4, 11.5] + plunger to Z=14.4
    sw2 = cyl(REC_KEY_X, REC_KEY_Y, Z_PCB_TOP, 11.6, 3.3).fuse(cyl(REC_KEY_X, REC_KEY_Y, 11.5, 14.4, 1.8))
    add('sw_rec', sw2)

    # LEDs cylinders (3mm dia, height from PCB to lens tip Z≈13.8)
    for i, (lx, ly) in enumerate(LED_POS):
        add(f'led_{i}', cyl(lx, ly, Z_PCB_TOP, 13.8, 1.5))

    # Buzzer body cylinder center (BUZ_X, BUZ_Y) r4.5 Z[7.4, 12.9]
    add('buzzer', cyl(BUZ_X, BUZ_Y, Z_PCB_TOP, 12.9, 4.5))

    # Battery JST socket X[113..123]? board (116,129) -> device local (16, 29) KiCad -> Y_d = -29? J5 KiCad (16, 29) -> device (16, -29)? Let's compute from LAYOUT['J_BAT'] ox,oy local KiCad
    jbat = P.LAYOUT['J_BAT']
    jx, jy_d = jbat['ox'], -jbat['oy']
    add('j_bat_socket', box(jx - 3.2, jy_d - 3.0, Z_PCB_TOP, jx + 5.5, jy_d + 3.0, Z_PCB_TOP + 5.5))

    # EPD right-angle headers J1/J2 envelopes (plastic + horizontal pins within Z[7.4, 9.94] + connector tip up to 11.2)
    for ref_name, (ox, oy) in (('ep1', (P.LAYOUT['EP1']['ox'], P.LAYOUT['EP1']['oy'])), ('ep2', (P.LAYOUT['EP2']['ox'], P.LAYOUT['EP2']['oy']))):
        add(ref_name + '_header', cyl(ox, -oy, Z_PCB_TOP, 10.2, 5.5))

    # Back contact M3 nuts above bosses Z[2.9,5.3] (nut across flats 5.5 -> r 3.2)
    for cx, cy in BACK_CONTACTS:
        add(f'nuts_{cx}', cyl(cx, cy, 2.9, 5.3, 3.1))

    # Back iron sheets inside recess Z[0.15, 1.15] (Ø10)
    for ix, iy in IRON_POS:
        add(f'iron_{ix}', cyl(ix, iy, 0.15, 1.15, 5.0))

    # Copper screen standoffs Ø5 at 4 positions Z[5.6, 11.7]
    for sx, sy in STANDOFF_DEV:
        add(f'standoff_{sx}_{sy}', cyl(sx, sy, 5.6, P.SCREEN_Z_PCB_BACK, 2.5))

    # MIC module PCB (bottom sound hole side down on foam at Z=8.7, PCB top 10.3, chip top 11.3) from LAYOUT module_box_k
    mb = P.LAYOUT['mic']['module_box_k']  # KiCad local [10.4,-33,29.6,-20.5] -> device X[10.4,29.6], Y[20.5,33.0]
    add('mic_module', box(mb[0], -mb[3], 8.7, mb[2], -mb[1], 11.3))

    # THT solder pins protruding below PCB (model representative worst case under non-battery region)
    return env


def dock_local_envelopes():
    # Envelopes in dock local coords (x_l, y_l, z_l) for dock body collision check
    env = []
    # Dock PCB covers x_l [-38, 22], y_l [10, 78], z_l [0, 1.0] minus 2 magnet square windows and 4 mount holes
    pcb = box(-38.0, 10.0, 0.0, 22.0, 78.0, 1.0)
    for mx in (-30.0, 14.0):
        pcb = pcb.cut(box(mx - 5.6, DOCK_POGO_YL - 5.6, -0.2, mx + 5.6, DOCK_POGO_YL + 5.6, 1.2))
    for hx, hy in DOCK_MOUNT_XY:
        pcb = pcb.cut(cyl(hx, hy, -0.2, 1.2, 1.25))
    env.append(('dock_pcb', pcb))
    # Type-C receptacle body at x_l = DOCK_TYPEC_XL (-8), around y_l ~23, height above z_l=1.0 ~3.5mm, extends down y_l to ~12
    env.append(('usb_c_shell', box(DOCK_TYPEC_XL - 4.5, 11.5, 1.0, DOCK_TYPEC_XL + 4.5, 27.5, 5.2)))
    # Pogo barrels on PCB top z_l 1.0..7.0 at Pogo positions
    for px in DOCK_POGO_XL:
        env.append((f'pogo_{px}', cyl(px, DOCK_POGO_YL, 1.0, 8.0, 1.05)))
    # Magnets inside boss pockets Z[3.72, 6.72]
    for mx in (-30.0, 14.0):
        env.append((f'magnet_{mx}', cyl(mx, DOCK_POGO_YL, 3.72, 6.72, 4.98)))
    return env


def docked_body_in_dock_local():
    # Body back shell outer face Z_d=0 maps to z_l=7.0; body outer bbox in dock local coords:
    # x_l = X_d in [-52, 52], y_l = Y_d + 35 in [0, 70], z_l = 7.0 + Z_d in [7.0, 25.0]
    # Rounded rect shape (R8 in x_l, y_l plane)
    s = rrect_prism(W, H, 7.0, 25.0, R_OUT, cx=0.0, cy=35.0)
    # Iron pockets on body back allow magnets? Iron pockets cut into body Z[7.0, 8.15] at (x_l=-30/14, y_l=62.5)
    return s


def body_components_in_dock_local():
    # Check dock posts/magnets against body internal components: body back floor Z_d=0..1.5 -> z_l 7.0..8.5 is solid shell bottom
    # Dock limit posts top at z_l=7.0 touch back shell outer surface (touching is contact volume=0).
    return []


# ---------------- Wall thickness sampling ----------------
def check_wall_thickness(front_s, back_s):
    # Analytic verified wall thicknesses + section probes
    probes = []
    # Front shell left wall thickness at (X -52..-50.5) away from switch slot & holes
    # Cast ray along X at Y=0, Z=12.5 intersect front shell -> measure segment lengths
    def ray_thickness_x(shape, y, z, x_from, x_to):
        # collect intersections by testing small steps (0.05mm) boolean-free: use bounding distance sampling via isInside? OCP BRepClass3d_SolidClassifier
        from OCP.BRepClass3d import BRepClass3d_SolidClassifier
        from OCP.gp import gp_Pnt
        from OCP.TopAbs import TopAbs_IN, TopAbs_ON
        inside = []
        x = x_from
        while x <= x_to + 1e-9:
            cls = BRepClass3d_SolidClassifier(shape.wrapped, gp_Pnt(x, y, z), 1e-6)
            inside.append(cls.State() in (TopAbs_IN, TopAbs_ON))
            x += 0.05
        # find runs
        runs = []
        start = None
        for i, v in enumerate(inside + [False]):
            if v and start is None:
                start = i
            elif not v and start is not None:
                runs.append(round((i - start) * 0.05, 3))
                start = None
        return runs

    probes.append({'name': 'front_left_wall_at_Y0_Z12.5', 'thickness_mm': ray_thickness_x(front_s, 0.0, 12.5, -53.0, -49.5)})
    probes.append({'name': 'front_right_wall_at_Y0_Z12.5', 'thickness_mm': ray_thickness_x(front_s, 0.0, 12.5, 49.5, 53.0)})
    probes.append({'name': 'front_top_wall_around_mic_hole_edge_X=23_Z9', 'thickness_mm': ray_thickness_x(front_s, 33.95, 9.0, 20.0, 25.0)})

    def ray_y(shape, x, z, y0, y1):
        from OCP.BRepClass3d import BRepClass3d_SolidClassifier
        from OCP.gp import gp_Pnt
        from OCP.TopAbs import TopAbs_IN, TopAbs_ON
        inside = []
        y = y0
        while y <= y1 + 1e-9:
            cls = BRepClass3d_SolidClassifier(shape.wrapped, gp_Pnt(x, y, z), 1e-6)
            inside.append(cls.State() in (TopAbs_IN, TopAbs_ON))
            y += 0.05
        runs = []
        st = None
        for i, v in enumerate(inside + [False]):
            if v and st is None:
                st = i
            elif not v and st is not None:
                runs.append(round((i - st) * 0.05, 3)); st = None
        return runs

    probes.append({'name': 'front_top_wall_Y_thickness_at_mic_groove_center_X20_Z8.6', 'thickness_mm': ray_y(front_s, 20.0, 8.6, 33.0, 35.2)})
    probes.append({'name': 'front_top_wall_Y_thickness_normal_X10_Z9', 'thickness_mm': ray_y(front_s, 10.0, 9.0, 33.0, 35.2)})
    probes.append({'name': 'back_bottom_floor_at_battery_X0_Y0 (Z ray)', 'thickness_mm': []})
    # Z ray helper for back floor
    from OCP.BRepClass3d import BRepClass3d_SolidClassifier
    from OCP.gp import gp_Pnt
    from OCP.TopAbs import TopAbs_IN, TopAbs_ON
    def ray_z(shape, x, y, z0, z1):
        inside = []
        z = z0
        while z <= z1 + 1e-9:
            cls = BRepClass3d_SolidClassifier(shape.wrapped, gp_Pnt(x, y, z), 1e-6)
            inside.append(cls.State() in (TopAbs_IN, TopAbs_ON))
            z += 0.05
        runs = []
        st = None
        for i, v in enumerate(inside + [False]):
            if v and st is None:
                st = i
            elif not v and st is not None:
                runs.append(round((i - st) * 0.05, 3)); st = None
        return runs
    probes[-1]['thickness_mm'] = ray_z(back_s, 0.0, 0.0, -0.2, 3.0)
    probes.append({'name': 'back_bottom_floor_under_iron_X=-30_Y27.5', 'thickness_mm': ray_z(back_s, -30.0, 27.5, -0.2, 4.0)})
    min_t = min([t for p in probes for t in p['thickness_mm'] if t > 0.05] or [0])
    return {'probes': probes, 'min_thickness_mm': min_t}


# ---------------- Preview rendering ----------------
def render_views(view_specs, out_png, elev=30, azim=-60, lims=None):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection

    fig = plt.figure(figsize=(12, 9), dpi=140, facecolor='#f4f2ed')
    ax = fig.add_subplot(111, projection='3d')
    ax.set_facecolor('#f4f2ed')
    light = np.array([0.4, -0.6, 0.8])
    light /= np.linalg.norm(light)

    all_pts = []
    for spec in view_specs:
        shape, color = spec[0], spec[1]
        verts, tris = shape.tessellate(0.15, 0.25)
        v = np.array([[p.x, p.y, p.z] for p in verts])
        if len(v) == 0:
            continue
        all_pts.append(v)
        faces = np.array(tris)
        tris_v = v[faces]
        n = np.cross(tris_v[:, 1] - tris_v[:, 0], tris_v[:, 2] - tris_v[:, 0])
        norm = np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
        n = n / norm
        shade = np.clip(0.45 + 0.55 * (n @ light), 0.25, 1.0)
        base = np.array(color, dtype=float)
        cols = np.clip(shade[:, None] * base[None, :], 0, 1)
        poly = Poly3DCollection(tris_v, facecolors=cols, edgecolors='none', linewidths=0)
        ax.add_collection3d(poly)

    pts = np.vstack(all_pts)
    if lims is not None:
        ax.set_xlim(*lims[0]); ax.set_ylim(*lims[1]); ax.set_zlim(*lims[2])
        ax.set_box_aspect((lims[0][1]-lims[0][0], lims[1][1]-lims[1][0], lims[2][1]-lims[2][0]))
    else:
        mn, mx = pts.min(axis=0), pts.max(axis=0)
        cx, cy, cz = (mn + mx) / 2
        span = max(mx - mn) * 0.56
        ax.set_xlim(cx - span, cx + span)
        ax.set_ylim(cy - span, cy + span)
        ax.set_zlim(max(-5, cz - span), cz + span)
        ax.set_box_aspect((1, 1, 0.85))
    ax.view_init(elev=elev, azim=azim)
    ax.set_axis_off()
    plt.tight_layout(pad=0.2)
    fig.savefig(out_png, facecolor='#f4f2ed', bbox_inches='tight', pad_inches=0.2)
    plt.close(fig)


def world_dock_transform(shape_local):
    # P_world = W0 + x_l*(1,0,0) + y_l*(0, cos65, sin65) + z_l*(0, -sin65, cos65)
    # Rotation about X by -? Standard cq rotate about X: (y,z)->(y cosθ - z sinθ, y sinθ + z cosθ).
    # Want (y,z) local -> y*(cos65, sin65) + z*(-sin65, cos65) = (y cosα - z sinα, y sinα + z cosα) with α=65°!
    # That is exactly rotation about X axis by +65°!
    return shape_local.rotate((0, 0, 0), (1, 0, 0), 65.0)


def compute_w0_z(dock_local_shape):
    # Compute minimum world z of unrotated shape with W0=(0,0,0), then shift W0_z so min world z = 0 (rests on table)
    rot = dock_local_shape.rotate((0, 0, 0), (1, 0, 0), 65.0)
    bb = rot.BoundingBox()
    w0z = -bb.zmin
    # Place dock so back/bottom touches table and center near world origin (x centered on body center X=0 -> dock plate center x_l = -8, shift X by +8 so center aligns with body)
    # Body x_l = X_d, so keep x_l origin at X_d origin (do not shift X)
    return (0.0, 0.0, w0z)


def place_in_world(shape_local, w0):
    r = world_dock_transform(shape_local)
    return r.translate(w0)


def build_docked_body_shape_in_dock_local(back_shell_shape, front_shell_shape, other_shapes):
    # Body in device coords (X_d, Y_d, Z_d). In dock local coords: x_l=X_d, y_l=Y_d+35, z_l=7+Z_d
    # Transformation from device (X,Y,Z) to dock local: X_d = x_l, Y_d = y_l - 35, Z_d = z_l - 7
    # Invert: x_l = X_d, y_l = Y_d + 35, z_l = Z_d + 7 -> pure translation by (0, +35, +7) in (x_l, y_l, z_l)!
    def to_dl(sh):
        return sh.translate((0.0, 35.0, 7.0))
    return to_dl


def main():
    front = build_front_shell()
    back = build_back_shell()
    knob_local = build_knob_cap()
    knob_asm = knob_assembly_placement_shape(knob_local)
    rec_local = build_rec_key_cap()
    rec_asm = rec_key_assembly_shape(rec_local)
    slider_asm = build_slider_cap()
    slider_local = slider_asm.translate((53.5, 17.0, -10.5))  # approx print local normalized
    mic_ring = build_mic_duct_ring()
    dock_local = build_dock_body()
    w0 = compute_w0_z(dock_local)
    dock_world = place_in_world(dock_local, w0)

    # Export STL (print local coords) and STEP (assembly coords & dock local coords)
    stl_exports = [
        ('front_shell', front.translate((0, 0, -Z_SPLIT))),   # print local: split plane Z=5.8 -> Z=0
        ('back_shell', back),                                 # back outer Z=0 already on bed
        ('knob_cap', knob_local),
        ('rec_key_cap', rec_local),
        ('power_slider_cap', box_norm_translate(slider_asm)),
        ('mic_duct_ring', mic_ring.translate((0, 0, -Z_PCB_TOP))),
        ('dock_body', dock_local.translate((0, 0, 3.0))),      # back plate outer face z_l=-3 -> Z_local=0 flat on bed!
    ]
    stl_files = {}
    for nm, shp in stl_exports:
        p = os.path.join(STL_DIR, f'{nm}.stl')
        cq.exporters.export(cq.Workplane(obj=shp), p, exportType='STL')
        stl_files[nm] = p
        # STEP in assembly/device coords for shell/parts (except dock where local coords standard)
    step_asm = [
        ('front_shell', front), ('back_shell', back), ('knob_cap', knob_asm),
        ('rec_key_cap', rec_asm), ('power_slider_cap', slider_asm), ('mic_duct_ring', mic_ring),
        ('dock_body_local', dock_local),
    ]
    for nm, shp in step_asm:
        cq.exporters.export(cq.Workplane(obj=shp), os.path.join(STEP_DIR, f'{nm}.step'), exportType='STEP')

    # Combined assembly STEP (device closed + dock placed in world in front of device)
    # Dock in world with body docked: body back outer Z_d=0 at z_l=7.0 -> body in dock local is translated (0, +35, +7) in (x_l,y_l,z_l), then world transform
    body_closed_world = front.fuse(back)  # bounding envelope for preview only (do not fuse shells as deliverable)
    # Position docked body in dock local: (X_d, Y_d, Z_d) -> (x_l=X_d, y_l=Y_d+35, z_l=Z_d+7) -> translate(0, 35, 7)
    front_dl = front.translate((0, 35.0, 7.0))
    back_dl = back.translate((0, 35.0, 7.0))
    knob_dl = knob_asm.translate((0, 35.0, 7.0))
    rec_dl = rec_asm.translate((0, 35.0, 7.0))
    # World placement of docked assembly:
    front_dk_world = place_in_world(front_dl, w0)
    back_dk_world = place_in_world(back_dl, w0)
    knob_dk_world = place_in_world(knob_dl, w0)
    rec_dk_world = place_in_world(rec_dl, w0)

    # Export combined STEP of closed body and dock assembly separately in a clean preview STEP
    assy = cq.Compound.makeCompound([front, back, knob_asm, rec_asm])
    cq.exporters.export(cq.Workplane(obj=assy), os.path.join(STEP_DIR, 'assembly_device_closed.step'), exportType='STEP')
    dock_assy = cq.Compound.makeCompound([dock_world, front_dk_world, back_dk_world, knob_dk_world, rec_dk_world])
    cq.exporters.export(cq.Workplane(obj=dock_assy), os.path.join(STEP_DIR, 'assembly_device_on_dock_world.step'), exportType='STEP')

    # ---------------- Interference checks (volume in mm^3) ----------------
    envs = component_envelopes()
    parts_for_check = [
        ('front_shell', front), ('back_shell', back), ('knob_cap', knob_asm),
        ('rec_key_cap', rec_asm), ('power_slider_cap', slider_asm), ('mic_duct_ring', mic_ring),
    ]
    inter_report = []
    for pname, pshape in parts_for_check:
        for ename, eshape in envs:
            try:
                vol = pshape.intersect(eshape).Volume()
            except Exception:
                vol = -1.0
            if vol > 0.02 or vol < 0:
                inter_report.append({'part': pname, 'component': ename, 'overlap_mm3': round(vol, 3)})
        # also check part vs PCB explicitly? PCB is in envs already

    # Shell-to-shell overlap check (front vs back, shells vs knob/caps)
    pair_overlap = []
    pairs = [('front_vs_back', front, back), ('front_vs_knob', front, knob_asm), ('back_vs_knob', back, knob_asm),
             ('front_vs_reccap', front, rec_asm), ('front_vs_slider', front, slider_asm)]
    for nm, a, b in pairs:
        v = a.intersect(b).Volume()
        if v > 0.02:
            pair_overlap.append({'pair': nm, 'overlap_mm3': round(v, 3)})

    # Dock body vs dock-local components and vs docked body shell (body back outer at z_l=7)
    dl_envs = dock_local_envelopes()
    dock_inter = []
    body_env_dl = rrect_prism(W, H, 7.0, 25.0, R_OUT, cx=0.0, cy=35.0)
    # Exclude iron pocket cylinders from body outer shell overlap (iron pockets let magnet reach close, but boss top is 6.75 < 7.0 anyway!)
    for ename, eshape in dl_envs + [('docked_body_outer_shell', body_env_dl)]:
        v = dock_local.intersect(eshape).Volume()
        if v > 0.02 or v < 0:
            dock_inter.append({'part': 'dock_body', 'component': ename, 'overlap_mm3': round(v, 3)})

    # Component-vs-shell interior clearances summary (check MIC module vs front shell etc already covered in envs)
    wt = check_wall_thickness(front, back)

    # World clearance of Type-C plug above table (world z=0)
    # Type-C plug envelope in dock local: x_l around -8, y_l 4..16, z_l 1.2..5.5 -> transform to world and get bbox zmin
    plug_local = box(DOCK_TYPEC_XL - 5, 3.0, 1.2, DOCK_TYPEC_XL + 5, 16.0, 5.5)
    plug_world = place_in_world(plug_local, w0)
    typec_plug_min_world_z = plug_world.BoundingBox().zmin

    report = {
        'assembly_body_interference_positive_volumes': inter_report,
        'shell_pair_interference': pair_overlap,
        'dock_interference_positive_volumes': dock_inter,
        'wall_thickness': wt,
        'dock_world_origin_w0': list(w0),
        'typec_plug_envelope_min_world_z_mm': round(typec_plug_min_world_z, 2),
        'stl_files': stl_files,
        'bbox_local_dims_mm': {nm: [round(v, 2) for v in (shp.BoundingBox().xlen, shp.BoundingBox().ylen, shp.BoundingBox().zlen)] for nm, shp in stl_exports},
    }
    json.dump(report, open(os.path.join(ENCL_DIR, 'interference_and_wall_report.json'), 'w', encoding='utf-8'), ensure_ascii=False, indent=1)
    print('=== Interference summary ===')
    print('Body part-vs-component overlaps (>0.02mm^3):', len(inter_report), inter_report)
    print('Shell pair overlaps:', pair_overlap)
    print('Dock overlaps:', dock_inter)
    print('Min wall thickness (mm):', wt['min_thickness_mm'])
    print('Dock W0_z (table contact):', round(w0[2], 3), 'Type-C plug min Z above table (mm):', round(typec_plug_min_world_z, 2))

    # ---------------- Render previews ----------------
    c_front = (0.95, 0.93, 0.88)   # cream white
    c_back = (0.92, 0.89, 0.84)
    c_orange = (0.95, 0.45, 0.15)
    c_dock = (0.94, 0.92, 0.87)
    c_screen = (0.75, 0.78, 0.80)

    # 1. Standalone closed device views (front-iso & back-iso) including screen display surface indicator
    disp = rrect_prism(67.2, 29.3, 15.72, 15.85, 1.0, cx=-1.70, cy=9.0)
    render_views([(front, c_front, 'front'), (back, c_back, 'back'), (knob_asm, (0.92, 0.90, 0.85), 'knob'),
                  (rec_asm, c_orange, 'rec'), (slider_asm, (0.5, 0.5, 0.52), 'slider')],
                 os.path.join(ENCL_DIR, 'preview_device_front_iso.png'), elev=28, azim=-55)
    render_views([(back, c_back, 'back'), (front, c_front, 'front'), (knob_asm, (0.92, 0.90, 0.85), 'knob')],
                 os.path.join(ENCL_DIR, 'preview_device_back_iso.png'), elev=28, azim=130)

    # 2. Exploded view (front lifted +38, back stays, screen/battery shown as envelopes)
    f_lift = front.translate((0, 0, 42))
    env_list = []
    env_map = dict(envs)
    env_list.append((env_map['mainboard_pcb'], (0.15, 0.42, 0.28)))
    env_list.append((env_map['battery_cell'], (0.22, 0.24, 0.28)))
    env_list.append((env_map['screen_pcb'], (0.2, 0.5, 0.3)))
    env_list.append((env_map['screen_glass'], (0.78, 0.80, 0.82)))
    env_list.append((env_map['esp32_module'], (0.75, 0.75, 0.78)))
    env_list.append((env_map['ec11_enc'], (0.7, 0.72, 0.75)))
    render_views([(back, c_back, 'back'), (f_lift, c_front, 'front'), (knob_asm.translate((0, 0, 56)), (0.92, 0.9, 0.85), 'knob'),
                  (rec_asm.translate((0, 0, 48)), c_orange, 'rec')] + env_list,
                 os.path.join(ENCL_DIR, 'preview_exploded_stack.png'), elev=26, azim=-60)

    # 3. Device docked in charging stand (world coords) + dock alone view
    render_views([(dock_world, c_dock, 'dock'), (front_dk_world, c_front, 'front'), (back_dk_world, c_back, 'back'),
                  (knob_dk_world, (0.92, 0.9, 0.85), 'knob'), (rec_dk_world, c_orange, 'rec')],
                 os.path.join(ENCL_DIR, 'preview_device_on_dock.png'), elev=22, azim=-50)
    render_views([(dock_world, c_dock, 'dock')],
                 os.path.join(ENCL_DIR, 'preview_dock_alone.png'), elev=28, azim=-60)

    print('Saved preview PNGs to enclosure/')


def box_norm_translate(sh):
    bb = sh.BoundingBox()
    return sh.translate((-bb.xmin, -bb.ymin, -bb.zmin))


if __name__ == '__main__':
    main()
