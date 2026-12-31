import json, math, os

ROOT = r'D:/prowork/2026-12-29-20-39-26'
sol = json.load(open(ROOT + '/scripts/tht_solution.json', encoding='utf-8'))
import sys
sys.path.insert(0, os.path.join(ROOT, 'scripts'))
import solve_clean as sc_mod
for fk, f in sc_mod.FIXED.items():
    if fk not in sol:
        sol[fk] = {'ox': f['ox'], 'oy': f['oy'], 'deg': f['deg'], 'fixed': True,
                   'pads': [(p[0], p[1], p[2]) for p in f['pads']]}

def rot(x, y, deg):
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    return (x*c + y*s, -x*s + y*c)

# compute EC11 slots KiCad & body
ec = sol['EC11']
slots = []
for sx, sy in [(-5.5, -7.5), (5.5, -7.5)]:
    dx, dy = rot(sx, sy, ec['deg'])
    w, h = (2.2, 3.0) if ec['deg'] % 180 == 0 else (3.0, 2.2)
    slots.append((round(ec['ox'] + dx, 4), round(ec['oy'] + dy, 4), w, h))
pts = [rot(x, y, ec['deg']) for x, y in [(-6.0,-13.5),(6.0,-13.5),(6.0,-1.5),(-6.0,-1.5)]]
ec_body_k = [round(ec['ox'] + min(p[0] for p in pts), 4), round(ec['oy'] + min(p[1] for p in pts), 4),
             round(ec['ox'] + max(p[0] for p in pts), 4), round(ec['oy'] + max(p[1] for p in pts), 4)]
sol['EC11']['slots_k'] = slots
sol['EC11']['body_k'] = ec_body_k
sol['EC11']['shaft_k'] = [round(ec['shaft_dev'][0], 4), round(-ec['shaft_dev'][1], 4)]

# Override BUZ oy=6.2 so pad-to-P1-notch bottom copper clearance >=0.8mm
_bx = sol['BUZ']['ox']
sol['BUZ']['oy'] = 6.2
sol['BUZ']['deg'] = 90
sol['BUZ']['pads'] = [('1', _bx, 8.7), ('2', _bx, 3.7)]

# Override LED_CHG / LED_FULL origins for >=0.55mm pad-to-pad clearance
for _k, _oy in [('LED_CHG', 24.60), ('LED_FULL', 29.50)]:
    _ox = sol[_k]['ox']
    sol[_k]['oy'] = _oy
    # LED_D3.0mm local pad1 (0,0), pad2 (2.54,0) at deg=+90 -> pad1 (ox,oy), pad2 (ox,oy-2.54)
    sol[_k]['pads'] = [('1', _ox, _oy), ('2', _ox, round(_oy - 2.54, 4))]

params = '''"""InkMate single source of truth for frozen electrical & mechanical parameters.
KiCad local coords (unless stated): X_k = X_d, Y_k = -Y_d, board center (0,0).
When written to .kicad_pcb, offset by KICAD_OFFSET = (+100, +100).
"""
import os

ROOT = r"D:/prowork/2026-12-29-20-39-26"
KICAD_DIR = os.path.join(ROOT, ".tools/kicad")
KICAD_BIN = os.path.join(KICAD_DIR, "bin")
KICAD_PYTHON = os.path.join(KICAD_BIN, "python.exe")
KICAD_CLI = os.path.join(KICAD_BIN, "kicad-cli.exe")
KICAD_SHARE = os.path.join(KICAD_DIR, "share/kicad")
SYM_DIR = os.path.join(KICAD_SHARE, "symbols")
FP_DIR = os.path.join(KICAD_SHARE, "footprints")
PIO_DIR = os.path.join(ROOT, ".tools/pio")
VENV_PY = os.path.join(ROOT, ".venv/Scripts/python.exe")

KICAD_OFFSET = (100.0, 100.0)
LIB_DIR = os.path.join(ROOT, "hardware/lib")
PRETTY_DIR = os.path.join(LIB_DIR, "InkMate.pretty")
SYM_LIB = os.path.join(LIB_DIR, "InkMate.kicad_sym")

# Enclosure & mainboard stack (device coords X_d, Y_d, Z_d; Z=0 back outer, Z=18 front outer)
SHELL_W, SHELL_H, SHELL_D = 104.0, 70.0, 18.0
SHELL_R = 8.0
WALL_T = 1.5
Z_SPLIT = 5.8
Z_FRONT_INNER = 16.5
Z_REAR_INNER = 1.5
PCB_W, PCB_H, PCB_T = 98.0, 64.0, 1.6
PCB_X0, PCB_X1, PCB_Y0, PCB_Y1 = -49.0, 49.0, -32.0, 32.0  # KiCad local X, Y
Z_PCB_BOT, Z_PCB_TOP = 5.8, 7.4

# Battery cutout in KiCad local (R3 rounded rectangle)
BAT_CUT_K = (-40.5, -5.5, 13.5, 29.5)
BAT_CUT_R = 3.0
# P1 right-edge open notch in KiCad local (inner corners R2, open to X=49)
P1_NOTCH_K = (29.5, -21.0, 2.0)  # (x_inner, y_top, y_bottom); open right to X=49
P1_NOTCH_R = 2.0
# Left U slots (open to X=-49, round-end center (ux, uy), radius r)
U_SLOTS_K = [(-47.1, -25.55, 3.4), (-47.1, 7.55, 3.4)]
# Right standoff Ø6 NPTH holes (KiCad)
STANDOFF_NPTH_K = [(37.6, -25.55, 6.0), (37.6, 7.55, 6.0)]

# Screen placement (device coords)
SCREEN_BOARD_X = (-49.5, 40.0)
SCREEN_BOARD_Y = (-10.0, 28.0)
SCREEN_AA_CENTER_DEV = (-1.70, 9.0)
SCREEN_WINDOW_DEV = (-35.30, -5.65, 31.90, 23.65)  # x0,y0,x1,y1 (67.2 x 29.3)
SCREEN_Z_GLASS_FRONT = 15.7
SCREEN_Z_GLASS_BACK = 14.65
SCREEN_Z_PCB_FRONT = 13.3
SCREEN_Z_PCB_BACK = 11.7
# Standoff positions in device coords: (-47.10,+25.55), (-47.10,-7.55), (+37.60,+25.55), (+37.60,-7.55)

# Battery cell envelope in device coords (below PCB, protruding through BAT cutout)
BAT_CELL_DEV = (-39.2, -29.0, 10.8, 5.0)  # x0,y0,x1,y1
BAT_CELL_TOP_Z = 9.8

# LEDs on front face (device coords X_d, Y_d, hole diameter 3.2)
LED_HOLES_DEV = LED_HOLES_PLACEHOLDER

# Power switch slider on left wall: center Y_d=-17.0, Z center=12.4, slot width along Y=7.6, height along Z=4.6
SW_POWER_SLOT_DEV = (-20.8, -13.2, 10.1, 14.7)  # Y_d min, Y_d max, Z min, Z max

# Recording key: body center (X_d=45.0, Y_d=+26.5), plunger top Z=14.4
SW_REC_CENTER_DEV = (45.0, 26.5)
SW_REC_HOLE_D = 5.8

# TF card slot on right wall (X_d=52): center Y_d=-19.0, Z center=9.0, width 12.0 (Y), height 4.4 (Z)
TF_SLOT_DEV = (-25.0, -13.0, 6.8, 11.2)

# Back contacts (4x M3 countersunk brass screws): device Y_d=+27.5, X_d=-20,-12,-4,+4 order 5V,GND,D+,D-
BACK_CONTACTS_DEV = [(-20.0, 27.5), (-12.0, 27.5), (-4.0, 27.5), (4.0, 27.5)]
BACK_CONTACT_NETS = ["5V_DOCK", "GND", "USB_DP_RAW", "USB_DM_RAW"]
BACK_IRON_XD = [-30.0, 14.0]
BACK_IRON_YD = 27.5

# Buzzer sound hole on front face (device X_d, Y_d): body circle center from fixed placement


# Knob shaft on front face (device X_d, Y_d) assigned after LAYOUT

# ESP32-S3 GPIO frozen map
GPIO = {
    "EPD_MOSI": 11, "EPD_SCK": 12, "EPD_CS": 10, "EPD_DC": 9, "EPD_RST": 8, "EPD_BUSY": 7,
    "SD_CLK": 13, "SD_CMD": 14, "SD_D0": 15, "SD_CD": 21,
    "MIC_SCK": 4, "MIC_WS": 5, "MIC_SD": 6,
    "ENC_A": 17, "ENC_B": 18, "ENC_SW": 2,
    "REC_KEY": 47, "LED_REC": 48, "BUZ": 38,
    "CHRG_SNS": 39, "STDBY_SNS": 40, "USB_DET": 41, "VBAT_ADC": 1,
    "TP_IO16": 16, "TP_IO42": 42,
}

# Frozen big placements in KiCad local coords
LAYOUT = LAYOUT_PLACEHOLDER
'''
# Realistic RF antenna copper keepout in board-local KiCad coords (X_k, Y_k).
sol['KO_RF_LOCAL'] = [-22.25, -30.5, -12.25, -11.5]
# Move test pads away from TP4056 pin escape corridors into verified open spots (KiCad local X_k, Y_k)
sol['test_pad_nets'] = [['TP_IO16', [-45.5, 2.0]], ['TP_IO42', [-24.3, -29.5]]]
_lo_p = os.path.join(ROOT, 'scripts/logical_overrides.json')
if os.path.exists(_lo_p):
    sol.update(json.load(open(_lo_p, encoding='utf-8')))
params = params.replace('LAYOUT = LAYOUT_PLACEHOLDER', 'LAYOUT = ' + repr(sol))
params = params.rstrip() + (
    '\nKNOB_SHAFT_DEV = tuple(LAYOUT["EC11"]["shaft_dev"])'
    '\nBUZ_SOUND_HOLE_DEV = (LAYOUT["BUZ"]["ox"], round(-LAYOUT["BUZ"]["oy"], 3))'
    '\nKO_RF_LOCAL = LAYOUT["KO_RF_LOCAL"]\n'
)


led_holes_repr = repr({
    'LED_REC': (round(sol['LED_REC']['ox'] + 1.27, 3), round(-(sol['LED_REC']['oy']), 3)),
    'LED_CHG': (round(sol['LED_CHG']['ox'], 3), round(-(sol['LED_CHG']['oy'] - 1.27), 3)),
    'LED_FULL': (round(sol['LED_FULL']['ox'], 3), round(-(sol['LED_FULL']['oy'] - 1.27), 3)),
})
params = params.replace('LED_HOLES_PLACEHOLDER', led_holes_repr)
out_path = os.path.join(ROOT, 'hardware/inkmate_params.py')
open(out_path, 'w', encoding='utf-8').write(params)
print('Wrote', out_path, 'bytes', len(params))
