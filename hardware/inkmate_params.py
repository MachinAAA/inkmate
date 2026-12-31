"""InkMate single source of truth for frozen electrical & mechanical parameters.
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
LED_HOLES_DEV = {'LED_REC': (33.27, 30.0), 'LED_CHG': (-45.5, -23.33), 'LED_FULL': (-45.5, -28.23)}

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
LAYOUT = {'mic': {'xc_dev': 20.0, 'module_box_k': [10.4, -33.0, 29.6, -20.5], 'duct_box_k': [14.000000000000002, -32.3, 26.0, -22.5]}, 'EC11': {'ox': 22.0, 'oy': 9.0, 'deg': 180, 'shaft_dev': [22.0, -16.5], 'pads': [['1', 24.5, 9.0], ['2', 22.0, 9.0], ['3', 19.5, 9.0], ['4', 24.5, 23.5], ['5', 19.5, 23.5]], 'slots_k': [(27.5, 16.5, 2.2, 3.0), (16.5, 16.5, 2.2, 3.0)], 'body_k': [16.0, 10.5, 28.0, 22.5], 'shaft_k': [22.0, 16.5]}, 'J_BAT': {'ox': 16.0, 'oy': 29.0, 'deg': 90, 'pads': [['1', 16.0, 29.0], ['2', 16.0, 27.0]]}, 'ESP32': {'ox': -5.5, 'oy': -21.0, 'deg': 90, 'ko': [-33.25, -41.0, -12.25, -1.0], 'body': [-18.25, -30.0, 7.25, -12.0], 'pads': [['1', -10.76, -12.25], ['2', -9.49, -12.25], ['3', -8.22, -12.25], ['4', -6.95, -12.25], ['5', -5.68, -12.25], ['6', -4.41, -12.25], ['7', -3.14, -12.25], ['8', -1.87, -12.25], ['9', -0.6, -12.25], ['10', 0.67, -12.25], ['11', 1.94, -12.25], ['12', 3.21, -12.25], ['13', 4.48, -12.25], ['14', 5.75, -12.25], ['15', 7.0, -14.015], ['16', 7.0, -15.285], ['17', 7.0, -16.555], ['18', 7.0, -17.825], ['19', 7.0, -19.095], ['20', 7.0, -20.365], ['21', 7.0, -21.635], ['22', 7.0, -22.905], ['23', 7.0, -24.175], ['24', 7.0, -25.445], ['25', 7.0, -26.715], ['26', 7.0, -27.985], ['27', 5.75, -29.75], ['28', 4.48, -29.75], ['29', 3.21, -29.75], ['30', 1.94, -29.75], ['31', 0.67, -29.75], ['32', -0.6, -29.75], ['33', -1.87, -29.75], ['34', -3.14, -29.75], ['35', -4.41, -29.75], ['36', -5.68, -29.75], ['37', -6.95, -29.75], ['38', -8.22, -29.75], ['39', -9.49, -29.75], ['40', -10.76, -29.75]]}, 'EP1': {'ox': 26.5, 'oy': -3.5, 'deg': 270, 'pads': [['1', 26.5, -3.5], ['2', 23.96, -3.5], ['3', 21.42, -3.5], ['4', 18.88, -3.5]]}, 'EP2': {'ox': 18.5, 'oy': -14.0, 'deg': 0, 'pads': [['1', 18.5, -14.0], ['2', 18.5, -11.46], ['3', 18.5, -8.92], ['4', 18.5, -6.38]]}, 'J_MIC': {'ox': 21.5, 'oy': -10.5, 'deg': 180, 'pads': [['1', 21.5, -10.5], ['2', 21.5, -13.04], ['3', 21.5, -15.58], ['4', 21.5, -18.12], ['5', 21.5, -20.66], ['6', 21.5, -23.2], ['7', 21.5, -25.74]]}, 'J_BOOT': {'ox': 41.0, 'oy': 29.0, 'deg': 270, 'pads': [['1', 41.0, 29.0], ['2', 38.46, 29.0], ['3', 35.92, 29.0]]}, 'ep1_ch': [[17.78, 0.5, 27.6, 9.3]], 'ep2_ch': [[22.5, -15.1, 31.3, -5.28]], 'jb_ch': [[21.8, 25.2, 31.0, 30.8]], 'mount_holes_m2': [[-36.0, -9.0], [12.0, -15.0], [46.0, 29.0], [-39.0, -29.0]], 'wire_pad_nets': [['5V_DOCK', [-33.5, -26.0]], ['USB_DP_RAW', [-33.5, -21.5]], ['USB_DM_RAW', [-33.5, -16.5]], ['GND', [-32.5, -11.0]]], 'test_pad_nets': [['TP_IO16', [-0.5, -9.5]], ['TP_IO42', [9.5, -30.0]]], 'TF': {'ox': 31.3, 'oy': 15.81, 'deg': 90, 'fixed': True, 'pads': [('1', 31.3, 15.81), ('2', 31.3, 16.91), ('3', 31.3, 18.01), ('4', 31.3, 19.11), ('5', 31.3, 20.21), ('6', 31.3, 21.31), ('7', 31.3, 22.41), ('8', 31.3, 23.51), ('Cd', 31.3, 24.61), ('9', 32.31, 27.09), ('10', 32.31, 11.2)]}, 'SW_PWR': {'ox': -45.8, 'oy': 17.0, 'deg': -90, 'fixed': True, 'pads': [('1', -45.8, 14.5), ('2', -45.8, 17.0), ('3', -45.8, 19.5)]}, 'SW_REC': {'ox': 42.75, 'oy': -23.25, 'deg': 90, 'fixed': True, 'pads': [('1', 42.75, -23.25), ('1', 42.75, -29.75), ('2', 47.25, -23.25), ('2', 47.25, -29.75)]}, 'LED_REC': {'ox': 32.0, 'oy': -30.0, 'deg': 0, 'fixed': True, 'pads': [('1', 32.0, -30.0), ('2', 34.54, -30.0)]}, 'LED_CHG': {'ox': -45.5, 'oy': 24.6, 'deg': 90, 'fixed': True, 'pads': [('1', -45.5, 24.6), ('2', -45.5, 22.06)]}, 'LED_FULL': {'ox': -45.5, 'oy': 29.5, 'deg': 90, 'fixed': True, 'pads': [('1', -45.5, 29.5), ('2', -45.5, 26.96)]}, 'BUZ': {'ox': 45.3, 'oy': 6.2, 'deg': 90, 'fixed': True, 'pads': [('1', 45.3, 8.7), ('2', 45.3, 3.7)]}, 'KO_RF_LOCAL': [-22.25, -30.5, -12.25, -11.5]}
KNOB_SHAFT_DEV = tuple(LAYOUT["EC11"]["shaft_dev"])
BUZ_SOUND_HOLE_DEV = (LAYOUT["BUZ"]["ox"], round(-LAYOUT["BUZ"]["oy"], 3))
KO_RF_LOCAL = LAYOUT["KO_RF_LOCAL"]
