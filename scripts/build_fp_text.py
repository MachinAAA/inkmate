"""Pure-Python builder for InkMate.pretty (.kicad_mod text files)."""
import os, sys, json
sys.path.insert(0, r'D:/prowork/2026-12-29-20-39-26/scripts')
from kisexp import parse_sexp, sexp_dumps, children, Quoted, Bare

ROOT = r'D:/prowork/2026-12-29-20-39-26'
FP_DIR = os.path.join(ROOT, '.tools/kicad/share/kicad/footprints')
PRETTY = os.path.join(ROOT, 'hardware/lib/InkMate.pretty')
os.makedirs(PRETTY, exist_ok=True)
for _f in os.listdir(PRETTY):
    if _f.endswith('.kicad_mod'): os.remove(os.path.join(PRETTY, _f))

OFFICIAL_FPS = [
    'Resistor_SMD:R_0805_2012Metric_Pad1.20x1.40mm_HandSolder',
    'Capacitor_SMD:C_0805_2012Metric_Pad1.18x1.45mm_HandSolder',
    'LED_THT:LED_D3.0mm',
    'Diode_SMD:D_SMA_Handsoldering',
    'Diode_SMD:D_SOD-123',
    'Package_TO_SOT_SMD:SOT-23_Handsoldering',
    'Package_TO_SOT_SMD:SOT-23-5_HandSoldering',
    'Package_TO_SOT_SMD:SOT-23-6_Handsoldering',
    'Package_SO:SOIC-16_3.9x9.9mm_P1.27mm',
    'Package_SO:SOIC-8-1EP_3.9x4.9mm_P1.27mm_EP2.41x3.3mm',
    'RF_Module:ESP32-S3-WROOM-1',
    'Button_Switch_THT:SW_PUSH_6mm',
    'Connector_USB:USB_C_Receptacle_HRO_TYPE-C-31-M-12',
    'Connector_JST:JST_PH_S2B-PH-K_1x02_P2.00mm_Horizontal',
    'Connector_PinHeader_2.54mm:PinHeader_1x04_P2.54mm_Horizontal',
    'Connector_PinHeader_2.54mm:PinHeader_1x03_P2.54mm_Vertical',
]


def layer_of(n):
    for c in n:
        if isinstance(c, list) and c and c[0] == 'layer':
            return c[1]
    return None


for lid in OFFICIAL_FPS:
    lib, name = lid.split(':', 1)
    src = os.path.join(FP_DIR, lib + '.pretty', name + '.kicad_mod')
    t = parse_sexp(open(src, encoding='utf-8').read())
    t[1] = name  # footprint name
    new_children = []
    for c in t[1:]:
        if isinstance(c, list) and c:
            if c[0] == 'pad':
                pnum = str(c[1])
                if name == 'ESP32-S3-WROOM-1':
                    # drop '' subpads and '41' non-SMD small thermal vias (keep SMD '41' EP)
                    is_smd = (len(c) > 2 and c[2] == 'smd')
                    if pnum == '' or (pnum == '41' and not is_smd):
                        continue
                if name.startswith('SOIC-8-1EP') and pnum == '':
                    continue
            if c[0] in ('fp_line', 'fp_rect', 'fp_circle', 'fp_arc', 'fp_poly') and layer_of(c) == 'F.CrtYd':
                if name == 'ESP32-S3-WROOM-1':
                    continue
            new_children.append(c)
    t = [t[0], t[1]] + new_children
    if name == 'ESP32-S3-WROOM-1':
        # add tight F.CrtYd
        t.insert(-1, ['fp_rect', ['start', '-9.5', '-13.25'], ['end', '9.5', '13.25'],
                      ['stroke', ['width', '0.05'], ['type', Bare('solid')]], ['fill', Bare('no')], ['layer', 'F.CrtYd']])
    out_path = os.path.join(PRETTY, name + '.kicad_mod')
    open(out_path, 'w', encoding='utf-8').write(sexp_dumps(t) + '\n')
    print('Copied+cleaned', name)


def mk_fp(name, attr='smd', ref_y=-6.0, val_y=6.0):
    return ['footprint', name, ['version', '20241229'], ['generator', 'inkmate'], ['generator_version', Quoted('9.0')],
            ['layer', 'F.Cu'], ['descr', name], ['attr', Bare('smd' if attr == 'smd' else 'through_hole')],
            ['property', 'Reference', 'REF**', ['at', '0', ref_y, '0'], ['layer', 'F.SilkS'],
             ['effects', ['font', ['size', '1', '1'], ['thickness', '0.15']]]],
            ['property', 'Value', name, ['at', '0', val_y, '0'], ['layer', 'F.Fab'],
             ['effects', ['font', ['size', '1', '1'], ['thickness', '0.15']]]],
            ]


def fpline(x0, y0, x1, y1, layer='F.SilkS', w=0.12):
    return ['fp_line', ['start', round(x0, 4), round(y0, 4)], ['end', round(x1, 4), round(y1, 4)],
            ['stroke', ['width', w], ['type', Bare('solid')]], ['layer', layer]]


def fprect(x0, y0, x1, y1, layer='F.Fab', w=0.1):
    return ['fp_rect', ['start', round(x0, 4), round(y0, 4)], ['end', round(x1, 4), round(y1, 4)],
            ['stroke', ['width', w], ['type', Bare('solid')]], ['fill', Bare('no')], ['layer', layer]]


def pad_t(num, shape, x, y, w, h, drill=None, oval=False):
    if drill is None:
        return ['pad', Quoted(str(num)) if str(num) else '', Bare('smd'), Bare(shape), ['at', round(x, 4), round(y, 4)],
                ['size', round(w, 4), round(h, 4)], ['layers', 'F.Cu', 'F.Paste', 'F.Mask']]
    if num == '':
        return ['pad', '', Bare('np_thru_hole'), Bare(shape), ['at', round(x, 4), round(y, 4)],
                ['size', round(w, 4), round(h, 4)],
                (['drill', Bare('oval'), round(drill[0], 4), round(drill[1], 4)] if oval else ['drill', round(drill, 4)]),
                ['layers', '*.Cu', '*.Mask']]
    return ['pad', Quoted(str(num)), Bare('thru_hole'), Bare(shape), ['at', round(x, 4), round(y, 4)],
            ['size', round(w, 4), round(h, 4)],
            (['drill', Bare('oval'), round(drill[0], 4), round(drill[1], 4)] if oval else ['drill', round(drill, 4)]),
            ['layers', '*.Cu', '*.Mask'], ['remove_unused_layers', Bare('no')]]


def save_fp(t):
    t.append(['embedded_fonts', Bare('no')])
    p = os.path.join(PRETTY, t[1] + '.kicad_mod')
    open(p, 'w', encoding='utf-8').write(sexp_dumps(t) + '\n')
    print('Custom wrote', t[1])


# 1. EC11
t = mk_fp('EC11_Vert_Switch_5P', 'tht', ref_y=-18.0, val_y=4.0)
for num, x, y in [('1', -2.5, 0), ('2', 0, 0), ('3', 2.5, 0), ('4', -2.5, -14.5), ('5', 2.5, -14.5)]:
    t.append(pad_t(num, 'rect' if num == '1' else 'circle', x, y, 2.0, 2.0, 1.0))
for sx in (-5.5, 5.5):
    t.append(pad_t('', 'oval', sx, -7.5, 2.2, 3.0, (2.2, 3.0), oval=True))
t.append(fprect(-6.0, -13.5, 6.0, -1.5, 'F.Fab'))
t.append(fprect(-6.0, -13.5, 6.0, -1.5, 'F.SilkS'))
t.append(fprect(-7.3, -16.3, 7.3, 1.8, 'F.CrtYd', 0.05))
save_fp(t)

# 2. TF socket
t = mk_fp('TF_HYC77_TF09_200', 'smd', ref_y=-4.0, val_y=16.5)
for i in range(8):
    t.append(pad_t(str(i + 1), 'rect', -1.10 * i, 0.0, 0.60, 1.60))
t.append(pad_t('Cd', 'rect', -8.80, 0.0, 0.60, 1.60))
t.append(pad_t('9', 'rect', -11.28, 1.01, 1.50, 1.50))
t.append(pad_t('10', 'rect', 4.61, 1.01, 1.60, 1.50))
for nx, ny in [(-7.19, 11.0), (0.81, 11.0)]:
    t.append(pad_t('', 'circle', nx, ny, 1.0, 1.0, 1.0))
t.append(fprect(-10.565, 0.0, 4.185, 14.5, 'F.Fab'))
t.append(fprect(-10.565, 0.0, 4.185, 14.5, 'F.SilkS'))
t.append(fprect(-12.4, -1.4, 6.2, 20.6, 'F.CrtYd', 0.05))
save_fp(t)

# 3. Pogo
t = mk_fp('Pogo_YZ71315090P', 'tht')
t.append(pad_t('1', 'circle', 0, 0, 2.6, 2.6, 1.1))
t.append(['fp_circle', ['center', '0', '0'], ['end', '1.0', '0'], ['stroke', ['width', '0.1'], ['type', Bare('solid')]], ['fill', Bare('no')], ['layer', 'F.Fab']])
t.append(fprect(-1.55, -1.55, 1.55, 1.55, 'F.CrtYd', 0.05))
save_fp(t)

# 4. WirePad_D1.0
t = mk_fp('WirePad_D1.0', 'tht')
t.append(pad_t('1', 'circle', 0, 0, 2.1, 2.1, 0.9))
t.append(fprect(-1.45, -1.45, 1.45, 1.45, 'F.CrtYd', 0.05))
save_fp(t)

# 5. J_MIC 7P solder pads
t = mk_fp('J_MIC_1x07_P2.54mm_Pads', 'tht')
for k in range(7):
    t.append(pad_t(str(k + 1), 'rect' if k == 0 else 'circle', 0.0, k * 2.54, 1.8, 1.8, 1.0))
t.append(fprect(-1.4, -1.4, 1.4, 16.68, 'F.Fab'))
t.append(fprect(-1.6, -1.6, 1.6, 16.9, 'F.CrtYd', 0.05))
save_fp(t)

# 6. NPTH holes
for d_mm, name in [(2.2, 'NPTH_Hole_2.2'), (2.5, 'NPTH_Hole_2.5'), (6.0, 'NPTH_Hole_6.0')]:
    t = mk_fp(name, 'through_hole', ref_y=-(d_mm/2 + 2.5), val_y=(d_mm/2 + 2.5))
    # attr exclude_from_pos_files exclude_from_bom like official MountingHole -> use attr node replace
    for i, c in enumerate(t):
        if isinstance(c, list) and c and c[0] == 'attr':
            t[i] = ['attr', Bare('exclude_from_pos_files'), Bare('exclude_from_bom')]
    t.append(pad_t('', 'circle', 0, 0, d_mm, d_mm, d_mm))
    t.append(fprect(-d_mm/2 - 0.5, -d_mm/2 - 0.5, d_mm/2 + 0.5, d_mm/2 + 0.5, 'F.CrtYd', 0.05))
    save_fp(t)

# 7. SW_SS12D00G3
t = mk_fp('SW_SS12D00G3', 'tht')
for num, x in [('1', -2.5), ('2', 0.0), ('3', 2.5)]:
    t.append(pad_t(num, 'rect' if num == '1' else 'circle', x, 0.0, 1.7, 1.7, 0.9))
t.append(fprect(-4.4, -1.95, 4.4, 1.95, 'F.Fab'))
t.append(fprect(-4.4, -1.95, 4.4, 1.95, 'F.SilkS'))
t.append(fprect(-4.8, -2.35, 4.8, 2.35, 'F.CrtYd', 0.05))
save_fp(t)

# 8. Buzzer HNB09A03 (pins (-2.5,0),(+2.5,0), drill 0.9, pad 1.8)
t = mk_fp('Buzzer_HNB09A03', 'tht', ref_y=-7.0, val_y=7.0)
t.append(pad_t('1', 'rect', -2.5, 0.0, 1.8, 1.8, 0.9))
t.append(pad_t('2', 'circle', 2.5, 0.0, 1.8, 1.8, 0.9))
t.append(['fp_circle', ['center', 0, 0], ['end', 4.5, 0], ['stroke', ['width', 0.1], ['type', Bare('solid')]], ['fill', Bare('no')], ['layer', 'F.Fab']])
t.append(['fp_circle', ['center', 0, 0], ['end', 4.5, 0], ['stroke', ['width', 0.12], ['type', Bare('solid')]], ['fill', Bare('no')], ['layer', 'F.SilkS']])
t.append(fprect(-5.0, -5.0, 5.0, 5.0, 'F.CrtYd', 0.05))
save_fp(t)

# Validate all footprints load via KiCad python subprocess
check_code = '''import os, sys, glob
import pcbnew
pretty = sys.argv[1]
names = []
for f in sorted(os.listdir(pretty)):
    if not f.endswith('.kicad_mod'): continue
    name = f[:-10]
    fp = pcbnew.FootprintLoad(pretty, name)
    if fp is None:
        print('LOAD_FAIL', name); sys.exit(1)
    npads = 0
    for p in fp.Pads(): npads += 1
    names.append((name, npads))
print('ALL_LOADED_OK count=', len(names))
for n, c in names: print(' ', n, c)
'''
open(os.path.join(ROOT, 'scripts/check_fps_load.py'), 'w', encoding='utf-8').write(check_code)
import subprocess
r = subprocess.run([os.path.join(ROOT, '.tools/kicad/bin/python.exe'), os.path.join(ROOT, 'scripts/check_fps_load.py'), PRETTY], capture_output=True, text=True)
print(r.stdout, r.stderr)
if r.returncode != 0: print('SOME_FP_LOAD_FAILED')
