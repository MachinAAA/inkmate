import os, sys
import pcbnew
io = pcbnew.PCB_IO_KICAD_SEXPR()

ROOT = r"D:/prowork/2026-12-29-20-39-26"
FP_DIR = os.path.join(ROOT, ".tools/kicad/share/kicad/footprints")
PRETTY = os.path.join(ROOT, "hardware/lib/InkMate.pretty")
os.makedirs(PRETTY, exist_ok=True)

def mm(v): return int(round(v * 1e6))

def layer_id(name):
    return {'F.Fab': pcbnew.F_Fab, 'F.SilkS': pcbnew.F_SilkS, 'F.CrtYd': pcbnew.F_CrtYd}[name]

def draw_rect(fp, x0, y0, x1, y1, layer_name, w=0.12):
    for (a, b, c, d) in [(x0,y0,x1,y0),(x1,y0,x1,y1),(x1,y1,x0,y1),(x0,y1,x0,y0)]:
        s = pcbnew.PCB_SHAPE(fp)
        s.SetShape(pcbnew.SHAPE_T_SEGMENT)
        s.SetStart(pcbnew.VECTOR2I(mm(a), mm(b)))
        s.SetEnd(pcbnew.VECTOR2I(mm(c), mm(d)))
        s.SetWidth(mm(w))
        s.SetLayer(layer_id(layer_name))
        fp.Add(s)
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

def mm(v): return int(round(v * 1e6))

for lid in OFFICIAL_FPS:
    lib, name = lid.split(':', 1)
    src_lib = os.path.join(FP_DIR, lib + '.pretty')
    fp = pcbnew.FootprintLoad(src_lib, name)
    assert fp is not None, f"load failed {lid}"
    if name == 'ESP32-S3-WROOM-1':
        # remove '' subpads and '41' thru_hole small pads, keep only '41' smd 3.9x3.9
        to_del = []
        for p in fp.Pads():
            if p.GetNumber() == '':
                to_del.append(p)
            elif p.GetNumber() == '41' and p.GetAttribute() != pcbnew.PAD_ATTRIB_SMD:
                to_del.append(p)
        for p in to_del:
            fp.Remove(p)
        # tighten F.CrtYd: remove existing F.CrtYd items and draw tight rect [-9.5,-13.25]..[9.5,13.25]
        g_del = []
        for g in fp.GraphicalItems():
            if g.GetLayerName() == 'F.CrtYd':
                g_del.append(g)
        for g in g_del:
            fp.Remove(g)
        draw_rect(fp, -9.5, -13.25, 9.5, 13.25, 'F.CrtYd', 0.05)
    if name.startswith('SOIC-8-1EP'):
        for p in list(fp.Pads()):
            if p.GetNumber() == '':
                fp.Remove(p)
    if name == 'USB_C_Receptacle_HRO_TYPE-C-31-M-12':
        # ensure NPTH pads have empty number
        for p in fp.Pads():
            if p.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH:
                p.SetNumber('')
    # strip embedded model path to relative nothing? keep model references (KiCad resolves or ignores missing)
    npads = sum(1 for _ in fp.Pads())
    io.FootprintSave(PRETTY, fp)
    print('Saved', name, 'pads', npads)

def add_pad(fp, num, x, y, w, h, drill=0.0, attr=pcbnew.PAD_ATTRIB_SMD, shape=pcbnew.PAD_SHAPE_CIRCLE, oval_drill=False):
    p = pcbnew.PAD(fp)
    p.SetNumber(str(num))
    p.SetPosition(pcbnew.VECTOR2I(mm(x), mm(y)))
    p.SetSize(pcbnew.VECTOR2I(mm(w), mm(h)))
    p.SetShape(shape)
    p.SetAttribute(attr)
    if attr == pcbnew.PAD_ATTRIB_SMD:
        p.SetLayerSet(pcbnew.LSET(pcbnew.LSET.FrontCuLayers(), pcbnew.LSET.FrontMaskLayer(), pcbnew.LSET.FrontPasteLayer()))
    else:
        p.SetLayerSet(pcbnew.LSET(pcbnew.LSET.CuLayers(), pcbnew.LSET.MaskLayers()))
    if attr != pcbnew.PAD_ATTRIB_SMD and drill > 0:
        if oval_drill:
            p.SetDrillShape(pcbnew.PAD_DRILL_SHAPE_OVAL)
        p.SetDrillSize(pcbnew.VECTOR2I(mm(drill if not isinstance(drill, tuple) else drill[0]),
                                       mm(drill if not isinstance(drill, tuple) else drill[1])))
    fp.Add(p)
    return p

def draw_rect(fp, x0, y0, x1, y1, layer_name, w=0.12):
    for (a, b, c, d) in [(x0,y0,x1,y0),(x1,y0,x1,y1),(x1,y1,x0,y1),(x0,y1,x0,y0)]:
        s = pcbnew.PCB_SHAPE(fp)
        s.SetShape(pcbnew.SHAPE_T_SEGMENT)
        s.SetStart(pcbnew.VECTOR2I(mm(a), mm(b)))
        s.SetEnd(pcbnew.VECTOR2I(mm(c), mm(d)))
        s.SetWidth(mm(w))
        s.SetLayer(fp.GetLayer() if False else layer_id(layer_name))
        fp.Add(s)

def layer_id(name):
    return {'F.Fab': pcbnew.F_Fab, 'F.SilkS': pcbnew.F_SilkS, 'F.CrtYd': pcbnew.F_CrtYd}[name]

def new_fp(name, attr='smd'):
    fp = pcbnew.FOOTPRINT(None)
    fp.SetFPIDAsString('InkMate:' + name)
    fp.SetPosition(pcbnew.VECTOR2I(0, 0))
    fp.SetLayer(pcbnew.F_Cu)
    if attr == 'smd':
        fp.SetAttribute(pcbnew.FP_SMD)
    elif attr == 'tht':
        fp.SetAttribute(pcbnew.FP_THROUGH_HOLE)
    else:
        fp.SetAttribute(pcbnew.FP_THROUGH_HOLE)
    # properties
    fp.Reference().SetText('REF**')
    fp.Value().SetText(name)
    fp.Reference().SetLayer(pcbnew.F_SilkS)
    fp.Value().SetLayer(pcbnew.F_Fab)
    fp.Reference().SetPosition(pcbnew.VECTOR2I(0, mm(-6)))
    fp.Value().SetPosition(pcbnew.VECTOR2I(0, mm(6)))
    return fp

# 1. EC11 custom footprint (local pads per verified geometry)
fp = new_fp('EC11_Vert_Switch_5P', 'tht')
for num, x, y in [('1', -2.5, 0), ('2', 0, 0), ('3', 2.5, 0), ('4', -2.5, -14.5), ('5', 2.5, -14.5)]:
    sh = pcbnew.PAD_SHAPE_RECT if num == '1' else pcbnew.PAD_SHAPE_CIRCLE
    add_pad(fp, num, x, y, 2.0, 2.0, 1.0, pcbnew.PAD_ATTRIB_PTH, sh)
for sx in (-5.5, 5.5):
    p = add_pad(fp, '', sx, -7.5, 2.2, 3.0, (2.2, 3.0), pcbnew.PAD_ATTRIB_NPTH, pcbnew.PAD_SHAPE_OVAL, oval_drill=True)
draw_rect(fp, -6.0, -13.5, 6.0, -1.5, 'F.Fab', 0.1)
draw_rect(fp, -7.2, -16.3, 7.2, 2.0, 'F.CrtYd', 0.05)
draw_rect(fp, -6.0, -13.5, 6.0, -1.5, 'F.SilkS', 0.12)
io.FootprintSave(PRETTY, fp)
print('Custom EC11 saved')

# 2. TF card socket HYC77-TF09-200
fp = new_fp('TF_HYC77_TF09_200', 'smd')
for i in range(8):
    num = str(i + 1)
    add_pad(fp, num, -1.10 * i, 0.0, 0.60, 1.60, 0.0, pcbnew.PAD_ATTRIB_SMD, pcbnew.PAD_SHAPE_RECT)
add_pad(fp, 'Cd', -8.80, 0.0, 0.60, 1.60, 0.0, pcbnew.PAD_ATTRIB_SMD, pcbnew.PAD_SHAPE_RECT)
add_pad(fp, '9', -11.28, 1.01, 1.50, 1.50, 0.0, pcbnew.PAD_ATTRIB_SMD, pcbnew.PAD_SHAPE_RECT)
add_pad(fp, '10', 4.61, 1.01, 1.60, 1.50, 0.0, pcbnew.PAD_ATTRIB_SMD, pcbnew.PAD_SHAPE_RECT)
for nx, ny in [(-7.19, 11.0), (0.81, 11.0)]:
    add_pad(fp, '', nx, ny, 1.0, 1.0, 1.0, pcbnew.PAD_ATTRIB_NPTH, pcbnew.PAD_SHAPE_CIRCLE)
draw_rect(fp, -10.565, 0.0, 4.185, 14.5, 'F.Fab', 0.1)
draw_rect(fp, -12.4, -1.4, 6.2, 21.0, 'F.CrtYd', 0.05)
draw_rect(fp, -10.565, 0.0, 4.185, 14.5, 'F.SilkS', 0.12)
io.FootprintSave(PRETTY, fp)
print('Custom TF saved')

# 3. Pogo footprint
fp = new_fp('Pogo_YZ71315090P', 'tht')
add_pad(fp, '1', 0, 0, 2.6, 2.6, 1.1, pcbnew.PAD_ATTRIB_PTH, pcbnew.PAD_SHAPE_CIRCLE)
c = pcbnew.PCB_SHAPE(fp); c.SetShape(pcbnew.SHAPE_T_CIRCLE)
c.SetCenter(pcbnew.VECTOR2I(0,0)); c.SetEnd(pcbnew.VECTOR2I(mm(1.0), 0)); c.SetWidth(mm(0.1)); c.SetLayer(pcbnew.F_Fab); fp.Add(c)
draw_rect(fp, -1.5, -1.5, 1.5, 1.5, 'F.CrtYd', 0.05)
io.FootprintSave(PRETTY, fp)
print('Custom Pogo saved')

# 4. WirePad_D1.0 (Ø2.4 pad, 1.0 drill)
fp = new_fp('WirePad_D1.0', 'tht')
add_pad(fp, '1', 0, 0, 2.4, 2.4, 1.0, pcbnew.PAD_ATTRIB_PTH, pcbnew.PAD_SHAPE_CIRCLE)
draw_rect(fp, -1.5, -1.5, 1.5, 1.5, 'F.CrtYd', 0.05)
io.FootprintSave(PRETTY, fp)

# 5. J_MIC solder pad row 1x7 pitch 2.54 (pad Ø1.8, drill 1.0, local (0, k*2.54))
fp = new_fp('J_MIC_1x07_P2.54mm_Pads', 'tht')
for k in range(7):
    add_pad(fp, str(k+1), 0.0, k*2.54, 1.8, 1.8, 1.0, pcbnew.PAD_ATTRIB_PTH, pcbnew.PAD_SHAPE_RECT if k==0 else pcbnew.PAD_SHAPE_CIRCLE)
draw_rect(fp, -1.4, -1.4, 1.4, 16.68, 'F.Fab', 0.1)
draw_rect(fp, -1.6, -1.6, 1.6, 16.9, 'F.CrtYd', 0.05)
io.FootprintSave(PRETTY, fp)

# 6. NPTH holes 2.2 / 2.5 / 6.0 based on official MountingHole_2.5mm
for d_mm, name in [(2.2, 'NPTH_Hole_2.2'), (2.5, 'NPTH_Hole_2.5'), (6.0, 'NPTH_Hole_6.0')]:
    mh = pcbnew.FootprintLoad(os.path.join(FP_DIR, 'MountingHole.pretty'), 'MountingHole_2.5mm')
    mh.SetFPIDAsString('InkMate:' + name)
    mh.Value().SetText(name)
    for p in mh.Pads():
        p.SetNumber('')
        p.SetAttribute(pcbnew.PAD_ATTRIB_NPTH)
        p.SetSize(pcbnew.VECTOR2I(mm(d_mm), mm(d_mm)))
        p.SetDrillSize(pcbnew.VECTOR2I(mm(d_mm), mm(d_mm)))
    # fix courtyard size
    for g in list(mh.GraphicalItems()):
        if g.GetLayer() == pcbnew.F_CrtYd:
            mh.Remove(g)
    draw_rect(mh, -d_mm/2-0.5, -d_mm/2-0.5, d_mm/2+0.5, d_mm/2+0.5, 'F.CrtYd', 0.05)
    io.FootprintSave(PRETTY, mh)

# 7. SW_SS12D00G3 custom footprint (pins 1,2,3 at (-2.5,0),(0,0),(2.5,0), drill 0.9 pad 1.7, body x[-4.4,4.4], y[-1.95,1.95])
fp = new_fp('SW_SS12D00G3', 'tht')
for num, x in [('1', -2.5), ('2', 0.0), ('3', 2.5)]:
    add_pad(fp, num, x, 0.0, 1.7, 1.7, 0.9, pcbnew.PAD_ATTRIB_PTH, pcbnew.PAD_SHAPE_RECT if num == '1' else pcbnew.PAD_SHAPE_CIRCLE)
draw_rect(fp, -4.4, -1.95, 4.4, 1.95, 'F.Fab', 0.1)
draw_rect(fp, -4.8, -2.3, 4.8, 2.3, 'F.CrtYd', 0.05)
draw_rect(fp, -4.4, -1.95, 4.4, 1.95, 'F.SilkS', 0.12)
io.FootprintSave(PRETTY, fp)
print('All custom footprints saved. Total files:', len(os.listdir(PRETTY)))
