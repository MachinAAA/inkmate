"""Build self-contained InkMate.kicad_sym (pure python) and InkMate.pretty (via KiCad python)."""
import os, re, sys, json, subprocess, copy

ROOT = r'D:/prowork/2026-12-29-20-39-26'
sys.path.insert(0, os.path.join(ROOT, 'scripts'))
from kisexp import SymbolLibIndex, parse_sexp, sexp_dumps, children, first_child, u5, Bare, Quoted

SH = os.path.join(ROOT, '.tools/kicad/share/kicad')
LIB_DIR = os.path.join(ROOT, 'hardware/lib')
PRETTY = os.path.join(LIB_DIR, 'InkMate.pretty')
os.makedirs(PRETTY, exist_ok=True)

# Mapping: new short name (under InkMate:) -> (official lib_id or custom, footprint name without lib prefix or '')
SYM_DEFS = {
    'R': ('Device:R', 'R_0805_2012Metric_Pad1.20x1.40mm_HandSolder'),
    'C': ('Device:C', 'C_0805_2012Metric_Pad1.18x1.45mm_HandSolder'),
    'LED': ('Device:LED', 'LED_D3.0mm'),
    'SS14': ('Diode:SS14', 'D_SMA_Handsoldering'),
    '1N4148W': ('Diode:1N4148W', 'D_SOD-123'),
    'AO3401A': ('Transistor_FET:AO3401A', 'SOT-23_Handsoldering'),
    'MMBT3904': ('Transistor_BJT:MMBT3904', 'SOT-23_Handsoldering'),
    'ME6211C33M5': ('Regulator_Linear:ME6211C33M5', 'SOT-23-5_HandSoldering'),
    'USBLC6-2SC6': ('Power_Protection:USBLC6-2SC6', 'SOT-23-6_Handsoldering'),
    'CH340C': ('Interface_USB:CH340C', 'SOIC-16_3.9x9.9mm_P1.27mm'),
    'TP4056': ('Battery_Management:TP4056-42-ESOP8', 'SOIC-8-1EP_3.9x4.9mm_P1.27mm_EP2.41x3.3mm'),
    'ESP32-S3-WROOM-1': ('RF_Module:ESP32-S3-WROOM-1', 'ESP32-S3-WROOM-1'),
    'Buzzer': ('Device:Buzzer', 'Buzzer_HNB09A03'),
    'SW_Push': ('Switch:SW_Push', 'SW_PUSH_6mm'),
    'SW_SPDT': ('Switch:SW_SPDT', 'SW_SS12D00G3'),  # custom SS12 footprint with pins 1,2,3
    'USB_C_16P': ('Connector:USB_C_Receptacle_USB2.0_16P', 'USB_C_Receptacle_HRO_TYPE-C-31-M-12'),
    'Conn_01x01': ('Connector:Conn_01x01_Pin', 'WirePad_D1.0'),
    'Conn_01x02': ('Connector:Conn_01x02_Pin', 'JST_PH_S2B-PH-K_1x02_P2.00mm_Horizontal'),
    'Conn_01x03': ('Connector:Conn_01x03_Pin', 'PinHeader_1x03_P2.54mm_Vertical'),
    'Conn_01x04': ('Connector:Conn_01x04_Pin', 'PinHeader_1x04_P2.54mm_Horizontal'),
    'Conn_01x07': ('Connector:Conn_01x07_Pin', 'J_MIC_1x07_P2.54mm_Pads'),
    'MountingHole': ('Mechanical:MountingHole', 'NPTH_Hole_2.2'),
    'GND': ('power:GND', ''),
    '+3V3': ('power:+3V3', ''),
    'PWR_FLAG': ('power:PWR_FLAG', ''),
    'EC11_5P': (None, 'EC11_Vert_Switch_5P'),
    'TF_HYC77': (None, 'TF_HYC77_TF09_200'),
}

idx = SymbolLibIndex(SH)


def get_lib_tree(lib):
    p = os.path.join(SH, 'symbols', lib + '.kicad_sym')
    return parse_sexp(open(p, encoding='utf-8').read())


_lib_trees = {}


def find_sym_raw(lib_id):
    lib, name = lib_id.split(':', 1)
    if lib not in _lib_trees:
        _lib_trees[lib] = get_lib_tree(lib)
    for s in children(_lib_trees[lib], 'symbol'):
        if s[1] == name:
            return s
    raise KeyError(lib_id)


def flatten(lib_id):
    lib, name = lib_id.split(':', 1)
    raw = find_sym_raw(lib_id)
    ext = first_child(raw, 'extends')
    meta = []  # top-level non-symbol, non-property, non-extends nodes like (power), (pin_names...), (exclude_from_sim...)
    props = {}
    subs = {}  # suffix (e.g. '_1_1') -> sub-symbol node

    def absorb(node):
        for c in node[1:]:
            if not isinstance(c, list):
                continue
            tag = c[0]
            if tag in ('extends', 'embedded_fonts', 'version'):
                continue
            if tag == 'property':
                props[c[1]] = copy.deepcopy(c)
            elif tag == 'symbol':
                m = re.search(r'_(\d+)_(\d+)$', c[1])
                suf = '_' + m.group(1) + '_' + m.group(2) if m else '_1_1'
                subs[suf] = copy.deepcopy(c)
            else:
                # keep latest non-property metadata (pin_names etc. from child override parent by tag)
                meta = [m for m in meta if m[0] != tag] if False else meta
        return

    # simpler deterministic merge: parent then child
    meta_map = {}

    def collect(node):
        ex = first_child(node, 'extends')
        if ex:
            collect(find_sym_raw(lib + ':' + ex[1]))
        for c in node[1:]:
            if not isinstance(c, list):
                continue
            tag = c[0]
            if tag in ('extends', 'embedded_fonts', 'version', 'property', 'symbol'):
                if tag == 'property':
                    props[c[1]] = copy.deepcopy(c)
                elif tag == 'symbol':
                    m = re.search(r'_(\d+)_(\d+)$', c[1])
                    suf = '_' + m.group(1) + '_' + m.group(2) if m else '_1_1'
                    subs[suf] = copy.deepcopy(c)
                continue
            meta_map[tag] = copy.deepcopy(c)

    collect(raw)
    return props, list(subs.values()), meta_map, raw


def set_prop(node, key, val):
    found = False
    for c in node[1:]:
        if isinstance(c, list) and c and c[0] == 'property' and c[1] == key:
            c[2] = val
            found = True
    if not found:
        # insert property after last property or near front
        prop = ['property', key, val, ['at', '0', '0', '0'], ['effects', ['font', ['size', '1.27', '1.27']]]]
        # insert before first sub-symbol
        idx_ins = len(node)
        for i, c in enumerate(node):
            if isinstance(c, list) and c and c[0] == 'symbol':
                idx_ins = i
                break
        node.insert(idx_ins, prop)


def build_lib_symbol(short, official, fp):
    if official is None:
        if short == 'EC11_5P':
            node = make_simple_rect_symbol(short, 'SW', 'EC11', 'InkMate:' + fp,
                                           box=(-5.08, -7.62, 5.08, 7.62),
                                           pins=[
                                               ('1', 'A', -10.16, 5.08, 0, 'passive'),
                                               ('2', 'C', -10.16, 0.0, 0, 'passive'),
                                               ('3', 'B', -10.16, -5.08, 0, 'passive'),
                                               ('4', 'D', 10.16, 2.54, 180, 'passive'),
                                               ('5', 'E', 10.16, -2.54, 180, 'passive'),
                                           ],
                                           desc='EC11 rotary encoder vertical with push switch (5 pins)')
        elif short == 'TF_HYC77':
            pins = []
            yn = 8.89
            for i in range(8):
                pins.append((str(i + 1), f'P{i+1}', -15.24, round(yn - 2.54 * i, 3), 0, 'passive'))
            pins += [('Cd', 'CD_SW', 15.24, 5.08, 180, 'passive'), ('9', 'SH_L', 15.24, 0.0, 180, 'passive'), ('10', 'SH_R', 15.24, -5.08, 180, 'passive')]
            node = make_simple_rect_symbol(short, 'J', 'HYC77-TF09-200', 'InkMate:' + fp,
                                           box=(-10.16, -12.7, 10.16, 12.7), pins=pins,
                                           desc='microSD push-push self-lock socket HYC77-TF09-200')
        return node

    props, subs, meta_map, raw = flatten(official)
    new_top = ['symbol', 'InkMate:' + short]
    for k in ('power', 'pin_numbers', 'pin_names', 'exclude_from_sim', 'in_bom', 'on_board'):
        if k in meta_map:
            new_top.append(meta_map[k])
    if 'pin_names' not in meta_map:
        pass
    # ensure in_bom/on_board/exclude_from_sim present
    for k, dv in [('exclude_from_sim', 'no'), ('in_bom', 'yes'), ('on_board', 'yes')]:
        if not any(isinstance(x, list) and x and x[0] == k for x in new_top):
            new_top.append([k, Bare(dv)])
    for pname in ('Reference', 'Value', 'Footprint', 'Datasheet', 'Description'):
        if pname in props:
            p = copy.deepcopy(props[pname])
        else:
            p = ['property', pname, '', ['at', '0', '0', '0'], ['effects', ['font', ['size', '1.27', '1.27']], ['hide', 'yes']]]
        if pname == 'Footprint':
            p[2] = 'InkMate:' + fp if fp else ''
            if not fp and ['hide', 'yes'] not in p[4][2:]:
                # ensure Footprint hidden if empty
                eff = [x for x in p if isinstance(x, list) and x and x[0] == 'effects'][0]
                if ['hide', 'yes'] not in eff:
                    eff.append(['hide', 'yes'])
        new_top.append(p)
    # also keep extra properties (ki_keywords, ki_fp_filters) except power-specific Description handled above
    for pname, p in props.items():
        if pname not in ('Reference', 'Value', 'Footprint', 'Datasheet', 'Description'):
            new_top.append(copy.deepcopy(p))
    # sub symbols renamed to short + suffix
    for s in subs:
        sc = copy.deepcopy(s)
        m = re.search(r'_(\d+)_(\d+)$', sc[1])
        suf = '_' + m.group(1) + '_' + m.group(2) if m else '_1_1'
        sc[1] = short + suf
        new_top.append(sc)
    new_top.append(['embedded_fonts', 'no'])
    return new_top


def make_simple_rect_symbol(short, refp, val, fp_full, box, pins, desc=''):
    node = ['symbol', 'InkMate:' + short,
            ['pin_names', ['offset', '1.016']],
            ['exclude_from_sim', Bare('no')], ['in_bom', Bare('yes')], ['on_board', Bare('yes')],
            ['property', 'Reference', refp, ['at', '0', f'{box[3]+2.54:.2f}', '0'], ['effects', ['font', ['size', '1.27', '1.27']]]],
            ['property', 'Value', val, ['at', '0', f'{box[1]-2.54:.2f}', '0'], ['effects', ['font', ['size', '1.27', '1.27']]]],
            ['property', 'Footprint', fp_full, ['at', '0', '0', '0'], ['effects', ['font', ['size', '1.27', '1.27']], ['hide', 'yes']]],
            ['property', 'Datasheet', '~', ['at', '0', '0', '0'], ['effects', ['font', ['size', '1.27', '1.27']], ['hide', 'yes']]],
            ['property', 'Description', desc, ['at', '0', '0', '0'], ['effects', ['font', ['size', '1.27', '1.27']], ['hide', 'yes']]],
            ['symbol', f'{short}_0_1',
             ['rectangle', ['start', str(box[0]), str(box[1])], ['end', str(box[2]), str(box[3])],
              ['stroke', ['width', '0.254'], ['type', Bare('default')]], ['fill', ['type', Bare('background')]]]]]
    sub1 = ['symbol', f'{short}_1_1']
    for num, name, x, y, ang, et in pins:
        sub1.append(['pin', Bare(et), Bare('line'), ['at', f'{x:.2f}', f'{y:.2f}', str(ang)], ['length', '5.08'],
                     ['name', name, ['effects', ['font', ['size', '1.0', '1.0']]]],
                     ['number', Quoted(str(num)), ['effects', ['font', ['size', '1.0', '1.0']]]]])
    node.append(sub1)
    node.append(['embedded_fonts', 'no'])
    return node


out_tree = ['kicad_symbol_lib', ['version', '20241209'], ['generator', Quoted('kicad_symbol_editor')], ['generator_version', Quoted('9.0')]]
# Read official version from Device.kicad_sym
dev_t = get_lib_tree('Device')
for c in dev_t[:4]:
    if isinstance(c, list) and c and c[0] == 'version':
        out_tree[1] = c
for short, (official, fp) in SYM_DEFS.items():
    out_tree.append(build_lib_symbol(short, official, fp))

# Standalone library uses unprefixed symbol names (KiCad adds lib nickname)
out_tree_lib = ['kicad_symbol_lib'] + list(out_tree[1:])
for idx_o, item in enumerate(out_tree_lib):
    if isinstance(item, list) and item and item[0] == 'symbol':
        nm = str(item[1])
        short_nm = nm.split(':', 1)[1] if ':' in nm else nm
        item[1] = Quoted(short_nm)
open(os.path.join(LIB_DIR, 'InkMate.kicad_sym'), 'w', encoding='utf-8').write(sexp_dumps(out_tree_lib) + '\n')
print('Wrote InkMate.kicad_sym with', len(SYM_DEFS), 'symbols')

# Write lib tables to mainboard and dock dirs
for sub in ('mainboard', 'dock'):
    d = os.path.join(ROOT, 'hardware', sub)
    os.makedirs(d, exist_ok=True)
    st = ['sym_lib_table', ['version', '7'], ['lib', ['name', 'InkMate'], ['type', 'KiCad'], ['uri', '${KIPRJMOD}/../lib/InkMate.kicad_sym'], ['options', ''], ['descr', 'InkMate symbols']]]
    ft = ['fp_lib_table', ['version', '7'], ['lib', ['name', 'InkMate'], ['type', 'KiCad'], ['uri', '${KIPRJMOD}/../lib/InkMate.pretty'], ['options', ''], ['descr', 'InkMate footprints']]]
    open(os.path.join(d, 'sym-lib-table'), 'w', encoding='utf-8').write(sexp_dumps(st) + '\n')
    open(os.path.join(d, 'fp-lib-table'), 'w', encoding='utf-8').write(sexp_dumps(ft) + '\n')

# Write KiCad python footprint builder script and run it
fp_builder = r'''import os, sys
import pcbnew
io = pcbnew.PCB_IO_KICAD_SEXPR()

ROOT = r"D:/prowork/2026-12-29-20-39-26"
FP_DIR = os.path.join(ROOT, ".tools/kicad/share/kicad/footprints")
PRETTY = os.path.join(ROOT, "hardware/lib/InkMate.pretty")
os.makedirs(PRETTY, exist_ok=True)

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
'''
# Note: Python function definitions draw_rect/layer_id used before definition in loop? draw_rect called inside loop before def draw_rect in script! Move helper defs above OFFICIAL loop:
fp_builder_fixed = fp_builder.replace("OFFICIAL_FPS = [", "HELPERS_PLACEHOLDER\nOFFICIAL_FPS = [", 1)
helpers = '''def mm(v): return int(round(v * 1e6))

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
'''
fp_builder_fixed = fp_builder_fixed.replace('HELPERS_PLACEHOLDER\n', helpers)
# remove duplicate helper defs later in script (keep them harmless? Redefining draw_rect with same body is fine except duplicate layer_id/mm harmless; duplicate draw_rect identical ok!)
subprocess.run([os.path.join(ROOT, '.venv/Scripts/python.exe'), os.path.join(ROOT, 'scripts/build_fp_text.py')], check=True)
print('Symbol & footprint libs built cleanly.')
