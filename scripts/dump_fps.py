import sys, os, json
sys.path.insert(0, os.path.dirname(__file__))
import pcbnew
from kisexp import parse_sexp

SH = r'D:/prowork/2026-12-29-20-39-26/.tools/kicad/share/kicad/footprints'
geo_path = r'D:/prowork/2026-12-29-20-39-26/scripts/fp_geometry_full.json'
geo = json.load(open(geo_path, encoding='utf-8'))

want = [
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
    'Connector_PinHeader_2.54mm:PinHeader_1x08_P2.54mm_Vertical',
    'Connector_PinHeader_2.54mm:PinHeader_1x07_P2.54mm_Vertical',
    'Connector_PinHeader_2.54mm:PinHeader_1x03_P2.54mm_Vertical',
    'Connector_PinHeader_2.54mm:PinHeader_1x08_P2.54mm_Horizontal',
    'Connector_PinHeader_2.54mm:PinHeader_1x07_P2.54mm_Horizontal',
    'Connector_PinHeader_2.54mm:PinHeader_1x04_P2.54mm_Vertical',
    'MountingHole:MountingHole_2.5mm',
    'MountingHole:MountingHole_2.5mm_Pad',
]

def vec2d(v):
    return [round(v.x / 1e6, 4), round(v.y / 1e6, 4)]

for lid in want:
    lib, name = lid.split(':', 1)
    path = os.path.join(SH, lib + '.pretty', name + '.kicad_mod')
    if not os.path.exists(path):
        print('MISSING', lid, path)
        continue
    fp = pcbnew.FootprintLoad(os.path.join(SH, lib + '.pretty'), name)
    pads = []
    for p in fp.Pads():
        pos = p.GetPosition() - fp.GetPosition()
        sz = p.GetSize()
        dr = p.GetDrillSize()
        pads.append({
            'num': p.GetNumber(),
            'attr': int(p.GetAttribute()),
            'shape': int(p.GetShape()),
            'x': round(pos.x / 1e6, 4),
            'y': round(pos.y / 1e6, 4),
            'w': round(sz.x / 1e6, 4),
            'h': round(sz.y / 1e6, 4),
            'dw': round(dr.x / 1e6, 4),
            'dh': round(dr.y / 1e6, 4),
            'rot': float(p.GetOrientationDegrees()),
            'layers': [b.GetLayerName(l) if False else str(l) for l in []] or [str(l) for l in p.GetLayerSet().Seq()],
        })
    # also fab shapes from sexp for exact model
    tree = parse_sexp(open(path, encoding='utf-8').read())
    shapes = []
    def walk(n):
        if isinstance(n, list) and n:
            if n[0] in ('fp_line', 'fp_rect', 'fp_circle', 'fp_arc', 'fp_poly'):
                layer = None
                for c in n:
                    if isinstance(c, list) and c and c[0] == 'layer':
                        layer = c[1]
                if layer in ('F.Fab', 'F.CrtYd'):
                    shapes.append(n)
            for c in n:
                walk(c)
    walk(tree)
    geo[lid] = {'pads': pads, 'shapes_raw': shapes}

json.dump(geo, open(geo_path, 'w', encoding='utf-8'), ensure_ascii=False, indent=1)
print('saved', len(geo), 'footprints')
for lid in ['Connector_PinHeader_2.54mm:PinHeader_1x08_P2.54mm_Horizontal', 'Connector_USB:USB_C_Receptacle_HRO_TYPE-C-31-M-12', 'MountingHole:MountingHole_2.5mm']:
    print('===', lid)
    for p in geo[lid]['pads']:
        print(p['num'], 'attr', p['attr'], 'xy', p['x'], p['y'], 'wh', p['w'], p['h'], 'drill', p['dw'], p['rot'])
    for s in geo[lid]['shapes_raw']:
        if s[0] in ('fp_rect',) or (s[0] == 'fp_line'):
            pass
    # summarize F.Fab bbox roughly
