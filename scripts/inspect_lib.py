import os, sys, json, glob
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pcbnew
from kisexp import SymbolLibIndex

ROOT = r'D:/prowork/2026-12-29-20-39-26'
SHARE = os.path.join(ROOT, '.tools', 'kicad', 'share', 'kicad')
idx = SymbolLibIndex(os.path.join(SHARE))

syms = [
    'RF_Module:ESP32-S3-WROOM-1', 'Interface_USB:CH340C', 'Regulator_Linear:ME6211C33M5',
    'Battery_Management:TP4056-42-ESOP8', 'Transistor_FET:AO3401A', 'Transistor_BJT:MMBT3904',
    'Diode:SS14', 'Diode:1N4148W', 'Power_Protection:USBLC6-2SC6',
    'Device:R', 'Device:C', 'Device:LED', 'Switch:SW_Push', 'Switch:SW_SPDT',
    'Connector:Conn_01x01_Pin', 'Connector:Conn_01x02_Pin', 'Connector:Conn_01x03_Pin',
    'Connector:Conn_01x06_Pin', 'Connector:Conn_01x08_Pin', 'power:PWR_FLAG',
    'power:+3V3', 'power:GND', 'Connector:USB_C_Receptacle_HRO_TYPE-C-31-M-12',
    'Connector:JST_PH_2P',
]
for s in syms:
    print('SYM', s, 'HAS', idx.has(s))
    if idx.has(s):
        props, pins, raw = idx.resolve(s)
        print('  fp=', props.get('Footprint'), 'pins=', [(p[0], p[1], p[2], p[3], p[4]) for p in pins])

fp_queries = [
    ('Resistor_SMD', 'R_0805_2012Metric_Pad1.20x1.40mm_HandSolder'),
    ('Capacitor_SMD', 'C_0805_2012Metric_Pad1.18x1.45mm_HandSolder'),
    ('LED_SMD', 'LED_0805_2012Metric_Pad1.15x1.40mm_HandSolder'),
    ('LED_THT', 'LED_D3.0mm'),
    ('Diode_SMD', 'D_SMA_Handsoldering'),
    ('Diode_SMD', 'D_SOD-123'),
    ('Package_TO_SOT_SMD', 'SOT-23_Handsoldering'),
    ('Package_TO_SOT_SMD', 'SOT-23-5_HandSoldering'),
    ('Package_TO_SOT_SMD', 'SOT-23-6_Handsoldering'),
    ('Package_SO', 'SOIC-16_3.9x9.9mm_P1.27mm'),
    ('Package_SO', 'SOIC-8-1EP_3.9x4.9mm_P1.27mm_EP2.41x3.3mm'),
    ('RF_Module', 'ESP32-S3-WROOM-1'),
    ('Button_Switch_THT', 'SW_PUSH_6mm'),
    ('Connector_USB', 'USB_C_Receptacle_HRO_TYPE-C-31-M-12'),
    ('Connector_JST', 'JST_PH_S2B-PH-K_1x02_P2.00mm_Horizontal'),
    ('Connector_JST', 'JST_PH_B2B-PH-K_1x02_P2.00mm_Vertical'),
    ('Connector_PinHeader_2.54mm', 'PinHeader_1x08_P2.54mm_Horizontal'),
    ('Connector_PinHeader_2.54mm', 'PinHeader_1x06_P2.54mm_Horizontal'),
    ('Connector_PinHeader_2.54mm', 'PinHeader_1x07_P2.54mm_Horizontal'),
    ('Connector_PinHeader_2.54mm', 'PinHeader_1x03_P2.54mm_Vertical'),
]
fps = {}
for lib, name in fp_queries:
    p = os.path.join(SHARE, 'footprints', lib + '.pretty', name + '.kicad_mod')
    if not os.path.exists(p):
        print('MISSING FP', lib, name)
        g = glob.glob(os.path.join(SHARE, 'footprints', lib + '.pretty', name.split('_')[0] + '*'))
        print('  similar:', [os.path.basename(x) for x in g[:8]])
        continue
    fp = pcbnew.FootprintLoad(os.path.join(SHARE, 'footprints', lib + '.pretty'), name)
    pads = []
    for pad in fp.Pads():
        pos = pad.GetPosition()
        sz = pad.GetSize()
        dr = pad.GetDrillSize()
        pads.append(dict(num=pad.GetNumber(), attr=pad.GetAttribute(), x=round(pos.x/1e6,4), y=round(pos.y/1e6,4),
                         w=round(sz.x/1e6,4), h=round(sz.y/1e6,4), dw=round(dr.x/1e6,4), dh=round(dr.y/1e6,4),
                         shape=pad.GetShape(), rot=float(pad.GetOrientationDegrees()),
                         layers=[l for l in [pcbnew.F_Cu, pcbnew.B_Cu, pcbnew.F_Mask, pcbnew.B_Mask] if pad.IsOnLayer(l)]))
    # F.Fab shapes bbox
    fab_pts = []
    for d in fp.GraphicalItems():
        if d.GetLayer() == pcbnew.F_Fab and hasattr(d, 'GetStart'):
            fab_pts.append((d.GetStart().x/1e6, d.GetStart().y/1e6))
            fab_pts.append((d.GetEnd().x/1e6, d.GetEnd().y/1e6))
    bbox = None
    if fab_pts:
        xs=[q[0] for q in fab_pts]; ys=[q[1] for q in fab_pts]
        bbox=[round(min(xs),3),round(min(ys),3),round(max(xs),3),round(max(ys),3)]
    zones = []
    for z in fp.Zones():
        zones.append(dict(layers=[pcbnew.LayerName(l) for l in z.GetLayerSet().Seq()], ko_tracks=z.GetDoNotAllowTracks(), ko_vias=z.GetDoNotAllowVias(), ko_pads=z.GetDoNotAllowPads(), ko_copper=z.GetDoNotAllowCopperPour(), ko_fp=z.GetDoNotAllowFootprints()))
    fps[f'{lib}:{name}'] = dict(pads=pads, fab_bbox=bbox, zones=zones)
    print('FP', f'{lib}:{name}', 'npads', len(pads), 'fab', bbox, 'zones', len(zones))

json.dump(fps, open(os.path.join(ROOT, 'scripts', 'lib_inventory.json'), 'w'), indent=2)
