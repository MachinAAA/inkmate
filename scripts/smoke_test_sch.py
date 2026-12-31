import os, json, shutil
import sys
sys.path.insert(0, os.path.dirname(__file__))
from sch_gen import SchematicBuilder

ROOT = r'D:/prowork/2026-12-29-20-39-26'
d = os.path.join(ROOT, '.research/sch_smoke')
os.makedirs(d, exist_ok=True)

# project files
proj = os.path.join(ROOT, '.tools/kicad/share/kicad/demos/custom_pads_test/custom_pads_test.kicad_pro')
pj = json.load(open(proj, encoding='utf-8'))
pj['sheets'] = []
pj['name'] = 'smoke'
json.dump(pj, open(os.path.join(d, 'smoke.kicad_pro'), 'w', encoding='utf-8'), indent=2)
for fn in ('sym-lib-table', 'fp-lib-table'):
    shutil.copyfile(os.path.join(ROOT, 'hardware/mainboard', fn), os.path.join(d, fn))

sb = SchematicBuilder('smoke', 'Smoke Test')
# R1 from +3V3 to NET_A, C1 from NET_A to GND, LED1 from NET_A to GND? just test nets
sb.add_component('R1', 'R', '10k', 'InkMate:R_0805_2012Metric_Pad1.20x1.40mm_HandSolder', 60.0, 60.0, {'1': '+3V3', '2': 'NET_A'})
sb.add_component('C1', 'C', '100nF', 'InkMate:C_0805_2012Metric_Pad1.18x1.45mm_HandSolder', 80.0, 60.0, {'1': 'NET_A', '2': 'GND'})
# CH340C with VCC->+3V3, V3->V3_NODE, GND->GND, TXD->UART_RX, RXD->UART_TX, NC pins 7,8,15 omitted(no_connect type), 9..12 None
ch_pins = {'1': 'GND', '2': 'UART_RX', '3': 'UART_TX', '4': 'V3_NODE', '5': 'USB_DP', '6': 'USB_DM',
           '7': None, '8': None, '9': None, '10': None, '11': None, '12': None, '13': 'DTR_N', '14': 'RTS_N', '15': None, '16': '+3V3'}
sb.add_component('U2', 'CH340C', 'CH340C', 'InkMate:SOIC-16_3.9x9.9mm_P1.27mm', 130.0, 80.0, ch_pins)
# USB_C symbol to test stacked pins A1/A12/B1/B12 (all at same pos with net GND)
usb_pins = {'A1': 'GND', 'A12': 'GND', 'B1': 'GND', 'B12': 'GND',
            'A4': '5V_IN', 'A9': '5V_IN', 'B4': '5V_IN', 'B9': '5V_IN',
            'A5': 'CC1', 'B5': 'CC2', 'A6': 'D_P', 'B6': 'D_P', 'A7': 'D_M', 'B7': 'D_M',
            'A8': None, 'B8': None, 'S1': 'GND'}
sb.add_component('J1', 'USB_C_16P', 'USB-C-16P', 'InkMate:USB_C_Receptacle_HRO_TYPE-C-31-M-12', 220.0, 80.0, usb_pins)

sb.add_power('GND', 40.0, 50.0)
sb.add_power('+3V3', 50.0, 50.0)
for rail, (fx, fy) in [('GND', (45, 40)), ('+3V3', (55, 40)), ('5V_IN', (65, 40)), ('V3_NODE', (75, 40))]:
    sb.add_power('PWR_FLAG', fx, fy, net_for_pwrflag=rail)

sb.add_text(40, 25, 'Smoke Test InkMate Libraries')
path = os.path.join(d, 'smoke.kicad_sch')
sb.save(path)
print('Saved smoke.kicad_sch, size', os.path.getsize(path))
