"""Complete electrical circuit definitions for InkMate mainboard & dock.
References use standard KiCad prefix+number convention. Footprints from InkMate self-contained lib.
"""
import os
import sys
import json
from collections import Counter, defaultdict

sys.path.insert(0, r'D:/prowork/2026-12-29-20-39-26/scripts')
from kisexp import parse_sexp, children

ROOT = r'D:/prowork/2026-12-29-20-39-26'
sys.path.insert(0, os.path.join(ROOT, 'hardware'))
import inkmate_params as P

# Footprint strings (with InkMate: prefix)
FP_R = 'InkMate:R_0805_2012Metric_Pad1.20x1.40mm_HandSolder'
FP_C = 'InkMate:C_0805_2012Metric_Pad1.18x1.45mm_HandSolder'
FP_LED = 'InkMate:LED_D3.0mm'
FP_SMA = 'InkMate:D_SMA_Handsoldering'
FP_SOD123 = 'InkMate:D_SOD-123'
FP_SOT23 = 'InkMate:SOT-23_Handsoldering'
FP_SOT23_5 = 'InkMate:SOT-23-5_HandSoldering'
FP_SOT23_6 = 'InkMate:SOT-23-6_Handsoldering'
FP_SOIC16 = 'InkMate:SOIC-16_3.9x9.9mm_P1.27mm'
FP_TP4056 = 'InkMate:SOIC-8-1EP_3.9x4.9mm_P1.27mm_EP2.41x3.3mm'
FP_ESP32 = 'InkMate:ESP32-S3-WROOM-1'
FP_SWPUSH = 'InkMate:SW_PUSH_6mm'
FP_USBC = 'InkMate:USB_C_Receptacle_HRO_TYPE-C-31-M-12'
FP_JSTBAT = 'InkMate:JST_PH_S2B-PH-K_1x02_P2.00mm_Horizontal'
FP_HDR4H = 'InkMate:PinHeader_1x04_P2.54mm_Horizontal'
FP_HDR3V = 'InkMate:PinHeader_1x03_P2.54mm_Vertical'
FP_SS12 = 'InkMate:SW_SS12D00G3'
FP_EC11 = 'InkMate:EC11_Vert_Switch_5P'
FP_TF = 'InkMate:TF_HYC77_TF09_200'
FP_BUZ = 'InkMate:Buzzer_HNB09A03'
FP_POGO = 'InkMate:Pogo_YZ71315090P'
FP_WIRE = 'InkMate:WirePad_D1.0'
FP_JMIC = 'InkMate:J_MIC_1x07_P2.54mm_Pads'
FP_NPTH22 = 'InkMate:NPTH_Hole_2.2'
FP_NPTH25 = 'InkMate:NPTH_Hole_2.5'
FP_NPTH60 = 'InkMate:NPTH_Hole_6.0'


def _load_sym_pinmaps():
    tree = parse_sexp(open(P.SYM_LIB, encoding='utf-8').read())
    from sch_gen import extract_pin_map
    m = {}
    for s in children(tree, 'symbol'):
        lid = str(s[1])
        short = lid.split(':', 1)[1] if ':' in lid else lid
        m[short] = extract_pin_map(s)
    return m


PINMAPS = _load_sym_pinmaps()


class CircuitBuilder:
    def __init__(self):
        self.comps = []
        self.counters = defaultdict(int)
        self.net_pins = defaultdict(list)  # net -> list of (ref, pin_num)

    def _next_ref(self, prefix):
        self.counters[prefix] += 1
        return f'{prefix}{self.counters[prefix]}'

    def add(self, ref, short, value, fp, pin_nets, place=None, group='misc', lcsc='', mpn='', note=''):
        import re
        if ref is not None:
            m = re.match(r'^([A-Za-z#]+)(\d+)$', ref)
            if m:
                self.counters[m.group(1)] = max(self.counters[m.group(1)], int(m.group(2)))
        if ref is None:
            if short.startswith('Conn'):
                prefix = 'J'
            elif short == 'MountingHole':
                prefix = 'MH'
            else:
                prefix = {'R': 'R', 'C': 'C', 'LED': 'LED', 'MMBT3904': 'Q', 'AO3401A': 'Q', 'SS14': 'D', '1N4148W': 'D'}.get(short, short)
            ref = self._next_ref(prefix)
        pm = PINMAPS[short]
        clean_pins = {}
        for k, v in pin_nets.items():
            ks = str(k)
            assert ks in pm, f'{ref} ({short}): invalid pin number {ks} (valid {list(pm.keys())})'
            clean_pins[ks] = v
        # unlisted pins default to NC (None)
        for pk in pm:
            clean_pins.setdefault(pk, None)
        # record net pin counts (count physical unique pin numbers)
        for pk, net in clean_pins.items():
            if net is not None and net != 'NC':
                self.net_pins[net].append((ref, pk, pm[pk][3], pm[pk][2]))
        c = {'ref': ref, 'short': short, 'value': value, 'fp': fp, 'pin_nets': clean_pins,
             'place': place, 'group': group, 'lcsc': lcsc, 'mpn': mpn, 'note': note}
        self.comps.append(c)
        return ref

    def r(self, value, n1, n2, lcsc='C17168', mpn='0805W8J0103T5E', note='', group='passive'):
        # default lcsc generic 0805 resistor code placeholder overridden by exact table in BOM builder
        return self.add(None, 'R', value, FP_R, {'1': n1, '2': n2}, group=group, lcsc=lcsc, mpn=mpn, note=note or value)

    def c(self, value, n1, n2='GND', group='passive', note=''):
        return self.add(None, 'C', value, FP_C, {'1': n1, '2': n2}, group=group, note=note or value)

    def npth(self, ref, place, fp):
        self.add(ref, 'MountingHole', 'NPTH', fp, {}, place=(place[0], place[1], 0), group='mech')


def build_mainboard():
    b = CircuitBuilder()
    L = P.LAYOUT

    def place_of(key):
        d = L[key]
        return (d['ox'], d['oy'], d['deg'])

    # ---- U1: ESP32-S3-WROOM-1 ----
    # map symbol pin NAME -> pin numbers, then assign by name
    pm_esp = PINMAPS['ESP32-S3-WROOM-1']
    name_to_nums = defaultdict(list)
    for num, (x, y, pname, et, ang) in pm_esp.items():
        name_to_nums[pname].append(num)

    esp_by_name = {
        'GND': 'GND', '3V3': '+3V3', 'EN': 'EN', 'IO0': 'IO0',
        'TXD0': 'UART_TX', 'RXD0': 'UART_RX',
        'IO11': 'EPD_MOSI', 'IO12': 'EPD_SCK', 'IO10': 'EPD_CS', 'IO9': 'EPD_DC', 'IO8': 'EPD_RST', 'IO7': 'EPD_BUSY',
        'IO13': 'SD_CLK', 'IO14': 'SD_CMD', 'IO15': 'SD_D0', 'IO21': 'SD_CD',
        'IO4': 'MIC_SCK', 'IO5': 'MIC_WS', 'IO6': 'MIC_SD',
        'IO17': 'ENC_A', 'IO18': 'ENC_B', 'IO2': 'ENC_SW',
        'IO47': 'REC_KEY', 'IO48': 'LED_REC_IO', 'IO38': 'BUZ_PWM',
        'IO39': 'CHRG_SNS', 'IO40': 'STDBY_SNS', 'IO41': 'USB_DET', 'IO1': 'VBAT_ADC',
        'IO16': 'TP_IO16', 'IO42': 'TP_IO42',
        # explicit NC pins
        'IO3': None, 'IO45': None, 'IO46': None, 'IO35': None, 'IO36': None, 'IO37': None,
        'USB_D-': None, 'USB_D+': None,
    }
    esp_pins = {}
    for nm, net in esp_by_name.items():
        assert nm in name_to_nums, f'ESP symbol has no pin named {nm}: {list(name_to_nums.keys())}'
        for pn in name_to_nums[nm]:
            esp_pins[pn] = net
    # assert all ESP pins covered
    assert set(esp_pins.keys()) == set(pm_esp.keys()), f'ESP uncovered pins: {set(pm_esp.keys()) - set(esp_pins.keys())}'
    b.add('U1', 'ESP32-S3-WROOM-1', 'ESP32-S3-WROOM-1-N8R8', FP_ESP32, esp_pins, place=place_of('ESP32'),
          group='mcu', lcsc='C2913201', mpn='ESP32-S3-WROOM-1-N8R8', note='8MB Flash+8MB PSRAM，天线朝禁布区外侧')

    # ---- CH340C & auto download (group usb) ----
    b.add('U2', 'CH340C', 'CH340C', FP_SOIC16, {
        '1': 'GND', '2': 'UART_RX', '3': 'UART_TX', '4': 'V3_NODE', '5': 'CH340_DP', '6': 'CH340_DM',
        '7': None, '8': None, '9': None, '10': None, '11': None, '12': None,
        '13': 'DTR_N', '14': 'RTS_N', '15': None, '16': '+3V3',
    }, group='usb', lcsc='C84681', mpn='CH340C', note='内置3.3V晶振免晶振，VCC=3.3V')

    # R_V3 0 ohm between +3V3 and V3_NODE (isolates V3 power_out pin type from LDO power_out)
    b.r('0R', '+3V3', 'V3_NODE', note='0Ω跳线电阻 0805', group='usb')
    b.c('100nF', '+3V3', 'GND', group='usb', note='CH340C VCC去耦')
    b.c('100nF', 'V3_NODE', 'GND', group='usb', note='CH340C V3去耦')

    # USB ESD USBLC6-2SC6 U5
    b.add('U5', 'USBLC6-2SC6', 'USBLC6-2SC6', FP_SOT23_6, {
        '1': 'USB_DP_RAW', '6': 'USB_DP_RAW', '3': 'USB_DM_RAW', '4': 'USB_DM_RAW', '2': 'GND', '5': '5V_IN',
    }, group='usb', lcsc='C2842931', mpn='USBLC6-2SC6', note='USB D+/D- ESD保护')
    b.r('22R', 'USB_DP_RAW', 'CH340_DP', note='USB D+串联22Ω', group='usb')
    b.r('22R', 'USB_DM_RAW', 'CH340_DM', note='USB D-串联22Ω', group='usb')

    # NPN auto-download transistors Q3 (Q_EN), Q4 (Q_IO0)
    b.add('Q3', 'MMBT3904', 'MMBT3904', FP_SOT23, {'1': 'EN_QB', '2': 'RTS_N', '3': 'EN'}, group='usb', note='EN复位三极管')
    b.add('Q4', 'MMBT3904', 'MMBT3904', FP_SOT23, {'1': 'IO0_QB', '2': 'DTR_N', '3': 'IO0'}, group='usb', note='IO0下载三极管')
    b.r('10k', 'DTR_N', 'EN_QB', note='DTR->Q_EN基极电阻', group='usb')
    b.r('10k', 'RTS_N', 'IO0_QB', note='RTS->Q_IO0基极电阻', group='usb')
    b.r('10k', '+3V3', 'EN', note='EN上拉10k', group='mcu')
    b.r('10k', '+3V3', 'IO0', note='IO0上拉10k', group='mcu')
    b.c('1uF', 'EN', 'GND', group='mcu', note='EN复位延时电容1uF')

    # J4 BOOT 3P vertical header (fixed)
    b.add('J4', 'Conn_01x03', 'EN-GND-IO0', FP_HDR3V, {'1': 'EN', '2': 'GND', '3': 'IO0'},
          place=place_of('J_BOOT'), group='mech', lcsc='C124378', mpn='2.54mm 1x3P 直针', note='救砖下载排针 EN/GND/IO0')

    # ---- Power / Charge / Load-share (group power) ----
    # Q1 Q_REV AO3401A: G=1->GND, S=2->5V_IN, D=3->5V_DOCK
    b.add('Q1', 'AO3401A', 'AO3401A', FP_SOT23, {'1': 'GND', '2': '5V_IN', '3': '5V_DOCK'}, group='power', note='5V输入防反接PMOS')
    # U3 TP4056
    b.add('U3', 'TP4056', 'TP4056-42-ESOP8', FP_TP4056, {
        '1': 'GND', '2': 'TP_PROG', '3': 'GND', '4': '5V_IN', '5': 'BAT_RAW',
        '6': 'STDBY_RAW', '7': 'CHRG_RAW', '8': '5V_IN', '9': 'GND',
    }, group='power', lcsc='C16581', mpn='TP4056-42-ESOP8', note='500mA锂电充电IC(ESOP8)')
    b.r('2.4k', 'TP_PROG', 'GND', note='TP4056 PROG限流电阻2.4kΩ(500mA)', group='power')

    # Charge LED & sense network
    b.add('LED2', 'LED', 'LED红-充电', FP_LED, {'1': 'CHRG_RAW', '2': 'LED_CHG_A'},
          place=place_of('LED_CHG'), group='power', note='充电红灯 Ø3mm 长腿正极对A焊盘')
    b.add(None, 'R', '1k', FP_R, {'1': '5V_IN', '2': 'LED_CHG_A'}, group='power')
    b.add('LED3', 'LED', 'LED绿-充满', FP_LED, {'1': 'STDBY_RAW', '2': 'LED_FULL_A'},
          place=place_of('LED_FULL'), group='power', note='充满绿灯 Ø3mm')
    b.add(None, 'R', '1k', FP_R, {'1': '5V_IN', '2': 'LED_FULL_A'}, group='power')
    # sense resistors with explicit refs via add
    b.add(None, 'R', '1k', FP_R, {'1': 'CHRG_RAW', '2': 'CHRG_SNS'}, group='power', note='CHRG采样隔离1k')
    b.add(None, 'R', '47k', FP_R, {'1': '+3V3', '2': 'CHRG_SNS'}, group='power', note='CHRG采样上拉47k')
    b.add(None, 'R', '1k', FP_R, {'1': 'STDBY_RAW', '2': 'STDBY_SNS'}, group='power', note='STDBY采样隔离1k')
    b.add(None, 'R', '47k', FP_R, {'1': '+3V3', '2': 'STDBY_SNS'}, group='power', note='STDBY采样上拉47k')

    # Load sharing Q2 AO3401A + D1 SS14
    b.add('Q2', 'AO3401A', 'AO3401A', FP_SOT23, {'1': '5V_IN', '2': 'VSYS', '3': 'VBAT'}, group='power', note='负载共享PMOS')
    b.add(None, 'R', '100k', FP_R, {'1': '5V_IN', '2': 'GND'}, group='power', note='Q2栅极下拉100k')
    b.add('D1', 'SS14', 'SS14', FP_SMA, {'1': 'VSYS', '2': '5V_IN'}, group='power', note='负载共享肖特基二极管 A接5V_IN K接VSYS')
    b.c('10uF', 'VBAT', 'GND', group='power', note='VBAT电容10uF')
    b.c('10uF', 'VSYS', 'GND', group='power', note='VSYS电容10uF')
    b.c('100nF', 'VSYS', 'GND', group='power', note='VSYS高频去耦100nF')
    b.c('10uF', '5V_IN', 'GND', group='power', note='5V_IN输入电容10uF')
    b.c('100nF', '5V_IN', 'GND', group='power', note='5V_IN高频去耦100nF')

    # LDO U4 ME6211C33M5: 1 VIN, 2 GND, 3 CE, 4 NC, 5 VOUT
    b.add('U4', 'ME6211C33M5', 'ME6211C33M5', FP_SOT23_5, {
        '1': 'VSYS', '2': 'GND', '3': 'VSYS', '4': None, '5': '+3V3',
    }, group='power', lcsc='C82942', mpn='ME6211C33M5', note='3.3V LDO（禁换AMS1117）')
    b.c('10uF', 'VSYS', 'GND', group='power', note='LDO输入电容10uF')
    b.c('100nF', 'VSYS', 'GND', group='power', note='LDO输入去耦100nF')
    b.c('10uF', '+3V3', 'GND', group='power', note='LDO输出电容10uF')
    b.c('100nF', '+3V3', 'GND', group='power', note='LDO输出去耦100nF')

    # Battery JST socket J5 (fixed) & switch SW1 (fixed)
    b.add('J5', 'Conn_01x02', 'BAT-PH2.0', FP_JSTBAT, {'1': 'BAT_RAW', '2': 'GND'},
          place=place_of('J_BAT'), group='power', lcsc='C265488', mpn='PH2.0卧式插座2P', note='电池插座：1脚BAT+(红线)、2脚GND')
    b.add('SW1', 'SW_SPDT', 'SS-12D00-G3', FP_SS12, {'2': 'BAT_RAW', '1': 'VBAT', '3': None},
          place=(-45.8, 17.0, -90), group='power', lcsc='C22355741', mpn='SS-12D00-G3', note='左侧电源拨动开关，中间脚COM=pin2')

    # Battery voltage divider + USB detect
    b.add(None, 'R', '100k', FP_R, {'1': 'VBAT', '2': 'VBAT_ADC'}, group='power', note='电池分压R1 100k')
    b.add(None, 'R', '100k', FP_R, {'1': 'VBAT_ADC', '2': 'GND'}, group='power', note='电池分压R2 100k')
    b.c('100nF', 'VBAT_ADC', 'GND', group='power', note='电池ADC滤波100nF')
    b.add(None, 'R', '47k', FP_R, {'1': '5V_IN', '2': 'USB_DET'}, group='power', note='5V在位检测上分压47k')
    b.add(None, 'R', '68k', FP_R, {'1': 'USB_DET', '2': 'GND'}, group='power', note='5V在位检测下分压68k')
    b.c('100nF', 'USB_DET', 'GND', group='power', note='USB_DET滤波100nF')

    # ---- EPD header J1 (pins 1..4) & J2 (pins 5..8) ----
    b.add('J1', 'Conn_01x04', 'EPD 1-4', FP_HDR4H, {'1': '+3V3', '2': 'GND', '3': 'EPD_MOSI', '4': 'EPD_SCK'},
          place=place_of('EP1'), group='mech', note='墨水屏杜邦排针组1（丝印 P1.1~P1.4）')
    b.add('J2', 'Conn_01x04', 'EPD 5-8', FP_HDR4H, {'1': 'EPD_CS', '2': 'EPD_DC', '3': 'EPD_RST', '4': 'EPD_BUSY'},
          place=place_of('EP2'), group='mech', note='墨水屏杜邦排针组2（丝印 P1.5~P1.8）')
    b.c('10uF', '+3V3', 'GND', group='mcu', note='墨水屏供电峰值去耦10uF')

    # ---- TF card socket J6 (fixed) ----
    b.add('J6', 'TF_HYC77', 'HYC77-TF09-200', FP_TF, {
        '1': None, '2': 'SD_DAT3', '3': 'SD_CMD', '4': '+3V3', '5': 'SD_CLK', '6': 'GND',
        '7': 'SD_D0', '8': None, 'Cd': 'SD_CD', '9': 'GND', '10': 'GND',
    }, place=place_of('TF'), group='tf', lcsc='C341092', mpn='HYC77-TF09-200', note='microSD Push-Push自锁卡座 32GB卡槽')
    b.add(None, 'R', '10k', FP_R, {'1': '+3V3', '2': 'SD_DAT3'}, group='tf', note='TF DAT3上拉10k防误进SPI')
    b.add(None, 'R', '10k', FP_R, {'1': '+3V3', '2': 'SD_CMD'}, group='tf', note='TF CMD上拉10k')
    b.add(None, 'R', '10k', FP_R, {'1': '+3V3', '2': 'SD_D0'}, group='tf', note='TF D0上拉10k')
    b.add(None, 'R', '10k', FP_R, {'1': '+3V3', '2': 'SD_CD'}, group='tf', note='TF CD上拉10k')
    b.c('10uF', '+3V3', 'GND', group='tf', note='TF卡供电去耦10uF')
    b.c('100nF', '+3V3', 'GND', group='tf', note='TF卡供电去耦100nF')

    # ---- MIC solder pad row J3 ----
    b.add('J3', 'Conn_01x07', 'INMP441焊盘组', FP_JMIC,
          {'1': '+3V3', '2': 'GND', '3': 'MIC_SCK', '4': 'MIC_WS', '5': 'MIC_SD', '6': 'GND', '7': 'GND'},
          place=(L['J_MIC']['ox'], L['J_MIC']['oy'], L['J_MIC']['deg']), group='mic', note='INMP441连线焊盘：VDD,G,SCK,WS,SD,L/R,G')
    b.c('100nF', '+3V3', 'GND', group='mic', note='麦克风电源去耦100nF')

    # ---- EC11 encoder ----
    b.add('ENC1', 'EC11_5P', 'EC11-L20', FP_EC11, {'1': 'ENC_A', '2': 'GND', '3': 'ENC_B', '4': 'ENC_SW', '5': 'GND'},
          place=place_of('EC11'), group='hmi', note='EC11编码器 套筒长10mm/柄长20mm 带按压开关')
    for net in ('ENC_A', 'ENC_B', 'ENC_SW'):
        b.add(None, 'R', '10k', FP_R, {'1': '+3V3', '2': net}, group='hmi', note=f'{net}上拉10k')
        b.c('10nF', net, 'GND', group='hmi', note=f'{net}消抖电容10nF')

    # ---- Record button & LED ----
    b.add('SW2', 'SW_Push', 'REC-6x6', FP_SWPUSH, {'1': 'REC_KEY', '2': 'GND'},
          place=(42.75, -23.25, 90), group='hmi', note='右上角录音按键 6x6mm 四脚轻触')
    b.add(None, 'R', '10k', FP_R, {'1': '+3V3', '2': 'REC_KEY'}, group='hmi', note='录音键上拉10k')
    b.c('10nF', 'REC_KEY', 'GND', group='hmi', note='录音键消抖10nF')
    b.add('LED1', 'LED', 'LED红-录音状态', FP_LED, {'1': 'GND', '2': 'LED_REC_A'},
          place=(32.0, -30.0, 0), group='hmi', note='录音状态红灯 Ø3mm')
    b.add(None, 'R', '330R', FP_R, {'1': 'LED_REC_IO', '2': 'LED_REC_A'}, group='hmi', note='录音LED限流330Ω')

    # ---- Buzzer & driver ----
    b.add('BZ1', 'Buzzer', 'HNB09A03', FP_BUZ, {'1': '+3V3', '2': 'BUZ_NEG'},
          place=place_of('BUZ'), group='hmi', lcsc='C96102', mpn='HNB09A03', note='3V有源电磁蜂鸣器 脚距5mm')
    b.add('Q5', 'MMBT3904', 'MMBT3904', FP_SOT23, {'1': 'BUZ_B', '2': 'GND', '3': 'BUZ_NEG'}, group='hmi', note='蜂鸣器驱动NPN')
    b.add(None, 'R', '1k', FP_R, {'1': 'BUZ_PWM', '2': 'BUZ_B'}, group='hmi', note='蜂鸣器基极限流1k')
    b.add('D2', '1N4148W', '1N4148W', FP_SOD123, {'1': '+3V3', '2': 'BUZ_NEG'}, group='hmi', note='蜂鸣器续流二极管 K接+3V3 A接BUZ_NEG')

    # ESP32 decoupling
    b.c('10uF', '+3V3', 'GND', group='mcu', note='ESP32供电去耦10uF')
    b.c('100nF', '+3V3', 'GND', group='mcu', note='ESP32高频去耦100nF')

    # Back contact wire pads J7..J10 & Test pads TP1/TP2
    wire_pos = {net: pos for net, pos in L['wire_pad_nets']}
    for net, val in [('5V_DOCK', '5V触点'), ('GND', 'GND触点'), ('USB_DP_RAW', 'D+触点'), ('USB_DM_RAW', 'D-触点')]:
        pos = wire_pos[net]
        b.add(None, 'Conn_01x01', val, FP_WIRE, {'1': net}, place=(pos[0], pos[1], 0), group='mech', note='后壳触点焊线孔 Ø1.0')
    tpos = {k: v for k, v in L['test_pad_nets']}
    b.add('TP1', 'Conn_01x01', 'IO16测试点', FP_WIRE, {'1': 'TP_IO16'}, place=(tpos['TP_IO16'][0], tpos['TP_IO16'][1], 0), group='mech', note='IO16测试焊盘')
    b.add('TP2', 'Conn_01x01', 'IO42测试点', FP_WIRE, {'1': 'TP_IO42'}, place=(tpos['TP_IO42'][0], tpos['TP_IO42'][1], 0), group='mech', note='IO42测试焊盘')

    # Mechanical NPTH mounting holes: 4 M2 (2.2mm) + 2 standoff (6.0mm)
    for pos in L['mount_holes_m2']:
        b.npth(None, (pos[0], pos[1]), FP_NPTH22)
    # fix refs for MountingHole prefix MH
    # npth used prefix from short? Our add used prefix short.split('_')[0] -> MountingHole -> ref MountingHole1! Fix below.
    for c in b.comps:
        if c['short'] == 'MountingHole':
            pass
    # rename MountingHoleN -> MH N sequential
    mh_n = 0
    for c in b.comps:
        if c['short'] == 'MountingHole':
            mh_n += 1
            c['ref'] = f'MH{mh_n}'
    for hx, hy, _ in P.STANDOFF_NPTH_K:
        b.add(None, 'MountingHole', 'NPTH6', FP_NPTH60, {}, place=(hx, hy, 0), group='mech', note='屏幕铜柱避让孔Ø6')
        mh_n += 1
        b.comps[-1]['ref'] = f'MH{mh_n}'

    # apply precomputed IC anchor positions if available
    anchor_path = os.path.join(ROOT, 'scripts/manual_ic_anchors.json')
    if os.path.exists(anchor_path):
        anchors = json.load(open(anchor_path, encoding='utf-8'))
        for c in b.comps:
            if c['ref'] in anchors:
                c['place'] = tuple(anchors[c['ref']])
    return b.comps


def build_dock():
    b = CircuitBuilder()
    # USB-C 16P J1 at (u=0, v=+21.0), deg=0 (KiCad local of dock board)
    b.add('J1', 'USB_C_16P', 'TYPE-C-31-M-12', FP_USBC, {
        'A1': 'GND', 'A12': 'GND', 'B1': 'GND', 'B12': 'GND', 'S1': 'GND',
        'A4': '5V_DOCK', 'A9': '5V_DOCK', 'B4': '5V_DOCK', 'B9': '5V_DOCK',
        'A5': 'CC1', 'B5': 'CC2',
        'A6': 'USB_DP', 'B6': 'USB_DP', 'A7': 'USB_DM', 'B7': 'USB_DM',
        'A8': None, 'B8': None,
    }, place=(0.0, 21.0, 0), group='dock', lcsc='C165948', mpn='TYPE-C-31-M-12', note='韩国韩荣16P母座，5.1k下拉不可省')

    b.add(None, 'R', '5.1k', FP_R, {'1': 'CC1', '2': 'GND'}, group='dock', note='CC1下拉电阻5.1kΩ')
    b.add(None, 'R', '5.1k', FP_R, {'1': 'CC2', '2': 'GND'}, group='dock', note='CC2下拉电阻5.1kΩ')
    b.add('U1', 'USBLC6-2SC6', 'USBLC6-2SC6', FP_SOT23_6, {
        '1': 'USB_DP', '6': 'USB_DP', '3': 'USB_DM', '4': 'USB_DM', '2': 'GND', '5': '5V_DOCK',
    }, group='dock', lcsc='C2842931', mpn='USBLC6-2SC6', note='底座USB数据ESD保护')

    # 4 Pogo pins at u=-12,-4,4,12 v=-18.5
    pogo_nets = [('5V_DOCK', -12.0), ('GND', -4.0), ('USB_DP', 4.0), ('USB_DM', 12.0)]
    for net, u in pogo_nets:
        b.add(None, 'Conn_01x01', f'Pogo-{net}', FP_POGO, {'1': net}, place=(u, -18.5, 0), group='mech', note=f'弹簧顶针孔 {net} (C55111288)')
    # 4 fallback 2.54mm wire pads along bottom area: u from -12 to -4? Place at u=-18,-15.46... choose u=-10.16, -7.62, -5.08, -2.54 at v=+28? Check USB-C at v=21 body up to v~24.6 -> put fallback row at v=-5.0 (middle free area of board) u=-12.7,-10.16,-7.62,-5.08 or centered u=-3.81,-1.27,1.27,3.81
    for i, net in enumerate(['5V_DOCK', 'GND', 'USB_DP', 'USB_DM']):
        u = -3.81 + i * 2.54
        b.add(None, 'Conn_01x01', f'焊线兜底-{net}', FP_WIRE, {'1': net}, place=(round(u, 3), 6.0, 0), group='mech', note=f'USB-C直焊兜底孔 {net}')

    # 4 NPTH mounting holes 2.5mm for M2.5 self-tapping screws
    mh_n = 0
    for u, v in [(-24.0, -30.0), (24.0, -30.0), (-24.0, 22.0), (24.0, 22.0)]:
        mh_n += 1
        b.add(f'MH{mh_n}', 'MountingHole', 'NPTH2.5', FP_NPTH25, {}, place=(u, v, 0), group='mech', note='底座安装NPTH孔Ø2.5')

    return b.comps


def verify_circuits():
    for name, comps in [('mainboard', build_mainboard()), ('dock', build_dock())]:
        net_count = Counter()
        net_pin_types = defaultdict(list)
        refs = set()
        for c in comps:
            assert c['ref'] not in refs, f'duplicate ref {c["ref"]} in {name}'
            refs.add(c['ref'])
            for pn, net in c['pin_nets'].items():
                if net is not None:
                    net_count[net] += 1
                    net_pin_types[net].append((c['ref'], pn, PINMAPS[c['short']][pn][3]))
        one_pin_nets = [n for n, k in net_count.items() if k == 1]
        print(f'[{name}] components={len(comps)}, nets={len(net_count)}, single-pin nets={one_pin_nets}')
        if one_pin_nets:
            print('  details:', {n: net_pin_types[n] for n in one_pin_nets})
    return True


if __name__ == '__main__':
    verify_circuits()
