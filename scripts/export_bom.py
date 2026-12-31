"""Generate verified BOM CSVs for mainboard, dock, and complete set purchasing list.
All LCSC codes verified via LCSC detail JSON/pages (model & package checked).
"""
import csv
import json
import os
import sys
from collections import defaultdict

ROOT = r'D:/prowork/2026-12-29-20-39-26'
sys.path.insert(0, os.path.join(ROOT, 'scripts'))
import circuit_def as cd

USD_TO_CNY = 7.2

# Verified LCSC info: code -> (model, package, usd_price_at_moq, moq)
ver = json.load(open(os.path.join(ROOT, 'scripts/lcsc_candidates_verified.json'), encoding='utf-8'))

def lcsc_price_info(code):
    if code in ver and ver[code]:
        v = ver[code]
        p = float((v['prices'] or [{}])[0].get('productPrice') or 0) * USD_TO_CNY
        moq = int(v.get('min_buy') or 1)
        return v['model'], v['package'], round(p, 4), moq
    # codes verified separately below
    extra = {
        'C27834': ('0805W8F5101T5E', '0805', round(0.0027 * 7.2, 4), 100),
        'C17630': ('0805W8F3300T5E', '0805', round(0.0029 * 7.2, 4), 100),
        'C149504': ('0805W8F1003T5E', '0805', round(0.006 * 7.2, 4), 100),
        'C17526': ('0805W8F2401T5E', '0805', round(0.0033 * 7.2, 4), 100),
        'C2895470': ('XL-302SURD', '插件,D=3mm', round(0.027 * 7.2, 4), 20),
        'C2895468': ('XL-302SYGC', '插件,D=3mm', round(0.0326 * 7.2, 4), 20),
        'C124376': ('B-2100S03P-A110', '插件,P=2.54mm 直针 3P', round(0.045 * 7.2, 4), 20),
        'C124377': ('B-2100S40P-A110', '插件,P=2.54mm 直针 40P', 0.25, 5),
    }
    if code in extra:
        return extra[code]
    raise KeyError(f'Missing verified code {code}')


# Map component category to verified LCSC code & purchase notes / alternatives
def resolve_entry(c):
    fp_short = c['fp'].split(':')[1]
    val = str(c['value'])
    ref = c['ref']
    group = c.get('group', '')

    # Exclude pure bare board features (wire pads, test pads, NPTH holes) from buyable BOM
    if fp_short.startswith('WirePad') or fp_short.startswith('NPTH') or fp_short == 'MountingHole' or fp_short == 'J_MIC_1x07_P2.54mm_Pads':
        return None

    if ref in ('J1', 'J2') and fp_short.startswith('PinHeader_1x04'):
        return {
            'cat': '接插件', 'name': '1x4P 2.54mm 弯针排针（屏幕接口 J1/J2 可选）', 'mpn': '2.54-1x4P-RightAngle', 'pkg': '2.54mm 弯插 4P',
            'lcsc': '通用国产件（见采购说明）', 'moq': 1, 'unit_price': 0.4,
            'note': 'J1(EPD 1~4)/J2(EPD 5~8) 各 1 根 4P 弯针；也可不焊排针，直接把屏幕排线 8 个独立 1P 杜邦头插孔位或细线焊接到 J1/J2',
            'alt': f'立创直排针整排 C124377（B-2100S40P-A110，40P）剪下 4P；或直接细软导线焊接省略排针'
        }

    # Resistors
    if fp_short.startswith('R_0805'):
        rmap = {
            '10k': ('C17414', '10kΩ 0805 ±1%（上拉/分压通用）'),
            '1k': ('C17513', '1kΩ 0805 ±1%（充电指示/基极限流）'),
            '47k': ('C17713', '47kΩ 0805 ±1%（TP4056 状态上拉）'),
            '68k': ('C17801', '68kΩ 0805 ±1%（USB_DET 分压）'),
            '100k': ('C149504', '100kΩ 0805 ±1%（VBAT 分压/栅极下拉）'),
            '2.4k': ('C17526', '2.4kΩ 0805 ±1%（TP4056 PROG 充电电流设定 500mA）'),
            '5.1k': ('C27834', '5.1kΩ 0805 ±1%（USB-C CC1/CC2 下拉，仅底座需要）'),
            '330R': ('C17630', '330Ω 0805 ±1%（录音红灯限流）'),
            '22R': ('C25295', '22Ω 0805 ±5%（USB D+/D- 串联阻抗匹配，可用 22R±1% 替代）'),
            '0R': ('C17477', '0Ω 0805 跳线电阻（CH340C V3 隔离用）'),
        }
        code, note = rmap[val]
        mpn, pkg, p, moq = lcsc_price_info(code)
        return {'cat': '贴片电阻', 'name': f'贴片电阻 {val} 0805', 'mpn': mpn, 'pkg': pkg, 'lcsc': code, 'moq': moq, 'unit_price': p, 'note': note,
                'alt': f'任意品牌 0805 同阻值（±1% 或 ±5%）厚膜电阻均可，不同阻值不混用'}

    # Capacitors
    if fp_short.startswith('C_0805'):
        cmap = {
            '100nF': ('C49678', '100nF X7R 0805 去耦电容（数量最多，建议买 50~100 颗）'),
            '10uF': ('C15850', '10uF 0805（注意额定电压需 ≥16V，推荐 25V X7R/X5R）'),
            '10nF': ('C84715', '10nF X7R 0805 消抖电容'),
            '1uF': ('C28323', '1uF X7R 0805 电容（EN 复位延时）'),
        }
        code, note = cmap[val]
        mpn, pkg, p, moq = lcsc_price_info(code)
        return {'cat': '贴片电容', 'name': f'贴片电容 {val} 0805', 'mpn': mpn, 'pkg': pkg, 'lcsc': code, 'moq': moq, 'unit_price': p, 'note': note,
                'alt': f'任意品牌 0805 {val} X7R/X5R 电容（耐压≥16V，100nF/10nF≥50V）均可直接平替'}

    # ICs / semiconductors / diodes
    icmap = {
        'ESP32-S3-WROOM-1-N8R8': ('C2913201', 'ESP32-S3-WROOM-1-N8R8（8MB Flash + 8MB PSRAM N8R8，别买 N16R8/N4 错型号）', '模组为邮票孔贴片，先焊模组再焊周边；不可用手焊替代 2.54 排针 ESP32 开发板'),
        'CH340C': ('C84681', 'USB 转串口 CH340C SOP-16，内建晶振免外部晶振', '可平替沁恒 CH340C 国产原装（丝印 CH340C 即可，不是 CH340G/CH340K）'),
        'TP4056-42-ESOP8': ('C16581', 'TP4056 ESOP-8（带 EP 散热焊盘，手焊不强求焊底部 EP，引脚焊牢即可）', '平替 TP4056X / TC4056A（ESOP-8 封装），PROG 2.4k 已按 500mA 匹配'),
        'ME6211C33M5': ('C82942', 'ME6211C33M5G-N SOT-23-5 3.3V LDO（丝印 C33 / ME6211C33M5）', '平替 SY6280? 不可（那是限流开关）；只能用 3.3V SOT-23-5 同脚序 LDO，如 XC6206P332MR 引脚不同不可直接替换，推荐保持 ME6211C33M5'),
        'AO3401A': ('C15127', 'AO3401A P 沟道 MOS SOT-23（防反接与负载共享）', '平替 AO3401 / CJ3401A / SS3401A（SOT-23，Vgs(th)≈-0.5~-1.3V P 沟道）'),
        'MMBT3904': ('C20526', 'MMBT3904 NPN 三极管 SOT-23（自动下载电路与蜂鸣器驱动）', '平替 2N3904 贴片版 / L2N3904 / MMBT3904LT1G（注意 SOT-23 丝印 1AM）'),
        'USBLC6-2SC6': ('C2687116', 'USBLC6-2SC6 ESD 保护管 SOT-23-6（主板 U5 与底座 U1 各 1 颗，型号相同）', '平替 ST 原装 C7519 / HXY C5261088 / MSKSEMI C2830148（同封装同脚序 USBLC6-2SC6）'),
        'SS14': ('C2480', 'SS14 肖特基二极管 SMA(DO-214AC) 40V/1A（负载共享续流）', '平替 SS14 / SS16（同 SMA 封装）/ SMAJ40A? 不可用 TVS 替代肖特基，保持肖特基'),
        '1N4148W': ('C81598', '1N4148W 开关二极管 SOD-123（蜂鸣器续流）', '平替 1N4148W SOD-123（注意别买成 1N4148 插件 DO-35 玻璃管，封装不同）'),
    }
    if val in icmap:
        code, note, alt = icmap[val]
        mpn, pkg, p, moq = lcsc_price_info(code)
        # Override MPN for nicer name if generic
        clean_mpn = {'USBLC6-2SC6': 'USBLC6-2SC6 (UMW)'}.get(val, mpn)
        return {'cat': 'IC/半导体', 'name': val, 'mpn': clean_mpn, 'pkg': pkg, 'lcsc': code, 'moq': moq, 'unit_price': p, 'note': note, 'alt': alt}

    # LEDs / switches / connectors / electromechanical
    if fp_short == 'LED_D3.0mm':
        if '绿' in val:
            code = 'C2895468'
            mpn, pkg, p, moq = lcsc_price_info(code)
            return {'cat': '指示灯', 'name': '3mm 直插发光二极管（充满绿灯）', 'mpn': mpn, 'pkg': pkg, 'lcsc': code, 'moq': moq, 'unit_price': p,
                    'note': 'LED3 充满指示灯，普通黄绿光 570nm Vf≈2.2V（长脚为正极 A，短脚为负极 K，板上有丝印/缺口标记）',
                    'alt': '任意 3mm 普绿 LED（Vf≈2.0~2.4V），别买翠绿光 Vf≈3.2V 的会偏暗'}
        else:
            code = 'C2895470'
            mpn, pkg, p, moq = lcsc_price_info(code)
            role = 'LED1 录音状态红灯' if '录音' in val else 'LED2 充电中红灯'
            return {'cat': '指示灯', 'name': '3mm 直插红色发光二极管', 'mpn': mpn, 'pkg': pkg, 'lcsc': code, 'moq': moq, 'unit_price': p,
                    'note': f'{role}，Vf≈2.2V 3mm 雾状红光；长脚为正极 A、短脚负极 K',
                    'alt': '任意 3mm 红光 LED（插件 Ø3mm，引脚间距 2.54mm）均可'}

    if ref == 'ENC1':
        mpn, pkg, p, moq = lcsc_price_info('C470737')
        return {'cat': '编码器', 'name': 'EC11 旋转编码器（带按压开关 5 脚）', 'mpn': 'EC11-L20 带开关（或 ALPS EC11N1524403）', 'pkg': pkg, 'lcsc': 'C470737（ALPS 原装）', 'moq': moq, 'unit_price': round(p, 2),
                'note': '板载封装含 5 个 THT 信号脚 + 2 个固定槽；套筒长 LB≈10mm、轴长 L≈20mm。ALPS 原装偏贵（约 ¥22）',
                'alt': '强烈推荐买淘宝/拼多多国产“EC11 带按压开关 5脚 半轴/花轴 轴长20mm 柄径6mm”，单价 ¥2.5~4（把旋钮帽内径做成配套 D 轴即可）'}

    if ref == 'SW2':
        mpn, pkg, p, moq = lcsc_price_info('C93157')
        return {'cat': '轻触开关', 'name': '6×6mm 直插轻触开关（录音键）', 'mpn': mpn, 'pkg': pkg, 'lcsc': 'C93157', 'moq': moq, 'unit_price': round(p, 2),
                'note': 'Omron B3F-1000（6×6×4.3mm 直插 4 脚，引脚距 6.5×4.5mm）；如买国产同尺寸 6×6 直插开关请万用表测常开脚，方向不对转 90° 插',
                'alt': '国产 6×6×4.3mm 或 6×6×5mm 直插轻触开关（淘宝 ¥0.2~0.5/颗），确认 4 脚 2 组常开常闭分组'}

    if ref == 'J5' and fp_short.startswith('JST_PH'):
        mpn, pkg, p, moq = lcsc_price_info('C173752')
        return {'cat': '电池插座', 'name': 'JST PH2.0 2P 卧式弯插座（电池座）', 'mpn': mpn, 'pkg': pkg, 'lcsc': 'C173752', 'moq': moq, 'unit_price': round(p, 2),
                'note': 'JST S2B-PH-K-S(LF)(SN) 原装（主板 J5 电池接口，插件通孔封装，针距 2.0mm）；注意与电池插头配 PH2.0-2P 胶壳，不是 XH2.54！',
                'alt': '国产兼容 PH2.0 2P 弯针针座（立创搜 PH2.0 2P 弯插，注意引脚距 2.0mm 且孔径匹配，¥0.2~0.4/颗）'}

    if ref == 'J4' and fp_short.startswith('PinHeader_1x03'):
        mpn, pkg, p, moq = lcsc_price_info('C124376')
        return {'cat': '排针', 'name': '2.54mm 1x3P 直排针（BOOT 救砖口）', 'mpn': mpn, 'pkg': pkg, 'lcsc': 'C124376', 'moq': moq, 'unit_price': round(p, 2),
                'note': 'J4 EN-GND-IO0 排针（直针竖装）；注意 B-2100 系列在立创 MOQ 10~20 颗',
                'alt': '直接买 1 排 40P 直排针 C124377（¥1~2/排）剪一段 3P 即可，多出的针脚还能当测试探针'}

    simple = {
        'C165948': ('JST/连接器', '底座 USB Type-C 16P 母座', '韩国韩荣 HRO TYPE-C-31-M-12 16P SMT 母座。必须 16P（含 D+/D- 数据脚），不能用 6P 纯充电座！', '平替同封装 HRO TYPE-C-31-M-12 兼容 16P 母座（SMT 沉板脚位完全一致的型号，下单前对照封装图 22 焊盘含 4 固定脚）'),
        'C341092': ('存储卡座', 'TF(MicroSD) 卡座 HYC77-TF09-200', '贴片自弹式 TF 卡座，贴片脚位较多，建议最先焊接 TF 卡座再焊周边大件', '同 HYC77-TF09-200 或 1.5mm 沉板/自弹 TF 卡座（必须核对封装焊盘图一致）'),
        'C22355741': ('电源开关', '电源拨动开关 SS-12D00-G3', '3 脚直插小拨动开关（左壁滑块口拨动），本体 8.8×3.9mm', '同 SS-12D00-G3 拨动开关（2.5mm 脚距 3P），注意开关柄长度需穿过外壳左壁槽'),
        'C96102': ('蜂鸣器', '有源蜂鸣器 HNB09A03（9×5.5mm 3V）', '有源电磁式蜂鸣器（给脉冲即响，脚距 5mm，+ 接 3V3、- 由 NPN 拉低驱动）', '同尺寸 HNB09A03 3V 有源蜂鸣器（注意买“有源/自带振荡”不是无源压电片）'),
        'C55111288': ('Pogo 顶针', '弹簧顶针 Pogo Pin YZ71315090P-01', '焊入底座 4 个 Pogo 通孔（J2~J5），顶针法兰朝下贴板焊牢，自由长 7.0mm、工作压缩量约 1.0mm', '同 YZ71315090P-01（C55111288）；若买其他弹针需保证法兰直径≤Ø2.2、针体过 Ø1.1 孔或改为贴板面焊接'),
    }
    for k, (cat, nm, note, alt) in simple.items():
        if c.get('lcsc') == k or (ref.startswith('J') and nm and ((k == 'C165948' and fp_short.startswith('USB_C')) or (k == 'C341092' and fp_short.startswith('TF_')) or (k == 'C22355741' and ref == 'SW1') or (k == 'C96102' and ref == 'BZ1') or (k == 'C55111288' and fp_short.startswith('Pogo')))):
            code = k
            mpn, pkg, p, moq = lcsc_price_info(code)
            if k == 'C55111288':
                # 4 individual Pogo footprints grouped later, label unit ref
                pass
            return {'cat': cat, 'name': nm, 'mpn': mpn, 'pkg': pkg, 'lcsc': code, 'moq': moq, 'unit_price': p, 'note': note, 'alt': alt}
    return None


def build_board_bom(comps, board_label):
    rows_map = {}
    refs_map = defaultdict(list)
    for c in comps:
        r = resolve_entry(c)
        if r is None:
            continue
        key = (r['cat'], r['mpn'], r['lcsc'])
        if key not in rows_map:
            rows_map[key] = dict(r)
        refs_map[key].append(c['ref'])
    out_rows = []
    for key, r in rows_map.items():
        qty = len(refs_map[key])
        buy_qty = max(qty, r['moq'])
        sub_th = round(qty * r['unit_price'], 2)
        sub_moq = round(buy_qty * r['unit_price'], 2)
        out_rows.append({
            '所属板': board_label,
            '类别': r['cat'],
            '物料名称': r['name'],
            '位号（参考）': ', '.join(sorted(refs_map[key], key=lambda s: (re_num(s), s))),
            '实际用量(颗/个)': qty,
            '参考单价(元)': r['unit_price'],
            '最小起订量MOQ': r['moq'],
            '立创LCSC料号': r['lcsc'],
            '厂家型号(MPN)': r['mpn'],
            '封装': r['pkg'],
            '按用量理论小计(元)': sub_th,
            '按MOQ实购小计(元)': sub_moq,
            '采购说明': r['note'],
            '平替方案': r['alt'],
        })
    out_rows.sort(key=lambda x: (x['类别'], -x['实际用量(颗/个)']))
    return out_rows


import re
def re_num(ref):
    m = re.match(r'([A-Za-z]+)(\d+)', ref)
    return int(m.group(2)) if m else 0


def write_csv(path, rows, fieldnames):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, 'w', encoding='utf-8-sig', newline='') as f:
        w = csv.DictWriter(f, fieldnames=fieldnames)
        w.writeheader()
        w.writerows(rows)


def main():
    mb = build_board_bom(cd.build_mainboard(), '主机板')
    dk = build_board_bom(cd.build_dock(), '充电通讯底座')
    # Fix dock Pogo note (4 footprints J2~J5, 4 Pogo pins total)
    for r in dk:
        if r['立创LCSC料号'] == 'C55111288':
            assert r['实际用量(颗/个)'] == 4, f"Pogo qty must be 4, got {r['实际用量(颗/个)']}"
            r['采购说明'] += '（底座 J2~J5 共 4 个 Pogo 孔位，每孔焊 1 颗，必须买 4 颗）'
        # Safety: dock must never list mainboard-only J4 header / J5 battery socket
        assert not (r['立创LCSC料号'] in ('C124376', 'C173752')), f"Unexpected mainboard part in dock BOM: {r['立创LCSC料号']}"

    fields = list(mb[0].keys())
    write_csv(os.path.join(ROOT, 'hardware/mainboard/BOM_mainboard.csv'), mb, fields)
    write_csv(os.path.join(ROOT, 'hardware/dock/BOM_dock.csv'), dk, fields)

    # Combine PCB component BOM for full set
    full = mb + dk
    mb_th = sum(r['按用量理论小计(元)'] for r in mb)
    dk_th = sum(r['按用量理论小计(元)'] for r in dk)
    mb_moq = sum(r['按MOQ实购小计(元)'] for r in mb)
    dk_moq = sum(r['按MOQ实购小计(元)'] for r in dk)
    print(f'Mainboard components: theoretical=¥{mb_th:.2f}, MOQ purchase=¥{mb_moq:.2f}')
    print(f'Dock components: theoretical=¥{dk_th:.2f}, MOQ purchase=¥{dk_moq:.2f}')
    print(f'Total PCB components: theoretical=¥{mb_th+dk_th:.2f}, MOQ purchase=¥{mb_moq+dk_moq:.2f}')

    # External / off-board BOM items
    ext = [
        # cat, name, qty, unit_rmb, moq, code, mpn, pkg, note, alt, use_qty_in_cost
        ('屏幕模组', '2.9英寸墨水屏模组（SSD1680 V2，296×128，SPI 3.3V）', 1, 42.0, 1, '淘宝/微雪兼容（非立创编码）', '2.9inch e-Paper V2 (SSD1680)', 'FPC排线+转接排针', '必须 SSD1680 主控 V2 版（不是老版 SSD1608/IL0373，也不是 SSD1683），分辨率 296×128，裸屏+排线或带 3.3V 转接板均可，组装按指南接到主板 J1/J2（EPD 1~8）孔位', '微雪/微雪兼容 2.9 V2 黑白墨水屏模块', 1),
        ('麦克风模组', 'INMP441 I2S 数字麦克风模块', 1, 7.5, 1, '淘宝通用（非立创编码）', 'INMP441 I2S MEMS MIC', '约 12×19mm 模块', '用短软导线焊到主板 J3 旁丝印 VDD,G,SCK,WS,SD,LR,G 焊盘；L/R 接 GND，带收音孔一面按声腔方向贴泡棉安装', '同 INMP441 标准模块（认准 I2S 数字输出，不是模拟 MAX9814）', 1),
        ('锂电池', '3.7V 锂聚合物电池（带保护板+PH2.0插头）', 1, 16.0, 1, '淘宝通用（非立创编码）', '803450-1000~1200mAh（尺寸 50×34×8~9mm，含保护板≤10mm）', 'PH2.0 2P 插头', '尺寸必须≤50×34×10mm 能放进电池仓且插头朝 J5 插座；务必选自带保护板（PCM），插头选 PH2.0 2.0mm 间距（不是 XH2.54）！', '603040/503040 薄电芯改 PH2.0 插头（核对实际长宽高≤槽位）', 1),
        ('磁铁', '圆形钕铁硼强磁铁 Ø10×3mm（底座磁吸用）', 2, 2.5, 1, '淘宝通用（非立创编码）', 'N35 Ø10×3mm 圆磁铁', 'Ø10×3mm', '放底座 2 个磁铁穿孔凸台内（凸台沉孔 Ø10.2 深 3.0mm），用少量 502 或热熔胶固定（别用太多胶顶高上表面）', '同尺寸 N35/N42 圆片磁铁', 2),
        ('铁片', '圆形镀锌铁片 Ø10×1mm（机身背面磁吸配对）', 2, 0.6, 1, '淘宝通用（非立创编码）', 'Ø10×1mm 铁片', 'Ø10×1mm', '贴在机身背面 2 个 Ø10 浅沉槽内（凹入外壳表面约 0.15mm，保证吸附力且不刮桌面/底座），用 502/AB 胶固定', 'Ø10×0.8~1.2mm 铁片/钢片', 2),
        ('背触点螺丝', 'M3×5mm 黄铜沉头十字螺丝（导电背触点）', 4, 0.3, 1, '淘宝通用（非立创编码）', 'M3×5 黄铜沉头螺丝', 'M3 沉头', '从后壳外侧 4 个沉孔穿入，头与后壳外表面齐平导电接触底座 Pogo；铜螺丝兼做导电触点', 'M3 不锈钢沉头螺丝也可导电但黄铜电阻更小；不要发黑绝缘处理螺丝', 4),
        ('背触点螺母', 'M3 黄铜六角螺母（背触点内侧锁紧导电）', 4, 0.15, 1, '淘宝通用（非立创编码）', 'M3 黄铜螺母', 'M3', '在后壳内侧凸台沉槽内套住 M3 螺丝并拧紧，细导线焊在螺母侧面或螺丝根部并锁紧固定', 'M3 普通镀锌螺母', 4),
        ('PCB固定螺丝', 'M2×5mm 圆头自攻螺丝（主板固定）', 4, 0.2, 10, '淘宝通用（非立创编码）', 'M2×5 自攻螺丝 PA', 'M2', '拧入后壳 4 个 Ø1.6~1.7mm 自攻引孔凸台固定主板（凸台外径 Ø6mm），注意 MH1~MH4 为非金属化 NPTH 孔', 'M2×4~6mm 圆头自攻螺丝', 4),
        ('屏幕铜柱', '六角铜柱/螺柱（屏幕右侧定位与支撑，穿主板 MH5/MH6 Ø6 让位孔）', 2, 1.5, 1, '淘宝通用（非立创编码）', 'M2.5/M2 单头铜柱（配套螺钉）', '外径约 Ø4.5~5mm', '穿过主板右侧 Ø6 NPTH 让位孔固定屏幕侧支撑，具体高度按屏幕叠层配（指南给出测量步骤）', 'M2 尼龙柱+螺母也可（避免金属柱碰裸铜短路，尼龙柱更安全）', 2),
        ('塑料螺丝', 'M2×6mm 尼龙螺丝（如用尼龙柱固定屏幕铜柱）', 4, 0.2, 1, '淘宝通用（非立创编码）', 'M2×6 尼龙螺丝', 'M2', '绝缘尼龙件，不导电安全', 'M2 黄铜螺丝（需缠绝缘胶带防碰走线）', 4),
        ('TF存储卡', 'microSD (TF) 卡 16GB/32GB Class10（FAT32）', 1, 20.0, 1, '京东/淘宝品牌卡（非立创编码）', 'SanDisk/金士顿 16GB TF', 'microSD', '录音 WAV 存卡内（REC_xxxxxx.wav），电脑可读；首次用 FAT32 格式化（16/32GB 默认即 FAT32），64GB 以上 exFAT 需先在电脑格成 FAT32', '正规渠道 16~32GB 正品卡即可，别买扩容假卡', 1),
        ('3D打印外壳', '奶油白圆润风外壳+底座+旋钮帽+录音键帽（PLA/PETG 线下打印）', 1, 35.0, 1, '线下 3D 打印店/自打', '按本包 STL 打印', 'PLA/PETG', '外壳奶油白（米白/象牙白）、底座同色、旋钮帽奶油白、录音键帽建议橙色 PLA 单独打；全套 7 个 STL 实体体积约 58 cm³，按 4 层壁+20% 填充切片耗材约 50~70g', '线下店通常 ¥25~45/套；自有 FDM 打印机材料成本约 ¥6~12', 1),
        ('PCB裸板', '嘉立创双层裸板（主板 98×64mm 1.6mm + 底座 60×68mm 1.0mm，各 5 片不拼板）', 1, 0.0, 1, '嘉立创（传 ZIP 下单）', '主板 2层 FR-4 OSP 1.6mm + 底座 1.0mm', 'FR-4 绿油/白油', '满足免费打板规格：2层、长宽≤10cm、厚 0.8~1.6mm、5片不拼板、OSP 无铅；需用上月实付≥20元领到的“通用券”才能直接传 KiCad Gerber 免费；若只有“EDA专用券”则付费打光板约 ¥10~20/款（5片）', '未领通用券时付费打裸板预算按 ¥25 计；或用嘉立创 EDA 照包内原理图重画后用 EDA 券', 1),
        ('线材耗材', '30AWG 硅胶细软导线/色环标识（背触点连线、MIC 连线）', 1, 3.0, 1, '五金店/淘宝', '30AWG 特软硅胶线 1~2米', '30AWG', '用于后壳 4 个触点螺丝到主板 J7~J10 焊盘（留 3~4cm 余量方便开合后盖），以及 J3 到麦克风模块连线', '普通细漆包线/网线细芯也可，需绝缘外皮', 1),
    ]
    ext_rows = []
    ext_cost = 0.0
    for cat, nm, q, up, moq, code, mpn, pkg, note, alt, useq in ext:
        # For PCB bare boards: default estimate assume paid bare boards if no universal coupon (¥0 with coupon noted)
        cost_add = up * useq
        ext_cost += cost_add
        ext_rows.append({
            '所属板': '外设/五金/整机', '类别': cat, '物料名称': nm, '位号（参考）': '-',
            '实际用量(颗/个)': q, '参考单价(元)': up, '最小起订量MOQ': moq, '立创LCSC料号': code,
            '厂家型号(MPN)': mpn, '封装': pkg, '按用量理论小计(元)': round(cost_add, 2),
            '按MOQ实购小计(元)': round(cost_add, 2), '采购说明': note, '平替方案': alt,
        })

    all_full = full + ext_rows
    write_csv(os.path.join(ROOT, 'BOM_全套采购清单.csv'), all_full, fields)
    # Also copy into delivery folder later

    pcb_comp_moq = mb_moq + dk_moq
    # Pogo unit price in lcsc_cost included x4 already (qty 4 from 4 Pogo footprints)
    print(f'外部模块/五金/打印合计(不含 PCB 裸板，因裸板已计 ¥0 在表内): ¥{ext_cost:.2f}')
    # Note ext list includes PCB bare board line at 0 so ext_cost excludes paid PCB cost
    paid_pcb_est = 0.0  # universal coupon 0; if EDA coupon used add 25-35
    total_low = pcb_comp_moq + ext_cost - 20.0 + 20.0  # use exact breakdown below
    total_with_moq_pcb = pcb_comp_moq + ext_cost
    total_theory = (mb_th + dk_th) + ext_cost
    print(f'全套估算（理论用量小计、免费券 0 元板费、不强制 MOQ 凑整）: ¥{total_theory:.2f}')
    print(f'全套估算（按立创 MOQ 整包购买累计上限，免费券 0 元板费）: ¥{total_with_moq_pcb:.2f}')
    print(f'若不能用免费通用券、按付费光板两款约 ¥25~40 计入: ¥{total_with_moq_pcb+30:.2f}')

    summary = {
        'mb_th': round(mb_th, 2), 'dk_th': round(dk_th, 2), 'mb_moq': round(mb_moq, 2), 'dk_moq': round(dk_moq, 2),
        'ext_cost_excl_pcb': round(ext_cost, 2), 'total_theory_free_pcb': round(total_theory, 2),
        'total_moq_free_pcb': round(total_with_moq_pcb, 2), 'paid_pcb_est_range': [20, 40],
    }
    json.dump(summary, open(os.path.join(ROOT, 'scripts/budget_summary.json'), 'w'), ensure_ascii=False, indent=1)


if __name__ == '__main__':
    main()
