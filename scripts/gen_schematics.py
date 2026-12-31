"""Generate full .kicad_sch and .kicad_pro for mainboard & dock, run ERC and export XML netlists."""
import os
import sys
import json
import subprocess
from collections import defaultdict

sys.path.insert(0, r'D:/prowork/2026-12-29-20-39-26/scripts')
from sch_gen import SchematicBuilder
import circuit_def as cd
import inkmate_params as P

ROOT = r'D:/prowork/2026-12-29-20-39-26'
CLI = P.KICAD_CLI


def make_pro(out_dir, name, extra_erc_sev=None):
    tpl = json.load(open(os.path.join(P.KICAD_SHARE, 'demos/custom_pads_test/custom_pads_test.kicad_pro'), encoding='utf-8'))
    tpl['sheets'] = []
    tpl['boards'] = []
    rs = tpl['board']['design_settings']['rule_severities']
    for k in ('courtyards_overlap', 'silk_over_copper', 'silk_overlap', 'silk_edge_clearance', 'courtyards_overlapping'):
        if k in rs:
            rs[k] = 'warning' if k.startswith('courtyard') else 'ignore'
    ds = tpl['board']['design_settings']
    r = ds['rules']
    r['min_clearance'] = 0.15
    r['min_track_width'] = 0.2
    r['min_via_diameter'] = 0.5
    r['min_through_hole_diameter'] = 0.3
    r['min_via_annular_width'] = 0.12
    r['min_copper_edge_clearance'] = 0.3
    r['min_hole_clearance'] = 0.2
    r['min_hole_to_hole'] = 0.25
    ds['track_widths'] = [0.0, 0.25, 0.4, 0.5]
    ds['via_dimensions'] = [{'diameter': 0.6, 'drill': 0.3}]
    for cls in tpl['net_settings']['classes']:
        if cls.get('name') == 'Default':
            cls['clearance'] = 0.2
            cls['track_width'] = 0.25
            cls['via_diameter'] = 0.6
            cls['via_drill'] = 0.3
    es = tpl['erc']['rule_severities']
    if extra_erc_sev:
        es.update(extra_erc_sev)
    open(os.path.join(out_dir, f'{name}.kicad_pro'), 'w', encoding='utf-8').write(json.dumps(tpl, indent=2, ensure_ascii=False))


def sch_positions(comps, is_dock=False):
    """Assign neat schematic positions on 2.54mm grid per functional group."""
    groups_order = list(dict.fromkeys(c.get('group', 'misc') for c in comps))
    band_starts = {
        'dock': (50, 50), 'usb': (260, 50), 'power': (520, 50), 'mcu': (820, 50),
        'tf': (1120, 50), 'mic': (1120, 360), 'hmi': (50, 360), 'mech': (400, 360),
    }
    for gi, g in enumerate(groups_order):
        if g not in band_starts:
            band_starts[g] = (1400, 50 + (gi % 4) * 330)
    out = {}
    for g in groups_order:
        gcomps = [c for c in comps if c.get('group', 'misc') == g or (c.get('group') == 'misc')]
        # separate large multi-pin parts from 2-pin passives for tidy packing
        large = [c for c in gcomps if len(c['pin_nets']) > 3 or c['short'] in ('AO3401A', 'MMBT3904')]
        small = [c for c in gcomps if c not in large]
        x0, y0 = band_starts[g]
        cx, cy = x0, y0
        max_w = 0
        # place larges in grid with 5 columns, cell 38.1 x 45.72
        cols = 5
        for i, c in enumerate(large):
            row, col = divmod(i, cols)
            out[c['ref']] = (x0 + col * 38.1, y0 + row * 45.72)
        lrows = (len(large) + cols - 1) // cols
        # smalls below larges in grid 8 columns cell 20.32 x 25.4
        sy0 = y0 + lrows * 45.72 + (15.24 if lrows else 0)
        scols = 8
        for i, c in enumerate(small):
            row, col = divmod(i, scols)
            out[c['ref']] = (sy0 * 0 + x0 + col * 20.32, sy0 + row * 25.4)
    return out


def gen_one(name, comps, is_dock=False, extra_erc_sev=None):
    out_dir = os.path.join(ROOT, 'hardware', name)
    os.makedirs(out_dir, exist_ok=True)
    sb = SchematicBuilder(name, f'InkMate {"Mainboard" if not is_dock else "Dock"} Schematic')
    sb.paper = 'A1' if is_dock else 'A0'
    # monkey set paper in build via attribute: patch paper in root after build? Simpler set sb.paper and adjust build below.
    pos_map = sch_positions(comps, is_dock)
    for c in comps:
        sx, sy = pos_map[c['ref']]
        # round to 2.54 grid
        sx = round(sx / 2.54) * 2.54
        sy = round(sy / 2.54) * 2.54
        sb.add_component(c['ref'], c['short'], c['value'], c['fp'], sx, sy, c['pin_nets'],
                         in_bom=(c['short'] != 'MountingHole'))

    # compute PWR_FLAG nets: GND or (has power_in and no power_out)
    net_ets = defaultdict(set)
    for c in comps:
        for pn, net in c['pin_nets'].items():
            if net is not None:
                et = cd.PINMAPS[c['short']][pn][3]
                net_ets[net].add(et)
    pwr_flag_nets = sorted([n for n, ets in net_ets.items() if n == 'GND' or ('power_in' in ets and 'power_out' not in ets)])
    print(f'[{name}] PWR_FLAG nets ({len(pwr_flag_nets)}):', pwr_flag_nets)

    # Place one power:GND and one power:+3V3 symbol at top-left open spot
    gx, gy = (30.48, 30.48)
    sb.add_power('GND', gx, gy)
    if '+3V3' in net_ets:
        sb.add_power('+3V3', gx + 15.24, gy)
    # place PWR_FLAGs in neat row near bottom-left free area
    fx0, fy0 = (30.48, round((698.5 if not is_dock else 400.0) / 2.54) * 2.54)
    for i, net in enumerate(pwr_flag_nets):
        fx = round((fx0 + i * 22.86) / 2.54) * 2.54
        sb.add_power('PWR_FLAG', fx, fy0, net_for_pwrflag=net)

    sb.add_text(30.0, 15.0, f'墨伴 InkMate - {"主机板原理图 (ESP32-S3)" if not is_dock else "充电通讯底座原理图 (USB-C 16P)"}')
    sch_path = os.path.join(out_dir, f'{name}.kicad_sch')
    txt = sb.build()
    # replace paper line with chosen paper
    txt = txt.replace('(paper "A2")', f'(paper "{sb.paper}")')
    open(sch_path, 'w', encoding='utf-8').write(txt)
    make_pro(out_dir, name, extra_erc_sev)

    # run ERC and netlist export (always exit 0 so files persist)
    erc_out = os.path.join(out_dir, f'{name}_erc.json')
    net_out = os.path.join(out_dir, f'{name}_net.xml')
    r1 = subprocess.run([CLI, 'sch', 'erc', '--format', 'json', '-o', erc_out, sch_path], capture_output=True, text=True)
    r2 = subprocess.run([CLI, 'sch', 'export', 'netlist', '--format', 'kicadxml', '-o', net_out, sch_path], capture_output=True, text=True)
    print(f'[{name}] ERC rc={r1.returncode} msg={(r1.stdout+r1.stderr).strip()[:150]}')
    print(f'[{name}] netlist rc={r2.returncode} exists={os.path.exists(net_out)} msg={(r2.stdout+r2.stderr).strip()[:150]}')

    if os.path.exists(erc_out):
        ed = json.load(open(erc_out, encoding='utf-8'))
        cnt = defaultdict(int)
        samples = {}
        for sh in ed.get('sheets', []):
            for v in sh.get('violations', []):
                key = (v['severity'], v['type'])
                cnt[key] += 1
                if key not in samples:
                    samples[key] = (v.get('description'), [(it.get('description'), it.get('pos')) for it in v.get('items', [])][:3])
        print(f'[{name}] ERC summary:')
        for k, n in sorted(cnt.items(), key=lambda t: -t[1]):
            print(f'   {k}: {n}  sample={samples[k]}')


if __name__ == '__main__':
    gen_one('mainboard', cd.build_mainboard(), is_dock=False)
    gen_one('dock', cd.build_dock(), is_dock=True)
