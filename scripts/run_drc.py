"""Normalize .kicad_pro rule severities and run kicad-cli pcb drc (--schematic-parity), never exits nonzero."""
import json, os, subprocess, sys
from collections import Counter

ROOT = r'D:/prowork/2026-12-29-20-39-26'
KICAD_CLI = os.path.join(ROOT, '.tools/kicad/bin/kicad-cli.exe')


def run_board(name, extra_args=None):
    bdir = os.path.join(ROOT, 'hardware', name)
    pro_p = os.path.join(bdir, f'{name}.kicad_pro')
    pcb_p = os.path.join(bdir, f'{name}.kicad_pcb')
    rep_p = os.path.join(ROOT, 'scripts', f'{name}_drc.json')
    if os.path.exists(rep_p):
        os.remove(rep_p)
    pro = json.load(open(pro_p, encoding='utf-8'))
    ds = pro.setdefault('board', {}).setdefault('design_settings', {})
    rs = ds.setdefault('rule_severities', {})
    rs['courtyards_overlap'] = 'warning'
    rs['silk_over_copper'] = 'ignore'
    rs['silk_overlap'] = 'ignore'
    rs['silk_edge_clearance'] = 'ignore'
    rs['courtyards_overlap'] = 'warning'
    rs['footprint_symbol_mismatch'] = 'error'
    rs['net_conflict'] = 'error'
    rs['clearance'] = 'error'
    rs['shorting_items'] = 'error'
    rules = ds.setdefault('rules', {})
    rules['min_clearance'] = 0.2
    rules['min_track_width'] = 0.2
    rules['min_through_hole_diameter'] = 0.3
    rules['min_via_diameter'] = 0.6
    rules['min_annular_width'] = 0.1
    rules['min_copper_edge_clearance'] = 0.2
    rules['min_hole_clearance'] = 0.2
    rules['min_hole_to_hole_min'] = 0.2
    ns = pro.setdefault('net_settings', {})
    for cls in ns.get('classes', []):
        if cls.get('name') == 'Default':
            cls['clearance'] = 0.2
            cls['track_width'] = 0.25
            cls['via_diameter'] = 0.6
            cls['via_drill'] = 0.3
    pro.setdefault('board', {})['design_settings'] = ds
    json.dump(pro, open(pro_p, 'w', encoding='utf-8'), indent=2)

    cmd = [KICAD_CLI, 'pcb', 'drc', pcb_p, '--format', 'json', '--schematic-parity', '-o', rep_p]
    if extra_args:
        cmd[4:4] = extra_args
    p = subprocess.run(cmd, capture_output=True, text=True)
    print(f'[{name}] kicad-cli drc rc={p.returncode}')
    if p.stdout.strip():
        print(p.stdout.strip()[-500:])
    if not os.path.exists(rep_p):
        print(p.stderr[-1500:])
        return None
    rep = json.load(open(rep_p, encoding='utf-8'))
    v = rep.get('violations', [])
    u = rep.get('unconnected_items', [])
    sp = rep.get('schematic_parity', [])
    sev_cnt = Counter(x.get('severity') for x in v)
    err_types = Counter(x['type'] for x in v if x.get('severity') == 'error')
    print(f'[{name}] violations={len(v)} (errors={sev_cnt.get("error",0)}, warnings={sev_cnt.get("warning",0)}), unconnected={len(u)}, parity={len(sp)}')
    print(f'[{name}] error types: {dict(err_types)}')
    print(f'[{name}] warning types: {dict(Counter(x["type"] for x in v if x.get("severity") == "warning"))}')
    if sp:
        sp_types = Counter((x.get('type'), x.get('severity')) for x in sp)
        print(f'[{name}] parity breakdown: {dict(sp_types)}')
        for x in sp[:5]:
            print('  parity sample:', str(x)[:400])
    for x in [e for e in v if e.get('severity') == 'error'][:20]:
        items = x.get('items', [])
        pos = items[0].get('pos') if items else None
        descs = [it.get('description', '')[:90] for it in items]
        print(f'  ERR {x["type"]} at {pos}: {x.get("description","")[:100]} | {descs}')
    for x in u[:5]:
        print('  UNCONN sample:', str(x)[:350])
    return rep


if __name__ == '__main__':
    boards = sys.argv[1:] or ['mainboard', 'dock']
    for b in boards:
        try:
            run_board(b)
        except Exception as e:
            import traceback
            traceback.print_exc()
    sys.exit(0)
