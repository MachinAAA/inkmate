import json
import os
import shutil
import subprocess
import time

ROOT = r'D:/prowork/2026-12-29-20-39-26'
BASE_ENV = {k: v for k, v in os.environ.items() if k not in ('PYTHONPATH', 'PYTHONHOME', 'PYTHONUSERBASE')}
APPDATA_DIR = os.path.join(ROOT, '.tools/freerouting/appdata')
os.makedirs(os.path.join(APPDATA_DIR, 'freerouting'), exist_ok=True)
JAVA_ENV = dict(BASE_ENV)
JAVA_ENV['APPDATA'] = APPDATA_DIR

JAVA = os.path.join(ROOT, '.tools/jre21/jdk-21.0.13.1+2-jre/bin/java.exe')
JAR = os.path.join(ROOT, '.tools/freerouting/fr-1.9.0.jar')
RUN_DIR = os.path.join(ROOT, '.tools/freerouting/run')


def run_cmd(cmd, timeout=120, env=None, cwd=ROOT):
    try:
        p = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout, cwd=cwd, env=env or BASE_ENV)
        return p.returncode, p.stdout or '', p.stderr or ''
    except subprocess.TimeoutExpired:
        return -999, '', 'timeout'


# 1. clean skeleton
rc, out, err = run_cmd(['.tools/kicad/bin/python.exe', 'scripts/build_skeleton.py'])
print('skeleton rebuilt rc=', rc, flush=True)

# 2. export ASCII DSN for mainboard
code = """
import pcbnew, os
bd = pcbnew.LoadBoard(os.path.abspath('hardware/mainboard/mainboard.kicad_pcb'))
for fp in bd.GetFootprints():
    v = fp.GetValue() or ''
    fp.SetValue(''.join(ch if 32 <= ord(ch) < 127 else '_' for ch in v))
dsn = os.path.abspath('.tools/freerouting/run/mainboard_ascii.dsn')
print('DSN_EXPORTED', pcbnew.ExportSpecctraDSN(bd, dsn))
"""
rc, out, err = run_cmd(['.tools/kicad/bin/python.exe', '-c', code])
print('DSN export rc=', rc, 'DSN_EXPORTED' in out, flush=True)

variants = [
    ('vA_more_ripup', {'start_pass_no': 1, 'stop_pass_no': 100, 'start_ripup_costs': 250.0, 'with_postroute': True}, 100),
    ('vB_cheap_via', {'start_pass_no': 1, 'stop_pass_no': 120, 'start_ripup_costs': 400.0, 'via_costs': [50.0], 'with_postroute': True}, 120),
    ('vC_deep_ripup', {'start_pass_no': 1, 'stop_pass_no': 150, 'start_ripup_costs': 800.0, 'via_costs': [30.0], 'with_postroute': True}, 150),
]

IMPORT_CODE = """
import pcbnew, os, sys
sys.path.insert(0, 'scripts')
from import_ses_and_pour import add_gnd_zone
def mm(v): return int(round(v*1e6))
name, ses_path, out_p = sys.argv[1], sys.argv[2], sys.argv[3]
b = pcbnew.LoadBoard(os.path.abspath(f'hardware/{name}/{name}.kicad_pcb'))
ds = b.GetDesignSettings()
ds.m_CopperEdgeClearance = mm(0.2)
ds.m_MinClearance = mm(0.2)
ok = pcbnew.ImportSpecctraSES(b, os.path.abspath(ses_path))
gnd = b.FindNet('GND')
corners = [(51.4,68.4),(148.6,68.4),(148.6,131.6),(51.4,131.6)]
for lay in (pcbnew.B_Cu, pcbnew.F_Cu):
    z = add_gnd_zone(b, lay, corners, gnd)
    try: z.SetPadConnection(pcbnew.ZONE_CONNECTION_FULL)
    except Exception: pass
b.BuildConnectivity()
pcbnew.ZONE_FILLER(b).Fill(b.Zones())
pcbnew.SaveBoard(out_p, b)
print('IMPORT_DONE', ok, len(list(b.GetTracks())))
"""

best_un = 999
best_pcb = os.path.join(ROOT, 'scripts/mb_best_overall.kicad_pcb')

for tag, autor_cfg, mp in variants:
    cfg = {
        'profile': {'allow_telemetry': False, 'allow_contact': False},
        'usage_and_diagnostic_data': {'disable_analytics': True},
        'gui': {'enabled': False, 'show_routing_summary': False},
        'router': {'autorouter': autor_cfg},
        'logging': {'console': {'enabled': True, 'level': 'INFO'}, 'file': {'enabled': False}},
    }
    json.dump(cfg, open(os.path.join(APPDATA_DIR, 'freerouting', 'freerouting.json'), 'w', encoding='utf-8'))

    ses = os.path.join(RUN_DIR, f'{tag}.ses')
    if os.path.exists(ses):
        os.remove(ses)
    log_p = os.path.join(RUN_DIR, f'{tag}.log')
    cmd = [JAVA, '-Duser.language=en', '-jar', JAR, '-de', os.path.join(RUN_DIR, 'mainboard_ascii.dsn'),
           '-do', ses, '-mp', str(mp), '-mt', '1']
    t0 = time.time()
    with open(log_p, 'w', encoding='utf-8') as lf:
        try:
            p = subprocess.Popen(cmd, cwd=RUN_DIR, env=JAVA_ENV, stdout=lf, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL)
            while p.poll() is None and time.time() - t0 < 210:
                time.sleep(2)
            rc = p.poll()
            if rc is None:
                p.kill()
                print(f'[{tag}] TIMEOUT killed java', flush=True)
        except Exception as e:
            print(f'[{tag}] exception {e}', flush=True)
    print(f'[{tag}] java rc={rc} time={time.time()-t0:.1f}s ses={os.path.exists(ses)}', flush=True)
    if not os.path.exists(ses):
        continue

    # Evaluate: rebuild clean mainboard skeleton then import this ses -> temp pcb -> DRC with parity
    run_cmd(['.tools/kicad/bin/python.exe', 'scripts/build_skeleton.py'])
    tmp_pcb = os.path.abspath(f'hardware/mainboard/mainboard.kicad_pcb')
    rc, out, err = run_cmd(['.tools/kicad/bin/python.exe', '-c', IMPORT_CODE, 'mainboard', ses, tmp_pcb])
    print(f'[{tag}] import rc={rc} info={[l for l in out.splitlines() if "IMPORT_DONE" in l]}', flush=True)
    # DRC via run_drc logic
    rc, out, err = run_cmd(['./.venv/Scripts/python.exe', 'scripts/run_drc.py', 'mainboard'])
    rep = json.load(open(os.path.join(ROOT, 'scripts/mainboard_drc.json'), encoding='utf-8'))
    u_cnt = len(rep.get('unconnected_items', []))
    e_cnt = sum(1 for v in rep.get('violations', []) if v.get('severity') == 'error')
    p_cnt = len(rep.get('schematic_parity', []))
    print(f'[{tag}] KiCad DRC: unconnected={u_cnt} errors={e_cnt} parity={p_cnt}', flush=True)
    # Also count Freerouting reported unrouted in its own log
    log_txt = open(log_p, encoding='utf-8', errors='replace').read()
    for l in log_txt.splitlines():
        if 'unrouted' in l.lower() or 'auto-routing was completed' in l:
            print('  FR log:', l[:160])
    # save candidate copy
    cand_copy = os.path.join(ROOT, 'scripts', f'{tag}_result.kicad_pcb')
    shutil.copy(tmp_pcb, cand_copy)
    if e_cnt == 0 and p_cnt == 0 and u_cnt < best_un:
        best_un = u_cnt
        shutil.copy(tmp_pcb, best_pcb)
        print(f'[{tag}] NEW OVERALL BEST unconnected={best_un}', flush=True)

print('DONE best unconnected =', best_un, flush=True)
