import json
import os
import shutil
import subprocess
import time

ROOT = r'D:/prowork/2026-12-29-20-39-26'
PY = os.path.join(ROOT, '.tools/kicad/bin/python.exe')
ENV = {k: v for k, v in os.environ.items() if k not in ('PYTHONPATH', 'PYTHONHOME', 'PYTHONUSERBASE')}
PCB = os.path.join(ROOT, 'hardware/mainboard/mainboard.kicad_pcb')


def one(idx, mode, sc=20.0, seed=1):
    rp = os.path.join(ROOT, 'scripts/bridge_one_result.json')
    if os.path.exists(rp):
        os.remove(rp)
    try:
        p = subprocess.run([PY, '-u', os.path.join(ROOT, 'scripts/bridge_one.py'), 'mainboard', str(idx), mode, str(sc), str(seed)],
                           env=ENV, capture_output=True, text=True, timeout=60, cwd=ROOT)
    except subprocess.TimeoutExpired:
        return {'fail': 'timeout'}
    if os.path.exists(rp):
        return json.load(open(rp))
    return {'fail': (p.stderr or '')[-300:]}


def run():
    best_p = os.path.join(ROOT, 'scripts/mb_bridge_clean_best.kicad_pcb')
    # Starting from clean 2-unconnected board already in PCB (or restore if currently messy)
    r0 = one(0, 'strict_norun' if False else 'strict', 1, 1)
    # r0 may have added a bridge! Use fresh clean baseline from mb_bridge_best.kicad_pcb (2 unconn)
    shutil.copy(os.path.join(ROOT, 'scripts/mb_bridge_best.kicad_pcb'), PCB)
    best = (2, 0, 0)
    shutil.copy(PCB, best_p)
    cur_un = 2
    stagn = 0
    t0 = time.time()
    for step in range(70):
        mode = 'strict' if stagn < 2 else 'soft'
        sc_cost = [30.0, 18.0, 8.0][step % 3]
        idx = (step * 5 + stagn) % max(1, cur_un)
        r = one(idx, mode, sc_cost, step + 7)
        if 'end_un' in r:
            sc = (r['end_un'], r['end_err'], r['end_par'])
        else:
            print(f'step {step} FAIL {str(r)[:120]}', flush=True)
            shutil.copy(best_p, PCB); cur_un = best[0]; stagn += 1
            continue
        print(f'step {step:2d} {mode:6s} idx={idx}: end={sc} rip={r.get("removed")} best={best[0]} t={time.time()-t0:.0f}s', flush=True)
        if r.get('clean'):
            print('MAINBOARD 100% CLEAN DRC (0 err, 0 unconn, parity 0)!', flush=True)
            shutil.copy(PCB, os.path.join(ROOT, 'scripts/mb_final_clean.kicad_pcb'))
            return True
        if r['end_err'] == 0 and r['end_par'] == 0 and r['end_un'] < best[0]:
            best = (r['end_un'], 0, 0)
            shutil.copy(PCB, best_p)
            cur_un = best[0]
            stagn = 0
        elif r['end_err'] == 0 and r['end_par'] == 0 and r['end_un'] <= best[0] + 2 and stagn < 8:
            cur_un = r['end_un']
            stagn += 1
        else:
            shutil.copy(best_p, PCB)
            cur_un = best[0]
            stagn += 1
    shutil.copy(best_p, PCB)
    print('Loop ended best=', best, flush=True)
    return False


if __name__ == '__main__':
    run()
