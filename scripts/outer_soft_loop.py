"""Outer stateless loop managing best snapshot while invoking fresh KiCad Python steps."""
import json
import os
import shutil
import subprocess
import sys
import time

ROOT = r'D:/prowork/2026-12-29-20-39-26'
PY = os.path.join(ROOT, '.tools/kicad/bin/python.exe')


def run_step(name, idx, mode, seed, timeout=90):
    res_p = os.path.join(ROOT, 'scripts/step_result.json')
    if os.path.exists(res_p):
        os.remove(res_p)
    clean_env = {k: v for k, v in os.environ.items() if k not in ('PYTHONPATH', 'PYTHONHOME', 'PYTHONUSERBASE', '_PYTHON_SYSCONFIGDATA_NAME')}
    p = subprocess.run([PY, '-u', os.path.join(ROOT, 'scripts/soft_step.py'), name, str(idx), mode, str(seed)],
                       capture_output=True, text=True, cwd=ROOT, timeout=timeout, env=clean_env)
    if os.path.exists(res_p):
        return json.load(open(res_p, encoding='utf-8'))
    return {'mode': 'crash', 'err_out': (p.stdout or '')[-400:], 'err_err': (p.stderr or '')[-400:]}


def main():
    name = sys.argv[1] if len(sys.argv) > 1 else 'mainboard'
    pcb_p = os.path.join(ROOT, 'hardware', name, f'{name}.kicad_pcb')
    best_p = os.path.join(ROOT, 'scripts', f'{name}_outer_best.kicad_pcb')

    # initial assessment via strict non-mutating? First step strict target 0 returns counts even if fail (need start counts).
    t0 = time.time()
    cur = run_step(name, 0, 'strict', 0)
    print('init:', cur, flush=True)
    if cur.get('mode') == 'crash' and 'start_un' not in cur:
        print('initial load failed, abort outer:', cur)
        sys.exit(0)
    if cur.get('clean'):
        print('ALREADY CLEAN!')
        return
    # initial best = current board state BEFORE any failed step? soft_step always saves bridges only if added;
    # snapshot after initial strict attempt too:
    shutil.copy(pcb_p, best_p)
    best = (cur.get('end_un', cur.get('start_un', 999)), cur.get('end_err', cur.get('start_err', 99)))
    cur_sc = best
    stagn = 0

    for step in range(1, 90):
        # Decide mode and index: cycle through targets in strict mode first; if stagnating use soft on random/failing ones
        if stagn < 4:
            idx = (step + stagn) % max(1, cur_sc[0])
            mode = 'strict'
        else:
            idx = -1 if (step % 3 != 0) else (step % max(1, cur_sc[0]))
            mode = 'soft'
        r = run_step(name, idx, mode, step * 17 + 3)
        if 'end_un' in r:
            sc = (r['end_un'], r['end_err'])
        else:
            sc = cur_sc
            print(f'step {step} err result:', r, flush=True)
            shutil.copy(best_p, pcb_p)
            continue

        print(f'step {step:2d} [{mode:6s} idx={idx:2d}]: sc={sc} (prev {cur_sc}, best {best}) mode_ret={r.get("mode")} rip={r.get("removed_for_path",0)} t={time.time()-t0:.0f}s', flush=True)
        if r.get('clean'):
            print('SUCCESS! Board DRC clean: 0 error, 0 unconnected, parity 0.', flush=True)
            return

        if sc[1] == 0 and sc[0] < best[0]:
            best = sc
            shutil.copy(pcb_p, best_p)
            cur_sc = sc
            stagn = 0
        elif sc[1] == 0 and sc[0] <= best[0] + 2 and stagn >= 2:
            # allow wandering near best during exploration, restore best when wandering too far
            cur_sc = sc
            stagn += 1
            if stagn > 14:
                shutil.copy(best_p, pcb_p)
                cur_sc = best
                stagn = 0
        else:
            shutil.copy(best_p, pcb_p)
            cur_sc = best
            stagn += 1

    shutil.copy(best_p, pcb_p)
    print(f'OUTER DONE best={best}', flush=True)


if __name__ == '__main__':
    main()
