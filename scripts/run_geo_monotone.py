"""Strictly monotone DRC-verified exact bridge loop (safe backups, wx asserts disabled inside child).
Only accepts a bridge if board errors == 0 and unconnected count strictly decreases. Otherwise restores backup.
"""
import json
import os
import shutil
import subprocess
import sys
import time

ROOT = r'D:/prowork/2026-12-29-20-39-26'
ENV = {k: v for k, v in os.environ.items() if k not in ('PYTHONPATH', 'PYTHONHOME', 'PYTHONUSERBASE')}
PY_K = os.path.join(ROOT, '.tools/kicad/bin/python.exe')
PY_V = os.path.join(ROOT, '.venv/Scripts/python.exe')
PCB = os.path.join(ROOT, 'hardware/mainboard/mainboard.kicad_pcb')


def drc():
    subprocess.run([PY_V, 'scripts/run_drc.py', 'mainboard'], capture_output=True, text=True, env=ENV, cwd=ROOT)
    rep = json.load(open(os.path.join(ROOT, 'scripts/mainboard_drc.json'), encoding='utf-8'))
    u = len(rep.get('unconnected_items', []))
    e = sum(1 for v in rep.get('violations', []) if v.get('severity') == 'error')
    p = len(rep.get('schematic_parity', []))
    return u, e, p


def main():
    t0 = time.time()
    print('start DRC:', drc(), flush=True)
    for step in range(12):
        u0, e0, p0 = drc()
        if u0 == 0 and e0 == 0 and p0 == 0:
            print('MAINBOARD 100% CLEAN DRC achieved!', flush=True)
            return
        bak = os.path.join(ROOT, 'scripts', 'mb_geo_bak.kicad_pcb')
        shutil.copy(PCB, bak)
        progress = False
        # Try up to a few different target indices from this backup until one strictly reduces unconnected
        for offset in range(min(u0, 3)):
            shutil.copy(bak, PCB)
            idx = (step + offset) % u0
            try:
                p = subprocess.run([PY_K, '-u', 'scripts/geo_bridge.py', str(idx), 'exact'],
                                   capture_output=True, text=True, timeout=90, cwd=ROOT, env=ENV)
            except subprocess.TimeoutExpired:
                print(f'step {step} target {idx}: TIMEOUT in geo_bridge (80s)', flush=True)
                continue
            out_lines = [l for l in (p.stdout or '').splitlines() if ('FOUND' in l or 'NOT FOUND' in l or 'target pair' in l or 'Traceback' in l)]
            print(f'step {step} try target {idx}: rc={p.returncode} ' + ' | '.join(out_lines[-2:]), flush=True)
            u1, e1, p1 = drc()
            if e1 == 0 and p1 == 0 and u1 < u0:
                print(f'ACCEPTED! unconnected {u0} -> {u1}, errors={e1}, parity={p1}, t={time.time()-t0:.0f}s', flush=True)
                progress = True
                break
            else:
                print(f'  rejected candidate (un={u1}, err={e1}, par={p1}); restored backup', flush=True)
        if not progress:
            shutil.copy(bak, PCB)
            print(f'step {step} no monotone improvement at un={u0}; stopping monotone loop cleanly.', flush=True)
            break
    print('final DRC:', drc(), 't=', round(time.time() - t0, 1), flush=True)


if __name__ == '__main__':
    main()
