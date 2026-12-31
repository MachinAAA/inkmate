import os, sys, subprocess, copy
sys.path.insert(0, r'D:/prowork/2026-12-29-20-39-26/scripts')
from kisexp import parse_sexp, sexp_dumps

ROOT = r'D:/prowork/2026-12-29-20-39-26'
CLI = os.path.join(ROOT, '.tools/kicad/bin/kicad-cli.exe')
d = os.path.join(ROOT, '.research/sch_smoke')
orig_demo = os.path.join(ROOT, '.tools/kicad/share/kicad/demos/custom_pads_test/custom_pads_test.kicad_sch')
smoke_raw = open(os.path.join(d, 'smoke.kicad_sch'), encoding='utf-8').read()
smoke = parse_sexp(smoke_raw)


def run_case(name, tree):
    p = os.path.join(d, f'test_{name}.kicad_sch')
    open(p, 'w', encoding='utf-8').write(sexp_dumps(tree))
    r = subprocess.run([CLI, 'sch', 'erc', '--format', 'json', '-o', os.path.join(d, f'erc_{name}.json'), p],
                       capture_output=True, text=True)
    msg = (r.stdout + r.stderr).strip().replace('\n', ' ')[:120]
    print(f'{name}: rc={r.returncode} msg={msg}')


# 1. official demo roundtrip via serializer
run_case('official_rt', parse_sexp(open(orig_demo, encoding='utf-8').read()))

# 2. official demo raw copy
p_raw = os.path.join(d, 'test_raw_copy.kicad_sch')
open(p_raw, 'w', encoding='utf-8').write(open(orig_demo, encoding='utf-8').read())
r = subprocess.run([CLI, 'sch', 'erc', '--format', 'json', '-o', os.path.join(d, 'erc_raw.json'), p_raw], capture_output=True, text=True)
print('raw_copy:', r.returncode, (r.stdout + r.stderr).strip()[:100])

# 3. smoke without title_block and text
t2 = copy.deepcopy(smoke)
t2 = [c for c in t2 if not (isinstance(c, list) and c and c[0] in ('title_block', 'text'))]
run_case('no_title_text', t2)

# 4. smoke with empty lib_symbols and no placed symbols (only wires/labels)
t3 = copy.deepcopy(smoke)
out3 = []
for c in t3:
    if isinstance(c, list) and c and c[0] == 'lib_symbols':
        out3.append(['lib_symbols'])
    elif isinstance(c, list) and c and c[0] == 'symbol' and len(c) > 1 and isinstance(c[1], list):
        continue
    else:
        out3.append(c)
run_case('empty_symbols', out3)

# 5. smoke with lib_symbols only one symbol (R) and instances only R1
t4 = copy.deepcopy(smoke)
for i, c in enumerate(t4):
    if isinstance(c, list) and c and c[0] == 'lib_symbols':
        syms = [s for s in c[1:] if s[1] == 'InkMate:R']
        t4[i] = ['lib_symbols'] + syms
t4 = [c for c in t4 if not (isinstance(c, list) and c and c[0] == 'symbol' and len(c) > 1 and isinstance(c[1], list) and c[1][1] != 'InkMate:R')]
run_case('only_R', t4)
