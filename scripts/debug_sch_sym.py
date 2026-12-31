import os, sys, subprocess, copy
sys.path.insert(0, r'D:/prowork/2026-12-29-20-39-26/scripts')
from kisexp import parse_sexp, sexp_dumps

ROOT = r'D:/prowork/2026-12-29-20-39-26'
CLI = os.path.join(ROOT, '.tools/kicad/bin/kicad-cli.exe')

print('=== sym-lib-table ===')
print(open(os.path.join(ROOT, 'hardware/mainboard/sym-lib-table'), encoding='utf-8').read())

sch_path = os.path.join(ROOT, 'hardware/mainboard/mainboard.kicad_sch')
sch = parse_sexp(open(sch_path, encoding='utf-8').read())

# get lib_symbols and instances
lib_idx = next(i for i, c in enumerate(sch) if isinstance(c, list) and c and c[0] == 'lib_symbols')
lib_syms = sch[lib_idx][1:]

inst_idx = [i for i, c in enumerate(sch) if isinstance(c, list) and c and c[0] == 'symbol' and len(c) > 1 and isinstance(c[1], list) and c[1][0] == 'lib_id']

def short_of_inst(s):
    return str(s[1][1]).split(':')[1]


def test_subset(keep_shorts):
    keep = set(keep_shorts)
    t = copy.deepcopy(sch)
    for i, c in enumerate(t):
        if isinstance(c, list) and c and c[0] == 'lib_symbols':
            t[i] = ['lib_symbols'] + [s for s in lib_syms if str(s[1]).split(':')[1] in keep]
    t = [c for c in t if not (isinstance(c, list) and c and c[0] == 'symbol' and len(c) > 1 and isinstance(c[1], list) and c[1][0] == 'lib_id' and str(c[1][1]).split(':')[1] not in keep)]
    tmp = os.path.join(ROOT, '.research/main_probe.kicad_sch')
    open(tmp, 'w', encoding='utf-8').write(sexp_dumps(t))
    # also place sym-lib-table in .research pointing absolute path to InkMate lib
    st = '(sym_lib_table (version 7) (lib (name "InkMate") (type "KiCad") (uri "D:/prowork/2026-12-29-20-39-26/hardware/lib/InkMate.kicad_sym") (options "") (descr "InkMate")))\n'
    open(os.path.join(ROOT, '.research/sym-lib-table'), 'w', encoding='utf-8').write(st)
    ft = '(fp_lib_table (version 7) (lib (name "InkMate") (type "KiCad") (uri "D:/prowork/2026-12-29-20-39-26/hardware/lib/InkMate.pretty") (options "") (descr "InkMate")))\n'
    open(os.path.join(ROOT, '.research/fp-lib-table'), 'w', encoding='utf-8').write(ft)
    r = subprocess.run([CLI, 'sch', 'erc', '--format', 'json', '-o', os.path.join(ROOT, '.research/main_probe_erc.json'), tmp],
                       capture_output=True, text=True)
    return r.returncode == 0


all_shorts = [str(s[1]).split(':')[1] for s in lib_syms]
# test each symbol short individually for fast pinpoint (up to 27 tests ~ 60s; do bisect first)
cands = all_shorts[:]
if not test_subset(cands):
    # bisect on whether subset loads cleanly
    def ok_group(g):
        return test_subset(g) if g else True
    # find all individually failing by testing groups recursively
    def find_bad(g):
        if not test_subset(g):
            if len(g) == 1:
                return list(g)
            mid = len(g) // 2
            return find_bad(g[:mid]) + find_bad(g[mid:])
        return []
    bad = find_bad(cands)
    print('FAILING SYMBOL SHORTS:', bad)
    for s in lib_syms:
        if str(s[1]).split(':')[1] in bad:
            from kisexp import sexp_dumps as sd
            print('--- bad symbol node:', sd(s)[:2500])
else:
    print('lib_symbols subset alone loads -> problem in placed instances or connections!')
