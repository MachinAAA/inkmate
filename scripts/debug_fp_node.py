import sys, os, subprocess, shutil
sys.path.insert(0, r'D:/prowork/2026-12-29-20-39-26/scripts')
from kisexp import sexp_dumps

src = open(r'D:/prowork/2026-12-29-20-39-26/scripts/build_fp_text.py').read().split('# Validate all footprints')[0]
captured = {}
ns = {'captured': captured}
exec(src.replace('def save_fp(t):', 'def save_fp(t):\n    captured[t[1]] = t\n    return\n'), ns)
t = captured['EC11_Vert_Switch_5P']
filt = [c for c in t[2:] if not (isinstance(c, list) and c and c[0] == 'embedded_fonts')]

tdir = r'D:/prowork/2026-12-29-20-39-26/.research/probe_pretty.pretty'
if os.path.exists(tdir):
    shutil.rmtree(tdir)
os.makedirs(tdir)

base = ['footprint', 'NAME_PLACEHOLDER', ['version', '20241229'], ['generator', 'test'], ['layer', 'F.Cu']]
names = []
for i, c in enumerate(filt):
    nm = f'P{i}'
    tt = ['footprint', nm] + base[2:] + [c]
    open(os.path.join(tdir, nm + '.kicad_mod'), 'w', encoding='utf-8').write(sexp_dumps(tt))
    names.append(nm)

# also test full unmodified t
full_name = 'FULL'
open(os.path.join(tdir, full_name + '.kicad_mod'), 'w', encoding='utf-8').write(sexp_dumps(t))
names.append(full_name)

code_path = r'D:/prowork/2026-12-29-20-39-26/scripts/probe_fp.py'
open(code_path, 'w', encoding='utf-8').write(
    "import sys, pcbnew\n"
    "d = sys.argv[1]\n"
    "bad = []\n"
    "for n in sys.argv[2:]:\n"
    "    fp = pcbnew.FootprintLoad(d, n)\n"
    "    if fp is None:\n"
    "        bad.append(n)\n"
    "print('BADLIST=' + ','.join(bad))\n"
)
r = subprocess.run([r'D:/prowork/2026-12-29-20-39-26/.tools/kicad/bin/python.exe', code_path, tdir] + names,
                   capture_output=True, text=True)
print(r.stdout.strip(), r.stderr.strip())
bad = r.stdout.strip().split('BADLIST=')[1].split(',')
for b in bad:
    if b.startswith('P') and b[1:].isdigit():
        print('BAD NODE', b, sexp_dumps(filt[int(b[1:])]))
