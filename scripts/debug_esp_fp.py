import sys, os, subprocess, shutil
sys.path.insert(0, r'D:/prowork/2026-12-29-20-39-26/scripts')
from kisexp import parse_sexp, sexp_dumps

orig = r'D:/prowork/2026-12-29-20-39-26/.tools/kicad/share/kicad/footprints/RF_Module.pretty/ESP32-S3-WROOM-1.kicad_mod'
t_orig = parse_sexp(open(orig, encoding='utf-8').read())
t_ours = parse_sexp(open(r'D:/prowork/2026-12-29-20-39-26/hardware/lib/InkMate.pretty/ESP32-S3-WROOM-1.kicad_mod', encoding='utf-8').read())

tdir = r'D:/prowork/2026-12-29-20-39-26/.research/esp_probe.pretty'
if os.path.exists(tdir): shutil.rmtree(tdir)
os.makedirs(tdir)
code = r'D:/prowork/2026-12-29-20-39-26/scripts/probe_fp.py'

def test_variants(trees):
    names = []
    for nm, tr in trees:
        open(os.path.join(tdir, nm + '.kicad_mod'), 'w', encoding='utf-8').write(sexp_dumps(tr))
        names.append(nm)
    r = subprocess.run([r'D:/prowork/2026-12-29-20-39-26/.tools/kicad/bin/python.exe', code, tdir] + names, capture_output=True, text=True)
    return r.stdout.strip().split('BADLIST=')[1].split(',')

print('orig parsed & dumped:', test_variants([('A', t_orig)]))

# test removing '' and '41' non-smd only (no F.CrtYd change, no added fp_rect)
def filtered(drop_fp=True, add_rect=False, drop_41=True, drop_empty=True):
    new_children = []
    for c in t_orig[1:]:
        if isinstance(c, list) and c:
            if c[0] == 'pad':
                pnum = str(c[1])
                is_smd = (len(c) > 2 and c[2] == 'smd')
                if drop_empty and pnum == '': continue
                if drop_41 and pnum == '41' and not is_smd: continue
            if drop_fp and c[0] in ('fp_line','fp_rect','fp_circle','fp_arc','fp_poly'):
                # layer
                lay = next((x[1] for x in c if isinstance(x, list) and x and x[0]=='layer'), None)
                if lay == 'F.CrtYd': continue
        new_children.append(c)
    tr = [t_orig[0], t_orig[1]] + new_children
    if add_rect:
        tr.insert(-1, ['fp_rect', ['start', '-9.5', '-13.25'], ['end', '9.5', '13.25'], ['stroke', ['width', '0.05'], ['type', 'solid']], ['fill', 'no'], ['layer', 'F.CrtYd']])
    return tr

print('drop nothing (just roundtrip via filtered False):', test_variants([('B', filtered(False, False, False, False))]))
print('drop empty only:', test_variants([('C', filtered(False, False, False, True))]))
print('drop 41 non-smd only:', test_variants([('D', filtered(False, False, True, False))]))
print('drop crtYd only:', test_variants([('E', filtered(True, False, False, False))]))
print('add rect only:', test_variants([('F', filtered(False, True, False, False))]))
print('all changes:', test_variants([('G', filtered(True, True, True, True))]))
