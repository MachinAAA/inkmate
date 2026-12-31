import copy

# Patch build_libs.py: write lib file with unprefixed top symbol names
p = r'D:/prowork/2026-12-29-20-39-26/scripts/build_libs.py'
s = open(p, encoding='utf-8').read()
old = """open(os.path.join(LIB_DIR, 'InkMate.kicad_sym'), 'w', encoding='utf-8').write(sexp_dumps(out_tree) + '\\n')"""
new = """# Standalone library uses unprefixed symbol names (KiCad adds lib nickname)
out_tree_lib = ['kicad_sym'] + list(out_tree[1:])
for idx_o, item in enumerate(out_tree_lib):
    if isinstance(item, list) and item and item[0] == 'symbol':
        nm = str(item[1])
        short_nm = nm.split(':', 1)[1] if ':' in nm else nm
        item[1] = Quoted(short_nm)
open(os.path.join(LIB_DIR, 'InkMate.kicad_sym'), 'w', encoding='utf-8').write(sexp_dumps(out_tree_lib) + '\\n')"""
assert old in s
s = s.replace(old, new)
open(p, 'w', encoding='utf-8').write(s)

# Patch sch_gen.py: lib_nodes keyed by unprefixed short and embedded lib_symbols with InkMate:short name
p2 = r'D:/prowork/2026-12-29-20-39-26/scripts/sch_gen.py'
s2 = open(p2, encoding='utf-8').read()
old_b = """        lib_syms = ['lib_symbols']
        for short in sorted(self.used_shorts):
            lib_syms.append(self.lib_nodes[short])"""
new_b = """        lib_syms = ['lib_symbols']
        for short in sorted(self.used_shorts):
            nd = copy.deepcopy(self.lib_nodes[short])
            nd[1] = Quoted(f'InkMate:{short}')
            lib_syms.append(nd)"""
assert old_b in s2
s2 = s2.replace(old_b, new_b)
s2 = s2.replace('import math\n', 'import math\nimport copy\n', 1)
open(p2, 'w', encoding='utf-8').write(s2)
print('patched symbol prefix handling')
