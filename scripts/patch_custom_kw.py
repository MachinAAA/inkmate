# Patch build_fp_text.py keywords to Bare
p = r'D:/prowork/2026-12-29-20-39-26/scripts/build_fp_text.py'
s = open(p, encoding='utf-8').read()
s = s.replace('from kisexp import parse_sexp, sexp_dumps, children, Quoted', 'from kisexp import parse_sexp, sexp_dumps, children, Quoted, Bare')
s = s.replace("['type', 'solid']", "['type', Bare('solid')]")
s = s.replace("['fill', 'no']", "['fill', Bare('no')]")
s = s.replace("['attr', 'smd' if attr == 'smd' else 'through_hole']", "['attr', Bare('smd' if attr == 'smd' else 'through_hole')]")
s = s.replace("return ['pad', Quoted(str(num)) if str(num) else '', 'smd', shape,", "return ['pad', Quoted(str(num)) if str(num) else '', Bare('smd'), Bare(shape),")
s = s.replace("return ['pad', '', 'np_thru_hole', shape,", "return ['pad', '', Bare('np_thru_hole'), Bare(shape),")
s = s.replace("return ['pad', Quoted(str(num)), 'thru_hole', shape,", "return ['pad', Quoted(str(num)), Bare('thru_hole'), Bare(shape),")
s = s.replace("['drill', 'oval',", "['drill', Bare('oval'),")
s = s.replace("t[i] = ['attr', 'exclude_from_pos_files', 'exclude_from_bom']", "t[i] = ['attr', Bare('exclude_from_pos_files'), Bare('exclude_from_bom')]")
open(p, 'w', encoding='utf-8').write(s)

# Patch build_libs.py custom symbol keywords to Bare and skip its broken subprocess footprint build (call build_fp_text.py instead)
p2 = r'D:/prowork/2026-12-29-20-39-26/scripts/build_libs.py'
s2 = open(p2, encoding='utf-8').read()
s2 = s2.replace('from kisexp import SymbolLibIndex, parse_sexp, sexp_dumps, children, first_child, u5',
                'from kisexp import SymbolLibIndex, parse_sexp, sexp_dumps, children, first_child, u5, Bare')
# in new symbol nodes, keywords that appear as value atoms:
s2 = s2.replace("['exclude_from_sim', 'no'], ['in_bom', 'yes'], ['on_board', 'yes']",
                "['exclude_from_sim', Bare('no')], ['in_bom', Bare('yes')], ['on_board', Bare('yes')]")
s2 = s2.replace("['pin', et, 'line',", "['pin', Bare(et), Bare('line'),")
s2 = s2.replace("['type', 'default']", "['type', Bare('default')]")
s2 = s2.replace("['fill', ['type', 'background']]", "['fill', ['type', Bare('background')]]")
s2 = s2.replace("new_top.append([k, dv])", "new_top.append([k, Bare(dv)])")
# Replace bottom subprocess build of broken fp script with call to build_fp_text.py
cut = s2.index("script_path = os.path.join(ROOT, 'scripts/build_fps_kicad.py')")
s2 = s2[:cut] + "subprocess.run([os.path.join(ROOT, '.venv/Scripts/python.exe'), os.path.join(ROOT, 'scripts/build_fp_text.py')], check=True)\nprint('Symbol & footprint libs built cleanly.')\n"
open(p2, 'w', encoding='utf-8').write(s2)
print('patched both scripts')
