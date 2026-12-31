p = r'D:/prowork/2026-12-29-20-39-26/scripts/build_libs.py'
s = open(p, encoding='utf-8').read()
s = s.replace('from kisexp import SymbolLibIndex, parse_sexp, sexp_dumps, children, first_child, u5, Bare',
              'from kisexp import SymbolLibIndex, parse_sexp, sexp_dumps, children, first_child, u5, Bare, Quoted')
s = s.replace("['number', num, ['effects', ['font', ['size', '1.0', '1.0']]]]",
              "['number', Quoted(str(num)), ['effects', ['font', ['size', '1.0', '1.0']]]]")
open(p, 'w', encoding='utf-8').write(s)

p2 = r'D:/prowork/2026-12-29-20-39-26/scripts/gen_schematics.py'
s2 = open(p2, encoding='utf-8').read()
old = """    gx, gy = (30.0, 30.0)
    sb.add_power('GND', gx, gy)
    sb.add_power('+3V3', gx + 15.24, gy)
    # place PWR_FLAGs in neat row near bottom-left free area
    fx0, fy0 = (30.0, 700.0 if not is_dock else 400.0)"""
new = """    gx, gy = (30.48, 30.48)
    sb.add_power('GND', gx, gy)
    if '+3V3' in net_ets:
        sb.add_power('+3V3', gx + 15.24, gy)
    # place PWR_FLAGs in neat row near bottom-left free area
    fx0, fy0 = (30.48, round((698.5 if not is_dock else 400.0) / 2.54) * 2.54)"""
assert old in s2
s2 = s2.replace(old, new)
open(p2, 'w', encoding='utf-8').write(s2)
print('patched libs and schematics scripts')
