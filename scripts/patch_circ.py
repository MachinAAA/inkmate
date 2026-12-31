p = r'D:/prowork/2026-12-29-20-39-26/scripts/circuit_def.py'
s = open(p, encoding='utf-8').read()
s = s.replace("return self.add(None, 'R', value, FP_R, {'1': n1, '2': n2}, group='passive',",
              "return self.add(None, 'R', value, FP_R, {'1': n1, '2': n2}, group=group,")
s = s.replace("return self.add(None, 'C', value, FP_C, {'1': n1, '2': n2}, group='passive',",
              "return self.add(None, 'C', value, FP_C, {'1': n1, '2': n2}, group=group,")
open(p, 'w', encoding='utf-8').write(s)

p2 = r'D:/prowork/2026-12-29-20-39-26/scripts/gen_schematics.py'
s2 = open(p2, encoding='utf-8').read()
s2 = s2.replace("    groups_order = ['dock', 'usb', 'power', 'mcu', 'tf', 'mic', 'hmi', 'mech']",
                "    groups_order = list(dict.fromkeys(c.get('group', 'misc') for c in comps))")
old = "    out = {}\n    for g in groups_order:"
new = "    for gi, g in enumerate(groups_order):\n        if g not in band_starts:\n            band_starts[g] = (1400, 50 + (gi % 4) * 330)\n    out = {}\n    for g in groups_order:"
assert old in s2
s2 = s2.replace(old, new)
open(p2, 'w', encoding='utf-8').write(s2)
print('patched')
