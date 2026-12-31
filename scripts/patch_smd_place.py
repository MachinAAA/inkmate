p = r'D:/prowork/2026-12-29-20-39-26/scripts/place_smd.py'
s = open(p, encoding='utf-8').read()
s = s.replace("idx_rand = rng.choice(len(cents), size=min(40, len(cents)), replace=False)",
              "idx_rand = rng.sample(range(len(cents)), min(40, len(cents)))")
open(p, 'w', encoding='utf-8').write(s)
print('patched rng.sample')
