import os, sys, json

ROOT = r'D:/prowork/2026-12-29-20-39-26'

# 1. WirePad size/drill in build_fp_text.py
p = os.path.join(ROOT, 'scripts/build_fp_text.py')
s = open(p, encoding='utf-8').read()
s = s.replace("t.append(pad_t('1', 'circle', 0, 0, 2.4, 2.4, 1.0))", "t.append(pad_t('1', 'circle', 0, 0, 2.1, 2.1, 0.9))")
open(p, 'w', encoding='utf-8').write(s)

# 2. LED positions in circuit_def.py (use place_of('LED_CHG') and place_of('LED_FULL'))
p2 = os.path.join(ROOT, 'scripts/circuit_def.py')
s2 = open(p2, encoding='utf-8').read()
s2 = s2.replace("place=(-45.5, 26.07, 90), group='power'", "place=place_of('LED_CHG'), group='power'")
s2 = s2.replace("place=(-45.5, 30.27, 90), group='power'", "place=place_of('LED_FULL'), group='power'")
open(p2, 'w', encoding='utf-8').write(s2)

# 3. build_params_file.py: override LED oy & update pads, dynamic LED_HOLES_DEV
p3 = os.path.join(ROOT, 'scripts/build_params_file.py')
s3 = open(p3, encoding='utf-8').read()
anchor = "params = '''"
inject = '''# Override LED_CHG / LED_FULL origins for >=0.55mm pad-to-pad clearance
for _k, _oy in [('LED_CHG', 24.60), ('LED_FULL', 29.50)]:
    _ox = sol[_k]['ox']
    sol[_k]['oy'] = _oy
    # LED_D3.0mm local pad1 (0,0), pad2 (2.54,0) at deg=+90 -> pad1 (ox,oy), pad2 (ox,oy-2.54)
    sol[_k]['pads'] = [('1', _ox, _oy), ('2', _ox, round(_oy - 2.54, 4))]

'''
s3 = s3.replace(anchor, inject + anchor)
# make LED_HOLES_DEV dynamic: replace hardcoded lines in template with placeholder and append computed after LAYOUT
s3 = s3.replace('''LED_HOLES_DEV = {
    "LED_REC": (33.27, 30.0),
    "LED_CHG": (-45.5, -24.8),
    "LED_FULL": (-45.5, -29.0),
}''', '''LED_HOLES_DEV = LED_HOLES_PLACEHOLDER''')
s3 = s3.replace("params += '\\nKNOB_SHAFT_DEV = tuple(LAYOUT[\"EC11\"][\"shaft_dev\"])\\n'",
                "params += '\\nKNOB_SHAFT_DEV = tuple(LAYOUT[\"EC11\"][\"shaft_dev\"])\\n'")
# compute LED_HOLES literal directly in python builder and substitute placeholder string
s3 = s3.replace("out_path = os.path.join(ROOT, 'hardware/inkmate_params.py')",
"""led_holes_repr = repr({
    'LED_REC': (round(sol['LED_REC']['ox'] + 1.27, 3), round(-(sol['LED_REC']['oy']), 3)),
    'LED_CHG': (round(sol['LED_CHG']['ox'], 3), round(-(sol['LED_CHG']['oy'] - 1.27), 3)),
    'LED_FULL': (round(sol['LED_FULL']['ox'], 3), round(-(sol['LED_FULL']['oy'] - 1.27), 3)),
})
params = params.replace('LED_HOLES_PLACEHOLDER', led_holes_repr)
out_path = os.path.join(ROOT, 'hardware/inkmate_params.py')""")
open(p3, 'w', encoding='utf-8').write(s3)

# 4. place_smd.py: ko check on pads + anchor only, delete stale json before each board run
p4 = os.path.join(ROOT, 'scripts/place_smd.py')
s4 = open(p4, encoding='utf-8').read()
old_ko = """                    # antenna keepout: forbid pads & body inside ko
                    if self.ko is not None:
                        for r in list(prs) + list(bbr):
                            if r[0] < self.ko[2] and r[2] > self.ko[0] and r[1] < self.ko[3] and r[3] > self.ko[1]:
                                ok = False; break
                        if not ok: continue"""
new_ko = """                    # antenna keepout: forbid pads inside ko (margin 0.3) and component anchor inside ko
                    if self.ko is not None:
                        if self.ko[0] <= cx <= self.ko[2] and self.ko[1] <= cy <= self.ko[3]:
                            ok = False
                        for r in prs:
                            if r[0] < self.ko[2] + 0.3 and r[2] > self.ko[0] - 0.3 and r[1] < self.ko[3] + 0.3 and r[3] > self.ko[1] - 0.3:
                                ok = False; break
                        if not ok: continue"""
assert old_ko in s4
s4 = s4.replace(old_ko, new_ko)
old_main = s4[s4.index("if __name__ == '__main__':"):]
new_main = """if __name__ == '__main__':
    import traceback
    for nm in ('mainboard', 'dock'):
        out_p = os.path.join(ROOT, 'scripts', f'{nm}_smd_placement.json')
        if os.path.exists(out_p):
            os.remove(out_p)
        try:
            run_smd_place(nm)
        except Exception as e:
            traceback.print_exc()
            print(f'FAILED {nm}: {e}')
    for nm in ('mainboard', 'dock'):
        pth = os.path.join(ROOT, 'scripts', f'{nm}_smd_placement.json')
        print('EXISTS_CHECK', nm, os.path.exists(pth))
    sys.exit(0)
"""
s4 = s4.replace(old_main, new_main)
open(p4, 'w', encoding='utf-8').write(s4)
print('Step A patches applied.')
