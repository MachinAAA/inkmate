# Use Edit-like exact assertions in Python file (clean, no bash quoting issues)
ROOT = r'D:/prowork/2026-12-29-20-39-26'

# 1. BUZ oy=6.2 in build_params_file & dynamic BUZ_SOUND_HOLE_DEV
p = ROOT + '/scripts/build_params_file.py'
s = open(p, encoding='utf-8').read()
old_ov = """# Override LED_CHG / LED_FULL origins for >=0.55mm pad-to-pad clearance"""
new_ov = """# Override BUZ oy=6.2 so pad-to-P1-notch bottom copper clearance >=0.8mm
_bx = sol['BUZ']['ox']
sol['BUZ']['oy'] = 6.2
sol['BUZ']['deg'] = 90
sol['BUZ']['pads'] = [('1', _bx, 8.7), ('2', _bx, 3.7)]

# Override LED_CHG / LED_FULL origins for >=0.55mm pad-to-pad clearance"""
assert old_ov in s
s = s.replace(old_ov, new_ov)
s = s.replace('KNOB_SHAFT_DEV = tuple(LAYOUT["EC11"]["shaft_dev"])',
              'KNOB_SHAFT_DEV = tuple(LAYOUT["EC11"]["shaft_dev"])\nBUZ_SOUND_HOLE_DEV = (LAYOUT["BUZ"]["ox"], round(-LAYOUT["BUZ"]["oy"], 3))')
s = s.replace('BUZ_SOUND_HOLE_DEV = (45.3, -5.6)', '')
open(p, 'w', encoding='utf-8').write(s)

# 2. circuit_def BZ1 place from LAYOUT
p2 = ROOT + '/scripts/circuit_def.py'
s2 = open(p2, encoding='utf-8').read()
assert 'place=(45.3, 5.6, 90)' in s2
s2 = s2.replace('place=(45.3, 5.6, 90)', "place=place_of('BUZ')")
open(p2, 'w', encoding='utf-8').write(s2)

# 3. place_ic_anchors.py: fix USLOT_B full envelope and sequential non-overlapping diverse selection
p3 = ROOT + '/scripts/place_ic_anchors.py'
s3 = open(p3, encoding='utf-8').read()
old_us = "USLOT_B = [(-49.5 + 100, u - 3.4 + 100, -47.1 + 100, u + 3.4 + 100) for u in (-25.55, 7.55)]"
new_us = "USLOT_B = [(-49.5 + 100, u - 3.4 + 100, -43.7 + 100, u + 3.4 + 100) for u in (-25.55, 7.55)]  # include semicircle to Xk=-43.7 (board 56.3)"
assert old_us in s3
s3 = s3.replace(old_us, new_us)

# replace run_trial greedy sampling with full-list scoring among top random candidates (choose among top 12 valid by score for diversity)
s3 = s3.replace("idxs = list(range(len(meta)))\n            rr.shuffle(idxs)", "idxs = list(range(len(meta)))\n            rr.shuffle(idxs)")
old_vs = "sub_meta = [meta[i] for i in idxs[:600]]"
new_vs = "sub_meta = [meta[i] for i in idxs[:1500]]"
assert old_vs in s3
s3 = s3.replace(old_vs, new_vs)
old_bst = "if best_sc is None or False: pass"  # placeholder not present
old_inner = """            best_item = None; best_sc = 1e18
            for item in valid_sub:
                cx, cy, deg, prs, bbr, pg = item
                # score: sum over non-GND nets of distance from candidate pads to mean of existing net pts (or bbox span)
                sc_cost = 0.0
                cnt = 0
                # also special attraction for U2 to USB pads + ESP UART balance
                for p in pg:
                    n = c['pin_nets'].get(p['num'])
                    if n and n != 'GND':
                        px_, py_ = cx + p['dx'], cy + p['dy']
                        ex_pts = net_pts.get(n, [])
                        if ex_pts:
                            # min distance to existing net pads (pulls component right next to its partner pad!)
                            dmin = min(math.hypot(px_ - ex[0], py_ - ex[1]) for ex in ex_pts)
                            sc_cost += dmin * (2.0 if len(ex_pts) <= 2 else 0.7)
                            cnt += 1
                # tiny tiebreak random
                sc_cost = sc_cost / max(cnt, 1) + rr.uniform(0, 4.0)
                if sc_cost < best_sc:
                    best_sc = sc_cost; best_item = item
            item = best_item"""
new_inner = """            scored_list = []
            for item in valid_sub:
                cx, cy, deg, prs, bbr, pg = item
                sc_cost = 0.0
                cnt = 0
                for p in pg:
                    n = c['pin_nets'].get(p['num'])
                    if n and n != 'GND':
                        px_, py_ = cx + p['dx'], cy + p['dy']
                        ex_pts = net_pts.get(n, [])
                        if ex_pts:
                            dmin = min(math.hypot(px_ - ex[0], py_ - ex[1]) for ex in ex_pts)
                            sc_cost += dmin * (1.5 if len(ex_pts) <= 2 else 0.5)
                            cnt += 1
                sc_cost = sc_cost / max(cnt, 1)
                scored_list.append((sc_cost, item))
            scored_list.sort(key=lambda t: t[0])
            # pick among top 15 with slight randomness for diverse clusters
            item = scored_list[rr.randrange(min(15, len(scored_list)))][1]"""
assert old_inner in s3
s3 = s3.replace(old_inner, new_inner)
open(p3, 'w', encoding='utf-8').write(s3)
print('Patched build_params, circuit_def, place_ic_anchors.')
