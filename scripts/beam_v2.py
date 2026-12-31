"""Exhaustive (EC11, J_BAT) seed pairs + diversity-preserving beam for the rest."""
import json
import math
import random
import time
import numpy as np

import sys
sys.path.insert(0, r'D:/prowork/2026-12-29-20-39-26/scripts')
import joint_search as js
from beam_search import clone_obs, precompute_wire_pad_cands, precompute_mount_cands, try_extras, pref_score


def main():
    t0 = time.time()
    print('Generating pools...', flush=True)
    pools = {
        'EC11': js.gen_ec11(),
        'J_BAT': js.gen_jbat(),
        'ESP32': js.gen_esp32(),
        'J_EPD': js.gen_ph(8, 'H'),
        'J_MIC': js.gen_ph(7, 'H'),
        'J_BOOT': js.gen_ph(3, 'V'),
    }

    for xc in [-21.0, -25.0, -16.0, 20.0, 14.0]:
        mic_box = (xc - 9.6, -33.0, xc + 9.6, -20.5)
        obs0 = js.build_obs(js.FIXED, mic_box)
        mb = np.array([mic_box])
        if np.any(js.gap_vec(mb, obs0['body_b'], 0.4)) or np.any(js.gap_vec(mb, obs0['pad_r'], 0.4)):
            continue
        if any(js.overlap_vec(mb, np.array([[sx0, sy0, sx1, sy1]])) for sx0, sy0, sx1, sy1, _ in js.SCREEN_SMD):
            continue

        # Static valid pools
        sv = {}
        for k, lst in pools.items():
            sv[k] = [c for c in lst if js.validate(c, obs0, is_esp=(k == 'ESP32'))]
        print(f'MIC xc={xc} static valid:', {k: len(v) for k, v in sv.items()}, flush=True)

        # Exhaustively enumerate all compatible (EC11, J_BAT) seed pairs
        seeds = []
        for e in sv['EC11']:
            snap = {k: obs0[k] for k in ('pad_r', 'body_b', 'body_z', 'channels', 'slots')}
            js.apply_cand(e, obs0)
            for j in sv['J_BAT']:
                if js.validate(j, obs0):
                    seeds.append((e, j))
            obs0['pad_r'], obs0['body_b'], obs0['body_z'], obs0['channels'], obs0['slots'] = \
                snap['pad_r'], snap['body_b'], snap['body_z'], snap['channels'], snap['slots']
        print(f'  compatible (EC11, JBAT) seed pairs: {len(seeds)}', flush=True)
        if not seeds:
            continue

        wire_cands = precompute_wire_pad_cands(mic_box)
        mount_cands = precompute_mount_cands(mic_box)

        # Each seed is a distinct beam state at depth 2
        beam = []
        for e, j in seeds:
            bobs = clone_obs(obs0)
            js.apply_cand(e, bobs)
            js.apply_cand(j, bobs)
            bch = {'EC11': e, 'J_BAT': j}
            # prefer shaft in bottom-right (xd~23, yd~-21) and JBAT near bottom
            xd, yd = e['shaft_dev']
            sc = -abs(xd - 22.0) - abs(yd - (-22.0)) * 0.5
            beam.append((sc, bobs, bch))

        order_rest = ['ESP32', 'J_EPD', 'J_MIC', 'J_BOOT']
        BEAM = 300
        for depth, name in enumerate(order_rest):
            # pre-score pool
            base_pool = sv[name]
            base_sc = [pref_score(name, c, xc) for c in base_pool]
            cand_new = []
            per_parent_quota = [25, 8, 6, 8][depth]
            for bscore, bobs, bch in beam:
                rng = random.Random(depth * 100003 + int(abs(bscore) * 97) + len(bch) * 31 + int(bobs['pad_r'].sum() % 997))
                # score with random jitter per parent
                scores = [(base_sc[i] + rng.uniform(0, 25.0), i) for i in range(len(base_pool))]
                scores.sort(reverse=True)
                added = 0
                for _, i in scores:
                    c = base_pool[i]
                    # skip if identical to J_BAT overlap? validate handles
                    if js.validate(c, bobs, is_esp=(name == 'ESP32')):
                        nobs = clone_obs(bobs)
                        js.apply_cand(c, nobs)
                        nch = dict(bch)
                        nch[name] = c
                        ns = bscore + base_sc[i] * 0.3
                        cand_new.append((ns, rng.random(), nobs, nch))
                        added += 1
                        if added >= per_parent_quota:
                            break
            cand_new.sort(key=lambda t: (-t[0], t[1]))
            # diversity cap: limit how many entries share the same EC11+JBAT+E(... ) prefix positions
            seen = set()
            prefix_count = {}
            beam_new = []
            for ns, r, nobs, nch in cand_new:
                sig = tuple((nm, round(nch[nm]['ox'], 2), round(nch[nm]['oy'], 2), nch[nm]['deg']) for nm in ['EC11', 'J_BAT'] + order_rest[:depth + 1])
                if sig in seen:
                    continue
                # cap prefix diversity: key on EC11+JBAT + this stage pos
                pkey = (nch['EC11']['ox'], nch['EC11']['oy'], nch['EC11']['deg'],
                        nch[name]['ox'], nch[name]['oy'], nch[name]['deg'])
                if prefix_count.get(pkey, 0) >= 3:
                    continue
                prefix_count[pkey] = prefix_count.get(pkey, 0) + 1
                seen.add(sig)
                beam_new.append((ns, nobs, nch))
                if len(beam_new) >= BEAM:
                    break
            beam = beam_new
            print(f'  stage {name}: beam {len(beam)} (cand {len(cand_new)}) {time.time()-t0:.1f}s', flush=True)
            if not beam:
                break

        for bi, (bs, bobs, bch) in enumerate(beam):
            r = try_extras(bobs, wire_cands, mount_cands, bobs['esp_ko'])
            if r is None:
                continue
            wp, mh = r
            print(f'*** COMPLETE SOLUTION FOUND! MIC xc={xc}, beam idx {bi}, time {time.time()-t0:.1f}s', flush=True)
            wire_xs = sorted(set(round(p[1], 2) for p in wp['pads']))
            out = {
                'mic': {'xc_dev': xc, 'module_box_k': list(mic_box), 'duct_box_k': [xc - 6.0, -32.3, xc + 6.0, -22.5]},
                'wire_pads': {'xs': wire_xs, 'y': wp['pads'][0][2]},
                'mount_holes': mh,
            }
            for name in ['EC11', 'J_BAT'] + order_rest:
                c = bch[name]
                out[name] = {'ox': c['ox'], 'oy': c['oy'], 'deg': c['deg'],
                             'pads': [(p[0], p[1], p[2]) for p in c['pads']]}
                if 'shaft_dev' in c:
                    out[name]['shaft_dev'] = list(c['shaft_dev'])
                if name == 'ESP32':
                    out[name]['ko'] = list(c['ko'])
                    out[name]['body'] = list(c['body'])
            for name, f in js.FIXED.items():
                out[name] = {'ox': f['ox'], 'oy': f['oy'], 'deg': f['deg'], 'fixed': True,
                             'pads': [(p[0], p[1], p[2]) for p in f['pads']]}
            json.dump(out, open(r'D:/prowork/2026-12-29-20-39-26/scripts/tht_solution.json', 'w'), indent=2)
            js.plot_solution(out)
            print(json.dumps({k: {kk: vv for kk, vv in v.items() if kk != 'pads'} if isinstance(v, dict) else v for k, v in out.items()}, ensure_ascii=False, indent=1), flush=True)
            return
    print('No solution found in beam_v2', flush=True)


if __name__ == '__main__':
    main()
