"""Beam-search joint layout solver (fast, diverse, unbuffered progress)."""
import json
import math
import random
import time
import numpy as np

import sys
sys.path.insert(0, r'D:/prowork/2026-12-29-20-39-26/scripts')
import joint_search as js

CUT, P1N, USLOT_RECTS = js.CUT, js.P1N, js.USLOT_RECTS


def clone_obs(o):
    return {k: (v.copy() if isinstance(v, np.ndarray) else v) for k, v in o.items()}


def precompute_wire_pad_cands(mic_box):
    obs = js.build_obs(js.FIXED, mic_box)
    out = []
    for pitch in (8.0, 6.0):
        for ox in range(-38, 25, 1):
            for oy in range(-31, -10, 1):
                pads = [('1', float(ox + i * pitch), float(oy), 1.1, 1.1, 0.5, 'tht') for i in range(4)]
                c = {'pads': pads, 'bodies': [], 'channels': [], 'npths': []}
                if js.validate(c, obs, pad_gap=0.9):
                    out.append(c)
    return out


def precompute_mount_cands(mic_box):
    obs = js.build_obs(js.FIXED, mic_box)
    out = []
    mb = np.array([mic_box])
    for mx10 in range(-455, 456, 10):
        for my10 in range(-295, 296, 10):
            mx, my = mx10 / 10.0, my10 / 10.0
            if mx - 1.25 < -47.2 or mx + 1.25 > 47.2 or my - 1.25 < -30.2 or my + 1.25 > 30.2:
                continue
            reserve = np.array([[mx - 2.4, my - 2.4, mx + 2.4, my + 2.4]])
            if js.rect_gap_vec(reserve, np.array([CUT]))[0][0] < 2.4: continue
            if js.rect_gap_vec(reserve, np.array([P1N]))[0][0] < 2.4: continue
            if np.any(js.rect_gap_vec(reserve, USLOT_RECTS)[0] < 2.4): continue
            if js.overlap_vec(reserve, obs['pad_r']).any() or js.gap_vec(reserve, obs['body_b'], 0.5).any():
                continue
            ok = True
            for hx, hy, hr in obs['holes_r']:
                if math.hypot(mx - hx, my - hy) < hr + 4.5:
                    ok = False; break
            if not ok:
                continue
            if js.overlap_vec(reserve, mb).any():
                continue
            # edge distance preference: near corners but not too close to edge
            out.append((mx, my))
    return out


def try_extras(obs, wire_cands, mount_cands, ko):
    # fast vectorized wire pad placement: find a set of 4 consecutive-in-net-order pads?
    # wire pads candidate list are groups of 4; filter by current obs
    rng = random.Random(obs['pad_r'].shape[0] * 7)
    # test groups in randomized order biased toward fewer remaining conflicts
    idxs = list(range(len(wire_cands)))
    rng.shuffle(idxs)
    idxs.sort(key=lambda i: abs(wire_cands[i]['pads'][0][2] - (-27.5)) + rng.uniform(0, 8))
    chosen_wp = None
    pad_r = obs['pad_r']
    slots = obs['slots']
    chans = obs['channels']
    holes = obs['holes_r']
    bodies_b = obs['body_b']
    for i in idxs:
        c = wire_cands[i]
        pr = js.pad_rects_array(c['pads'])
        if np.any(js.rect_gap_vec(pr, pad_r) < 0.9):
            continue
        if len(slots) and np.any(js.rect_gap_vec(pr, slots) < 1.0):
            continue
        if np.any(js.gap_vec(pr, bodies_b, 0.2)):
            continue
        ok = True
        for hx, hy, hr in holes:
            dx = np.maximum(np.maximum(pr[:, 0] - hx, hx - pr[:, 2]), 0.0)
            dy = np.maximum(np.maximum(pr[:, 1] - hy, hy - pr[:, 3]), 0.0)
            if np.any(np.hypot(dx, dy) < hr + 1.0):
                ok = False; break
        if not ok:
            continue
        chosen_wp = c
        break
    if chosen_wp is None:
        return None
    new_pad_r = np.vstack([pad_r, js.pad_rects_array(chosen_wp['pads'])])

    # mount holes: filter against obs + wire pads + each other, 4 corners
    avail = []
    mb_list = []
    for mx, my in mount_cands:
        sb = np.array([[mx - 2.3, my - 2.3, mx + 2.3, my + 2.3]])
        if js.overlap_vec(sb, new_pad_r).any() or js.gap_vec(sb, bodies_b, 0.4).any():
            continue
        if len(slots) and js.gap_vec(sb, slots, 0.0).any():
            continue
        if len(chans) and js.overlap_vec(sb, chans).any():
            continue
        if ko:
            if js.overlap_vec(np.array([[mx - 3.0, my - 3.0, mx + 3.0, my + 3.0]]), np.array([ko]))[0][0]:
                continue
        avail.append((mx, my))
    corners = [(-44, -28), (44, -28), (-44, 28), (44, 28)]
    chosen_mh = []
    # try several random permutations of corner order
    for attempt in range(8):
        co = corners[:]
        random.shuffle(co)
        sel = []
        for cx, cy in co:
            near = sorted(avail, key=lambda p: math.hypot(p[0] - cx, p[1] - cy) + random.uniform(0, 6))
            for p in near:
                if all(math.hypot(p[0] - q[0], p[1] - q[1]) >= 22.0 for q in sel):
                    sel.append(p)
                    break
        if len(sel) == 4:
            chosen_mh = sel
            break
    if len(chosen_mh) < 4:
        return None
    return chosen_wp, chosen_mh


def pref_score(name, c, xc):
    mx = sum(p[1] for p in c['pads']) / len(c['pads'])
    my = sum(p[2] for p in c['pads']) / len(c['pads'])
    if name == 'ESP32':
        ko = c['ko']
        ix0, iy0 = max(ko[0], -49.0), max(ko[1], -32.0)
        ix1, iy1 = min(ko[2], 49.0), min(ko[3], 32.0)
        ka_in = max(0, ix1 - ix0) * max(0, iy1 - iy0)
        # prefer antenna keepout mostly off board and module in upper half (Y<0)
        return -ka_in * 0.4 - abs(mx) * 0.4 + my * 0.3
    if name == 'EC11':
        xd, yd = c['shaft_dev']
        # right-bottom quadrant preferred (front right-bottom knob), x>0, y in [-27,-13]
        return -abs(xd - 23.0) * 1.0 - abs(yd - (-22.0)) * 1.0
    if name == 'J_EPD':
        # near right/P1 (KiCad X ~25, Y ~-5)
        return -math.hypot(mx - 25.0, my - (-4.0))
    if name == 'J_MIC':
        # near MIC module (xc,-26) left or right
        return -min(math.hypot(mx - (xc - 16.0), my - (-25.0)), math.hypot(mx - (xc + 16.0), my - (-25.0)))
    if name == 'J_BAT':
        return -math.hypot(mx - 20.0, my - 22.0)
    # J_BOOT anywhere outside screen fine
    return 0.0


def main():
    t0 = time.time()
    mic_options = [-21.0, -25.0, -16.0, 20.0, 24.0, 14.0]

    print('Generating raw candidate pools...', flush=True)
    raw = {
        'ESP32': js.gen_esp32(),
        'EC11': js.gen_ec11(),
        'J_EPD': js.gen_ph(8, 'H'),
        'J_BAT': js.gen_jbat(),
        'J_MIC': js.gen_ph(7, 'H'),
        'J_BOOT': js.gen_ph(3, 'V'),
    }
    print('Raw counts:', {k: len(v) for k, v in raw.items()}, f'{time.time()-t0:.1f}s', flush=True)

    order = ['ESP32', 'EC11', 'J_EPD', 'J_BAT', 'J_MIC', 'J_BOOT']

    for xc in mic_options:
        mic_box = (xc - 9.6, -33.0, xc + 9.6, -20.5)
        obs0 = js.build_obs(js.FIXED, mic_box)
        mb = np.array([mic_box])
        if np.any(js.gap_vec(mb, obs0['body_b'], 0.4)) or np.any(js.gap_vec(mb, obs0['pad_r'], 0.4)):
            print(f'MIC xc={xc} overlaps fixed -> skip', flush=True)
            continue
        if any(js.overlap_vec(mb, np.array([[sx0, sy0, sx1, sy1]])) for sx0, sy0, sx1, sy1, _ in js.SCREEN_SMD):
            print(f'MIC xc={xc} overlaps screen SMD -> skip', flush=True)
            continue

        sv = {}
        for k, lst in raw.items():
            sv[k] = [c for c in lst if js.validate(c, obs0, is_esp=(k == 'ESP32'))]
        print(f'MIC xc={xc} static valid:', {k: len(v) for k, v in sv.items()}, f'{time.time()-t0:.1f}s', flush=True)
        if any(len(v) == 0 for v in sv.values()):
            continue

        wire_cands = precompute_wire_pad_cands(mic_box)
        mount_cands = precompute_mount_cands(mic_box)
        print(f'  precomputed extras: wire={len(wire_cands)} mount={len(mount_cands)}', flush=True)

        BEAM = 90
        # beam elements: (score, obs_dict, chosen_dict)
        beam = [(0.0, obs0, {})]
        for depth, name in enumerate(order):
            next_beam = []
            # score candidates for this beam or global top subset
            for bscore, bobs, bch in beam:
                # evaluate candidates (for speed, pre-score once outside beam per stage)
                pass
            # pre-score pool once per stage with fixed preference + small noise per expansion done inside
            base_pool = sv[name]
            pre_scores = [pref_score(name, c, xc) for c in base_pool]

            cand_new = []
            for bscore, bobs, bch in beam:
                # score with beam-specific jitter so different beam states explore different branches
                rng = random.Random(int(bscore * 1000) + depth * 999 + len(bch) * 77)
                ranked = sorted(range(len(base_pool)), key=lambda i: -(pre_scores[i] + rng.uniform(0, 14)))
                added = 0
                tried_valid = 0
                for i in ranked[:260]:
                    c = base_pool[i]
                    if js.validate(c, bobs, is_esp=(name == 'ESP32')):
                        nobs = clone_obs(bobs)
                        js.apply_cand(c, nobs)
                        nch = dict(bch)
                        nch[name] = c
                        ns = bscore + pre_scores[i] * 0.25
                        cand_new.append((ns, rng.random(), nobs, nch))
                        added += 1
                        if added >= 10:
                            break
            # deduplicate by signature of chosen positions
            cand_new.sort(key=lambda t: -t[0])
            seen = set()
            beam = []
            for ns, _, nobs, nch in cand_new:
                sig = tuple((nm, round(nch[nm]['ox'], 1), round(nch[nm]['oy'], 1), nch[nm]['deg']) for nm in order[:depth + 1])
                if sig in seen:
                    continue
                seen.add(sig)
                beam.append((ns, nobs, nch))
                if len(beam) >= BEAM:
                    break
            print(f'  depth {depth} {name}: beam size {len(beam)} (from {len(cand_new)} candidates) {time.time()-t0:.1f}s', flush=True)
            if not beam:
                break

        # try extras on top complete beam states
        for bi, (bs, bobs, bch) in enumerate(beam):
            r = try_extras(bobs, wire_cands, mount_cands, bobs['esp_ko'])
            if r is None:
                continue
            wp, mh = r
            print(f'FOUND COMPLETE SOLUTION for MIC xc={xc} on beam index {bi}! elapsed={time.time()-t0:.1f}s', flush=True)
            wire_xs = sorted(set(round(p[1], 2) for p in wp['pads']))
            out = {
                'mic': {'xc_dev': xc, 'module_box_k': list(mic_box), 'duct_box_k': [xc - 6.0, -32.3, xc + 6.0, -22.5]},
                'wire_pads': {'xs': wire_xs, 'y': wp['pads'][0][2]},
                'mount_holes': mh,
            }
            for name in order:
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
        print(f'MIC xc={xc}: beam completed but extras failed -> next MIC option', flush=True)

    print('NO SOLUTION ACROSS ALL MIC OPTIONS', flush=True)


if __name__ == '__main__':
    main()
