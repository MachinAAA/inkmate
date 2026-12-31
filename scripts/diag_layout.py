import sys
sys.path.insert(0, r'D:/prowork/2026-12-29-20-39-26/scripts')
import layout_planner as lp

# Relax plug channel slightly to realistic 1P Dupont plug housing envelope: local x [2.0, 14.5]
# Monkeypatch gen_pinheader_cands
def gen_ph(n, kind='H'):
    for deg in [0, 90, 180, 270]:
        pads_loc = [(str(k + 1), 0.0, k * 2.54, 1.7, 1.7, 0.5) for k in range(n)]
        span_y = (n - 1) * 2.54
        body_loc = (-0.32, -0.635, 4.04, span_y + 0.635)
        for ox10 in range(-465, 466, 10):
            for oy10 in range(-300, 301, 10):
                ox, oy = ox10 / 10, oy10 / 10
                pads = lp.get_pads_abs(pads_loc, ox, oy, deg)
                body = lp.transform_rect(body_loc, ox, oy, deg)
                if kind == 'H':
                    ch = lp.transform_rect((2.0, -1.5, 14.5, span_y + 1.5), ox, oy, deg)
                    yield {'ox': ox, 'oy': oy, 'deg': deg, 'pads': pads, 'bodies': [(body, 9.94)], 'channels': [ch], 'npths': []}
                else:
                    yield {'ox': ox, 'oy': oy, 'deg': deg, 'pads': pads, 'bodies': [(body, 9.94), (lp.transform_rect((-0.4, -0.4, 0.4, span_y+0.4), ox, oy, deg), 15.95)], 'channels': [], 'npths': []}

def check_only(c):
    global STATE
    saved = {k: list(v) if isinstance(v, list) else v for k, v in lp.STATE.items()}
    ok = lp.try_place(c)
    lp.STATE = saved
    return ok

for name, gen in [('EPD8H', lambda: gen_ph(8,'H')), ('MIC7H', lambda: gen_ph(7,'H')), ('BOOT3V', lambda: gen_ph(3,'V')), ('JBAT', lp.gen_jbat_cands)]:
    allc = list(gen())
    okc = [c for c in allc if check_only(c)]
    print(name, 'total', len(allc), 'valid alone', len(okc))

# With EC fixed at a few top positions, count others
ecs = list(lp.gen_ec11_cands())
# Filter EC to those valid alone
ecs_ok = [c for c in ecs[::3] if check_only(c)]
print('EC ok sample count', len(ecs_ok))
for ec in ecs_ok[:5]:
    lp.try_place(ec)
    e_ok = [c for c in gen_ph(8,'H') if check_only(c)]
    m_ok = [c for c in gen_ph(7,'H') if check_only(c)]
    b_ok = [c for c in gen_ph(3,'V') if check_only(c)]
    j_ok = [c for c in lp.gen_jbat_cands() if check_only(c)]
    lp.remove_cand(ec)
    print('EC', (ec['ox'], ec['oy'], ec['deg']), '-> EPD', len(e_ok), 'MIC', len(m_ok), 'BOOT', len(b_ok), 'JBAT', len(j_ok))
