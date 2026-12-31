"""Deterministic .kicad_sch generator using label-on-wire-stub connectivity.
All symbols placed at angle 0 without mirror; sheet pin pos = (sx + x, sy - y).
"""
import math
import copy
from collections import defaultdict
import os
import sys

sys.path.insert(0, os.path.dirname(__file__))
from kisexp import parse_sexp, sexp_dumps, children, first_child, u5, Quoted, Bare

ROOT = r'D:/prowork/2026-12-29-20-39-26'
INKMATE_SYM_PATH = os.path.join(ROOT, 'hardware/lib/InkMate.kicad_sym')


def extract_pin_map(sym_node):
    """From a flattened symbol node extract pins: num -> (x, y, pname, etype, angle_deg)."""
    pins = {}
    for sub in children(sym_node, 'symbol'):
        for pin in children(sub, 'pin'):
            num = str(children(pin, 'number')[0][1])
            pname = str(children(pin, 'name')[0][1])
            at = children(pin, 'at')[0]
            x, y = float(at[1]), float(at[2])
            ang = float(at[3]) if len(at) > 3 else 0.0
            etype = str(pin[1])
            if num not in pins:
                pins[num] = (x, y, pname, etype, ang)
    for pin in children(sym_node, 'pin'):
        num = str(children(pin, 'number')[0][1])
        pname = str(children(pin, 'name')[0][1])
        at = children(pin, 'at')[0]
        x, y = float(at[1]), float(at[2])
        ang = float(at[3]) if len(at) > 3 else 0.0
        etype = str(pin[1])
        pins[num] = (x, y, pname, etype, ang)
    return pins


class SchematicBuilder:
    def __init__(self, project_name, title='InkMate'):
        self.project_name = project_name
        self.title = title
        self.root_uuid = u5()
        txt = open(INKMATE_SYM_PATH, encoding='utf-8').read()
        tree = parse_sexp(txt)
        self.lib_nodes = {}
        for s in children(tree, 'symbol'):
            lid = str(s[1])
            short = lid.split(':', 1)[1] if ':' in lid else lid
            self.lib_nodes[short] = s
        self.pin_maps = {short: extract_pin_map(node) for short, node in self.lib_nodes.items()}
        self.used_shorts = set()
        self.symbols_out = []
        self.wires_out = []
        self.labels_out = []
        self.nc_out = []
        self.texts_out = []
        self.pins_seen = {}  # ref -> {pin_num: (px, py)}
        self._pwr_idx = 0
        self._fls_idx = 0

    def _effect_font(self, size=1.27, hide=False, justify=None):
        e = ['effects', ['font', ['size', size, size]]]
        if justify:
            e.append(['justify'] + [Bare(j) for j in justify])
        if hide:
            e.append(['hide', Bare('yes')])
        return e

    def _property(self, key, val, x, y, size=1.27, hide=False):
        return ['property', Quoted(key), Quoted(str(val)), ['at', round(x, 3), round(y, 3), '0'],
                self._effect_font(size=size, hide=hide)]

    def add_wire(self, x1, y1, x2, y2):
        self.wires_out.append(['wire', ['pts', ['xy', round(x1, 3), round(y1, 3)], ['xy', round(x2, 3), round(y2, 3)]],
                               ['stroke', ['width', '0'], ['type', Bare('solid')]], ['uuid', Quoted(u5())]])

    def add_label(self, net, x, y, justify=None):
        eff = self._effect_font(size=1.27, justify=justify)
        self.labels_out.append(['label', Quoted(str(net)), ['at', round(x, 3), round(y, 3), '0'], eff,
                                ['uuid', Quoted(u5())]])

    def add_no_connect(self, x, y):
        self.nc_out.append(['no_connect', ['at', round(x, 3), round(y, 3)], ['uuid', Quoted(u5())]])

    def add_text(self, x, y, text):
        self.texts_out.append(['text', Quoted(text), ['at', round(x, 3), round(y, 3), '0'],
                               ['effects', ['font', ['size', '2.0', '2.0'], ['bold', Bare('yes')]], ['justify', Bare('left')]],
                               ['uuid', Quoted(u5())]])

    def _stub_and_label(self, px, py, net, ang):
        # outward direction opposite to pin angle (sheet coords)
        rad = math.radians(ang)
        dx = -math.cos(rad)
        dy = math.sin(rad)
        # snap near-zero
        if abs(dx) < 1e-6: dx = 0.0
        if abs(dy) < 1e-6: dy = 0.0
        L = 3.81
        ex, ey = round(px + dx * L, 3), round(py + dy * L, 3)
        self.add_wire(px, py, ex, ey)
        just = ('left', 'bottom') if dx > 0.5 else (('right', 'bottom') if dx < -0.5 else ('left', 'bottom'))
        self.add_label(net, ex, ey, justify=just)

    def add_component(self, ref, short, value, fp, sx, sy, pin_nets, unit=1, in_bom=True):
        assert short in self.lib_nodes, f'Unknown InkMate symbol {short}'
        self.used_shorts.add(short)
        pm = self.pin_maps[short]
        pin_nets = {str(k): v for k, v in pin_nets.items()}

        # position properties nicely
        ys = [v[1] for v in pm.values()] or [0.0]
        xs = [v[0] for v in pm.values()] or [0.0]
        top_y = min(ys) - 2.0  # symbol local +y up -> smallest y is bottom; compute sheet extremes below
        # compute sheet pin y extents
        sheet_ys = [sy - v[1] for v in pm.values()] or [sy]
        min_sy, max_sy = min(sheet_ys), max(sheet_ys)
        ref_pos = (sx, round(min_sy - 3.0, 3))
        val_pos = (sx, round(max_sy + 4.5, 3))

        node = ['symbol', ['lib_id', Quoted(f'InkMate:{short}')], ['at', round(sx, 3), round(sy, 3), '0'],
                ['unit', str(unit)], ['exclude_from_sim', Bare('no')], ['in_bom', Bare('yes' if in_bom else 'no')], ['on_board', Bare('yes')],
                ['dnp', Bare('no')], ['uuid', Quoted(u5())],
                self._property('Reference', ref, ref_pos[0], ref_pos[1], size=1.27),
                self._property('Value', value, val_pos[0], val_pos[1], size=1.27),
                self._property('Footprint', fp, sx, sy, size=1.0, hide=True),
                self._property('Datasheet', '~', sx, sy, size=1.0, hide=True),
                self._property('Description', '', sx, sy, size=1.0, hide=True)]

        for num in pm:
            node.append(['pin', Quoted(str(num)), ['uuid', Quoted(u5())]])

        inst = ['instances', ['project', Quoted(self.project_name),
                              ['path', Quoted('/' + self.root_uuid), ['reference', Quoted(ref)], ['unit', str(unit)]]]]
        node.append(inst)
        self.symbols_out.append(node)

        positions = {}
        # group unique pin coordinates first (stacked pins share one stub)
        coord_map = {}  # (px,py) -> (net, ang)
        for num, (x, y, pname, etype, ang) in pm.items():
            px, py = round(sx + x, 3), round(sy - y, 3)
            positions[str(num)] = (px, py, pname)
            net = pin_nets.get(str(num), None)
            if (px, py) in coord_map:
                prev_net, prev_ang = coord_map[(px, py)]
                if prev_net != net:
                    raise ValueError(f'{ref}: stacked pins share coord {(px, py)} but nets differ: {prev_net} vs {net} (pins {num})')
            else:
                coord_map[(px, py)] = (net, ang)

        # NC handling per pin (for stacked NC pins place one no_connect per coord)
        nc_done = set()
        for num, (px, py, pname) in positions.items():
            x, y, _, etype, _ = pm[num]
            net = pin_nets.get(str(num), None)
            if net is None or net == 'NC':
                if etype == 'no_connect':
                    continue
                if (px, py) not in nc_done:
                    self.add_no_connect(px, py)
                    nc_done.add((px, py))

        # group non-NC points by outward direction sector (L, R, T, B) for staggered labels
        groups = defaultdict(list)
        for (px, py), (net, ang) in coord_map.items():
            if net is None or net == 'NC':
                continue
            rad = math.radians(ang)
            dx, dy = -math.cos(rad), math.sin(rad)
            if abs(dx) < 1e-6: dx = 0.0
            if abs(dy) < 1e-6: dy = 0.0
            if dx < -0.5: sector = 'L'
            elif dx > 0.5: sector = 'R'
            elif dy < 0: sector = 'T'
            else: sector = 'B'
            groups[(sector, dx, dy)].append((px, py, net, ang))

        for (sector, dx, dy), pts in groups.items():
            # sort along perpendicular axis
            pts.sort(key=lambda p: p[1] if sector in ('L', 'R') else p[0])
            coords_sorted = sorted(set(p[1] if sector in ('L', 'R') else p[0] for p in pts))
            min_pitch = 10.0
            for i in range(1, len(coords_sorted)):
                min_pitch = min(min_pitch, coords_sorted[i] - coords_sorted[i - 1])
            M = max(1, math.ceil(3.2 / max(min_pitch, 0.4)))
            for j, (px, py, net, ang) in enumerate(pts):
                slot = j % M
                L = 2.54 * (2.0 + slot)  # 5.08, 7.62, 10.16, ...
                ex, ey = round(px + dx * L, 3), round(py + dy * L, 3)
                self.add_wire(px, py, ex, ey)
                if sector == 'L':
                    just = ('right', 'bottom')
                elif sector == 'R':
                    just = ('left', 'bottom')
                else:
                    just = ('left', 'bottom')
                self.labels_out.append(['label', Quoted(str(net)), ['at', ex, ey, '0'],
                                        self._effect_font(size=1.0, justify=just), ['uuid', Quoted(u5())]])
        self.pins_seen[ref] = positions
        return positions

    def add_power(self, short, sx, sy, net_for_pwrflag=None):
        """Add a power symbol (GND, +3V3, PWR_FLAG) at (sx, sy)."""
        assert short in ('GND', '+3V3', 'PWR_FLAG')
        self.used_shorts.add(short)
        if short == 'PWR_FLAG':
            ref = f'#FLG{self._fls_idx:03d}'
            self._fls_idx += 1
            val = 'PWR_FLAG'
        else:
            self._pwr_idx += 1
            ref = f'#PWR{self._pwr_idx:04d}'
            val = short
        node = ['symbol', ['lib_id', Quoted(f'InkMate:{short}')], ['at', round(sx, 3), round(sy, 3), '0'],
                ['unit', '1'], ['exclude_from_sim', Bare('no')], ['in_bom', Bare('no')], ['on_board', Bare('yes')],
                ['dnp', Bare('no')], ['uuid', Quoted(u5())],
                self._property('Reference', ref, sx, round(sy - 6.35, 3), size=1.0, hide=True),
                self._property('Value', val, sx, round(sy + 5.08, 3), size=1.27),
                self._property('Footprint', '', sx, sy, size=1.0, hide=True),
                self._property('Datasheet', '~', sx, sy, size=1.0, hide=True),
                self._property('Description', '', sx, sy, size=1.0, hide=True),
                ['pin', Quoted('1'), ['uuid', Quoted(u5())]],
                ['instances', ['project', Quoted(self.project_name),
                               ['path', Quoted('/' + self.root_uuid), ['reference', Quoted(ref)], ['unit', '1']]]]]
        self.symbols_out.append(node)
        # pin 1 position from map
        x, y = self.pin_maps[short]['1'][:2]
        px, py = round(sx + x, 3), round(sy - y, 3)
        # connect via short wire stub + label so power symbol pin is never unconnected
        ang = self.pin_maps[short]['1'][4]
        lbl_net = net_for_pwrflag if short == 'PWR_FLAG' else short
        self._stub_and_label(px, py, lbl_net, ang)
        return px, py

    def build(self):
        lib_syms = ['lib_symbols']
        for short in sorted(self.used_shorts):
            nd = copy.deepcopy(self.lib_nodes[short])
            nd[1] = Quoted(f'InkMate:{short}')
            lib_syms.append(nd)
        root = ['kicad_sch',
                ['version', 20250114],
                ['generator', Quoted('eeschema')],
                ['generator_version', Quoted('9.0')],
                ['uuid', Quoted(self.root_uuid)],
                ['paper', Quoted('A2')],
                ['title_block', ['title', Quoted(self.title)], ['date', Quoted('2026-12-30')], ['rev', Quoted('1.0')]],
                lib_syms]
        root.extend(self.wires_out)
        root.extend(self.labels_out)
        root.extend(self.nc_out)
        root.extend(self.texts_out)
        root.extend(self.symbols_out)
        root.append(['sheet_instances', ['path', Quoted('/'), ['page', Quoted('1')]]])
        root.append(['embedded_fonts', Bare('no')])
        return sexp_dumps(root) + '\n'

    def save(self, path):
        open(path, 'w', encoding='utf-8').write(self.build())
