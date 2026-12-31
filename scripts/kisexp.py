"""Minimal S-expression reader/writer + KiCad symbol/footprint helpers.

Pure Python (works under both .venv Python 3.12 and KiCad's bundled python.exe).
"""
import json
import os
import re
import uuid


def _tokenize(text):
    pattern = r'"(?:\\.|[^"\\])*"|\(|\)|[^\s()]+'
    return re.findall(pattern, text)


def parse_sexp(text):
    stack = []
    root = None
    for t in _tokenize(text):
        if t == '(':
            node = []
            if stack:
                stack[-1].append(node)
            else:
                if root is not None:
                    raise ValueError('Multiple root expressions')
                root = node
            stack.append(node)
        elif t == ')':
            if not stack:
                raise ValueError('Unbalanced closing parenthesis')
            stack.pop()
        else:
            if t.startswith('"'):
                raw = t[1:-1].replace('\\"', '"').replace('\\n', '\n').replace('\\t', '\t').replace('\\\\', '\\')
                v = Quoted(raw)
            else:
                v = Bare(t)
            stack[-1].append(v)
    if stack:
        raise ValueError('Unbalanced opening parenthesis')
    return root


_KICAD_KEYWORDS = {
    'kicad_sch', 'kicad_sym', 'kicad_pcb', 'footprint', 'symbol', 'extends', 'pin', 'property', 'at', 'xy', 'pts',
    'start', 'end', 'mid', 'center', 'radius', 'size', 'width', 'height', 'length', 'name', 'number', 'value',
    'layer', 'layers', 'tstamp', 'uuid', 'path', 'page', 'project', 'instances', 'sheet_instances', 'unit',
    'in_bom', 'on_board', 'exclude_from_sim', 'dnp', 'mirror', 'hide', 'locked', 'unlocked', 'justify', 'offset',
    'font', 'effects', 'italic', 'bold', 'linewidth', 'line_width', 'scale', 'up', 'down', 'left', 'right', 'top', 'bottom',
    'stroke', 'fill', 'type', 'color', 'opacity', 'version', 'generator', 'generator_version', 'paper', 'title_block',
    'title', 'date', 'rev', 'company', 'comment', 'lib_symbols', 'wires', 'wire', 'label', 'global_label', 'hierarchical_label',
    'junction', 'no_connect', 'bus_entry', 'bus', 'polyline', 'rectangle', 'circle', 'arc', 'bezier', 'text', 'text_box',
    'graphics', 'pin_names', 'pin_numbers', 'power', 'power_in', 'power_out', 'input', 'output', 'bidirectional', 'tri_state',
    'passive', 'open_collector', 'open_emitter', 'unconnected', 'no_connect', 'line', 'inward', 'outward', 'none', 'solid',
    'dash', 'dash_dot', 'dotted', 'short_dash', 'dot', 'default', 'yes', 'no', 'true', 'false', 'smd', 'thru_hole', 'through_hole',
    'np_thru_hole', 'connect', 'free', 'oval', 'roundrect', 'chamfered_rect', 'rect', 'custom', 'thermal', 'round',
    'chamfer', 'rect_delta', 'options', 'clearance', 'thermal_bridge_angle', 'thermal_gap', 'thermal_bridge_width',
    'keepout', 'tracks', 'vias', 'pads', 'copperpour', 'footprints', 'allowed', 'not_allowed', 'rule_area', 'zone',
    'net', 'net_name', 'tented', 'free', 'remove_unused_layers', 'zone_layer_connections', 'fill', 'island_removal_mode',
    'min_thickness', 'hatch', 'hatch_thickness', 'hatch_gap', 'hatch_orientation', 'hatch_smoothing_level', 'hatch_smoothing_value',
    'hatch_border_algorithm', 'hatch_min_hole_area', 'priority', 'min_thickness', 'embedded_fonts', 'embedded_files',
    'property_pad_attr', 'pad_prop_heatsink', 'pad_prop_bga', 'pad_prop_testpoint', 'pad_prop_castellated', 'pad_prop',
    'attr', 'solder_mask_margin', 'solder_paste_margin', 'solder_paste_ratio', 'clearance', 'zonetype', 'zone_connect',
    'aux_origin', 'grid_origin', 'setup', 'plot_params', 'stackup', 'general', 'thickness', 'paper', 'portrait', 'landscape',
    'Edge.Cuts', 'user', 'comments', 'Cmt.User', 'User.Comments', 'Cmts.User', 'Dwgs.User', 'Fab', 'CrtYd', 'SilkS', 'Mask', 'Paste', 'Cu',
    'silk', 'silkscreen', 'top', 'bottom', 'front', 'back', 'all', 'inverted', 'vertical', 'horizontal',
}


class Quoted(str):
    """String atom that must always be serialized in double quotes."""
    pass


class Bare(str):
    """String atom that must always be serialized unquoted (for keywords/tags)."""
    pass


def _fmt_atom(v):
    if isinstance(v, Quoted):
        return '"' + str(v).replace('\\', '\\\\').replace('"', '\\"').replace('\n', '\\n') + '"'
    if isinstance(v, Bare):
        return str(v)
    if isinstance(v, bool):
        return 'yes' if v else 'no'
    if isinstance(v, float):
        if abs(v) < 1e-9:
            v = 0.0
        s = f'{v:.4f}'.rstrip('0').rstrip('.')
        return s if s not in ('', '-0') else '0'
    if isinstance(v, int):
        return str(v)
    s = str(v)
    if s == '':
        return '""'
    if re.fullmatch(r'-?\d+(?:\.\d+)?', s):
        return s
    return '"' + s.replace('\\', '\\\\').replace('"', '\\"').replace('\n', '\\n') + '"'


def format_sexp(node, indent=0, step=2):
    """Simple, balanced S-expression serializer (whitespace-insensitive to KiCad)."""
    return _format_rec(node, indent, step)


def _format_rec(node, indent, step):
    if not isinstance(node, list):
        return _fmt_atom(node)
    pad = ' ' * (indent * step)
    head_atoms = []
    rest_items = []
    seen_list = False
    for item in node:
        if isinstance(item, list):
            seen_list = True
        if not seen_list:
            head_atoms.append(_fmt_atom(item))
        else:
            rest_items.append(item)
    tag_s = str(node[0]) if node else ''
    tail_atoms = ' '.join(head_atoms[1:])
    out = pad + '(' + tag_s + ((' ' + tail_atoms) if tail_atoms else '')
    for sub in rest_items:
        out += '\n' + _format_rec(sub, indent + 1, step)
    out += ')'
    return out


_AUTO_BARE_ENUMS = {
    'yes', 'no', 'true', 'false', 'smd', 'thru_hole', 'np_thru_hole', 'through_hole',
    'circle', 'rect', 'oval', 'roundrect', 'custom', 'line', 'solid', 'dash', 'dotted', 'none', 'default',
    'background', 'passive', 'input', 'output', 'bidirectional', 'power_in', 'power_out', 'open_collector',
    'open_emitter', 'no_connect', 'tri_state', 'unconnected', 'left', 'right', 'top', 'bottom', 'center',
    'horizontal', 'vertical', 'inward', 'outward', 'thermal', 'full',
}


def _sanitize_enum(v):
    if isinstance(v, Quoted) or isinstance(v, Bare):
        return v
    if type(v) is str and v in _AUTO_BARE_ENUMS:
        return Bare(v)
    if isinstance(v, list):
        return [_sanitize_enum(x) for x in v]
    return v


def sexp_dumps(node):
    return format_sexp(_sanitize_enum(node), 0, 2)


def u5():
    return str(uuid.uuid4())


def children(node, tag):
    return [c for c in node[1:] if isinstance(c, list) and c and c[0] == tag]


def first_child(node, tag):
    cs = children(node, tag)
    return cs[0] if cs else None


class SymbolLibIndex:
    def __init__(self, kicad_share_dir):
        self.symbols_dir = os.path.join(kicad_share_dir, 'symbols')
        self.libs = {}
        self.symbol_index = {}  # name -> libname
        self._scan_libs()

    def _scan_libs(self):
        for fn in sorted(os.listdir(self.symbols_dir)):
            if not fn.endswith('.kicad_sym'):
                continue
            lib = fn[:-10]
            txt = open(os.path.join(self.symbols_dir, fn), encoding='utf-8').read()
            # top-level symbol names via regex on depth-1 is expensive for all files;
            # defer parsing until lib is needed
            self.libs[lib] = None

    def _ensure_lib(self, lib):
        if self.libs.get(lib) is None:
            p = os.path.join(self.symbols_dir, lib + '.kicad_sym')
            tree = parse_sexp(open(p, encoding='utf-8').read())
            d = {}
            for s in children(tree, 'symbol'):
                d[s[1]] = s
            self.libs[lib] = d

    def has(self, lib_id):
        lib, name = lib_id.split(':', 1)
        try:
            self._ensure_lib(lib)
        except FileNotFoundError:
            return False
        return name in self.libs[lib]

    def get_raw(self, lib_id):
        lib, name = lib_id.split(':', 1)
        self._ensure_lib(lib)
        return self.libs[lib][name]

    def resolve(self, lib_id):
        """Return merged properties and pin list [(num, name, x, y, etype, shape, unit_idx, angle, len)] for symbol."""
        lib, name = lib_id.split(':', 1)
        self._ensure_lib(lib)
        d = self.libs[lib]
        visited = set()

        def collect(sym, out_props, out_pins):
            if sym[1] in visited:
                return
            visited.add(sym[1])
            ext = children(sym, 'extends')
            if ext:
                pname = ext[0][1]
                if pname in d:
                    collect(d[pname], out_props, out_pins)
            for p in children(sym, 'property'):
                out_props[p[1]] = p[2]
            # pins directly inside symbol
            for pin in children(sym, 'pin'):
                num = children(pin, 'number')[0][1]
                pname = children(pin, 'name')[0][1]
                at = children(pin, 'at')[0]
                out_pins[(num, float(at[1]), float(at[2]))] = (
                    num, pname, float(at[1]), float(at[2]),
                    pin[1], pin[2], at[3] if len(at) > 3 else '0',
                    children(pin, 'length')[0][1] if children(pin, 'length') else '2.54',
                    children(pin, 'unit')[0][1] if children(pin, 'unit') else '0',
                )
            for sub in children(sym, 'symbol'):
                subname = sub[1]
                unit_idx = 1
                m = re.match(r'.*_(\d+)_(\d+)$', subname)
                if m:
                    unit_idx = int(m.group(1))
                for pin in children(sub, 'pin'):
                    num = children(pin, 'number')[0][1]
                    pname = children(pin, 'name')[0][1]
                    at = children(pin, 'at')[0]
                    out_pins[(num, float(at[1]), float(at[2]))] = (
                        num, pname, float(at[1]), float(at[2]),
                        pin[1], pin[2], at[3] if len(at) > 3 else '0',
                        children(pin, 'length')[0][1] if children(pin, 'length') else '2.54',
                        str(unit_idx),
                    )

        props = {}
        pins_map = {}
        collect(d[name], props, pins_map)
        # deduplicate by pin number (prefer unit-specific non-empty pin numbers)
        by_num = {}
        for k, v in pins_map.items():
            by_num.setdefault(v[0], v)
        pins = list(by_num.values())
        pins.sort(key=lambda x: (int(x[0]) if str(x[0]).isdigit() else 9999, str(x[0])))
        return props, pins, d[name]

    def pin_pos_map(self, lib_id, mirror_x=False, rot_deg=0):
        props, pins, _ = self.resolve(lib_id)
        import math
        res = {}
        rad = math.radians(rot_deg)
        for num, pname, x, y, *_ in pins:
            # In .kicad_sch, symbol local +y is UP (opposite of sheet y which is DOWN).
            # Pin (at x y angle) is the connection point relative to symbol anchor, with y UP positive in symbol space!
            # When placing at sheet (sx, sy): sheet_pin = (sx + x, sy - y).
            sx, sy = x, -y
            if mirror_x:
                sx = -sx
            c, s = math.cos(rad), math.sin(rad)
            # rotation on sheet (clockwise positive y down -> standard math on (sx, -sy)): KiCad angle rotates CCW visually
            rx = sx * c - sy * s
            ry = sx * s + sy * c
            res[num] = (round(rx, 4), round(ry, 4), pname)
        return res
