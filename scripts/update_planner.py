import re
p = r'D:/prowork/2026-12-29-20-39-26/scripts/layout_planner.py'
s = open(p, encoding='utf-8').read()

# 1. P1 notch expanded
s = s.replace("P1N = (29.5, -20.5, 50.5, 1.5)           # right open notch",
              "P1N = (29.5, -21.0, 50.5, 2.0)           # right open notch (expanded)")

# 2. Refined screen SMD boxes (KiCad x0,y0,x1,y1,z_bot)
old_scr = s[s.index('SCREEN_SMD = ['):s.index('SCR_PCB =')]
new_scr = """SCREEN_SMD = [  # KiCad x0,y0,x1,y1,z_bottom (tight measured boxes)
    (-25.6, -15.6, -20.0, -11.2, 8.2),     # IND power inductor
    (-26.5, -11.0, -19.9, -1.4, 9.5),      # 3 SMA/SMD diodes column
    (-31.8, -16.4, -27.9, -13.0, 10.4),    # SOT near inductor
    (-36.75, -16.3, -32.75, -0.95, 10.85), # R_COL1 pure 0805 resistors
    (-31.7, -12.65, -28.4, -0.95, 10.85),  # C_COL2 pure 0805 caps
    (-45.6, -15.5, -39.0, 1.0, 9.6),       # J2 FPC connector body
    (10.2, -12.2, 22.3, -0.3, 10.4),       # LMID SMD cluster (2 SOT + R/C)
    (-1.75, -11.2, 6.95, -3.8, 10.5),      # TSSOP-20
    (-1.7, -3.2, 6.0, -1.1, 10.85),        # 2 caps below TSSOP (0805)
    (-13.35, -12.3, -7.9, -10.3, 10.85),   # BS jumper 0805
]
"""
s = s.replace(old_scr, new_scr)

# 3. P1_VOL update (plug extends to Xk~48.5, socket Yk -20.6..1.25)
s = s.replace("P1_VOL = (32.0, -20.55, 48.5, 0.8)", "P1_VOL = (31.5, -20.6, 48.5, 1.2)")
# MIC module moved to left top: X_d in [-30,-12], Y_d in [20.9,32.9] -> KiCad X[-30,-12], Y[-32.9,-20.9]
s = s.replace("MIC_MOD = (0.5, -33.4, 19.5, -21.2)", "MIC_MOD = (-30.4, -33.0, -11.6, -20.5)  # MIC module + margin")

# 4. Move 4 wire pads to Xk = -8,-4,0,4 at Y=-28
s = s.replace("get_pads_abs([('1', 0, 0, 2.4, 2.4, 0.5)], -22.0, -28.0, 0)", "get_pads_abs([('1', 0, 0, 2.4, 2.4, 0.5)], -8.0, -28.0, 0)")
s = s.replace("'ox': -22.0, 'oy': -28.0", "'ox': -8.0, 'oy': -28.0")
s = s.replace("get_pads_abs([('1', 0, 0, 2.4, 2.4, 0.5)], -14.0, -28.0, 0)", "get_pads_abs([('1', 0, 0, 2.4, 2.4, 0.5)], -4.0, -28.0, 0)")
s = s.replace("'ox': -14.0, 'oy': -28.0", "'ox': -4.0, 'oy': -28.0")
s = s.replace("get_pads_abs([('1', 0, 0, 2.4, 2.4, 0.5)], -6.0, -28.0, 0)", "get_pads_abs([('1', 0, 0, 2.4, 2.4, 0.5)], 0.0, -28.0, 0)")
s = s.replace("'ox': -6.0, 'oy': -28.0", "'ox': 0.0, 'oy': -28.0")
s = s.replace("get_pads_abs([('1', 0, 0, 2.4, 2.4, 0.5)], 2.0, -28.0, 0)", "get_pads_abs([('1', 0, 0, 2.4, 2.4, 0.5)], 4.0, -28.0, 0)")
s = s.replace("'ox': 2.0, 'oy': -28.0", "'ox': 4.0, 'oy': -28.0")

# 5. Screen SMD z_top checks in validate():
# z_top values:
# 0805 (8.2): avoid boxes with z_bot < 8.6 (IND 8.2) -> handled by formula zt > szb - 0.45 (for IND szb=8.2 -> 7.75 < 8.2 avoid; others szb 9.5 -> 9.05 > 8.2 allow)
# ESP32 module top 10.6: avoid boxes with szb < 11.0 EXCEPT pure 0805 (szb=10.85 gives 0.25mm gap -> allow if szb>=10.85 and zt<=10.62) -> formula: reject if zt > szb - 0.2 (10.6 > 10.85-0.2=10.65 False -> allow 0805 with 0.25 gap; for 10.5 TSSOP 10.6>10.3 True reject; SOT 10.4 reject; DIO 9.5 reject; J2 9.6 reject). Use 0.22 margin: zt > szb - 0.22 -> 10.6 > 10.63 False allow. Let's use szb - 0.2.
s = s.replace("if zt > szb - 0.45 and overlap_vec(ba, np.array([[sx0, sy0, sx1, sy1]])):",
              "if zt > szb - 0.2 and overlap_vec(ba, np.array([[sx0 - 0.15, sy0 - 0.15, sx1 + 0.15, sy1 + 0.15]])):")

# Channels: avoid ALL boxes except pure 0805? Plug top 11.25 > 10.85 -> must avoid ALL 10 boxes (zt=11.25 > szb-0.2 all True). Keep as is (already checks overlap with all SCREEN_SMD).
# But channels for JBAT plug (flexible cable, 1 PH plug) also Z 8.5..11.3 -> keep avoiding all SMD boxes.

# 6. Fix EC11 knob corner check bug
old_knob = """                if abs(xd) + rknob > 50.5 or abs(yd) + rknob > 33.5:
                    continue
                # R8 corner check
                cx, cy = 44.0, 27.0
                qx, qy = max(abs(xd) - cx, 0.0), max(abs(yd) - cy, 0.0)
                if math.hypot(qx, qy) > 6.5 - rknob and math.hypot(qx, qy) > 0 and (abs(xd) > cx and abs(yd) > cy):
                    if math.hypot(max(abs(xd)-cx,0), max(abs(yd)-cy,0)) + rknob > 8.0:
                        pass
                # simple corner circle check around corner center (44,27) radius 8: knob circle inside rounded rect means distance from (44,27) to knob center <= 8 - rknob (if in corner quadrant) OR clamp:
                # exact: distance from point (xd,yd) to rectangle [-44,44]x[-27,27] + rknob <= 8 - 1.2
                cdx = max(abs(xd) - 44.0, 0.0); cdy = max(abs(yd) - 27.0, 0.0)
                if math.hypot(cdx, cdy) + rknob > 6.6:
                    continue"""
new_knob = """                # circle radius rknob inside rounded rect (half 52,35, R=8) shrunk by margin 1.5 -> half (50.5,33.5), R=6.5
                if abs(xd) > 50.5 - rknob or abs(yd) > 33.5 - rknob:
                    continue
                ccx, ccy = 44.0, 27.0  # arc centers of original R8; shrunk R=6.5 arc centers also (50.5-6.5, 33.5-6.5)=(44,27)
                if abs(xd) > ccx and abs(yd) > ccy:
                    if math.hypot(abs(xd) - ccx, abs(yd) - ccy) > 6.5 - rknob:
                        continue"""
s = s.replace(old_knob, new_knob)

open(p, 'w', encoding='utf-8').write(s)
print('updated planner')
