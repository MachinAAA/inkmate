p = 'scripts/repair_board.py'
src = open(p, encoding='utf-8').read()

i0 = src.index('    def item_cells(self, item_obj, fallback_pos, nc, stb):')
new_tail = r'''    def item_cells(self, item_obj, it_dict, nc, stb):
        desc = it_dict.get('description', '')
        pos = it_dict.get('pos', {'x': self.gx0, 'y': self.gy0})
        cells = []
        if isinstance(item_obj, pcbnew.PCB_VIA):
            p0 = item_obj.GetPosition()
            cx_m, cy_m = p0.x / 1e6, p0.y / 1e6
            for L in (0, 1):
                for dy in range(-2, 3):
                    for dx in range(-2, 3):
                        gx = int(round((cx_m - self.gx0) / PITCH)) + dx
                        gy = int(round((cy_m - self.gy0) / PITCH)) + dy
                        if 0 <= gx < self.W and 0 <= gy < self.H and math.hypot(gx * PITCH + self.gx0 - cx_m, gy * PITCH + self.gy0 - cy_m) <= 0.32:
                            if self.cell_ok(L, gy, gx, nc, stb):
                                cells.append((0 if L == 0 else self.H * self.W) + gy * self.W + gx)
        elif isinstance(item_obj, pcbnew.PCB_TRACK) and not isinstance(item_obj, pcbnew.PCB_VIA):
            L = 0 if item_obj.GetLayer() == pcbnew.F_Cu else (1 if item_obj.GetLayer() == pcbnew.B_Cu else -1)
            if L >= 0:
                s, e = item_obj.GetStart(), item_obj.GetEnd()
                length = math.hypot(e.x - s.x, e.y - s.y) / 1e6
                n = max(4, int(length / (PITCH * 0.4)))
                for k in range(n + 1):
                    t = k / n
                    x = s.x / 1e6 + (e.x - s.x) / 1e6 * t
                    y = s.y / 1e6 + (e.y - s.y) / 1e6 * t
                    gx, gy = int(round((x - self.gx0) / PITCH)), int(round((y - self.gy0) / PITCH))
                    if self.cell_ok(L, gy, gx, nc, stb):
                        cells.append((0 if L == 0 else self.H * self.W) + gy * self.W + gx)
        if not cells:
            # fallback / pad: determine layer from description and DRC pos
            layers = []
            if 'B.Cu' in desc and 'F.Cu' not in desc:
                layers = [1]
            elif 'F.Cu' in desc and 'B.Cu' not in desc:
                layers = [0]
            else:
                layers = [0, 1]
            gx0, gy0 = int(round((pos['x'] - self.gx0) / PITCH)), int(round((pos['y'] - self.gy0) / PITCH))
            for L in layers:
                for dy in range(-3, 4):
                    for dx in range(-3, 4):
                        gx, gy = gx0 + dx, gy0 + dy
                        if 0 <= gx < self.W and 0 <= gy < self.H and self.cell_ok(L, gy, gx, nc, stb):
                            # ensure not inside foreign pad rect (stb covers) and near pos (<=0.65mm)
                            if math.hypot(dx * PITCH, dy * PITCH) <= 0.65:
                                cells.append((0 if L == 0 else self.H * self.W) + gy * self.W + gx)
        return list(set(cells))

    def path_to_tracks_vias(self, path, net_obj):
        HW = self.H * self.W
        pts = []
        for nid in path:
            L = 0 if nid < HW else 1
            r = nid if nid < HW else nid - HW
            gy, gx = divmod(r, self.W)
            pts.append((L, round(self.gx0 + gx * PITCH, 4), round(self.gy0 + gy * PITCH, 4)))
        tracks = []
        vias = []
        i = 0
        while i < len(pts):
            L = pts[i][0]
            run = [(pts[i][1], pts[i][2])]
            j = i + 1
            while j < len(pts) and pts[j][0] == L:
                run.append((pts[j][1], pts[j][2]))
                j += 1
            # compress collinear 2D points
            simp = [run[0]]
            for k in range(1, len(run) - 1):
                ax, ay = run[k][0] - simp[-1][0], run[k][1] - simp[-1][1]
                bx, by = run[k + 1][0] - run[k][0], run[k + 1][1] - run[k][1]
                if abs(ax * by - ay * bx) > 1e-9 or (ax * bx + ay * by <= 0):
                    simp.append(run[k])
            if len(run) > 1:
                simp.append(run[-1])
            clean = []
            for q in simp:
                if not clean or abs(clean[-1][0] - q[0]) > 1e-7 or abs(clean[-1][1] - q[1]) > 1e-7:
                    clean.append(q)
            if len(clean) >= 2:
                tracks.append((L, clean, net_obj))
            if j < len(pts) and pts[j][0] != L:
                vias.append((run[-1][0], run[-1][1], net_obj))
            i = j
        return tracks, vias

    def add_bridge(self, path, nc, net_obj):
        trs, vias = self.path_to_tracks_vias(path, net_obj)
        for L, qpts, no in trs:
            for k in range(len(qpts) - 1):
                if abs(qpts[k][0] - qpts[k + 1][0]) < 1e-7 and abs(qpts[k][1] - qpts[k + 1][1]) < 1e-7:
                    continue
                t = pcbnew.PCB_TRACK(self.board)
                t.SetStart(pcbnew.VECTOR2I(mm(qpts[k][0]), mm(qpts[k][1])))
                t.SetEnd(pcbnew.VECTOR2I(mm(qpts[k + 1][0]), mm(qpts[k + 1][1])))
                t.SetWidth(mm(NEW_W))
                t.SetLayer(pcbnew.F_Cu if L == 0 else pcbnew.B_Cu)
                t.SetNet(no)
                self.board.Add(t)
                self._add_seg_grid(L, qpts[k][0], qpts[k][1], qpts[k + 1][0], qpts[k + 1][1], NEW_W, nc)
        for vx, vy, no in vias:
            pv = pcbnew.PCB_VIA(self.board)
            pv.SetPosition(pcbnew.VECTOR2I(mm(vx), mm(vy)))
            pv.SetWidth(mm(VIA_D))
            pv.SetDrill(mm(VIA_DRILL))
            pv.SetLayerPair(pcbnew.F_Cu, pcbnew.B_Cu)
            pv.SetNet(no)
            self.board.Add(pv)
            self._add_via_grid(vx, vy, nc, record_only=False)

    def repair(self, max_iters=10):
        for it in range(max_iters):
            t0 = time.time()
            # prepare_and_fill loads board, sets rules/zones, fills, saves, writes pro
            self.prepare_and_fill()
            rep = run_kicad_drc(self.name)
            v = rep.get('violations', [])
            errs = [x for x in v if x.get('severity') == 'error']
            un = rep.get('unconnected_items', [])
            sp = rep.get('schematic_parity', [])
            from collections import Counter
            print(f'[{self.name}] iter {it}: errors={len(errs)} {dict(Counter(x["type"] for x in errs))} unconnected={len(un)} parity={len(sp)}', flush=True)
            if not errs and not un and not sp:
                print(f'[{self.name}] FULL CLEAN DRC: 0 error, 0 unconnected, parity 0!', flush=True)
                return True
            if errs:
                for e in errs[:8]:
                    print('  err detail:', e['type'], e.get('description', '')[:120], [(it2.get('description', '')[:60], it2.get('pos')) for it2 in e.get('items', [])], flush=True)
            if not un:
                return False

            self.build_static_geometry()
            self.build_dynamic()
            uuid_map = {}
            for fp in self.board.GetFootprints():
                for p in fp.Pads():
                    uuid_map[p.m_Uuid.AsString()] = p
            for t in self.board.GetTracks():
                uuid_map[t.m_Uuid.AsString()] = t

            def udist(u):
                ps = [it2.get('pos', {'x': 0, 'y': 0}) for it2 in u.get('items', [])[:2]]
                if len(ps) == 2:
                    return math.hypot(ps[0]['x'] - ps[1]['x'], ps[0]['y'] - ps[1]['y'])
                return 999.0
            un_sorted = sorted(un, key=udist)
            bridged = 0
            failed_u = 0
            for u in un_sorted:
                its = u.get('items', [])
                if len(its) < 2:
                    continue
                it0, it1 = its[0], its[1]
                o0 = uuid_map.get(it0['uuid']); o1 = uuid_map.get(it1['uuid'])
                nc = None
                for o in (o0, o1):
                    if o is not None and hasattr(o, 'GetNetCode'):
                        nc = int(o.GetNetCode()); break
                if nc is None or nc == 0:
                    # fallback parse net name from description [net]
                    import re
                    m = re.search(r'\[(.*?)\]', it0.get('description', ''))
                    nname = m.group(1).lstrip('/') if m else None
                    # match via net_obj_by_nc by netname
                    found = None
                    for k_nc, n_obj in self.net_obj_by_nc.items():
                        if n_obj is not None and (n_obj.GetNetname() == nname or n_obj.GetNetname() == (m.group(1) if m else '')):
                            found = k_nc; break
                    nc = found
                    if nc is None:
                        failed_u += 1
                        continue
                net_obj = self.net_obj_by_nc.get(nc)
                if net_obj is None:
                    continue
                stb = self.static_track_bad(nc)
                src = self.item_cells(o0, it0, nc, stb)
                dst = self.item_cells(o1, it1, nc, stb)
                p1 = it1.get('pos', {'x': self.gx0, 'y': self.gy0})
                gx_t, gy_t = int(round((p1['x'] - self.gx0) / PITCH)), int(round((p1['y'] - self.gy0) / PITCH))
                path = None
                if src and dst:
                    path = self.astar(src, dst, gx_t, gy_t, nc, VIA_COST_DEFAULT, 1.15, 80000)
                    if path is None:
                        path = self.astar(src, dst, gx_t, gy_t, nc, 4.0, 1.3, 130000)
                if path is None:
                    failed_u += 1
                    print(f'  bridge FAILED {it0.get("description","")[:36]} -> {it1.get("description","")[:36]} src={len(src)} dst={len(dst)} found0={o0 is not None} found1={o1 is not None}', flush=True)
                    continue
                self.add_bridge(path, nc, net_obj)
                bridged += 1

            # Refill zones around new bridges, build connectivity, SAVE to disk before next DRC!
            filler = pcbnew.ZONE_FILLER(self.board)
            filler.Fill(self.board.Zones())
            self.board.BuildConnectivity()
            pcbnew.SaveBoard(self.pcb_p, self.board)
            print(f'[{self.name}] iter {it} added bridges={bridged}, failed={failed_u} (SAVED), t={time.time()-t0:.1f}s', flush=True)
            if bridged == 0:
                print(f'[{self.name}] No bridges added this round, stopping.', flush=True)
                return False
        return False


if __name__ == '__main__':
    names = sys.argv[1:] or ['mainboard']
    for nm in names:
        try:
            BoardRepairer(nm).repair(max_iters=10)
        except Exception:
            traceback.print_exc()
    sys.exit(0)
'''
open(p, 'w', encoding='utf-8').write(src[:i0] + new_tail)
print('patched repair_board.py tail OK')
