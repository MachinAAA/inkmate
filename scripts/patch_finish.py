p = 'scripts/finish_board.py'
src = open(p, encoding='utf-8').read()
i0 = src.index('    def run_converge(self, max_rounds=30):')
i1 = src.index("if __name__ == '__main__':")

new_block = r'''    def run_converge(self, max_rounds=40):
        best_snap = os.path.join(ROOT, 'scripts', f'{self.name}_soft_best.kicad_pcb')
        self.prepare_and_fill()
        rep = rb.run_kicad_drc(self.name)
        def sc_of(r):
            e_cnt = sum(1 for x in r.get('violations', []) if x.get('severity') == 'error')
            return (len(r.get('unconnected_items', [])), e_cnt)
        best_sc = sc_of(rep)
        shutil.copy(self.pcb_p, best_snap)
        rng = random.Random(12345)
        fail_mem = {}
        cur_p = self.pcb_p
        shutil.copy(best_snap, cur_p)

        for rd in range(max_rounds):
            # Fresh LoadBoard from current working pcb_p (prepare_and_fill does LoadBoard + fill + save)
            self.prepare_and_fill()
            rep = rb.run_kicad_drc(self.name)
            sc = sc_of(rep)
            print(f'[{self.name}] soft round {rd:2d} current sc={sc} best={best_sc}', flush=True)
            if sc[0] == 0 and sc[1] == 0:
                print(f'[{self.name}] CONVERGED FULL CLEAN: 0 unconnected, 0 errors, parity={len(rep.get("schematic_parity", []))}', flush=True)
                return True
            if sc[1] == 0 and sc[0] < best_sc[0]:
                best_sc = sc; shutil.copy(self.pcb_p, best_snap)
                print(f'[{self.name}]   -> new best snapshot sc={best_sc}', flush=True)

            self.build_static_geometry()
            self.build_dynamic()
            self.build_via_hard_mask()

            uuid_map = {}
            for fp in self.board.GetFootprints():
                for p in fp.Pads():
                    uuid_map[p.m_Uuid.AsString()] = p
            for t in list(self.board.GetTracks()):
                uuid_map[t.m_Uuid.AsString()] = t

            un = rep.get('unconnected_items', [])
            # prioritize targets we haven't just tried recently; compute a signature string
            def ukey(u):
                return '|'.join(sorted(it.get('uuid', '') for it in u.get('items', [])))
            ukeys = {ukey(u): u for u in un}
            # Choose target: least-failed or random among top few
            sorted_by_fail = sorted(ukeys.keys(), key=lambda k: (fail_mem.get(k, 0), rng.random()))
            target_k = sorted_by_fail[0]
            u = ukeys[target_k]
            fail_mem[target_k] = fail_mem.get(target_k, 0) + 1

            its = u.get('items', [])
            it0, it1 = its[0], its[1]
            o0, o1 = uuid_map.get(it0['uuid']), uuid_map.get(it1['uuid'])
            nc = None
            for o in (o0, o1):
                if o is not None and hasattr(o, 'GetNetCode'):
                    nc = int(o.GetNetCode()); break
            if not nc:
                continue
            net_obj = self.net_obj_by_nc.get(nc)
            if net_obj is None:
                continue
            stb = self.static_track_bad(nc)
            src = self.item_cells(o0, it0, nc, stb)
            dst = self.item_cells(o1, it1, nc, stb)
            p1 = it1.get('pos', {'x': self.gx0, 'y': self.gy0})
            gx_t, gy_t = int(round((p1['x'] - self.gx0) / rb.PITCH)), int(round((p1['y'] - self.gy0) / rb.PITCH))

            # 1) Try strict non-ripping bridge first
            path = self.astar(src, dst, gx_t, gy_t, nc, 10.0, 1.15, 60000) if (src and dst) else None
            mode = 'strict'
            n_del = 0
            if path is None and rd % 2 == 1 or (path is None and fail_mem[target_k] >= 2):
                # Try soft A* rip-up on targets we've already failed to strict-bridge, or odd rounds for exploration
                if path is None and fail_mem[target_k] >= 2:
                    for soft_c in (50.0, 20.0, 8.0):
                        path = self.astar_soft(src, dst, gx_t, gy_t, nc, soft_cost=soft_c, via_cost=12.0, w_heur=1.2, max_expand=150000)
                        if path is not None:
                            mode = f'soft({soft_c})'
                            break

            if path is None:
                print(f'[{self.name}]   target bridge A* failed (mode strict/soft tried), sc kept', flush=True)
                # fall back to best snapshot + random tiny rip of 2 tracks along target corridor? keep simple:
                continue

            if mode.startswith('soft'):
                # IMPORTANT: do NOT call board.GetTracks() inside remove_colliding_tracks after Remove -> it computes to_del first then removes
                n_del = self.remove_colliding_tracks(path, nc)
            self.add_bridge(path, nc, net_obj)
            filler = pcbnew.ZONE_FILLER(self.board)
            filler.Fill(self.board.Zones())
            self.board.BuildConnectivity()
            # SaveBoard after mutations is native and safe
            pcbnew.SaveBoard(self.pcb_p, self.board)
            # Verify this candidate immediately (next loop iteration reloads fresh from self.pcb_p)
            rep_c = rb.run_kicad_drc(self.name)
            sc_c = sc_of(rep_c)
            print(f'[{self.name}]   mode={mode} removed={n_del} -> cand sc={sc_c}', flush=True)
            # If soft made things much worse (unconnected > best_sc[0] + 6), restore best snapshot for next round
            if sc_c[1] != 0 or sc_c[0] > best_sc[0] + 6:
                shutil.copy(best_snap, self.pcb_p)
            else:
                # continue from this candidate (it becomes self.pcb_p); update best if improved
                if sc_c[1] == 0 and sc_c[0] < best_sc[0]:
                    best_sc = sc_c; shutil.copy(self.pcb_p, best_snap)
            fail_mem[target_k] = 0

        shutil.copy(best_snap, self.pcb_p)
        self.prepare_and_fill()
        rep_f = rb.run_kicad_drc(self.name)
        print(f'[{self.name}] FINISH best_sc={sc_of(rep_f)}', flush=True)
        return sc_of(rep_f)[0] == 0 and sc_of(rep_f)[1] == 0


'''
open(p, 'w', encoding='utf-8').write(src[:i0] + new_block + src[i1:])
print('patched finish_board.py run_converge OK')
