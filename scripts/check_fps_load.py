import os, sys, glob
import pcbnew
pretty = sys.argv[1]
names = []
for f in sorted(os.listdir(pretty)):
    if not f.endswith('.kicad_mod'): continue
    name = f[:-10]
    fp = pcbnew.FootprintLoad(pretty, name)
    if fp is None:
        print('LOAD_FAIL', name); sys.exit(1)
    npads = 0
    for p in fp.Pads(): npads += 1
    names.append((name, npads))
print('ALL_LOADED_OK count=', len(names))
for n, c in names: print(' ', n, c)
