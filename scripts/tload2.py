
import sys, traceback
import pcbnew
try:
    io = pcbnew.PCB_IO_KICAD_SEXPR()
    fp = io.FootprintLoad(sys.argv[1], sys.argv[2])
    print('loaded:', fp)
except Exception as e:
    print('EXC:', repr(e))
