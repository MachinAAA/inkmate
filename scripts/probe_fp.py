import sys, pcbnew
d = sys.argv[1]
bad = []
for n in sys.argv[2:]:
    fp = pcbnew.FootprintLoad(d, n)
    if fp is None:
        bad.append(n)
print('BADLIST=' + ','.join(bad))
