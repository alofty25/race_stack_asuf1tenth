# along-track error on the bottom straight, per pass (rows = passes, cols = x bins)
import numpy as np, sys
R = np.load(sys.argv[1]); t = R[:, 0]
x, y, h, vg, vo, ex, ey, eh, col = R[:, 1:10].T
al = (ex - x) * np.cos(h) + (ey - y) * np.sin(h)
m = np.isfinite(ex) & (y < 0) & (y > -2) & (x > 2) & (x < 12)
idx = np.where(m)[0]; breaks = np.where(np.diff(idx) > 50)[0]
for seg in np.split(idx, breaks + 1):
    row = []
    for x0 in range(2, 12):
        s = seg[(x[seg] >= x0) & (x[seg] < x0 + 1)]
        row.append(f'{np.median(al[s]):+.2f}' if len(s) else '  -  ')
    print(f't {t[seg[0]]-t[0]:6.0f}s  ' + ' '.join(row))
