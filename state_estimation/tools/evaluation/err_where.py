import numpy as np, math, sys
R = np.load(sys.argv[1]); t = R[:, 0] - R[0, 0]; x, y, h, ex, ey = R[:, 1], R[:, 2], R[:, 3], R[:, 6], R[:, 7]
ok = np.isfinite(ex); e = np.hypot(ex - x, ey - y)
al = (ex - x) * np.cos(h) + (ey - y) * np.sin(h); cr = -(ex - x) * np.sin(h) + (ey - y) * np.cos(h)
big = ok & (e > 0.25)
print(f'samples with error > 0.25 m: {big.mean()*100:.1f}%  | along-track part median {np.median(abs(al[big])):.2f} m, cross-track {np.median(abs(cr[big])):.2f} m')
g = np.floor(np.c_[x[big], y[big]] / 2).astype(int); u, c = np.unique(g, axis=0, return_counts=True)
for k in np.argsort(-c)[:5]: print(f'  region x {u[k][0]*2}..{u[k][0]*2+2}, y {u[k][1]*2}..{u[k][1]*2+2}: {c[k]} samples, along mean {np.mean(al[big][(g==u[k]).all(1)]):+.2f} m')
