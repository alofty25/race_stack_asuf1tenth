# along-track error profile around the lap (bottom straight = y in -2..0), plus time-shift fit there
import numpy as np, sys
R = np.load(sys.argv[1]); t = R[:, 0]
x, y, h, vg, vo, ex, ey, eh, col = R[:, 1:10].T
ok = np.isfinite(ex)
al = (ex - x) * np.cos(h) + (ey - y) * np.sin(h)
v = np.hypot(np.gradient(x, t), np.gradient(y, t))
m = ok & (y < 0) & (y > -2) & (x > 2) & (x < 12)
print(f'bottom straight: n={m.sum()} along median {np.median(al[m]):+.3f} m, speed median {np.median(v[m]):.2f} m/s (wall)')
# best time shift: est(t) vs gt(t - tau)
best = None
for tau in np.arange(-1.0, 1.01, 0.02):
    gx = np.interp(t - tau, t, x); gy = np.interp(t - tau, t, y)
    e = np.median(np.hypot(ex[m] - gx[m], ey[m] - gy[m]))
    if best is None or e < best[1]: best = (tau, e)
print(f'best time shift on straight: {best[0]*1000:+.0f} ms (positive = estimate lags), residual median {best[1]:.3f} m')
# along error by x bins on the straight, per lap segment
for x0 in range(2, 12):
    mm = m & (x >= x0) & (x < x0 + 1)
    if mm.sum(): print(f'  x {x0}..{x0+1}: along {np.median(al[mm]):+.2f} m  v {np.median(v[mm]):.2f}')
