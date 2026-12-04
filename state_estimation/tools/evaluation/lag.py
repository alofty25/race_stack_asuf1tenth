import numpy as np, math, sys
R = np.load(sys.argv[1]); t = R[:, 0] - R[0, 0]
x, y, h, vg, vo, ex, ey, eh, col = R[:, 1:10].T
e = np.hypot(ex - x, ey - y); ok = np.isfinite(e)
# along-track / cross-track components using GT heading
al = (ex - x) * np.cos(h) + (ey - y) * np.sin(h); cr = -(ex - x) * np.sin(h) + (ey - y) * np.cos(h)
dh = np.degrees(np.arctan2(np.sin(eh - h), np.cos(eh - h)))
yawrate = np.degrees(np.gradient(np.unwrap(h), t))
for name, m in (('left hairpin zone x<0.5,y>-0.9,y<1.5', (x < 0.5) & (y > -0.9) & (y < 1.5)), ('elsewhere', ~((x < 0.5) & (y > -0.9) & (y < 1.5)))):
    m = m & ok & (np.abs(yawrate) < 200)
    print(f'{name}: n={m.sum()} err median {np.median(e[m]):.3f} p90 {np.percentile(e[m],90):.3f} | along median {np.median(al[m]):+.3f} | cross median {np.median(cr[m]):+.3f} | heading err median {np.median(dh[m]):+.1f} deg | |yaw rate| median {np.median(np.abs(yawrate[m])):.0f} deg/s')
# correlation of along-track error with speed (lag => along ~ -v*latency)
m = ok & (np.abs(yawrate) < 200)
v = np.hypot(np.gradient(x, t), np.gradient(y, t))
mm = m & (v < 5)
A = np.polyfit(v[mm], al[mm], 1); print(f'along-track error vs speed: slope {A[0]*1000:.0f} ms (negative = estimate lags), offset {A[1]:+.3f} m')
B = np.polyfit(yawrate[mm], dh[mm], 1); print(f'heading error vs yaw rate: slope {B[0]*1000:.0f} ms')
