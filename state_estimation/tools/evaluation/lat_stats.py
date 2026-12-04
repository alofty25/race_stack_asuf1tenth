"""lateral error of the car (GT rear axle) to the raceline: whole lap and the left-hairpin exit; lap time"""
import json, math, sys, numpy as np
R = np.load(sys.argv[1]); t = R[:, 0] - R[0, 0]; x, y, h = R[:, 1], R[:, 2], R[:, 3]; col = R[:, 9]
w = json.load(open(sys.argv[2]))['global_traj_wpnts_iqp']['wpnts']
wx = np.array([p['x_m'] for p in w]); wy = np.array([p['y_m'] for p in w]); wpsi = np.array([p['psi_rad'] for p in w]); ws = np.array([p['s_m'] for p in w])
i = np.argmin((x[:, None] - wx[None]) ** 2 + (y[:, None] - wy[None]) ** 2, axis=1)
d = -(x - wx[i]) * np.sin(wpsi[i]) + (y - wy[i]) * np.cos(wpsi[i])
ok = np.r_[True, np.hypot(np.diff(x), np.diff(y)) < 0.3]
hz = ok & (ws[i] > 42.0) | ok & (ws[i] < 2.5)
ex = ok & (ws[i] > 0.8) & (ws[i] < 2.5)
print(f'lateral error |d|: whole lap median {np.median(abs(d[ok])):.3f} p95 {np.percentile(abs(d[ok]),95):.3f} max {abs(d[ok]).max():.3f} m')
print(f'  hairpin (s 42..2.5): inside max {d[hz].max():+.2f}  | exit (s 0.8..2.5) toward wall min {d[ex].min():+.2f} m (- = outside, wall side)')
print(f'  collisions in log: {int(col[-1]-col[np.argmax(col>=0)])}')
