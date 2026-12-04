#!/usr/bin/env python3
"""Analyse odom_profile_rec.py output: adapter / encoder distance vs GT, by window type. usage: FILE.npz [R]"""
import sys, numpy as np
d = np.load(sys.argv[1]); R = float(sys.argv[2]) if len(sys.argv) > 2 else 0.0606
G, A, EL, ER = d['G'], d['A'], d['EL'], d['ER']
t0 = G[0, 0]; T = G[-1, 0]
gstep = np.hypot(np.diff(G[:, 2]), np.diff(G[:, 3])); tele_t = G[1:, 0][gstep > 0.3]
def dist_xy(arr, a, b):
    s = arr[(arr[:, 0] >= a) & (arr[:, 0] < b)]
    return np.hypot(np.diff(s[:, 2]), np.diff(s[:, 3])).sum() if len(s) > 2 else np.nan
def dist_enc(E, a, b):
    s = E[(E[:, 0] >= a) & (E[:, 0] < b)]
    if len(s) < 3: return np.nan
    x = np.diff(s[:, 2]); x = np.arctan2(np.sin(x), np.cos(x)); return np.abs(x).sum() * R
rows = []
W = 1.0
for a in np.arange(t0, T - W, W):
    b = a + W
    if np.any((tele_t > a - 1.0) & (tele_t < b + 0.3)): continue
    s = G[(G[:, 0] >= a) & (G[:, 0] < b)]
    if len(s) < 10: continue
    g = dist_xy(G, a, b)
    if g < 0.2: continue
    yawr = abs(np.arctan2(np.sin(s[-1, 4] - s[0, 4]), np.cos(s[-1, 4] - s[0, 4]))) / W
    v0 = np.hypot(*(s[len(s)//4, 2:4] - s[0, 2:4])) / (s[len(s)//4, 0] - s[0, 0])
    v1 = np.hypot(*(s[-1, 2:4] - s[-len(s)//4, 2:4])) / (s[-1, 0] - s[-len(s)//4, 0])
    rows.append((g, dist_xy(A, a, b), 0.5 * (dist_enc(EL, a, b) + dist_enc(ER, a, b)), yawr, (v1 - v0) / W, g / W,
                 dist_enc(EL, a, b), dist_enc(ER, a, b)))
r = np.array(rows); g, ad, en, yr, acc, v, el, er = r.T
def rep(name, m):
    if m.sum() == 0: return
    print(f'{name:34s} n={m.sum():3d}  adapter/GT {ad[m].sum()/g[m].sum():.4f}  encoders/GT {en[m].sum()/g[m].sum():.4f}  (L {el[m].sum()/g[m].sum():.4f}, R {er[m].sum()/g[m].sum():.4f})  speed {v[m].mean():.2f} m/s')
rep('all windows', np.ones(len(r), bool))
rep('straight (|yaw rate| < 0.1 rad/s)', yr < 0.1)
rep('curve (|yaw rate| > 0.3 rad/s)', yr > 0.3)
rep('straight & accelerating (>0.2 m/s2)', (yr < 0.1) & (acc > 0.2))
rep('straight & steady (|a| < 0.1)', (yr < 0.1) & (abs(acc) < 0.1))
rep('straight & braking (< -0.2)', (yr < 0.1) & (acc < -0.2))
for lo, hi in ((0, 0.8), (0.8, 1.2), (1.2, 1.6), (1.6, 3)):
    rep(f'speed {lo}-{hi} m/s (wall time)', (v >= lo) & (v < hi))
# timing: encoder stamp gaps vs GT stamp gaps, duplicate angles while moving
for nm, E in (('L', EL), ('R', ER)):
    dd = np.abs(np.diff(E[:, 2])); sg = np.diff(E[:, 1]) * 1000
    print(f'encoder {nm}: zero-delta msgs {np.mean(dd < 1e-6)*100:.1f}%, stamp gap p1/p50/p99 {np.percentile(sg,1):.1f}/{np.percentile(sg,50):.1f}/{np.percentile(sg,99):.1f} ms')
print(f'GT/encoder per message ratio check: GT msgs {len(G)}, enc msgs {len(EL)}')
