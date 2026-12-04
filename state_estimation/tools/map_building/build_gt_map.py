#!/usr/bin/env python3
"""OFFLINE: build an occupancy map from scans recorded with record_gt_scans.py (ground-truth poses).
The map frame is the simulator world frame moved by a rigid transform. With --ref OLD_YAML the transform
is fitted (ICP on wall points) so the new map overlays the old one as closely as possible; otherwise
--theta/--tx/--ty are used. Output: NAME.png + NAME.yaml + pf_map.png in OUT_DIR, in the format the
race stack's global planner writes (0 = occupied, 255 = free).
usage: build_gt_map.py OUT_DIR NAME REC.npz [REC2.npz ...] [--ref OLD_YAML] [--theta DEG --tx X --ty Y]"""
import argparse, math, os
import numpy as np, yaml
from PIL import Image
from scipy.spatial import cKDTree
from scipy.ndimage import binary_dilation, label

ap = argparse.ArgumentParser()
ap.add_argument('out_dir'); ap.add_argument('name'); ap.add_argument('recs', nargs='+')
ap.add_argument('--ref'); ap.add_argument('--theta', type=float, default=0.0)
ap.add_argument('--tx', type=float, default=0.0); ap.add_argument('--ty', type=float, default=0.0)
ap.add_argument('--res', type=float, default=0.05)
ap.add_argument('--lidar_x', type=float, default=0.2733)   # lidar ahead of the ground-truth reference (bridge TF)
ap.add_argument('--free_max', type=float, default=8.0)     # trace free space at most this far
a = ap.parse_args()
RES = a.res

# ---------------- load and thin out scans ----------------
poses, ranges = [], []
for f in a.recs:
    d = np.load(f); poses.append(d['pose']); ranges.append(d['ranges'])
    amin, ainc, rmax = float(d['angle_min']), float(d['angle_increment']), float(d['range_max'])
P = np.vstack(poses); Rg = np.vstack(ranges)
keep = [0]
for i in range(1, len(P)):           # skip near-duplicates (car parked or slow)
    q = P[keep[-1]]
    if math.hypot(*(P[i, :2] - q[:2])) > 0.04 or abs(math.remainder(P[i, 2] - q[2], 2 * math.pi)) > 0.03:
        keep.append(i)
P, Rg = P[keep], Rg[keep]
ang = amin + np.arange(Rg.shape[1]) * ainc
print(f'{len(P)} scans after thinning, {Rg.shape[1]} beams, range_max {rmax}')

def lidar_world(p):
    c, s = np.cos(p[:, 2]), np.sin(p[:, 2])
    return np.c_[p[:, 0] + c * a.lidar_x, p[:, 1] + s * a.lidar_x, p[:, 2]]
L = lidar_world(P)
hit = np.isfinite(Rg) & (Rg > 0.1) & (Rg < rmax - 0.05)

# wall points (world) for the frame fit
sub = slice(None, None, 3)
ex = L[sub, 0:1] + Rg[sub] * np.cos(L[sub, 2:3] + ang); ey = L[sub, 1:2] + Rg[sub] * np.sin(L[sub, 2:3] + ang)
W = np.c_[ex[hit[sub]], ey[hit[sub]]]
W = np.unique(np.round(W / RES).astype(int), axis=0) * RES

# ---------------- world -> map transform ----------------
def rot(t): return np.array([[math.cos(t), -math.sin(t)], [math.sin(t), math.cos(t)]])
def wall_edges(ymlp):
    meta = yaml.safe_load(open(ymlp))
    img = np.array(Image.open(os.path.join(os.path.dirname(ymlp), meta['image'])).convert('L')).astype(float) / 255
    if meta.get('negate', 0): img = 1 - img
    occ = (1 - img) > meta.get('occupied_thresh', 0.65); free = (1 - img) < meta.get('free_thresh', 0.25)
    rr, cc = np.nonzero(occ & binary_dilation(free))
    H = occ.shape[0]; r = meta['resolution']; o = meta['origin']
    return np.c_[o[0] + (cc + .5) * r, o[1] + (H - 1 - rr + .5) * r]
Rm, tm = rot(math.radians(a.theta)), np.array([a.tx, a.ty])
if a.ref:
    M = wall_edges(a.ref); tree = cKDTree(M)
    def icp(R, t, iters):
        for _ in range(iters):
            p = W @ R.T + t; d, j = tree.query(p); m = d < max(0.15, np.percentile(d, 70))
            A, B = W[m], M[j[m]]; ca, cb = A.mean(0), B.mean(0)
            U, S, Vt = np.linalg.svd((A - ca).T @ (B - cb)); D = np.diag([1, np.sign(np.linalg.det(Vt.T @ U.T))])
            R = Vt.T @ D @ U.T; t = cb - R @ ca
        return R, t, tree.query(W @ R.T + t)[0]
    best = None
    for dth in np.radians(np.arange(-20, 21, 5)):        # start around the given calibration
        R0 = rot(math.radians(a.theta) + dth); t0 = M.mean(0) - R0 @ W.mean(0)
        R1, t1, d = icp(R0, t0, 15)
        if best is None or np.median(d) < best[0]: best = (np.median(d), R1, t1)
    Rm, tm, d = icp(best[1], best[2], 60)
    print(f'frame fitted to {os.path.basename(a.ref)}: rotation {math.degrees(math.atan2(Rm[1,0], Rm[0,0])):.2f} deg, '
          f'translation ({tm[0]:.2f}, {tm[1]:.2f})')
    print(f'  new walls vs old map walls: median {np.median(d)*100:.1f} cm, p90 {np.percentile(d,90)*100:.1f} cm, '
          f'max {d.max()*100:.0f} cm (this is the old map\'s error)')
th = math.atan2(Rm[1, 0], Rm[0, 0])
Lm = np.c_[L[:, :2] @ Rm.T + tm, L[:, 2] + th]          # lidar poses in the map frame
Wm = W @ Rm.T + tm

# ---------------- occupancy counting ----------------
xmin, ymin = Wm.min(0) - 1.0; xmax, ymax = Wm.max(0) + 1.0
NX, NY = int(math.ceil((xmax - xmin) / RES)), int(math.ceil((ymax - ymin) / RES))
hits = np.zeros(NX * NY, np.int32); frees = np.zeros(NX * NY, np.int32)
def cells(x, y):
    i = np.floor((x - xmin) / RES).astype(np.int64); j = np.floor((y - ymin) / RES).astype(np.int64)
    ok = (i >= 0) & (i < NX) & (j >= 0) & (j < NY)
    return (j * NX + i)[ok]
step = RES / 2
for b in range(0, len(Lm), 50):
    lp = Lm[b:b + 50]; rg = Rg[b:b + 50]; hb = hit[b:b + 50]
    A = lp[:, 2:3] + ang; cx, cy = np.cos(A), np.sin(A)
    np.add.at(hits, cells((lp[:, 0:1] + rg * cx)[hb], (lp[:, 1:2] + rg * cy)[hb]), 1)
    rf = np.where(hb, rg - 1.5 * RES, np.minimum(np.nan_to_num(rg, nan=rmax, posinf=rmax), a.free_max))
    for k in range(int(a.free_max / step)):        # sample along all beams of the batch at once
        t = k * step; m = rf > t
        if not m.any(): break
        c = np.unique(cells((lp[:, 0:1] + t * cx)[m], (lp[:, 1:2] + t * cy)[m]))  # count a cell once per batch step
        frees[c] += 1
hits = hits.reshape(NY, NX); frees = frees.reshape(NY, NX)
obs = hits + frees
occ = (hits >= 2) & (hits >= 0.25 * obs)
free = (frees >= 2) & ~occ
# keep only the free region the car drove in (drops specks seen through gaps or outside the track)
lab, _ = label(free)
pi = np.floor((Lm[:, 0] - xmin) / RES).astype(int); pj = np.floor((Lm[:, 1] - ymin) / RES).astype(int)
ids, cnt = np.unique(lab[pj, pi][lab[pj, pi] > 0], return_counts=True)
free = lab == ids[np.argmax(cnt)]
print(f'grid {NX}x{NY} @ {RES} m; free {free.sum()*RES*RES:.1f} m^2, wall cells {occ.sum()}, '
      f'driven poses inside free area {np.mean(free[pj, pi])*100:.1f}%')

os.makedirs(a.out_dir, exist_ok=True)
img = np.where(free, 255, 0).astype(np.uint8)[::-1]      # row 0 = top (max y)
for nm in (a.name, 'pf_map'):
    Image.fromarray(img).save(os.path.join(a.out_dir, nm + '.png'))
meta = {'image': a.name + '.png', 'resolution': RES, 'origin': [float(xmin), float(ymin), 0.0],
        'negate': 0, 'occupied_thresh': 0.65, 'free_thresh': 0.196}
yaml.safe_dump(meta, open(os.path.join(a.out_dir, a.name + '.yaml'), 'w'), default_flow_style=False)
np.savez(os.path.join(a.out_dir, 'gt_map_frame.npz'), R=Rm, t=tm)
print(f'world->map: theta {math.degrees(th):.3f} deg, t ({tm[0]:.3f}, {tm[1]:.3f}); wrote {a.out_dir}/{a.name}.png/.yaml')
