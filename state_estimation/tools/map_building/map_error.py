#!/usr/bin/env python3
"""Score an occupancy map against a reference map (e.g. a Cartographer map vs the ground-truth `_gt` map).

    map_error.py MAP.yaml REF.yaml [--png overlay.png] [--res-ref]

Both maps are reduced to their wall-edge points (occupied cells next to free cells). MAP is aligned to REF
with a rigid ICP from many starting rotations (the two maps are usually in different frames), then a
similarity fit (rotation + translation + scale) is reported separately, so a stretched map shows up as
scale != 1 instead of hiding in the error. Reported:
  accuracy   distance of every MAP wall point to the nearest REF wall: median / p90 / max  (catches bent,
             doubled or ghost walls; max is the worst place in the map)
  coverage   share of REF wall points with a MAP wall within 10 cm (catches missing walls)
  scale      fitted similarity scale (1.000 = right size)
REF must be trustworthy (the `_gt` maps are ~3 cm). Offline use only: ground truth never enters the stack.
"""
import argparse, math, os, sys
import numpy as np, yaml
from PIL import Image
from scipy.spatial import cKDTree
from scipy.ndimage import binary_dilation


def load(ymlp):
    meta = yaml.safe_load(open(ymlp))
    img = np.array(Image.open(os.path.join(os.path.dirname(os.path.abspath(ymlp)), meta['image'])).convert('L')).astype(float) / 255
    if meta.get('negate', 0): img = 1 - img
    occ = (1 - img) > meta.get('occupied_thresh', 0.65)
    free = (1 - img) < meta.get('free_thresh', 0.25)
    return meta, occ, free


def wall_edges(ymlp):
    meta, occ, free = load(ymlp)
    rr, cc = np.nonzero(occ & binary_dilation(free))
    H = occ.shape[0]; r = meta['resolution']; o = meta['origin']
    return np.c_[o[0] + (cc + .5) * r, o[1] + (H - 1 - rr + .5) * r], meta


def rot(t): return np.array([[math.cos(t), -math.sin(t)], [math.sin(t), math.cos(t)]])


def fit(A, B, scale=False):
    """Least-squares R, t (and s) with B ~ s R A + t (Umeyama)."""
    ca, cb = A.mean(0), B.mean(0); A0, B0 = A - ca, B - cb
    U, S, Vt = np.linalg.svd(A0.T @ B0); D = np.diag([1, np.sign(np.linalg.det(Vt.T @ U.T))])
    R = Vt.T @ D @ U.T
    s = (S * np.diag(D)).sum() / (A0 ** 2).sum() if scale else 1.0
    return R, cb - s * R @ ca, s


def icp(P, tree, M, R, t, s=1.0, iters=30, scale=False, gate=None):
    for _ in range(iters):
        q = s * P @ R.T + t; d, j = tree.query(q)
        m = d < (gate if gate else max(0.15, np.percentile(d, 70)))
        if m.sum() < 10: break
        R, t, s = fit(P[m], M[j[m]], scale)
    return R, t, s, tree.query(s * P @ R.T + t)[0]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('map'); ap.add_argument('ref')
    ap.add_argument('--png', help='write an overlay (REF walls grey, MAP walls coloured by error)')
    ap.add_argument('--quiet', action='store_true', help='one result line only')
    a = ap.parse_args()

    P, _ = wall_edges(a.map); M, _ = wall_edges(a.ref)
    if len(P) < 50: sys.exit(f'{a.map}: only {len(P)} wall points - empty map?')
    tree = cKDTree(M)
    # global search: the maps are in unrelated frames and the centroids differ when coverage differs, so
    # score a grid of start rotations x offsets by truncated wall distance, then ICP the 12 best starts
    sub = P[np.random.default_rng(0).choice(len(P), min(400, len(P)), replace=False)]
    starts = []
    for th in np.radians(np.arange(0, 360, 4)):
        R0 = rot(th); c0 = M.mean(0) - R0 @ P.mean(0)
        for dx in np.arange(-3, 3.01, 0.5):
            for dy in np.arange(-3, 3.01, 0.5):
                t0 = c0 + (dx, dy)
                starts.append((np.minimum(tree.query(sub @ R0.T + t0)[0], 0.5).mean(), th, t0))
    starts.sort(key=lambda s: s[0])
    best = None
    for _, th, t0 in starts[:12]:
        R, t, s, d = icp(P, tree, M, rot(th), t0, iters=25)
        sc = np.minimum(d, 0.5).mean()
        if best is None or sc < best[0]: best = (sc, R, t)
    R, t, s, d = icp(P, tree, M, best[1], best[2], iters=60)
    R, t, s, d = icp(P, tree, M, R, t, iters=30, gate=0.30)   # final rigid fit on clear matches only
    _, _, sc, _ = icp(P, tree, M, R, t, iters=30, scale=True, gate=0.30)
    Pm = P @ R.T + t
    cov = (cKDTree(Pm).query(M)[0] < 0.10).mean()
    res = dict(median=np.median(d) * 100, p90=np.percentile(d, 90) * 100, p99=np.percentile(d, 99) * 100,
               max=d.max() * 100, coverage=cov * 100, scale=sc, rot=math.degrees(math.atan2(R[1, 0], R[0, 0])))
    line = (f"{os.path.basename(os.path.dirname(os.path.abspath(a.map)))}/{os.path.basename(a.map)}: "
            f"median {res['median']:.1f} cm  p90 {res['p90']:.1f}  p99 {res['p99']:.1f}  max {res['max']:.0f} cm  "
            f"coverage {res['coverage']:.1f}%  scale {res['scale']:.4f}")
    print(line)
    if not a.quiet:
        print(f"  aligned with rotation {res['rot']:.2f} deg, translation ({t[0]:.2f}, {t[1]:.2f}); "
              f"{len(P)} map / {len(M)} reference wall points")
        bad = Pm[d > 0.15]
        if len(bad):
            print(f"  {len(bad)} map wall points >15 cm off (ghost/doubled/bent walls), e.g. near "
                  + ", ".join(f"({x:.1f},{y:.1f})" for x, y in bad[np.random.default_rng(0).choice(len(bad), min(5, len(bad)), replace=False)]))
    if a.png:
        import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
        fig, ax = plt.subplots(figsize=(12, 9))
        ax.scatter(M[:, 0], M[:, 1], s=1, c='0.75', label='reference walls')
        sc_ = ax.scatter(Pm[:, 0], Pm[:, 1], s=1, c=np.clip(d * 100, 0, 20), cmap='turbo', vmin=0, vmax=20)
        fig.colorbar(sc_, ax=ax, label='wall error [cm] (clipped at 20)')
        ax.set_aspect('equal'); ax.set_title(line, fontsize=9); ax.legend(loc='upper right')
        fig.tight_layout(); fig.savefig(a.png, dpi=130)
        print(f'  overlay -> {a.png}')
    return res


if __name__ == '__main__':
    main()
