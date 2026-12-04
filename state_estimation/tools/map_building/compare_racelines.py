#!/usr/bin/env python3
"""Compare two global_waypoints.json: start, direction, length, speed, and wall clearance measured on a map.
usage: OLD_JSON NEW_JSON CHECK_MAP_YAML"""
import json, sys, os, math, numpy as np, yaml
from PIL import Image
from scipy.ndimage import distance_transform_edt
m = yaml.safe_load(open(sys.argv[3])); im = np.array(Image.open(os.path.join(os.path.dirname(sys.argv[3]), m['image'])).convert('L'))
free = im > 128; dist = distance_transform_edt(free) * m['resolution']; H = im.shape[0]
def clear(x, y):
    c = ((x - m['origin'][0]) / m['resolution']).astype(int); r = H - 1 - ((y - m['origin'][1]) / m['resolution']).astype(int)
    ok = (c >= 0) & (c < im.shape[1]) & (r >= 0) & (r < H); out = np.zeros(len(x)); out[ok] = dist[r[ok], c[ok]]; return out
for f in sys.argv[1:3]:
    d = json.load(open(f)); w = d['global_traj_wpnts_iqp']['wpnts']
    x = np.array([p['x_m'] for p in w]); y = np.array([p['y_m'] for p in w]); v = np.array([p['vx_mps'] for p in w])
    area = 0.5 * np.sum(x * np.roll(y, -1) - np.roll(x, -1) * y)
    L = np.sum(np.hypot(np.diff(x), np.diff(y))); c = clear(x, y)
    print(f"{f.split('/')[-2]:24s} n={len(w)} start=({x[0]:.2f},{y[0]:.2f}) psi0={math.degrees(w[0]['psi_rad']):.0f} "
          f"dir={'CCW' if area > 0 else 'CW'} len={L:.1f}m v={v.min():.1f}..{v.max():.1f} "
          f"clearance(center->wall) min={c.min():.2f} p5={np.percentile(c,5):.2f} m | {d['map_info_str']['data'][:160]}")
