#!/usr/bin/env python3
"""Turn a Cartographer map (cartographer_pbstream_to_ros_map output: MAP.yaml + .pgm) into the race map
format the global planner and SynPF use: NAME.png + NAME.yaml + pf_map.png, 255 = free, 0 = everything else.

    carto_to_racemap.py MAP.yaml OUT_DIR NAME [--occ 0.55]

Free = Cartographer free cells (p_occ < free_thresh) in the connected free region around the map origin
(the trajectory starts there), so specks seen through gaps or outside the barriers are dropped.
Walls = cells with p_occ > --occ. 0.55 instead of the usual 0.65 keeps walls that some beams pass
through (the AutoDRIVE tyre barriers): +6..13 % wall coverage on the test runs at no accuracy cost.
Cells that are neither stay 0, like walls (same as maps built by build_gt_map.py).
"""
import argparse, os
import numpy as np, yaml
from PIL import Image
from scipy.ndimage import label, binary_fill_holes

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument('map'); ap.add_argument('out_dir'); ap.add_argument('name')
ap.add_argument("--occ", type=float, default=0.55)
ap.add_argument("--hole", type=float, default=2.0, help="fill enclosed non-free islands smaller than this [m^2]")
a = ap.parse_args()

meta = yaml.safe_load(open(a.map))
img = np.array(Image.open(os.path.join(os.path.dirname(os.path.abspath(a.map)), meta['image'])).convert('L')).astype(float) / 255
p = img if meta.get('negate', 0) else 1 - img                 # occupancy probability
free = p < meta.get('free_thresh', 0.196)
occ = p > a.occ
free &= ~occ
res = meta['resolution']; ox, oy = meta['origin'][:2]; H, W = free.shape
lab, n = label(free)
r0, c0 = int(H - 1 - (0.0 - oy) / res), int((0.0 - ox) / res)     # map origin = where mapping started
start = lab[max(0, min(H - 1, r0)), max(0, min(W - 1, c0))]
if start == 0:                                                     # origin not on a free cell: biggest region
    ids, cnt = np.unique(lab[lab > 0], return_counts=True); start = ids[np.argmax(cnt)]
keep = lab == start
# small enclosed islands in the driven area are unobserved/ghost cells (e.g. a sliver on the long straight
# where the matcher smeared a pass), not obstacles: fill them. The infield is far bigger than --hole.
holes, nh = label(binary_fill_holes(keep) & ~keep)
if nh:
    area = np.bincount(holes.ravel())[1:] * res * res
    small = np.flatnonzero(area < a.hole) + 1
    keep |= np.isin(holes, small)
    print(f'filled {len(small)} enclosed islands < {a.hole} m^2 (kept {nh - len(small)}: '
          + ', '.join(f'{x:.1f}' for x in sorted(area[area >= a.hole])) + ' m^2)')
out =np.where(keep, 255, 0).astype(np.uint8)
os.makedirs(a.out_dir, exist_ok=True)
for nm in (a.name, 'pf_map'):
    Image.fromarray(out).save(os.path.join(a.out_dir, nm + '.png'))
yaml.safe_dump({'image': a.name + '.png', 'resolution': float(res), 'origin': [float(ox), float(oy), 0.0],
                'negate': 0, 'occupied_thresh': 0.65, 'free_thresh': 0.196},
               open(os.path.join(a.out_dir, a.name + '.yaml'), 'w'), default_flow_style=False)
print(f'{a.out_dir}/{a.name}.png/.yaml + pf_map.png: {W}x{H} @ {res} m, free {keep.sum() * res * res:.1f} m^2, '
      f'{n - 1} free specks dropped')
