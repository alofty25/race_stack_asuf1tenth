#!/usr/bin/env python3
"""Overlay two map images in the map frame: old walls red, new walls green, shared yellow. usage: OLD_YAML NEW_YAML OUT_PNG"""
import sys, os, numpy as np, yaml
from PIL import Image
def load(p):
    m = yaml.safe_load(open(p)); im = np.array(Image.open(os.path.join(os.path.dirname(p), m['image'])).convert('L'))
    return im < 128, m['resolution'], m['origin']
(o, r, oo), (n, _, no) = load(sys.argv[1]), load(sys.argv[2])
x0, y0 = min(oo[0], no[0]), min(oo[1], no[1])
x1 = max(oo[0] + o.shape[1]*r, no[0] + n.shape[1]*r); y1 = max(oo[1] + o.shape[0]*r, no[1] + n.shape[0]*r)
W, H = int((x1-x0)/r)+1, int((y1-y0)/r)+1
def place(g, org):
    out = np.ones((H, W), bool)  # unknown outside = occupied
    c0 = int(round((org[0]-x0)/r)); rtop = H - int(round((org[1]-y0)/r)) - g.shape[0]
    out[rtop:rtop+g.shape[0], c0:c0+g.shape[1]] = g; return out
O, N = place(o, oo), place(n, no)
from scipy.ndimage import binary_dilation
Oe = O & binary_dilation(~O); Ne = N & binary_dilation(~N)
img = np.full((H, W, 3), 255, np.uint8); img[~N] = (235, 235, 235)
img[Oe] = (220, 40, 40); img[Ne] = (30, 160, 60); img[Oe & Ne] = (200, 170, 0)
Image.fromarray(img).resize((W*3, H*3), Image.NEAREST).save(sys.argv[3]); print('wrote', sys.argv[3], W, H)
