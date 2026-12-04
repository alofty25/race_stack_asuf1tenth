#!/usr/bin/env python3
"""print CW or CCW for a global_waypoints.json (iqp raceline)"""
import json, sys, numpy as np
w = json.load(open(sys.argv[1]))['global_traj_wpnts_iqp']['wpnts']
x = np.array([p['x_m'] for p in w]); y = np.array([p['y_m'] for p in w])
print('CCW' if np.sum(x * np.roll(y, -1) - np.roll(x, -1) * y) > 0 else 'CW')
