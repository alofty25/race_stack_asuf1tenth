#!/usr/bin/env python3
"""Measure how the simulator maps the normalized steering command [-1,1] to the actual
steering angle it reports (rad). Fits actual = k * command over unsaturated samples.
If k == max_steer_rad used by f110_autodrive (0.4189), the adapter is consistent."""
import time
import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32

DUR = 40.0
rclpy.init(); n = Node('steer_scale')
state = {'cmd': None}; pairs = []
n.create_subscription(Float32, '/autodrive/roboracer_1/steering_command', lambda m: state.__setitem__('cmd', m.data), 10)
def act(m):
    if state['cmd'] is not None:
        pairs.append((state['cmd'], m.data))
n.create_subscription(Float32, '/autodrive/roboracer_1/steering', act, 10)
t0 = time.monotonic()
while time.monotonic() - t0 < DUR:
    rclpy.spin_once(n, timeout_sec=0.02)
P = np.array(pairs)
print(f'samples={len(P)}')
# the sim rate-limits steering (3.2 rad/s), so only use samples where command has been steady-ish
m = (np.abs(P[:, 0]) > 0.05) & (np.abs(P[:, 0]) < 0.95)
c, a = P[m, 0], P[m, 1]
k = (c @ a) / (c @ c)
print(f'unsaturated samples={m.sum()}  fit: actual_rad = {k:.4f} * command')
print(f'actual range {P[:,1].min():.3f}..{P[:,1].max():.3f} rad;  median |actual/command| = {np.median(np.abs(a/c)):.4f}')
print('expected 0.5236 (IROS 2026 guide; f110_autodrive max_steer_rad must match, else the sim scales commanded angles)')
