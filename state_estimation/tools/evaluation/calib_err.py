#!/usr/bin/env python3
"""Per-sample localization error using the seeder's world->map calibration
(passed as argv: theta_deg tx ty). Prints a 2 s timeline of error, speed and collisions."""
import math, sys, time
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Int32
from tf_transformations import euler_from_quaternion

th, TX, TY = math.radians(float(sys.argv[1])), float(sys.argv[2]), float(sys.argv[3])
DUR = float(sys.argv[4]) if len(sys.argv) > 4 else 60.0
c, s = math.cos(th), math.sin(th)

class N(Node):
    def __init__(self):
        super().__init__('calib_err')
        self.gt = None; self.v = 0.0; self.col = None; self.rows = []
        self.create_subscription(Odometry, '/autodrive/roboracer_1/odom', self.gt_cb, 10)
        self.create_subscription(PoseStamped, '/car_state/pose', self.est_cb, 10)
        self.create_subscription(Int32, '/autodrive/roboracer_1/collision_count', lambda m: setattr(self, 'col', m.data), 10)

    def gt_cb(self, m):
        p = m.pose.pose.position; q = m.pose.pose.orientation
        yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])[2]
        self.gt = (TX + c * p.x - s * p.y, TY + s * p.x + c * p.y, yaw + th)
        self.v = m.twist.twist.linear.x

    def est_cb(self, m):
        if self.gt is None: return
        q = m.pose.orientation
        yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])[2]
        e = math.hypot(m.pose.position.x - self.gt[0], m.pose.position.y - self.gt[1])
        ey = abs(math.degrees(math.atan2(math.sin(yaw - self.gt[2]), math.cos(yaw - self.gt[2]))))
        self.rows.append((time.monotonic(), e, ey, self.v, self.col))

rclpy.init(); n = N(); t0 = time.monotonic()
while time.monotonic() - t0 < DUR:
    rclpy.spin_once(n, timeout_sec=0.02)
R = n.rows
errs = sorted(r[1] for r in R)
print(f'samples={len(R)}  pos err median={errs[len(errs)//2]:.3f} p90={errs[int(len(errs)*.9)]:.3f} max={errs[-1]:.3f}')
yerrs = sorted(r[2] for r in R)
print(f'yaw err median={yerrs[len(yerrs)//2]:.1f}deg p90={yerrs[int(len(yerrs)*.9)]:.1f}deg')
b = 0
while b * 2 < DUR:
    ch = [r for r in R if t0 + b * 2 <= r[0] < t0 + b * 2 + 2]
    if ch:
        print(f'  t={b*2:3d}s err={sum(r[1] for r in ch)/len(ch):5.2f}m yaw={sum(r[2] for r in ch)/len(ch):5.1f}deg v={ch[-1][3]:4.2f} col={ch[-1][4]}')
    b += 1
