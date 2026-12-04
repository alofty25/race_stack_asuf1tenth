#!/usr/bin/env python3
"""60 s synchronized recording: est pose vs ground truth, and steering chain
(/ackermann_cmd rad -> /autodrive/.../steering_command normalized -> /autodrive/.../steering actual)."""
import math, time
import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Float32
from ackermann_msgs.msg import AckermannDriveStamped

DUR = 60.0

class D(Node):
    def __init__(self):
        super().__init__('diag')
        self.gt = None; self.cmd = None; self.scmd = None; self.sact = None
        self.pairs = []; self.steer = []
        self.create_subscription(Odometry, '/autodrive/roboracer_1/odom', lambda m: setattr(self, 'gt', (m.pose.pose.position.x, m.pose.pose.position.y)), 10)
        self.create_subscription(PoseStamped, '/car_state/pose', self.est_cb, 10)
        self.create_subscription(AckermannDriveStamped, '/ackermann_cmd', lambda m: setattr(self, 'cmd', m.drive.steering_angle), 10)
        self.create_subscription(Float32, '/autodrive/roboracer_1/steering_command', self.scmd_cb, 10)
        self.create_subscription(Float32, '/autodrive/roboracer_1/steering', lambda m: setattr(self, 'sact', m.data), 10)

    def est_cb(self, m):
        if self.gt is not None:
            self.pairs.append((time.monotonic(), m.pose.position.x, m.pose.position.y, *self.gt))

    def scmd_cb(self, m):
        self.scmd = m.data
        if self.cmd is not None and self.sact is not None:
            self.steer.append((self.cmd, m.data, self.sact))

def rigid(A, B, scale=False):
    ca, cb = A.mean(0), B.mean(0)
    H = (A - ca).T @ (B - cb) / len(A)
    U, S, Vt = np.linalg.svd(H)
    d = np.sign(np.linalg.det(Vt.T @ U.T))
    Dm = np.diag([1, d])
    R = Vt.T @ Dm @ U.T
    s = (S * np.diag(Dm)).sum() / ((A - ca) ** 2).sum(1).mean() if scale else 1.0
    t = cb - s * R @ ca
    return s, R, t, np.linalg.norm(s * A @ R.T + t - B, axis=1)

def main():
    rclpy.init(); n = D(); t0 = time.monotonic()
    while time.monotonic() - t0 < DUR:
        rclpy.spin_once(n, timeout_sec=0.02)
    P = np.array(n.pairs); A, B = P[:, 1:3], P[:, 3:5]
    print(f'pose samples={len(P)}  gt span x {np.ptp(B[:,0]):.1f} m, y {np.ptp(B[:,1]):.1f} m, path {np.linalg.norm(np.diff(B,axis=0),axis=1).sum():.1f} m')
    for sc in (False, True):
        s, R, t, r = rigid(A, B, sc)
        print(f"{'similarity' if sc else 'rigid     '}: scale={s:.3f} rot={math.degrees(math.atan2(R[1,0],R[0,0])):.1f} err mean={r.mean():.3f} p95={np.percentile(r,95):.3f} max={r.max():.3f}")
    # local consistency: compare per-step displacement of est vs gt (frame-independent)
    de = np.linalg.norm(np.diff(A, axis=0), axis=1); dg = np.linalg.norm(np.diff(B, axis=0), axis=1)
    print(f'step-length est/gt ratio (sum) = {de.sum()/max(dg.sum(),1e-6):.3f}   est jumps>0.2m: {(de>0.2).sum()}  gt jumps>0.2m: {(dg>0.2).sum()}')
    S = np.array(n.steer)
    if len(S):
        nz = np.abs(S[:, 0]) > 0.02
        ratio = S[nz, 1] / S[nz, 0]
        print(f'steer samples={len(S)}  cmd rad range {S[:,0].min():.3f}..{S[:,0].max():.3f}')
        print(f'  normalized/rad ratio: median={np.median(ratio):.3f} (expected 1/0.4189={1/0.4189:.3f})')
        print(f'  |steering_command| >= 0.99 (saturated): {(np.abs(S[:,1])>=0.99).mean()*100:.1f}%')
        print(f'  actual steering vs command corr={np.corrcoef(S[:,1], S[:,2])[0,1]:.3f}  actual range {S[:,2].min():.3f}..{S[:,2].max():.3f}')

main()
