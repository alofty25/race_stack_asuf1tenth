#!/usr/bin/env python3
"""Deep probe of the localization pipeline (debug use of ground truth only).
Records for DUR seconds and reports, per stage:
 A timing      : rate, inter-arrival jitter, header-stamp age (now - stamp) per topic
 B lidar       : share of beams at range_max / inf / below range_min
 C wheel odom  : adapter speed vs ground-truth speed (scale, noise)
 D yaw rate    : adapter kinematic yaw rate and IMU gyro vs ground truth; effective wheelbase
 E dead reckon : adapter odom drift over 3 s windows vs ground truth (teleports excluded)
 F EKF         : output rate, speed/yaw-rate error vs ground truth
 G cartographer: map->odom update rate and correction jump sizes
 H TF          : age of latest map->base_link transform at lookup time
 I teleports   : simulator collision resets seen in ground truth
usage: loc_pipeline_probe.py [seconds]"""
import math, sys, time
from collections import defaultdict
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan, Imu, JointState
from std_msgs.msg import Float32
from tf2_ros import Buffer, TransformListener
from tf_transformations import euler_from_quaternion

DUR = float(sys.argv[1]) if len(sys.argv) > 1 else 90.0

def yaw_of(q):
    return euler_from_quaternion([q.x, q.y, q.z, q.w])[2]

def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))

class Probe(Node):
    def __init__(self):
        super().__init__('loc_pipeline_probe')
        self.arr = defaultdict(list)    # topic -> arrival times (wall)
        self.age = defaultdict(list)    # topic -> now - header.stamp
        self.gt = []                    # (t, x, y, yaw, v, wz)
        self.ad = []                    # adapter /odom: (t, x, y, yaw, v, wz)
        self.ekf = []                   # early_fusion: (t, v, wz)
        self.imu = []                   # (t, gz)
        self.steer = []                 # (t, rad)
        self.scan_stats = []            # (n, n_max, n_inf, n_min)
        self.mo = []                    # map->odom samples (t, x, y, yaw)
        self.tf_age = []
        self.tf = Buffer(); self.tfl = TransformListener(self.tf, self)
        S = self.create_subscription
        S(Odometry, '/autodrive/roboracer_1/odom', self.gt_cb, 50)
        S(Odometry, '/odom', self.ad_cb, 50)
        S(Odometry, '/early_fusion/odom', self.ekf_cb, 50)
        S(Imu, '/autodrive/roboracer_1/imu', self.imu_cb, 50)
        S(LaserScan, '/autodrive/roboracer_1/lidar', self.lidar_cb, 20)
        S(LaserScan, '/scan', lambda m: self.stamp('/scan', m.header), 20)
        S(JointState, '/autodrive/roboracer_1/left_encoder', lambda m: self.stamp('left_encoder', m.header), 50)
        S(Float32, '/autodrive/roboracer_1/steering', lambda m: self.steer.append((time.monotonic(), m.data)), 50)
        S(Odometry, '/car_state/odom', lambda m: self.stamp('/car_state/odom', m.header), 50)
        self.create_timer(0.01, self.tf_poll)

    def now_s(self):
        return self.get_clock().now().nanoseconds / 1e9

    def stamp(self, k, h):
        self.arr[k].append(time.monotonic())
        self.age[k].append(self.now_s() - (h.stamp.sec + h.stamp.nanosec / 1e9))

    def gt_cb(self, m):
        self.stamp('gt_odom', m.header)
        p = m.pose.pose.position
        self.gt.append((time.monotonic(), p.x, p.y, yaw_of(m.pose.pose.orientation), m.twist.twist.linear.x, m.twist.twist.angular.z))

    def ad_cb(self, m):
        self.stamp('/odom', m.header)
        p = m.pose.pose.position
        self.ad.append((time.monotonic(), p.x, p.y, yaw_of(m.pose.pose.orientation), m.twist.twist.linear.x, m.twist.twist.angular.z))

    def ekf_cb(self, m):
        self.stamp('/early_fusion/odom', m.header)
        self.ekf.append((time.monotonic(), m.twist.twist.linear.x, m.twist.twist.angular.z))

    def imu_cb(self, m):
        self.stamp('imu', m.header)
        self.imu.append((time.monotonic(), m.angular_velocity.z))

    def lidar_cb(self, m):
        self.stamp('lidar', m.header)
        r = np.asarray(m.ranges, dtype=float)
        self.scan_stats.append((len(r), int(np.sum(np.isclose(r, m.range_max, atol=1e-3) | (r > m.range_max))),
                                int(np.sum(~np.isfinite(r))), int(np.sum(r < m.range_min))))

    def tf_poll(self):
        try:
            t = self.tf.lookup_transform('map', 'odom', Time())
            q = t.transform.rotation
            st = t.header.stamp.sec + t.header.stamp.nanosec / 1e9
            if not self.mo or st != self.mo[-1][4]:
                self.mo.append((time.monotonic(), t.transform.translation.x, t.transform.translation.y, yaw_of(q), st))
            tb = self.tf.lookup_transform('map', 'base_link', Time())
            self.tf_age.append(self.now_s() - (tb.header.stamp.sec + tb.header.stamp.nanosec / 1e9))
        except Exception:
            pass

def interp(series, t, col):
    ts = series[:, 0]
    return np.interp(t, ts, series[:, col])

def pct(a, q):
    return float(np.percentile(a, q)) if len(a) else float('nan')

def main():
    rclpy.init(); n = Probe(); t0 = time.monotonic()
    while time.monotonic() - t0 < DUR:
        rclpy.spin_once(n, timeout_sec=0.005)
    print(f'=== localization pipeline probe, {DUR:.0f} s ===')
    print('\n[A] timing: rate | inter-arrival p50/p99/max (ms) | stamp age p50/p99 (ms)')
    for k in ['lidar', '/scan', 'imu', 'left_encoder', 'gt_odom', '/odom', '/early_fusion/odom', '/car_state/odom']:
        a = np.diff(np.array(n.arr[k])) * 1000 if len(n.arr[k]) > 2 else np.array([])
        ag = np.array(n.age[k]) * 1000
        rate = len(n.arr[k]) / DUR
        print(f'  {k:22s} {rate:6.1f} Hz | {pct(a,50):6.1f} {pct(a,99):7.1f} {a.max() if len(a) else float("nan"):7.1f} | {pct(ag,50):7.1f} {pct(ag,99):7.1f}')
    S = np.array(n.scan_stats)
    if len(S):
        print(f'\n[B] lidar: {S[0,0]} beams/scan; at/above range_max: {S[:,1].mean()/S[0,0]*100:.1f}% '
              f'(max {S[:,1].max()/S[0,0]*100:.1f}%); inf/nan: {S[:,2].mean()/S[0,0]*100:.1f}%; below range_min: {S[:,3].mean()/S[0,0]*100:.1f}%')
    G = np.array(n.gt); A = np.array(n.ad); E = np.array(n.ekf); I = np.array(n.imu); ST = np.array(n.steer)
    # teleports in ground truth
    if len(G) > 2:
        step = np.hypot(np.diff(G[:, 1]), np.diff(G[:, 2])); dtg = np.diff(G[:, 0])
        tele = np.where(step > np.maximum(0.5, 4 * np.abs(G[1:, 4]) * dtg + 0.3))[0]
        print(f'\n[I] ground truth: path {step[step < 0.5].sum():.1f} m, speed mean {np.abs(G[:,4]).mean():.2f} m/s, teleports (collision resets): {len(tele)}')
    else:
        tele = np.array([], dtype=int)
    if len(G) > 10 and len(A) > 10:
        t = A[:, 0]
        vg = interp(G, t, 4); va = A[:, 4]
        mv = np.abs(vg) > 0.2
        if mv.sum() > 20:
            k = (va[mv] @ vg[mv]) / (vg[mv] @ vg[mv])
            print(f'\n[C] wheel-odom speed vs GT: scale {k:.3f} (1.000 ideal), residual std {np.std(va[mv]-k*vg[mv]):.3f} m/s, '
                  f'mean abs err {np.mean(np.abs(va[mv]-vg[mv])):.3f} m/s')
        wg = interp(G, t, 5); wa = A[:, 5]
        mw = np.abs(wg) > 0.1
        if mw.sum() > 20:
            kw = (wa[mw] @ wg[mw]) / (wg[mw] @ wg[mw])
            print(f'[D] yaw rate: adapter kinematic/GT scale {kw:.3f}, residual std {np.std(wa[mw]-kw*wg[mw]):.3f} rad/s')
        if len(I) > 10:
            wi = np.interp(I[:, 0], G[:, 0], G[:, 5]); gz = I[:, 1]
            mi = np.abs(wi) > 0.1
            if mi.sum() > 20:
                ki = (gz[mi] @ wi[mi]) / (wi[mi] @ wi[mi])
                still = np.abs(wi) < 0.02
                print(f'    IMU gyro/GT scale {ki:.3f}, residual std {np.std(gz[mi]-ki*wi[mi]):.4f} rad/s, bias when GT~0: {gz[still].mean() if still.sum() else float("nan"):+.4f} rad/s')
        if len(ST) > 10:
            # effective wheelbase from GT: L = v*tan(delta)/wz
            d = np.interp(G[:, 0], ST[:, 0], ST[:, 1]); ok = (np.abs(G[:, 5]) > 0.2) & (np.abs(d) > 0.05) & (np.abs(G[:, 4]) > 0.3)
            if ok.sum() > 20:
                L = G[ok, 4] * np.tan(d[ok]) / G[ok, 5]
                print(f'    effective wheelbase from GT (v*tan(steer)/yaw_rate): median {np.median(L):.3f} m (adapter uses 0.324)')
        # dead reckoning drift over 3 s windows (skip windows containing teleports)
        tele_t = G[tele + 1, 0] if len(tele) else np.array([])
        errs, herrs, dists = [], [], []
        for ts in np.arange(A[0, 0], A[-1, 0] - 3, 1.0):
            te = ts + 3
            if np.any((tele_t >= ts - 0.2) & (tele_t <= te + 0.2)):
                continue
            a0 = [interp(A, ts, c) for c in (1, 2, 3)]; a1 = [interp(A, te, c) for c in (1, 2, 3)]
            g0 = [interp(G, ts, c) for c in (1, 2, 3)]; g1 = [interp(G, te, c) for c in (1, 2, 3)]
            # displacement expressed in the start frame of each
            def rel(p0, p1):
                dx, dy = p1[0] - p0[0], p1[1] - p0[1]; c, s = math.cos(-p0[2]), math.sin(-p0[2])
                return np.array([c * dx - s * dy, s * dx + c * dy]), wrap(p1[2] - p0[2])
            ra, ha = rel(a0, a1); rg, hg = rel(g0, g1)
            if np.linalg.norm(rg) < 0.5:
                continue
            errs.append(np.linalg.norm(ra - rg)); herrs.append(abs(math.degrees(wrap(ha - hg)))); dists.append(np.linalg.norm(rg))
        if errs:
            errs, herrs, dists = map(np.array, (errs, herrs, dists))
            print(f'[E] dead reckoning (adapter odom) over 3 s windows: n={len(errs)}, position drift median {np.median(errs):.3f} m '
                  f'({np.median(errs/dists)*100:.1f}% of distance), p90 {pct(errs,90):.3f} m; heading drift median {np.median(herrs):.1f} deg, p90 {pct(herrs,90):.1f} deg')
    if len(E) > 5 and len(G) > 10:
        vg = interp(G, E[:, 0], 4); wg = interp(G, E[:, 0], 5)
        print(f'\n[F] EKF early_fusion: {len(E)/DUR:.1f} Hz, speed err mean abs {np.mean(np.abs(E[:,1]-vg)):.3f} m/s, '
              f'yaw-rate err mean abs {np.mean(np.abs(E[:,2]-wg)):.3f} rad/s')
    M = np.array(n.mo)
    if len(M) > 3:
        dj = np.hypot(np.diff(M[:, 1]), np.diff(M[:, 2])); dyaw = np.degrees(np.abs([wrap(a) for a in np.diff(M[:, 3])]))
        print(f'\n[G] cartographer map->odom: {len(M)/DUR:.1f} updates/s; correction per update p50 {pct(dj,50)*100:.1f} cm, p99 {pct(dj,99)*100:.1f} cm, max {dj.max():.2f} m; '
              f'jumps >0.3 m: {(dj>0.3).sum()}, >1 m: {(dj>1).sum()}; yaw jumps >5 deg: {(dyaw>5).sum()}; total map->odom travel {dj.sum():.1f} m')
    ta = np.array(n.tf_age) * 1000
    if len(ta):
        print(f'[H] map->base_link TF age at lookup: p50 {pct(ta,50):.1f} ms, p99 {pct(ta,99):.1f} ms, max {ta.max():.1f} ms')

main()
