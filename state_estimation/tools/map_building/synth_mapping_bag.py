#!/usr/bin/env python3
"""Synthesize a mapping bag on ANY occupancy map (e.g. the f1tenth_gym tracks) - a mapping benchmark whose
ground truth is exact (the map image itself), independent of the AutoDRIVE simulator.

    synth_mapping_bag.py MAP.yaml OUT_BAG [--seconds 240] [--speed 1.2] [--odom-scale 1.005]
                         [--yaw-scale 0.98] [--seed 0]

A follow-the-gap controller drives a kinematic bicycle (wheelbase 0.324 m) around the track at --speed.
Scans: f1tenth_gym's ScanSimulator2D (exact ray casting on the map), 1081 beams over 270 deg like the
AutoDRIVE lidar, beyond 10 m reported as range_max, 1 cm noise, 40 Hz, lidar 0.2733 m ahead of base_link.
/odom: integrated with errors like the AutoDRIVE adapter's measured ones (distance x --odom-scale, yaw rate
x --yaw-scale, plus white noise), 50 Hz. Also /tf_static (base_link->laser) and /gt/odom (true pose, for
scoring only). Then: carto_offline.sh OUT_BAG CONFIG.lua OUT MAP.yaml
"""
import argparse, math, os, sys
import numpy as np

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument('map'); ap.add_argument('out')
ap.add_argument('--seconds', type=float, default=240.0)
ap.add_argument('--speed', type=float, default=1.2)
ap.add_argument('--odom-scale', type=float, default=1.005)
ap.add_argument('--yaw-scale', type=float, default=0.98)
ap.add_argument('--seed', type=int, default=0)
a = ap.parse_args()

here = os.path.dirname(os.path.abspath(__file__))
gym = os.path.join(here, '../../../base_system/simulators/f110_simulator/f1tenth_gym/gym')
sys.path.insert(0, os.path.abspath(gym))
from f110_gym.envs.laser_models import ScanSimulator2D

FOV, NB, RMAX, LX, WB = 1.5 * math.pi, 1081, 10.0, 0.2733, 0.324
rng = np.random.default_rng(a.seed)
sim = ScanSimulator2D(NB, FOV, max_range=30.0)
ext = os.path.splitext(__import__('yaml').safe_load(open(a.map))['image'])[1]
sim.set_map(os.path.abspath(a.map), ext)
dt_map, res = sim.dt, sim.map_resolution
ang = -FOV / 2 + np.arange(NB) * FOV / (NB - 1)


def clearance(x, y):
    c = int((x - sim.orig_x) / res); r = int((y - sim.orig_y) / res)
    if not (0 <= r < dt_map.shape[0] and 0 <= c < dt_map.shape[1]): return 0.0
    return dt_map[r, c]


# start: the widest point of the biggest free region not touching the image border (outside of the track
# is often white too); heading: its longest free direction
from scipy.ndimage import label
lab, n = label(dt_map > 0.3)
border = set(np.unique(np.r_[lab[0], lab[-1], lab[:, 0], lab[:, -1]]))
sizes = [(np.sum(lab == k), k) for k in range(1, n + 1)
         if k not in border and dt_map[lab == k].max() < 4.0]      # a corridor, not an infield or a hall
k = max(sizes)[1] if sizes else max((np.sum(lab == k), k) for k in range(1, n + 1))[1]
d = np.where(lab == k, dt_map, 0)
rr, cc = np.nonzero(d == d.max())
x, y = sim.orig_x + (cc[0] + .5) * res, sim.orig_y + (rr[0] + .5) * res
full = ScanSimulator2D(360, 2 * math.pi - 1e-3, max_range=30.0); full.set_map(os.path.abspath(a.map), ext)
s0 = full.scan(np.array([x, y, 0.0]), None)
th = -math.pi + np.argmax(np.convolve(s0, np.ones(15) / 15, 'same')) * (2 * math.pi) / 359

DT = 0.005; t = 0.0; steer = 0.0
gt, scans, odo = [], [], []
ox = oy = oth = 0.0
next_scan, next_odom = 0.0, 0.0
while t < a.seconds:
    if t >= next_scan - 1e-9:
        lp = np.array([x + LX * math.cos(th), y + LX * math.sin(th), th])
        r = sim.scan(lp, rng, 0.01)
        meas = np.where(r > RMAX, RMAX, r).astype(np.float32)
        scans.append((t, meas))
        # follow the gap on the true scan: farthest smoothed direction within +-100 deg, away from walls
        sm = np.convolve(np.minimum(r, RMAX), np.ones(31) / 31, 'same')
        win = np.abs(ang) < math.radians(100)
        tgt = ang[win][np.argmax(sm[win])]
        left, right = np.min(r[(ang > 0.6) & (ang < 2.0)]), np.min(r[(ang < -0.6) & (ang > -2.0)])
        steer = float(np.clip(0.7 * tgt + 0.25 * (1 / max(right, .2) - 1 / max(left, .2)), -0.4, 0.4))
        next_scan += 0.025
    v = a.speed
    dth = v / WB * math.tan(steer)
    x += v * math.cos(th) * DT; y += v * math.sin(th) * DT; th += dth * DT
    # odometry with scale errors + noise
    vo = v * a.odom_scale * (1 + rng.normal(0, 0.01)); wo = dth * a.yaw_scale + rng.normal(0, 0.02)
    ox += vo * math.cos(oth) * DT; oy += vo * math.sin(oth) * DT; oth += wo * DT
    if t >= next_odom - 1e-9:
        odo.append((t, ox, oy, oth, vo, wo)); gt.append((t, x, y, th)); next_odom += 0.02
    if clearance(x, y) < 0.12:
        sys.exit(f'crashed at t={t:.1f}s ({x:.2f},{y:.2f}) - try a lower --speed')
    t += DT

gt = np.array(gt); path = np.hypot(*np.diff(gt[:, 1:3], axis=0).T).sum()
print(f'{a.seconds:.0f} s, {path:.0f} m driven, {len(scans)} scans, net turn {math.degrees(gt[-1,3]-gt[0,3]):.0f} deg')

import rosbag2_py
from rclpy.serialization import serialize_message
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import TransformStamped
T0 = 1_800_000_000 * 10**9


def stamp(msg, t):
    ns = T0 + int(t * 1e9); msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(ns, 10**9); return ns


def quat(m, yaw): m.z, m.w = math.sin(yaw / 2), math.cos(yaw / 2)


w = rosbag2_py.SequentialWriter()
w.open(rosbag2_py.StorageOptions(uri=a.out, storage_id='mcap'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
for i, (n, ty) in enumerate([('/scan', 'sensor_msgs/msg/LaserScan'), ('/odom', 'nav_msgs/msg/Odometry'),
                             ('/gt/odom', 'nav_msgs/msg/Odometry'), ('/tf_static', 'tf2_msgs/msg/TFMessage')]):
    w.create_topic(rosbag2_py.TopicMetadata(id=i, name=n, type=ty, serialization_format='cdr'))
tf = TransformStamped(); tf.header.frame_id = 'base_link'; tf.child_frame_id = 'laser'
tf.transform.translation.x = LX; tf.transform.rotation.w = 1.0
ns = stamp(tf, 0.0); w.write('/tf_static', serialize_message(TFMessage(transforms=[tf])), ns)
ev = [(t, 0, i) for i, (t, _) in enumerate(scans)] + [(o[0], 1, i) for i, o in enumerate(odo)]
for t, kind, i in sorted(ev):
    if kind == 0:
        m = LaserScan(); m.header.frame_id = 'laser'; ns = stamp(m, t)
        m.angle_min, m.angle_max, m.angle_increment = -FOV / 2, FOV / 2, FOV / (NB - 1)
        m.scan_time, m.range_min, m.range_max = 0.025, 0.06, RMAX
        m.ranges = scans[i][1].tolist(); w.write('/scan', serialize_message(m), ns)
    else:
        for topic, (px, py, pth), (vx, wz) in (('/odom', odo[i][1:4], odo[i][4:6]), ('/gt/odom', gt[i][1:4], (a.speed, 0.0))):
            m = Odometry(); m.header.frame_id = 'odom'; m.child_frame_id = 'base_link'; ns = stamp(m, t)
            m.pose.pose.position.x, m.pose.pose.position.y = px, py; quat(m.pose.pose.orientation, pth)
            m.twist.twist.linear.x, m.twist.twist.angular.z = vx, wz
            w.write(topic, serialize_message(m), ns)
del w
print(f'wrote {a.out}')
