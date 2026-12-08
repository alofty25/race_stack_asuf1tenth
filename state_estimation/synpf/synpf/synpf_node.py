#!/usr/bin/env python3
"""
SynPF for ROS 2 Jazzy.

Port of the SynPF particle filter from ForzaETH/particle_filter (MIT licence, Lim et al.,
"Robustness Evaluation of Localization Techniques for Autonomous Racing", DATE 2024,
arXiv:2401.07658), which builds on the MIT racecar particle filter and range_libc.

Kept from SynPF: boxed beam selection, precomputed beam sensor model evaluated in range_libc,
TUM-improved odometry motion model, squash factor, off-track particle penalty.

Added for the ASUF / AutoDRIVE IROS 2026 stack:
  * publishes map->odom (the AutoDRIVE adapter owns odom->base_link), re-stamped on every odom
    message so map->base_link is always fresh;
  * global relocalization: scores tens of thousands of candidate poses over the whole track in one
    range_libc batch and seeds particles around the best distinct ones. Runs at start-up and
    whenever the car is "kidnapped" (simulator checkpoint reset after a collision);
  * health = share of lidar beams that agree with the map at the estimated pose, published on
    /localization/health, with state on /localization/status;
  * while relocalizing, publishes zero speed on /safety_stop (top-priority ackermann_mux input),
    for at most `reloc_max_stop_s`.
No ground-truth topics are used.
"""
import json
import math
import os
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy
from scipy.ndimage import distance_transform_edt

import range_libc
import tf2_ros
from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry, OccupancyGrid
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32, String
from scipy.spatial import cKDTree
try:
    from f110_msgs.msg import WpntArray
except ImportError:            # running outside the race stack
    WpntArray = None


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + np.pi) % (2.0 * np.pi) - np.pi


TRACKING, RELOCALIZING = 'TRACKING', 'RELOCALIZING'


class SynPF(Node):
    def __init__(self):
        super().__init__('synpf')
        P = self.declare_parameter
        self.N = int(P('max_particles', 2000).value)
        self.DES_BEAMS = int(P('des_lidar_beams', 21).value)
        self.INV_SQUASH = 1.0 / float(P('squash_factor', 2.2).value)
        self.MAX_RANGE = float(P('max_range', 10.0).value)
        self.RANGE_METHOD = str(P('range_method', 'glt').value)
        self.THETA_DISC = int(P('theta_discretization', 150).value)
        self.Z_HIT = float(P('z_hit', 0.85).value)
        self.Z_SHORT = float(P('z_short', 0.10).value)
        self.Z_MAX = float(P('z_max', 0.025).value)
        self.Z_RAND = float(P('z_rand', 0.025).value)
        self.SIGMA_HIT = float(P('sigma_hit', 0.15).value)
        self.LAM_SHORT = float(P('lambda_short', 0.25).value)
        self.A1 = float(P('alpha_1', 0.5).value)
        self.A2 = float(P('alpha_2', 0.015).value)
        self.A3 = float(P('alpha_3', 1.0).value)
        self.A4 = float(P('alpha_4', 0.1).value)
        # SynPF shifts the translation noise forward by half a std ("more likely that we move forward").
        # Applied on every update, that makes the cloud travel (1 + bias * alpha_3) x the odometry
        # distance; where the scan has no along-track information (a long straight with parallel walls)
        # nothing pulls it back and the estimate runs ahead (+3 m on the IROS compete straight).
        self.TRANS_BIAS = float(P('trans_noise_bias', 0.5).value)
        self.GLOBAL_MARGIN = float(P('reloc_global_margin', 0.08).value)
        self.LAM_THRESH = float(P('lam_thresh', 0.1).value)
        self.ASPECT = float(P('lidar_aspect_ratio', 3.5).value)
        self.INIT_VAR_XY = float(P('initial_var_xy', 0.5).value)
        self.INIT_VAR_TH = float(P('initial_var_theta', 0.4).value)
        # health / relocalization
        self.HEALTH_BEAMS = int(P('health_beams', 120).value)
        self.HEALTH_TOL = float(P('health_tol', 0.25).value)
        self.LOST_THRESH = float(P('lost_health', 0.35).value)
        self.LOST_TIME = float(P('lost_time_s', 0.3).value)
        self.KIDNAP_THRESH = float(P('kidnap_health', 0.15).value)
        self.GOOD_THRESH = float(P('good_health', 0.55).value)
        self.RELOC_GRID = float(P('reloc_grid_m', 0.2).value)
        self.RELOC_HEADINGS = int(P('reloc_headings', 72).value)
        self.RELOC_BEAMS = int(P('reloc_beams', 60).value)
        self.RELOC_K = int(P('reloc_candidates', 12).value)
        self.RELOC_WALL_CLEAR = float(P('reloc_wall_clearance_m', 0.15).value)
        self.RELOC_RETRY = float(P('reloc_retry_s', 1.0).value)
        self.RELOC_MAX_STOP = float(P('reloc_max_stop_s', 1.0).value)
        self.CONFIRM_DOMINANCE = float(P('confirm_dominance', 0.9).value)
        self.CONFIRM_TRAVEL = float(P('confirm_travel_m', 1.0).value)
        self.TELEPORT_FRAC = float(P('teleport_beam_fraction', 0.25).value)
        self.TELEPORT_DIFF = float(P('teleport_beam_diff_m', 0.3).value)
        self.TELEPORT_MAX_HEALTH = float(P('teleport_max_health', 0.45).value)
        self.USE_DIR_PRIOR = bool(P('race_direction_prior', True).value)
        self.DIR_PRIOR_TOL = math.radians(float(P('race_direction_tol_deg', 35.0).value))
        self.RESET_BACK = float(P('reset_back_window_m', 8.0).value)
        map_name = str(P('map_name', 'unknown').value)
        self.CP_FILE = os.path.expanduser(str(P('checkpoint_file', '').value) or
                                          f'~/.ros/synpf_checkpoints_{map_name}.json')
        self.CP_LEARN_TRAVEL = float(P('checkpoint_learn_travel_m', 6.0).value)
        self.CP_BACK_FRAC = float(P('checkpoint_back_fraction', 0.75).value)
        self.CP_RADIUS = float(P('checkpoint_search_radius_m', 3.0).value)
        self.CP_MIN_HEALTH = float(P('checkpoint_min_health', 0.8).value)
        self.CP_ANGLE = math.radians(float(P('checkpoint_search_angle_deg', 25.0).value))
        # Off by default since Phase 3: one wrong fix (e.g. start-up away from the start line) gets learned,
        # and look-alike corridors then pass the health check at that checkpoint after every reset.
        self.USE_CP = bool(P('use_learned_checkpoints', False).value)
        self.checkpoints = []            # learned reset poses [x, y, th, count] in the map frame
        if self.USE_CP:
            try:
                with open(self.CP_FILE) as f:
                    self.checkpoints = json.load(f)
            except (OSError, ValueError):
                pass
        self.learn = None                # pending checkpoint measurement after a reset / start-up
        self.reloc_kind = 'startup'
        self.LOST_WIN = float(P('lost_window_m', 8.0).value)
        self.START_WIN = float(P('start_window_m', 6.0).value)
        self.SCAN_TOPIC = str(P('scan_topic', '/scan').value)
        self.ODOM_TOPIC = str(P('odom_topic', '/odom').value)

        # state
        self.map_info = None
        self.rm = None
        self.permissible = None
        self.cands = None
        self.laser_off = None
        self.beam_idx = None
        self.particles = np.zeros((self.N, 3))
        self.weights = np.full(self.N, 1.0 / self.N)
        self.pose = None                 # inferred base_link pose in map
        self.odom_pose = None            # latest odom->base_link (x, y, th)
        self.odom_stamp = None
        self.last_upd_odom = None        # odom pose at the previous filter update
        self.correction = None           # map->odom (x, y, th)
        self.state = RELOCALIZING
        self.need_reloc = True
        self.reloc_t = 0.0
        self.episode_t = 0.0
        self.good_count = 0
        self.bad_since = None
        self.n_reloc = 0
        self.travel = 0.0
        # Online odometry scale. On a straight the scan has no along-track information, so the pose
        # follows odometry and a few % of wheel-odometry scale error became 0.5 m of drift. Over a lap the
        # scan-corrected path is the true distance: compare it with raw odometry and scale the motion.
        self.ODOM_SCALE_ON = bool(P('odom_scale_online', True).value)
        self.odom_scale = float(P('odom_scale_init', 1.0).value)
        self.SCALE_MIN, self.SCALE_MAX = 0.9, 1.1
        self.scale_win = None            # {'pose','odom'} chord sums for the current window
        self.scale_ref = None            # (pose, raw odom pose) at the last chord sample
        self.n_scale_upd = 0
        self.reloc_travel = 0.0
        self.dominance = 0.0
        self.started = False
        self.pre_loss_pose = None
        self.scan_hist = []
        self.n_teleport_suppressed = 0
        self.teleport_log_t = 0.0
        self.cand_dir_ok = None          # candidates whose heading matches the race direction
        self.cand_s = None               # raceline progress of each candidate
        self.track_len = None            # raceline length (m), from /global_waypoints
        self.scale_s0 = None             # raceline position where odometry-scale windows start and end
        self.reloc_attempt = 0
        self.reloc_window = None         # (s_ref, back, ahead) or None; start-up window set on first waypoints
        self.max_scan_change = 0.0
        self.health = 0.0
        self.t_stats = []

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(OccupancyGrid, '/map', self.map_cb, latched)
        self.create_subscription(LaserScan, self.SCAN_TOPIC, self.scan_cb, 5)
        self.create_subscription(Odometry, self.ODOM_TOPIC, self.odom_cb, 20)
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.initialpose_cb, 1)
        if WpntArray is not None and self.USE_DIR_PRIOR:
            self.create_subscription(WpntArray, '/global_waypoints', self.wpnts_cb, 1)
        self.pose_pub = self.create_publisher(PoseStamped, '/pf/pose', 5)
        self.health_pub = self.create_publisher(Float32, '/localization/health', 5)
        self.status_pub = self.create_publisher(String, '/localization/status', 5)
        self.stop_pub = self.create_publisher(AckermannDriveStamped, '/safety_stop', 5)
        self.tfb = tf2_ros.TransformBroadcaster(self)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.create_timer(5.0, self.report)
        self.get_logger().info('SynPF waiting for /map, /scan, odom and base_link->laser')

    # ------------------------------------------------------------------ map
    def map_cb(self, msg: OccupancyGrid):
        if self.rm is not None:
            return
        t0 = time.time()
        self.map_info = msg.info
        res = msg.info.resolution
        omap = range_libc.PyOMap(msg)
        self.MAX_PX = int(self.MAX_RANGE / res)
        if self.RANGE_METHOD == 'glt':
            self.rm = range_libc.PyGiantLUTCast(omap, self.MAX_PX, self.THETA_DISC)
        else:
            self.rm = range_libc.PyCDDTCast(omap, self.MAX_PX, self.THETA_DISC)
        grid = np.array(msg.data, dtype=np.int16).reshape((msg.info.height, msg.info.width))
        self.permissible = grid == 0
        self.precompute_sensor_model(res)
        self.build_candidates(res)
        self.get_logger().info(f'map {msg.info.width}x{msg.info.height} @ {res:.3f} m loaded, '
                               f'{self.RANGE_METHOD} ready, {len(self.cands)} relocalization candidates '
                               f'({time.time() - t0:.1f} s)')

    def precompute_sensor_model(self, res):
        W = self.MAX_PX + 1
        s = self.SIGMA_HIT / res
        lam = self.LAM_SHORT / res
        r = np.arange(W, dtype=float)[:, None]      # observed range (px)
        d = np.arange(W, dtype=float)[None, :]      # expected range (px)
        z = d - r
        gau = np.exp(-(z * z) / (2.0 * s * s)) / (s * math.sqrt(2.0 * math.pi))
        ex = lam * np.exp(-lam * r) * (r <= d)
        table = self.Z_HIT * gau / gau.sum(axis=0) + self.Z_SHORT * ex / ex.sum(axis=0)
        table[self.MAX_PX, :] += self.Z_MAX
        table[:self.MAX_PX, :] += self.Z_RAND / self.MAX_PX
        table /= table.sum(axis=0)
        self.rm.set_sensor_model(np.ascontiguousarray(table))

    def build_candidates(self, res):
        clear = distance_transform_edt(self.permissible) * res
        stride = max(1, int(round(self.RELOC_GRID / res)))
        rows, cols = np.nonzero(clear >= self.RELOC_WALL_CLEAR)
        keep = (rows % stride == 0) & (cols % stride == 0)
        rows, cols = rows[keep], cols[keep]
        xy = self.cells_to_world(rows, cols)
        th = np.linspace(-np.pi, np.pi, self.RELOC_HEADINGS, endpoint=False)
        self.cands = np.zeros((len(xy) * len(th), 3), dtype=np.float32)
        self.cands[:, 0] = np.repeat(xy[:, 0], len(th))
        self.cands[:, 1] = np.repeat(xy[:, 1], len(th))
        self.cands[:, 2] = np.tile(th, len(xy))

    def wpnts_cb(self, msg):
        """Race-direction prior: after a reset (and at the start) the car faces along the raceline."""
        if self.cand_dir_ok is not None or self.cands is None or len(msg.wpnts) < 10:
            return
        xy = np.array([[w.x_m, w.y_m] for w in msg.wpnts])
        d = np.roll(xy, -1, axis=0) - np.roll(xy, 1, axis=0)
        hdg = np.arctan2(d[:, 1], d[:, 0])                 # direction of travel along the raceline
        self.wp_tree = cKDTree(xy)
        seg = np.hypot(*(np.roll(xy, -1, axis=0) - xy).T)
        self.wp_s = np.concatenate([[0.0], np.cumsum(seg[:-1])])
        self.track_len = float(seg.sum())
        # odometry-scale anchor: the sharpest corner, where the scan pins the along-track position best
        k = np.abs(wrap(np.roll(hdg, -3) - np.roll(hdg, 3))) / np.maximum(np.roll(self.wp_s, -3) - np.roll(self.wp_s, 3), 1e-3)
        k[np.abs(np.roll(self.wp_s, -3) - np.roll(self.wp_s, 3)) > 5.0] = 0.0     # ignore the wrap-around
        self.scale_s0 = float(self.wp_s[int(np.argmax(k))])
        _, nn = self.wp_tree.query(self.cands[:, :2])
        self.cand_s = self.wp_s[nn]
        self.cand_dir_ok = np.abs(wrap(self.cands[:, 2] - hdg[nn])) < self.DIR_PRIOR_TOL
        self.get_logger().info(f'race-direction prior: {self.cand_dir_ok.sum()} of {len(self.cands)} '
                               f'candidates face along the raceline (track {self.track_len:.1f} m, '
                               f'odometry-scale anchor s={self.scale_s0:.1f} m)')
        if self.n_reloc == 0:          # start-up: the car spawns near the start of the raceline
            self.reloc_window = (0.0, -self.START_WIN, self.START_WIN)

    def s_of(self, pose):
        return float(self.wp_s[self.wp_tree.query(pose[:2])[1]])

    def ds(self, s, s_ref):
        """signed distance along the raceline, wrapped to [-L/2, L/2)"""
        L = self.track_len
        return (s - s_ref + L / 2.0) % L - L / 2.0

    def cells_to_world(self, rows, cols):
        i = self.map_info
        a = yaw_of(i.origin.orientation)
        mx, my = (cols + 0.5) * i.resolution, (rows + 0.5) * i.resolution
        return np.c_[i.origin.position.x + math.cos(a) * mx - math.sin(a) * my,
                     i.origin.position.y + math.sin(a) * mx + math.cos(a) * my]

    def world_to_cells(self, xy):
        i = self.map_info
        a = yaw_of(i.origin.orientation)
        dx, dy = xy[:, 0] - i.origin.position.x, xy[:, 1] - i.origin.position.y
        mx = (math.cos(a) * dx + math.sin(a) * dy) / i.resolution
        my = (-math.sin(a) * dx + math.cos(a) * dy) / i.resolution
        H, Wd = self.permissible.shape
        return np.clip(my.astype(int), 0, H - 1), np.clip(mx.astype(int), 0, Wd - 1)

    # ------------------------------------------------------------- beams
    def setup_beams(self, scan: LaserScan):
        n = len(scan.ranges)
        ang = scan.angle_min + np.arange(n) * scan.angle_increment
        self.scan_angles = ang
        self.beam_idx = self.boxed_indices(ang)
        self.beam_ang = ang[self.beam_idx].astype(np.float32)
        self.health_idx = np.linspace(0, n - 1, self.HEALTH_BEAMS).astype(int)
        self.reloc_idx = np.linspace(0, n - 1, self.RELOC_BEAMS).astype(int)
        self.reloc_ang = ang[self.reloc_idx].astype(np.float32)
        self.get_logger().info(f'scan: {n} beams, filter uses {len(self.beam_idx)} boxed beams, '
                               f'health {self.HEALTH_BEAMS}, relocalization {self.RELOC_BEAMS}')

    def boxed_indices(self, beam_angles):
        """Evenly spaced beams along a virtual corridor of the given aspect ratio (TUM / SynPF)."""
        n = len(beam_angles)
        mid = n // 2
        idxs = [mid]
        a = self.ASPECT
        proj = 2 * a * np.array([np.cos(beam_angles), np.sin(beam_angles)])
        inter = np.zeros((2, n))
        corners = [(a, 1), (a, -1), (-a, -1), (-a, 1)]
        for k in range(4):
            x1, y1 = corners[k]
            x2, y2 = corners[(k + 1) % 4]
            for i in range(n):
                x4, y4 = proj[0, i], proj[1, i]
                den = (x1 - x2) * (-y4) - (y1 - y2) * (-x4)
                if den == 0:
                    continue
                t = (x1 * (-y4) - y1 * (-x4)) / den
                u = (x1 * (y1 - y2) - y1 * (x1 - x2)) / den
                if 0 <= t <= 1.0 and 0 <= u <= 1.0:
                    inter[0, i], inter[1, i] = u * x4, u * y4
        dist = np.hypot(np.diff(inter[0]), np.diff(inter[1]))
        step = dist.sum() / (self.DES_BEAMS - 1)
        i, acc, half = mid + 1, 0.0, self.DES_BEAMS // 2 + 1
        while len(idxs) <= half:
            acc += dist[i]
            if acc >= step:
                acc = 0.0
                idxs.append(i - 1)
            i += 1
            if i == n - 1:
                idxs.append(n - 1)
                break
        mirrored = [2 * idxs[0] - j for j in idxs[1:]][::-1]
        return np.clip(np.array(mirrored + idxs), 0, n - 1)

    def clean(self, r):
        r = np.asarray(r, dtype=np.float32).copy()
        r[~np.isfinite(r)] = self.MAX_RANGE
        np.clip(r, 0.0, self.MAX_RANGE, out=r)
        return r

    def to_laser(self, poses):
        q = np.empty((len(poses), 3), dtype=np.float32)
        c, s = np.cos(poses[:, 2]), np.sin(poses[:, 2])
        q[:, 0] = poses[:, 0] + c * self.laser_off[0] - s * self.laser_off[1]
        q[:, 1] = poses[:, 1] + s * self.laser_off[0] + c * self.laser_off[1]
        q[:, 2] = poses[:, 2]
        return q

    # ------------------------------------------------------------- callbacks
    def odom_cb(self, msg: Odometry):
        p = msg.pose.pose
        self.odom_pose = np.array([p.position.x, p.position.y, yaw_of(p.orientation)])
        self.odom_stamp = msg.header.stamp
        if self.correction is not None:
            self.publish_map_odom(msg.header.stamp)

    def initialpose_cb(self, msg: PoseWithCovarianceStamped):
        p = msg.pose.pose
        self.seed([(p.position.x, p.position.y, yaw_of(p.orientation))], self.INIT_VAR_XY, self.INIT_VAR_TH)
        self.get_logger().info('re-initialised from /initialpose')

    def scan_cb(self, scan: LaserScan):
        if self.rm is None or self.odom_pose is None:
            return
        if self.laser_off is None:
            try:
                t = self.tf_buffer.lookup_transform('base_link', scan.header.frame_id or 'laser', rclpy.time.Time())
                self.laser_off = np.array([t.transform.translation.x, t.transform.translation.y])
                self.setup_beams(scan)
            except Exception:
                return
        t0 = time.perf_counter()
        ranges = self.clean(scan.ranges)
        now = time.monotonic()
        if not self.started:
            self.started = True
            self.reloc_t = self.episode_t = now
            self.learn = {'odom': self.odom_pose.copy(), 'travel0': self.travel, 'good': 0}
            self.get_logger().info(f'{len(self.checkpoints)} learned checkpoints loaded from {self.CP_FILE}')
        self.check_teleport(ranges, now, scan.header.stamp)
        if self.need_reloc and self.n_reloc == 0 and self.cand_s is None and now - self.episode_t < 5.0 \
                and self.USE_DIR_PRIOR and WpntArray is not None:
            return                             # wait (max 5 s) for the raceline before the first fix
        if self.need_reloc:
            self.relocalize(ranges)
            self.need_reloc = False
            self.last_upd_odom = self.odom_pose.copy()
        self.mcl(ranges)
        self.health = self.compute_health(self.pose, ranges)
        self.update_state(now)
        self.publish(ranges)
        self.update_learning()
        self.update_odom_scale()
        self.t_stats.append((time.perf_counter() - t0) * 1000.0)

    # ------------------------------------------------------------- filter
    def motion_model(self, parts):
        cur, last = self.odom_pose, self.last_upd_odom
        dx, dy = (cur[0] - last[0]) * self.odom_scale, (cur[1] - last[1]) * self.odom_scale
        dth = float(wrap(cur[2] - last[2]))
        d_trans = math.hypot(dx, dy)
        if d_trans < 0.01:                       # turning almost on the spot: apply the step as measured
            c, s = math.cos(last[2]), math.sin(last[2])
            lx, ly = c * dx + s * dy, -s * dx + c * dy   # step in the old odom base frame
            ch, sh = np.cos(parts[:, 2]), np.sin(parts[:, 2])
            parts[:, 0] += ch * lx - sh * ly
            parts[:, 1] += sh * lx + ch * ly
            parts[:, 2] += dth
            return
        d_rot1 = float(wrap(math.atan2(dy, dx) - last[2]))
        rev = 0.0
        if abs(d_rot1) > math.pi / 2:            # reversing
            rev = math.pi
            d_rot1 = float(wrap(d_rot1 - math.pi))
        d_rot2 = float(wrap(dth - d_rot1))
        s_r1 = self.A1 * abs(d_rot1) + self.A2 / max(d_trans, self.LAM_THRESH)
        s_r2 = self.A1 * abs(d_rot2) + self.A2 / max(d_trans, self.LAM_THRESH)
        s_tr = self.A3 * d_trans + self.A4 * (abs(d_rot1) + abs(d_rot2))
        r1 = d_rot1 + np.random.normal(0.0, s_r1, self.N)
        tr = d_trans + np.random.normal(self.TRANS_BIAS * s_tr, s_tr, self.N)
        r2 = d_rot2 + np.random.normal(0.0, s_r2, self.N)
        h = parts[:, 2] + r1 + rev
        parts[:, 0] += tr * np.cos(h)
        parts[:, 1] += tr * np.sin(h)
        parts[:, 2] += r1 + r2

    def mcl(self, ranges):
        cur, last = self.odom_pose, self.last_upd_odom
        moved = math.hypot(cur[0] - last[0], cur[1] - last[1])
        if moved > 0.01 or abs(wrap(cur[2] - last[2])) > 0.01:
            idx = np.random.choice(self.N, self.N, p=self.weights)
            parts = self.particles[idx]
            self.motion_model(parts)
            parts[:, 2] = wrap(parts[:, 2])
            self.travel += moved
            self.last_upd_odom = self.odom_pose.copy()
        else:
            # standing still or creeping: re-weight but don't resample, so repeated identical scans
            # can't collapse competing hypotheses (AMCL's update_min_d idea). The odometry reference is
            # NOT advanced, so small steps accumulate: discarding every sub-cm step (at ~60 Hz that is
            # anything under ~0.6 m/s) froze the estimate on straights after a reset (Phase 3 test).
            parts = self.particles.copy()
        obs = np.ascontiguousarray(ranges[self.beam_idx])
        w = np.zeros(self.N)
        self.rm.calc_range_repeat_angles_eval_sensor_model(self.to_laser(parts), self.beam_ang, obs, w)
        np.power(w, self.INV_SQUASH, w)
        r, c = self.world_to_cells(parts[:, :2])
        w = np.where(self.permissible[r, c], w, 0.01 * w)
        tot = w.sum()
        self.weights = w / tot if tot > 0 and np.isfinite(tot) else np.full(self.N, 1.0 / self.N)
        self.particles = parts
        # pose = weighted mean of one cluster (not of all hypotheses). Hysteresis: keep the cluster
        # around the previous pose while it holds >= 30% of the weight, so the estimate does not
        # flip between modes of a cloud stretched along a straight.
        def cluster(c):
            m = (np.hypot(parts[:, 0] - c[0], parts[:, 1] - c[1]) < 0.5) & (np.abs(wrap(parts[:, 2] - c[2])) < 0.5)
            return self.weights * m
        w = cluster(self.pose) if self.pose is not None and self.state == TRACKING else None
        if w is None or w.sum() < 0.3:
            w = cluster(parts[np.argmax(self.weights)])
        self.dominance = float(w.sum())
        w = w / w.sum()
        self.pose = np.array([np.sum(parts[:, 0] * w), np.sum(parts[:, 1] * w),
                              math.atan2(np.sum(np.sin(parts[:, 2]) * w), np.sum(np.cos(parts[:, 2]) * w))])

    def compute_health(self, pose, ranges):
        obs = ranges[self.health_idx]
        q = np.repeat(self.to_laser(pose[None, :]), len(obs), axis=0)
        q[:, 2] += self.scan_angles[self.health_idx]
        pred = np.zeros(len(obs), dtype=np.float32)
        self.rm.calc_range_many(q, pred)
        valid = obs < self.MAX_RANGE - 0.05
        if valid.sum() < 10:
            return 0.0
        return float(np.mean(np.abs(pred[valid] - obs[valid]) < self.HEALTH_TOL))

    def check_teleport(self, ranges, now, stamp):
        """Map-independent kidnap detector: most beams change at once while odometry barely moved."""
        # Only trust "odometry barely moved" when odometry is current: after a stall of the ROS side (0.4 s
        # seen at the compete hairpin) odometry lagged the scan while the car turned 11 deg, and the scan change
        # read as a reset. Such scans restart the history; a real reset then still trips the health check.
        ts = stamp.sec + stamp.nanosec * 1e-9
        to = self.odom_stamp.sec + self.odom_stamp.nanosec * 1e-9
        hist = self.scan_hist
        if abs(ts - to) > 0.06 or (hist and ts - hist[-1][2] > 0.15):
            hist.clear()
            if abs(ts - to) > 0.06:
                return
        hist.append((ranges, self.odom_pose.copy(), ts))
        if len(hist) > 4:
            hist.pop(0)
        if len(hist) < 2 or self.state != TRACKING:
            return
        frac = 0.0
        b = ranges[self.health_idx]
        for prev, prev_odom, _ in hist[:-1]:
            moved = math.hypot(self.odom_pose[0] - prev_odom[0], self.odom_pose[1] - prev_odom[1])
            turned = abs(float(wrap(self.odom_pose[2] - prev_odom[2])))
            if moved > 0.3 or turned > 0.2:
                continue
            a = prev[self.health_idx]
            v = (a < self.MAX_RANGE - 0.05) & (b < self.MAX_RANGE - 0.05)
            if v.sum() >= 20:
                frac = max(frac, float(np.mean(np.abs(a[v] - b[v]) > self.TELEPORT_DIFF)))
        self.max_scan_change = max(self.max_scan_change, frac)
        if frac > self.TELEPORT_FRAC:
            # The "barely moved" limits are absolute, so at 5-7 m/s one scan interval passes them while a fast
            # turn shifts many beams by > 0.3 m (16-35 false resets per 100 s at global_limit 0.5-0.6). A real
            # reset moves the car somewhere else, so the new scan no longer fits the map at the pose predicted
            # from odometry; a fast turn still does. Only the first case is a reset.
            h_pred = self.compute_health(self.predicted_pose(), ranges) if self.pose is not None else 0.0
            if h_pred >= self.TELEPORT_MAX_HEALTH:
                self.n_teleport_suppressed += 1
                if now - self.teleport_log_t > 5.0:
                    self.teleport_log_t = now
                    self.get_logger().info(
                        f'scan jump ({frac * 100:.0f}% of beams) ignored: scan still fits the map at the predicted '
                        f'pose (health {h_pred:.2f}); {self.n_teleport_suppressed} ignored so far')
                return
            self.scan_hist.clear()
            self.start_reloc(now, f'{frac * 100:.0f}% of beams jumped between two scans with no odometry '
                                  f'motion, health at predicted pose {h_pred:.2f} (checkpoint reset)', teleport=True)

    def predicted_pose(self):
        """Last filter pose moved by the odometry step since the last filter update (what mcl() will start from)."""
        cur, last = self.odom_pose, self.last_upd_odom
        if last is None:
            return self.pose
        c, s = math.cos(last[2]), math.sin(last[2])
        dx, dy = cur[0] - last[0], cur[1] - last[1]
        lx, ly = c * dx + s * dy, -s * dx + c * dy            # step in the old odom base frame
        x, y, th = self.pose
        return np.array([x + math.cos(th) * lx - math.sin(th) * ly,
                         y + math.sin(th) * lx + math.cos(th) * ly,
                         float(wrap(th + wrap(cur[2] - last[2])))])

    # ------------------------------------------------------- learned checkpoints
    def update_learning(self):
        """After a reset (or start-up) the car stood on a checkpoint. Once tracking is solid again,
        express the odometry pose it had at that moment in the map frame and remember it."""
        L = self.learn
        if L is None or not self.USE_CP:
            return
        travelled = self.travel - L['travel0']
        if travelled > 15.0:
            self.learn = None                  # never got a confident fix: don't learn anything
            return
        L['good'] = L['good'] + 1 if (self.state == TRACKING and self.health >= self.GOOD_THRESH) else 0
        if travelled < self.CP_LEARN_TRAVEL or L['good'] < 25:
            return
        cx, cy, cth = self.correction
        ox, oy, oth = L['odom']
        p = [cx + math.cos(cth) * ox - math.sin(cth) * oy, cy + math.sin(cth) * ox + math.cos(cth) * oy,
             float(wrap(cth + oth))]
        for cp in self.checkpoints:
            if math.hypot(cp[0] - p[0], cp[1] - p[1]) < 0.6 and abs(wrap(cp[2] - p[2])) < 0.4:
                n = cp[3]
                cp[0] = (cp[0] * n + p[0]) / (n + 1)
                cp[1] = (cp[1] * n + p[1]) / (n + 1)
                cp[2] = math.atan2(math.sin(cp[2]) * n + math.sin(p[2]), math.cos(cp[2]) * n + math.cos(p[2]))
                cp[3] = n + 1
                msg = f'checkpoint at ({cp[0]:.2f}, {cp[1]:.2f}) confirmed ({n + 1}x)'
                break
        else:
            self.checkpoints.append(p + [1])
            msg = f'new checkpoint learned at ({p[0]:.2f}, {p[1]:.2f}, {math.degrees(p[2]):.0f} deg)'
        self.learn = None
        try:
            os.makedirs(os.path.dirname(self.CP_FILE), exist_ok=True)
            with open(self.CP_FILE, 'w') as f:
                json.dump(self.checkpoints, f)
        except OSError as e:
            self.get_logger().warn(f'could not save checkpoints: {e}')
        self.get_logger().info(msg + f' -> {len(self.checkpoints)} checkpoints in {self.CP_FILE}')

    def try_checkpoints(self, ranges):
        """Seed at the best learned checkpoint (inside the raceline window) if it explains the scan."""
        if not self.USE_CP or not self.checkpoints or self.reloc_kind == 'lost' or self.reloc_attempt > 1:
            return False
        cps = np.array([c[:3] for c in self.checkpoints], dtype=float)
        order = list(range(len(cps)))
        if self.reloc_window is not None and self.cand_s is not None and self.reloc_kind == 'teleport':
            # a reset lands on the LAST checkpoint passed: try learned ones nearest-behind first
            # (checkpoints can be far apart, so look up to CP_BACK_FRAC of a lap back)
            d = np.array([self.ds(self.s_of(c), self.reloc_window[0]) for c in cps])
            order = [i for i in np.argsort(-d) if -self.CP_BACK_FRAC * self.track_len <= d[i] <= 1.0]
        obs = np.ascontiguousarray(ranges[self.reloc_idx])
        for i in order:
            c = cps[i]
            # learned checkpoints can be off by metres along a straight: search a region around each
            near = (np.hypot(self.cands[:, 0] - c[0], self.cands[:, 1] - c[1]) < self.CP_RADIUS) & \
                   (np.abs(wrap(self.cands[:, 2] - c[2])) < self.CP_ANGLE)
            if not near.any():
                continue
            sub = self.cands[near]
            w = np.zeros(len(sub))
            self.rm.calc_range_repeat_angles_eval_sensor_model(self.to_laser(sub), self.reloc_ang, obs, w)
            best = sub[int(np.argmax(w))].astype(float)
            h = self.compute_health(best, ranges)
            if h >= self.CP_MIN_HEALTH:
                self.seed([best], 0.10, 0.05)
                self.get_logger().warn(f'relocalized near learned checkpoint ({c[0]:.2f}, {c[1]:.2f}) at '
                                       f'({best[0]:.2f}, {best[1]:.2f}, {math.degrees(best[2]):.0f} deg), health {h:.2f}')
                return True
        return False

    # ------------------------------------------------------- relocalization
    def relocalize(self, ranges):
        t0 = time.perf_counter()
        if self.try_checkpoints(ranges):
            self.reloc_attempt += 1
            self.n_reloc += 1
            return
        obs = np.ascontiguousarray(ranges[self.reloc_idx])
        w = np.zeros(len(self.cands))
        self.rm.calc_range_repeat_angles_eval_sensor_model(self.to_laser(self.cands), self.reloc_ang, obs, w)
        logw = np.log(w + 1e-300)
        self.reloc_attempt += 1
        # Priors, most specific first; use the first whose best pose explains the scan.
        #  1. continuity along the raceline: a checkpoint reset sends the car back to the last
        #     checkpoint (a few m behind); at start-up the car sits near the start line. This is what
        #     separates a pose from its mirror image on a point-symmetric track.
        #  2. race direction: the car faces along the raceline after a reset / at the start.
        masks = []
        if self.cand_dir_ok is not None:
            win = self.reloc_window if self.reloc_attempt <= 2 else None
            if win is not None:
                d = self.ds(self.cand_s, win[0])
                masks.append((f'raceline window {win[1]:+.0f}..{win[2]:+.0f} m around s={win[0]:.1f}',
                              self.cand_dir_ok & (d >= win[1]) & (d <= win[2])))
            if self.reloc_attempt <= 4:
                masks.append(('race direction', self.cand_dir_ok))
        prior = ', no prior'
        # best pose anywhere along the race direction: a wrong earlier fix makes the raceline window
        # point at the wrong place (and every following reset repeats it), so if this pose explains
        # the scan clearly better than the window's best, drop the window. Needs an accurate map
        # (Phase 3): on a warped map look-alike places can win this comparison.
        glob, h_glob = None, -1.0
        if self.cand_dir_ok is not None and self.cand_dir_ok.any():
            glob = self.cands[int(np.argmax(np.where(self.cand_dir_ok, logw, -np.inf)))].astype(float)
            h_glob = self.compute_health(glob, ranges)
        for name, m in masks:
            if not m.any():
                continue
            masked = np.where(m, logw, -np.inf)
            best = int(np.argmax(masked))
            h = self.compute_health(self.cands[best].astype(float), ranges)
            if name.startswith('raceline') and h_glob >= h + self.GLOBAL_MARGIN:
                self.get_logger().warn(f'raceline window best fits worse (health {h:.2f}) than the best pose '
                                       f'along the race direction ({h_glob:.2f}) -> ignoring the window')
                continue
            if h >= self.LOST_THRESH:
                logw, prior = masked, f', prior: {name}'
                break
        order = np.argsort(-logw)[:3000]
        picked = []
        for i in order:
            c = self.cands[i]
            if all(math.hypot(c[0] - p[0], c[1] - p[1]) > 0.6 or abs(wrap(c[2] - p[2])) > 0.6 for p in picked):
                picked.append(c.astype(float))
                if len(picked) >= self.RELOC_K:
                    break
        if glob is not None and all(math.hypot(glob[0] - p[0], glob[1] - p[1]) > 0.6 for p in picked):
            picked.append(glob)                     # keep the global best alive as a hypothesis too
        if self.pre_loss_pose is not None:
            picked.append(self.pre_loss_pose)       # in case the "kidnap" was a false alarm
            self.pre_loss_pose = None               # only on the first attempt of an episode
        self.seed(picked, 0.15, 0.08)
        self.n_reloc += 1
        best = picked[0]
        self.get_logger().warn(
            f'relocalization #{self.n_reloc}: scored {len(self.cands)} poses in '
            f'{(time.perf_counter() - t0) * 1000:.0f} ms, best ({best[0]:.2f}, {best[1]:.2f}, '
            f'{math.degrees(best[2]):.0f} deg) health {self.compute_health(np.array(best), ranges):.2f}, '
            f'{len(picked)} hypotheses{prior}')

    def seed(self, poses, sxy, sth):
        poses = np.asarray(poses, dtype=float)
        k = np.arange(self.N) % len(poses)
        self.particles = poses[k].copy()
        self.particles[:, :2] += np.random.normal(0.0, sxy, (self.N, 2))
        self.particles[:, 2] = wrap(self.particles[:, 2] + np.random.normal(0.0, sth, self.N))
        self.weights = np.full(self.N, 1.0 / self.N)

    def update_state(self, now):
        if self.state == TRACKING:
            if self.health < self.KIDNAP_THRESH:
                self.start_reloc(now, f'health {self.health:.2f} dropped below {self.KIDNAP_THRESH}')
            elif self.health < self.LOST_THRESH:
                self.bad_since = self.bad_since or now
                if now - self.bad_since > self.LOST_TIME:
                    self.start_reloc(now, f'health under {self.LOST_THRESH} for {self.LOST_TIME} s')
            else:
                self.bad_since = None
        else:
            good = self.health >= self.GOOD_THRESH
            self.good_count = self.good_count + 1 if good else 0
            # confirm only when one hypothesis clearly dominates (or the car has driven far enough
            # with good agreement for the filter to have disambiguated look-alike places)
            if self.good_count >= 5 and (self.dominance >= self.CONFIRM_DOMINANCE or
                                         self.travel - self.reloc_travel >= self.CONFIRM_TRAVEL):
                self.state = TRACKING
                self.bad_since = None
                self.get_logger().info(f'tracking again (health {self.health:.2f}, dominance {self.dominance:.2f}, '
                                       f'{now - self.episode_t:.1f} s after the loss)')
            elif not good and now - self.reloc_t > self.RELOC_RETRY:
                self.reloc_t = now
                self.need_reloc = True

    def start_reloc(self, now, why, teleport=False):
        self.get_logger().warn(f'localization lost: {why} -> relocalizing')
        self.pre_loss_pose = None if teleport else self.pose.copy()
        self.reloc_kind = 'teleport' if teleport else 'lost'
        if teleport:
            self.learn = {'odom': self.odom_pose.copy(), 'travel0': self.travel, 'good': 0}
        self.reloc_attempt = 0
        self.reloc_window = None
        if self.cand_s is not None:
            s0 = self.s_of(self.pose)
            self.reloc_window = (s0, -self.RESET_BACK, 1.0) if teleport else (s0, -self.LOST_WIN, self.LOST_WIN)
        self.state = RELOCALIZING
        self.need_reloc = True
        self.reloc_t = self.episode_t = now
        self.reloc_travel = self.travel
        self.good_count = 0
        self.scale_win = self.scale_ref = None     # a window spanning a loss is not trustworthy

    def update_odom_scale(self):
        """Learn the wheel-odometry scale (true distance / raw odometry distance) during good tracking.
        Every 0.5 m of raw odometry chord, add it to the window together with the signed raceline progress of
        the map pose and its displacement projected on its heading (signed: a backward correction subtracts,
        an unsigned chord would add it). The window closes after exactly one lap of progress, so it starts and
        ends at the same track position and an along-track offset of the estimate cancels; it starts at the
        sharpest corner (scale_s0), where that offset is smallest (~3 cm; up to 0.5 m on the straights). The driven distance,
        not the raceline length, is used: the car's path was 0.8 % shorter than the raceline (Phase 3 test).
        Without a raceline: the same over 30 m of odometry."""
        if not self.ODOM_SCALE_ON or self.pose is None:
            return
        if self.state != TRACKING or self.health < self.GOOD_THRESH:
            self.scale_win = self.scale_ref = None
            return
        if self.scale_ref is None:
            if self.track_len and abs(self.ds(self.s_of(self.pose), self.scale_s0)) > 0.3:
                return                                   # start windows only at the anchor
            self.scale_ref = (self.pose.copy(), self.odom_pose.copy())
            self.scale_win = {'pose': 0.0, 'odom': 0.0, 'prog': 0.0}
            return
        p0, o0 = self.scale_ref
        d_odom = math.hypot(self.odom_pose[0] - o0[0], self.odom_pose[1] - o0[1])
        if d_odom < 0.5:
            return
        self.scale_ref = (self.pose.copy(), self.odom_pose.copy())
        w = self.scale_win
        w['odom'] += d_odom
        hd = p0[2] + 0.5 * wrap(self.pose[2] - p0[2])
        d_pose = (self.pose[0] - p0[0]) * math.cos(hd) + (self.pose[1] - p0[1]) * math.sin(hd)
        w['pose'] += d_pose
        if self.track_len:
            d_prog = self.ds(self.s_of(self.pose), self.s_of(p0))
            w['prog'] += d_prog
            if w['prog'] < self.track_len:
                return
            f = (w['prog'] - self.track_len) / d_prog if d_prog > 1e-3 else 0.0   # share of the last step past
            r = (w['pose'] - f * d_pose) / (w['odom'] - f * d_odom)            # the start position
        else:
            if w['odom'] < 30.0:
                return
            r = w['pose'] / w['odom']
        self.scale_win = {'pose': 0.0, 'odom': 0.0, 'prog': 0.0}
        if not (self.SCALE_MIN <= r <= self.SCALE_MAX):
            self.get_logger().warn(f'odometry scale sample {r:.4f} outside [{self.SCALE_MIN}, {self.SCALE_MAX}], ignored')
            return
        self.n_scale_upd += 1
        a = 1.0 if self.n_scale_upd == 1 else 0.3   # lap samples scatter about +-1 %
        old = self.odom_scale
        self.odom_scale = (1 - a) * self.odom_scale + a * r
        self.get_logger().info(f'odometry scale {old:.4f} -> {self.odom_scale:.4f} (lap sample {r:.4f}, '
                               f'update #{self.n_scale_upd})')

    # ------------------------------------------------------------- output
    def publish(self, ranges):
        x, y, th = self.pose
        ox, oy, oth = self.odom_pose
        cth = th - oth
        self.correction = (x - (math.cos(cth) * ox - math.sin(cth) * oy),
                           y - (math.sin(cth) * ox + math.cos(cth) * oy), cth)
        self.publish_map_odom(self.odom_stamp)
        ps = PoseStamped()
        ps.header.frame_id = 'map'
        ps.header.stamp = self.odom_stamp
        ps.pose.position.x, ps.pose.position.y = float(x), float(y)
        ps.pose.orientation.z, ps.pose.orientation.w = math.sin(th / 2), math.cos(th / 2)
        self.pose_pub.publish(ps)
        self.health_pub.publish(Float32(data=self.health))
        self.status_pub.publish(String(data=self.state))
        if self.state == RELOCALIZING and time.monotonic() - self.episode_t < self.RELOC_MAX_STOP:
            stop = AckermannDriveStamped()
            stop.header.stamp = self.get_clock().now().to_msg()
            self.stop_pub.publish(stop)

    def publish_map_odom(self, stamp):
        cx, cy, cth = self.correction
        t = TransformStamped()
        t.header.frame_id = 'map'
        t.header.stamp = stamp
        t.child_frame_id = 'odom'
        t.transform.translation.x, t.transform.translation.y = float(cx), float(cy)
        t.transform.rotation.z, t.transform.rotation.w = math.sin(cth / 2), math.cos(cth / 2)
        self.tfb.sendTransform(t)

    def report(self):
        if self.t_stats:
            ts = np.array(self.t_stats)
            self.t_stats = []
            self.get_logger().info(f'{self.state}: health {self.health:.2f}, update {np.median(ts):.1f} ms '
                                   f'median / {ts.max():.1f} ms max, {len(ts) / 5.0:.0f} Hz, '
                                   f'relocalizations {self.n_reloc}, max scan change {self.max_scan_change:.2f}, '
                                   f'odom scale {self.odom_scale:.4f}')
            self.max_scan_change = 0.0


def main():
    rclpy.init()
    node = SynPF()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    rclpy.shutdown()


if __name__ == '__main__':
    main()
