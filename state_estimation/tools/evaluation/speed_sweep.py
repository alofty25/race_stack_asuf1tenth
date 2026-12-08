#!/usr/bin/env python3
"""Runtime speed sweep for the AutoDRIVE simulator (sim-only, ground truth = debug tool).

Raises sector_tuner's global_limit (and Sector0.scaling) step by step during one race, and per step
records lap times, collisions, localization error vs ground truth, cross-track offset to the raceline
and to the centerline, SynPF status changes. Restores the original limit at the end (files untouched).

usage: speed_sweep.py theta_deg tx ty [--steps 0.2,0.3,0.4,0.5,0.6] [--step-time 100] [--max-col 3]
       [--map iros_2026_compete_gt] [--csv out.csv]
"""
import argparse, json, math, os, time, csv
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rcl_interfaces.srv import SetParameters, GetParameters
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Int32, String
from tf_transformations import euler_from_quaternion

ap = argparse.ArgumentParser()
ap.add_argument('theta'); ap.add_argument('tx'); ap.add_argument('ty')
ap.add_argument('--steps', default='0.2,0.3,0.4,0.5,0.6')
ap.add_argument('--step-time', type=float, default=100.0)
ap.add_argument('--max-col', type=int, default=3)
ap.add_argument('--map', default='iros_2026_compete_gt')
ap.add_argument('--csv', default=os.path.expanduser('~/ws/logs/speed_sweep_%s.csv' % time.strftime('%Y%m%d_%H%M%S')))
a = ap.parse_args()
th, TX, TY = math.radians(float(a.theta)), float(a.tx), float(a.ty)
c, s = math.cos(th), math.sin(th)
STEPS = [float(x) for x in a.steps.split(',')]

wp = json.load(open(os.path.expanduser(
    f'~/ws/src/race_stack/supervisor/stack_master/maps/{a.map}/global_waypoints.json')))
def arr(key, extra=()):
    return np.array([[p['x_m'], p['y_m'], p['psi_rad'], *[p[e] for e in extra]] for p in wp[key]['wpnts']])
RL = arr('global_traj_wpnts_iqp', ('vx_mps',))
CL = arr('centerline_waypoints')

def signed_offset(P, x, y):
    i = int(np.argmin((P[:, 0] - x) ** 2 + (P[:, 1] - y) ** 2))
    return -math.sin(P[i, 2]) * (x - P[i, 0]) + math.cos(P[i, 2]) * (y - P[i, 1]), i


class Sweep(Node):
    def __init__(self):
        super().__init__('speed_sweep')
        self.gt = None; self.v = 0.0; self.col = None; self.laps = None; self.status = None
        self.rows = []; self.events = []
        self.create_subscription(Odometry, '/autodrive/roboracer_1/odom', self.gt_cb, 10)
        self.create_subscription(PoseStamped, '/car_state/pose', self.est_cb, 10)
        self.create_subscription(Int32, '/autodrive/roboracer_1/collision_count', lambda m: setattr(self, 'col', m.data), 10)
        self.create_subscription(Int32, '/autodrive/roboracer_1/lap_count', self.lap_cb, 10)
        self.create_subscription(String, '/localization/status', self.status_cb, 10)
        self.set_cli = self.create_client(SetParameters, '/sector_tuner/set_parameters')
        self.get_cli = self.create_client(GetParameters, '/sector_tuner/get_parameters')

    def gt_cb(self, m):
        p = m.pose.pose.position; q = m.pose.pose.orientation
        yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])[2]
        g = (TX + c * p.x - s * p.y, TY + s * p.x + c * p.y, yaw + th)
        if self.gt is not None and math.hypot(g[0] - self.gt[0], g[1] - self.gt[1]) > 0.5:
            self.events.append(('reset', time.monotonic(), None))   # simulator moved the car (checkpoint reset)
        self.gt = g
        self.v = m.twist.twist.linear.x

    def lap_cb(self, m):
        if self.laps is not None and m.data != self.laps:
            self.events.append(('lap', time.monotonic(), m.data))
        self.laps = m.data

    def status_cb(self, m):
        if self.status is not None and m.data != self.status:
            self.events.append(('status', time.monotonic(), m.data))
        self.status = m.data

    def est_cb(self, m):
        if self.gt is None: return
        q = m.pose.orientation
        yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])[2]
        gx, gy, gyaw = self.gt
        dx, dy = m.pose.position.x - gx, m.pose.position.y - gy
        along = math.cos(gyaw) * dx + math.sin(gyaw) * dy
        cross = -math.sin(gyaw) * dx + math.cos(gyaw) * dy
        ey = math.degrees(math.atan2(math.sin(yaw - gyaw), math.cos(yaw - gyaw)))
        d_rl, i_rl = signed_offset(RL, gx, gy)
        d_cl, _ = signed_offset(CL, gx, gy)
        self.rows.append((time.monotonic(), math.hypot(dx, dy), along, cross, ey, self.v, d_rl, d_cl, self.col))

    def call(self, cli, req):
        if not cli.wait_for_service(timeout_sec=5.0):
            raise RuntimeError(f'{cli.srv_name} not available')
        f = cli.call_async(req)
        rclpy.spin_until_future_complete(self, f, timeout_sec=5.0)
        return f.result()

    def get_limit(self):
        r = self.call(self.get_cli, GetParameters.Request(names=['global_limit', 'Sector0.scaling']))
        return [v.double_value for v in r.values]

    def set_limit(self, lim):
        # raise global_limit first: sector scaling is clipped to it
        for name in ('global_limit', 'Sector0.scaling'):
            r = self.call(self.set_cli, SetParameters.Request(parameters=[Parameter(name, value=float(lim)).to_parameter_msg()]))
            if not r.results[0].successful:
                raise RuntimeError(f'setting {name}={lim} failed: {r.results[0].reason}')


def q(xs, p):
    xs = sorted(xs); return xs[min(len(xs) - 1, int(len(xs) * p))] if xs else float('nan')


rclpy.init(); n = Sweep()
orig = n.get_limit()
print(f'sector_tuner global_limit / Sector0.scaling at start: {orig}', flush=True)
summary = []
try:
    for lim in STEPS:
        n.set_limit(lim)
        t0 = time.monotonic(); col0 = n.col; n.rows.clear(); ev0 = len(n.events)
        print(f'--- step global_limit={lim:.2f} (collisions so far {col0})', flush=True)
        stop = False
        while time.monotonic() - t0 < a.step_time:
            rclpy.spin_once(n, timeout_sec=0.02)
            if n.col is not None and col0 is not None and n.col - col0 > a.max_col:
                stop = True; break
        dt = time.monotonic() - t0
        ev = n.events[ev0:]
        laps = [e[1] for e in ev if e[0] == 'lap']
        lap_times = [b - a_ for a_, b in zip(laps, laps[1:])]  # only laps fully inside the step
        st = [e[2] for e in ev if e[0] == 'status']
        resets = [e[1] for e in ev if e[0] == 'reset']
        lost_t = [e[1] for e in ev if e[0] == 'status' and e[2] != 'TRACKING']
        caught = sum(1 for r in resets if any(0 <= l - r < 1.0 for l in lost_t))
        R = n.rows
        pos = [r[1] for r in R]; along = [abs(r[2]) for r in R]; cross = [abs(r[3]) for r in R]
        yaw = [abs(r[4]) for r in R]; v = [r[5] for r in R]
        drl = [abs(r[6]) for r in R]; dcl = [r[7] for r in R]
        dcol = (n.col - col0) if (n.col is not None and col0 is not None) else -1
        row = dict(limit=lim, dur_s=round(dt, 1), collisions=dcol,
                   laps_full=len(lap_times), lap_mean_s=round(float(np.mean(lap_times)), 2) if lap_times else '',
                   lap_best_s=round(min(lap_times), 2) if lap_times else '',
                   v_mean=round(float(np.mean(v)), 2) if v else '', v_max=round(max(v), 2) if v else '',
                   loc_med_cm=round(100 * q(pos, .5), 1), loc_p90_cm=round(100 * q(pos, .9), 1),
                   loc_max_cm=round(100 * max(pos), 1) if pos else '',
                   along_p90_cm=round(100 * q(along, .9), 1), cross_p90_cm=round(100 * q(cross, .9), 1),
                   yaw_p90_deg=round(q(yaw, .9), 2),
                   raceline_med_cm=round(100 * q(drl, .5), 1), raceline_p90_cm=round(100 * q(drl, .9), 1),
                   raceline_max_cm=round(100 * max(drl), 1) if drl else '',
                   centre_mean_cm=round(100 * float(np.mean(dcl)), 1) if dcl else '',
                   centre_absmean_cm=round(100 * float(np.mean(np.abs(dcl))), 1) if dcl else '',
                   loc_status_changes=len(st), left_tracking=sum(1 for x in st if x != 'TRACKING'),
                   sim_resets=len(resets), resets_caught_1s=caught)
        summary.append(row)
        print('    ' + '  '.join(f'{k}={v}' for k, v in row.items()), flush=True)
        if stop:
            print(f'    stopping sweep: more than {a.max_col} collisions in this step', flush=True)
            break
finally:
    try:
        n.set_limit(orig[0]) if orig[1] == orig[0] else (n.set_limit(orig[0]),
            n.call(n.set_cli, SetParameters.Request(parameters=[Parameter('Sector0.scaling', value=orig[1]).to_parameter_msg()])))
        print(f'restored global_limit={orig[0]} Sector0.scaling={orig[1]}', flush=True)
    except Exception as e:
        print(f'WARNING: could not restore the speed limit: {e}', flush=True)
    if summary:
        with open(a.csv, 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(summary[0].keys())); w.writeheader(); w.writerows(summary)
        print(f'csv: {a.csv}', flush=True)
