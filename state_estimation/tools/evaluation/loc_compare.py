#!/usr/bin/env python3
"""Compare SynPF against a reference localizer, without ground truth (real car / shadow mode / bag replay).

Reference = TF map->base_link (Cartographer in shadow mode). SynPF = /pf/pose. Every /pf/pose is paired with
the reference interpolated at the same stamp. Also logs SynPF health and status, speed, and CPU load.
Writes a CSV and prints a summary on Ctrl+C.

usage (sourced workspace):
  live shadow mode:  python3 loc_compare.py [OUT.csv]
  bag replay:        python3 loc_compare.py OUT.csv --ros-args -r /tf:=/bag/tf -p use_sim_time:=true
                     (play the bag with --clock --remap /tf:=/bag/tf, so the bag's Cartographer TF is the reference)
params: health_topic (default /synpf/health; use /localization/health when SynPF is not in shadow mode),
        status_topic (/synpf/status), odom_topic (/early_fusion/odom), cpu_procs ('synpf_node,cartographer_node')
Persistent node on purpose: don't poll with ros2 CLI processes while driving (DDS discovery stalls).
"""
import csv, math, sys, time
import numpy as np
import psutil
import rclpy
import rclpy.executors
import rclpy.utilities
from rclpy.node import Node
from rclpy.time import Time
from rclpy.duration import Duration
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32, String
from tf2_ros import Buffer, TransformListener


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class LocCompare(Node):
    def __init__(self, out):
        super().__init__('loc_compare')
        P = self.declare_parameter
        self.health_topic = P('health_topic', '/synpf/health').value
        self.status_topic = P('status_topic', '/synpf/status').value
        odom_topic = P('odom_topic', '/early_fusion/odom').value
        self.procs = [p for p in str(P('cpu_procs', 'synpf_node,cartographer_node').value).split(',') if p]
        self.tf = Buffer(cache_time=Duration(seconds=30.0))
        TransformListener(self.tf, self)
        self.health, self.status, self.speed = float('nan'), '', float('nan')
        self.status_changes, self.not_tracking = 0, 0
        self.cpu = {}
        self.rows = []
        self.f = open(out, 'w', newline='')
        self.w = csv.writer(self.f)
        self.w.writerow(['t', 'ref_x', 'ref_y', 'ref_yaw', 'pf_x', 'pf_y', 'pf_yaw', 'd_pos', 'd_along', 'd_cross',
                         'd_yaw_deg', 'health', 'status', 'speed', 'cpu_total'] + [f'cpu_{p}' for p in self.procs])
        self.create_subscription(PoseStamped, '/pf/pose', self.pf_cb, 20)
        self.create_subscription(Float32, self.health_topic, lambda m: setattr(self, 'health', m.data), 10)
        self.create_subscription(String, self.status_topic, self.status_cb, 10)
        self.create_subscription(Odometry, odom_topic, self.odom_cb, 10)
        self.create_timer(1.0, self.cpu_tick)       # wall-clock CPU sampling (also fine under sim time)
        self._p = {}
        psutil.cpu_percent(None)
        self.get_logger().info(f'loc_compare: /pf/pose vs TF map->base_link, health {self.health_topic} -> {out}')

    def status_cb(self, m):
        if m.data != self.status:
            self.status_changes += 1
            if self.status and m.data != 'TRACKING':
                self.not_tracking += 1
        self.status = m.data

    def odom_cb(self, m):
        self.speed = math.hypot(m.twist.twist.linear.x, m.twist.twist.linear.y)

    def cpu_tick(self):
        self.cpu['total'] = psutil.cpu_percent(None)
        for name in self.procs:
            if name not in self._p or not self._p[name].is_running():
                self._p.pop(name, None)
                for pr in psutil.process_iter(['cmdline']):
                    if any(name in c for c in (pr.info['cmdline'] or [])) and 'loc_compare' not in ' '.join(pr.info['cmdline']):
                        self._p[name] = pr; pr.cpu_percent(None); break
            try:
                self.cpu[name] = self._p[name].cpu_percent(None) if name in self._p else float('nan')
            except psutil.Error:
                self.cpu[name] = float('nan'); self._p.pop(name, None)

    def pf_cb(self, m):
        try:
            tr = self.tf.lookup_transform('map', 'base_link', Time.from_msg(m.header.stamp))
        except Exception:
            return                                   # reference not available at that stamp (yet)
        rx, ry = tr.transform.translation.x, tr.transform.translation.y
        ryaw = yaw_of(tr.transform.rotation)
        px, py, pyaw = m.pose.position.x, m.pose.position.y, yaw_of(m.pose.orientation)
        dx, dy = px - rx, py - ry
        along = math.cos(ryaw) * dx + math.sin(ryaw) * dy
        cross = -math.sin(ryaw) * dx + math.cos(ryaw) * dy
        dyaw = math.degrees(wrap(pyaw - ryaw))
        t = Time.from_msg(m.header.stamp).nanoseconds * 1e-9
        row = [t, rx, ry, ryaw, px, py, pyaw, math.hypot(dx, dy), along, cross, dyaw, self.health, self.status,
               self.speed, self.cpu.get('total', float('nan'))] + [self.cpu.get(p, float('nan')) for p in self.procs]
        self.w.writerow([f'{v:.4f}' if isinstance(v, float) else v for v in row])
        self.rows.append((math.hypot(dx, dy), abs(along), abs(cross), abs(dyaw), self.health))
        if len(self.rows) % 400 == 0:
            self.f.flush(); self.report(short=True)

    def report(self, short=False):
        if not self.rows:
            print('loc_compare: no paired samples (is /pf/pose published and TF map->base_link available?)'); return
        a = np.array(self.rows, dtype=float)
        q = lambda c, p: np.nanpercentile(a[:, c], p)
        msg = (f'n={len(a)}  pos diff med {q(0,50)*100:.1f} / p90 {q(0,90)*100:.1f} / max {np.nanmax(a[:,0])*100:.1f} cm'
               f'  along med {q(1,50)*100:.1f} cm  cross med {q(2,50)*100:.1f} cm  yaw med {q(3,50):.2f} deg'
               f'  health med {q(4,50):.2f} p10 {q(4,10):.2f}  status changes {self.status_changes}'
               f' (left tracking {self.not_tracking}x)')
        if not short:
            cpu = '  '.join(f'{k} {v:.0f}%' for k, v in self.cpu.items())
            msg += f'\n  CPU (last sample): {cpu}'
        print(msg, flush=True)


def main():
    rclpy.init(args=sys.argv)
    args = [a for a in rclpy.utilities.remove_ros_args(sys.argv)[1:]]
    out = args[0] if args else time.strftime('loc_compare_%Y%m%d_%H%M%S.csv')
    n = LocCompare(out)
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        n.f.close(); print(); n.report()


if __name__ == '__main__':
    main()
