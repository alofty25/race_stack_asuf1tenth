#!/usr/bin/env python3
"""Helper for slam_toolbox_offline.sh: turns the bag's /odom into the odom->base_link TF, publishes base_link->laser
(the bag's /tf_static is not replayed reliably: its QoS has to be transient-local), configures + activates the
slam_toolbox lifecycle node (2.8 waits for that; its launch files do it), then prints "ready". Every /map update is
written to OUT/map.pgm + map.yaml (unknown = 128, like cartographer_pbstream_to_ros_map), so the same
carto_to_racemap.py / map_error.py tools apply.

    slam_toolbox_helper.py OUT_DIR [--lidar-x 0.2733]
"""
import argparse, os, sys
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import Odometry, OccupancyGrid
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster
from lifecycle_msgs.srv import ChangeState
from lifecycle_msgs.msg import Transition

ap = argparse.ArgumentParser(); ap.add_argument('out'); ap.add_argument('--lidar-x', type=float, default=0.2733)
a, _ = ap.parse_known_args()


class Helper(Node):
    def __init__(self):
        super().__init__('slam_toolbox_helper', parameter_overrides=[])
        self.tfb = TransformBroadcaster(self); self.stb = StaticTransformBroadcaster(self)
        self.map = None; self.laser_frame = None; self.n_odom = 0
        self.create_subscription(Odometry, '/odom', self.odom, 100)
        self.create_subscription(LaserScan, '/scan', self.scan, 10)
        self.create_subscription(OccupancyGrid, '/map', self.on_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                            reliability=ReliabilityPolicy.RELIABLE))

    def odom(self, m):
        t = TransformStamped(); t.header = m.header; t.header.frame_id = 'odom'; t.child_frame_id = 'base_link'
        p = m.pose.pose; t.transform.translation.x, t.transform.translation.y = p.position.x, p.position.y
        t.transform.rotation = p.orientation; self.tfb.sendTransform(t); self.n_odom += 1

    def scan(self, m):
        if self.laser_frame is None:
            self.laser_frame = m.header.frame_id
            t = TransformStamped(); t.header.stamp = m.header.stamp; t.header.frame_id = 'base_link'
            t.child_frame_id = m.header.frame_id; t.transform.translation.x = a.lidar_x; t.transform.rotation.w = 1.0
            self.stb.sendTransform(t)
            self.get_logger().info(f'base_link -> {m.header.frame_id} at x={a.lidar_x}')

    def on_map(self, m):
        self.map = m; self.save()

    def save(self):
        if self.map is None:
            print('no /map received', file=sys.stderr); return
        m = self.map; d = np.array(m.data, dtype=np.int16).reshape(m.info.height, m.info.width)
        img = np.where(d < 0, 128, np.round(255 * (1 - d / 100.0))).astype(np.uint8)[::-1]
        os.makedirs(a.out, exist_ok=True)
        with open(os.path.join(a.out, 'map.pgm'), 'wb') as f:
            f.write(b'P5\n%d %d\n255\n' % (img.shape[1], img.shape[0])); f.write(img.tobytes())
        o = m.info.origin.position
        with open(os.path.join(a.out, 'map.yaml'), 'w') as f:
            f.write(f'image: map.pgm\nresolution: {m.info.resolution}\norigin: [{o.x}, {o.y}, 0.0]\n'
                    f'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
        self.get_logger().info(f'wrote {a.out}/map.yaml ({m.info.width}x{m.info.height}, {self.n_odom} odom msgs)',
                               throttle_duration_sec=20.0)


rclpy.init(args=sys.argv); n = Helper()
cli = n.create_client(ChangeState, '/slam_toolbox/change_state')
if not cli.wait_for_service(timeout_sec=30.0):
    sys.exit('slam_toolbox lifecycle service not found')
for tid in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
    f = cli.call_async(ChangeState.Request(transition=Transition(id=tid)))
    rclpy.spin_until_future_complete(n, f, timeout_sec=30.0)
    if not (f.done() and f.result().success):
        sys.exit(f'slam_toolbox transition {tid} failed')
n.get_logger().info('ready')
try:
    rclpy.spin(n)
except (KeyboardInterrupt, Exception):
    pass
