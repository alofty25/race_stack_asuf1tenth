#!/usr/bin/env python3
# Copyright 2026 ASUF1tenth / ForzaETH
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Int32
from f110_msgs.msg import WpntArray
from tf_transformations import euler_from_quaternion, quaternion_from_euler


class GroundTruthPoseSeeder(Node):
    """
    Auto-seeds Cartographer's pure-localization pose via /initialpose (picked
    up by cartographer_initial_pose_bridge), using the AutoDRIVE bridge's
    ground-truth pose (/autodrive/roboracer_1/odom).

    Ground truth is expressed in the simulator's own world frame, which is
    NOT the same coordinate system as Cartographer's map frame -- they only
    happen to line up if the car spawns at exactly the same pose the track
    was originally mapped from. When they don't (confirmed live: ~6.5m
    static offset on the iros_2026_compete map, even with the car parked),
    Cartographer silently localizes from a wrong cold-start guess and never
    recovers, since its own global relocalization search is deliberately
    throttled (POSE_GRAPH.global_sampling_ratio = 0.05) for performance.

    Fix: compute a one-time world->map SE(2) calibration by comparing the
    FIRST ground-truth pose received (assumed to be the car sitting at/near
    the start line, before the controller has had a chance to drive it
    anywhere) against the global raceline's own s=0 waypoint (x_m, y_m,
    psi_rad) -- the offline-optimized raceline's start point IS the map
    frame's definition of "the start line", independent of anything
    Cartographer itself currently believes. That avoids the circularity of
    calibrating against Cartographer's own (possibly wrong) live pose.

    The same fixed calibration is then reapplied every time
    /autodrive/roboracer_1/collision_count increments, since the simulator
    teleports the car to the last checkpoint on every collision without
    telling Cartographer -- the same blind spot as the cold start, just
    repeating throughout the race.
    """

    def __init__(self):
        super().__init__('ground_truth_pose_seeder')

        self.map_ref = None  # (x_m, y_m, psi_rad) of the s=0 waypoint, map frame
        self.latest_gt_pose = None  # (x, y, yaw) world frame, from ground truth odom
        self.calibrated = False
        self.theta_offset = 0.0
        self.tx = 0.0
        self.ty = 0.0
        self.last_collision_count = None

        self.initialpose_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)

        self.create_subscription(WpntArray, '/global_waypoints', self._waypoints_cb, 10)
        self.create_subscription(Odometry, '/autodrive/roboracer_1/odom', self._ground_truth_cb, 10)
        self.create_subscription(Int32, '/autodrive/roboracer_1/collision_count', self._collision_count_cb, 10)

        self.get_logger().info('Ground Truth Pose Seeder active -- waiting for global waypoints + ground truth odom to calibrate world->map.')

    def _waypoints_cb(self, msg: WpntArray):
        if self.map_ref is not None or not msg.wpnts:
            return
        w0 = min(msg.wpnts, key=lambda w: abs(w.s_m))
        self.map_ref = (w0.x_m, w0.y_m, w0.psi_rad)
        self._try_calibrate()

    def _ground_truth_cb(self, msg: Odometry):
        q = msg.pose.pose.orientation
        _, _, yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])
        self.latest_gt_pose = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw)
        self._try_calibrate()

    def _try_calibrate(self):
        if self.calibrated or self.map_ref is None or self.latest_gt_pose is None:
            return

        map_x, map_y, map_yaw = self.map_ref
        world_x, world_y, world_yaw = self.latest_gt_pose

        self.theta_offset = map_yaw - world_yaw
        cos_t, sin_t = math.cos(self.theta_offset), math.sin(self.theta_offset)
        self.tx = map_x - (cos_t * world_x - sin_t * world_y)
        self.ty = map_y - (sin_t * world_x + cos_t * world_y)
        self.calibrated = True

        self.get_logger().info(
            f'Calibrated world->map: theta_offset={math.degrees(self.theta_offset):.2f} deg, '
            f'tx={self.tx:.3f}, ty={self.ty:.3f} (from world pose ({world_x:.3f}, {world_y:.3f}) '
            f'-> map start waypoint ({map_x:.3f}, {map_y:.3f}))'
        )
        self._publish_seed(*self.latest_gt_pose)

    def _collision_count_cb(self, msg: Int32):
        if self.last_collision_count is None:
            self.last_collision_count = msg.data
            return
        if msg.data <= self.last_collision_count:
            self.last_collision_count = msg.data
            return
        self.last_collision_count = msg.data

        if not self.calibrated or self.latest_gt_pose is None:
            self.get_logger().warn('Collision detected but not calibrated yet -- cannot re-seed.')
            return

        self.get_logger().info(f'Collision #{msg.data} detected -- re-seeding Cartographer from ground truth.')
        self._publish_seed(*self.latest_gt_pose)

    def _publish_seed(self, world_x, world_y, world_yaw):
        cos_t, sin_t = math.cos(self.theta_offset), math.sin(self.theta_offset)
        map_x = self.tx + cos_t * world_x - sin_t * world_y
        map_y = self.ty + sin_t * world_x + cos_t * world_y
        map_yaw = world_yaw + self.theta_offset

        msg = PoseWithCovarianceStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.pose.pose.position.x = map_x
        msg.pose.pose.position.y = map_y
        msg.pose.pose.position.z = 0.0
        qx, qy, qz, qw = quaternion_from_euler(0.0, 0.0, map_yaw)
        msg.pose.pose.orientation.x = qx
        msg.pose.pose.orientation.y = qy
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        # Small, non-zero covariance: cartographer_initial_pose_bridge just
        # forwards this as the StartTrajectory seed pose, and the local
        # scan matcher takes it from there -- doesn't need to be tight.
        msg.pose.covariance[0] = 0.05   # x
        msg.pose.covariance[7] = 0.05   # y
        msg.pose.covariance[35] = 0.02  # yaw

        self.initialpose_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = GroundTruthPoseSeeder()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
