#!/usr/bin/env python3
"""Debug (ground truth): record GT pose, adapter /odom pose+speed, raw wheel encoder angles, steering feedback.
usage: odom_profile_rec.py SECONDS OUT.npz"""
import sys, time, numpy as np, rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32
from tf_transformations import euler_from_quaternion
DUR, OUT = float(sys.argv[1]), sys.argv[2]
rclpy.init(); n = Node('odom_profile_rec'); G, A, EL, ER = [], [], [], []
st = lambda h: h.stamp.sec + h.stamp.nanosec * 1e-9
yaw = lambda q: euler_from_quaternion([q.x, q.y, q.z, q.w])[2]
n.create_subscription(Odometry, '/autodrive/roboracer_1/odom', lambda m: G.append((time.monotonic(), st(m.header), m.pose.pose.position.x, m.pose.pose.position.y, yaw(m.pose.pose.orientation), m.twist.twist.linear.x)), 100)
n.create_subscription(Odometry, '/odom', lambda m: A.append((time.monotonic(), st(m.header), m.pose.pose.position.x, m.pose.pose.position.y, yaw(m.pose.pose.orientation), m.twist.twist.linear.x)), 100)
n.create_subscription(JointState, '/autodrive/roboracer_1/left_encoder', lambda m: EL.append((time.monotonic(), st(m.header), m.position[0] if m.position else np.nan)), 100)
n.create_subscription(JointState, '/autodrive/roboracer_1/right_encoder', lambda m: ER.append((time.monotonic(), st(m.header), m.position[0] if m.position else np.nan)), 100)
t0 = time.monotonic()
while time.monotonic() - t0 < DUR: rclpy.spin_once(n, timeout_sec=0.005)
np.savez(OUT, G=np.array(G), A=np.array(A), EL=np.array(EL), ER=np.array(ER)); print('saved', len(G), len(A), len(EL), len(ER))
