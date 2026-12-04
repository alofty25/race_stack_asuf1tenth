import time, math, subprocess, rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from ackermann_msgs.msg import AckermannDriveStamped
rclpy.init(); n = Node('wd_test'); sp = []; stops = []
n.create_subscription(Odometry, '/autodrive/roboracer_1/odom', lambda m: sp.append((time.monotonic(), m.pose.pose.position.x, m.pose.pose.position.y)), 50)
n.create_subscription(AckermannDriveStamped, '/safety_stop', lambda m: stops.append(time.monotonic()), 50)
def spin(s):
    e = time.monotonic() + s
    while time.monotonic() < e: rclpy.spin_once(n, timeout_sec=0.01)
def speed(a, b):
    w = [p for p in sp if a <= p[0] <= b]
    if len(w) < 2: return float('nan')
    d = sum(math.hypot(w[i+1][1]-w[i][1], w[i+1][2]-w[i][2]) for i in range(len(w)-1) if math.hypot(w[i+1][1]-w[i][1], w[i+1][2]-w[i][2]) < 0.5)
    return d / (w[-1][0] - w[0][0])
spin(5); t0 = time.monotonic()
print(f'speed before kill: {speed(t0-4, t0):.2f} m/s')
subprocess.run(['pkill', '-9', '-f', '__node:=[c]artographer_node'])
print('killed cartographer_node')
spin(15)
for a in range(0, 15, 1):
    print(f'  t+{a:2d}..{a+1:2d}s  GT speed {speed(t0+a, t0+a+1):.2f} m/s   safety_stop msgs {sum(1 for s in stops if t0+a <= s < t0+a+1)}')
