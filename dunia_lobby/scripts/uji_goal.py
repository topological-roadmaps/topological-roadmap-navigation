#!/usr/bin/env python3
"""Uji asap: kirim satu tujuan ke Nav2 dan laporkan hasil.  uji_goal.py X Y [YAW] [batas_detik]
Keluaran satu baris: status, waktu sim, panjang tempuh (odom), galat posisi akhir (TF map->base_footprint)."""
import math
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener

X, Y = float(sys.argv[1]), float(sys.argv[2])
YAW = float(sys.argv[3]) if len(sys.argv) > 3 else 0.0
BATAS = float(sys.argv[4]) if len(sys.argv) > 4 else 240.0

rclpy.init()
n = Node('uji_goal', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
buf = Buffer()
TransformListener(buf, n)
odom = []
n.create_subscription(Odometry, '/odom', lambda m: odom.append((m.pose.pose.position.x, m.pose.pose.position.y)), 20)
ac = ActionClient(n, NavigateToPose, 'navigate_to_pose')
t0 = time.time()
while not ac.wait_for_server(timeout_sec=1.0):
    if time.time() - t0 > 120:
        print('GAGAL: server navigate_to_pose tidak muncul'); sys.exit(2)
while time.time() - t0 < 120:                           # tunggu AMCL memberi map->odom
    rclpy.spin_once(n, timeout_sec=0.2)
    if buf.can_transform('map', 'base_footprint', rclpy.time.Time()):
        break
time.sleep(5.0)                                          # biar AMCL konvergen dan costmap terisi
g = NavigateToPose.Goal()
g.pose = PoseStamped()
g.pose.header.frame_id = 'map'
g.pose.pose.position.x, g.pose.pose.position.y = X, Y
g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(YAW / 2), math.cos(YAW / 2)
odom.clear()
ts = n.get_clock().now()
fut = ac.send_goal_async(g)
rclpy.spin_until_future_complete(n, fut, timeout_sec=15)
gh = fut.result()
if gh is None or not gh.accepted:
    print('GAGAL: tujuan ditolak'); sys.exit(3)
res = gh.get_result_async()
tw = time.time()
while not res.done() and time.time() - tw < BATAS:
    rclpy.spin_once(n, timeout_sec=0.5)
if not res.done():
    gh.cancel_goal_async(); st = 'TIMEOUT'
else:
    st = {GoalStatus.STATUS_SUCCEEDED: 'BERHASIL', GoalStatus.STATUS_ABORTED: 'ABORTED', GoalStatus.STATUS_CANCELED: 'DIBATALKAN'}.get(res.result().status, str(res.result().status))
dur = (n.get_clock().now() - ts).nanoseconds * 1e-9
dist = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(odom, odom[1:]))
try:
    tf = buf.lookup_transform('map', 'base_footprint', rclpy.time.Time())
    err = math.hypot(tf.transform.translation.x - X, tf.transform.translation.y - Y)
except Exception:
    err = float('nan')
print(f'{st} | waktu sim {dur:.1f} s | tempuh {dist:.2f} m | galat akhir {err:.2f} m')
