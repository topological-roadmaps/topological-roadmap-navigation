#!/usr/bin/env python3
"""
Penggerak orang berjalan di Gazebo.

Tiap 20 ms: `Pejalan` (orang.py) menghitung pose tiap orang dari lintasan alaminya, bereaksi pada robot (melambat,
berhenti, menyingkir), lalu pose itu ditulis ke dua model lewat /gazebo/set_entity_state:
  badan_X  tampilan manusia (kinematik tanpa kolisi)   proxy_X  tubuh yang terbaca lidar (static, tak terlihat)
Posisi robot diambil dari data kebenaran Gazebo. Pose juga diterbitkan sebagai /orang_markers untuk RViz.
"""
import math

import rclpy
from gazebo_msgs.msg import EntityState
from gazebo_msgs.srv import GetEntityState, SetEntityState
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray

from .orang import ORANG, Pejalan, _Ruang, muat_peta, rute_alami


class OrangNode(Node):
    def __init__(self):
        super().__init__('orang_node')
        self.declare_parameter('jumlah', 2)
        self.declare_parameter('rate_hz', 50.0)
        self.declare_parameter('robot', 'guide_robot')
        self.declare_parameter('bereaksi', True)          # False = lintasan murni tanpa menghindari robot
        n = int(self.get_parameter('jumlah').value)
        ruang = _Ruang(muat_peta())
        self.orang = []
        for o in ORANG[:max(0, n)]:
            pts, T = rute_alami(o['poi'], seed=o['seed'], v=o['v'], dwell=o['dwell'], n_rute=o['n_rute'], ruang=ruang)
            self.orang.append((o['nama'], Pejalan(pts, T, ruang)))
        self.robot_nama = self.get_parameter('robot').value
        self.bereaksi = bool(self.get_parameter('bereaksi').value)
        self.robot_xy = None
        self.t_lalu = None
        self.set_cli = self.create_client(SetEntityState, '/gazebo/set_entity_state')
        self.get_cli = self.create_client(GetEntityState, '/gazebo/get_entity_state')
        self.menunggu_robot = False
        self.siap = False
        self.pub = self.create_publisher(MarkerArray, '/orang_markers', 5)
        self.create_timer(1.0 / float(self.get_parameter('rate_hz').value), self.tick)
        self.get_logger().info(f'{len(self.orang)} orang berjalan (lintasan alami, bereaksi pada robot={self.bereaksi})')

    def tick(self):
        if not self.siap:
            if not (self.set_cli.service_is_ready() and self.get_cli.service_is_ready()):
                return
            self.siap = True
            self.get_logger().info('layanan state Gazebo siap: orang mulai berjalan')
        now = self.get_clock().now().nanoseconds * 1e-9
        dt = 0.0 if self.t_lalu is None else min(0.1, max(0.0, now - self.t_lalu))   # waktu simulasi; berhenti saat pause
        self.t_lalu = now
        if self.bereaksi and not self.menunggu_robot:
            self.menunggu_robot = True
            self.get_cli.call_async(GetEntityState.Request(name=self.robot_nama)).add_done_callback(self._robot)
        arr = MarkerArray()
        for i, (nama, pj) in enumerate(self.orang):
            x, y, yaw, _ = pj.langkah(dt, self.robot_xy)
            for prefix in ('badan_', 'proxy_'):
                req = SetEntityState.Request()
                req.state = EntityState()
                req.state.name = f'{prefix}{nama}'
                req.state.pose.position.x, req.state.pose.position.y = x, y
                req.state.pose.orientation.z, req.state.pose.orientation.w = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
                req.state.reference_frame = 'world'
                self.set_cli.call_async(req)
            arr.markers += self._marker(i, nama, x, y, yaw)
        self.pub.publish(arr)

    def _robot(self, fut):
        self.menunggu_robot = False
        r = fut.result()
        if r is not None and r.success:
            self.robot_xy = (r.state.pose.position.x, r.state.pose.position.y,
                             r.state.twist.linear.x, r.state.twist.linear.y)

    def _marker(self, i, nama, x, y, yaw):
        out = []
        for k, (tipe, z, tinggi, d, rgb) in enumerate((
                (Marker.CYLINDER, 0.55, 1.1, 0.38, (0.1, 0.45, 0.2)),        # badan
                (Marker.SPHERE, 1.25, 0.22, 0.22, (0.9, 0.7, 0.55)))):       # kepala
            m = Marker()
            m.header.frame_id = 'map'
            m.header.stamp = self.get_clock().now().to_msg()
            m.ns, m.id, m.type, m.action = nama, i * 10 + k, tipe, Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, z
            m.pose.orientation.z, m.pose.orientation.w = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
            m.scale.x, m.scale.y, m.scale.z = d, d, tinggi
            m.color.r, m.color.g, m.color.b, m.color.a = (*rgb, 1.0)
            out.append(m)
        return out


def main(args=None):
    rclpy.init(args=args)
    node = OrangNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
