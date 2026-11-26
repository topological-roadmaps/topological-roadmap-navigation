#!/usr/bin/env python3
"""Penggerak orang di dunia lobby. Dua mode:

1. `bereaksi:=true` (perilaku LAMA, tidak diubah): tiap tick `Pejalan` (proxemics reaktif terhadap robot, lintasan alami) menghitung pose
   pejalan secara bertahap (akumulasi dt).
2. `bereaksi:=false` (pengambilan ulang data simulasi): pejalan TIDAK bereaksi pada robot dan posisinya dihitung LANGSUNG sebagai fungsi
   waktu simulasi, pose(t) = pose_at(rute, fase_awal_s + (t_sim - t_mulai)). Tidak ada akumulasi dt, jadi hasilnya tidak bergantung pada
   jitter tick atau beban CPU: dua percobaan dengan t_mulai berbeda menghasilkan gerakan yang persis sama relatif terhadap t_mulai.
   Orang berbincang selalu diam di tempat yang sama.

Siklus satu percobaan pada mode 2 (dipanggil oleh run_trials.py dengan --reset_orang):
   /reset_orang  (std_srvs/Trigger)  : semua pejalan kembali ke jadwal fase_awal_s dan DITAHAN diam di pose itu
   /orang_mulai_pada (std_msgs/Float64): waktu simulasi T0 (detik). Saat jam simulasi >= T0 pejalan mulai bergerak, dan jadwalnya dihitung dari
                                         T0 tepat (bukan dari saat pesan diproses), jadi jitter waktu pemrosesan tidak memengaruhi gerakan.
Tanpa panggilan reset (mode 2), pejalan mulai bergerak sejak node siap dan berjalan terus (jadwal periodik).

Pose diterbitkan ke /aktor_pose (digerakkan plugin `actor_driver` -> aktor beranimasi) dan ke badan lidar tak terlihat proxy_X
lewat /gazebo/set_entity_state. Posisi robot (mode 1) dari data kebenaran Gazebo."""
import math

import rclpy
from gazebo_msgs.msg import EntityState
from gazebo_msgs.srv import GetEntityState, SetEntityState
from geometry_msgs.msg import Pose, PoseArray
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float64
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray

from dbl_gng_exp.orang import pose_at
from .dunia import Pejalan, buat_ruang, pilih, rute

# keadaan jadwal pada mode tidak bereaksi
BEBAS, TAHAN, MENUNGGU, BERJALAN = 'bebas', 'tahan', 'menunggu', 'berjalan'


class OrangNode(Node):
    def __init__(self):
        super().__init__('orang_node')
        self.declare_parameter('jumlah', 8)
        self.declare_parameter('rate_hz', 50.0)
        self.declare_parameter('robot', 'guide_robot')
        self.declare_parameter('bereaksi', True)
        self.declare_parameter('fase_awal_s', 0.0)     # fase jadwal (detik) saat reset; satu nilai tetap untuk semua percobaan satu rute
        ruang = buat_ruang()
        self.jalan, self.diam = [], []
        for p in pilih(int(self.get_parameter('jumlah').value)):
            if p['jenis'] == 'jalan':
                pts, T = rute(p, ruang)
                self.jalan.append((p['nama'], Pejalan(pts, T, ruang), p.get('geser', 0.0)))
            else:
                self.diam.append((p['nama'], p['x'], p['y'], p['yaw']))
        self.robot_nama = self.get_parameter('robot').value
        self.bereaksi = bool(self.get_parameter('bereaksi').value)
        self.fase = float(self.get_parameter('fase_awal_s').value)
        self.robot_xy, self.t_lalu, self.menunggu, self.siap, self.n_tick = None, None, False, False, 0
        # keadaan jadwal (hanya mode tidak bereaksi)
        self.mode, self.t_mulai, self.t0_dijadwalkan = BEBAS, None, None
        self.set_cli = self.create_client(SetEntityState, '/gazebo/set_entity_state')
        self.get_cli = self.create_client(GetEntityState, '/gazebo/get_entity_state')
        self.pub = self.create_publisher(PoseArray, '/aktor_pose', 5)
        self.pub_m = self.create_publisher(MarkerArray, '/orang_markers', 5)
        if not self.bereaksi:
            self.create_service(Trigger, '/reset_orang', self._reset)
            self.create_subscription(Float64, '/orang_mulai_pada', self._mulai_pada, 10)
        self.create_timer(1.0 / float(self.get_parameter('rate_hz').value), self.tick)
        self.get_logger().info(f'{len(self.jalan)} pejalan + {len(self.diam)} orang berbincang (reaktif={self.bereaksi}, fase_awal_s={self.fase})')

    # ---------- jam dan layanan (mode tidak bereaksi)
    def _sim(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _reset(self, req, res):
        """Kembalikan semua pejalan ke jadwal fase_awal_s dan tahan diam sampai /orang_mulai_pada."""
        if not self.siap:
            res.success, res.message = False, 'layanan Gazebo belum siap'
            return res
        self.mode, self.t_mulai, self.t0_dijadwalkan = TAHAN, None, None
        now = self._sim()
        self._terbitkan(now, self._poses(now))          # lompat ke pose awal SEKARANG, sebelum balasan dikirim
        res.success, res.message = True, f't_sim={now:.3f}'
        return res

    def _mulai_pada(self, msg):
        if self.mode in (TAHAN, MENUNGGU):
            self.mode, self.t0_dijadwalkan = MENUNGGU, float(msg.data)

    # ---------- perhitungan pose
    def _poses(self, now):
        """Mode tidak bereaksi: pose = fungsi murni dari waktu simulasi. Mengembalikan [(nama, x, y, yaw)] untuk pejalan."""
        if self.mode == MENUNGGU and self.t0_dijadwalkan is not None and now >= self.t0_dijadwalkan:
            self.mode, self.t_mulai = BERJALAN, self.t0_dijadwalkan
            self.get_logger().info(f'pejalan mulai bergerak pada t_sim={self.t0_dijadwalkan:.3f}')
        if self.mode == BEBAS:
            if self.t_mulai is None:
                self.t_mulai = now
            tau = self.fase + (now - self.t_mulai)
        elif self.mode == BERJALAN:
            tau = self.fase + (now - self.t_mulai)
        else:                                            # TAHAN atau MENUNGGU: diam di pose awal jadwal
            tau = self.fase
        out = []
        for nama, pj, geser in self.jalan:
            x, y, yaw = pose_at(pj.pts, pj.T, tau)
            out.append((nama, x - math.sin(yaw) * geser, y + math.cos(yaw) * geser, yaw))      # pasangan berjalan di samping
        return out

    def _set(self, nama, x, y, yaw):
        req = SetEntityState.Request()
        req.state = EntityState()
        req.state.name = f'proxy_{nama}'
        req.state.pose.position.x, req.state.pose.position.y = x, y
        req.state.pose.orientation.z, req.state.pose.orientation.w = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
        req.state.reference_frame = 'world'
        self.set_cli.call_async(req)

    def _terbitkan(self, now, poses, paksa_set=True):
        arr, marks = PoseArray(), MarkerArray()
        arr.header.frame_id = 'world'
        arr.header.stamp = self.get_clock().now().to_msg()
        for i, (nama, x, y, yaw) in enumerate(poses):
            pose = Pose()
            pose.position.x, pose.position.y = x, y
            pose.orientation.z, pose.orientation.w = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
            arr.poses.append(pose)
            if paksa_set:
                self._set(nama, x, y, yaw)
            marks.markers += self._marker(i, nama, x, y, yaw)
        for j, (nama, x, y, yaw) in enumerate(self.diam):
            marks.markers += self._marker(100 + j, nama, x, y, yaw)
        self.pub.publish(arr)
        self.pub_m.publish(marks)

    def tick(self):
        if not self.siap:
            if not (self.set_cli.service_is_ready() and self.get_cli.service_is_ready()):
                return
            self.siap = True
            for nama, x, y, yaw in self.diam:
                self._set(nama, x, y, yaw)
            self.get_logger().info('layanan state Gazebo siap: orang mulai berjalan')
        self.n_tick += 1
        if not self.bereaksi:
            now = self._sim()
            self._terbitkan(now, self._poses(now), paksa_set=(self.n_tick % 2 == 0))      # badan lidar 25 Hz (cukup untuk lidar 10 Hz)
            return
        # ---- mode lama (reaktif): tidak diubah
        now = self.get_clock().now().nanoseconds * 1e-9
        dt = 0.0 if self.t_lalu is None else min(0.1, max(0.0, now - self.t_lalu))
        self.t_lalu = now
        if self.bereaksi and not self.menunggu:
            self.menunggu = True
            self.get_cli.call_async(GetEntityState.Request(name=self.robot_nama)).add_done_callback(self._robot)
        arr, marks = PoseArray(), MarkerArray()
        arr.header.frame_id = 'world'
        arr.header.stamp = self.get_clock().now().to_msg()
        for i, (nama, pj, geser) in enumerate(self.jalan):
            x, y, yaw, f = pj.langkah(dt, self.robot_xy)
            if f < 0.9 or abs(pj.off) > 0.05:
                self.get_logger().info(f'{nama} bereaksi pada robot: faktor kecepatan {f:.2f}, geser samping {pj.off:+.2f} m',
                                       throttle_duration_sec=1.0)
            x, y = x - math.sin(yaw) * geser, y + math.cos(yaw) * geser          # pasangan berjalan di samping
            pose = Pose()
            pose.position.x, pose.position.y = x, y
            pose.orientation.z, pose.orientation.w = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
            arr.poses.append(pose)
            if self.n_tick % 2 == 0:                                                  # badan lidar 25 Hz (cukup untuk lidar 10 Hz)
                self._set(nama, x, y, yaw)
            marks.markers += self._marker(i, nama, x, y, yaw)
        for j, (nama, x, y, yaw) in enumerate(self.diam):
            marks.markers += self._marker(100 + j, nama, x, y, yaw)
        self.pub.publish(arr)
        self.pub_m.publish(marks)

    def _robot(self, fut):
        self.menunggu = False
        r = fut.result()
        if r is not None and r.success:
            self.robot_xy = (r.state.pose.position.x, r.state.pose.position.y, r.state.twist.linear.x, r.state.twist.linear.y)

    def _marker(self, i, nama, x, y, yaw):
        out = []
        for k, (tipe, z, tinggi, d, rgb) in enumerate(((Marker.CYLINDER, 0.55, 1.1, 0.38, (0.1, 0.45, 0.2)),
                                                       (Marker.SPHERE, 1.25, 0.22, 0.22, (0.9, 0.7, 0.55)))):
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
