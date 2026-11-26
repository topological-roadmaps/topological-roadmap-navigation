#!/usr/bin/env python3
"""Runner percobaan Gazebo: satu sesi (satu planner, satu skenario) menjalankan beberapa rute x ulangan berurutan.

  python3 run_trials.py --planner voronoi --skenario dinamis --out <dir> [--rute 1 2 3] [--ulangan 5]

Sebelum tiap percobaan robot dipindahkan ke titik awal rute (kebenaran Gazebo), pose awal AMCL diatur, costmap dibersihkan, lalu
tujuan dikirim. Semua metrik dihitung dari KEBENARAN Gazebo (bukan estimasi AMCL):
  waktu_s            waktu simulasi dari tujuan dikirim sampai hasil
  panjang_m          panjang tempuh (integral jejak kebenaran, 10 Hz)
  clearance_min_m / clearance_rata2_m   jarak badan robot (pusat - 0,27 m) ke rintangan statis di peta (dinding, pilar, furnitur)
  jarak_orang_min_m  jarak pusat robot ke pusat orang terdekat (hanya skenario dinamis); waktu_dekat_orang_s = lama < 1,2 m
  kontak_statis / kontak_orang   clearance < 0 / jarak orang < 0,46 m (badan robot 0,27 + badan orang ±0,19)
Baris ditambahkan ke <out>/trials.csv segera setelah tiap percobaan (aman bila sesi mati; percobaan yang sudah ada dilewati);
jejak (t, x, y) ke <out>/lintasan/<planner>_<skenario>_r<rute>_u<ulangan>.csv.
"""
import argparse
import csv
import math
import os
import sys
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from gazebo_msgs.msg import EntityState
from gazebo_msgs.srv import GetEntityState, SetEntityState
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from std_msgs.msg import Bool, Float64
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from tf2_ros import Buffer, TransformListener

from dbl_gng_planner.graph_planner import clearance_map
from lobby_sim.dunia import muat_peta

R_ROBOT = 0.27
ORANG = [f'aktor_{i}' for i in range(6)] + ['bicara_0', 'bicara_1']
RUTE = {
    1: dict(nama='resepsionis', start=(0.0, -6.4, math.pi / 2), goal=(3.5, 4.3, math.pi / 2)),
    2: dict(nama='ruangB_pintu_sempit', start=(0.0, -6.4, math.pi / 2), goal=(-9.5, -1.6, math.pi)),
    3: dict(nama='ruangA_ke_lorong_buntu', start=(-9.5, 1.2, 0.0), goal=(15.8, 0.0, 0.0)),
}
KOLOM = ['planner', 'skenario', 'rute', 'nama_rute', 'ulangan', 'sukses', 'status', 'waktu_s', 'panjang_m', 'kecepatan_rata2_mps',
         'clearance_min_m', 'clearance_rata2_m', 'jarak_orang_min_m', 'waktu_dekat_orang_s', 'kontak_statis', 'kontak_orang',
         'galat_akhir_m', 'waktu_sim_mulai_s',
         # kolom BARU (ditambahkan di akhir; kolom lama tidak diubah). Hanya terisi pada skenario dinamis dengan --reset_orang
         'waktu_sim_reset_s', 'jeda_reset_tujuan_s']
STATUS = {GoalStatus.STATUS_SUCCEEDED: 'BERHASIL', GoalStatus.STATUS_ABORTED: 'ABORTED', GoalStatus.STATUS_CANCELED: 'DIBATALKAN'}


class Runner(Node):
    def __init__(self, a):
        super().__init__('run_trials', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
        self.a = a
        grid = muat_peta()
        self.grid = grid
        self.clr = clearance_map(grid.data != 0, grid.res, 2.0)
        self.get = self.create_client(GetEntityState, '/gazebo/get_entity_state')
        self.set = self.create_client(SetEntityState, '/gazebo/set_entity_state')
        self.init_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.clear = [self.create_client(ClearEntireCostmap, f'/{k}/clear_entirely_{k}') for k in ('global_costmap', 'local_costmap')]
        self.tfb = Buffer()
        TransformListener(self.tfb, self)
        self.pen_pub = self.create_publisher(MarkerArray, '/rekam_titik', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.rekam_pub = self.create_publisher(Bool, '/rekam', 10)
        self.reset_cli = self.create_client(Trigger, '/reset_orang')                  # hanya dipakai bila --reset_orang
        self.mulai_pub = self.create_publisher(Float64, '/orang_mulai_pada', 10)

    def sim(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def tunggu(self, detik):
        t = self.sim()
        while self.sim() - t < detik:
            rclpy.spin_once(self, timeout_sec=0.05)

    def panggil(self, cli, req, timeout=5.0):
        f = cli.call_async(req)
        rclpy.spin_until_future_complete(self, f, timeout_sec=timeout)
        return f.result()

    def posisi(self, nama):
        r = self.panggil(self.get, GetEntityState.Request(name=nama, reference_frame='world'), 3.0)
        if r is None or not r.success:
            return None
        p = r.state.pose.position
        return p.x, p.y

    def siap(self):
        cs = (self.get, self.set) + ((self.reset_cli,) if self.a.reset_orang and self.a.skenario == 'dinamis' else ())    # skenario statis tidak punya orang_node
        for c in cs:
            if not c.wait_for_service(timeout_sec=60):
                sys.exit(3)
        t = time.time()
        while not self.nav.wait_for_server(timeout_sec=1.0):
            if time.time() - t > 120:
                sys.exit(3)
        t = time.time()
        while time.time() - t < 120 and not self.tfb.can_transform('map', 'base_footprint', rclpy.time.Time()):
            rclpy.spin_once(self, timeout_sec=0.2)

    def teleport(self, x, y, yaw):
        req = SetEntityState.Request()
        req.state = EntityState()
        req.state.name = 'guide_robot'
        req.state.pose.position.x, req.state.pose.position.y, req.state.pose.position.z = float(x), float(y), 0.05
        req.state.pose.orientation.z, req.state.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        req.state.reference_frame = 'world'
        self.panggil(self.set, req)
        m = PoseWithCovarianceStamped()
        m.header.frame_id = 'map'
        m.header.stamp = self.get_clock().now().to_msg()
        m.pose.pose.position.x, m.pose.pose.position.y = float(x), float(y)
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        m.pose.covariance[0] = m.pose.covariance[7] = 0.05
        m.pose.covariance[35] = 0.03
        for _ in range(3):
            self.init_pub.publish(m)
            self.tunggu(0.4)

    def penanda(self, start, goal):
        """Titik START (hijau) dan FINISH (merah) + label, ditampilkan di RViz."""
        ma = MarkerArray()
        for i, (x, y, rgb, teks) in enumerate(((start[0], start[1], (0.1, 0.8, 0.2), 'START'), (goal[0], goal[1], (0.9, 0.1, 0.1), 'FINISH'))):
            for j, tipe in enumerate((Marker.CYLINDER, Marker.TEXT_VIEW_FACING)):
                m = Marker()
                m.header.frame_id = 'map'
                m.ns, m.id, m.type, m.action = 'titik', i * 2 + j, tipe, Marker.ADD
                m.pose.position.x, m.pose.position.y, m.pose.position.z = float(x), float(y) + (0.0 if j == 0 else 1.0), 0.05 if j == 0 else 0.3
                m.pose.orientation.w = 1.0
                if j == 0:
                    m.scale.x = m.scale.y = 0.7
                    m.scale.z = 0.1
                else:
                    m.scale.z = 0.75
                    m.text = teks
                m.color.r, m.color.g, m.color.b, m.color.a = (*rgb, 1.0) if j == 0 else (0.05, 0.05, 0.05, 1.0)   # teks gelap: latar RViz putih
                ma.markers.append(m)
        self.pen_pub.publish(ma)

    def clr_di(self, x, y):
        c, r = self.grid.to_cells(np.array([x, y]))
        if not (0 <= c < self.grid.w and 0 <= r < self.grid.h):
            return 0.0
        return float(self.clr[r, c])

    def percobaan(self, planner, skenario, rute, ulangan):
        R = RUTE[rute]
        self.teleport(*R['start'])
        reset = self.a.reset_orang and skenario == 'dinamis'
        if reset:                                          # pejalan kembali ke jadwal awal dan DITAHAN diam (bila belum, jadwal berjalan terus)
            r = self.panggil(self.reset_cli, Trigger.Request(), 10.0)
            if r is None or not r.success:
                print('reset pejalan gagal (layanan /reset_orang): sesi dihentikan, tidak dicatat', flush=True)
                sys.exit(3)
        self.tunggu(3.0)
        for c in self.clear:
            if c.wait_for_service(timeout_sec=3.0):
                self.panggil(c, ClearEntireCostmap.Request(), 5.0)
        self.tunggu(5.0)                                   # AMCL konvergen, costmap terisi
        g = NavigateToPose.Goal()
        g.pose = PoseStamped()
        g.pose.header.frame_id = 'map'
        gx, gy, gyaw = R['goal']
        g.pose.pose.position.x, g.pose.pose.position.y = gx, gy
        g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(gyaw / 2), math.cos(gyaw / 2)
        self.penanda(R['start'], R['goal'])
        if self.a.rekam:
            self.rekam_pub.publish(Bool(data=True))
        t0_orang = None
        if reset:                                          # pejalan mulai bergerak pada T0 (jadwal dihitung dari T0 tepat); tujuan dikirim tepat sesudahnya
            t0_orang = self.sim() + 0.5
            for _ in range(3):
                self.mulai_pub.publish(Float64(data=t0_orang))
                self.tunggu(0.05)
            while self.sim() < t0_orang:
                rclpy.spin_once(self, timeout_sec=0.005)
        t_mulai = self.sim()
        fut = self.nav.send_goal_async(g)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=15)
        gh = fut.result()
        if gh is None or not gh.accepted:
            return dict(status='DITOLAK', sukses=0, traj=[], waktu_sim_mulai_s=round(t_mulai, 1))
        res = gh.get_result_async()
        traj, dekat, t_prev = [], 0.0, None
        while not res.done() and self.sim() - t_mulai < self.a.batas:
            rclpy.spin_once(self, timeout_sec=0.02)
            t = self.sim()
            if t_prev is not None and t - t_prev < 0.1:
                continue
            p = self.posisi('guide_robot')
            if p is None:
                continue
            dm, orang_xy = math.inf, []
            if skenario == 'dinamis':
                for nm in ORANG:
                    q = self.posisi(nm)
                    orang_xy += list(q) if q is not None else [math.nan, math.nan]
                    if q is not None:
                        dm = min(dm, math.hypot(p[0] - q[0], p[1] - q[1]))
            if t_prev is not None and dm < 1.2:
                dekat += t - t_prev
            traj.append((t - t_mulai, p[0], p[1], dm, *orang_xy))
            t_prev = t
        if res.done():
            st = STATUS.get(res.result().status, str(res.result().status))
        else:
            gh.cancel_goal_async()
            st = 'TIMEOUT'
        dur = self.sim() - t_mulai
        p = self.posisi('guide_robot') or (math.nan, math.nan)
        galat = math.hypot(p[0] - gx, p[1] - gy)
        if self.a.rekam:
            self.rekam_pub.publish(Bool(data=False))
        T = np.array(traj)[:, :4] if traj else np.zeros((0, 4))
        panjang = float(np.hypot(*np.diff(T[:, 1:3], axis=0).T).sum()) if len(T) > 1 else 0.0
        cl = np.array([self.clr_di(x, y) - R_ROBOT for _, x, y, _ in T]) if len(T) else np.array([math.nan])
        dmin = float(T[:, 3].min()) if len(T) and skenario == 'dinamis' else math.nan
        return dict(status=st, sukses=int(st == 'BERHASIL' and galat < 0.5), waktu_s=round(dur, 2), panjang_m=round(panjang, 3),
                    kecepatan_rata2_mps=round(panjang / dur, 3) if dur > 0 else 0.0,
                    clearance_min_m=round(float(np.nanmin(cl)), 3), clearance_rata2_m=round(float(np.nanmean(cl)), 3),
                    jarak_orang_min_m=round(dmin, 3) if not math.isnan(dmin) else '', waktu_dekat_orang_s=round(dekat, 2) if skenario == 'dinamis' else '',
                    kontak_statis=int(np.nanmin(cl) < 0), kontak_orang=int(dmin < 0.46) if not math.isnan(dmin) else '',
                    galat_akhir_m=round(galat, 3), waktu_sim_mulai_s=round(t_mulai, 1),
                    waktu_sim_reset_s=round(t0_orang, 3) if t0_orang is not None else '', jeda_reset_tujuan_s=round(t_mulai - t0_orang, 3) if t0_orang is not None else '', traj=traj)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--planner', required=True)
    ap.add_argument('--skenario', choices=['statis', 'dinamis'], required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--rute', type=int, nargs='+', default=[1, 2, 3])
    ap.add_argument('--ulangan', type=int, default=5)
    ap.add_argument('--rekam', action='store_true', help='kirim /rekam True/False di sekitar tiap percobaan (untuk perekam video)')
    ap.add_argument('--reset_orang', action='store_true', help='skenario dinamis: reset pejalan ke jadwal awal pada tiap percobaan (butuh lobby.launch bereaksi:=false)')
    ap.add_argument('--batas', type=float, default=300.0, help='batas waktu simulasi per percobaan (detik)')
    a = ap.parse_args()
    os.makedirs(os.path.join(a.out, 'lintasan'), exist_ok=True)
    csv_path = os.path.join(a.out, 'trials.csv')
    ada = set()
    if os.path.exists(csv_path):
        with open(csv_path) as f:
            ada = {(r['planner'], r['skenario'], int(r['rute']), int(r['ulangan'])) for r in csv.DictReader(f)}
    rclpy.init()
    r = Runner(a)
    r.siap()
    r.tunggu(10.0)
    for u in range(1, a.ulangan + 1):
        for rt in a.rute:
            if (a.planner, a.skenario, rt, u) in ada:
                continue
            hasil = r.percobaan(a.planner, a.skenario, rt, u)
            if hasil['status'] == 'DITOLAK':             # Nav2 belum aktif / sesi rusak: JANGAN dicatat; keluar agar sesi dimulai ulang
                print('tujuan ditolak (Nav2 belum aktif?): sesi dihentikan, tidak dicatat', flush=True)
                sys.exit(3)
            traj = hasil.pop('traj')
            row = dict(planner=a.planner, skenario=a.skenario, rute=rt, nama_rute=RUTE[rt]['nama'], ulangan=u, **hasil)
            baru = not os.path.exists(csv_path)
            with open(csv_path, 'a', newline='') as f:
                w = csv.DictWriter(f, fieldnames=KOLOM, extrasaction='ignore')
                if baru:
                    w.writeheader()
                w.writerow(row)
            with open(os.path.join(a.out, 'lintasan', f'{a.planner}_{a.skenario}_r{rt}_u{u}.csv'), 'w', newline='') as f:
                w = csv.writer(f)
                kol = ['t_s', 'x', 'y', 'jarak_orang_min_m'] + [f'{n}_{c}' for n in ORANG for c in 'xy'] * (len(traj[0]) > 4 if traj else 0)
                w.writerow(kol)
                w.writerows([[round(v, 3) if v != math.inf else '' for v in t] for t in traj])
            print(f"{a.planner} {a.skenario} r{rt} u{u}: {row['status']} {row.get('waktu_s', '')} s {row.get('panjang_m', '')} m "
                  f"clr_min {row.get('clearance_min_m', '')} orang_min {row.get('jarak_orang_min_m', '')}", flush=True)
    print('SESI SELESAI', flush=True)


if __name__ == '__main__':
    main()
