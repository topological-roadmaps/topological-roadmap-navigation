#!/usr/bin/env python3
"""
Node global planner "DBL-GNG + A*" untuk Nav2 (ROS 2 Humble).

Menyediakan aksi nav2_msgs/ComputePathToPose dengan NAMA SENDIRI (compute_path_to_pose_gng); behavior tree
diarahkan ke sana lewat port `server_name`. planner_server bawaan Nav2 tetap berjalan, jadi planner
pembanding (SmacPlanner2D, NavFn A*, Theta*) tinggal dipilih lewat behavior tree lain, tanpa mengubah kode ini.

  - Peta statis (/map) -> roadmap DBL-GNG (dibangun sekali, di-cache ke disk).
  - Costmap global (/global_costmap/costmap) -> sisi roadmap yang tertutup rintangan dinamis DIPUTUS dan sisi lain
    diberi biaya sesuai costmap; diperbarui tiap costmap berubah (bukan hanya saat merencanakan).
  - Orang (/people, hasil deteksi lidar 2D) -> node dan sisi di zona orang (elips memanjang ke arah gerak) DIPUTUS,
    sisi di sekitarnya diberi biaya tambahan. Orang pergi -> graf pulih sendiri.
  - Tiap 0,25 detik dicek apakah rintangan/orang berubah. Bila ya, hanya node di sekitar bagian yang terganggu yang
    belajar ulang (DBL-GNG lokal, sekitar 0,2-0,5 detik): node di atas rintangan atau di zona orang bergeser/hilang,
    celah baru terisi node baru. Bagian lain tidak disentuh. Tanpa riwayat: begitu rintangan/orang pergi, node
    dasar muncul lagi seketika (tanpa belajar ulang).
  - /gng_graph menampilkan graf yang sedang berlaku: biru = sisi aktif, oranye = putus karena costmap,
    merah = putus karena orang; titik abu-abu = node yang putus.
  - Tiap perencanaan dicatat: topik /gng_stats (JSON) dan berkas CSV (parameter stats_csv).
"""
import hashlib
import json
import os
import threading
import time

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Point, PoseStamped
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import OccupancyGrid, Path
from people_msgs.msg import People
from rclpy.action import ActionServer, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import ColorRGBA, String
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from .graph_planner import Grid, GraphPlanner, Roadmap, adaptasi_roadmap, zona_orang
from .roadmap_params import muat_atau_bangun, tentukan

CSV_HEADER = ('waktu_ros,planner,ok,alasan,total_ms,cari_ms,expanded,panjang_m,'
              'start_x,start_y,goal_x,goal_y,node,sisi,orang,sisi_putus_orang,sisi_putus_costmap\n')


def yaw_to_quat(yaw):
    return float(np.sin(yaw / 2.0)), float(np.cos(yaw / 2.0))


class GngPlannerNode(Node):
    def __init__(self):
        super().__init__('gng_planner')
        P = self.declare_parameter
        P('action_name', 'compute_path_to_pose_gng')
        P('map_topic', '/map')
        P('costmap_topic', '/global_costmap/costmap')
        P('global_frame', 'map')
        P('robot_frame', 'base_footprint')
        P('robot_radius', 0.27)
        P('margin', 0.05)
        P('max_nodes', 0)                     # 0 = otomatis dari luas ruang bebas peta (lihat roadmap_params.py)
        P('epochs', 60)
        P('n_start', 12)
        P('sample_step', 0.0)                 # 0 = otomatis
        P('seed', 1)
        P('block_cost', 99.0)
        P('cost_weight', 3.0)
        P('smoothing', 'shortcut')            # none | shortcut | shortcut+chaikin
        P('shortcut_max_cost', 45.0)
        P('path_step', 0.05)
        P('cache_dir', os.path.expanduser('~/.cache/dbl_gng_planner'))
        P('stats_csv', '')
        P('publish_graph', True)
        P('human_aware', True)
        P('people_topic', '/people')
        P('human_cut_radius', 0.55)           # badan orang 0,19 + robot 0,27 + margin
        P('human_front_gain', 1.5)            # zona memanjang ke depan sampai (1+gain) kali pada 1 m/s
        P('human_min_speed', 0.10)
        P('human_soft_scale', 2.2)            # biaya tambahan menurun sampai kelipatan ini dari zona potong
        P('human_soft_weight', 4.0)
        P('people_min_reliability', 0.8)      # track yang sedang tidak terlihat (hanya ditahan detektor) tidak memutus graf
        P('people_timeout', 0.4)              # detik tanpa /people -> zona dilepas (detektor sendiri sudah menahan 1,5 s)
        P('adaptif', True)                    # perbarui node roadmap dari costmap hidup secara berkala
        P('adapt_period', 0.1)                # detik antar pemeriksaan perubahan lingkungan (cepat: hanya dihitung bila berubah)
        P('adapt_epochs', 4)
        P('adapt_min_sel', 15)                # perubahan sel rintangan minimum yang memicu pembaruan graf
        P('path_hysteresis', 0.15)            # diskon biaya sisi dekat jalur sebelumnya (0 = mati): jalur stabil antar replanning
        P('graph_hz', 4.0)                    # batas laju penerbitan graf ke RViz (hanya saat berubah)
        g = lambda n: self.get_parameter(n).value

        self.global_frame = g('global_frame')
        self.robot_frame = g('robot_frame')
        self.roadmap = None
        self.planner = None
        self.map_hash = None
        self.static_grid = None
        self.costmap_msg = None
        self.lock = threading.RLock()
        self.people_time = None
        self.last_costmap_t = 0.0
        self.graph_sig = None
        self.base_roadmap = None
        self.last_path, self.last_goal, self.last_plan_t = None, None, 0.0
        self.map_building = None
        self.n_nodes_param, self.step_param = 1200, 0.12
        self.adapt_sig = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, g('map_topic'), self.on_map, latched,
                                 callback_group=MutuallyExclusiveCallbackGroup())
        self.create_subscription(OccupancyGrid, g('costmap_topic'), self.on_costmap, latched,
                                 callback_group=MutuallyExclusiveCallbackGroup())
        if g('human_aware'):
            self.create_subscription(People, g('people_topic'), self.on_people, 10,
                                     callback_group=MutuallyExclusiveCallbackGroup())
        if g('adaptif'):
            self.create_timer(float(g('adapt_period')), self.on_adapt,
                              callback_group=MutuallyExclusiveCallbackGroup())
        self.create_timer(1.0 / max(0.5, float(g('graph_hz'))), self.on_timer,
                          callback_group=MutuallyExclusiveCallbackGroup())
        self.path_pub = self.create_publisher(Path, 'gng_plan', 1)
        self.graph_pub = self.create_publisher(MarkerArray, 'gng_graph', latched)
        self.stats_pub = self.create_publisher(String, 'gng_stats', 10)
        self.server = ActionServer(self, ComputePathToPose, g('action_name'),
                                   execute_callback=self.execute,
                                   goal_callback=lambda _: GoalResponse.ACCEPT,
                                   callback_group=ReentrantCallbackGroup())
        csv = os.path.expanduser(str(g('stats_csv')))
        self.csv_path = csv or None
        if self.csv_path:
            os.makedirs(os.path.dirname(self.csv_path) or '.', exist_ok=True)
            if not os.path.exists(self.csv_path):
                with open(self.csv_path, 'w') as f:
                    f.write(CSV_HEADER)
        self.get_logger().info(f'DBL-GNG planner siap, aksi: {g("action_name")}; menunggu peta {g("map_topic")}')

    # ------------------------------------------------------------------ peta -> roadmap
    def on_map(self, msg):
        grid = Grid.from_msg(msg)
        h = hashlib.sha1(grid.data.tobytes()).hexdigest()[:12]
        if h == self.map_hash or h == self.map_building:
            return
        self.map_building = h
        # membangun roadmap (peta baru, tanpa cache) bisa puluhan detik di Jetson: jangan memblokir executor
        threading.Thread(target=self._siapkan_roadmap, args=(grid, h), daemon=True).start()

    def _siapkan_roadmap(self, grid, h):
        g = lambda n: self.get_parameter(n).value
        try:
            rm, _, _ = muat_atau_bangun(grid, g('cache_dir'), g('robot_radius'), g('margin'), g('max_nodes'),
                                        g('sample_step'), g('epochs'), g('n_start'), g('seed'),
                                        log=self.get_logger().info)
            n, step = tentukan(grid, g('robot_radius'), g('margin'), g('max_nodes'), g('sample_step'))
        except Exception as e:                                   # peta tak bisa dipakai: tetap hidup, lapor jelas
            self.get_logger().error(f'Roadmap gagal dibangun: {e}')
            self.map_building = None
            return
        self.n_nodes_param, self.step_param = n, step
        planner = GraphPlanner(rm, block_cost=g('block_cost'), cost_weight=g('cost_weight'),
                               path_step=g('path_step'), smoothing=g('smoothing'),
                               shortcut_max_cost=g('shortcut_max_cost'))
        with self.lock:
            self.static_grid, self.roadmap, self.map_hash, self.planner = grid, rm, h, planner
            self.base_roadmap, self.adapt_sig, self.graph_sig = rm, None, None
            if self.costmap_msg is not None:
                planner.set_costmap(Grid.from_msg(self.costmap_msg))
        self.map_building = None
        self.get_logger().info(f'Roadmap siap: {len(rm.nodes)} node, {len(rm.edges)} sisi.')

    def on_costmap(self, msg):
        self.costmap_msg = msg            # dikonversi saat dibutuhkan saja
        now = time.monotonic()
        if self.planner is None or now - self.last_costmap_t < 0.2:
            return
        self.last_costmap_t = now
        grid = Grid.from_msg(msg)
        with self.lock:                    # sisi yang tertutup rintangan dinamis langsung putus di graf
            self.planner.set_costmap(grid)

    def on_people(self, msg):
        """/people (frame odom) -> zona potong di frame peta -> node/sisi terputus."""
        if self.planner is None:
            return
        g = lambda n: self.get_parameter(n).value
        try:
            tf = self.tf_buffer.lookup_transform(self.global_frame, msg.header.frame_id, rclpy.time.Time())
        except Exception:
            return
        t, q = tf.transform.translation, tf.transform.rotation
        yaw = 2.0 * float(np.arctan2(q.z, q.w))
        c, s = float(np.cos(yaw)), float(np.sin(yaw))
        zones = []
        for p in msg.people:
            if p.reliability < g('people_min_reliability'):
                continue                          # orang yang baru saja hilang dari pandangan: graf langsung pulih
            x = t.x + c * p.position.x - s * p.position.y
            y = t.y + s * p.position.x + c * p.position.y
            vx = c * p.velocity.x - s * p.velocity.y
            vy = s * p.velocity.x + c * p.velocity.y
            zones.append(zona_orang(x, y, vx, vy, g('human_cut_radius'), g('human_front_gain'),
                                    g('human_min_speed')))
        self.people_time = self.get_clock().now()
        with self.lock:
            self.planner.set_people(zones, g('human_soft_scale'), g('human_soft_weight'))

    def on_adapt(self):
        """Belajar ulang node dari ruang bebas SAAT INI bila rintangan atau orang berubah sejak pembaruan terakhir."""
        if self.base_roadmap is None or self.costmap_msg is None:
            return
        g = lambda n: self.get_parameter(n).value
        with self.lock:
            msg, zones = self.costmap_msg, list(self.planner.people)
        grid = Grid.from_msg(msg)
        blok = (grid.data >= g('block_cost')) | (grid.data < 0)
        pusat = [(z[0], z[1]) for z in zones]
        if self.adapt_sig is not None:                       # perbarui hanya bila lingkungan benar-benar berubah
            blok0, pusat0 = self.adapt_sig
            sama_peta = blok0.shape == blok.shape and int((blok0 != blok).sum()) < g('adapt_min_sel')
            sama_orang = len(pusat0) == len(pusat) and all(
                min(np.hypot(px - qx, py - qy) for qx, qy in pusat0) < 0.15 for px, py in pusat) if pusat else not pusat0
            if sama_peta and sama_orang:
                return
        rm, info = adaptasi_roadmap(self.base_roadmap, grid, zones, block_cost=g('block_cost'),
                                    sample_step=self.step_param, max_nodes=self.n_nodes_param,
                                    epochs=g('adapt_epochs'), seed=g('seed'), robot_radius=g('robot_radius'))
        self.adapt_sig = (blok, pusat)
        if info.get('ok') and info.get('terganggu', 1) == 0 and self.roadmap is self.base_roadmap:
            return                         # tetap roadmap dasar: tidak perlu mengganti planner (hemat CPU, penting di Jetson)
        if not info.get('ok'):
            self.get_logger().warn(f'Adaptasi graf dilewati: {info.get("alasan")}')
            return
        planner = GraphPlanner(rm, block_cost=g('block_cost'), cost_weight=g('cost_weight'),
                               path_step=g('path_step'), smoothing=g('smoothing'),
                               shortcut_max_cost=g('shortcut_max_cost'))
        with self.lock:
            planner.set_costmap(Grid.from_msg(self.costmap_msg))
            planner.set_people(self.planner.people, g('human_soft_scale'), g('human_soft_weight'))
            self.roadmap, self.planner, self.graph_sig = rm, planner, None
        self.get_logger().info(
            f'Graf diperbarui dari costmap: node {len(rm.nodes)} (hilang {info["node_hilang"]}), '
            f'sisi {len(rm.edges)}, {len(zones)} zona orang, {info["waktu_s"]:.2f} s')

    def on_timer(self):
        """Lepas zona orang yang kedaluwarsa; terbitkan graf ke RViz hanya bila yang putus berubah."""
        if self.planner is None:
            return
        g = lambda n: self.get_parameter(n).value
        with self.lock:
            if (self.planner.people and self.people_time is not None and
                    (self.get_clock().now() - self.people_time).nanoseconds * 1e-9 > g('people_timeout')):
                self.planner.set_people([])
            pl = self.planner
            sig = (pl.edge_blocked.tobytes(), pl.edge_cut_people.tobytes(), pl.node_cut.tobytes(), id(pl))
            if sig == self.graph_sig or not g('publish_graph'):
                return
            self.graph_sig = sig
            snap = (self.roadmap, pl.k, pl.edge_blocked.copy(), pl.edge_cut_people.copy(), pl.node_cut.copy())
        if self.graph_pub.get_subscription_count() > 0:      # tanpa RViz terbuka: hemat CPU (penting di Jetson)
            self.publish_graph(*snap)        # menyusun marker (ribuan objek Python) di luar lock
        else:
            self.graph_sig = None            # terbitkan lagi begitu ada pelanggan

    def publish_graph(self, rm, k, edge_blocked, cut_p, node_cut):
        """Graf yang SEDANG berlaku (argumen = salinan keadaan planner)."""
        now = self.get_clock().now().to_msg()
        cut_c = edge_blocked & ~cut_p
        # node putus: di zona orang, atau semua sisinya putus
        n_edges = np.zeros(k, dtype=int)
        alive = ~(edge_blocked | cut_p)
        np.add.at(n_edges, rm.edges[alive].ravel(), 1)
        node_off = node_cut | (n_edges == 0)

        def lines(ns, mid, mask, rgba, width, z):
            m = Marker()
            m.header.frame_id, m.header.stamp = self.global_frame, now
            m.ns, m.id, m.type, m.action = ns, mid, Marker.LINE_LIST, Marker.ADD
            m.scale.x = width
            m.color = ColorRGBA(r=rgba[0], g=rgba[1], b=rgba[2], a=rgba[3])
            m.pose.orientation.w = 1.0
            for a, b in rm.edges[mask]:
                m.points += [Point(x=float(rm.nodes[a][0]), y=float(rm.nodes[a][1]), z=z),
                             Point(x=float(rm.nodes[b][0]), y=float(rm.nodes[b][1]), z=z)]
            return m

        def dots(ns, mid, mask, rgba, size, z):
            m = Marker()
            m.header.frame_id, m.header.stamp = self.global_frame, now
            m.ns, m.id, m.type, m.action = ns, mid, Marker.SPHERE_LIST, Marker.ADD
            m.scale.x = m.scale.y = m.scale.z = size
            m.color = ColorRGBA(r=rgba[0], g=rgba[1], b=rgba[2], a=rgba[3])
            m.pose.orientation.w = 1.0
            m.points = [Point(x=float(p[0]), y=float(p[1]), z=z) for p in rm.nodes[mask]]
            return m

        self.graph_pub.publish(MarkerArray(markers=[
            lines('sisi', 0, alive, (0.35, 0.55, 0.95, 0.6), 0.012, 0.02),
            lines('sisi_costmap', 2, cut_c, (1.0, 0.6, 0.0, 0.35), 0.01, 0.02),
            lines('sisi_orang', 3, cut_p, (1.0, 0.1, 0.1, 0.9), 0.02, 0.04),
            dots('node', 1, ~node_off, (0.9, 0.2, 0.2, 0.9), 0.06, 0.03),
            dots('node_putus', 4, node_off, (0.45, 0.45, 0.45, 0.8), 0.05, 0.03)]))

    # ------------------------------------------------------------------ aksi
    def _start_xy(self, req):
        if req.use_start:
            return np.array([req.start.pose.position.x, req.start.pose.position.y])
        tf = self.tf_buffer.lookup_transform(self.global_frame, self.robot_frame, rclpy.time.Time())
        return np.array([tf.transform.translation.x, tf.transform.translation.y])

    def execute(self, goal_handle):
        req = goal_handle.request
        result = ComputePathToPose.Result()
        t_wall = time.perf_counter()
        if self.planner is None:
            self.get_logger().warn('Roadmap sedang dibangun (peta baru, sekali saja)...' if self.map_building
                                   else 'Roadmap belum siap (peta belum diterima).')
            goal_handle.abort()
            return result
        if req.goal.header.frame_id not in ('', self.global_frame):
            self.get_logger().warn(f'Frame goal "{req.goal.header.frame_id}" bukan "{self.global_frame}".')
            goal_handle.abort()
            return result
        try:
            start = self._start_xy(req)
        except Exception as e:                                   # TF belum tersedia
            self.get_logger().warn(f'Posisi robot tidak diketahui: {e}')
            goal_handle.abort()
            return result
        goal = np.array([req.goal.pose.position.x, req.goal.pose.position.y])
        grid = Grid.from_msg(self.costmap_msg) if self.costmap_msg is not None else self.static_grid

        prefer = None
        if (self.last_path is not None and self.last_goal is not None and time.monotonic() - self.last_plan_t < 3.0
                and float(np.hypot(*(goal - self.last_goal))) < 0.15):
            prefer = self.last_path
        with self.lock:
            r = self.planner.plan(grid, start, goal, prefer=prefer,
                                  prefer_gain=float(self.get_parameter('path_hysteresis').value))
            n_orang = len(self.planner.people)
            n_cut_p = int(self.planner.edge_cut_people.sum())
            n_cut_c = int((self.planner.edge_blocked & ~self.planner.edge_cut_people).sum())
        self._log(r, start, goal, n_orang, n_cut_p, n_cut_c)
        if not r.ok:
            self.get_logger().warn(f'Perencanaan gagal: {r.reason}')
            goal_handle.abort()
            return result

        path = Path()
        path.header.frame_id = self.global_frame
        path.header.stamp = self.get_clock().now().to_msg()
        pts = r.path
        yaws = np.arctan2(np.diff(pts[:, 1]), np.diff(pts[:, 0]))
        yaws = np.append(yaws, yaws[-1] if len(yaws) else 0.0)
        for (x, y), yaw in zip(pts, yaws):
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            ps.pose.orientation.z, ps.pose.orientation.w = yaw_to_quat(float(yaw))
            path.poses.append(ps)
        path.poses[-1].pose.orientation = req.goal.pose.orientation      # arah akhir = arah goal
        self.path_pub.publish(path)
        self.last_path, self.last_goal, self.last_plan_t = r.path[::5].copy(), goal.copy(), time.monotonic()
        result.path = path
        dt = time.perf_counter() - t_wall
        result.planning_time = Duration(sec=int(dt), nanosec=int((dt % 1) * 1e9))
        goal_handle.succeed()
        return result

    def _log(self, r, start, goal, n_orang=0, n_cut_p=0, n_cut_c=0):
        rec = dict(planner='dbl_gng_astar', ok=bool(r.ok), alasan=r.reason, total_ms=round(r.t_total_ms, 3),
                   cari_ms=round(r.t_search_ms, 3), expanded=int(r.expanded), panjang_m=round(r.length, 3),
                   start=[round(float(start[0]), 3), round(float(start[1]), 3)],
                   goal=[round(float(goal[0]), 3), round(float(goal[1]), 3)],
                   node=int(len(self.roadmap.nodes)), sisi=int(len(self.roadmap.edges)),
                   orang=n_orang, sisi_putus_orang=n_cut_p, sisi_putus_costmap=n_cut_c)
        self.stats_pub.publish(String(data=json.dumps(rec)))
        if self.csv_path:
            with open(self.csv_path, 'a') as f:
                f.write(f'{time.time():.3f},dbl_gng_astar,{int(r.ok)},"{r.reason}",{r.t_total_ms:.3f},'
                        f'{r.t_search_ms:.3f},{r.expanded},{r.length:.3f},{start[0]:.3f},{start[1]:.3f},'
                        f'{goal[0]:.3f},{goal[1]:.3f},{len(self.roadmap.nodes)},{len(self.roadmap.edges)},{n_orang},{n_cut_p},{n_cut_c}\n')


def main(args=None):
    rclpy.init(args=args)
    node = GngPlannerNode()
    ex = MultiThreadedExecutor(num_threads=8)      # penerimaan goal dari BT (batas 20-500 ms) tidak boleh antre di belakang pekerjaan berat
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
