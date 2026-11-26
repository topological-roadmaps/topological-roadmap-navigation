#!/usr/bin/env python3
"""
Node global planner "Graf Voronoi + A*" untuk Nav2 (ROS 2 Humble).

Menyediakan aksi nav2_msgs/ComputePathToPose dengan NAMA SENDIRI (compute_path_to_pose_voronoi); behavior tree
diarahkan ke sana lewat port `server_name`. planner_server bawaan Nav2 tetap berjalan sebagai pembanding.

  - Peta statis (/map) -> graf Voronoi umum (GVD) = titik ruang bebas yang sama jauh dari dua rintangan; dibangun sekali
    (< 1 detik di laptop) dari peta, sel tak diketahui dihitung rintangan.
  - Costmap global -> sisi yang tertutup rintangan dinamis DIPUTUS, sisi lain diberi biaya sesuai costmap (kode sama dengan DBL-GNG).
  - Orang (/people) -> node/sisi di zona orang (elips memanjang ke arah gerak) diputus; zona lepas -> graf pulih.
  - Adaptasi: bila graf dasar terganggu (rintangan/orang menutup sisi), seluruh graf Voronoi DIBANGUN ULANG dari costmap hidup
    + zona orang (rintangan dihitung sebagai rintangan, jadi tulang punggung melingkari rintangan itu). Tiap perubahan ~0,2-0,4 detik.
    Begitu tak ada gangguan: graf dasar dipakai lagi seketika. (DBL-GNG: belajar ulang lokal; Voronoi: bangun ulang global.)
  - /voronoi_graph di RViz: biru = sisi aktif, oranye = putus karena costmap, merah = putus karena orang, abu-abu = node putus.
  - Tiap perencanaan dicatat: topik /voronoi_stats (JSON) dan berkas CSV (parameter stats_csv).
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

from .graph_planner import Grid, GraphPlanner, zona_orang
from .voronoi_graph import bangun_live, build_roadmap

CSV_HEADER = ('waktu_ros,planner,ok,alasan,total_ms,cari_ms,expanded,panjang_m,'
              'start_x,start_y,goal_x,goal_y,node,sisi,orang,sisi_putus_orang,sisi_putus_costmap\n')


def yaw_to_quat(yaw):
    return float(np.sin(yaw / 2.0)), float(np.cos(yaw / 2.0))


class VoronoiPlannerNode(Node):
    def __init__(self):
        super().__init__('voronoi_planner')
        P = self.declare_parameter
        P('action_name', 'compute_path_to_pose_voronoi')
        P('map_topic', '/map')
        P('costmap_topic', '/global_costmap/costmap')
        P('global_frame', 'map')
        P('robot_frame', 'base_footprint')
        P('robot_radius', 0.27)
        P('margin', 0.05)
        P('node_step', 0.25)                  # jarak antar node di sepanjang kerangka Voronoi (m)
        P('sep_min', 0.30)                    # dua rintangan dianggap berbeda bila seed-nya berjarak >= ini (m): buang cabang sudut kecil
        P('spur_len', 0.5)                    # cabang buntu lebih pendek dari ini dipangkas (m)
        P('corner_ratio', 0.5)                # ranting sudut dipangkas bila clearance turun >= rasio ini x panjangnya (0 = mati)
        P('block_cost', 99.0)
        P('cost_weight', 3.0)
        P('smoothing', 'shortcut')            # none | shortcut | shortcut+chaikin
        P('shortcut_max_cost', 45.0)
        P('path_step', 0.05)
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
        P('adapt_period', 0.25)               # detik antar pemeriksaan perubahan lingkungan (cepat: hanya dihitung bila berubah)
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
        self.base_planner, self.live_planner = None, None
        self.last_path, self.last_goal, self.last_plan_t = None, None, 0.0
        self.map_building = None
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
        self.path_pub = self.create_publisher(Path, 'voronoi_plan', 1)
        self.graph_pub = self.create_publisher(MarkerArray, 'voronoi_graph', latched)
        self.stats_pub = self.create_publisher(String, 'voronoi_stats', 10)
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
        self.get_logger().info(f'Voronoi planner siap, aksi: {g("action_name")}; menunggu peta {g("map_topic")}')

    # ------------------------------------------------------------------ peta -> graf Voronoi
    def _buat_planner(self, rm):
        g = lambda n: self.get_parameter(n).value
        return GraphPlanner(rm, block_cost=g('block_cost'), cost_weight=g('cost_weight'),
                            path_step=g('path_step'), smoothing=g('smoothing'),
                            shortcut_max_cost=g('shortcut_max_cost'))

    def _params_graf(self):
        g = lambda n: self.get_parameter(n).value
        return dict(node_step=g('node_step'), sep_min=g('sep_min'), spur_len=g('spur_len'), corner_ratio=g('corner_ratio'))

    def on_map(self, msg):
        grid = Grid.from_msg(msg)
        h = hashlib.sha1(grid.data.tobytes()).hexdigest()[:12]
        if h == self.map_hash or h == self.map_building:
            return
        self.map_building = h
        threading.Thread(target=self._siapkan_roadmap, args=(grid, h), daemon=True).start()

    def _siapkan_roadmap(self, grid, h):
        g = lambda n: self.get_parameter(n).value
        try:
            rm = build_roadmap(grid, g('robot_radius'), g('margin'), **self._params_graf())
        except Exception as e:                                   # peta tak bisa dipakai: tetap hidup, lapor jelas
            self.get_logger().error(f'Graf Voronoi gagal dibangun: {e}')
            self.map_building = None
            return
        planner = self._buat_planner(rm)
        with self.lock:
            self.static_grid, self.roadmap, self.map_hash = grid, rm, h
            self.base_planner, self.planner, self.live_planner = planner, planner, None
            self.adapt_sig, self.graph_sig = None, None
            if self.costmap_msg is not None:
                planner.set_costmap(Grid.from_msg(self.costmap_msg))
        self.map_building = None
        m = rm.meta
        self.get_logger().info(f'Graf Voronoi siap: {len(rm.nodes)} node, {len(rm.edges)} sisi, {m["komponen"]} komponen, '
                               f'{m["waktu_bangun_s"]:.2f} s.')

    def _semua(self):
        return [p for p in (self.base_planner, self.live_planner) if p is not None]

    def on_costmap(self, msg):
        self.costmap_msg = msg            # dikonversi saat dibutuhkan saja
        now = time.monotonic()
        if self.planner is None or now - self.last_costmap_t < 0.2:
            return
        self.last_costmap_t = now
        grid = Grid.from_msg(msg)
        with self.lock:                    # sisi yang tertutup rintangan dinamis langsung putus di graf
            for p in self._semua():
                p.set_costmap(grid)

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
            for p in self._semua():
                p.set_people(zones, g('human_soft_scale'), g('human_soft_weight'))

    def on_adapt(self):
        """Graf dasar terganggu (sisi tertutup rintangan dinamis / zona orang) -> bangun ulang graf Voronoi dari costmap hidup
        dan zona orang. Tidak terganggu -> graf dasar dipakai apa adanya (pulih seketika)."""
        if self.base_planner is None or self.costmap_msg is None:
            return
        g = lambda n: self.get_parameter(n).value
        with self.lock:
            b = self.base_planner
            terganggu = bool(b.edge_blocked.any() or b.edge_cut_people.any() or b.node_cut.any())
            zones = list(b.people)
            msg = self.costmap_msg
        if not terganggu:
            if self.planner is not self.base_planner:
                with self.lock:
                    self.planner, self.live_planner, self.graph_sig, self.adapt_sig = self.base_planner, None, None, None
                    self.roadmap = self.base_planner.rm
                self.get_logger().info('Graf Voronoi kembali ke graf dasar (tidak ada gangguan).')
            return
        grid = Grid.from_msg(msg)
        blok = (grid.data >= g('block_cost')) | (grid.data < 0)
        pusat = [(z[0], z[1]) for z in zones]
        if self.adapt_sig is not None and self.planner is self.live_planner:   # bangun ulang hanya bila lingkungan berubah
            blok0, pusat0 = self.adapt_sig
            sama_peta = blok0.shape == blok.shape and int((blok0 != blok).sum()) < g('adapt_min_sel')
            sama_orang = len(pusat0) == len(pusat) and all(
                min(np.hypot(px - qx, py - qy) for qx, qy in pusat0) < 0.15 for px, py in pusat) if pusat else not pusat0
            if sama_peta and sama_orang:
                return
        try:
            rm, info = bangun_live(grid, zones, g('block_cost'), g('margin'), **self._params_graf())
        except Exception as e:
            self.get_logger().warn(f'Bangun ulang graf Voronoi dilewati: {e}')
            return
        self.adapt_sig = (blok, pusat)
        planner = self._buat_planner(rm)
        with self.lock:
            planner.set_costmap(Grid.from_msg(self.costmap_msg))
            planner.set_people(zones, g('human_soft_scale'), g('human_soft_weight'))
            self.roadmap, self.planner, self.live_planner, self.graph_sig = rm, planner, planner, None
        self.get_logger().info(f'Graf Voronoi dibangun ulang dari costmap: {len(rm.nodes)} node, {len(rm.edges)} sisi, '
                               f'{info["komponen"]} komponen, {len(zones)} zona orang, {info["waktu_bangun_s"]:.2f} s',
                               throttle_duration_sec=2.0)

    def on_timer(self):
        """Lepas zona orang yang kedaluwarsa; terbitkan graf ke RViz hanya bila yang putus berubah."""
        if self.planner is None:
            return
        g = lambda n: self.get_parameter(n).value
        with self.lock:
            if (self.planner.people and self.people_time is not None and
                    (self.get_clock().now() - self.people_time).nanoseconds * 1e-9 > g('people_timeout')):
                for p in self._semua():
                    p.set_people([])
            pl = self.planner
            sig = (pl.edge_blocked.tobytes(), pl.edge_cut_people.tobytes(), pl.node_cut.tobytes(), id(pl))
            if sig == self.graph_sig or not g('publish_graph'):
                return
            self.graph_sig = sig
            snap = (self.roadmap, pl.k, pl.edge_blocked.copy(), pl.edge_cut_people.copy(), pl.node_cut.copy())
        if self.graph_pub.get_subscription_count() > 0:      # tanpa RViz terbuka: hemat CPU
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
            self.get_logger().warn('Graf Voronoi sedang dibangun (peta baru, sekali saja)...' if self.map_building
                                   else 'Graf Voronoi belum siap (peta belum diterima).')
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
        rec = dict(planner='voronoi_astar', ok=bool(r.ok), alasan=r.reason, total_ms=round(r.t_total_ms, 3),
                   cari_ms=round(r.t_search_ms, 3), expanded=int(r.expanded), panjang_m=round(r.length, 3),
                   start=[round(float(start[0]), 3), round(float(start[1]), 3)],
                   goal=[round(float(goal[0]), 3), round(float(goal[1]), 3)],
                   node=int(len(self.roadmap.nodes)), sisi=int(len(self.roadmap.edges)),
                   orang=n_orang, sisi_putus_orang=n_cut_p, sisi_putus_costmap=n_cut_c)
        self.stats_pub.publish(String(data=json.dumps(rec)))
        if self.csv_path:
            with open(self.csv_path, 'a') as f:
                f.write(f'{time.time():.3f},voronoi_astar,{int(r.ok)},"{r.reason}",{r.t_total_ms:.3f},'
                        f'{r.t_search_ms:.3f},{r.expanded},{r.length:.3f},{start[0]:.3f},{start[1]:.3f},'
                        f'{goal[0]:.3f},{goal[1]:.3f},{len(self.roadmap.nodes)},{len(self.roadmap.edges)},{n_orang},{n_cut_p},{n_cut_c}\n')


def main(args=None):
    rclpy.init(args=args)
    node = VoronoiPlannerNode()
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
