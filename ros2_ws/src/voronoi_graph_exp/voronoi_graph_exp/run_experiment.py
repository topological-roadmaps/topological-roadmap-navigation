#!/usr/bin/env python3
"""
Pelari eksperimen (butuh simulasi + Nav2 sudah berjalan, domain ROS yang sama).

Dua mode:

  plan   Perbandingan PERENCANAAN saja: pasangan start-goal yang sama dikirim ke semua global planner
         (Voronoi + A* lewat /compute_path_to_pose_voronoi; NavFn A*, Dijkstra, SmacPlanner2D, Theta* lewat
         /compute_path_to_pose + planner_id). Robot tidak bergerak. Metrik: waktu perencanaan (dari hasil
         aksi), panjang jalur, clearance minimum terhadap peta statis, total belokan.
         ros2 run voronoi_graph_exp run_experiment plan --pairs 30 --out hasil/plan_bench.csv

  legs   Navigasi NYATA berurutan: robot berjalan melewati deretan waypoint yang sama untuk setiap kombinasi
         (planner x controller). Metrik per ruas: berhasil, waktu (waktu simulasi), panjang tempuh (odom),
         jarak minimum ke rintangan (lidar), kecepatan rata-rata.
         ros2 run voronoi_graph_exp run_experiment legs --tag voronoi_mppi --waypoints 8 --out hasil/legs.csv
"""
import argparse
import csv
import math
import os
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from gazebo_msgs.srv import GetEntityState
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

from .graph_planner import Grid, clearance_map, path_metrics

STATUS = {GoalStatus.STATUS_SUCCEEDED: 'berhasil', GoalStatus.STATUS_ABORTED: 'dibatalkan_nav2',
          GoalStatus.STATUS_CANCELED: 'timeout'}
NAV2_PLANNERS = [('NavFn_A*', 'GridBased'), ('Dijkstra', 'Dijkstra'), ('SmacPlanner2D', 'SmacPlanner2D'),
                 ('Theta*', 'ThetaStar')]


def yaw_quat(yaw):
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def make_pose(node, x, y, yaw=0.0):
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.header.stamp = node.get_clock().now().to_msg()
    p.pose.position.x, p.pose.position.y = float(x), float(y)
    p.pose.orientation.z, p.pose.orientation.w = yaw_quat(yaw)
    return p


class Runner(Node):
    def __init__(self):
        super().__init__('run_experiment', parameter_overrides=[
            rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
        self.tf_buffer = Buffer()
        self.tf = TransformListener(self.tf_buffer, self)
        self.odom_xy = None
        self.dist = 0.0
        self.min_range = math.inf
        self.create_subscription(Odometry, '/odom', self.on_odom, 20)
        self.create_subscription(LaserScan, '/scan_filtered', self.on_scan, qos_profile_sensor_data)
        # Jarak robot-manusia dari data kebenaran Gazebo (butuh dunia dengan orang: sim_house orang:=N)
        self.get_state = self.create_client(GetEntityState, '/gazebo/get_entity_state')
        self.pos = {}
        self.min_person = math.inf
        self._busy = set()
        self.create_timer(0.1, self._sample_people)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.plan_std = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')
        self.plan_vor = ActionClient(self, ComputePathToPose, 'compute_path_to_pose_voronoi')

    def _sample_people(self):
        if not self.get_state.service_is_ready():
            return
        for nm in ('guide_robot', 'proxy_orang_1', 'proxy_orang_2'):
            if nm in self._busy:
                continue
            self._busy.add(nm)
            self.get_state.call_async(GetEntityState.Request(name=nm)).add_done_callback(
                lambda f, n=nm: self._got(n, f))

    def _got(self, nm, fut):
        self._busy.discard(nm)
        r = fut.result()
        if r is None or not r.success:
            self.pos.pop(nm, None)
            return
        self.pos[nm] = np.array([r.state.pose.position.x, r.state.pose.position.y])
        if nm != 'guide_robot' and 'guide_robot' in self.pos:
            self.min_person = min(self.min_person, float(np.hypot(*(self.pos[nm] - self.pos['guide_robot']))))

    def on_odom(self, m):
        p = np.array([m.pose.pose.position.x, m.pose.pose.position.y])
        if self.odom_xy is not None:
            d = float(np.hypot(*(p - self.odom_xy)))
            if d < 0.5:
                self.dist += d
        self.odom_xy = p

    def on_scan(self, m):
        r = np.asarray(m.ranges, dtype=np.float64)
        r = r[np.isfinite(r) & (r >= max(m.range_min, 0.12))]
        if len(r):
            self.min_range = min(self.min_range, float(r.min()))

    def spin_for(self, sec):
        end = time.time() + sec
        while time.time() < end and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait_until(self, fut, timeout_wall):
        end = time.time() + timeout_wall
        while not fut.done() and time.time() < end and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
        return fut.done()

    def robot_xy(self):
        for _ in range(100):
            try:
                t = self.tf_buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time())
                return np.array([t.transform.translation.x, t.transform.translation.y])
            except Exception:
                self.spin_for(0.1)
        return None

    # ------------------------------------------------------------------ perencanaan saja
    def plan_once(self, client, start, goal, planner_id=''):
        goal_msg = ComputePathToPose.Goal()
        goal_msg.goal = make_pose(self, goal[0], goal[1])
        goal_msg.start = make_pose(self, start[0], start[1])
        goal_msg.use_start = True
        goal_msg.planner_id = planner_id
        t0 = time.perf_counter()                                   # jam dinding: tidak ikut jam simulasi (10 Hz)
        fut = client.send_goal_async(goal_msg)
        if not self.wait_until(fut, 10):
            return None
        gh = fut.result()
        if not gh.accepted:
            return None
        rf = gh.get_result_async()
        if not self.wait_until(rf, 30):
            return None
        res = rf.result()
        if res.status != GoalStatus.STATUS_SUCCEEDED or len(res.result.path.poses) < 2:
            return None
        latency_ms = (time.perf_counter() - t0) * 1e3
        pts = np.array([[p.pose.position.x, p.pose.position.y] for p in res.result.path.poses])
        pt = res.result.planning_time                              # waktu versi server (tidak andal di sim time)
        return pts, latency_ms, (pt.sec + pt.nanosec * 1e-9) * 1e3

    # ------------------------------------------------------------------ navigasi nyata
    def navigate(self, goal_xy, yaw, timeout_sim):
        self.dist, self.min_range, self.min_person = 0.0, math.inf, math.inf
        start_xy = self.robot_xy()
        g = NavigateToPose.Goal()
        g.pose = make_pose(self, goal_xy[0], goal_xy[1], yaw)
        t0 = self.get_clock().now()
        fut = self.nav.send_goal_async(g)
        if not self.wait_until(fut, 15) or not fut.result().accepted:
            return dict(status='ditolak', sukses=0, waktu_s=0.0, tempuh_m=0.0, jarak_min_rintangan_m=math.nan)
        gh = fut.result()
        rf = gh.get_result_async()
        status = None
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
            if rf.done():
                status = rf.result().status
                break
            if (self.get_clock().now() - t0).nanoseconds * 1e-9 > timeout_sim:
                cf = gh.cancel_goal_async()
                self.wait_until(cf, 5)
                self.wait_until(rf, 10)
                status = GoalStatus.STATUS_CANCELED
                break
        dt = (self.get_clock().now() - t0).nanoseconds * 1e-9
        end_xy = self.robot_xy()
        err = float(np.hypot(*(end_xy - goal_xy))) if end_xy is not None else math.nan
        ok = int(status == GoalStatus.STATUS_SUCCEEDED)
        return dict(status=STATUS.get(status, str(status)), sukses=ok, waktu_s=round(dt, 2),
                    tempuh_m=round(self.dist, 3), jarak_min_rintangan_m=round(self.min_range, 3),
                    galat_akhir_m=round(err, 3),
                    jarak_min_manusia_m=round(self.min_person, 3) if math.isfinite(self.min_person) else math.nan,
                    kontak_manusia=int(self.min_person < 0.27 + 0.19) if math.isfinite(self.min_person) else math.nan, kec_rata2_mps=round(self.dist / dt, 3) if dt > 0 else 0.0,
                    lurus_m=round(float(np.hypot(*(goal_xy - start_xy))), 2) if start_xy is not None else math.nan)


# ======================================================================================
def static_world(map_yaml):
    grid = Grid.from_yaml(map_yaml)
    clr = clearance_map(grid.data != 0, grid.res, 1.2)
    return grid, clr


def pick_waypoints(grid, n, seed, min_clearance=0.8):
    """Waypoint tetap dan dapat diulang: titik di area LAPANG (clearance >= 0,8 m), tersebar (farthest-point
    sampling), dimulai dari spawn. Selalu memakai roadmap DBL-GNG tetap (700 node, seed 1) sebagai sumber titik yang
    pasti terjangkau, TIDAK bergantung pada jumlah node planner yang sedang diuji, supaya hasil antar
    konfigurasi dan antar ukuran roadmap memakai waypoint yang sama."""
    # Sumber titik = roadmap DBL-GNG 700 node (paket dbl_gng_planner, tidak diubah): waypoint IDENTIK dengan eksperimen DBL-GNG,
    # jadi hasil kedua eksperimen bisa dibandingkan langsung.
    from dbl_gng_planner.graph_planner import build_roadmap
    rm = build_roadmap(grid, max_nodes=700, sample_step=0.15, seed=1)
    clr = clearance_map(grid.data != 0, grid.res, max(1.2, min_clearance + 0.2))
    c, r = grid.to_cells(rm.nodes)
    nodes = rm.nodes[clr[r, c] >= min_clearance]
    cur = int(np.argmin(np.hypot(*(nodes - np.array([0.0, 0.0])).T)))
    chosen = [cur]
    rng = np.random.default_rng(seed)
    d = np.hypot(*(nodes - nodes[cur]).T)
    for _ in range(n - 1):
        cand = np.argsort(-d)[:max(3, len(nodes) // 40)]
        nxt = int(rng.choice(cand))
        chosen.append(nxt)
        d = np.minimum(d, np.hypot(*(nodes - nodes[nxt]).T))
    return nodes[chosen]


def cmd_plan(a, node):
    grid, clr = static_world(a.map)
    rng = np.random.default_rng(a.seed)
    rows, cols = np.nonzero((clr >= 0.45) & (grid.data == 0))
    pts = grid.to_world(cols, rows)
    pairs = []
    while len(pairs) < a.pairs:
        p, q = pts[rng.integers(len(pts))], pts[rng.integers(len(pts))]
        if np.hypot(*(p - q)) >= a.min_dist:
            pairs.append((p, q))
    for c in (node.plan_std, node.plan_vor):
        if not c.wait_for_server(timeout_sec=30):
            raise SystemExit('server aksi planner tidak ditemukan; apakah nav2_house.launch.py planner:=voronoi sudah jalan?')
    rows_out = []
    for i, (s, g) in enumerate(pairs):
        jobs = [('Voronoi+A*', node.plan_vor, '')] + [(n, node.plan_std, pid) for n, pid in NAV2_PLANNERS]
        for name, client, pid in jobs:
            r = node.plan_once(client, s, g, pid)
            row = dict(pasangan=i, planner=name, sx=round(s[0], 2), sy=round(s[1], 2), gx=round(g[0], 2),
                       gy=round(g[1], 2), lurus_m=round(float(np.hypot(*(g - s))), 2), sukses=int(r is not None))
            if r is not None:
                path, ms, server_ms = r
                m = path_metrics(path, clr, grid)
                row.update(latensi_ms=round(ms, 2), waktu_server_ms=round(server_ms, 2), panjang_m=round(m['panjang_m'], 3),
                           clearance_min_m=round(m['clearance_min_m'], 3),
                           clearance_rata2_m=round(m['clearance_rata2_m'], 3),
                           belok_total_rad=round(m['belok_total_rad'], 3), belok_maks_rad=round(m['belok_maks_rad'], 3))
            rows_out.append(row)
        print(f'pasangan {i + 1}/{len(pairs)} selesai', flush=True)
    write_csv(a.out, rows_out)
    summarize_plan(rows_out)


def summarize_plan(rows):
    print('\nRINGKASAN PERENCANAAN (rata-rata pada pasangan yang berhasil)')
    print(f"{'planner':<15}{'sukses':>8}{'latensi ms':>12}{'panjang m':>11}{'clearance min':>15}{'belok rad':>11}")
    for name in dict.fromkeys(r['planner'] for r in rows):
        rs = [r for r in rows if r['planner'] == name]
        ok = [r for r in rs if r['sukses']]
        if not ok:
            print(f'{name:<15}{0:>5}/{len(rs)}')
            continue
        f = lambda k: np.mean([r[k] for r in ok])
        print(f"{name:<15}{len(ok):>5}/{len(rs):<2}{f('latensi_ms'):>12.1f}{f('panjang_m'):>11.2f}"
              f"{f('clearance_min_m'):>15.2f}{f('belok_total_rad'):>11.2f}")


def cmd_legs(a, node):
    grid, _ = static_world(a.map)
    wps = pick_waypoints(grid, a.waypoints, a.seed)
    if not node.nav.wait_for_server(timeout_sec=60):
        raise SystemExit('navigate_to_pose tidak ditemukan; apakah Nav2 sudah jalan?')
    node.spin_for(2.0)
    rows = []
    prev = node.robot_xy()
    for i, wp in enumerate(wps[1:], start=1):
        yaw = math.atan2(wp[1] - prev[1], wp[0] - prev[0])
        res = node.navigate(wp, yaw, timeout_sim=a.timeout)
        row = dict(tag=a.tag, ruas=i, sx=round(prev[0], 2), sy=round(prev[1], 2), gx=round(wp[0], 2), gy=round(wp[1], 2))
        row.update(res)
        rows.append(row)
        print(f"[{a.tag}] ruas {i}/{len(wps) - 1}: {res['status']}, {res['waktu_s']} s, {res['tempuh_m']} m, "
              f"jarak min rintangan {res['jarak_min_rintangan_m']} m, jarak min manusia {res.get('jarak_min_manusia_m')} m",
              flush=True)
        node.spin_for(1.0)
        prev = node.robot_xy() if node.robot_xy() is not None else wp
    write_csv(a.out, rows, append=True)
    ok = [r for r in rows if r['sukses']]
    print(f"\n[{a.tag}] berhasil {len(ok)}/{len(rows)} ruas")


def write_csv(path, rows, append=False):
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    keys = list(dict.fromkeys(k for r in rows for k in r))
    exists = append and os.path.exists(path)
    if exists:
        with open(path) as f:
            old = next(csv.reader(f))
        keys = old + [k for k in keys if k not in old]
    with open(path, 'a' if exists else 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=keys, extrasaction='ignore')
        if not exists:
            w.writeheader()
        w.writerows(rows)


def main(args=None):
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest='cmd', required=True)
    for name in ('plan', 'legs'):
        s = sub.add_parser(name)
        s.add_argument('--map', default=os.path.join(
            os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'maps', 'aws_house.yaml'))
        s.add_argument('--out', required=True)
        s.add_argument('--seed', type=int, default=1)
    sub.choices['plan'].add_argument('--pairs', type=int, default=30)
    sub.choices['plan'].add_argument('--min-dist', type=float, default=6.0)
    sub.choices['legs'].add_argument('--tag', required=True)
    sub.choices['legs'].add_argument('--waypoints', type=int, default=8)
    sub.choices['legs'].add_argument('--timeout', type=float, default=150.0, help='detik waktu simulasi per ruas')
    a, _ = ap.parse_known_args(args)

    rclpy.init()
    node = Runner()
    try:
        {'plan': cmd_plan, 'legs': cmd_legs}[a.cmd](a, node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
