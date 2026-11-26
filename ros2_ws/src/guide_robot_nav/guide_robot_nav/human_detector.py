#!/usr/bin/env python3
"""
Node deteksi dan pelacakan manusia berbasis LiDAR 2D + TF2 Tracking (Frame 'odom').

Fitur Utama:
1. Klasterisasi koordinat polar LiDAR 2D (/scan) menjadi kandidat objek silindris.
2. Transformasi koordinat kandidat klaster dari sensor frame (base_scan) ke frame tetap (odom)
   menggunakan TF2 buffer pada timestamp scan yang tepat.
3. Pelacakan multi-objek (Nearest Neighbor Tracker) pada frame 'odom' sehingga pergerakan
   robot tidak mendistorsi pelacakan posisi dan kecepatan objek.
4. Estimasi vektor kecepatan (vx, vy) nyata berbasis beda posisi dalam frame 'odom'
   dilengkapi jendela waktu diferensiasi untuk meredam derau sensor.
5. Klasifikasi status objek:
   - STATIONARY (kecepatan < moving_speed_threshold): diterbitkan dengan velocity=(0, 0)
     sehingga SocialLayer membentuk zona sirkular personal space tanpa distorsi.
   - MOVING (kecepatan >= moving_speed_threshold): diterbitkan dengan velocity=(vx, vy)
     sehingga SocialLayer membentuk elips dinamis ke depan dan aturan berpapasan (passing rule).
6. Manusia diam TETAP diterbitkan ke topik /people (tidak terfilter keluar).
"""
import math
from collections import deque

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Point
from people_msgs.msg import People, Person
from tf2_ros import Buffer, TransformListener


class Track:
    def __init__(self, track_id, x, y, stamp):
        self.id = track_id
        self.x = x
        self.y = y
        self.last_stamp = stamp
        self.missed = 0
        self.vx = 0.0
        self.vy = 0.0
        self.speed = 0.0
        self.is_moving = False
        self.last_moving_stamp = None   # waktu terakhir track terdeteksi bergerak
        self.moving_since = None        # awal rangkaian kecepatan >= ambang (untuk konfirmasi gerak)
        self.below_since = None         # awal kecepatan < ambang (toleransi dip sesaat saat orang berbelok)

        # Riwayat posisi untuk estimasi kecepatan dan perpindahan: (stamp, x, y)
        self.history = deque()
        self.history.append((stamp, x, y))

    def update(self, x, y, stamp, window_sec, moving_thresh=0.18, min_window=0.50, confirm_sec=0.0):
        self.x = x
        self.y = y
        self.last_stamp = stamp
        self.missed = 0
        self.history.append((stamp, x, y))

        # Batasi panjang riwayat dalam durasi window_sec
        while self.history and (stamp - self.history[0][0]) > window_sec:
            self.history.popleft()

        # Estimasi kecepatan dengan beda posisi jendela waktu (meredam jitter LiDAR pada 5Hz)
        vx, vy, speed = self._compute_window_velocity(min_window)
        self.speed = speed
        # Konfirmasi gerak: lompatan sesaat (pelacak berpindah antar kaki kursi/meja, pasangan kaki yang
        # bergabung-terpisah) hanya terjadi 1-2 scan; orang yang benar-benar berjalan melewati ambang terus-menerus.
        if speed >= moving_thresh:
            self.below_since = None
            if self.moving_since is None:
                self.moving_since = stamp
        else:
            if self.below_since is None:
                self.below_since = stamp
            elif stamp - self.below_since > 0.4:          # dip < 0.4 s (orang berbelok) tidak mereset
                self.moving_since = None
        confirmed = (speed >= moving_thresh and self.moving_since is not None
                     and (stamp - self.moving_since) >= confirm_sec)
        if confirmed:
            self.is_moving = True
            self.last_moving_stamp = stamp
            self.vx = vx
            self.vy = vy
        else:
            self.is_moving = False
            self.vx = 0.0
            self.vy = 0.0

    def _compute_window_velocity(self, min_window):
        """Hitung kecepatan dari pergeseran posisi dalam jendela waktu min_window detik."""
        if len(self.history) < 2:
            return 0.0, 0.0, 0.0

        latest_t, latest_x, latest_y = self.history[-1]
        target_t = latest_t - min_window

        # Cari titik acuan terlama yang masih dalam jendela min_window
        ref_entry = self.history[0]
        for entry in self.history:
            if entry[0] >= target_t:
                ref_entry = entry
                break

        dt = latest_t - ref_entry[0]
        if dt < 0.20:  # Data riwayat minimal 1-2 interval scan 5Hz (0.2s)
            return 0.0, 0.0, 0.0

        vx = (latest_x - ref_entry[1]) / dt
        vy = (latest_y - ref_entry[2]) / dt
        speed = math.hypot(vx, vy)
        return vx, vy, speed

    def displacement(self):
        """Total pergeseran posisi net dari awal riwayat."""
        if not self.history:
            return 0.0
        ox, oy = self.history[0][1], self.history[0][2]
        return math.hypot(self.x - ox, self.y - oy)

    def path_length(self):
        """Panjang kumulatif lintasan."""
        total = 0.0
        pts = list(self.history)
        for i in range(1, len(pts)):
            total += math.hypot(pts[i][1] - pts[i - 1][1], pts[i][2] - pts[i - 1][2])
        return total

    def age(self):
        """Durasi waktu sejak pertama kali terdeteksi."""
        if not self.history:
            return 0.0
        return self.last_stamp - self.history[0][0]


class HumanDetector(Node):
    def __init__(self):
        super().__init__('human_detector')

        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('people_topic', '/people')
        self.declare_parameter('target_frame', 'odom')
        self.declare_parameter('cluster_gap', 0.15)
        self.declare_parameter('min_cluster_points', 3)
        self.declare_parameter('min_width', 0.15)
        self.declare_parameter('max_width', 0.55)
        self.declare_parameter('max_range', 6.0)
        self.declare_parameter('match_distance', 0.40)
        self.declare_parameter('max_missed', 8)
        self.declare_parameter('min_track_age_sec', 0.3)
        self.declare_parameter('motion_window_sec', 1.5)
        self.declare_parameter('moving_speed_threshold', 0.15)
        self.declare_parameter('max_track_speed', 1.5)
        # Di robot real kaki meja/kursi lolos filter lebar klaster. Default: hanya publikasikan
        # track yang BERGERAK atau baru bergerak dalam `linger_sec` terakhir (orang yang berhenti
        # sebentar tetap dihormati; perabot diam tidak pernah dianggap orang).
        self.declare_parameter('publish_static_tracks', False)
        self.declare_parameter('linger_sec', 5.0)
        self.declare_parameter('edge_margin', 0.10)       # klaster harus >= ini lebih dekat dari tetangganya
        self.declare_parameter('leg_pair_distance', 0.45) # dua kaki berjarak < ini = satu orang
        # Perabot (kaki kursi/meja) ada di peta statis karena peta dibuat dari lidar setinggi yang sama:
        # klaster yang berada <= map_filter_radius dari sel rintangan peta dibuang sebelum digabung/dilacak.
        self.declare_parameter('map_filter', True)
        self.declare_parameter('map_topic', '/map')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('map_filter_radius', 0.15)
        self.declare_parameter('moving_confirm_sec', 0.6)  # kecepatan harus >= ambang terus-menerus selama ini

        scan_topic = self.get_parameter('scan_topic').value
        people_topic = self.get_parameter('people_topic').value
        self.target_frame = self.get_parameter('target_frame').value

        # TF2 Buffer dan Listener
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.near_occ = None            # mask sel dekat rintangan peta (None = belum ada peta -> filter nonaktif)
        self.map_origin = (0.0, 0.0)
        self.map_res = 0.05
        self.map_rejected = 0
        self.create_subscription(
            OccupancyGrid, self.get_parameter('map_topic').value, self.map_callback,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE))
        self.sub = self.create_subscription(LaserScan, scan_topic, self.scan_callback, 10)
        self.pub = self.create_publisher(People, people_topic, 10)

        self.tracks = []
        self.next_id = 0
        self.last_log_sec = 0.0
        self.exact_tf_count = 0
        self.fallback_tf_count = 0

        self.get_logger().info(
            f'human_detector aktif (TF target: {self.target_frame}): '
            f'baca {scan_topic}, publish ke {people_topic}')

    def map_callback(self, msg: OccupancyGrid):
        """Bangun mask 'dekat rintangan peta' (radius map_filter_radius) sekali per peta."""
        res = msg.info.resolution
        occ = np.asarray(msg.data, dtype=np.int8).reshape(msg.info.height, msg.info.width) >= 65
        r = int(math.ceil(self.get_parameter('map_filter_radius').value / res))
        h, w = occ.shape
        pad = np.pad(occ, r, constant_values=False)
        near = occ.copy()
        for dy in range(-r, r + 1):
            for dx in range(-r, r + 1):
                if (dy or dx) and dy * dy + dx * dx <= r * r:
                    near |= pad[r + dy:r + dy + h, r + dx:r + dx + w]
        self.near_occ = near
        self.map_res = res
        self.map_origin = (msg.info.origin.position.x, msg.info.origin.position.y)
        self.get_logger().info(f'peta statis diterima: {int(occ.sum())} sel rintangan, filter perabot aktif')

    def _near_map(self, mx, my):
        c = int((mx - self.map_origin[0]) / self.map_res)
        r = int((my - self.map_origin[1]) / self.map_res)
        h, w = self.near_occ.shape
        return 0 <= c < w and 0 <= r < h and bool(self.near_occ[r, c])

    def scan_callback(self, scan: LaserScan):
        gap = self.get_parameter('cluster_gap').value
        min_pts = self.get_parameter('min_cluster_points').value
        min_w = self.get_parameter('min_width').value
        max_w = self.get_parameter('max_width').value
        max_range = self.get_parameter('max_range').value
        match_dist = self.get_parameter('match_distance').value
        max_missed = self.get_parameter('max_missed').value
        min_age = self.get_parameter('min_track_age_sec').value
        window_sec = self.get_parameter('motion_window_sec').value
        moving_speed_thresh = self.get_parameter('moving_speed_threshold').value
        max_track_speed = self.get_parameter('max_track_speed').value
        publish_static = self.get_parameter('publish_static_tracks').value
        linger_sec = self.get_parameter('linger_sec').value
        edge_margin = self.get_parameter('edge_margin').value
        leg_pair_dist = self.get_parameter('leg_pair_distance').value
        confirm_sec = self.get_parameter('moving_confirm_sec').value
        use_map = self.get_parameter('map_filter').value and self.near_occ is not None

        stamp = scan.header.stamp.sec + scan.header.stamp.nanosec * 1e-9

        # 1. Lookup TF2 transform dari frame laser ke target_frame ('odom')
        # Coba stamp scan terlebih dahulu; jika terjadi extrapolation sesaat di simulator,
        # fallback ke transform terbaru (Time()) agar tidak ada scan yang terbuang.
        try:
            tf_msg = self.tf_buffer.lookup_transform(
                self.target_frame,
                scan.header.frame_id,
                scan.header.stamp
            )
            self.exact_tf_count += 1
        except Exception:
            try:
                tf_msg = self.tf_buffer.lookup_transform(
                    self.target_frame,
                    scan.header.frame_id,
                    rclpy.time.Time()
                )
                self.fallback_tf_count += 1
            except Exception as ex:
                self.get_logger().debug(
                    f'TF lookup {scan.header.frame_id}->{self.target_frame} belum tersedia: {ex}')
                return

        # Ekstrak komponen 2D dari transformasi
        tx = tf_msg.transform.translation.x
        ty = tf_msg.transform.translation.y
        rx = tf_msg.transform.rotation.x
        ry = tf_msg.transform.rotation.y
        rz = tf_msg.transform.rotation.z
        rw = tf_msg.transform.rotation.w
        siny_cosp = 2.0 * (rw * rz + rx * ry)
        cosy_cosp = 1.0 - 2.0 * (ry * ry + rz * rz)
        yaw = math.atan2(siny_cosp, cosy_cosp)
        cos_yaw = math.cos(yaw)
        sin_yaw = math.sin(yaw)

        # Transformasi odom -> map (dari AMCL) untuk filter perabot; tanpa itu filter dilewati
        m_tx = m_ty = m_cos = m_sin = None
        if use_map:
            try:
                mt = self.tf_buffer.lookup_transform(
                    self.get_parameter('map_frame').value, self.target_frame, rclpy.time.Time())
                q = mt.transform.rotation
                myaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
                m_tx, m_ty = mt.transform.translation.x, mt.transform.translation.y
                m_cos, m_sin = math.cos(myaw), math.sin(myaw)
            except Exception:
                m_tx = None

        # 2. Konversi polar LaserScan ke kartesian 2D lokal laser (indeks sinar disimpan)
        rng = scan.ranges
        n_rays = len(rng)

        def valid(k):
            r = rng[k]
            return scan.range_min < r < min(scan.range_max, max_range)

        points = []  # (idx, x, y, r)
        for k in range(n_rays):
            if valid(k):
                a = scan.angle_min + k * scan.angle_increment
                r = rng[k]
                points.append((k, r * math.cos(a), r * math.sin(a), r))

        # 3. Klasterisasi berbasis jarak Euclidean antar-titik bersebelahan
        clusters = []
        current = []
        for p in points:
            if current and math.hypot(p[1] - current[-1][1], p[2] - current[-1][2]) > gap:
                clusters.append(current)
                current = []
            current.append(p)
        if current:
            clusters.append(current)

        def neighbor_range(start, step):
            """Jarak sinar valid terdekat di luar klaster (maks 3 sinar); None = kosong/jauh."""
            k = start
            for _ in range(3):
                k += step
                if k < 0 or k >= n_rays:
                    return None
                r = rng[k]
                if r != r or math.isinf(r) or r >= scan.range_max:   # NaN/inf = tidak ada pantulan
                    continue
                if r <= scan.range_min:
                    continue
                return r
            return None

        # 4. Saring klaster: ukuran tubuh/kaki + harus BERDIRI DI DEPAN latar (kedua sisi lebih jauh).
        #    Ini menolak potongan dinding yang "bergerak" karena terpotong bayangan orang.
        local = []
        for cluster in clusters:
            if len(cluster) < min_pts:
                continue
            xs = [p[1] for p in cluster]
            ys = [p[2] for p in cluster]
            width = math.hypot(max(xs) - min(xs), max(ys) - min(ys))
            if not (min_w <= width <= max_w):
                continue
            r_min = min(p[3] for p in cluster)
            left = neighbor_range(cluster[0][0], -1)
            right = neighbor_range(cluster[-1][0], +1)
            if (left is not None and left < r_min + edge_margin) or \
               (right is not None and right < r_min + edge_margin):
                continue
            cxl, cyl = sum(xs) / len(xs), sum(ys) / len(ys)
            if m_tx is not None:
                ox = tx + (cxl * cos_yaw - cyl * sin_yaw)
                oy = ty + (cxl * sin_yaw + cyl * cos_yaw)
                if self._near_map(m_tx + ox * m_cos - oy * m_sin, m_ty + ox * m_sin + oy * m_cos):
                    self.map_rejected += 1                  # perabot/dinding di peta: bukan orang
                    continue
            local.append((cxl, cyl))

        # 4b. Gabungkan pasangan kaki (dua klaster berdekatan) menjadi satu orang
        merged = []
        used = [False] * len(local)
        for a_i in range(len(local)):
            if used[a_i]:
                continue
            best, best_d = None, leg_pair_dist
            for b_i in range(a_i + 1, len(local)):
                if used[b_i]:
                    continue
                d = math.hypot(local[a_i][0] - local[b_i][0], local[a_i][1] - local[b_i][1])
                if d < best_d:
                    best, best_d = b_i, d
            used[a_i] = True
            if best is not None:
                used[best] = True
                merged.append(((local[a_i][0] + local[best][0]) / 2.0,
                               (local[a_i][1] + local[best][1]) / 2.0))
            else:
                merged.append(local[a_i])

        candidates = []
        for cx_local, cy_local in merged:
            # Transformasi centroid ke frame odom
            cx_odom = tx + (cx_local * cos_yaw - cy_local * sin_yaw)
            cy_odom = ty + (cx_local * sin_yaw + cy_local * cos_yaw)
            candidates.append((cx_odom, cy_odom))

        # 5. Pelacakan multi-objek (Nearest Neighbor) dalam frame target (odom)
        unmatched = list(range(len(candidates)))
        for track in self.tracks:
            best_idx = None
            best_dist = match_dist
            dt = max(stamp - track.last_stamp, 1e-3)
            for idx in unmatched:
                cx, cy = candidates[idx]
                d = math.hypot(cx - track.x, cy - track.y)
                # Di frame odom, d merepresentasikan pergeseran spasial fisik murni
                if d < best_dist and (d / dt) <= max_track_speed:
                    best_dist = d
                    best_idx = idx
            if best_idx is not None:
                cx, cy = candidates[best_idx]
                track.update(cx, cy, stamp, window_sec, moving_thresh=moving_speed_thresh,
                             confirm_sec=confirm_sec)
                unmatched.remove(best_idx)
            else:
                track.missed += 1

        # Tambahkan kandidat baru sebagai track baru
        for idx in unmatched:
            cx, cy = candidates[idx]
            self.tracks.append(Track(self.next_id, cx, cy, stamp))
            self.next_id += 1

        # Hapus track yang hilang melebihi batas toleransi
        self.tracks = [t for t in self.tracks if t.missed <= max_missed]

        # 6. Publikasikan manusia terdeteksi ke /people
        people_msg = People()
        people_msg.header.stamp = scan.header.stamp
        people_msg.header.frame_id = self.target_frame  # 'odom'

        count = 0
        for track in self.tracks:
            # Saring noise sesaat: pastikan track sudah stabil (umur >= min_track_age_sec)
            if track.age() < min_age:
                continue
            if not publish_static:
                if track.last_moving_stamp is None or (stamp - track.last_moving_stamp) > linger_sec:
                    continue

            # CATATAN PENTING: Manusia diam TETAP dipublikasikan!
            person = Person()
            person.name = f'person_{track.id}'
            person.position = Point(x=track.x, y=track.y, z=0.0)

            if track.is_moving:
                person.velocity = Point(x=track.vx, y=track.vy, z=0.0)
                person.reliability = 0.95
            else:
                person.velocity = Point(x=0.0, y=0.0, z=0.0)
                person.reliability = 0.90
            if track.missed > 0:
                # Track sedang TIDAK terlihat scan ini (hanya ditahan di posisi terakhir selama linger_sec): beri
                # reliabilitas rendah supaya pemakai yang butuh posisi pasti (mis. pemutus roadmap global planner)
                # bisa mengabaikannya dan graf pulih secepatnya begitu orang menjauh.
                person.reliability = 0.5

            people_msg.people.append(person)
            count += 1

        # Selalu publikasikan (juga saat kosong) agar social layer menghapus orang yang sudah pergi
        self.pub.publish(people_msg)

        # 7. Throttled Logging (setiap 2 detik sekali agar tidak spamming terminal)
        if (stamp - self.last_log_sec) >= 2.0:
            self.last_log_sec = stamp
            if count > 0:
                summary = [
                    f"id={p.name.replace('person_', '')} pos=({p.position.x:.2f},{p.position.y:.2f}) "
                    f"vel=({p.velocity.x:.2f},{p.velocity.y:.2f}) "
                    f"{'[MOVING]' if math.hypot(p.velocity.x, p.velocity.y) > 0.05 else '[STATIONARY]'}"
                    for p in people_msg.people
                ]
                total_tf = self.exact_tf_count + self.fallback_tf_count
                ratio = (self.fallback_tf_count / total_tf * 100.0) if total_tf > 0 else 0.0
                self.get_logger().info(
                    f"Tracking ({self.target_frame}): " + " | ".join(summary) +
                    f" | TF[exact={self.exact_tf_count}, fallback={self.fallback_tf_count}, fb_ratio={ratio:.1f}%]"
                    f" | dibuang filter peta={self.map_rejected}")


def main():
    rclpy.init()
    node = HumanDetector()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
