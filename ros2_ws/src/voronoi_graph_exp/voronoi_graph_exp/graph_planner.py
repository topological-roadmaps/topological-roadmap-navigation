"""
Mesin perencana graf untuk eksperimen Voronoi: Grid, Roadmap, GraphPlanner (A* di graf + biaya costmap + zona orang +
penghalusan shortcut). SALINAN dari dbl_gng_planner.graph_planner tanpa bagian DBL-GNG, supaya A*, biaya sisi, zona
orang, dan penghalusannya IDENTIK dengan eksperimen DBL-GNG: yang berbeda hanya cara graf dibangun (voronoi_graph.py).
Tanpa ROS, hanya numpy (+ PIL untuk membaca .pgm).
"""
import heapq
import math
import os
import time
from dataclasses import dataclass, field

import numpy as np


# ======================================================================================
# Grid (peta statis dan costmap memakai kelas yang sama)
# ======================================================================================
class Grid:
    """Grid 2D gaya nav_msgs/OccupancyGrid: data[baris, kolom], baris 0 = y terkecil.
    Nilai: 0 bebas, 1..99 biaya, 100 rintangan, -1 tak diketahui."""

    def __init__(self, data, resolution, origin_xy):
        self.data = np.asarray(data)
        self.res = float(resolution)
        self.ox, self.oy = float(origin_xy[0]), float(origin_xy[1])
        self.h, self.w = self.data.shape

    @classmethod
    def from_yaml(cls, yaml_path):
        import yaml
        from PIL import Image
        with open(yaml_path) as f:
            cfg = yaml.safe_load(f)
        img = cfg['image']
        if not os.path.isabs(img):
            img = os.path.join(os.path.dirname(os.path.abspath(yaml_path)), img)
        px = np.array(Image.open(img).convert('L'), dtype=np.float64)
        p = (255.0 - px) / 255.0 if int(cfg.get('negate', 0)) == 0 else px / 255.0
        occ = np.full(px.shape, -1, dtype=np.int8)
        occ[p < float(cfg.get('free_thresh', 0.196))] = 0
        occ[p > float(cfg.get('occupied_thresh', 0.65))] = 100
        return cls(occ[::-1].copy(), float(cfg['resolution']), cfg['origin'][:2])

    @classmethod
    def from_msg(cls, msg):
        info = msg.info
        try:                                       # array('b') dari rclpy: tanpa menyalin lewat objek Python satu per satu
            data = np.frombuffer(msg.data, dtype=np.int8).reshape(info.height, info.width).copy()
        except (TypeError, ValueError):
            data = np.asarray(msg.data, dtype=np.int8).reshape(info.height, info.width)
        return cls(data, info.resolution, (info.origin.position.x, info.origin.position.y))

    def geometry_key(self):
        return (self.w, self.h, round(self.res, 6), round(self.ox, 4), round(self.oy, 4))

    def to_cells(self, xy):
        xy = np.asarray(xy, dtype=np.float64)
        return (np.floor((xy[..., 0] - self.ox) / self.res).astype(int),
                np.floor((xy[..., 1] - self.oy) / self.res).astype(int))

    def to_world(self, col, row):
        return np.stack([self.ox + (np.asarray(col) + 0.5) * self.res,
                         self.oy + (np.asarray(row) + 0.5) * self.res], axis=-1)

    def sample(self, xy, outside=100.0, unknown=0.0):
        """Nilai grid di titik dunia xy (N,2). Luar peta = outside, sel -1 = unknown."""
        c, r = self.to_cells(xy)
        inside = (c >= 0) & (c < self.w) & (r >= 0) & (r < self.h)
        v = np.full(c.shape, outside, dtype=np.float64)
        vv = self.data[np.clip(r, 0, self.h - 1), np.clip(c, 0, self.w - 1)].astype(np.float64)
        vv[vv < 0] = unknown
        v[inside] = vv[inside]
        return v


def clearance_map(blocked, res, max_m=1.2):
    """Jarak (m) tiap sel ke sel 'blocked' terdekat, dipotong di max_m. Luar peta dianggap blocked."""
    r = int(math.ceil(max_m / res))
    h, w = blocked.shape
    pad = np.pad(blocked, r, constant_values=True)
    offs = sorted(((dy, dx) for dy in range(-r, r + 1) for dx in range(-r, r + 1)
                   if dy * dy + dx * dx <= r * r), key=lambda o: o[0] ** 2 + o[1] ** 2)
    dist = np.full((h, w), max_m)
    done = np.zeros((h, w), dtype=bool)
    for dy, dx in offs:
        new = pad[r + dy:r + dy + h, r + dx:r + dx + w] & ~done
        if new.any():
            dist[new] = math.hypot(dy, dx) * res
            done |= new
            if done.all():
                break
    return dist


def segment_samples(p, q, step):
    length = float(np.hypot(*(np.asarray(q) - np.asarray(p))))
    n = max(2, int(math.ceil(length / step)) + 1)
    t = np.linspace(0.0, 1.0, n)[:, None]
    return np.asarray(p)[None, :] + (np.asarray(q) - np.asarray(p))[None, :] * t, length


# ======================================================================================
# Roadmap (graf simpul + sisi)
# ======================================================================================
@dataclass
class Roadmap:
    nodes: np.ndarray                # (K, 2) meter, frame peta
    edges: np.ndarray                # (E, 2), i < j
    r_safe: float
    meta: dict = field(default_factory=dict)

    def save(self, path):
        np.savez_compressed(path, nodes=self.nodes, edges=self.edges, r_safe=self.r_safe,
                            meta=np.array(repr(self.meta)))

    @classmethod
    def load(cls, path):
        z = np.load(path, allow_pickle=False)
        return cls(z['nodes'], z['edges'], float(z['r_safe']), {'dimuat_dari': os.path.basename(path)})


def _components(k, edges):
    par = list(range(k))

    def find(a):
        while par[a] != a:
            par[a] = par[par[a]]
            a = par[a]
        return a
    for a, b in edges:
        par[find(int(a))] = find(int(b))
    return np.array([find(i) for i in range(k)])


def _edges_min_clearance(nodes, edges, clr, grid):
    """Clearance minimum sepanjang tiap sisi (vektor, tanpa loop per sisi)."""
    if len(edges) == 0:
        return np.empty(0)
    a, b = nodes[edges[:, 0]], nodes[edges[:, 1]]
    ln = np.hypot(*(b - a).T)
    n = np.maximum(2, np.ceil(ln / (grid.res * 0.5)).astype(int) + 1)
    starts = np.concatenate(([0], np.cumsum(n)[:-1]))
    eid = np.repeat(np.arange(len(edges)), n)
    t = (np.arange(n.sum()) - np.repeat(starts, n)) / np.repeat(n - 1, n)
    pts = a[eid] + (b[eid] - a[eid]) * t[:, None]
    c, r = grid.to_cells(pts)
    inside = (c >= 0) & (c < grid.w) & (r >= 0) & (r < grid.h)
    v = np.zeros(len(pts))
    v[inside] = clr[r[inside], c[inside]]
    return np.minimum.reduceat(v, starts)


# ======================================================================================
# Perencana: A* di graf
# ======================================================================================
@dataclass
class PlanResult:
    ok: bool
    reason: str = ''
    path: np.ndarray = None          # (P, 2) jalur halus, sudah di-resample
    raw_path: np.ndarray = None      # (Q, 2) titik node sebelum dihaluskan
    length: float = 0.0
    expanded: int = 0
    t_search_ms: float = 0.0
    t_total_ms: float = 0.0


def zona_orang(x, y, vx, vy, radius=0.55, front_gain=1.5, min_speed=0.10):
    """Zona potong satu orang: elips yang memanjang ke arah gerak. Mengembalikan (x, y, cos, sin, a_depan, a_samping).
    radius = badan orang + jari-jari robot + sedikit margin; makin cepat orang berjalan, makin jauh ke depan."""
    sp = math.hypot(vx, vy)
    yaw = math.atan2(vy, vx) if sp >= min_speed else 0.0
    ext = 1.0 + front_gain * min(sp / 1.0, 1.0) if sp >= min_speed else 1.0
    return (float(x), float(y), math.cos(yaw), math.sin(yaw), radius * ext, radius)


def zona_q(pts, zones):
    """Jarak ternormalisasi elips terkecil dari tiap titik (N,2) ke semua zona; < 1 berarti di dalam zona."""
    q = np.full(len(pts), np.inf)
    for x, y, c, s, a_dep, a_sam in zones:
        d = pts - (x, y)
        u = d[:, 0] * c + d[:, 1] * s                 # sumbu searah gerak
        v = -d[:, 0] * s + d[:, 1] * c
        a = np.where(u >= 0.0, a_dep, a_sam)           # di belakang orang: tidak memanjang
        q = np.minimum(q, np.hypot(u / a, v / a_sam))
    return q


class GraphPlanner:
    def __init__(self, roadmap, block_cost=99.0, cost_weight=3.0, path_step=0.05,
                 smoothing='shortcut', shortcut_max_cost=45.0, connect_radius=4.0, connect_k=12):
        self.rm = roadmap
        self.nodes = roadmap.nodes
        self.edges = roadmap.edges
        self.k = len(self.nodes)
        self.block_cost = float(block_cost)
        self.cost_weight = float(cost_weight)
        self.path_step = float(path_step)
        self.smoothing = smoothing
        self.shortcut_max_cost = float(shortcut_max_cost)
        self.connect_radius = float(connect_radius)
        self.connect_k = int(connect_k)

        a, b = self.nodes[self.edges[:, 0]], self.nodes[self.edges[:, 1]]
        self.edge_len = np.hypot(*(b - a).T)
        # CSR dua arah
        src = np.concatenate((self.edges[:, 0], self.edges[:, 1]))
        dst = np.concatenate((self.edges[:, 1], self.edges[:, 0]))
        eid = np.concatenate((np.arange(len(self.edges)), np.arange(len(self.edges))))
        o = np.argsort(src, kind='stable')
        self.nbr, self.nbr_eid = dst[o], eid[o]
        self.indptr = np.zeros(self.k + 1, dtype=int)
        np.add.at(self.indptr, src + 1, 1)
        self.indptr = np.cumsum(self.indptr)
        # cache sampel sisi untuk costmap
        self._geom_key = None
        self.edge_blocked = np.zeros(len(self.edges), dtype=bool)
        self.edge_mult = np.ones(len(self.edges))
        # sampel sisi 5 cm untuk zona orang (geometri tetap, dihitung sekali)
        n = np.maximum(2, np.ceil(self.edge_len / 0.05).astype(int) + 1)
        self._ps_start = np.concatenate(([0], np.cumsum(n)[:-1]))
        eid = np.repeat(np.arange(len(self.edges)), n)
        t = (np.arange(n.sum()) - np.repeat(self._ps_start, n)) / np.repeat(n - 1, n)
        self._ps = a[eid] + (b[eid] - a[eid]) * t[:, None]
        self.people = []                                  # zona orang aktif (lihat zona_orang)
        self.people_soft_q = 2.2
        self.people_soft_weight = 4.0
        self.edge_cut_people = np.zeros(len(self.edges), dtype=bool)
        self.edge_soft_people = np.zeros(len(self.edges))
        self.node_cut = np.zeros(self.k, dtype=bool)      # node di dalam zona orang
        self._zones_eff = []

    # ----------------------------------------------------------- costmap -> biaya sisi
    def set_costmap(self, grid):
        """Hitung biaya semua sisi dari costmap (vektor, tanpa loop per sisi)."""
        if len(self.edges) == 0:
            return
        if grid.geometry_key() != self._geom_key:
            n = np.maximum(2, np.ceil(self.edge_len / grid.res).astype(int) + 1)
            self._starts = np.concatenate(([0], np.cumsum(n)[:-1]))
            self._counts = n
            eid = np.repeat(np.arange(len(self.edges)), n)
            t = (np.arange(n.sum()) - np.repeat(self._starts, n)) / np.repeat(n - 1, n)
            a, b = self.nodes[self.edges[:, 0]], self.nodes[self.edges[:, 1]]
            pts = a[eid] + (b[eid] - a[eid]) * t[:, None]
            c, r = grid.to_cells(pts)
            self._inside = (c >= 0) & (c < grid.w) & (r >= 0) & (r < grid.h)
            self._flat = np.clip(r, 0, grid.h - 1) * grid.w + np.clip(c, 0, grid.w - 1)
            self._geom_key = grid.geometry_key()
        v = grid.data.reshape(-1)[self._flat].astype(np.float64)
        v[v < 0] = 0.0
        v[~self._inside] = 100.0
        emax = np.maximum.reduceat(v, self._starts)
        emean = np.add.reduceat(v, self._starts) / self._counts
        self.edge_blocked = emax >= self.block_cost
        self.edge_mult = 1.0 + self.cost_weight * emean / 98.0

    # ----------------------------------------------------------- orang -> sisi/node terputus
    def set_people(self, zones, soft_q=2.2, soft_weight=4.0):
        """Putuskan node dan sisi roadmap yang masuk zona orang; sisi di sekitarnya diberi biaya tambahan
        (menurun sampai soft_q kali ukuran zona). Dipanggil tiap /people berubah; zones=[] memulihkan graf."""
        self.people_soft_q, self.people_soft_weight = float(soft_q), float(soft_weight)
        self.people = list(zones)
        if not self.people or len(self.edges) == 0:
            self.edge_cut_people = np.zeros(len(self.edges), dtype=bool)
            self.edge_soft_people = np.zeros(len(self.edges))
            self.node_cut = np.zeros(self.k, dtype=bool)
            return
        qe = np.minimum.reduceat(zona_q(self._ps, self.people), self._ps_start)
        self.edge_cut_people = qe < 1.0
        self.edge_soft_people = self.people_soft_weight * np.clip(
            (self.people_soft_q - qe) / (self.people_soft_q - 1.0), 0.0, 1.0) * (qe >= 1.0)
        self.node_cut = zona_q(self.nodes, self.people) < 1.0

    # ----------------------------------------------------------- garis pandang di costmap
    def _los(self, grid, p, q, max_cost, slack_start=0.0, slack_end=0.0):
        pts, ln = segment_samples(p, q, grid.res)
        v = grid.sample(pts)
        if slack_start > 0 or slack_end > 0:
            d = np.linspace(0.0, ln, len(pts))
            v = np.where((d <= slack_start) | (d >= ln - slack_end), 0.0, v)
        if self._zones_eff and float(zona_q(pts, self._zones_eff).min()) < 1.0:
            return False, float(v.mean())
        return float(v.max()) < max_cost, float(v.mean())

    def _connect(self, grid, xy, slack):
        d = np.hypot(*(self.nodes - xy).T)
        cand = np.argsort(d)[:self.connect_k]
        links = []
        for i in cand:
            if d[i] > self.connect_radius:
                break
            if self.node_cut[i]:
                continue
            ok, mean = self._los(grid, xy, self.nodes[i], self.block_cost, slack_start=slack, slack_end=slack)
            if ok:
                links.append((int(i), float(d[i]) * (1.0 + self.cost_weight * mean / 98.0)))
            if len(links) >= 6:
                break
        return links

    # ----------------------------------------------------------- A*
    def plan(self, grid, start, goal, start_slack=0.35, prefer=None, prefer_gain=0.0):
        t0 = time.perf_counter()
        start, goal = np.asarray(start, float), np.asarray(goal, float)
        if float(grid.sample(goal[None])[0]) >= self.block_cost:
            # pusat robot tidak boleh berada di zona inscribed/rintangan; goal begini tak akan pernah tercapai (robot mentok
            # dan baru menyerah setelah 30+ detik), jadi tolak segera supaya BT/pengguna tahu
            return PlanResult(False, 'goal berada di rintangan/zona terlarang (pilih titik yang lebih lapang)')
        self.set_costmap(grid)
        # zona yang sudah memuat robot tidak menghalangi robot keluar darinya
        self._zones_eff = [z for z in self.people if float(zona_q(start[None], [z])[0]) >= 1.0]
        if self.people and float(zona_q(goal[None], self.people)[0]) < 1.0:
            return PlanResult(False, 'goal berada di zona orang')
        blocked = self.edge_blocked | self.edge_cut_people
        mult = self.edge_mult + self.edge_soft_people
        if prefer is not None and prefer_gain > 0.0 and len(prefer) and len(self.edges):
            # histeresis jalur: sisi yang dekat jalur sebelumnya sedikit lebih murah, jadi jalur tidak berpindah-pindah
            # antara rute yang hampir sama panjang tiap perencanaan ulang (robot tidak bergoyang)
            mid = (self.nodes[self.edges[:, 0]] + self.nodes[self.edges[:, 1]]) / 2.0
            dmin = np.sqrt(((mid[:, None, :] - np.asarray(prefer)[None, :, :]) ** 2).sum(axis=2)).min(axis=1)
            mult = mult * (1.0 - prefer_gain * (dmin < 0.3))

        sl = self._connect(grid, start, start_slack)
        gl = dict(self._connect(grid, goal, start_slack))
        direct, direct_cost = None, math.inf
        ok, mean = self._los(grid, start, goal, self.block_cost, start_slack, start_slack)
        if ok:
            direct = True
            direct_cost = float(np.hypot(*(goal - start))) * (1.0 + self.cost_weight * mean / 98.0)
        if not sl and direct is None:
            return PlanResult(False, 'start tidak bisa disambungkan ke roadmap (tertutup rintangan)')
        if not gl and direct is None:
            return PlanResult(False, 'goal tidak bisa disambungkan ke roadmap')

        goal_g, goal_parent = direct_cost, -2                # -2 = langsung dari start
        INF = math.inf
        g = np.full(self.k, INF)
        parent = np.full(self.k, -1, dtype=int)
        closed = np.zeros(self.k, dtype=bool)
        heap = []
        for i, c in sl:
            if c < g[i]:
                g[i] = c
                heapq.heappush(heap, (c + float(np.hypot(*(self.nodes[i] - goal))), i))
        expanded = 0
        t_s = time.perf_counter()
        while heap:
            f, u = heapq.heappop(heap)
            if f >= goal_g:
                break
            if closed[u]:
                continue
            closed[u] = True
            expanded += 1
            if u in gl and g[u] + gl[u] < goal_g:
                goal_g, goal_parent = g[u] + gl[u], u
            for ptr in range(self.indptr[u], self.indptr[u + 1]):
                e = self.nbr_eid[ptr]
                if blocked[e]:
                    continue
                v = self.nbr[ptr]
                nc = g[u] + self.edge_len[e] * mult[e]
                if nc < g[v]:
                    g[v] = nc
                    parent[v] = u
                    heapq.heappush(heap, (nc + float(np.hypot(*(self.nodes[v] - goal))), v))
        t_e = time.perf_counter()
        if not np.isfinite(goal_g):
            return PlanResult(False, 'tidak ada rute di roadmap (jalur tertutup' + (f', {len(self.people)} zona orang)' if self.people else ')'), expanded=expanded,
                              t_search_ms=(t_e - t_s) * 1e3, t_total_ms=(t_e - t0) * 1e3)

        seq = []
        u = goal_parent
        while u >= 0:
            seq.append(u)
            u = parent[u]
        seq.reverse()
        raw = np.vstack([start[None]] + ([self.nodes[seq]] if seq else []) + [goal[None]])
        path = self._smooth(grid, raw, start_slack)
        t_f = time.perf_counter()
        length = float(np.hypot(*np.diff(path, axis=0).T).sum())
        return PlanResult(True, '', path, raw, length, expanded, (t_e - t_s) * 1e3, (t_f - t0) * 1e3)

    # ----------------------------------------------------------- penghalusan
    def _smooth(self, grid, raw, slack):
        pts = raw
        if self.smoothing in ('shortcut', 'shortcut+chaikin') and len(raw) > 2:
            out = [raw[0]]
            i = 0
            n = len(raw)
            while i < n - 1:
                j = n - 1
                while j > i + 1:
                    ok, _ = self._los(grid, raw[i], raw[j], self.shortcut_max_cost,
                                      slack_start=slack if i == 0 else 0.0,
                                      slack_end=slack if j == n - 1 else 0.0)
                    if ok:
                        break
                    j -= 1
                out.append(raw[j])
                i = j
            pts = np.array(out)
        if self.smoothing == 'shortcut+chaikin' and len(pts) > 2:
            for _ in range(2):
                q = 0.75 * pts[:-1] + 0.25 * pts[1:]
                r = 0.25 * pts[:-1] + 0.75 * pts[1:]
                pts = np.vstack([pts[0], np.stack([q, r], axis=1).reshape(-1, 2), pts[-1]])
        return resample(pts, self.path_step)


def resample(pts, step):
    """Titik-titik polyline -> tiap `step` meter, termasuk titik pertama dan terakhir."""
    pts = np.asarray(pts, float)
    seg = np.hypot(*np.diff(pts, axis=0).T)
    cum = np.concatenate(([0.0], np.cumsum(seg)))
    if cum[-1] < 1e-9:
        return pts[:1].copy()
    s = np.append(np.arange(0.0, cum[-1], step), cum[-1])
    return np.stack([np.interp(s, cum, pts[:, 0]), np.interp(s, cum, pts[:, 1])], axis=1)


def path_metrics(path, clr=None, grid=None):
    """Panjang, jumlah belok total (rad), dan clearance minimum/rata-rata sepanjang jalur."""
    d = np.diff(path, axis=0)
    length = float(np.hypot(*d.T).sum())
    ang = np.arctan2(d[:, 1], d[:, 0])
    dth = np.abs((np.diff(ang) + math.pi) % (2 * math.pi) - math.pi)
    out = {'panjang_m': length, 'belok_total_rad': float(dth.sum()),
           'belok_maks_rad': float(dth.max()) if len(dth) else 0.0}
    if clr is not None and grid is not None:
        c, r = grid.to_cells(path)
        v = clr[np.clip(r, 0, grid.h - 1), np.clip(c, 0, grid.w - 1)]
        out.update(clearance_min_m=float(v.min()), clearance_rata2_m=float(v.mean()))
    return out
