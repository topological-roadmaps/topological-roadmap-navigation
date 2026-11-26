"""
Orang berjalan di simulasi Gazebo: perilaku jalan manusia (dipakai bersama oleh pembuat dunia dan penggerak).

Satu orang = dua model di dunia Gazebo, digerakkan oleh `orang_node` (50 Hz) lewat /gazebo/set_entity_state:
  1. `badan_orang_N`: model dinamis-kinematik tanpa kolisi, tampilan manusia (kaki, badan, lengan, kepala).
     (Pose model dinamis disiarkan Gazebo tiap langkah; model static/aktor jarang, sehingga tampil berkedip.)
  2. `proxy_orang_N`: model static tak terlihat berbentuk manusia (2 tungkai + badan) yang TERBACA LIDAR.
Gerakannya dihitung `Pejalan` dari lintasan `rute_alami` dan bereaksi pada robot: melambat/berhenti dan
menyingkir ke samping bila robot di depannya (orang sungguhan tidak menabrak robot).

Lintasan (`rute_alami`) meniru cara orang berjalan, bukan bolak-balik:
  - tujuan acak dari daftar titik tujuan (poi) di ruang lapang rumah; rute antar tujuan dicari di peta (A*, lebih suka
    bagian tengah ruang), lalu dihaluskan menjadi kurva; lewat pintu dan menghindari perabot;
  - kecepatan jalan berbeda tiap rute; melambat di tikungan; berakselerasi dan mengerem halus;
  - sebagian tujuan hanya dilewati, sebagian disinggahi (berhenti 1-6 detik, menoleh ke sekitar, lalu berputar
    di tempat menghadap rute berikutnya);
  - acak tetapi TERULANG: seed tetap -> sama tiap simulasi (penting untuk perbandingan planner).
"""
import heapq
import math
import os

import numpy as np

from .graph_planner import Grid, clearance_map

# Titik tujuan (poi) per orang: semua di ruang lapang (clearance >= 0,75 m dari peta rumah AWS).
# orang_1 berkeliaran di ruang tengah/timur laut, orang_2 di bagian selatan dan barat; rute keduanya
# berpotongan dengan rute robot uji (run_experiment.pick_waypoints) di ruang tengah dan selatan-timur.
ORANG = [
    dict(nama='orang_1', seed=11, v=(0.50, 0.80), dwell=(1.0, 6.0), n_rute=9,
         poi=[(0.5, 1.5), (3.5, 0.5), (4.0, -2.0), (1.0, 3.0), (-2.5, -1.0), (1.0, -0.5), (4.5, 1.0), (-4.0, 0.0)]),
    dict(nama='orang_2', seed=23, v=(0.45, 0.75), dwell=(1.5, 5.0), n_rute=9,
         poi=[(6.0, -2.5), (3.0, -3.5), (7.0, -3.0), (-4.5, -3.5), (-1.0, -4.0), (5.0, -1.0), (-6.0, -0.5), (2.5, 0.5)]),
]
TINGGI_AKTOR = 1.0    # tinggi pinggul orang (m); kaki menapak lantai
DT = 0.25             # selang titik lintasan (detik); diinterpolasi linear oleh pose_at
R_ORANG = 0.45        # jarak minimum badan orang ke dinding/perabot di peta
A_AKSEL, A_REM, A_LATERAL = 0.9, 1.2, 0.8      # m/s^2: percepatan, pengereman, percepatan menyamping saat belok
W_PUTAR = 1.6         # rad/s, putar di tempat
W_JALAN = 1.3         # rad/s, laju putar badan maksimum saat berjalan (membatasi kecepatan di tikungan)


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def muat_peta():
    """Peta statis rumah (maps/aws_house.yaml): dari share paket terpasang, atau dari pohon sumber."""
    cand = []
    try:
        from ament_index_python.packages import get_package_share_directory
        cand.append(os.path.join(get_package_share_directory('voronoi_graph_exp'), 'maps', 'aws_house.yaml'))
    except Exception:
        pass
    cand.append(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'maps', 'aws_house.yaml'))
    for c in cand:
        if os.path.exists(c):
            return Grid.from_yaml(c)
    raise FileNotFoundError('maps/aws_house.yaml tidak ditemukan')


class _Ruang:
    """Ruang bebas peta untuk mencari rute orang."""
    def __init__(self, grid):
        self.g = grid
        self.clr = clearance_map(grid.data != 0, grid.res, max_m=1.5)
        self.f = max(1, int(round(0.1 / grid.res)))                  # A* pada sel 10 cm
        self.cc = self.clr[::self.f, ::self.f]
        self.bebas = self.cc >= R_ORANG
        self.bobot = 1.0 + 4.0 * np.clip(1.0 - self.cc, 0.0, 1.0) ** 2   # lebih suka tengah ruang

    def sel(self, xy):
        c, r = self.g.to_cells(np.asarray(xy, float))
        return int(r // self.f), int(c // self.f)

    def dunia(self, rc):
        return self.g.to_world(np.asarray(rc)[:, 1] * self.f, np.asarray(rc)[:, 0] * self.f)

    def clr_di(self, pts):
        c, r = self.g.to_cells(pts)
        ok = (c >= 0) & (c < self.g.w) & (r >= 0) & (r < self.g.h)
        v = np.zeros(len(pts))
        v[ok] = self.clr[r[ok], c[ok]]
        return v

    def astar(self, a, b):
        h, w = self.bebas.shape
        s, t = self.sel(a), self.sel(b)
        for q in (s, t):
            if not self.bebas[q]:
                raise ValueError(f'titik {q} tidak berada di ruang bebas')
        INF = float('inf')
        g = np.full((h, w), INF)
        par = {}
        g[s] = 0.0
        heap = [(0.0, s)]
        nb = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
              (-1, -1, 1.4142), (-1, 1, 1.4142), (1, -1, 1.4142), (1, 1, 1.4142)]
        while heap:
            f, u = heapq.heappop(heap)
            if u == t:
                break
            if f - math.hypot(u[0] - t[0], u[1] - t[1]) > g[u] + 1e-9:
                continue
            for dr, dc, d in nb:
                v = (u[0] + dr, u[1] + dc)
                if not (0 <= v[0] < h and 0 <= v[1] < w) or not self.bebas[v]:
                    continue
                if dr and dc and not (self.bebas[u[0] + dr, u[1]] and self.bebas[u[0], u[1] + dc]):
                    continue                                              # jangan memotong sudut perabot
                nc = g[u] + d * 0.5 * (self.bobot[u] + self.bobot[v])
                if nc < g[v]:
                    g[v] = nc
                    par[v] = u
                    heapq.heappush(heap, (nc + math.hypot(v[0] - t[0], v[1] - t[1]), v))
        if t not in par and s != t:
            raise ValueError(f'tidak ada rute {a} -> {b}')
        seq = [t]
        while seq[-1] != s:
            seq.append(par[seq[-1]])
        pts = self.dunia(seq[::-1])
        pts[0], pts[-1] = np.asarray(a, float), np.asarray(b, float)
        return pts

    def los(self, p, q):
        n = max(2, int(np.hypot(*(q - p)) / 0.05) + 1)
        pts = p + (q - p) * np.linspace(0.0, 1.0, n)[:, None]
        return bool((self.clr_di(pts) >= R_ORANG - 0.05).all())

    def pintas(self, pts):
        """Pintas garis pandang: buang titik antara yang tidak perlu."""
        out, i, n = [pts[0]], 0, len(pts)
        while i < n - 1:
            j = n - 1
            while j > i + 1 and not self.los(pts[i], pts[j]):
                j -= 1
            out.append(pts[j])
            i = j
        return np.array(out)

    def kurva(self, base):
        """Kurva Chaikin: sehalus mungkin yang tetap menjauhi dinding; bila tidak ada, polyline apa adanya."""
        for iters in (3, 2, 1, 0):
            pts = base
            for _ in range(iters):
                if len(pts) < 3:
                    break
                q, r = 0.75 * pts[:-1] + 0.25 * pts[1:], 0.25 * pts[:-1] + 0.75 * pts[1:]
                pts = np.vstack([pts[0], np.stack([q, r], axis=1).reshape(-1, 2), pts[-1]])
            if float(self.clr_di(_resample(pts, 0.05)[0]).min()) >= R_ORANG - 0.1:
                return pts
        return base


def _resample(pts, ds):
    seg = np.hypot(*np.diff(pts, axis=0).T)
    cum = np.concatenate(([0.0], np.cumsum(seg)))
    s = np.append(np.arange(0.0, cum[-1], ds), cum[-1])
    return np.stack([np.interp(s, cum, pts[:, 0]), np.interp(s, cum, pts[:, 1])], axis=1), s


def _profil_waktu(pts, vmax, ds=0.05):
    """Polyline halus -> (s, t, yaw): waktu tiba di tiap titik, mulai dan berhenti dari diam, melambat di tikungan."""
    p, s = _resample(pts, ds)
    d = np.diff(p, axis=0)
    d = np.vstack([d, d[-1:]])
    # arah badan = arah rute dirata-rata ~0,45 m (badan tidak berputar mendadak di tikungan tajam)
    ker = np.ones(9) / 9.0
    ux = np.convolve(np.pad(d[:, 0], 4, mode='edge'), ker, mode='valid')
    uy = np.convolve(np.pad(d[:, 1], 4, mode='edge'), ker, mode='valid')
    yaw = np.unwrap(np.arctan2(uy, ux))
    k = np.abs(np.gradient(yaw, s))
    v = np.minimum(vmax, np.minimum(np.sqrt(A_LATERAL / np.maximum(k, 1e-3)), W_JALAN / np.maximum(k, 1e-3)))
    v[0] = v[-1] = 0.0
    for i in range(1, len(v)):                                           # batas percepatan
        v[i] = min(v[i], math.sqrt(v[i - 1] ** 2 + 2 * A_AKSEL * ds))
    for i in range(len(v) - 2, -1, -1):                                  # batas pengereman
        v[i] = min(v[i], math.sqrt(v[i + 1] ** 2 + 2 * A_REM * ds))
    dt = 2.0 * ds / np.maximum(v[:-1] + v[1:], 0.05)
    return p, s, np.concatenate(([0.0], np.cumsum(dt))), yaw


def rute_alami(poi, grid=None, seed=1, v=(0.7, 1.1), dwell=(1.0, 6.0), n_rute=8, ruang=None):
    """Lintasan berulang manusia: daftar (t, x, y, yaw) tiap DT detik dan periodenya (lihat catatan di atas)."""
    rng = np.random.default_rng(seed)
    ruang = ruang or _Ruang(grid or muat_peta())
    poi = [np.asarray(q, float) for q in poi]
    urut = [0]
    while len(urut) < n_rute:                                            # tujuan berikutnya: acak, tidak terlalu dekat,
        c = int(rng.integers(len(poi)))                                  # tidak sama dengan 2 tujuan terakhir
        if (c not in urut[-2:] and float(np.hypot(*(poi[c] - poi[urut[-1]]))) >= 3.0 and
                (len(urut) < n_rute - 1 or float(np.hypot(*(poi[c] - poi[0]))) >= 3.0)):    # tujuan terakhir jauh dari awal
            urut.append(c)
    urut.append(0)                                                       # kembali ke awal: lintasan tertutup
    # titik singgah = berhenti; sisanya hanya dilewati (menyatu dalam satu kurva)
    singgah = [True] + [bool(rng.random() < 0.6) for _ in urut[1:-1]] + [True]
    seg_idx = [i for i, b in enumerate(singgah) if b]

    kaki = [ruang.astar(poi[urut[i]], poi[urut[i + 1]]) for i in range(len(urut) - 1)]
    tl = []                                                              # (t, x, y, yaw)
    t = 0.0
    yaw_now = None

    def diam(t, x, y, yaw0, yaw1, dur):
        """Berdiri di (x,y) sambil berputar dari yaw0 ke yaw1 dalam dur detik (smoothstep)."""
        if dur < 1e-6:
            return t
        n = max(1, int(round(dur / DT)))
        for k in range(1, n + 1):
            u = k / n
            u = u * u * (3 - 2 * u)
            tl.append((t + dur * k / n, x, y, _wrap(yaw0 + _wrap(yaw1 - yaw0) * u)))
        return t + dur

    for a, b in zip(seg_idx, seg_idx[1:]):
        jalur = np.vstack([ruang.pintas(kaki[i]) if i == a else ruang.pintas(kaki[i])[1:] for i in range(a, b)])
        p, s, ts, yw = _profil_waktu(ruang.kurva(jalur), float(rng.uniform(*v)))
        if yaw_now is None:                                              # awal siklus: berdiri menghadap rute pertama
            yaw_now = yw[0]
            tl.append((0.0, p[0, 0], p[0, 1], _wrap(yaw_now)))
            first_yaw = yw[0]
        else:                                                            # berhenti: menoleh, lalu menghadap rute berikutnya
            lama = float(rng.uniform(*dwell))
            look = _wrap(yaw_now + rng.uniform(-1.3, 1.3))
            t = diam(t, p[0, 0], p[0, 1], yaw_now, look, min(1.0, 0.4 * lama))
            t = diam(t, p[0, 0], p[0, 1], look, look, max(0.0, lama - 2.4))
            t = diam(t, p[0, 0], p[0, 1], look, yw[0], max(0.3, abs(_wrap(yw[0] - look)) / W_PUTAR))
        tt = np.arange(DT, ts[-1] + DT / 2, DT)
        xs, ys, ws = np.interp(tt, ts, p[:, 0]), np.interp(tt, ts, p[:, 1]), np.interp(tt, ts, yw)
        for k in range(len(tt)):
            tl.append((t + tt[k], float(xs[k]), float(ys[k]), _wrap(float(ws[k]))))
        if ts[-1] - tt[-1] > 1e-3:                                       # titik tiba tepat di ujung rute
            tl.append((t + ts[-1], float(p[-1, 0]), float(p[-1, 1]), _wrap(float(yw[-1]))))
        t += ts[-1]
        yaw_now = yw[-1]
    # akhir: berdiri di titik awal, berputar menghadap arah awal -> pose akhir = pose awal (lintasan tertutup)
    x0, y0 = tl[0][1], tl[0][2]
    t = diam(t, tl[-1][1], tl[-1][2], yaw_now, first_yaw, max(0.3, abs(_wrap(first_yaw - yaw_now)) / W_PUTAR))
    tl[-1] = (t, x0, y0, _wrap(first_yaw))
    return tl, t


def pose_at(pts, period, t):
    """(x, y, yaw) pada waktu t (detik, berulang), interpolasi linear + yaw lewat busur terpendek."""
    t = t % period
    for (t0, x0, y0, w0), (t1, x1, y1, w1) in zip(pts, pts[1:]):
        if t0 <= t <= t1:
            k = 0.0 if t1 == t0 else (t - t0) / (t1 - t0)
            return x0 + (x1 - x0) * k, y0 + (y1 - y0) * k, _wrap(w0 + _wrap(w1 - w0) * k)
    return pts[-1][1], pts[-1][2], pts[-1][3]


def _smooth(u):
    u = min(1.0, max(0.0, u))
    return u * u * (3 - 2 * u)


class Pejalan:
    """Pejalan yang mengikuti lintasan (waktu lintasan `tau`) dan bereaksi pada robot seperti orang sungguhan:
    robot menghadang di depan -> bergeser ke samping (sejauh ruang lapang memungkinkan) agar ada jarak lateral
    >= 0,85 m dari robot, lalu lewat dengan hati-hati (setengah kecepatan bila lateral < 0,85 m).
    Bila lateral < 0,6 m (tak ada ruang menyingkir) melambat sampai berhenti dan menunggu; setelah menunggu
    > 8 detik mau berdesakan melewati sisi robot (ruang minimum diperkecil); setelah > 20 detik melangkah pelan
    (robot yang diam tidak ditunggu selamanya).
    Robot di belakang diabaikan. Tanpa robot = mengikuti lintasan persis."""
    LAT_AMAN, LAT_MIN = 0.85, 0.6            # m, jarak samping aman / minimum terhadap robot
    JARAK_HENTI, JARAK_LAMBAT = 0.6, 1.3
    JARAK_REAKSI = 2.2         # m, mulai bereaksi
    SISI_MAKS = 0.9            # m, pergeseran ke samping maksimum
    V_SISI = 0.9               # m/s, laju pergeseran ke samping
    NAIK, TURUN = 1.5, 5.0     # 1/s, laju pemulihan / pengereman faktor kecepatan
    TUNGGU_SEMPIT, TUNGGU_MAKS = 8.0, 20.0   # detik
    ANTISIPASI = 1.0           # detik: robot yang bergerak diperhitungkan di posisinya sekian detik lagi
    JARAK_BEKU = 0.65          # m: robot yang BERGERAK sedekat ini -> orang berhenti membeku

    def __init__(self, pts, periode, ruang=None):
        self.pts, self.T, self.ruang = pts, periode, ruang
        self.tau, self.f, self.off, self.tunggu = 0.0, 1.0, 0.0, 0.0

    def _ruang_samping(self, x, y, c, s, o):
        if self.ruang is None:
            return True
        minimum = 0.22 if self.tunggu > self.TUNGGU_SEMPIT else 0.32          # sudah lama menunggu: berdesakan
        return float(self.ruang.clr_di(np.array([[x - s * o, y + c * o]]))[0]) >= minimum

    def langkah(self, dt, robot=None):
        """Maju dt detik; robot = (x, y) atau (x, y, vx, vy) atau None. Mengembalikan (x, y, yaw, kecepatan_relatif)."""
        x, y, yaw = pose_at(self.pts, self.T, self.tau)
        c, s = math.cos(yaw), math.sin(yaw)
        f_target, off_target, menghadang = 1.0, 0.0, False
        beku = False
        if robot is not None:
            rx, ry = robot[0] - x, robot[1] - y
            if len(robot) >= 4:                                       # robot bergerak: perhitungkan posisinya 1 detik lagi
                rx2, ry2 = rx + robot[2] * self.ANTISIPASI, ry + robot[3] * self.ANTISIPASI
                if math.hypot(rx2, ry2) < math.hypot(rx, ry):
                    beku = math.hypot(rx, ry) < self.JARAK_BEKU
                    rx, ry = rx2, ry2
            bergerak = len(robot) >= 4 and math.hypot(robot[2], robot[3]) > 0.05
            beku = (beku or math.hypot(rx, ry) < self.JARAK_BEKU) and bergerak
            jarak, depan, samping = math.hypot(rx, ry), rx * c + ry * s, -rx * s + ry * c
            if depan > -1.0 and jarak < self.JARAK_REAKSI:        # tetap menyingkir sampai robot benar-benar di belakang
                perlu = self.LAT_AMAN - abs(samping)                  # geser sebanyak ini agar lateral aman
                if perlu > 0:
                    m = min(self.SISI_MAKS, perlu) * _smooth((self.JARAK_REAKSI - jarak) / 0.8)
                    arah = -1.0 if samping > 0 else 1.0               # menjauhi sisi robot
                    for bagian in (1.0, 0.7, 0.45, 0.2):              # geser sebanyak yang ruangnya muat
                        pilih = next((a for a in (arah, -arah) if self._ruang_samping(x, y, c, s, a * m * bagian)), None)
                        if pilih is not None:
                            off_target = pilih * m * bagian
                            break
                lateral = abs(samping - self.off)                      # jarak samping terhadap posisi yang sudah bergeser
                if lateral < self.LAT_MIN:                             # sempit: tahan, kecuali sudah menunggu lama
                    menghadang = True
                    je = math.hypot(depan, samping - self.off)
                    f_target = _smooth((je - self.JARAK_HENTI) / (self.JARAK_LAMBAT - self.JARAK_HENTI))
                    if self.tunggu > self.TUNGGU_MAKS:
                        f_target = max(f_target, 0.3)
                elif lateral < self.LAT_AMAN - 0.05:                   # cukup lewat, tetapi hati-hati
                    f_target = 0.5
        if beku:
            f_target = 0.0
        self.tunggu = self.tunggu + dt if menghadang else 0.0
        k = self.TURUN if f_target < self.f else self.NAIK
        self.f += (f_target - self.f) * min(1.0, k * dt)
        self.off += max(-self.V_SISI * dt, min(self.V_SISI * dt, off_target - self.off))
        self.tau += dt * self.f
        return x - s * self.off, y + c * self.off, yaw, self.f


def _v(nama, geom, pose, rgb):
    r, g, b = rgb
    return (f'<visual name="{nama}"><pose>{pose}</pose><geometry>{geom}</geometry><material>'
            f'<ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse></material></visual>')


def _cyl(r, ln):
    return f'<cylinder><radius>{r}</radius><length>{ln}</length></cylinder>'


# Badan manusia dari bentuk dasar (tanpa skin/animasi, jadi pasti tampil di gzclient). Pusat aktor = pinggul
# pada z = TINGGI_AKTOR (1.0 m); depan = +x. Tinggi total ~1.7 m.
def _visual_orang(z0):
    return '\n        '.join([
        _v('kaki_kiri', _cyl(0.07, 0.95), f'0 0.10 {z0-0.525} 0 0 0', (0.10, 0.20, 0.55)),
        _v('kaki_kanan', _cyl(0.07, 0.95), f'0 -0.10 {z0-0.525} 0 0 0', (0.10, 0.20, 0.55)),
        _v('badan', _cyl(0.17, 0.60), f'0 0 {z0+0.30} 0 0 0', (0.10, 0.50, 0.20)),
        _v('bahu', '<box><size>0.12 0.46 0.12</size></box>', f'0 0 {z0+0.56} 0 0 0', (0.10, 0.50, 0.20)),
        _v('lengan_kiri', _cyl(0.05, 0.55), f'0 0.27 {z0+0.30} 0 0 0', (0.10, 0.50, 0.20)),
        _v('lengan_kanan', _cyl(0.05, 0.55), f'0 -0.27 {z0+0.30} 0 0 0', (0.10, 0.50, 0.20)),
        _v('kepala', '<sphere><radius>0.11</radius></sphere>', f'0 0 {z0+0.77} 0 0 0', (0.90, 0.70, 0.55)),
        _v('hidung', '<box><size>0.06 0.04 0.04</size></box>', f'0.10 0 {z0+0.77} 0 0 0', (0.80, 0.55, 0.45)),
    ])


def badan_xml(nama, x, y, yaw):
    """Tampilan orang: model dinamis-kinematik TANPA kolisi (hanya visual manusia). Gazebo hanya menyiarkan pose
    model dinamis tiap langkah ke gzclient; pose model static/aktor jarang sekali dikirim (terukur 0-7 pesan/detik)
    sehingga tampil berkedip. Tanpa kolisi, model ini tak bisa mendorong atau melontarkan robot."""
    return f"""
    <model name="badan_{nama}">
      <static>false</static>
      <pose>{x:.3f} {y:.3f} 0 0 0 {yaw:.4f}</pose>
      <link name="link">
        <gravity>false</gravity><kinematic>true</kinematic>
        {_visual_orang(TINGGI_AKTOR)}
      </link>
    </model>"""


def proxy_xml(nama, x, y, yaw):
    """Tubuh orang untuk lidar: dua tungkai (setinggi bidang lidar) + badan, model static tanpa visual (tak terlihat,
    jadi tidak berkedip) yang digerakkan lewat set_entity_state. Terbaca lidar tetapi tidak menabrak robot secara fisik."""
    # Bit kategori/tabrak 0x10000 di luar bit 0xFFFF milik semua benda lain: ray lidar (yang bertabrakan dengan benda
    # berkategori selain "sensor") tetap mengenainya, tetapi robot tidak: robot tidak bisa terdorong/terlontar tubuh ini.
    def cyl(n, py, pz, r, ln):
        return (f'<collision name="{n}"><pose>0 {py} {pz} 0 0 0</pose><geometry><cylinder>'
                f'<radius>{r}</radius><length>{ln}</length></cylinder></geometry>'
                '<surface><contact><collide_bitmask>0x10000</collide_bitmask><category_bitmask>0x10000</category_bitmask></contact></surface></collision>')
    return f"""
    <model name="proxy_{nama}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} 0 0 0 {yaw:.4f}</pose>
      <link name="link">
        {cyl('kaki_kiri', 0.11, 0.45, 0.075, 0.9)}
        {cyl('kaki_kanan', -0.11, 0.45, 0.075, 0.9)}
        {cyl('badan', 0.0, 1.25, 0.19, 0.7)}
      </link>
    </model>"""


PLUGIN_STATE = """
    <plugin name="gazebo_ros_state" filename="libgazebo_ros_state.so">
      <ros><namespace>/gazebo</namespace></ros>
      <update_rate>1.0</update_rate>
    </plugin>"""


def buat_dunia(world_text, jumlah, grid=None):
    """Sisipkan `jumlah` orang (0..len(ORANG)) + plugin layanan state ke teks world."""
    jumlah = max(0, min(int(jumlah), len(ORANG)))
    extra = PLUGIN_STATE                 # layanan state Gazebo (posisi robot kebenaran) selalu ada, juga tanpa orang
    if jumlah == 0:
        i = world_text.rindex('</world>')
        return world_text[:i] + extra + '\n  ' + world_text[i:]
    ruang = _Ruang(grid or muat_peta())
    for o in ORANG[:jumlah]:
        pts, _ = rute_alami(o['poi'], seed=o['seed'], v=o['v'], dwell=o['dwell'], n_rute=o['n_rute'], ruang=ruang)
        x, y, yaw = pts[0][1:]
        extra += badan_xml(o['nama'], x, y, yaw)
        extra += proxy_xml(o['nama'], x, y, yaw)
    i = world_text.rindex('</world>')
    return world_text[:i] + extra + '\n  ' + world_text[i:]
