"""
Probabilistic Roadmap (PRM) dari peta hunian, sebagai roadmap global planner.

PRM (Kavraki dkk., 1996) = contoh titik acak di ruang bebas, lalu sambungkan titik yang berdekatan bila garis lurusnya aman.
Dibangun di grid dengan numpy murni:

  1. Clearance (jarak ke rintangan, eksak) dari clearance_map. Sel tak diketahui dan luar peta dianggap rintangan.
  2. Sampling seragam di sel bebas dengan clearance >= radius aman robot: node_density titik per m^2 ruang aman.
     Pembangkit acak ber-seed, jadi graf yang sama muncul di tiap peta yang sama (eksperimen terulang).
  3. Tiap node disambung ke k tetangga terdekat (jarak <= max_edge) bila clearance minimum sepanjang garisnya >= radius aman.
  4. Ekspansi: node di komponen yang bukan terbesar diberi sampel tambahan di sekitarnya (Gauss), dan graf disambung ulang.
     Mengatasi lorong sempit (pintu) yang sering terlewat sampling seragam. Maks expand_rounds putaran.
  5. Sisa komponen terpisah dijembatani lewat sisi terpendek yang aman; komponen kecil (< min_komponen node) dibuang.

Hasilnya `Roadmap` yang sama dengan DBL-GNG (graph_planner.Roadmap), jadi A*, biaya costmap, zona orang, dan penghalusan
jalur memakai kode yang persis sama. Beda dengan graf Voronoi: node tersebar acak (tidak di sumbu ruang bebas), jadi jalur
mentah bergerigi dan lebih dekat ke dinding; penghalusan shortcut pada GraphPlanner yang merapikannya.
"""
import time

import numpy as np

from .graph_planner import Roadmap, _components, _edges_min_clearance, clearance_map, zona_q


def _sampel(grid, ok, jumlah, rng):
    """`jumlah` titik dunia acak seragam di sel `ok` (True = boleh), dijitter di dalam sel."""
    rr, cc = np.nonzero(ok)
    if len(rr) == 0 or jumlah <= 0:
        return np.empty((0, 2))
    pilih = rng.integers(0, len(rr), size=jumlah)
    jit = rng.random((jumlah, 2)) - 0.5
    return grid.to_world(cc[pilih], rr[pilih]) + jit * grid.res


def _aman(grid, clr, pts, r_safe):
    c, r = grid.to_cells(pts)
    dalam = (c >= 0) & (c < grid.w) & (r >= 0) & (r < grid.h)
    v = np.zeros(len(pts))
    v[dalam] = clr[r[dalam], c[dalam]]
    return v >= r_safe


def _sisi_knn(nodes, k, max_edge, grid, clr, r_safe, blok=512):
    """Sisi k-tetangga-terdekat (jarak <= max_edge) yang clearance sepanjang garisnya >= 0,95 r_safe."""
    n = len(nodes)
    if n < 2:
        return np.empty((0, 2), dtype=int)
    k = min(k, n - 1)
    kandidat = []
    for s in range(0, n, blok):
        d = np.hypot(nodes[s:s + blok, None, 0] - nodes[None, :, 0], nodes[s:s + blok, None, 1] - nodes[None, :, 1])
        d[np.arange(d.shape[0]), np.arange(s, s + d.shape[0])] = np.inf
        idx = np.argpartition(d, k - 1, axis=1)[:, :k]
        for i in range(d.shape[0]):
            for j in idx[i]:
                if d[i, j] <= max_edge:
                    kandidat.append((min(s + i, int(j)), max(s + i, int(j))))
    if not kandidat:
        return np.empty((0, 2), dtype=int)
    kandidat = np.unique(np.array(kandidat, dtype=int), axis=0)
    return kandidat[_edges_min_clearance(nodes, kandidat, clr, grid) >= r_safe * 0.95]


def _jembatani(nodes, edges, clr, grid, r_safe, max_bridge):
    """Sambung komponen terpisah lewat sisi terpendek yang punya garis pandang aman."""
    comp = _components(len(nodes), edges)
    tambah = 0
    if len(np.unique(comp)) > 1:
        d = np.hypot(nodes[:, None, 0] - nodes[None, :, 0], nodes[:, None, 1] - nodes[None, :, 1])
        ii, jj = np.nonzero(np.triu(d <= max_bridge, 1))
        for t in np.argsort(d[ii, jj]):
            a, b = int(ii[t]), int(jj[t])
            if comp[a] == comp[b]:
                continue
            cand = np.array([[a, b]])
            if _edges_min_clearance(nodes, cand, clr, grid)[0] >= r_safe * 0.95:
                edges = np.vstack((edges, cand)) if len(edges) else cand
                comp[comp == comp[b]] = comp[a]
                tambah += 1
    return edges, tambah


def bangun_prm(grid, blocked, r_safe, node_density=6.0, k=10, max_edge=1.5, seed=1, expand_rounds=3, max_bridge=3.0,
               min_komponen=5):
    """PRM dari `blocked` (True = rintangan). Mengembalikan (Roadmap, info)."""
    t0 = time.perf_counter()
    rng = np.random.default_rng(seed)
    clr = clearance_map(blocked, grid.res, max(1.2, r_safe + 0.5))
    ok = ~blocked & (clr >= r_safe)
    luas = float(ok.sum()) * grid.res ** 2
    if luas < 0.5:
        raise ValueError('PRM kosong: ruang bebas aman terlalu sempit')
    nodes = _sampel(grid, ok, int(round(node_density * luas)), rng)
    n_awal = len(nodes)
    edges = _sisi_knn(nodes, k, max_edge, grid, clr, r_safe)
    putaran = 0
    for putaran in range(1, expand_rounds + 1):
        comp = _components(len(nodes), edges)
        _, inv = np.unique(comp, return_inverse=True)
        ukuran = np.bincount(inv)
        if len(ukuran) == 1:
            putaran -= 1
            break
        luar = nodes[inv != ukuran.argmax()]
        baru = (np.repeat(luar, 3, axis=0) + rng.normal(0.0, max_edge / 2.0, (len(luar) * 3, 2)))
        baru = baru[_aman(grid, clr, baru, r_safe)]
        if len(baru) == 0:
            break
        nodes = np.vstack((nodes, baru))
        edges = _sisi_knn(nodes, k, max_edge, grid, clr, r_safe)
    n_ekspansi = len(nodes) - n_awal
    edges, jembatan = _jembatani(nodes, edges, clr, grid, r_safe, max_bridge)

    comp = _components(len(nodes), edges)
    _, inv = np.unique(comp, return_inverse=True)
    ukuran = np.bincount(inv)
    keep = ukuran[inv] >= min(min_komponen, ukuran.max())
    if not keep.all():
        remap = np.cumsum(keep) - 1
        edges = remap[edges[keep[edges[:, 0]] & keep[edges[:, 1]]]]
        nodes = nodes[keep]
        ukuran = np.bincount(np.unique(_components(len(nodes), edges), return_inverse=True)[1])
    if len(edges):
        edges = np.unique(np.sort(edges, axis=1), axis=0)
    panjang = np.hypot(*(nodes[edges[:, 1]] - nodes[edges[:, 0]]).T) if len(edges) else np.zeros(1)
    info = dict(node_awal=n_awal, node_ekspansi=n_ekspansi, putaran_ekspansi=putaran, sisi_jembatan=jembatan,
                node=len(nodes), sisi=len(edges), komponen=len(ukuran), komponen_terbesar=int(ukuran.max()),
                panjang_sisi_rata2_m=float(panjang.mean()), waktu_bangun_s=time.perf_counter() - t0, r_safe=r_safe,
                node_density=node_density, k=k, max_edge=max_edge, seed=seed)
    return Roadmap(nodes, edges, r_safe, info), info


def build_roadmap(grid, robot_radius=0.27, margin=0.05, **kw):
    """PRM statis dari peta (rintangan DAN sel tak diketahui sama-sama tidak boleh dilalui)."""
    return bangun_prm(grid, grid.data != 0, robot_radius + margin, **kw)[0]


def bangun_live(grid_live, zones=(), block_cost=99.0, margin=0.05, **kw):
    """PRM dari costmap HIDUP: rintangan dinamis dan zona orang dihitung sebagai rintangan, jadi graf melingkari
    keduanya. Costmap sudah memuat jari-jari robot (sel inscribed >= block_cost), cukup `margin` sisa."""
    blocked = (grid_live.data >= block_cost) | (grid_live.data < 0)
    for z in zones:
        x, y, _, _, a_dep, a_sam = z
        m = 1.1 * max(a_dep, a_sam)
        c0, r0 = grid_live.to_cells(np.array([x - m, y - m]))
        c1, r1 = grid_live.to_cells(np.array([x + m, y + m]))
        c0, r0, c1, r1 = max(0, int(c0)), max(0, int(r0)), min(grid_live.w - 1, int(c1)), min(grid_live.h - 1, int(r1))
        if c0 > c1 or r0 > r1:
            continue
        cc, rr = np.meshgrid(np.arange(c0, c1 + 1), np.arange(r0, r1 + 1))
        pts = grid_live.to_world(cc.ravel(), rr.ravel())
        blocked[rr.ravel(), cc.ravel()] |= zona_q(pts, [z]) < 1.0
    return bangun_prm(grid_live, blocked, margin, **kw)
