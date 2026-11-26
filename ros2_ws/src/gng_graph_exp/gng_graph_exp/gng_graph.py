"""
Growing Neural Gas (GNG, Fritzke 1995) dari peta hunian, sebagai roadmap global planner.

GNG klasik (bukan DBL-GNG): jaringan node tumbuh yang belajar sebaran titik ruang bebas. Numpy murni, ber-seed:

  1. Clearance eksak dari clearance_map. Sel tak diketahui dan luar peta dianggap rintangan.
  2. Sinyal masukan = titik acak seragam di sel bebas dengan clearance >= radius aman robot.
  3. Loop GNG: pemenang s1 dan runner-up s2 -> geser s1 (eps_b) dan tetangganya (eps_n), umur sisi s1 naik, sisi s1-s2 dibuat/diumurkan
     ulang, sisi lebih tua dari age_max dibuang, node tanpa sisi dibuang; tiap `lam` sinyal sisipkan node baru di antara node
     ber-error terbesar dan tetangganya; error semua node meluruh (decay). Berhenti saat max_nodes tercapai dan sinyal habis.
  4. Pasca-proses: node di bawah radius aman dibuang, sisi yang clearance sepanjang garisnya < 0,95 x radius aman dibuang,
     komponen terpisah dijembatani lewat sisi aman terpendek, komponen < min_komponen node dibuang.

Hasilnya `Roadmap` yang sama dengan DBL-GNG (graph_planner.Roadmap), jadi A*, biaya costmap, zona orang, dan penghalusan jalur memakai
kode yang persis sama. Beda dengan DBL-GNG: tanpa dua lapis bobot/jarak ganda dan tanpa penyegaran lokal; beda dengan Voronoi/PRM:
node mengikuti kerapatan sinyal (tersebar rata) dan sisi dibentuk oleh pembelajaran (Competitive Hebbian Learning), bukan k-NN.
"""
import time

import numpy as np

from .graph_planner import Roadmap, _components, _edges_min_clearance, clearance_map, zona_q

SPASI_TARGET = 0.32            # jarak antar node yang dituju saat max_nodes otomatis (sama dengan DBL-GNG)
MIN_NODE, MAKS_NODE = 300, 1500


def _sampel(grid, ok, jumlah, rng):
    """`jumlah` titik dunia acak seragam di sel `ok` (True = boleh), dijitter di dalam sel."""
    rr, cc = np.nonzero(ok)
    pilih = rng.integers(0, len(rr), size=jumlah)
    return grid.to_world(cc[pilih], rr[pilih]) + (rng.random((jumlah, 2)) - 0.5) * grid.res


def latih_gng(sinyal, max_nodes, lam=100, eps_b=0.2, eps_n=0.006, age_max=50, alpha=0.5, decay=0.995):
    """GNG Fritzke pada array sinyal (N, 2) yang sudah diacak. Mengembalikan (node (n, 2), sisi (m, 2))."""
    w = np.zeros((max_nodes, 2))
    err = np.zeros(max_nodes)
    hidup = np.zeros(max_nodes, bool)
    umur = np.zeros((max_nodes, max_nodes), np.int32)     # umur sisi; -1 = tidak ada sisi
    umur[:] = -1
    w[:2], hidup[:2] = sinyal[:2], True
    for t, x in enumerate(sinyal[2:], 1):
        idx = np.flatnonzero(hidup)
        d2 = ((w[idx] - x) ** 2).sum(1)
        o = np.argpartition(d2, 1)[:2] if len(idx) > 2 else np.argsort(d2)
        o = o[np.argsort(d2[o])]
        s1, s2 = idx[o[0]], idx[o[1]]
        err[s1] += d2[o[0]]
        w[s1] += eps_b * (x - w[s1])
        tet = np.flatnonzero(umur[s1] >= 0)
        w[tet] += eps_n * (x - w[tet])
        umur[s1, tet] += 1
        umur[tet, s1] += 1
        umur[s1, s2] = umur[s2, s1] = 0
        tua = tet[umur[s1, tet] > age_max]
        umur[s1, tua] = umur[tua, s1] = -1
        for n in np.concatenate(([s1], tua)):               # node tanpa sisi dibuang
            if hidup[n] and not (umur[n] >= 0).any():
                hidup[n] = False
        if t % lam == 0 and hidup.sum() < max_nodes:
            idx = np.flatnonzero(hidup)
            q = idx[err[idx].argmax()]
            nb = np.flatnonzero(umur[q] >= 0)
            if len(nb):
                f = nb[err[nb].argmax()]
                r = np.flatnonzero(~hidup)[0]
                w[r] = 0.5 * (w[q] + w[f])
                umur[q, f] = umur[f, q] = -1
                umur[q, r] = umur[r, q] = umur[f, r] = umur[r, f] = 0
                err[q] *= alpha
                err[f] *= alpha
                err[r] = err[q]
                hidup[r] = True
        err[hidup] *= decay
    idx = np.flatnonzero(hidup)
    peta = -np.ones(max_nodes, int)
    peta[idx] = np.arange(len(idx))
    a, b = np.nonzero(np.triu(umur >= 0, 1))
    return w[idx], np.stack((peta[a], peta[b]), 1) if len(a) else np.empty((0, 2), int)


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


def tentukan_node(luas, max_nodes=0):
    """max_nodes <= 0 -> otomatis dari luas ruang aman (jarak ~0,32 m), dibatasi 300..1500."""
    return int(max_nodes) if max_nodes > 0 else int(min(MAKS_NODE, max(MIN_NODE, round(luas / SPASI_TARGET ** 2))))


def bangun_gng(grid, blocked, r_safe, max_nodes=0, sinyal_per_node=110, lam=100, eps_b=0.2, eps_n=0.006, age_max=50,
               seed=1, max_bridge=3.0, min_komponen=5):
    """GNG dari `blocked` (True = rintangan). Mengembalikan (Roadmap, info)."""
    t0 = time.perf_counter()
    rng = np.random.default_rng(seed)
    clr = clearance_map(blocked, grid.res, max(1.2, r_safe + 0.5))
    ok = ~blocked & (clr >= r_safe)
    luas = float(ok.sum()) * grid.res ** 2
    if luas < 0.5:
        raise ValueError('GNG kosong: ruang bebas aman terlalu sempit')
    n_max = tentukan_node(luas, max_nodes)
    n_sinyal = max(2 * lam, int(n_max * sinyal_per_node))
    nodes, edges = latih_gng(_sampel(grid, ok, n_sinyal, rng), n_max, lam, eps_b, eps_n, age_max)
    n_latih, s_latih = len(nodes), len(edges)

    # pasca-proses: buang node/sisi yang tidak aman, jembatani, buang komponen kecil
    c, r = grid.to_cells(nodes)
    dalam = (c >= 0) & (c < grid.w) & (r >= 0) & (r < grid.h)
    aman = np.zeros(len(nodes), bool)
    aman[dalam] = clr[r[dalam], c[dalam]] >= r_safe
    if not aman.all():
        peta = np.cumsum(aman) - 1
        edges = peta[edges[aman[edges[:, 0]] & aman[edges[:, 1]]]]
        nodes = nodes[aman]
    if len(edges):
        edges = edges[_edges_min_clearance(nodes, edges, clr, grid) >= r_safe * 0.95]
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
    info = dict(node_latih=n_latih, sisi_latih=s_latih, sisi_jembatan=jembatan, node=len(nodes), sisi=len(edges),
                komponen=len(ukuran), komponen_terbesar=int(ukuran.max()), panjang_sisi_rata2_m=float(panjang.mean()),
                waktu_bangun_s=time.perf_counter() - t0, r_safe=r_safe, max_nodes=n_max, sinyal=n_sinyal, seed=seed)
    return Roadmap(nodes, edges, r_safe, info), info


def build_roadmap(grid, robot_radius=0.27, margin=0.05, **kw):
    """GNG statis dari peta (rintangan DAN sel tak diketahui sama-sama tidak boleh dilalui)."""
    return bangun_gng(grid, grid.data != 0, robot_radius + margin, **kw)[0]


def bangun_live(grid_live, zones=(), block_cost=99.0, margin=0.05, **kw):
    """GNG dari costmap HIDUP: rintangan dinamis dan zona orang dihitung sebagai rintangan, jadi graf melingkari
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
    return bangun_gng(grid_live, blocked, margin, **kw)
