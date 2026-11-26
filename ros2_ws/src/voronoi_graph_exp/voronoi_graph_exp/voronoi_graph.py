"""
Graf Voronoi umum (Generalized Voronoi Diagram, GVD) dari peta hunian, sebagai roadmap global planner.

GVD = himpunan titik ruang bebas yang jaraknya ke DUA rintangan (atau lebih) sama: "tulang punggung" ruang bebas yang
menjauhi dinding sejauh mungkin. Dibangun di grid dengan numpy murni (scipy di komputer ini tidak kompatibel dengan numpy 2):

  1. Seed = sel rintangan di tepi ruang bebas (sel tak diketahui dan luar peta dianggap rintangan).
  2. Jump Flooding Algorithm (vektor numpy) -> seed terdekat tiap sel, jadi jarak ke rintangan (clearance) dan "sel Voronoi".
  3. Sel GVD = sel bebas yang tetangganya punya seed terdekat BERJAUHAN (>= sep_min): di situlah dua rintangan berbeda
     sama dekat. Sel dengan clearance < radius aman robot dibuang (robot tidak muat).
  4. Penipisan Zhang-Suen -> kerangka selebar 1 piksel. Cabang pendek (< spur_len, sisa diskretisasi) dipangkas.
  5. Node: percabangan + ujung + titik tiap node_step meter di sepanjang kerangka; sisi = sel kerangka yang bersebelahan.
  6. Sisi yang clearance-nya kurang dibuang, komponen terpisah dijembatani bila ada garis pandang aman.

Hasilnya `Roadmap` yang sama dengan DBL-GNG (graph_planner.Roadmap), jadi A*, biaya costmap, zona orang, dan penghalusan
jalur memakai kode yang persis sama.
"""
import time
from collections import deque

import numpy as np

from .graph_planner import Roadmap, _components, _edges_min_clearance, zona_q


# ======================================================================================
# Jarak ke rintangan + sel Voronoi (Jump Flooding)
# ======================================================================================
def _jfa(seed):
    """Koordinat (baris, kolom) seed terdekat tiap sel, dan jarak kuadratnya (sel^2). Sel tanpa seed: -1."""
    h, w = seed.shape
    sr = np.full((h, w), -1, dtype=np.int32)
    sc = np.full((h, w), -1, dtype=np.int32)
    rr, cc = np.nonzero(seed)
    sr[rr, cc], sc[rr, cc] = rr, cc
    big = np.int32(2 ** 30)
    yy, xx = np.mgrid[0:h, 0:w].astype(np.int32)
    d2 = np.where(seed, np.int32(0), big)
    k = 1
    while k * 2 < max(h, w):
        k *= 2
    steps = []
    while k >= 1:
        steps.append(k)
        k //= 2
    steps += [2, 1]                                     # putaran tambahan (JFA+2) mengurangi galat seed
    for k in steps:
        nr, nc, nd = sr.copy(), sc.copy(), d2.copy()
        for dy in (-k, 0, k):
            for dx in (-k, 0, k):
                if dy == 0 and dx == 0:
                    continue
                y0, y1, x0, x1 = max(0, -dy), min(h, h - dy), max(0, -dx), min(w, w - dx)
                if y0 >= y1 or x0 >= x1:
                    continue
                cr = sr[y0 + dy:y1 + dy, x0 + dx:x1 + dx]
                cc_ = sc[y0 + dy:y1 + dy, x0 + dx:x1 + dx]
                dd = np.where(cr >= 0, (yy[y0:y1, x0:x1] - cr) ** 2 + (xx[y0:y1, x0:x1] - cc_) ** 2, big)
                lebih = dd < nd[y0:y1, x0:x1]
                nd[y0:y1, x0:x1][lebih] = dd[lebih]
                nr[y0:y1, x0:x1][lebih] = cr[lebih]
                nc[y0:y1, x0:x1][lebih] = cc_[lebih]
        sr, sc, d2 = nr, nc, nd
    return sr, sc, d2


def peta_gvd(blocked, res, r_safe, sep_min):
    """(mask GVD tebal 2 sel, clearance dalam meter) untuk grid `blocked` (True = rintangan). Luar grid = rintangan."""
    free = ~blocked
    if not free.any():
        return np.zeros_like(free), np.zeros(free.shape)
    # potong ke kotak yang memuat ruang bebas (+ tepi rintangan) supaya JFA tidak menghitung dunia kosong
    rows, cols = np.nonzero(free)
    r0, r1 = max(0, rows.min() - 2), min(free.shape[0], rows.max() + 3)
    c0, c1 = max(0, cols.min() - 2), min(free.shape[1], cols.max() + 3)
    bl = np.pad(blocked[r0:r1, c0:c1], 1, constant_values=True)
    fr = ~bl
    tepi = np.zeros_like(bl)
    tepi[1:-1, 1:-1] = bl[1:-1, 1:-1] & (fr[:-2, 1:-1] | fr[2:, 1:-1] | fr[1:-1, :-2] | fr[1:-1, 2:])
    tepi[0, :] = tepi[-1, :] = tepi[:, 0] = tepi[:, -1] = True              # bingkai luar = rintangan
    sr, sc, d2 = _jfa(tepi)
    clr = np.sqrt(d2.astype(np.float64)) * res
    clr[bl] = 0.0

    ok = fr & (clr >= r_safe)
    sep2 = (sep_min / res) ** 2
    gvd = np.zeros_like(fr)
    h, w = fr.shape
    for dy, dx in ((0, 1), (1, 0), (1, 1), (1, -1)):                        # pasangan tetangga: tiap sel dicek ke 4 arah
        y0, y1, x0, x1 = 0, h - dy, max(0, -dx), min(w, w - dx)
        a = (slice(y0, y1), slice(x0, x1))
        b = (slice(y0 + dy, y1 + dy), slice(x0 + dx, x1 + dx))
        sep = (sr[a] - sr[b]).astype(np.int64) ** 2 + (sc[a] - sc[b]).astype(np.int64) ** 2
        pasang = ok[a] & ok[b] & (sep >= sep2)
        gvd[a] |= pasang
        gvd[b] |= pasang
    full_g = np.zeros(blocked.shape, dtype=bool)
    full_c = np.zeros(blocked.shape)
    full_g[r0:r1, c0:c1] = gvd[1:-1, 1:-1]
    full_c[r0:r1, c0:c1] = clr[1:-1, 1:-1]
    return full_g, full_c


# ======================================================================================
# Penipisan -> graf piksel -> pemangkasan -> node dan sisi
# ======================================================================================
def _zhang_suen(img):
    img = img.astype(np.uint8)
    while True:
        berubah = False
        for it in (0, 1):
            p = np.pad(img, 1)
            P2, P3, P4, P5 = p[:-2, 1:-1], p[:-2, 2:], p[1:-1, 2:], p[2:, 2:]
            P6, P7, P8, P9 = p[2:, 1:-1], p[2:, :-2], p[1:-1, :-2], p[:-2, :-2]
            nb = [P2, P3, P4, P5, P6, P7, P8, P9]
            B = sum(n.astype(np.int16) for n in nb)
            seq = nb + [P2]
            A = sum(((seq[i] == 0) & (seq[i + 1] == 1)).astype(np.int16) for i in range(8))
            c = ((P2 * P4 * P6 == 0) & (P4 * P6 * P8 == 0)) if it == 0 else ((P2 * P4 * P8 == 0) & (P2 * P6 * P8 == 0))
            rm = (img == 1) & (B >= 2) & (B <= 6) & (A == 1) & c
            if rm.any():
                img[rm] = 0
                berubah = True
        if not berubah:
            return img.astype(bool)


def _graf_piksel(sk):
    rows, cols = np.nonzero(sk)
    n = len(rows)
    idx = -np.ones(sk.shape, dtype=np.int64)
    idx[rows, cols] = np.arange(n)
    h, w = sk.shape
    nb = [set() for _ in range(n)]
    for dy, dx in ((0, 1), (1, 0), (1, 1), (1, -1)):
        r2, c2 = rows + dy, cols + dx
        ok = (r2 < h) & (c2 >= 0) & (c2 < w)
        j = np.full(n, -1)
        j[ok] = idx[r2[ok], c2[ok]]
        for a in np.nonzero(j >= 0)[0]:
            b = int(j[a])
            nb[int(a)].add(b)
            nb[b].add(int(a))
    return rows, cols, nb


def _pangkas(nb, hidup, spur_pix, cl, res, corner_ratio=0.5, maks_m=2.5, putaran=5):
    """Hapus cabang buntu yang bukan "jalan" sungguhan:
      - lebih pendek dari spur_pix piksel (sisa diskretisasi), atau
      - ranting sudut: clearance turun tajam menuju ujungnya (sudut ruangan / ujung perabot): selisih clearance percabangan-ujung
        >= corner_ratio x panjang cabang (sumbu koridor buntu: clearance hampir konstan, tidak dipangkas), panjang <= maks_m."""
    maks_pix = max(spur_pix, int(maks_m / res))
    for _ in range(putaran):
        ada = False
        for e in [i for i in range(len(nb)) if hidup[i] and len(nb[i]) == 1]:
            if not hidup[e] or len(nb[e]) != 1:
                continue
            rantai, prev, cur, junc = [e], e, next(iter(nb[e])), None
            while len(rantai) <= maks_pix:
                if len(nb[cur]) >= 3:
                    junc = cur
                    break
                rantai.append(cur)
                nx = [v for v in nb[cur] if v != prev]
                if not nx:
                    break
                prev, cur = cur, nx[0]
            if len(rantai) > maks_pix:
                continue
            panjang = len(rantai) * res
            pendek = len(rantai) <= spur_pix
            sudut = junc is not None and (cl[junc] - cl[e]) >= corner_ratio * panjang
            if not (pendek or sudut):
                continue
            for i in rantai:
                hidup[i] = False
                for v in nb[i]:
                    nb[v].discard(i)
                nb[i] = set()
            ada = True
        if not ada:
            break


def _haluskan(pts, jendela):
    """Rata-rata bergerak titik-titik polyline (ujung tetap), meredam zig-zag piksel."""
    n = len(pts)
    if n < 3 or jendela < 1:
        return pts
    out = pts.copy()
    for i in range(1, n - 1):
        w = min(jendela, i, n - 1 - i)
        out[i] = pts[i - w:i + w + 1].mean(axis=0)
    return out


def _resample_rata(pts, step):
    """Bagi polyline menjadi n ruas SAMA PANJANG (n = round(panjang / step)); mengembalikan titik termasuk kedua ujung."""
    seg = np.hypot(*np.diff(pts, axis=0).T)
    cum = np.concatenate(([0.0], np.cumsum(seg)))
    n = max(1, int(round(cum[-1] / step)))
    s = np.linspace(0.0, cum[-1], n + 1)
    return np.stack([np.interp(s, cum, pts[:, 0]), np.interp(s, cum, pts[:, 1])], axis=1)


def _rantai_graf(grid, rows, cols, nb, hidup, step_m, clr, r_safe):
    """Graf dari kerangka lewat RANTAI: kunci = percabangan (satu titik di pusat gugus) dan ujung; tiap rantai kunci->kunci
    dihaluskan lalu dibagi rata tiap ~step_m. Hasil: node tepat di percabangan/ujung, jarak antar node seragam, jalur mulus."""
    n = len(rows)
    deg = np.array([len(nb[i]) if hidup[i] else 0 for i in range(n)])
    kunci = -np.ones(n, dtype=np.int64)                 # id gugus kunci tiap piksel (-1 = bukan kunci)
    pos, nk = [], 0
    pts_w = grid.to_world(cols, rows)
    for s0 in np.nonzero((deg >= 3) | (deg == 1))[0]:
        if kunci[s0] >= 0:
            continue
        gugus, dq = [], deque([int(s0)])
        kunci[s0] = nk
        while dq:
            u = dq.popleft()
            gugus.append(u)
            if deg[u] >= 3:                             # percabangan: gabungkan piksel berderajat >= 3 yang bersebelahan
                for v in nb[u]:
                    if deg[v] >= 3 and kunci[v] < 0:
                        kunci[v] = nk
                        dq.append(v)
        pos.append(pts_w[gugus].mean(axis=0))
        nk += 1
    rantai = []                                         # (kunci A, kunci B, piksel antara)
    dikunjungi = np.zeros(n, dtype=bool)

    def telusuri(p, q):
        jalur, prev, cur = [], p, q
        while hidup[cur] and kunci[cur] < 0 and not dikunjungi[cur]:
            dikunjungi[cur] = True
            jalur.append(cur)
            nx = [v for v in nb[cur] if v != prev]
            if not nx:
                return jalur, None
            prev, cur = cur, nx[0]
        return jalur, (int(kunci[cur]) if kunci[cur] >= 0 else None)

    for p in np.nonzero(kunci >= 0)[0]:
        for q in nb[p]:
            if kunci[q] == kunci[p]:
                continue
            if kunci[q] >= 0:                           # dua gugus kunci bersebelahan langsung
                rantai.append((int(kunci[p]), int(kunci[q]), []))
                continue
            if dikunjungi[q]:
                continue
            jalur, b = telusuri(p, q)
            if b is not None:
                rantai.append((int(kunci[p]), b, jalur))
    for s0 in np.nonzero(hidup & (kunci < 0) & ~dikunjungi)[0]:   # lingkaran tanpa kunci: beri satu kunci
        if dikunjungi[s0]:
            continue
        kunci[s0] = nk
        pos.append(pts_w[s0])
        nk += 1
        q = next(iter(nb[s0]))
        jalur, b = telusuri(s0, q)
        if b is not None:
            rantai.append((nk - 1, b, jalur))

    def clr_di(P):
        c, r = grid.to_cells(P)
        return clr[np.clip(r, 0, grid.h - 1), np.clip(c, 0, grid.w - 1)]

    nodes = [np.asarray(p) for p in pos]
    edges = set()
    jendela = max(1, int(round(0.15 / grid.res)))       # ±0,15 m
    for a, b, jalur in rantai:
        if a == b and len(jalur) < 4:
            continue
        poli = np.vstack([pos[a][None], pts_w[jalur] if jalur else np.empty((0, 2)), pos[b][None]])
        P = _resample_rata(_haluskan(poli, jendela), step_m)
        if float(clr_di(P).min()) < r_safe * 0.97:      # penghalusan terlalu dekat rintangan: pakai jalur piksel asli
            P = _resample_rata(poli, step_m)
        ids = [a] + [len(nodes) + i for i in range(len(P) - 2)] + [b]
        nodes += [P[i] for i in range(1, len(P) - 1)]
        for u, v in zip(ids[:-1], ids[1:]):
            if u != v:
                edges.add((min(u, v), max(u, v)))
    return np.array(nodes), np.array(sorted(edges), dtype=int).reshape(-1, 2)


def _jembatani(nodes, edges, clr, grid, r_safe, max_bridge):
    """Sambung komponen terpisah lewat sisi terpendek yang punya garis pandang aman."""
    k = len(nodes)
    comp = _components(k, edges)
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


def bangun_voronoi(grid, blocked, r_safe, node_step=0.25, sep_min=0.30, spur_len=0.5, corner_ratio=0.5, max_bridge=3.0,
                   min_komponen=5):
    """Graf Voronoi dari `blocked` (True = rintangan). Mengembalikan (Roadmap, info)."""
    t0 = time.perf_counter()
    res = grid.res
    gvd, clr = peta_gvd(blocked, res, r_safe, sep_min)
    n_gvd = int(gvd.sum())
    if n_gvd < 20:
        raise ValueError('graf Voronoi kosong: ruang bebas aman terlalu sempit')
    sk = _zhang_suen(gvd)
    rows, cols, nb = _graf_piksel(sk)
    hidup = np.ones(len(rows), dtype=bool)
    _pangkas(nb, hidup, max(1, int(round(spur_len / res))), clr[rows, cols], res, corner_ratio)
    if hidup.sum() < 10:
        raise ValueError('graf Voronoi kosong setelah pemangkasan')
    nodes, edges = _rantai_graf(grid, rows, cols, nb, hidup, node_step, clr, r_safe)
    n_awal, e_awal = len(nodes), len(edges)
    if len(edges):
        edges = edges[_edges_min_clearance(nodes, edges, clr, grid) >= r_safe * 0.95]
    e_valid = len(edges)
    edges, jembatan = _jembatani(nodes, edges, clr, grid, r_safe, max_bridge)
    k = len(nodes)
    comp = _components(k, edges)
    _, inv = np.unique(comp, return_inverse=True)
    ukuran = np.bincount(inv)
    keep = ukuran[inv] >= min(min_komponen, ukuran.max())
    if not keep.all():
        remap = np.cumsum(keep) - 1
        edges = remap[edges[keep[edges[:, 0]] & keep[edges[:, 1]]]]
        nodes = nodes[keep]
        k = len(nodes)
        comp = _components(k, edges)
        ukuran = np.bincount(np.unique(comp, return_inverse=True)[1])
    if len(edges):
        edges = np.unique(np.sort(edges, axis=1), axis=0)
    panjang = np.hypot(*(nodes[edges[:, 1]] - nodes[edges[:, 0]]).T) if len(edges) else np.zeros(1)
    info = dict(piksel_gvd=n_gvd, piksel_kerangka=int(hidup.sum()), node_awal=n_awal, sisi_awal=e_awal, sisi_valid=e_valid,
                sisi_jembatan=jembatan, node=k, sisi=len(edges), komponen=len(ukuran),
                komponen_terbesar=int(ukuran.max()) if len(ukuran) else 0, panjang_sisi_rata2_m=float(panjang.mean()),
                waktu_bangun_s=time.perf_counter() - t0, r_safe=r_safe, node_step=node_step, sep_min=sep_min,
                spur_len=spur_len, corner_ratio=corner_ratio)
    return Roadmap(nodes, edges, r_safe, info), info


def build_roadmap(grid, robot_radius=0.27, margin=0.05, **kw):
    """Graf Voronoi statis dari peta (rintangan DAN sel tak diketahui sama-sama tidak boleh dilalui)."""
    return bangun_voronoi(grid, grid.data != 0, robot_radius + margin, **kw)[0]


def bangun_live(grid_live, zones=(), block_cost=99.0, margin=0.05, **kw):
    """Graf Voronoi dari costmap HIDUP: rintangan dinamis dan zona orang dihitung sebagai rintangan, jadi graf melingkari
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
    return bangun_voronoi(grid_live, blocked, margin, **kw)
