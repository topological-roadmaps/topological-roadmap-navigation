"""
DBL-GNG: Distributed Batch Learning Growing Neural Gas.

Sumber metode : Siow, Saputra, Obo, Kubota, "Distributed Batch Learning of Growing Neural Gas for
                Quick and Efficient Clustering", Mathematics 12(12):1909, 2024.
                https://www.mdpi.com/2227-7390/12/12/1909
Kode acuan    : https://github.com/CornerSiow/DBL-GNG (MIT License, Copyright (c) 2024 Corner Siow)
                Salinan acuan ada di third_party/DBL-GNG/. File ini ADAPTASI, bukan salinan: alur
                algoritma sama (node awal tersebar, pembelajaran batch lewat operasi matriks, penambahan
                node berkelompok, pemotongan sisi lemah), dengan perbaikan:
                  - addNewNode() acuan memakai variabel global `gng`; di sini memakai self.E.
                  - tanpa matriks N x M padat (memakai bincount + pemrosesan per potongan), jadi muat
                    untuk puluhan ribu titik.
                  - generator acak dengan seed -> hasil dapat diulang (penting untuk eksperimen).
Hanya numpy.

Pemakaian:
    gng = DBLGNG(dim=2, max_nodes=600, seed=1)
    gng.fit(titik, epochs=60, n_start=12)
    gng.W        # (K, dim) posisi node
    gng.edges    # (E, 2) indeks node, i < j
"""
import numpy as np


class DBLGNG:
    def __init__(self, dim=2, max_nodes=500, alpha=0.5, beta=0.01, delta=0.5, rho=0.5,
                 seed=0, chunk=4096):
        self.dim = int(dim)
        self.max_nodes = int(max_nodes)
        self.alpha = float(alpha)        # laju belajar node pemenang (L1 di acuan)
        self.beta = float(beta)          # laju belajar tetangga pemenang (L2 di acuan)
        self.delta = float(delta)        # peluruhan error tiap epoch
        self.rho = float(rho)            # faktor error node baru
        self.eps = 1e-4
        self.chunk = int(chunk)
        self.rng = np.random.default_rng(seed)
        self.W = np.empty((0, self.dim))
        self.E = np.empty(0)
        self.S = np.zeros((0, 0))
        self.cnt = np.empty(0)
        self.edges = np.empty((0, 2), dtype=int)
        self.history = []                # (epoch, jumlah node, galat kuantisasi rata-rata)

    # ------------------------------------------------------------------ inisialisasi
    def init_distributed(self, data, n_start=10):
        """Node awal tersebar: tiap titik awal diambil dari area terjauh dari titik awal sebelumnya."""
        data = np.array(data[:, :self.dim], dtype=np.float64)
        self.rng.shuffle(data)
        n_start = max(1, min(int(n_start), len(data) // 4))
        batch = max(3, len(data) // n_start)
        nodes, edges, temp = [], [], data
        for i in range(n_start):
            if len(temp) < 4:
                break
            cur = temp[self.rng.integers(max(0, len(temp) - batch), len(temp))]
            order = np.argsort(((temp - cur) ** 2).sum(axis=1))
            nodes += [cur, temp[order[min(2, len(order) - 1)]]]     # tetangga: titik terdekat ke-3
            edges.append((len(nodes) - 2, len(nodes) - 1))
            temp = temp[order[batch:]]                              # buang area sekitar node ini
        self.W = np.array(nodes, dtype=np.float64)
        self.edges = np.array(edges, dtype=int).reshape(-1, 2)
        self.E = np.zeros(len(self.W))
        self.S = np.zeros((len(self.W), len(self.W)))
        self.cnt = np.zeros(len(self.W))

    # ------------------------------------------------------------------ satu epoch
    def _adjacency(self, m):
        adj = np.zeros((m, m))
        if len(self.edges):
            adj[self.edges[:, 0], self.edges[:, 1]] = 1.0
            adj[self.edges[:, 1], self.edges[:, 0]] = 1.0
        return adj

    def _winners(self, X):
        n = len(X)
        s1 = np.empty(n, dtype=int)
        s2 = np.empty(n, dtype=int)
        d1 = np.empty(n)
        w2 = (self.W ** 2).sum(axis=1)
        for a in range(0, n, self.chunk):
            x = X[a:a + self.chunk]
            d2 = (x ** 2).sum(axis=1)[:, None] + w2[None, :] - 2.0 * (x @ self.W.T)
            np.maximum(d2, 0.0, out=d2)
            rows = np.arange(len(x))
            part = np.argpartition(d2, 1, axis=1)[:, :2]
            vals = d2[rows[:, None], part]
            swap = vals[:, 0] > vals[:, 1]
            first = np.where(swap, part[:, 1], part[:, 0])
            second = np.where(swap, part[:, 0], part[:, 1])
            s1[a:a + len(x)], s2[a:a + len(x)] = first, second
            d1[a:a + len(x)] = np.sqrt(d2[rows, first] + self.eps)
        return s1, s2, d1

    def learn_epoch(self, X):
        """Pembelajaran batch: semua sampel sekaligus (operasi matriks), lalu perbarui jaringan."""
        m = len(self.W)
        s1, s2, d1 = self._winners(X)
        cnt = np.bincount(s1, minlength=m).astype(np.float64)
        sx = np.stack([np.bincount(s1, weights=X[:, k], minlength=m) for k in range(self.dim)], axis=1)

        self.E += self.alpha * np.bincount(s1, weights=d1, minlength=m)
        adj = self._adjacency(m)
        a2 = adj @ cnt                                           # aktivasi tetangga
        dw1 = self.alpha * (sx - self.W * cnt[:, None])          # tarik node pemenang
        dw2 = self.beta * (adj @ sx - self.W * a2[:, None])      # tarik tetangga pemenang
        self.W = self.W + dw1 / (cnt + self.eps)[:, None] + dw2 / (a2 + self.eps)[:, None]

        # sisi baru = pasangan (pemenang 1, pemenang 2) yang teramati pada batch ini; bobot = jumlah sampel
        s = np.zeros((m, m))
        np.add.at(s, (s1, s2), 1.0)
        self.S = s + s.T
        self.cnt = cnt
        iu = np.triu(self.S > 0, 1)
        self.edges = np.argwhere(iu)

        self._remove_isolated()
        self.E *= self.delta
        if self.rng.random() > 0.9:
            self._remove_inactive()
        self._add_nodes()
        return float(d1.mean())

    # ------------------------------------------------------------------ operasi struktur
    def _delete_nodes(self, keep):
        if keep.all():
            return
        remap = np.cumsum(keep) - 1
        if len(self.edges):
            ok = keep[self.edges[:, 0]] & keep[self.edges[:, 1]]
            self.edges = remap[self.edges[ok]]
        self.W, self.E, self.cnt = self.W[keep], self.E[keep], self.cnt[keep]
        self.S = self.S[np.ix_(keep, keep)]

    def _remove_isolated(self):
        deg = np.zeros(len(self.W), dtype=int)
        if len(self.edges):
            np.add.at(deg, self.edges[:, 0], 1)
            np.add.at(deg, self.edges[:, 1], 1)
        self._delete_nodes(deg > 0)

    def _remove_inactive(self):
        self._delete_nodes(self.cnt > 0)

    def _add_nodes(self):
        """Sisipkan node di antara node ber-error terbesar dan tetangganya yang ber-error terbesar."""
        if len(self.E) == 0:
            return
        g = int(np.sum(self.E > np.quantile(self.E, 0.85)))
        for _ in range(g):
            if len(self.W) >= self.max_nodes:
                return
            q1 = int(np.argmax(self.E))
            if self.E[q1] <= 0 or len(self.edges) == 0:
                return
            nb = np.unique(np.concatenate((self.edges[self.edges[:, 0] == q1, 1],
                                           self.edges[self.edges[:, 1] == q1, 0])))
            if len(nb) == 0:
                return
            q2 = int(nb[np.argmax(self.E[nb])])
            if self.E[q2] <= 0:
                return
            q3 = len(self.W)
            self.W = np.vstack((self.W, 0.5 * (self.W[q1] + self.W[q2])))
            self.E[q1] *= self.rho
            self.E[q2] *= self.rho
            self.E = np.append(self.E, 0.5 * (self.E[q1] + self.E[q2]))
            self.cnt = np.append(self.cnt, 1.0)
            gone = ((self.edges[:, 0] == q1) & (self.edges[:, 1] == q2)) | \
                   ((self.edges[:, 0] == q2) & (self.edges[:, 1] == q1))
            self.edges = np.vstack((self.edges[~gone], [[min(q1, q3), max(q1, q3)], [min(q2, q3), max(q2, q3)]]))
            self.S = np.pad(self.S, ((0, 1), (0, 1)))
            self.S[q1, q2] = self.S[q2, q1] = 0.0
            self.S[q1, q3] = self.S[q3, q1] = self.S[q2, q3] = self.S[q3, q2] = 1.0

    def cut_edges(self, quantile=0.15):
        """Potong sisi lemah (sedikit sampel mendukung), lalu buang node terisolasi."""
        self._remove_inactive()
        pos = self.S[self.S > 0]
        if len(pos):
            thr = np.quantile(pos, quantile)
            self.edges = np.argwhere(np.triu(self.S >= thr, 1) & (self.S > 0))
        self._remove_isolated()

    # ------------------------------------------------------------------ latih
    def fit(self, data, epochs=60, n_start=12, cut_quantile=0.15, verbose=False):
        X = np.asarray(data, dtype=np.float64)[:, :self.dim]
        self.init_distributed(X, n_start)
        self.history = []
        for ep in range(int(epochs)):
            qe = self.learn_epoch(X)
            self.history.append((ep, len(self.W), qe))
            if verbose:
                print(f'epoch {ep:3d}  node {len(self.W):4d}  sisi {len(self.edges):4d}  QE {qe:.4f}')
        self.cut_edges(cut_quantile)
        return self
