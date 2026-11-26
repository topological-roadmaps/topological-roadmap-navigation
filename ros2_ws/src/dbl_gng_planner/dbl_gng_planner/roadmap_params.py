"""
Parameter roadmap + cache disk, dipakai bersama oleh gng_planner_node dan bangun_roadmap (supaya kunci cache sama).

Jumlah node otomatis (max_nodes <= 0): target jarak antar node ~0,32 m (hasil uji sensitivitas di peta rumah: 1200 node
pada area bebas ~110 m2), dibatasi 300..1500 supaya penyegaran graf di Jetson tetap cepat. Titik data GNG ~6 per node.
"""
import hashlib
import math
import os

import numpy as np

from .graph_planner import Grid, Roadmap, build_roadmap, clearance_map

SPASI_TARGET = 0.32
MIN_NODE, MAKS_NODE = 300, 1500


def tentukan(grid, robot_radius=0.27, margin=0.05, max_nodes=0, sample_step=0.0):
    """Kembalikan (max_nodes, sample_step) yang dipakai. Nilai <= 0 = otomatis dari luas ruang bebas peta."""
    if max_nodes > 0 and sample_step > 0:
        return int(max_nodes), float(sample_step)
    clr = clearance_map(grid.data != 0, grid.res, max_m=robot_radius + margin + 0.15)
    luas = float((clr >= robot_radius + margin).sum()) * grid.res ** 2
    n = int(max_nodes) if max_nodes > 0 else int(min(MAKS_NODE, max(MIN_NODE, round(luas / SPASI_TARGET ** 2))))
    step = float(sample_step) if sample_step > 0 else float(min(0.2, max(0.08, math.sqrt(max(luas, 1.0) / (n * 6.0)))))
    return n, round(step, 3)


def kunci(grid, robot_radius, margin, max_nodes, epochs, n_start, sample_step, seed):
    h = hashlib.sha1(grid.data.tobytes()).hexdigest()[:12]
    return h, hashlib.sha1(f'{h}|{robot_radius}|{margin}|{max_nodes}|{epochs}|{n_start}|{sample_step}|{seed}'
                           .encode()).hexdigest()[:16]


def muat_atau_bangun(grid, cache_dir, robot_radius=0.27, margin=0.05, max_nodes=0, sample_step=0.0, epochs=60,
                     n_start=12, seed=1, log=print):
    """Roadmap dari cache disk bila ada; bila tidak, bangun (beberapa detik sampai ~1 menit di Jetson) lalu simpan."""
    n, step = tentukan(grid, robot_radius, margin, max_nodes, sample_step)
    h, key = kunci(grid, robot_radius, margin, n, epochs, n_start, step, seed)
    cache = os.path.join(os.path.expanduser(cache_dir), f'roadmap_{key}.npz')
    if os.path.exists(cache):
        log(f'Roadmap dimuat dari cache: {cache}')
        return Roadmap.load(cache), h, True
    log(f'Membangun roadmap DBL-GNG (max_nodes={n}, sample_step={step}); sekali saja untuk peta ini...')
    rm = build_roadmap(grid, robot_radius=robot_radius, margin=margin, max_nodes=n, epochs=epochs, n_start=n_start,
                       sample_step=step, seed=seed)
    os.makedirs(os.path.dirname(cache), exist_ok=True)
    tmp = cache + '.tmp.npz'
    rm.save(tmp)
    os.replace(tmp, cache)                                   # tulis atomik: cache tidak pernah setengah jadi
    log('Roadmap: ' + ', '.join(f'{k}={v:.3g}' if isinstance(v, float) else f'{k}={v}' for k, v in rm.meta.items()))
    return rm, h, False
