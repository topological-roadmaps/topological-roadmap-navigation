#!/usr/bin/env python3
"""Benchmark offline 4 global planner (DBL-GNG, GNG, PRM, Voronoi) + A* grid sebagai acuan. Tanpa ROS/Gazebo.

  S1 statis : N pasangan start-goal tetap x S seed graf. Metrik: sukses, panjang, waktu, clearance, belokan, graf.
  S2 orang  : orang berjalan menghadang jalur; dibandingkan graf dasar+pemutusan sisi vs graf diadaptasi.
Hasil mentah: data/raw/<run_id>/{meta.json, graf.csv, rencana.csv, orang.csv, roadmap_seed1/*.npz}

  python3 src/bench.py --seeds 10 --pairs 100 --orang-pairs 30
"""
import argparse
import csv
import json
import platform
import time
from datetime import datetime
from pathlib import Path

import numpy as np

import planners as P

ROOT = Path(__file__).resolve().parents[1]


def tulis(path, rows):
    keys = list(dict.fromkeys(k for r in rows for k in r))
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)


def buat_pasangan(grid, n, seed, min_dist=6.0):
    clr = P.clearance_map(grid.data != 0, grid.res, 1.2)
    r, c = np.nonzero((clr >= 0.40) & (grid.data == 0))
    pts = grid.to_world(c, r)
    rng = np.random.default_rng(seed)
    out = []
    while len(out) < n:
        p, q = pts[rng.integers(len(pts))], pts[rng.integers(len(pts))]
        if np.hypot(*(p - q)) > min_dist:
            out.append((p, q))
    return out, clr


def median_ms(fn, rep=3):
    ts, res = [], None
    for _ in range(rep):
        t = time.perf_counter()
        res = fn()
        ts.append((time.perf_counter() - t) * 1e3)
    return res, float(np.median(ts))


def metrik(path, clr, grid):
    m = P.path_metrics(path, clr, grid)
    return dict(panjang_m=m['panjang_m'], clearance_min_m=m['clearance_min_m'], clearance_rata2_m=m['clearance_rata2_m'],
                belok_total_rad=m['belok_total_rad'], belok_maks_rad=m['belok_maks_rad'])


def s1(grid, cost, pairs, clr, seeds, out):
    graf, rencana = [], []
    ref = []
    for i, (p, q) in enumerate(pairs):                       # acuan A* grid (deterministik)
        (path, exp), ms = median_ms(lambda: P.grid_astar(cost, p, q))
        ref.append(path)
        rencana.append(dict(planner='grid_astar', smoothing='-', seed=0, pasangan=i, sukses=int(path is not None),
                            waktu_ms=ms, expanded=exp, **(metrik(path, clr, grid) if path is not None else {})))
    for nama in P.URUT:
        for seed in (seeds if P.STOKASTIK[nama] else seeds[:1]):
            t = time.perf_counter()
            rm = P.bangun(nama, grid, seed)
            tb = time.perf_counter() - t
            meta = rm.meta
            graf.append(dict(planner=nama, seed=seed, waktu_bangun_s=tb, node=len(rm.nodes), sisi=len(rm.edges),
                             komponen=meta.get('komponen', np.nan),
                             panjang_sisi_rata2_m=float(np.hypot(*(rm.nodes[rm.edges[:, 1]] - rm.nodes[rm.edges[:, 0]]).T).mean())))
            if seed == seeds[0]:
                (out / 'roadmap_seed1').mkdir(exist_ok=True)
                rm.save(out / 'roadmap_seed1' / f'{nama}.npz')
            for sm in ('shortcut', 'none'):
                gp = P.GraphPlanner(rm, smoothing=sm)
                for i, (p, q) in enumerate(pairs):
                    r, ms = median_ms(lambda: gp.plan(cost, p, q))
                    row = dict(planner=nama, smoothing=sm, seed=seed, pasangan=i, sukses=int(r.ok), waktu_ms=ms,
                               expanded=r.expanded, alasan='' if r.ok else r.reason)
                    if r.ok:
                        row.update(metrik(r.path, clr, grid))
                        if sm == 'shortcut' and seed == seeds[0] and i < 3:
                            np.save(out / 'roadmap_seed1' / f'jalur_{nama}_{i}.npy', r.path)
                    rencana.append(row)
            print(f'  S1 {P.NAMA[nama]} seed {seed}: {len(rm.nodes)} node, bangun {tb:.2f} s', flush=True)
    for i in range(3):
        if ref[i] is not None:
            np.save(out / 'roadmap_seed1' / f'jalur_grid_{i}.npy', ref[i])
    tulis(out / 'graf.csv', graf)
    tulis(out / 'rencana.csv', rencana)
    return ref


def s2(grid, cost, pairs, clr, ref, seed, n, out):
    """Orang berjalan menuju robot, berdiri di 30-70% jalur acuan: jalur harus melingkarinya."""
    rng = np.random.default_rng(seed + 7)
    dasar = {nm: P.bangun(nm, grid, seed) for nm in P.URUT}
    base_pl = {nm: P.GraphPlanner(dasar[nm]) for nm in P.URUT}
    rows, dipakai = [], 0
    for i, (p, q) in enumerate(pairs):
        if dipakai >= n:
            break
        path = ref[i]
        if path is None:
            continue
        seg = np.hypot(*np.diff(path, axis=0).T)
        s = np.concatenate(([0], np.cumsum(seg)))
        k = int(np.searchsorted(s, s[-1] * rng.uniform(0.3, 0.7)))
        pos, k2 = path[k], max(k - 10, 0)
        d = path[k2] - pos
        d = d / (np.hypot(*d) or 1.0)
        z = P.zona_orang(pos[0], pos[1], 0.8 * d[0], 0.8 * d[1])
        if P.zona_q(np.array([p, q]), [z]).min() < 1.0:
            continue
        dipakai += 1
        live = P.Grid(cost.data.copy(), cost.res, (cost.ox, cost.oy))
        cc, rr = np.meshgrid(np.arange(live.w), np.arange(live.h))
        pts = live.to_world(cc.ravel(), rr.ravel())
        live.data.reshape(-1)[P.zona_q(pts, [z]) < 1.0] = 100
        gpath, ms = median_ms(lambda: P.grid_astar(live, p, q))
        base = dict(pasangan=i, orang_x=pos[0], orang_y=pos[1])
        rows.append(dict(base, planner='grid_astar', mode='acuan', sukses=int(gpath[0] is not None), waktu_ms=ms,
                         **(dict(metrik(gpath[0], clr, grid), jarak_orang_min_m=float(np.hypot(*(gpath[0] - pos).T).min()),
                                 langgar_zona=int((P.zona_q(gpath[0], [z]) < 1).any())) if gpath[0] is not None else {})))
        for nm in P.URUT:
            for mode in ('potong', 'adaptasi'):
                pl, t_adapt, gagal = base_pl[nm], 0.0, 0
                if mode == 'adaptasi':
                    t = time.perf_counter()
                    try:
                        rm, info = P.bangun_live(nm, dasar[nm], live, [z], seed)
                        pl = P.GraphPlanner(rm)
                    except Exception:      # sama dengan node ROS: gagal -> tetap pakai graf dasar
                        gagal = 1
                    t_adapt = (time.perf_counter() - t) * 1e3
                pl.set_people([z])
                r, ms = median_ms(lambda: pl.plan(cost, p, q))
                pl.set_people([])
                row = dict(base, planner=nm, mode=mode, sukses=int(r.ok), waktu_ms=ms, waktu_adaptasi_ms=t_adapt, adaptasi_gagal=gagal,
                           alasan='' if r.ok else r.reason)
                if r.ok:
                    row.update(metrik(r.path, clr, grid), jarak_orang_min_m=float(np.hypot(*(r.path - pos).T).min()),
                               langgar_zona=int((P.zona_q(r.path, [z]) < 1).any()))
                rows.append(row)
        print(f'  S2 pasangan {i} ({dipakai}/{n})', flush=True)
    tulis(out / 'orang.csv', rows)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seeds', type=int, default=10)
    ap.add_argument('--pairs', type=int, default=100)
    ap.add_argument('--orang-pairs', type=int, default=30)
    ap.add_argument('--pair-seed', type=int, default=100)
    ap.add_argument('--tag', default='')
    a = ap.parse_args()
    run_id = datetime.now().strftime('%Y%m%d_%H%M%S') + (f'_{a.tag}' if a.tag else '')
    out = ROOT / 'data' / 'raw' / run_id
    out.mkdir(parents=True)
    grid = P.Grid.from_yaml(P.PETA)
    cost, _ = P.inflate_costmap(grid)
    pairs, clr = buat_pasangan(grid, a.pairs, a.pair_seed)
    seeds = list(range(1, a.seeds + 1))
    meta = dict(run_id=run_id, tanggal=datetime.now().isoformat(timespec='seconds'), host=platform.node(),
                python=platform.python_version(), numpy=np.__version__, peta=str(P.PETA), peta_sha1=P.sha_berkas(P.PETA.with_suffix('.pgm')),
                seeds=seeds, pasangan=a.pairs, pair_seed=a.pair_seed, orang_pairs=a.orang_pairs, param=P.PARAM,
                mesin_astar_identik=P.mesin_identik(),
                sumber={k: str(v) for k, v in P.SUMBER.items()},
                catatan='waktu = median 3 pengulangan; acuan = A* grid 8-tetangga pada costmap yang sama')
    (out / 'meta.json').write_text(json.dumps(meta, indent=2, ensure_ascii=False))
    print(f'Run {run_id}: {a.pairs} pasangan x {a.seeds} seed')
    ref = s1(grid, cost, pairs, clr, seeds, out)
    if a.orang_pairs:
        s2(grid, cost, pairs, clr, ref, seeds[0], a.orang_pairs, out)
    print('Selesai:', out)


if __name__ == '__main__':
    main()
