#!/usr/bin/env python3
"""
Uji OFFLINE (tanpa ROS/Gazebo): bangun graf Voronoi dari peta, rencanakan banyak pasangan start-goal,
bandingkan dengan A* langsung di grid, simpan gambar dan CSV.

  ros2 run voronoi_graph_exp offline_demo --map <peta.yaml> --out <folder> [--pairs 40] [--seed 1]
"""
import argparse
import csv
import os
import time

import numpy as np

from .baselines import grid_astar, inflate_costmap
from .graph_planner import Grid, GraphPlanner, clearance_map, path_metrics
from .voronoi_graph import build_roadmap
from .viz import draw_overview


def main(args=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--map', required=True)
    ap.add_argument('--out', default='.')
    ap.add_argument('--pairs', type=int, default=40)
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--node-step', type=float, default=0.25)
    ap.add_argument('--sep-min', type=float, default=0.30)
    ap.add_argument('--spur-len', type=float, default=0.5)
    ap.add_argument('--min-dist', type=float, default=6.0)
    a = ap.parse_args(args)
    os.makedirs(a.out, exist_ok=True)

    grid = Grid.from_yaml(a.map)
    rm = build_roadmap(grid, node_step=a.node_step, sep_min=a.sep_min, spur_len=a.spur_len)
    print('Roadmap:', ', '.join(f'{k}={round(v, 3) if isinstance(v, float) else v}' for k, v in rm.meta.items()))
    rm.save(os.path.join(a.out, 'roadmap.npz'))
    draw_overview(grid, rm, scale=2, out=os.path.join(a.out, 'roadmap.png'),
                  title=f"Voronoi graph: {rm.meta['node']} node, {rm.meta['sisi']} sisi, {rm.meta['komponen']} komponen")

    cost, _ = inflate_costmap(grid)
    clr = clearance_map(grid.data != 0, grid.res, 1.2)
    planner = GraphPlanner(rm)
    rng = np.random.default_rng(a.seed + 100)
    rows, cols = np.nonzero((clr >= 0.40) & (grid.data == 0))
    pts = grid.to_world(cols, rows)
    pairs = []
    while len(pairs) < a.pairs:
        p, q = pts[rng.integers(len(pts))], pts[rng.integers(len(pts))]
        if np.hypot(*(p - q)) > a.min_dist:
            pairs.append((p, q))

    rows_out = []
    for i, (p, q) in enumerate(pairs):
        r = planner.plan(cost, p, q)
        t = time.perf_counter()
        gp, gexp = grid_astar(cost, p, q)
        tg = (time.perf_counter() - t) * 1e3
        row = dict(no=i, sx=round(p[0], 2), sy=round(p[1], 2), gx=round(q[0], 2), gy=round(q[1], 2),
                   vor_ok=int(r.ok), grid_ok=int(gp is not None))
        if r.ok:
            m = path_metrics(r.path, clr, grid)
            row.update(vor_panjang_m=round(m['panjang_m'], 3), vor_ms=round(r.t_total_ms, 2),
                       vor_expanded=r.expanded, vor_clearance_min_m=round(m['clearance_min_m'], 3),
                       vor_belok_rad=round(m['belok_total_rad'], 3))
        if gp is not None:
            mg = path_metrics(gp, clr, grid)
            row.update(grid_panjang_m=round(mg['panjang_m'], 3), grid_ms=round(tg, 1), grid_expanded=gexp,
                       grid_clearance_min_m=round(mg['clearance_min_m'], 3), grid_belok_rad=round(mg['belok_total_rad'], 3))
        rows_out.append(row)
    keys = sorted({k for r in rows_out for k in r}, key=lambda k: (k not in ('no', 'sx', 'sy', 'gx', 'gy'), k))
    with open(os.path.join(a.out, 'perbandingan.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows_out)

    both = [r for r in rows_out if r['vor_ok'] and r['grid_ok']]
    ratio = np.array([r['vor_panjang_m'] / r['grid_panjang_m'] for r in both])
    print(f"\n{sum(r['vor_ok'] for r in rows_out)}/{len(rows_out)} jalur Voronoi+A* berhasil; "
          f"{sum(r['grid_ok'] for r in rows_out)}/{len(rows_out)} jalur A* grid berhasil")
    if both:
        print(f"rasio panjang (Voronoi / grid): rata-rata {ratio.mean():.3f}, min {ratio.min():.3f}, maks {ratio.max():.3f}")
        print(f"waktu: Voronoi {np.mean([r['vor_ms'] for r in both]):.1f} ms vs grid {np.mean([r['grid_ms'] for r in both]):.0f} ms")
        print(f"belok total (rad): {np.mean([r['vor_belok_rad'] for r in both]):.2f} vs {np.mean([r['grid_belok_rad'] for r in both]):.2f}")
    p, q = pairs[0]
    r = planner.plan(cost, p, q)
    gp, _ = grid_astar(cost, p, q)
    draw_overview(grid, rm, paths=[r.raw_path, r.path, gp], points=[('S', p), ('G', q)], scale=2,
                  out=os.path.join(a.out, 'contoh_jalur.png'),
                  title='hijau: roadmap mentah | oranye: roadmap halus | ungu: A* grid')


if __name__ == '__main__':
    main()
