#!/usr/bin/env python3
"""
Bangun (dan cache) roadmap DBL-GNG untuk sebuah peta SEBELUM navigasi dimulai, supaya goal pertama tidak menunggu.
Dipakai ~/robot.sh nav <peta>. Parameter sama dengan gng_planner_node (kunci cache sama).

  ros2 run dbl_gng_planner bangun_roadmap <peta.yaml> [--robot-radius 0.27] [--max-nodes 0] [--cache-dir ~/.cache/dbl_gng_planner]
"""
import argparse

from .graph_planner import Grid
from .roadmap_params import muat_atau_bangun


def main(args=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('peta')
    ap.add_argument('--robot-radius', type=float, default=0.27)
    ap.add_argument('--margin', type=float, default=0.05)
    ap.add_argument('--max-nodes', type=int, default=0, help='0 = otomatis dari luas ruang bebas')
    ap.add_argument('--sample-step', type=float, default=0.0)
    ap.add_argument('--epochs', type=int, default=60)
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--cache-dir', default='~/.cache/dbl_gng_planner')
    a = ap.parse_args(args)
    rm, _, dari_cache = muat_atau_bangun(Grid.from_yaml(a.peta), a.cache_dir, a.robot_radius, a.margin, a.max_nodes,
                                         a.sample_step, a.epochs, 12, a.seed)
    print(f'Siap: {len(rm.nodes)} node, {len(rm.edges)} sisi ({"dari cache" if dari_cache else "baru dibangun"}).')


if __name__ == '__main__':
    main()
