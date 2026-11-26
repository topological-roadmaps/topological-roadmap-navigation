"""Registri empat global planner berbasis graf + mesin bersama (A*, costmap, zona orang).

Kode planner TIDAK disalin: dimuat langsung dari folder eksperimen masing-masing, jadi hasil di sini
identik dengan yang berjalan di Gazebo/Nav2. Hanya numpy (tanpa ROS).
"""
import hashlib
import inspect
import sys
from pathlib import Path

HOME = Path.home()
SUMBER = {                      # nama paket -> folder sumber
    'dbl_gng_planner': HOME / 'explore_ws/src/dbl_gng_planner',
    'voronoi_graph_exp': HOME / 'eksperimen_voronoi_graph/ros2_ws/src/voronoi_graph_exp',
    'prm_graph_exp': HOME / 'eksperimen_prm_graph/ros2_ws/src/prm_graph_exp',
    'gng_graph_exp': HOME / 'eksperimen_gng/ros2_ws/src/gng_graph_exp',
}
PETA = HOME / 'eksperimen_dbl_gng/ros2_ws/src/dbl_gng_exp/maps/aws_house.yaml'
for _p in SUMBER.values():
    sys.path.insert(0, str(_p))

import dbl_gng_planner.graph_planner as dbl      # noqa: E402
import gng_graph_exp.gng_graph as gng            # noqa: E402
import gng_graph_exp.graph_planner as engine     # noqa: E402  (mesin bersama: Grid, GraphPlanner, zona_orang, ...)
import prm_graph_exp.prm_graph as prm            # noqa: E402
import voronoi_graph_exp.voronoi_graph as vor    # noqa: E402
from gng_graph_exp.baselines import grid_astar, inflate_costmap   # noqa: E402,F401
from gng_graph_exp.graph_planner import (GraphPlanner, Grid, clearance_map, path_metrics,  # noqa: E402,F401
                                         zona_orang, zona_q)

# Parameter = nilai bawaan launch Nav2 tiap eksperimen (scripts/nav.sh <planner> mppi)
PARAM = {
    'dbl_gng': dict(max_nodes=1200, sample_step=0.12, epochs=60),
    'voronoi': dict(node_step=0.25, sep_min=0.30, spur_len=0.5, corner_ratio=0.5),
    'prm': dict(node_density=6.0, k=10, max_edge=1.5),
    'gng': dict(max_nodes=0, sinyal_per_node=110),
}
STOKASTIK = {'dbl_gng': True, 'voronoi': False, 'prm': True, 'gng': True}
NAMA = {'dbl_gng': 'DBL-GNG', 'voronoi': 'Voronoi', 'prm': 'PRM', 'gng': 'GNG'}
URUT = ['dbl_gng', 'gng', 'prm', 'voronoi']


def bangun(nama, grid, seed):
    """Graf statis dari peta. Voronoi deterministik (seed diabaikan)."""
    kw = dict(PARAM[nama])
    if STOKASTIK[nama]:
        kw['seed'] = seed
    return {'dbl_gng': dbl, 'voronoi': vor, 'prm': prm, 'gng': gng}[nama].build_roadmap(grid, **kw)


def bangun_live(nama, dasar, grid_live, zones, seed):
    """Adaptasi graf terhadap costmap hidup + zona orang -> (Roadmap, info). DBL-GNG: belajar ulang lokal;
    lainnya: bangun ulang seluruh graf (sama dengan node ROS masing-masing)."""
    if nama == 'dbl_gng':
        return dbl.adaptasi_roadmap(dasar, grid_live, zones, block_cost=99.0, sample_step=PARAM[nama]['sample_step'],
                                    max_nodes=PARAM[nama]['max_nodes'], epochs=PARAM[nama]['epochs'], seed=seed,
                                    robot_radius=0.27)
    kw = dict(PARAM[nama])
    if STOKASTIK[nama]:
        kw['seed'] = seed
    return {'voronoi': vor, 'prm': prm, 'gng': gng}[nama].bangun_live(grid_live, zones, 99.0, 0.05, **kw)


def mesin_identik():
    """True bila kelas GraphPlanner di keempat paket sama persis (kode A* tidak jadi variabel pembeda)."""
    import importlib
    h = set()
    for m in ('voronoi_graph_exp', 'prm_graph_exp', 'gng_graph_exp'):
        h.add(hashlib.sha1(inspect.getsource(importlib.import_module(m + '.graph_planner').GraphPlanner).encode()).hexdigest())
    h.add(hashlib.sha1(inspect.getsource(dbl.GraphPlanner).encode()).hexdigest())
    return len(h) == 1


def sha_berkas(p):
    return hashlib.sha1(Path(p).read_bytes()).hexdigest()[:12]
