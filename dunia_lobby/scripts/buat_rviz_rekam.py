#!/usr/bin/env python3
"""Buat konfigurasi RViz untuk rekaman satu planner:  buat_rviz_rekam.py <dbl_gng|gng|prm|voronoi> <keluaran.rviz>
Tampilan atas (ortografik) satu layar penuh: peta, graf planner (garis biru-merah), jalur A* (magenta), robot, orang, titik START/FINISH.
Panel samping disembunyikan; jendela 1280x768 di (0,0) supaya pas di layar virtual Xephyr."""
import sys
from pathlib import Path

import yaml

GRAF = {'dbl_gng': ('gng_graph', 'gng_plan', 'DBL-GNG'), 'gng': ('gng_graph', 'gng_plan', 'GNG'),
        'prm': ('prm_graph', 'prm_plan', 'PRM'), 'voronoi': ('voronoi_graph', 'voronoi_plan', 'Voronoi')}
SUMBER = Path(__file__).resolve().parents[1] / 'ros2_ws/src/lobby_sim/rviz/lobby.rviz'
KEEP = {'Map', 'RobotModel', 'Orang (Gazebo)', 'Proxemics (manusia)'}      # proxemics (zona 0,3/0,6/1,0 m) tetap tampil


def main():
    planner, keluar = sys.argv[1], sys.argv[2]
    graf, jalur, nama = GRAF[planner]
    c = yaml.safe_load(open(SUMBER))
    vm = c['Visualization Manager']
    baru = []
    for d in vm['Displays']:
        if d['Name'] in KEEP:
            baru.append(d)
        elif d['Name'].startswith('Roadmap'):
            d['Name'] = f'Roadmap {nama}'
            d['Topic']['Value'] = f'/{graf}'
            baru.append(d)
        elif d['Name'].startswith('Jalur'):
            d['Name'] = f'Jalur {nama} + A*'
            d['Topic']['Value'] = f'/{jalur}'
            d['Line Width'] = 0.09
            baru.append(d)
    baru.append({'Class': 'rviz_default_plugins/MarkerArray', 'Enabled': True, 'Name': 'START / FINISH', 'Namespaces': {},
                 'Topic': {'Depth': 1, 'Durability Policy': 'Transient Local', 'History Policy': 'Keep Last',
                           'Reliability Policy': 'Reliable', 'Value': '/rekam_titik'}, 'Value': True})
    vm['Displays'] = baru
    vm['Global Options']['Background Color'] = '255; 255; 255'
    v = vm['Views']['Current']
    v['Scale'], v['X'], v['Y'] = 38, 2.0, 0.0
    c['Panels'] = []                                                  # tanpa panel Displays/Navigation 2: peta memenuhi jendela
    c['Window Geometry'].update({'Width': 1280, 'Height': 768, 'X': 0, 'Y': 0, 'Hide Left Dock': True, 'Hide Right Dock': True})
    yaml.safe_dump(c, open(keluar, 'w'), sort_keys=False, allow_unicode=True)


if __name__ == '__main__':
    main()
