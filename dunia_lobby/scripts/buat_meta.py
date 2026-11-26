#!/usr/bin/env python3
"""Tulis/lengkapi meta.json untuk pengambilan ulang data simulasi.
  buat_meta.py mulai <folder> --pengendali mppi|teb --tanggal YYYYMMDD --urutan <berkas_urutan> [--teb_params berkas.yaml] [--fase_awal 0.0]
  buat_meta.py selesai <folder>
"""
import argparse
import datetime
import hashlib
import json
import os
import platform
import subprocess
from pathlib import Path

D = Path(__file__).resolve().parent.parent


def sha1(p):
    p = Path(p)
    return hashlib.sha1(p.read_bytes()).hexdigest()[:12] if p.exists() else 'tidak ada'


def jalankan(cmd):
    try:
        return subprocess.run(cmd, shell=True, capture_output=True, text=True, timeout=20).stdout.strip().splitlines()[0]
    except Exception:
        return 'tidak diketahui'


ap = argparse.ArgumentParser()
ap.add_argument('aksi', choices=['mulai', 'selesai'])
ap.add_argument('folder')
ap.add_argument('--pengendali', default='mppi')
ap.add_argument('--tanggal', default='')
ap.add_argument('--urutan', default='')
ap.add_argument('--teb_params', default='')
ap.add_argument('--fase_awal', type=float, default=0.0)
a = ap.parse_args()
mp = Path(a.folder) / 'meta.json'
if a.aksi == 'selesai':
    m = json.loads(mp.read_text())
    m['selesai'] = datetime.datetime.now().isoformat(timespec='seconds')
    mp.write_text(json.dumps(m, indent=2, ensure_ascii=False))
    raise SystemExit
Path(a.folder).mkdir(parents=True, exist_ok=True)
S = D / 'ros2_ws/src/lobby_sim'
urutan = [l.split() for l in Path(a.urutan).read_text().splitlines() if l.strip()] if a.urutan else []
m = dict(
    tanggal=a.tanggal, mulai=datetime.datetime.now().isoformat(timespec='seconds'), host=platform.node(), python=platform.python_version(),
    ros=os.environ.get('ROS_DISTRO', 'tidak diketahui'), gazebo=jalankan('gazebo --version 2>/dev/null | head -1'),
    nav2=jalankan("dpkg -s ros-humble-nav2-bringup 2>/dev/null | grep '^Version' | cut -d' ' -f2"),
    hash_git='bukan repo git; SHA1 berkas di bawah',
    sha1=dict(peta_lobby_pgm=sha1(D / 'maps/lobby.pgm'), lobby_world=sha1(S / 'worlds/lobby.world'), nav2_params_lobby=sha1(S / 'config/nav2_params_lobby.yaml'),
              teb_params_beku=sha1(a.teb_params) if a.teb_params else 'tidak dipakai (MPPI)', orang_node=sha1(S / 'lobby_sim/orang_node.py'), dunia_py=sha1(S / 'lobby_sim/dunia.py'),
              run_trials=sha1(D / 'scripts/run_trials.py'), sesi_sh=sha1(D / 'scripts/sesi.sh'), nav_lobby_launch=sha1(S / 'launch/nav_lobby.launch.py'), lobby_launch=sha1(S / 'launch/lobby.launch.py')),
    rute={3: 'ruangA_ke_lorong_buntu'}, ulangan=5, skenario={'statis': 0, 'dinamis': 8}, planner=['dbl_gng', 'gng', 'prm', 'voronoi'], lokal=a.pengendali,
    bereaksi=False, lokalisasi='gt (kebenaran Gazebo, map->odom identitas)', human_aware='true (detektor lidar dan social layer aktif pada semua sesi)',
    fase_awal_s=a.fase_awal, reset_pejalan='layanan /reset_orang tiap percobaan dinamis: pejalan ditahan di pose jadwal awal, mulai bergerak pada T0 sebelum tujuan dikirim',
    seed_pengacakan_sesi=20261123, urutan_sesi_kampanye=[' '.join(x) for x in urutan],
    parameter_graf={'dbl_gng': dict(max_nodes=1200, sample_step=0.12, epochs=60), 'gng': dict(max_nodes='otomatis', sinyal_per_node=110),
                    'prm': dict(node_density=6.0, k_neighbors=10, max_edge=1.5), 'voronoi': dict(node_step=0.25, sep_min=0.30, spur_len=0.5, corner_ratio=0.5)},
    seed_graf=1, penghalusan='shortcut', replanning_hz=3, batas_waktu_percobaan_s=300,
    catatan='metrik dari kebenaran Gazebo; clearance = jarak badan robot (pusat - 0,27 m) ke rintangan statis peta; jarak_orang = pusat robot ke pusat orang; pejalan identik dan tidak bereaksi',
)
mp.write_text(json.dumps(m, indent=2, ensure_ascii=False))
print('meta.json ditulis:', mp)
