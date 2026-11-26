#!/usr/bin/env python3
"""Pilih rekaman TERBAIK dari beberapa percobaan yang direkam.  pilih_terbaik.py <trial_dir> <rekam_dir> <nama> <tujuan_dir> <statis|dinamis>
Kriteria: berhasil, tanpa kontak (clearance >= 0, jarak orang >= 0,46 m); skenario dinamis: jarak minimum ke orang terbesar, lalu waktu tersingkat;
skenario statis: clearance minimum terbesar, lalu waktu tersingkat. Salinan berkas terbaik: RViz hanya untuk skenario DINAMIS -> <tujuan>/rviz/<planner>_rviz.(mp4|png) (4 video, satu per planner);
Gazebo statis dan dinamis -> <tujuan>/gazebo/<nama>_<atas|serong>.(mp4|png); catatan di <tujuan>/terbaik_<nama>.txt."""
import csv
import shutil
import sys
from pathlib import Path

trial, rek, nama, dest, sk = sys.argv[1:6]
rows = list(csv.DictReader(open(Path(trial) / 'trials.csv')))
f = lambda r, k: float(r[k]) if r[k] not in ('', 'nan') else float('nan')
ok = [r for r in rows if r['sukses'] == '1' and f(r, 'clearance_min_m') >= 0 and (sk == 'statis' or f(r, 'jarak_orang_min_m') >= 0.46)]
pool = ok or [r for r in rows if r['sukses'] == '1'] or rows
key = (lambda r: (-f(r, 'jarak_orang_min_m'), f(r, 'waktu_s'))) if sk == 'dinamis' else (lambda r: (-f(r, 'clearance_min_m'), f(r, 'waktu_s')))
best = min(pool, key=key)
u = int(best['ulangan'])
Path(dest, 'gazebo').mkdir(parents=True, exist_ok=True)
Path(dest, 'rviz').mkdir(parents=True, exist_ok=True)
planner = nama.rsplit('_', 1)[0]
n = 0
for jenis in ('gazebo_atas', 'gazebo_serong', 'rviz'):
    for ext in ('mp4', 'png'):
        src = Path(rek) / f'{nama}_u{u}_{jenis}.{ext}'
        if not src.exists():
            continue
        if jenis == 'rviz':
            if sk != 'dinamis':
                continue
            shutil.copy(src, Path(dest) / 'rviz' / f'{planner}_rviz.{ext}')
        else:
            shutil.copy(src, Path(dest) / 'gazebo' / f'{nama}_{jenis.split("_")[1]}.{ext}')
        n += 1
Path(dest, f'terbaik_{nama}.txt').write_text(
    f'{nama}: dipilih percobaan {u} dari {len(rows)} yang direkam | waktu {best["waktu_s"]} s | panjang {best["panjang_m"]} m | '
    f'clearance min {best["clearance_min_m"]} m | jarak orang min {best["jarak_orang_min_m"] or "-"} m | berkas disalin: {n}\n')
print(f'terbaik {nama}: percobaan {u} ({n} berkas)')
