#!/usr/bin/env python3
"""Penyetelan TEB dengan USAHA TERBATAS dan terdokumentasi (bukan penyetelan sampai menyamai MPPI).

Protokol (ditetapkan SEBELUM menjalankan; tidak merujuk hasil MPPI sama sekali):
  * Rute 1 (`resepsionis`), bukan rute 3 (rute evaluasi). Planner dbl_gng, A* + TEB. Skenario dinamis dengan pejalan identik dan tidak bereaksi
    (fase_awal_s = 2,0 s untuk rute 1: pada t = 0 tiga pejalan berdiri 0,8-1,3 m dari titik awal rute 1, lihat laporan).
  * Satu iterasi = satu sesi baru (Gazebo dan Nav2 dimulai ulang) dengan 3 percobaan. Anggaran maksimum 12 iterasi.
    Berhenti lebih awal bila 3 iterasi berturut-turut tidak memperbaiki kriteria.
  * Iterasi 1 = setelan awal setelah SYARAT disamakan dengan MPPI (batas gerak, percepatan, inflasi, toleransi). Iterasi berikutnya mengubah SATU parameter
    (atau satu pasang yang saling terkait) dari daftar tetap di bawah, di atas setelan terbaik sementara. Urutan daftar ditetapkan di sini, bukan dari hasil.
  * Kriteria berurutan (leksikografis) untuk setelan terbaik:
      (1) jumlah percobaan sukses (3 dari 3 terbaik),
      (2) jumlah percobaan yang memiliki kontak (kontak statis: clearance < 0, atau kontak orang: jarak orang < 0,46 m) SETELAH 5 detik pertama (lebih sedikit lebih baik),
      (3) waktu navigasi rata-rata percobaan sukses (lebih kecil lebih baik),
      (4) jarak minimum ke orang rata-rata (lebih besar lebih baik).
    Setelan baru dipakai hanya bila STRIK lebih baik daripada yang terbaik sementara.
  * Setelah selesai: simpan parameter akhir ke teb_params_beku.yaml, catat SHA1-nya, dan BEKUKAN (tidak diubah lagi).
  * MPPI tidak disetel ulang. Data penyetelan tidak masuk tabel evaluasi.

Pemakaian (dalam lingkungan ROS, mis. bash -c 'source scripts/env.sh; python3 scripts/tuning_teb.py <folder_keluaran>'):
    tuning_teb.py <folder_keluaran> [--lanjut]
"""
import argparse
import csv
import datetime
import hashlib
import json
import math
import os
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import yaml

D = Path(__file__).resolve().parent.parent
RUTE, FASE_AWAL, ULANGAN, MAKS_ITERASI, SABAR = 1, 2.0, 3, 12, 3
PLANNER = 'dbl_gng'
# daftar perubahan TETAP (urutan ditetapkan sebelum pengukuran). Tiap elemen: (nama, perubahan, alasan)
KANDIDAT = [
    ('min_obstacle_dist=0,35', {'min_obstacle_dist': 0.35}, 'jarak aman rintangan lebih besar (orang bergerak, kontak orang)'),
    ('min_obstacle_dist=0,40', {'min_obstacle_dist': 0.40}, 'jarak aman rintangan lebih besar lagi'),
    ('weight_obstacle=100', {'weight_obstacle': 100.0}, 'bobot rintangan lebih besar'),
    ('weight_optimaltime=3', {'weight_optimaltime': 3.0}, 'bobot waktu optimal lebih besar (lebih cepat)'),
    ('dt_ref=0,2', {'dt_ref': 0.2}, 'resolusi waktu lintasan lebih halus'),
    ('homotopy=True (4 kelas)', {'enable_homotopy_class_planning': True, 'max_number_classes': 4}, 'banyak lintasan homotopi (menghindari orang dari sisi lain)'),
    ('weight_viapoint=5', {'weight_viapoint': 5.0}, 'lintasan mengikuti jalur global lebih ketat'),
]
LOG_KOLOM = ['iterasi', 'tanggal_waktu', 'parameter_diubah', 'sukses', 'waktu_rata2_s', 'jarak_orang_min_rata2_m', 'kontak_setelah_5s', 'dipakai', 'alasan_perubahan']


def kontak_setelah_5s(folder, trials):
    """Hitung dari lintasan: percobaan yang memiliki kontak statis atau kontak orang pada t > 5 s (definisi sama dengan run_trials.py)."""
    from dbl_gng_planner.graph_planner import clearance_map
    from lobby_sim.dunia import muat_peta
    g = muat_peta()
    clr = clearance_map(g.data != 0, g.res, 2.0)
    n = 0
    for r in trials:
        f = Path(folder) / 'lintasan' / f"{r['planner']}_{r['skenario']}_r{r['rute']}_u{r['ulangan']}.csv"
        rows = list(csv.DictReader(open(f)))
        ada = False
        for ln in rows:
            if float(ln['t_s']) <= 5.0:
                continue
            c, rr = g.to_cells(np.array([float(ln['x']), float(ln['y'])]))
            kl = float(clr[rr, c]) - 0.27 if (0 <= c < g.w and 0 <= rr < g.h) else -1.0
            do = float(ln['jarak_orang_min_m']) if ln['jarak_orang_min_m'] not in ('', 'inf') else math.inf
            if kl < 0 or do < 0.46:
                ada = True
                break
        n += int(ada)
    return n


def jalankan_iterasi(root, iterasi, params):
    d = Path(root) / f'iterasi_{iterasi:02d}'
    d.mkdir(parents=True, exist_ok=True)
    yml = d / 'teb_params_iterasi.yaml'
    yml.write_text(yaml.safe_dump(params, sort_keys=True, allow_unicode=True))
    env = dict(os.environ, CTRL='teb', BEREAKSI='false', FASE_AWAL_S=str(FASE_AWAL), RESET_ORANG='1', NAV_EXTRA=f'teb_params:={yml}')
    t = time.time()
    with open(d / 'sesi.log', 'w') as lg:
        subprocess.run(['bash', str(D / 'scripts/sesi.sh'), PLANNER, 'dinamis', str(d), str(ULANGAN), str(RUTE)], env=env, stdout=lg, stderr=subprocess.STDOUT)
    tr = [r for r in csv.DictReader(open(d / 'trials.csv'))] if (d / 'trials.csv').exists() else []
    return d, tr, time.time() - t


def ringkas(d, tr):
    suk = [r for r in tr if r['sukses'] == '1']
    w = float(np.mean([float(r['waktu_s']) for r in suk])) if suk else math.inf
    j = float(np.mean([float(r['jarak_orang_min_m']) for r in tr if r['jarak_orang_min_m'] not in ('',)])) if tr else 0.0
    k = kontak_setelah_5s(d, tr) if tr else ULANGAN
    return dict(sukses=len(suk), waktu=w, jarak=j, kontak=k, n=len(tr))


def kunci(m):                       # lebih kecil = lebih baik
    return (-m['sukses'], m['kontak'], m['waktu'], -m['jarak'])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('folder')
    a = ap.parse_args()
    root = Path(a.folder)
    root.mkdir(parents=True, exist_ok=True)
    log_path = root / 'tuning_teb_log.csv'
    baru = not log_path.exists()
    with open(log_path, 'a', newline='') as f:
        w = csv.writer(f)
        if baru:
            w.writerow(LOG_KOLOM)
    (root / 'PROTOKOL_PENYETELAN.txt').write_text(__doc__)
    terbaik, m_terbaik, tanpa_perbaikan, iterasi = {}, None, 0, 0
    rencana = [('setelan awal (syarat disamakan dengan MPPI)', {}, 'iterasi 1: nilai awal setelah penyamaan syarat')] + [(n, p, al) for n, p, al in KANDIDAT]
    for nama, ubah, alasan in rencana:
        if iterasi >= MAKS_ITERASI or tanpa_perbaikan >= SABAR:
            break
        iterasi += 1
        coba = dict(terbaik, **ubah)
        d, tr, dur = jalankan_iterasi(root, iterasi, coba)
        if len(tr) < ULANGAN:
            print(f'iterasi {iterasi}: hanya {len(tr)} percobaan tercatat; dicatat apa adanya', flush=True)
        m = ringkas(d, tr)
        lebih_baik = m_terbaik is None or kunci(m) < kunci(m_terbaik)
        if lebih_baik:
            terbaik, m_terbaik, tanpa_perbaikan = coba, m, 0
        else:
            tanpa_perbaikan += 1
        with open(log_path, 'a', newline='') as f:
            csv.writer(f).writerow([iterasi, datetime.datetime.now().isoformat(timespec='seconds'), json.dumps(ubah, ensure_ascii=False), f"{m['sukses']}/{m['n']}",
                                    round(m['waktu'], 2) if math.isfinite(m['waktu']) else '', round(m['jarak'], 3), m['kontak'], 'ya' if lebih_baik else 'tidak',
                                    f'{nama}: {alasan}'])
        print(f"iterasi {iterasi} [{nama}]: sukses {m['sukses']}/{m['n']} waktu {m['waktu']:.1f} jarak_orang {m['jarak']:.2f} kontak>5s {m['kontak']} -> {'DIPAKAI' if lebih_baik else 'ditolak'} ({dur / 60:.1f} menit)", flush=True)
    beku = root / 'teb_params_beku.yaml'
    beku.write_text('# Parameter TEB hasil penyetelan terbatas (menimpa nilai awal di nav_lobby.launch.py). BEKU: jangan diubah.\n' + yaml.safe_dump(terbaik, sort_keys=True, allow_unicode=True))
    sha = hashlib.sha1(beku.read_bytes()).hexdigest()
    (root / 'teb_params_beku.sha1').write_text(sha + '\n')
    print(f'SELESAI: {iterasi} iterasi; parameter beku: {terbaik or "(tidak ada perubahan dari setelan awal)"}; sha1 {sha}', flush=True)
    print('PENYETELAN-TEB-SELESAI', flush=True)


if __name__ == '__main__':
    main()
