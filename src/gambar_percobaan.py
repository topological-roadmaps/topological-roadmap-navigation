#!/usr/bin/env python3
"""Gambar dan tabel PER PLANNER dan PER SKENARIO untuk satu rute (terjauh: rute 3), mengikuti Fig. 5-6 jurnal acuan.

  PYTHONPATH=.pylibs:src python3 src/gambar_percobaan.py [data/raw/rute3_...]
Keluaran (hasil/<folder>/):
  gambar/lintasan/<planner>_<skenario>.png|pdf   "All Experiments": 5 percobaan (warna berbeda), START (lingkaran), FINISH (bintang);
                                                 skenario dinamis: titik-titik = posisi 8 orang sepanjang tiap percobaan (warna sama dengan percobaannya)
  tabel/<planner>_<skenario>.csv|tex             tabel 5 percobaan + rata-rata
  tabel/ringkasan_rute3.csv|tex                  8 baris (4 planner x 2 skenario)
"""
import csv
import os
import sys
from pathlib import Path

import numpy as np

import analisis as A
from analisis import plt, NM, simpan
from analisis_gazebo import PLANNER, baca_trials, latar, sel

ROOT = Path(__file__).resolve().parents[1]
LOKAL = os.environ.get('LOKAL', 'MPPI')      # nama pengendali lokal pada judul (MPPI | TEB)
SKEN = {'statis': 'Static environment', 'dinamis': 'Dynamic environment (8 people)'}
WARNA = ['#1f77b4', '#ff7f0e', '#2ca02c', '#d62728', '#9467bd']
START, GOAL = (-9.5, 1.2), (15.8, 0.0)
HURUF = 'abcdefgh'


def muat(f):
    rows = list(csv.reader(open(f)))
    kol = rows[0]
    a = np.array([[float(v) if v != '' else np.nan for v in r] for r in rows[1:]]) if len(rows) > 1 else np.zeros((0, len(kol)))
    return kol, a


def gambar(d, out, p, sk, huruf):
    img, ext = latar()
    fig, ax = plt.subplots(figsize=(10.5, 5.9))
    ax.imshow(img, cmap='gray', origin='lower', extent=ext, vmin=0, vmax=1)
    for k in range(1, 6):
        f = d / 'lintasan' / f'{p}_{sk}_r3_u{k}.csv'
        if not f.exists():
            continue
        kol, a = muat(f)
        if len(a) < 2:
            continue
        if sk == 'dinamis' and a.shape[1] > 4:
            xy = a[:, 4:].reshape(len(a), -1, 2).reshape(-1, 2)
            xy = xy[np.isfinite(xy).all(axis=1)]
            xy = xy[::3]                                                      # jarangkan titik supaya 8 orang x 5 percobaan tetap terbaca
            ax.scatter(xy[:, 0], xy[:, 1], s=2.5, color=WARNA[k - 1], alpha=0.3, linewidths=0, zorder=2)
        ax.plot(a[:, 1], a[:, 2], color=WARNA[k - 1], lw=1.8, label=f'Experiment {k}', zorder=4)
    ax.scatter(*START, s=130, color='#8b1a1a', edgecolor='white', linewidth=1.2, zorder=6)
    ax.scatter(*GOAL, s=260, marker='*', color='#7b2d9b', edgecolor='white', linewidth=0.8, zorder=6)
    ax.annotate('START', START, xytext=(0, -17), textcoords='offset points', ha='center', fontsize=8, color='#8b1a1a', weight='bold',
                bbox=dict(boxstyle='round,pad=0.15', fc='white', ec='none', alpha=0.85), zorder=7)
    ax.annotate('FINISH', GOAL, xytext=(-8, 16), textcoords='offset points', ha='right', fontsize=8, color='#7b2d9b', weight='bold',
                bbox=dict(boxstyle='round,pad=0.15', fc='white', ec='none', alpha=0.85), zorder=7)
    ax.set_xlim(-13.6, 17.6)
    ax.set_ylim(-8.6, 8.6)
    ax.set_aspect('equal')
    ax.grid(True, color='#cccccc', lw=0.4)
    ax.set_xlabel('x [m]')
    ax.set_ylabel('y [m]')
    ax.set_title('All Experiments', fontsize=10)
    ax.legend(loc='upper center', bbox_to_anchor=(0.5, -0.12), ncol=5, frameon=False, fontsize=8)
    fig.text(0.5, 0.005, f'({huruf}) {NM[p]} & A* + {LOKAL}, {SKEN[sk]}', ha='center', fontsize=11)
    fig.tight_layout(rect=(0, 0.04, 1, 1))
    (out / 'gambar' / 'lintasan').mkdir(parents=True, exist_ok=True)
    simpan(fig, out, f'lintasan/{p}_{sk}')


def tabel_satu(rows, out, p, sk):
    s = sorted(sel(rows, planner=p, skenario=sk, rute=3), key=lambda r: r['ulangan'])
    hdr = ['Percobaan', 'Hasil', 'Waktu (s)', 'Panjang (m)', 'Kec. rata-rata (m/s)', 'Clearance min (m)', 'Clearance rata-rata (m)',
           'Jarak ke orang min (m)', 'Dekat orang <1,2 m (s)']
    fmt = lambda v, n: '-' if not np.isfinite(v) else f'{v:.{n}f}'
    data = [[f'Experiment {int(r["ulangan"])}', 'Berhasil' if r['sukses'] == 1 else 'Gagal', fmt(r['waktu_s'], 1), fmt(r['panjang_m'], 2),
             fmt(r['kecepatan_rata2_mps'], 2), fmt(r['clearance_min_m'], 2), fmt(r['clearance_rata2_m'], 2),
             fmt(r['jarak_orang_min_m'], 2) if sk == 'dinamis' else '-', fmt(r['waktu_dekat_orang_s'], 1) if sk == 'dinamis' else '-'] for r in s]
    ok = [r for r in s if r['sukses'] == 1]
    col = lambda k: np.array([r[k] for r in ok if np.isfinite(r[k])])
    data.append(['Rata-rata $\\pm$ SD', f'{len(ok)}/{len(s)}', A.pm(col('waktu_s'), 1), A.pm(col('panjang_m'), 2), A.pm(col('kecepatan_rata2_mps'), 2),
                 A.pm(col('clearance_min_m'), 2), A.pm(col('clearance_rata2_m'), 2),
                 A.pm(col('jarak_orang_min_m'), 2) if sk == 'dinamis' else '-', A.pm(col('waktu_dekat_orang_s'), 1) if sk == 'dinamis' else '-'])
    A.tabel(out, f'{p}_{sk}', hdr, data, f'{NM[p]} + A* + {LOKAL}, rute terjauh (Ruang A ke ujung lorong buntu, $\\approx$27 m), {SKEN[sk].lower()}.')
    return data[-1]


def main():
    d = Path(sys.argv[1]) if len(sys.argv) > 1 else sorted((ROOT / 'data/raw').glob('rute3_*'))[-1]
    out = Path(os.environ.get('HASIL_ROOT', ROOT / 'hasil')) / d.name        # HASIL_ROOT: folder keluaran lain (mis. data_baru_fix/hasil); bawaan = hasil/
    (out / 'tabel').mkdir(parents=True, exist_ok=True)
    rows = baca_trials(d)
    ring = []
    i = 0
    for sk in SKEN:
        for p in PLANNER:
            gambar(d, out, p, sk, HURUF[i])
            m = tabel_satu(rows, out, p, sk)
            ring.append([NM[p], sk] + m[1:])
            i += 1
    A.tabel(out, 'ringkasan_rute3', ['Planner', 'Skenario', 'Sukses', 'Waktu (s)', 'Panjang (m)', 'Kec. (m/s)', 'Clearance min (m)',
                                      'Clearance rata-rata (m)', 'Jarak ke orang min (m)', 'Dekat orang (s)'], ring,
            'Ringkasan rute terjauh, 5 percobaan per planner dan skenario (rata-rata $\\pm$ SD dari percobaan berhasil).')
    print(d.name, ':', len(rows), 'percobaan ->', out)


if __name__ == '__main__':
    main()
