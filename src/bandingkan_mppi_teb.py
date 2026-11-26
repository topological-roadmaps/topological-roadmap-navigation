#!/usr/bin/env python3
"""Perbandingan pengendali lokal MPPI vs TEB (rute terjauh, A* dengan 4 planner global, 5 percobaan per sel).

  PYTHONPATH=.pylibs python3 src/bandingkan_mppi_teb.py [data/raw/rute3_20261106] [data/raw/gazebo_teb_rute3_20261111] [hasil/<keluaran>]
Keluaran: tabel/perbandingan_mppi_teb.csv|tex (rata-rata percobaan berhasil, 8 baris) dan gambar/perbandingan_mppi_teb.png|pdf.
"""
import csv
import sys
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[1]
mppi_dir = Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT / 'data/raw/rute3_20261106'
teb_dir = Path(sys.argv[2]) if len(sys.argv) > 2 else ROOT / 'data/raw/gazebo_teb_rute3_20261111'
out = Path(sys.argv[3]) if len(sys.argv) > 3 else ROOT / 'hasil/perbandingan_mppi_teb_20261111'
(out / 'tabel').mkdir(parents=True, exist_ok=True)
(out / 'gambar').mkdir(exist_ok=True)
NM = {'dbl_gng': 'DBL-GNG', 'gng': 'GNG', 'prm': 'PRM', 'voronoi': 'Voronoi'}
SK = {'statis': 'Static', 'dinamis': 'Dynamic (8 people)'}
KOL = [('waktu_s', 'Waktu (s)', 1), ('panjang_m', 'Panjang (m)', 2), ('kecepatan_rata2_mps', 'Kec. (m/s)', 2),
       ('clearance_min_m', 'Clearance min (m)', 2), ('jarak_orang_min_m', 'Jarak ke orang min (m)', 2), ('waktu_dekat_orang_s', 'Dekat orang (s)', 1)]


def baca(d):
    rows = list(csv.DictReader(open(d / 'trials.csv')))
    return [r for r in rows if r['rute'] == '3']


def agg(rows, p, s, k):
    ok = [r for r in rows if r['planner'] == p and r['skenario'] == s and r['sukses'] == '1' and r[k] not in ('', None)]
    v = np.array([float(r[k]) for r in ok])
    return (v.mean(), v.std(ddof=1) if len(v) > 1 else 0.0) if len(v) else (np.nan, np.nan)


def sukses(rows, p, s):
    sel = [r for r in rows if r['planner'] == p and r['skenario'] == s]
    return f"{sum(r['sukses'] == '1' for r in sel)}/{len(sel)}"


M, T = baca(mppi_dir), baca(teb_dir)
hdr = ['Planner', 'Skenario', 'Lokal', 'Sukses'] + [k[1] for k in KOL]
data = []
for s in SK:
    for p in NM:
        for nama, rows in (('MPPI', M), ('TEB', T)):
            r = [NM[p], s, nama, sukses(rows, p, s)]
            for k, _, nd in KOL:
                m, sd = agg(rows, p, s, k)
                r.append('-' if np.isnan(m) else f'{m:.{nd}f} +- {sd:.{nd}f}')
            data.append(r)
with open(out / 'tabel/perbandingan_mppi_teb.csv', 'w', newline='') as f:
    w = csv.writer(f); w.writerow(hdr); w.writerows(data)
with open(out / 'tabel/perbandingan_mppi_teb.tex', 'w') as f:
    f.write('\\begin{table}[t]\n\\centering\n\\caption{Perbandingan pengendali lokal MPPI dan TEB, rute terjauh, A* dengan empat planner global, '
            '5 percobaan per sel (rata-rata $\\pm$ SD dari percobaan berhasil).}\n\\label{tab:mppi_teb}\n\\small\n'
            '\\begin{tabular}{llll' + 'r' * len(KOL) + '}\n\\toprule\n' + ' & '.join(hdr) + ' \\\\\n\\midrule\n')
    for i, r in enumerate(data):
        f.write(' & '.join(c.replace('+-', '$\\pm$') for c in r) + ' \\\\\n')
        if i % 2 == 1 and i < len(data) - 1:
            f.write('\\addlinespace\n')
    f.write('\\bottomrule\n\\end{tabular}\n\\end{table}\n')

# gambar: batang berkelompok MPPI vs TEB untuk waktu dan jarak ke orang minimum (dinamis) dan waktu (statis)
plt.rcParams.update({'font.size': 9, 'axes.spines.top': False, 'axes.spines.right': False, 'figure.dpi': 120})
panel = [('statis', 'waktu_s', 'Time (s), static'), ('dinamis', 'waktu_s', 'Time (s), dynamic'),
         ('dinamis', 'jarak_orang_min_m', 'Min. person distance (m), dynamic'), ('dinamis', 'waktu_dekat_orang_s', 'Time near people (s), dynamic')]
fig, axs = plt.subplots(1, 4, figsize=(14, 3.3))
x = np.arange(len(NM)); w = 0.38
for ax, (s, k, judul) in zip(axs, panel):
    for j, (nama, rows, c) in enumerate((('MPPI', M, '#1f77b4'), ('TEB', T, '#ff7f0e'))):
        mv = [agg(rows, p, s, k) for p in NM]
        ax.bar(x + (j - 0.5) * w, [m for m, _ in mv], w, yerr=[sd for _, sd in mv], capsize=2, color=c, label=nama)
    ax.set_xticks(x); ax.set_xticklabels([NM[p] for p in NM], rotation=20); ax.set_title(judul, fontsize=9)
h, l = axs[0].get_legend_handles_labels()
fig.legend(h, l, loc='lower center', ncol=2, frameon=False, fontsize=9, bbox_to_anchor=(0.5, -0.06))
fig.suptitle('Local controller comparison (A* + 4 global planners), bars = mean, whiskers = SD', fontsize=9)
fig.tight_layout()
for e in ('png', 'pdf'):
    fig.savefig(out / 'gambar' / f'perbandingan_mppi_teb.{e}', dpi=300, bbox_inches='tight')
print('ok ->', out)
