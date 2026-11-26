#!/usr/bin/env python3
"""Tabel dan gambar dari data Gazebo (trials.csv + lintasan/*.csv), format mengikuti jurnal acuan (Fig. 5-8).

  PYTHONPATH=.pylibs python3 src/analisis_gazebo.py [data/raw/<folder_gazebo>]      (bawaan: folder gazebo_* terbaru)
Keluaran: hasil/<folder>/{tabel,gambar}/
  tabel: ringkasan_gazebo, per_rute, sukses_per_rute, uji_berpasangan_gazebo  (.csv + .tex)
  gambar: metrik_gazebo (batang 6 metrik, statis vs dinamis), lintasan_statis / lintasan_dinamis (overlay semua percobaan),
          lintasan_per_rute (satu planner per kolom, satu rute per baris, dinamis)
Statistik: unit = (rute, ulangan) dalam satu skenario; selisih berpasangan terhadap DBL-GNG hanya pada pasangan yang KEDUANYA
berhasil; uji permutasi sign-flip dua sisi + koreksi Holm. Metrik waktu/panjang/clearance dirata-ratakan hanya dari percobaan berhasil.
"""
import csv
import os
import sys
from pathlib import Path

import numpy as np
from PIL import Image

import analisis as A                      # pembantu tabel/statistik/gaya gambar dari analisis offline
from analisis import plt, WARNA, NM, fmt_p, holm, sign_flip_p, simpan

ROOT = Path(__file__).resolve().parents[1]
LOKAL = os.environ.get('LOKAL', 'MPPI')      # nama pengendali lokal pada judul (MPPI | TEB)
PETA = ROOT / 'dunia_lobby/maps/lobby.pgm'
ORIGIN, RES = (-14.0, -9.0), 0.05
PLANNER = ['dbl_gng', 'gng', 'prm', 'voronoi']
SKEN = ['statis', 'dinamis']
RUTE = {1: 'Reception desk', 2: 'Room B (narrow door)', 3: 'Room A to dead-end corridor'}
WRUTE = {1: '#1b9e77', 2: '#d95f02', 3: '#7570b3'}
METRIK = [('sukses', 'Success rate (%)'), ('panjang_m', 'Path length (m)'), ('waktu_s', 'Navigation time (s)'),
          ('clearance_min_m', 'Min. clearance (m)'), ('clearance_rata2_m', 'Mean clearance (m)'),
          ('jarak_orang_min_m', 'Min. distance to person (m)')]


def baca_trials(d):
    rows = list(csv.DictReader(open(d / 'trials.csv')))
    for r in rows:
        for k, v in r.items():
            if k in ('planner', 'skenario', 'nama_rute', 'status'):
                continue
            try:
                r[k] = float(v)
            except (ValueError, TypeError):
                r[k] = np.nan
        r['rute'], r['ulangan'], r['sukses'] = int(r['rute']), int(r['ulangan']), int(r['sukses'])
    return rows


def sel(rows, **f):
    return [r for r in rows if all(r[k] == v for k, v in f.items())]


def ci95(x, n=4000, seed=0):
    x = np.asarray(x, float)
    x = x[np.isfinite(x)]
    if len(x) < 2:
        return (np.nan, np.nan)
    rng = np.random.default_rng(seed)
    m = rng.choice(x, size=(n, len(x))).mean(axis=1)
    return tuple(np.percentile(m, [2.5, 97.5]))


def nilai(rows, k):
    return np.array([r[k] for r in rows if r['sukses'] == 1 and np.isfinite(r[k])])


def tabel_ringkas(rows, out):
    hdr = ['Planner', 'Skenario', 'n', 'Sukses (\\%)', 'Panjang (m)', 'Waktu (s)', 'Kec. rata-rata (m/s)', 'Clearance min (m)',
           'Clearance rata-rata (m)', 'Jarak ke orang min (m)', 'Dekat orang <1,2 m (s)', 'Kontak']
    data = []
    for sk in SKEN:
        for p in PLANNER:
            s = sel(rows, planner=p, skenario=sk)
            if not s:
                continue
            ok = [r for r in s if r['sukses'] == 1]
            kontak = int(sum((r['kontak_statis'] == 1) or (r['kontak_orang'] == 1) for r in s))
            data.append([NM[p], sk, len(s), f'{100 * len(ok) / len(s):.1f}', A.pm(nilai(s, 'panjang_m'), 2), A.pm(nilai(s, 'waktu_s'), 1),
                         A.pm(nilai(s, 'kecepatan_rata2_mps'), 2), A.pm(nilai(s, 'clearance_min_m'), 2), A.pm(nilai(s, 'clearance_rata2_m'), 2),
                         A.pm(nilai(s, 'jarak_orang_min_m'), 2) if sk == 'dinamis' else '-',
                         A.pm(nilai(s, 'waktu_dekat_orang_s'), 1) if sk == 'dinamis' else '-', kontak])
    A.tabel(out, 'ringkasan_gazebo', hdr, data, 'Hasil navigasi di Gazebo (lobby), semua rute digabung; rata-rata $\\pm$ simpangan baku dari percobaan berhasil. Kontak = percobaan dengan clearance < 0 atau jarak orang < 0,46 m.')
    # per rute
    hdr2 = ['Skenario', 'Rute', 'Planner', 'n', 'Sukses (\\%)', 'Panjang (m)', 'Waktu (s)', 'Clearance min (m)', 'Clearance rata-rata (m)', 'Jarak ke orang min (m)']
    d2 = []
    for sk in SKEN:
        for rt in RUTE:
            for p in PLANNER:
                s = sel(rows, planner=p, skenario=sk, rute=rt)
                if not s:
                    continue
                d2.append([sk, RUTE[rt], NM[p], len(s), f'{100 * np.mean([r["sukses"] for r in s]):.0f}', A.pm(nilai(s, 'panjang_m'), 2),
                           A.pm(nilai(s, 'waktu_s'), 1), A.pm(nilai(s, 'clearance_min_m'), 2), A.pm(nilai(s, 'clearance_rata2_m'), 2),
                           A.pm(nilai(s, 'jarak_orang_min_m'), 2) if sk == 'dinamis' else '-'])
    A.tabel(out, 'per_rute', hdr2, d2, 'Hasil per rute dan skenario (percobaan berhasil).')


def tabel_uji(rows, out):
    d = []
    for sk in SKEN:
        for k, lab in (('waktu_s', 'Waktu'), ('panjang_m', 'Panjang'), ('clearance_min_m', 'Clearance min'), ('clearance_rata2_m', 'Clearance rata-rata')) + \
                      ((('jarak_orang_min_m', 'Jarak ke orang min'),) if sk == 'dinamis' else ()):
            base = {(r['rute'], r['ulangan']): r[k] for r in sel(rows, planner='dbl_gng', skenario=sk) if r['sukses'] == 1}
            ps, info = [], []
            for p in PLANNER[1:]:
                o = {(r['rute'], r['ulangan']): r[k] for r in sel(rows, planner=p, skenario=sk) if r['sukses'] == 1}
                ids = sorted(set(base) & set(o))
                diff = np.array([o[i] - base[i] for i in ids])
                ps.append(sign_flip_p(diff))
                info.append((p, float(diff.mean()) if len(diff) else np.nan, len(ids)))
            for (p, md, n), pa in zip(info, holm(np.array(ps))):
                d.append([sk, lab, f'{NM[p]} vs DBL-GNG', n, f'{md:+.3f}', fmt_p(pa)])
    A.tabel(out, 'uji_berpasangan_gazebo', ['Skenario', 'Metrik', 'Pasangan', 'n', 'Selisih rata-rata', 'p (Holm)'], d,
            'Uji permutasi sign-flip berpasangan per (rute, ulangan) pada pasangan yang kedua-duanya berhasil; selisih = planner $-$ DBL-GNG, koreksi Holm.')
    d3 = []
    for sk in SKEN:
        for p in PLANNER:
            row = [NM[p], sk]
            for rt in RUTE:
                s = sel(rows, planner=p, skenario=sk, rute=rt)
                row.append(f'{int(sum(r["sukses"] for r in s))}/{len(s)}')
            d3.append(row)
    A.tabel(out, 'sukses_per_rute', ['Planner', 'Skenario'] + [RUTE[r] for r in RUTE], d3, 'Jumlah percobaan berhasil per rute.')


def tabel_rencana(d, out):
    """Waktu perencanaan global selama percobaan Gazebo (tiap permintaan replanning 3 Hz), dari plan_<planner>_<skenario>.csv."""
    hdr = ['Planner', 'Skenario', 'Permintaan', 'Gagal (\\%)', 'Waktu total median (ms)', 'Waktu total p95 (ms)', 'Waktu cari A* median (ms)',
           'Node graf', 'Sisi graf']
    data = []
    for sk in SKEN:
        for p in PLANNER:
            f = d / f'plan_{p}_{sk}.csv'
            if not f.exists():
                continue
            r = list(csv.DictReader(open(f)))
            ok = [x for x in r if x['ok'] == '1']
            tt = np.array([float(x['total_ms']) for x in ok])
            cc = np.array([float(x['cari_ms']) for x in ok])
            nd = np.array([float(x['node']) for x in r])
            sd = np.array([float(x['sisi']) for x in r])
            data.append([NM[p], sk, len(r), f'{100 * (1 - len(ok) / len(r)):.1f}', f'{np.median(tt):.1f}', f'{np.percentile(tt, 95):.1f}',
                         f'{np.median(cc):.2f}', f'{np.median(nd):.0f}', f'{np.median(sd):.0f}'])
    A.tabel(out, 'waktu_perencanaan_gazebo', hdr, data,
            'Waktu perencanaan global per permintaan selama percobaan Gazebo (replanning 3 Hz): A* di graf + costmap + penghalusan.')


def gambar_batang(rows, out):
    fig, axs = plt.subplots(2, 3, figsize=(11, 6.2))
    lebar = 0.18
    for ax, (k, lab) in zip(axs.ravel(), METRIK):
        for i, p in enumerate(PLANNER):
            for j, sk in enumerate(SKEN):
                s = sel(rows, planner=p, skenario=sk)
                if not s or (k == 'jarak_orang_min_m' and sk == 'statis'):
                    continue
                v = np.array([100.0 * r['sukses'] for r in s]) if k == 'sukses' else nilai(s, k)
                if not len(v):
                    continue
                lo, hi = ci95(v)
                m = float(np.mean(v))
                x = j + (i - 1.5) * lebar
                ax.bar(x, m, lebar * 0.92, color=WARNA[p], alpha=0.55 if sk == 'statis' else 0.95, hatch='//' if sk == 'statis' else '',
                       edgecolor='k', linewidth=0.4)
                if np.isfinite(lo):
                    ax.errorbar(x, m, yerr=[[m - lo], [hi - m]], color='k', lw=0.8, capsize=2)
        ax.set_xticks([0, 1], ['Static', 'Dynamic (8 people)'])
        ax.set_xlim(-0.55, 1.55)
        ax.set_ylabel(lab)
        if k == 'sukses':
            ax.set_ylim(0, 110)
    from matplotlib.patches import Patch
    fig.legend(handles=[Patch(facecolor=WARNA[p], edgecolor='k', label=NM[p] + ' + A* + ' + LOKAL) for p in PLANNER], loc='lower center', ncol=4, frameon=False, fontsize=8)
    fig.suptitle('Average performance of planner configurations (A* + ' + LOKAL + '), bars = mean, whiskers = 95% bootstrap CI', fontsize=9)
    fig.tight_layout(rect=(0, 0.04, 1, 0.97))
    simpan(fig, out, 'metrik_gazebo')


def latar():
    img = np.array(Image.open(PETA))
    return np.where(img < 50, 0.0, np.where(img < 230, 0.8, 1.0))[::-1], [ORIGIN[0], ORIGIN[0] + img.shape[1] * RES, ORIGIN[1], ORIGIN[1] + img.shape[0] * RES]


def lintasan(d, p, sk, rt=None):
    out = []
    for f in sorted((d / 'lintasan').glob(f'{p}_{sk}_r*_u*.csv')):
        r = int(f.stem.split('_r')[1].split('_')[0])
        if rt is not None and r != rt:
            continue
        a = np.genfromtxt(f, delimiter=',', skip_header=1)
        if a.ndim == 2 and len(a) > 2:
            out.append((r, a[:, 1], a[:, 2]))
    return out


def gambar_lintasan(d, rows, out):
    img, ext = latar()
    for sk in SKEN:
        fig, axs = plt.subplots(2, 2, figsize=(10.5, 6.4))
        for ax, p in zip(axs.ravel(), PLANNER):
            ax.imshow(img, cmap='gray', origin='lower', extent=ext, vmin=0, vmax=1)
            for r, x, y in lintasan(d, p, sk):
                ax.plot(x, y, color=WRUTE[r], lw=0.9, alpha=0.7)
            ax.set_title(f'{NM[p]} + A* + {LOKAL} ({sk})', fontsize=9)
            ax.set_xlim(-13.5, 17.5); ax.set_ylim(-8.5, 8.5); ax.set_aspect('equal'); ax.axis('off')
        handles = [plt.Line2D([0], [0], color=c, lw=2, label=f'Route {r}: {RUTE[r]}') for r, c in WRUTE.items()]
        fig.legend(handles=handles, loc='lower center', ncol=3, frameon=False, fontsize=8)
        fig.tight_layout(rect=(0, 0.04, 1, 1))
        simpan(fig, out, f'lintasan_{sk}')
    fig, axs = plt.subplots(3, 4, figsize=(13, 7.2))
    for i, rt in enumerate(RUTE):
        for j, p in enumerate(PLANNER):
            ax = axs[i, j]
            ax.imshow(img, cmap='gray', origin='lower', extent=ext, vmin=0, vmax=1)
            for _, x, y in lintasan(d, p, 'dinamis', rt):
                ax.plot(x, y, color=WRUTE[rt], lw=0.9, alpha=0.75)
            if i == 0:
                ax.set_title(NM[p], fontsize=9)
            if j == 0:
                ax.text(-0.02, 0.5, RUTE[rt], transform=ax.transAxes, rotation=90, va='center', ha='right', fontsize=7)
            ax.set_xlim(-13.5, 17.5); ax.set_ylim(-8.5, 8.5); ax.set_aspect('equal'); ax.axis('off')
    fig.suptitle('All dynamic-scenario trajectories (8 people), per route and planner', fontsize=9)
    fig.tight_layout()
    simpan(fig, out, 'lintasan_per_rute')


def main():
    d = Path(sys.argv[1]) if len(sys.argv) > 1 else sorted((ROOT / 'data/raw').glob('gazebo_*'))[-1]
    out = Path(os.environ.get('HASIL_ROOT', ROOT / 'hasil')) / d.name        # HASIL_ROOT: folder keluaran lain (mis. data_baru_fix/hasil); bawaan = hasil/
    (out / 'tabel').mkdir(parents=True, exist_ok=True)
    (out / 'gambar').mkdir(exist_ok=True)
    rows = baca_trials(d)
    print(d.name, ':', len(rows), 'percobaan')
    tabel_ringkas(rows, out)
    tabel_uji(rows, out)
    tabel_rencana(d, out)
    gambar_batang(rows, out)
    gambar_lintasan(d, rows, out)
    print('Hasil di', out)


if __name__ == '__main__':
    main()
