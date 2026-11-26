#!/usr/bin/env python3
"""Verifikasi pejalan IDENTIK antarpercobaan dinamis (salinan `paket_ambil_ulang_simulasi/verifikasi_kondisi_sama.py` dengan satu perbaikan teknis).

Perbedaan dari skrip asli (toleransi TIDAK dilonggarkan, tetap 0,15 m):
  * Lintasan disampling tiap ~0,2 s, sedangkan skrip asli mencocokkan kotak waktu 0,1 s secara persis (hanya ~65% kotak terisi), sehingga dua percobaan
    yang fase sampling-nya berbeda 0,1 s tidak punya kotak yang sama dan bisa gagal palsu. Di sini tiap lintasan di-INTERPOLASI LINEAR ke kisi 0,1 s.
  * Bila trials.csv punya kolom `jeda_reset_tujuan_s` (selang antara pejalan mulai bergerak dan tujuan dikirim; t_s lintasan dihitung dari tujuan dikirim),
    waktu jadwal pejalan = t_s + jeda. Dengan itu semua percobaan dibandingkan pada waktu jadwal yang sama.
Selebihnya sama dengan skrip asli (posisi aktor_0..5 identik, bicara_0..1 diam, tidak ada pejalan < --jarak_awal dari titik awal robot pada t = 0,
kolom wajib, jumlah percobaan per konfigurasi).

Pemakaian:  PYTHONPATH=~/pylibs_verifikasi python3 verifikasi_pejalan_identik.py <folder> [<folder> ...] [--toleransi 0.15] [--durasi 60] [--jarak_awal 1.5] [--ulangan 5]
Kode keluar 0 bila lolos, 1 bila gagal.
"""
import argparse
import glob
import math
import os
import re
import sys

import numpy as np
import pandas as pd

WAJIB_TRIALS = ['planner', 'skenario', 'rute', 'ulangan', 'sukses', 'status', 'waktu_s', 'panjang_m', 'clearance_min_m', 'clearance_rata2_m',
                'jarak_orang_min_m', 'kontak_statis', 'kontak_orang', 'galat_akhir_m', 'waktu_sim_mulai_s']
WAJIB_LINTASAN = ['t_s', 'x', 'y', 'jarak_orang_min_m'] + [f'aktor_{i}_{c}' for i in range(6) for c in 'xy'] + [f'bicara_{i}_{c}' for i in range(2) for c in 'xy']
PEJALAN = [f'aktor_{i}' for i in range(6)] + ['bicara_0', 'bicara_1']
POLA = re.compile(r'(?P<planner>.+)_(?P<skenario>statis|dinamis)_r(?P<rute>\d+)_u(?P<ulangan>\d+)\.csv$')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('folder', nargs='+')
    ap.add_argument('--toleransi', type=float, default=0.15)
    ap.add_argument('--durasi', type=float, default=60.0, help='bandingkan posisi pejalan pada 0..durasi detik jadwal pertama')
    ap.add_argument('--jarak_awal', type=float, default=1.5)
    ap.add_argument('--ulangan', type=int, default=5)
    a = ap.parse_args()
    gagal, info = [], []
    seri = {}                                   # nama berkas -> DataFrame berindeks waktu jadwal
    jeda_semua = []
    for fol in a.folder:
        tp = os.path.join(fol, 'trials.csv')
        if not os.path.exists(tp):
            gagal.append(f'{fol}: trials.csv tidak ada')
            continue
        tr = pd.read_csv(tp)
        kurang = [k for k in WAJIB_TRIALS if k not in tr.columns]
        if kurang:
            gagal.append(f'{fol}: kolom trials.csv hilang: {kurang}')
        for k, n in tr.groupby(['planner', 'skenario', 'rute']).size().items():
            if n != a.ulangan:
                gagal.append(f'{fol}: konfigurasi {k} berisi {n} percobaan, seharusnya {a.ulangan}')
        jeda = {}
        if 'jeda_reset_tujuan_s' in tr.columns:
            for _, r in tr.iterrows():
                if pd.notna(r['jeda_reset_tujuan_s']) and r['jeda_reset_tujuan_s'] != '':
                    jeda[(r['planner'], r['skenario'], int(r['rute']), int(r['ulangan']))] = float(r['jeda_reset_tujuan_s'])
        for f in sorted(glob.glob(os.path.join(fol, 'lintasan', '*_dinamis_r*_u*.csv'))):
            df = pd.read_csv(f)
            kurang = [k for k in WAJIB_LINTASAN if k not in df.columns]
            if kurang:
                gagal.append(f'{f}: kolom lintasan hilang: {kurang}')
                continue
            m = POLA.search(os.path.basename(f))
            j = jeda.get((m['planner'], m['skenario'], int(m['rute']), int(m['ulangan'])), 0.0) if m else 0.0
            if m and jeda:
                jeda_semua.append(j)
            df = df.copy()
            df['t_jadwal'] = df.t_s.astype(float) + j
            seri[f] = df
    if not seri:
        gagal.append('tidak ada lintasan dinamis yang bisa diperiksa')
    else:
        info.append(f'{len(seri)} percobaan dinamis diperiksa (interpolasi linear ke kisi 0,1 s; toleransi {a.toleransi} m)')
        if jeda_semua:
            info.append(f'  jeda reset->tujuan: min {min(jeda_semua):.3f} s, maks {max(jeda_semua):.3f} s (dipakai untuk menyelaraskan waktu jadwal)')
        t_awal = max(float(df.t_jadwal.iloc[0]) for df in seri.values())          # awal jendela bersama
        t_akhir = min(min(float(df.t_jadwal.iloc[-1]) for df in seri.values()), a.durasi)
        kisi = np.arange(math.ceil(t_awal * 10) / 10, t_akhir + 1e-9, 0.1)
        if len(kisi) < 100:
            gagal.append(f'jendela waktu bersama hanya {len(kisi) / 10:.1f} detik (< 10 detik)')
        info.append(f'  jendela bandingan: jadwal {kisi[0]:.1f}..{kisi[-1]:.1f} s ({len(kisi)} titik)')
        nama = sorted(seri)
        acuan = nama[0]
        info.append(f'  acuan: {os.path.basename(acuan)}')

        def interp(df, p):
            t = df.t_jadwal.values
            return np.interp(kisi, t, df[p + '_x'].values), np.interp(kisi, t, df[p + '_y'].values)
        maks = {p: 0.0 for p in PEJALAN}
        terburuk = {}
        for p in PEJALAN:
            rx, ry = interp(seri[acuan], p)
            for f in nama:
                x, y = interp(seri[f], p)
                d = float(np.nanmax(np.hypot(x - rx, y - ry)))
                if d > maks[p]:
                    maks[p], terburuk[p] = d, os.path.basename(f)
        for p in PEJALAN:
            ok = maks[p] <= a.toleransi
            info.append(f'  {p}: selisih maksimum {maks[p]:.3f} m ' + ('LOLOS' if ok else f'GAGAL (terburuk di {terburuk.get(p, "?")})'))
            if not ok:
                gagal.append(f'{p}: pejalan tidak identik antarpercobaan (selisih {maks[p]:.2f} m > {a.toleransi} m)')
        for f, df in seri.items():
            t0 = df.iloc[0]
            dmin = min(math.hypot(t0.x - t0[f'aktor_{i}_x'], t0.y - t0[f'aktor_{i}_y']) for i in range(6))
            if dmin < a.jarak_awal:
                gagal.append(f'{os.path.basename(f)}: pejalan terdekat {dmin:.2f} m dari titik awal robot pada t=0 (< {a.jarak_awal} m)')
    print('\n'.join(info))
    if gagal:
        print('\nHASIL: GAGAL')
        for g in gagal[:40]:
            print(' -', g)
        if len(gagal) > 40:
            print(f' ... dan {len(gagal) - 40} lainnya')
        sys.exit(1)
    print('\nHASIL: LOLOS. Kondisi pejalan identik antarpercobaan dan format lengkap.')


if __name__ == '__main__':
    main()
