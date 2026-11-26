#!/usr/bin/env python3
"""Ringkasan tabel dari hasil eksperimen: ros2 run voronoi_graph_exp ringkas <folder_hasil>"""
import csv
import os
import sys

import numpy as np


def _read(path):
    with open(path) as f:
        return list(csv.DictReader(f))


def _f(rows, key, only_ok=False):
    v = [float(r[key]) for r in rows if r.get(key, '') not in ('', 'nan') and (not only_ok or r.get('sukses') == '1')]
    return np.array(v)


def main(args=None):
    folder = (args or sys.argv[1:] or ['.'])[0]
    p = os.path.join(folder, 'perencanaan.csv')
    if os.path.exists(p):
        rows = _read(p)
        print('PERENCANAAN SAJA (rata-rata pada pasangan yang berhasil)')
        print(f"{'planner':<15}{'sukses':>8}{'latensi ms':>12}{'panjang m':>11}{'clearance min m':>17}{'belok total rad':>17}")
        for name in dict.fromkeys(r['planner'] for r in rows):
            rs = [r for r in rows if r['planner'] == name]
            ok = [r for r in rs if r['sukses'] == '1']
            if not ok:
                print(f'{name:<15}{0:>5}/{len(rs)}')
                continue
            m = lambda k: _f(ok, k).mean()
            print(f"{name:<15}{len(ok):>5}/{len(rs):<2}{m('latensi_ms'):>12.1f}{m('panjang_m'):>11.2f}"
                  f"{m('clearance_min_m'):>17.2f}{m('belok_total_rad'):>17.2f}")
        print()
    p = os.path.join(folder, 'navigasi.csv')
    if os.path.exists(p):
        rows = _read(p)
        print('NAVIGASI NYATA PER KONFIGURASI (planner_controller)')
        print(f"{'konfigurasi':<14}{'berhasil':>9}{'waktu s':>9}{'tempuh m':>10}{'kec m/s':>9}{'jarak min rintangan m':>23}{'terkecil':>10}{'jarak min manusia':>19}{'kontak':>8}")
        for tag in dict.fromkeys(r['tag'] for r in rows):
            rs = [r for r in rows if r['tag'] == tag]
            ok = [r for r in rs if r['sukses'] == '1']
            if not ok:
                print(f'{tag:<14}{0:>6}/{len(rs)}')
                continue
            d = _f(ok, 'jarak_min_rintangan_m')
            hm = _f(rs, 'jarak_min_manusia_m')
            kt = _f(rs, 'kontak_manusia')
            extra = f"{hm.min():>14.2f}{int(kt.sum()):>9}/{len(kt)}" if len(hm) else f"{'-':>14}{'-':>10}"
            print(f"{tag:<14}{len(ok):>6}/{len(rs):<2}{_f(ok, 'waktu_s').mean():>9.1f}{_f(ok, 'tempuh_m').mean():>10.2f}"
                  f"{_f(ok, 'kec_rata2_mps').mean():>9.3f}{d.mean():>23.3f}{d.min():>10.3f}{extra}")


if __name__ == '__main__':
    main()
