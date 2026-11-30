#!/usr/bin/env python3
"""Buat media/walk_inplace.dae dan media/talk_inplace.dae dari animasi bawaan Gazebo: gerak akar (Hips) dihilangkan, anggota badan tetap bergerak.

walk.dae adalah rekaman mocap yang menggerakkan pinggul maju 1,37 m per siklus 5,79 s. Gazebo menambahkan translasi akar itu ke pose
aktor, jadi aktor yang digerakkan dari luar (plugin actor_driver) terdorong jauh dari jalur yang diperintahkan (terukur sampai 15 m,
terlihat sebagai orang berkedip/berpindah). Tanpa translasi x akar, posisi aktor = pose perintah; sinkron langkah dijaga plugin
(faktor 4,23 detik animasi per meter = siklus 5,79 s / 1,37 m perjalanan akar).
talk_a.dae: pinggul bergeser ±0,2-0,35 m selama 87 s lalu melompat balik saat putaran diulang (orang berbincang tampak melompat);
x dan y akar dikunci.
  python3 buat_walk_inplace.py
"""
import re
from pathlib import Path

import numpy as np

BASIS = Path('/usr/share/gazebo-11/media/models')
KELUAR_DIR = Path(__file__).resolve().parent / 'media'


def inplace(sumber, keluar, sumbu):
    """Kunci translasi akar pada sumbu (0=x, 1=y) ke nilai kunci pertama."""
    teks = (BASIS / sumber).read_text()
    blok = re.search(r'(<animation id="_6_15_t_Hips_pose_matrix".*?</animation>)', teks, re.S).group(1)
    arr = re.search(r'(<float_array id="[^"]*output[^"]*"[^>]*>)([^<]*)(</float_array>)', blok)
    M = np.array(arr.group(2).split(), float).reshape(-1, 16)
    semula = M[:, [3 + 4 * k for k in sumbu]].copy()                 # translasi x = indeks 3, y = indeks 7 (baris-mayor)
    for k in sumbu:
        M[:, 3 + 4 * k] = M[0, 3 + 4 * k]
    baru = arr.group(1) + ' '.join(f'{v:.7g}' for v in M.reshape(-1)) + arr.group(3)
    KELUAR_DIR.mkdir(exist_ok=True)
    (KELUAR_DIR / keluar).write_text(teks.replace(blok, blok.replace(arr.group(0), baru)))
    print(f'{keluar}: sumbu {sumbu} dikunci; rentang semula', np.round(np.ptp(semula, axis=0), 3), 'm')


inplace('walk.dae', 'walk_inplace.dae', (0,))
inplace('talk_a.dae', 'talk_inplace.dae', (0, 1))
