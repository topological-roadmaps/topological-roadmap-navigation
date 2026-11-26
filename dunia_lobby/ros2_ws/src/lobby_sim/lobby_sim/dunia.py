"""Orang di dunia lobby: spesifikasi 8 orang (pejalan beranimasi + pasangan + dua orang berbincang), pembuat SDF aktor,
dan badan lidar. Perilaku jalan (rute alami, proxemics/reaktif terhadap robot) memakai `Pejalan` milik eksperimen DBL-GNG,
jadi identik dengan eksperimen sebelumnya; yang baru hanya tampilannya (aktor berkerangka, bukan silinder).

Urutan PERAN = urutan orang ditambahkan saat jumlah orang N dinaikkan (N=8: 5 pejalan, 1 pasangan, 2 orang berbincang;
N=5 setara jurnal acuan). Semua deterministik (seed tetap) supaya tiap planner menghadapi orang yang sama.
"""
import math
import os

import numpy as np

import dbl_gng_exp.orang as _og
from dbl_gng_exp.orang import Pejalan, _Ruang, proxy_xml, rute_alami      # noqa: F401

def buat_ruang():
    """Ruang bebas untuk rute orang. Pintu ruang B hanya 0,9 m (jarak bebas tengah 0,45 m), jadi A* memakai ambang 0,36 m agar
    orang bisa lewat; setelah itu ambang naik ke 0,46 m supaya pemotongan sudut (kurva/pintas) tidak mendekati pilar atau perabot."""
    _og.R_ORANG = 0.36
    r = _Ruang(muat_peta())
    _og.R_ORANG = 0.46
    return r
from dbl_gng_planner.graph_planner import Grid

# titik tujuan (m) per rute, semuanya di ruang lapang lobby/ruang A; rute dicari A* di peta (menghindari perabot, pilar)
P_MASUK, P_RESEP, P_VEND = (0.0, -5.6), (3.5, 4.9), (11.4, 6.0)
P_TENGAH, P_ANTARA, P_PINTU_A = (3.8, 0.0), (-3.2, 0.0), (-5.9, 4.0)
P_LORONG, P_TIMUR_S, P_TIMUR_U = (12.0, 0.0), (10.5, -4.5), (10.5, 4.0)
P_RUANG_A1, P_RUANG_A2 = (-9.5, 1.2), (-8.0, 6.0)          # di dalam ruang A (konsultasi)
P_RUANG_B1, P_RUANG_B2 = (-9.5, -1.6), (-7.9, -6.3)         # di dalam ruang B (rapat), lewat pintu sempit 0,9 m
PERAN = [
    dict(jenis='jalan', seed=11, v=(0.55, 0.85), dwell=(1.0, 6.0), n_rute=9,
         poi=[P_MASUK, P_RESEP, P_VEND, P_TENGAH, P_ANTARA, P_TIMUR_S]),                       # pengunjung bolak-balik
    dict(jenis='jalan', seed=23, v=(0.5, 0.8), dwell=(1.5, 5.0), n_rute=9,
         poi=[P_VEND, P_ANTARA, P_PINTU_A, P_RUANG_A1, P_RUANG_A2, P_TENGAH, P_MASUK, P_LORONG]),
    dict(jenis='jalan', seed=31, v=(0.5, 0.8), dwell=(1.0, 4.0), n_rute=9, geser=0.0, kel='p',
         poi=[P_MASUK, P_TIMUR_U, P_RESEP, P_TIMUR_S]),                                         # pasangan (orang 1)
    dict(jenis='jalan', seed=31, v=(0.5, 0.8), dwell=(1.0, 4.0), n_rute=9, geser=0.75, kel='p',
         poi=[P_MASUK, P_TIMUR_U, P_RESEP, P_TIMUR_S]),                                         # pasangan (orang 2, di sampingnya)
    dict(jenis='bicara', x=4.6, y=-1.2, yaw=0.0),                                               # dua orang berbincang berhadapan
    dict(jenis='jalan', seed=47, v=(0.45, 0.75), dwell=(2.0, 6.0), n_rute=9,
         poi=[P_RUANG_B1, P_TENGAH, P_LORONG, P_RESEP, P_RUANG_B2, P_ANTARA]),
    dict(jenis='jalan', seed=59, v=(0.55, 0.9), dwell=(1.0, 5.0), n_rute=9,
         poi=[P_LORONG, P_MASUK, P_ANTARA, P_VEND, P_TIMUR_S]),
    dict(jenis='bicara', x=5.6, y=-1.2, yaw=math.pi),
]
TINGGI = 1.0138


def pilih(n):
    """Peran terpilih untuk N orang, dengan nama: aktor_k (pejalan) dan bicara_k (berbincang)."""
    out, k = [], {'jalan': 0, 'bicara': 0}
    for p in PERAN[:max(0, min(int(n), len(PERAN)))]:
        out.append(dict(p, nama=('aktor_' if p['jenis'] == 'jalan' else 'bicara_') + str(k[p['jenis']])))
        k[p['jenis']] += 1
    return out


def media(nama):
    """Animasi tanpa gerak akar (lihat buat_walk_inplace.py)."""
    from ament_index_python.packages import get_package_share_directory
    try:
        return os.path.join(get_package_share_directory('lobby_sim'), 'media', nama)
    except Exception:
        return os.path.join(os.path.dirname(__file__), '..', '..', '..', '..', 'media', nama)


def muat_peta():
    from ament_index_python.packages import get_package_share_directory
    try:
        yml = os.path.join(get_package_share_directory('lobby_sim'), 'maps', 'lobby.yaml')
    except Exception:
        yml = os.path.join(os.path.dirname(__file__), '..', '..', '..', '..', 'maps', 'lobby.yaml')
    return Grid.from_yaml(yml)


def rute(peran, ruang):
    return rute_alami(peran['poi'], seed=peran['seed'], v=peran['v'], dwell=peran['dwell'], n_rute=peran['n_rute'], ruang=ruang)


def _actor(nama, skin, anim, x, y, yaw, roll=1.5707, tambah_yaw=1.5707, z=TINGGI, ix='false'):
    """walk.dae: kerangka Y-atas (roll 90 deg, yaw+90 deg). talk_a.dae: kerangka Z-atas (roll 0, yaw apa adanya)."""
    pose = f'{x:.3f} {y:.3f} {z:.4f} {roll} 0 {yaw + tambah_yaw:.4f}'
    return (f'<actor name="{nama}"><skin><filename>{skin}</filename><scale>1.0</scale></skin>'
            f'<animation name="{anim}"><filename>{skin}</filename><scale>1.0</scale><interpolate_x>{ix}</interpolate_x></animation>'
            f'<script><loop>true</loop><delay_start>0.0</delay_start><auto_start>true</auto_start>'
            f'<trajectory id="0" type="{anim}"><waypoint><time>0</time><pose>{pose}</pose></waypoint>'
            f'<waypoint><time>10</time><pose>{pose}</pose></waypoint></trajectory></script></actor>')


PLUGIN_STATE = """<plugin name="gazebo_ros_state" filename="libgazebo_ros_state.so">
      <ros><namespace>/gazebo</namespace></ros><update_rate>1.0</update_rate></plugin>"""


def kamera_xml(nama, pose, w=1600, h=900, fov=1.2, rate=1):
    """Kamera virtual (topik /cam/<nama>/image_raw) untuk memotret dunia tanpa jendela, mis. gambar jurnal."""
    return (f'<model name="kam_{nama}"><static>true</static><pose>{pose}</pose><link name="l"><sensor type="camera" name="c">'
            f'<always_on>1</always_on><update_rate>{rate}</update_rate><camera><horizontal_fov>{fov}</horizontal_fov><image><width>{w}</width>'
            f'<height>{h}</height></image><clip><near>0.1</near><far>80</far></clip></camera><plugin name="cam_{nama}" '
            f'filename="libgazebo_ros_camera.so"><ros><namespace>/cam</namespace></ros><camera_name>{nama}</camera_name>'
            f'<frame_name>cam</frame_name></plugin></sensor></link></model>')


REKAM = [('rekam_atas', '2 0 26 0 1.5708 1.5708', 1280, 720, 1.2, 10), ('rekam_serong', '2 -19 13 0 0.62 1.5708', 1280, 720, 1.4, 10)]   # untuk video
KAMERA = [('atas', '2 0 26 0 1.5708 1.5708', 2000, 1100, 1.2), ('serong', '2 -19 13 0 0.62 1.5708', 2000, 1100, 1.4),
          ('dekat', '5.1 -5.2 3.2 0 0.62 1.5708', 1600, 900, 0.9)]      # menghadap utara ke dua orang yang berbincang


def buat_dunia(world_text, n, kamera=False):   # kamera: False | True (foto 1 Hz) | 'rekam' (video 10 Hz)
    """Sisipkan N orang (aktor beranimasi + badan lidar tak terlihat) + plugin state + penggerak aktor ke teks world."""
    extra = [PLUGIN_STATE]
    if kamera:
        extra += [kamera_xml(*k) for k in (REKAM if kamera == 'rekam' else KAMERA)]
    peran = pilih(n)
    if peran:
        extra.append('<plugin name="actor_driver" filename="libactor_driver.so"><prefix>aktor_</prefix>'
                     '<topic>/aktor_pose</topic><faktor>4.23</faktor></plugin>')   # 5,79 s siklus / 1,37 m = 4,23 s animasi per meter: kaki tidak meluncur
        ruang = buat_ruang()
    for p in peran:
        if p['jenis'] == 'jalan':
            pts, _ = rute(p, ruang)
            x, y, yaw = pts[0][1:]
            extra.append(_actor(p['nama'], media('walk_inplace.dae'), 'walking', x, y, yaw, ix='false'))
        else:
            x, y, yaw = p['x'], p['y'], p['yaw']
            # talk_a.dae: pada yaw perintah 0 orang menghadap +y (terukur dari foto), jadi yaw perintah = arah hadap - 90 derajat.
            # Akar animasinya bergeser (0, -0,748) di bingkai badan dan +1,046 m ke atas (terukur dari pose dunia aktor):
            # dikompensasi supaya badan berdiri tepat di (x, y) dengan kaki di lantai.
            yc = yaw - math.pi / 2
            xs, ys = x - math.sin(yc) * 0.7483, y + math.cos(yc) * 0.7483
            extra.append(_actor(p['nama'], media('talk_inplace.dae'), 'talk', xs, ys, yc, roll=0.0, tambah_yaw=0.0, z=TINGGI - 1.046366, ix='true'))
        extra.append(proxy_xml(p['nama'], x, y, yaw))
    i = world_text.rindex('</world>')
    return world_text[:i] + '\n'.join(extra) + '\n' + world_text[i:]
