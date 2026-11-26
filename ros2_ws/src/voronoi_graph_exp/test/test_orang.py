"""Uji unit orang berjalan (tanpa ROS/Gazebo)."""
import math
import os
import sys
import unittest
import xml.dom.minidom as minidom

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import numpy as np  # noqa: E402
from voronoi_graph_exp.orang import (DT, ORANG, R_ORANG, Pejalan, _Ruang, buat_dunia, muat_peta, pose_at, rute_alami)  # noqa: E402


RUANG = _Ruang(muat_peta())


class Sempit:                                                            # lorong: tak ada ruang samping
    def clr_di(self, pts):
        return np.zeros(len(pts))


def rute(o, **kw):
    return rute_alami(o['poi'], seed=o.get('seed', 1), v=o['v'], dwell=o['dwell'], n_rute=o['n_rute'], ruang=RUANG, **kw)


class TestOrang(unittest.TestCase):
    def test_semua_tujuan_di_ruang_bebas_dan_terjangkau(self):
        for o in ORANG:
            for q in o['poi']:
                self.assertGreaterEqual(float(RUANG.clr_di(np.array([q]))[0]), R_ORANG, f'{o["nama"]} {q}')
            for q in o['poi'][1:]:
                RUANG.astar(o['poi'][0], q)                       # tidak melempar: ada rute

    def test_lintasan_tertutup_dan_terulang(self):
        for o in ORANG:
            pts, T = rute(o)
            self.assertAlmostEqual(pts[0][1], pts[-1][1], places=6)
            self.assertAlmostEqual(pts[0][2], pts[-1][2], places=6)
            self.assertLess(abs(math.remainder(pts[0][3] - pts[-1][3], 2 * math.pi)), 1e-6)
            self.assertEqual(pts, rute(o)[0], 'seed sama -> lintasan sama')
            self.assertNotEqual(pts[:50], rute_alami(o['poi'], seed=o['seed'] + 1, ruang=RUANG)[0][:50])

    def test_waktu_naik_tegas_dan_gerak_manusiawi(self):
        for o in ORANG:
            pts, T = rute(o)
            a = np.array(pts)
            dt = np.diff(a[:, 0])
            self.assertTrue((dt > 0).all(), 'waktu waypoint harus naik tegas (Gazebo membagi dengan selisihnya)')
            sp = np.hypot(np.diff(a[:, 1]), np.diff(a[:, 2])) / np.maximum(dt, 1e-9)
            m = dt > 0.2
            self.assertLess(sp[m].max(), 0.9)                     # jalan santai (tidak lari)
            self.assertGreater(sp[m].max(), 0.4)                  # tidak merayap
            self.assertGreater(float((sp < 0.05).mean()), 0.05)   # ada berhenti
            self.assertGreater(float((sp > 0.3).mean()), 0.4)     # dan banyak berjalan
            self.assertGreater(len(np.unique(np.round(sp[sp > 0.3], 1))), 4, 'kecepatan bervariasi, bukan konstan')
            dy = np.abs((np.diff(a[:, 3]) + math.pi) % (2 * math.pi) - math.pi)
            self.assertLess(float((dy[m] / dt[m]).max()), 2.6)     # rad/s: tidak berputar mendadak
            self.assertGreater(T, 40.0)

    def test_bukan_bolak_balik_dan_menjauhi_dinding(self):
        for o in ORANG:
            a = np.array(rute(o)[0])
            xy = a[:, 1:3]
            self.assertGreaterEqual(float(RUANG.clr_di(xy).min()), R_ORANG - 0.1)
            self.assertGreater(len(np.unique(np.round(xy / 0.5), axis=0)), 40, 'menjelajah banyak titik, bukan satu garis')
            u, s, vt = np.linalg.svd(xy - xy.mean(0), full_matrices=False)
            self.assertGreater(s[1] / s[0], 0.25, 'sebaran 2D, bukan garis lurus')

    def test_dunia_xml_valid_dengan_aktor_dan_badan(self):
        w = '<sdf version="1.6"><world name="d"></world></sdf>'
        for n in (0, 1, 2):
            t = buat_dunia(w, n)
            minidom.parseString(t)
            self.assertEqual(t.count('<actor '), 0, 'orang digerakkan orang_node, bukan aktor Gazebo')
            self.assertEqual(t.count('<model name="badan_'), n)
            self.assertEqual(t.count('<model name="proxy_'), n)
        self.assertIn('libgazebo_ros_state.so', buat_dunia(w, 1))
        self.assertIn('libgazebo_ros_state.so', buat_dunia(w, 0))

    def test_badan_hanya_visual_dan_proxy_hanya_kolisi(self):
        t = buat_dunia('<sdf><world name="d"></world></sdf>', 1)
        badan = t[t.index('<model name="badan_'):t.index('<model name="proxy_')]
        proxy = t[t.index('<model name="proxy_'):]
        self.assertIn('<visual', badan)
        self.assertNotIn('<collision', badan)                         # tak boleh mendorong/melontarkan robot
        self.assertIn('<kinematic>true</kinematic>', badan)
        self.assertNotIn('<visual', proxy)
        self.assertGreaterEqual(proxy.count('<collision'), 3)         # dua tungkai + badan
        self.assertIn('<static>true</static>', proxy)

    def _jalankan(self, pj, detik, robot_fn=None, dt=0.02):
        hasil = []
        for k in range(int(detik / dt)):
            r = robot_fn(k * dt, pj) if robot_fn else None
            hasil.append(pj.langkah(dt, r))
        return np.array(hasil)

    def test_pejalan_tanpa_robot_mengikuti_lintasan_persis(self):
        pts, T = rute(ORANG[0])
        pj = Pejalan(pts, T, RUANG)
        h = self._jalankan(pj, 10.0)
        for k in (50, 200, 400):
            x, y, _ = pose_at(pts, T, k * 0.02)
            self.assertAlmostEqual(h[k, 0], x, places=2)
            self.assertAlmostEqual(h[k, 1], y, places=2)

    def _robot_di_depan(self, o, jarak, mulai=6.0):
        pts, T = rute(o)
        t_jalan = next(t for t, *_ in pts if t > mulai)                # saat sedang berjalan
        x, y, yaw = pose_at(pts, T, t_jalan + 1.5)
        return pts, T, t_jalan, (x + jarak * math.cos(yaw), y + jarak * math.sin(yaw))

    def test_pejalan_menyingkir_dan_melewati_robot_tanpa_menabrak(self):
        pts, T, t_jalan, robot = self._robot_di_depan(ORANG[0], 0.8)
        pj = Pejalan(pts, T, RUANG)
        pj.tau = t_jalan
        h = self._jalankan(pj, 14.0, lambda t, p: robot)
        jarak = np.hypot(h[:, 0] - robot[0], h[:, 1] - robot[1])
        self.assertGreater(jarak.min(), 0.45, 'orang tidak boleh menyentuh robot (badan 0,19 + setengah lebar robot 0,225)')
        self.assertGreater(pj.tau - t_jalan, 6.0, 'orang tetap maju melewati robot yang diam (tidak menunggu selamanya)')

    def test_pejalan_menunggu_bila_tak_ada_ruang_menyingkir(self):
        pts, T, t_jalan, robot = self._robot_di_depan(ORANG[0], 0.8)
        pj = Pejalan(pts, T, Sempit())
        pj.tau = t_jalan
        h = self._jalankan(pj, 12.0, lambda t, p: robot)
        self.assertGreater(float(np.hypot(h[:, 0] - robot[0], h[:, 1] - robot[1]).min()), 0.55)
        self.assertLess(h[int(7.0 / 0.02), 3], 0.15, 'melambat sampai berhenti di depan robot')
        h = self._jalankan(pj, 30.0, lambda t, p: robot)
        self.assertGreater(pj.tau - t_jalan, 6.0, 'setelah menunggu lama, melangkah pelan melewati robot yang diam')

    def test_pejalan_pulih_setelah_robot_pergi(self):
        pts, T = rute(ORANG[1])
        t_jalan = next(t for t, *_ in pts if t > 8.0)
        x, y, yaw = pose_at(pts, T, t_jalan + 1.0)
        robot = (x + 0.9 * math.cos(yaw), y + 0.9 * math.sin(yaw))
        pj = Pejalan(pts, T, Sempit())
        pj.tau = t_jalan
        h = self._jalankan(pj, 8.0, lambda t, p: robot if t < 4.0 else None)
        self.assertLess(h[int(3.5 / 0.02), 3], 0.3)
        self.assertGreater(h[-1, 3], 0.9, 'setelah robot pergi, kecepatan pulih')
        # dengan ruang lapang: menyingkir ke samping, lalu kembali ke lintasan setelah robot pergi
        pj = Pejalan(pts, T, RUANG)
        pj.tau = t_jalan
        self._jalankan(pj, 8.0, lambda t, p: robot if t < 4.0 else None)
        self.assertLess(abs(pj.off), 0.05, 'pergeseran ke samping kembali ke lintasan')

    def test_orang_membeku_bila_robot_bergerak_mendekat(self):
        pts, T, t_jalan, robot = self._robot_di_depan(ORANG[0], 0.8)
        pj = Pejalan(pts, T, RUANG)
        pj.tau = t_jalan
        x, y, yaw = pose_at(pts, T, t_jalan)
        # robot melaju ke arah orang dari depan, 1,2 m, 0,4 m/s
        h = self._jalankan(pj, 1.0, lambda t, p: (x + 1.2 * math.cos(yaw), y + 1.2 * math.sin(yaw), -0.4 * math.cos(yaw), -0.4 * math.sin(yaw)))
        self.assertLess(h[-1, 3], 0.2, 'orang berhenti saat robot yang bergerak mendekat dalam jarak 0,65 m (setelah antisipasi)')

    def test_robot_di_belakang_diabaikan(self):
        pts, T = rute(ORANG[0])
        t_jalan = next(t for t, *_ in pts if t > 6.0)
        x, y, yaw = pose_at(pts, T, t_jalan)
        robot = (x - 1.3 * math.cos(yaw), y - 1.3 * math.sin(yaw))
        pj = Pejalan(pts, T, RUANG)
        pj.tau = t_jalan
        h = self._jalankan(pj, 3.0, lambda t, p: robot)
        self.assertGreater(h[:, 3].min(), 0.95)

    def test_pose_at_berulang(self):
        pts, T = rute(ORANG[0])
        x0, y0, _ = pose_at(pts, T, 3.3)
        x1, y1, _ = pose_at(pts, T, 3.3 + T)
        self.assertAlmostEqual(x0, x1, places=6)
        self.assertTrue(math.isfinite(y0) and math.isfinite(y1))


if __name__ == '__main__':
    unittest.main()
