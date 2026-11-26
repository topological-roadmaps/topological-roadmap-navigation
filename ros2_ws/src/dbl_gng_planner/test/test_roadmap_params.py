"""Uji unit parameter roadmap otomatis + cache (tanpa ROS): python3 -m unittest discover -s test (dari folder dbl_gng_planner)."""
import os
import sys
import tempfile
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from dbl_gng_planner.graph_planner import Grid  # noqa: E402
from dbl_gng_planner.roadmap_params import MAKS_NODE, MIN_NODE, muat_atau_bangun, tentukan  # noqa: E402


def ruangan(w_m, h_m, res=0.05):
    h, w = int(h_m / res), int(w_m / res)
    d = np.zeros((h, w), dtype=np.int8)
    d[:2, :], d[-2:, :], d[:, :2], d[:, -2:] = 100, 100, 100, 100
    return Grid(d, res, (0.0, 0.0))


class TestRoadmapParams(unittest.TestCase):
    def test_node_otomatis_mengikuti_luas_dan_dibatasi(self):
        kecil, besar = tentukan(ruangan(3, 3)), tentukan(ruangan(30, 30))
        self.assertEqual(kecil[0], MIN_NODE)
        self.assertEqual(besar[0], MAKS_NODE)
        sedang = tentukan(ruangan(10, 10))
        self.assertTrue(MIN_NODE < sedang[0] < MAKS_NODE)
        self.assertTrue(0.08 <= sedang[1] <= 0.2)

    def test_nilai_eksplisit_dihormati(self):
        self.assertEqual(tentukan(ruangan(10, 10), max_nodes=700, sample_step=0.15), (700, 0.15))

    def test_cache_dibuat_lalu_dipakai_ulang(self):
        g = ruangan(8, 6)
        with tempfile.TemporaryDirectory() as d:
            rm1, h1, dari1 = muat_atau_bangun(g, d, max_nodes=150, epochs=15, log=lambda *_: None)
            rm2, h2, dari2 = muat_atau_bangun(g, d, max_nodes=150, epochs=15, log=lambda *_: None)
            self.assertFalse(dari1)
            self.assertTrue(dari2)
            self.assertEqual(h1, h2)
            self.assertTrue(np.allclose(rm1.nodes, rm2.nodes))
            self.assertFalse([f for f in os.listdir(d) if f.endswith('.tmp.npz')])


if __name__ == '__main__':
    unittest.main()
