"""Uji unit tanpa ROS: python3 -m unittest discover -s test -v   (dari folder prm_graph_exp)"""
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from prm_graph_exp.baselines import inflate_costmap  # noqa: E402
from prm_graph_exp.graph_planner import Grid, GraphPlanner, clearance_map, resample, zona_orang, zona_q  # noqa: E402
from prm_graph_exp.prm_graph import bangun_live, build_roadmap  # noqa: E402


def two_room_grid():
    """20 x 10 m, dinding luar + sekat di x=10 dengan pintu selebar 1.2 m (y 4.4..5.6). Resolusi 0.05."""
    h, w, res = 200, 400, 0.05
    d = np.zeros((h, w), dtype=np.int8)
    d[:2, :], d[-2:, :], d[:, :2], d[:, -2:] = 100, 100, 100, 100
    d[:, 198:202] = 100
    d[88:112, 198:202] = 0                       # pintu
    return Grid(d, res, (0.0, 0.0))


class TestPRM(unittest.TestCase):
    def test_deterministik_dan_seed_berpengaruh(self):
        g = two_room_grid()
        a, b, c = build_roadmap(g, seed=1), build_roadmap(g, seed=1), build_roadmap(g, seed=2)
        self.assertTrue(np.allclose(a.nodes, b.nodes) and len(a.edges) == len(b.edges))
        self.assertFalse(len(a.nodes) == len(c.nodes) and np.allclose(a.nodes, c.nodes))

    def test_jumlah_node_mengikuti_kerapatan(self):
        g = two_room_grid()
        self.assertGreater(len(build_roadmap(g, node_density=10.0).nodes), 1.5 * len(build_roadmap(g, node_density=4.0).nodes))


class TestPlanner(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.grid = two_room_grid()
        cls.rm = build_roadmap(cls.grid)
        cls.cost, _ = inflate_costmap(cls.grid)

    def test_graf_satu_komponen_dan_menembus_pintu(self):
        self.assertEqual(self.rm.meta['komponen'], 1)
        self.assertTrue((self.rm.nodes[:, 0] > 10.5).any() and (self.rm.nodes[:, 0] < 9.5).any())

    def test_node_di_ruang_aman_dan_deterministik(self):
        c, r = self.grid.to_cells(self.rm.nodes)
        clr = clearance_map(self.grid.data != 0, self.grid.res, 1.2)
        self.assertGreaterEqual(float(clr[r, c].min()), 0.30)

    def test_jalur_antar_ruangan_lewat_pintu(self):
        r = GraphPlanner(self.rm).plan(self.cost, [3.0, 2.0], [17.0, 8.0])
        self.assertTrue(r.ok, r.reason)
        crossing = r.path[np.abs(r.path[:, 0] - 10.0) < 0.15]
        self.assertTrue(len(crossing) and ((crossing[:, 1] > 4.3) & (crossing[:, 1] < 5.7)).all(),
                        'jalur harus melewati lubang pintu')
        self.assertLess(self.cost.sample(r.path).max(), 99.0)

    def test_pintu_ditutup_rintangan_dinamis_gagal(self):
        blocked = self.cost.data.copy()
        blocked[85:115, 195:205] = 100
        r = GraphPlanner(self.rm).plan(Grid(blocked, 0.05, (0.0, 0.0)), [3.0, 2.0], [17.0, 8.0])
        self.assertFalse(r.ok)

    def test_orang_di_pintu_memutus_graf_lalu_pulih(self):
        pl = GraphPlanner(self.rm)
        pl.set_people([zona_orang(10.0, 5.0, 0.0, 0.0)])
        self.assertTrue(pl.edge_cut_people.any() and pl.node_cut.any())
        self.assertFalse(pl.plan(self.cost, [3.0, 2.0], [17.0, 8.0]).ok)
        pl.set_people([])
        self.assertTrue(pl.plan(self.cost, [3.0, 2.0], [17.0, 8.0]).ok)

    def test_graf_live_melingkari_rintangan_baru(self):
        d = self.cost.data.copy()
        d[60:100, 100:140] = 100                          # kotak 2 x 2 m di ruang kiri, di costmap hidup
        live = Grid(d, 0.05, (0.0, 0.0))
        rm2, info = bangun_live(live, block_cost=99.0)
        self.assertEqual(info['komponen'], 1)
        self.assertLess(live.sample(rm2.nodes).max(), 99.0, 'tidak ada node di atas rintangan baru')
        r = GraphPlanner(rm2).plan(live, [3.0, 2.0], [17.0, 8.0])
        self.assertTrue(r.ok, r.reason)

    def test_graf_live_zona_orang_dihindari(self):
        z = [zona_orang(10.0, 5.0, 0.0, 0.0)]
        rm2, _ = bangun_live(self.cost, z, block_cost=99.0)
        self.assertEqual(int((zona_q(rm2.nodes, z) < 1.0).sum()), 0)
        pl = GraphPlanner(rm2)
        pl.set_people(z)
        self.assertFalse(pl.plan(self.cost, [3.0, 2.0], [17.0, 8.0]).ok, 'pintu tertutup zona orang')

    def test_resample_jarak_seragam(self):
        p = resample(np.array([[0.0, 0.0], [1.0, 0.0], [1.0, 1.0]]), 0.1)
        self.assertAlmostEqual(float(np.hypot(*np.diff(p, axis=0).T).max()), 0.1, places=6)


if __name__ == '__main__':
    unittest.main()
