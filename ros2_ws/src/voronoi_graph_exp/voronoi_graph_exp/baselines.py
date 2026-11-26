"""
Pembanding offline untuk roadmap Voronoi: costmap tiruan Nav2 + A* langsung di grid (8-tetangga).
Dipakai untuk memeriksa bahwa jalur roadmap tidak jauh lebih panjang dari jalur grid, dan untuk gambar.
Pembanding resmi (SmacPlanner2D / NavFn) dijalankan lewat Nav2 saat simulasi.
"""
import heapq
import math

import numpy as np

from .graph_planner import Grid, clearance_map


def inflate_costmap(static_grid, robot_radius=0.27, inflation_radius=0.70, cost_scaling=4.0):
    """Costmap bergaya Nav2 InflationLayer, dalam skala OccupancyGrid (0..100, sel tak diketahui = 0)."""
    blocked = static_grid.data == 100
    clr = clearance_map(blocked, static_grid.res, max_m=inflation_radius + 0.05)
    cost = np.zeros(clr.shape)
    cost[clr <= robot_radius] = 253.0                             # inscribed
    mid = (clr > robot_radius) & (clr <= inflation_radius)
    cost[mid] = 252.0 * np.exp(-cost_scaling * (clr[mid] - robot_radius))
    cost[blocked] = 254.0
    out = np.where(cost <= 0, 0.0, np.where(cost >= 254, 100.0, 1.0 + cost * 98.0 / 252.0))
    out = np.minimum(out, 99.0)
    out[blocked] = 100.0
    return Grid(out.astype(np.int8), static_grid.res, (static_grid.ox, static_grid.oy)), clr


def grid_astar(costgrid, start, goal, block_cost=99.0, cost_weight=3.0):
    """A* 8-tetangga pada costmap; biaya langkah = panjang * (1 + w * biaya/98). Mengembalikan (jalur Nx2, expanded)."""
    h, w = costgrid.data.shape
    cost = np.where(costgrid.data < 0, 0, costgrid.data).astype(np.float64)
    sc, sr = (int(v) for v in costgrid.to_cells(np.asarray(start)))
    gc, gr = (int(v) for v in costgrid.to_cells(np.asarray(goal)))
    moves = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
             (-1, -1, math.sqrt(2)), (-1, 1, math.sqrt(2)), (1, -1, math.sqrt(2)), (1, 1, math.sqrt(2))]
    g = {(sr, sc): 0.0}
    parent = {}
    heap = [(math.hypot(gr - sr, gc - sc), 0.0, sr, sc)]
    seen, expanded = set(), 0
    while heap:
        f, gv, r, c = heapq.heappop(heap)
        if (r, c) in seen:
            continue
        seen.add((r, c))
        expanded += 1
        if (r, c) == (gr, gc):
            cells = [(r, c)]
            while cells[-1] in parent:
                cells.append(parent[cells[-1]])
            cells.reverse()
            cr = np.array([p[0] for p in cells])
            cc = np.array([p[1] for p in cells])
            return costgrid.to_world(cc, cr), expanded
        for dr, dc, step in moves:
            nr, nc = r + dr, c + dc
            if not (0 <= nr < h and 0 <= nc < w) or cost[nr, nc] >= block_cost:
                continue
            ng = gv + step * (1.0 + cost_weight * cost[nr, nc] / 98.0)
            if ng < g.get((nr, nc), math.inf):
                g[(nr, nc)] = ng
                parent[(nr, nc)] = (r, c)
                heapq.heappush(heap, (ng + math.hypot(gr - nr, gc - nc), ng, nr, nc))
    return None, expanded
