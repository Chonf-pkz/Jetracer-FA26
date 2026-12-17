"""Tests for runtime/road_graph.py on drawn grids. Simulated maps only, no car."""
import math
import unittest

from runtime import road_graph

RES = 0.05
ROAD = 16  # road width in cells = 0.8 m
BLOCK_W, BLOCK_H = 20, 18


def make_city(columns=3, rows=2, blocks=True):
    """Streets 0.8 m wide around columns x rows blocks, an outer wall, origin at the grid corner.
    Returns (cells, width, height); occupied = 100, free = 0."""
    width = 1 + columns * (ROAD + BLOCK_W) + ROAD + 1 - 0
    height = 1 + rows * (ROAD + BLOCK_H) + ROAD + 1
    cells = [100] * (width * height)
    for r in range(1, height - 1):
        for c in range(1, width - 1):
            cells[r * width + c] = 0
    if blocks:
        for i in range(columns):
            for j in range(rows):
                c0 = 1 + ROAD + i * (ROAD + BLOCK_W)
                r0 = 1 + ROAD + j * (ROAD + BLOCK_H)
                for r in range(r0, r0 + BLOCK_H):
                    for c in range(c0, c0 + BLOCK_W):
                        cells[r * width + c] = 100
    return cells, width, height


def street_y(row_index):
    """World y of the centre of horizontal street number row_index (0 is the bottom one)."""
    return (1 + row_index * (ROAD + BLOCK_H) + ROAD / 2.0) * RES + RES / 2.0


def street_x(column_index):
    return (1 + column_index * (ROAD + BLOCK_W) + ROAD / 2.0) * RES + RES / 2.0


class BuildTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cells, cls.width, cls.height = make_city()
        cls.graph = road_graph.build_graph(cells, cls.width, cls.height, RES)

    def test_distance_transform_matches_brute_force(self):
        width, height = 12, 9
        free = bytearray(width * height)
        for r in range(2, 8):
            for c in range(1, 11):
                free[r * width + c] = 1
        free[4 * width + 5] = 0
        got = road_graph.distance_to_wall_cells(free, width, height)
        for r in range(height):
            for c in range(width):
                if not free[r * width + c]:
                    self.assertEqual(got[r * width + c], 0.0)
                    continue
                walls = [(rr, cc) for rr in range(-1, height + 1) for cc in range(-1, width + 1)
                         if not (0 <= rr < height and 0 <= cc < width) or not free[rr * width + cc]]
                expected = min(math.hypot(rr - r, cc - c) for rr, cc in walls)
                self.assertAlmostEqual(got[r * width + c], expected, places=6)

    def test_street_grid_has_the_right_shape(self):
        summary = self.graph.summary()
        # 4 x 3 street crossings; the 12 crossings are junctions or corners.
        self.assertGreaterEqual(summary["junctions"], 6)
        self.assertEqual(summary["dead_ends"], 0)
        self.assertAlmostEqual(summary["half_width_median_m"], ROAD * RES / 2.0, delta=0.06)

    def test_no_parallel_duplicate_edges(self):
        seen = {}
        for edge in self.graph.edges:
            key = frozenset((edge.a, edge.b))
            seen[key] = seen.get(key, 0) + 1
        self.assertEqual([k for k, n in seen.items() if n > 1 and len(k) == 2], [])

    def test_a_blocked_map_without_roads_gives_an_empty_graph(self):
        cells = [100] * (30 * 30)
        graph = road_graph.build_graph(cells, 30, 30, RES)
        self.assertEqual(graph.edges, [])

    def test_unknown_counts_as_wall(self):
        cells, width, height = make_city()
        unknown = [255 if v == 100 else v for v in cells]
        graph = road_graph.build_graph(bytearray(unknown), width, height, RES)
        self.assertEqual(graph.summary()["junctions"], self.graph.summary()["junctions"])


class PlanTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cells, width, height = make_city()
        cls.graph = road_graph.build_graph(cells, width, height, RES)
        cls.y0 = street_y(0)
        cls.x1 = street_x(1)

    def plan(self, pose, **kwargs):
        return self.graph.plan_ahead(pose, **kwargs)

    def test_straight_road_gives_a_centre_line(self):
        plan = self.plan((0.9, self.y0 + 0.1, 0.0), horizon_m=1.2)
        self.assertIsNotNone(plan)
        for x, y in plan["points"]:
            self.assertAlmostEqual(y, self.y0, delta=0.06)
        self.assertAlmostEqual(plan["offset_m"], 0.1, delta=0.06)
        self.assertAlmostEqual(plan["length_m"], 1.2, delta=0.05)
        self.assertEqual(plan["corners"], [])

    def test_t_junction_takes_the_instructed_branch(self):
        pose = (self.x1 - 1.2, self.y0, 0.0)  # bottom street heading east, T junction under column 1 gap
        left = self.plan(pose, turns=["left"], horizon_m=4.0)
        self.assertEqual(left["junctions"][0]["took"], "left")
        self.assertGreater(left["points"][-1][1], self.y0 + 1.0)
        straight = self.plan(pose, turns=["straight"], horizon_m=4.0)
        self.assertEqual(straight["junctions"][0]["took"], "straight")
        self.assertAlmostEqual(straight["points"][-1][1], self.y0, delta=0.06)

    def test_an_impossible_turn_falls_back_to_the_nearest_branch(self):
        pose = (self.x1 - 1.2, self.y0, 0.0)
        plan = self.plan(pose, turns=["right"], horizon_m=4.0)  # no street to the right at the bottom wall
        self.assertEqual(plan["junctions"][0]["wanted"], "right")
        self.assertEqual(plan["junctions"][0]["took"], "straight")

    def test_instructions_are_used_in_order_then_the_default(self):
        pose = (street_x(0), street_y(0) + 0.0, math.pi / 2)  # left street heading north
        plan = self.plan(pose, turns=["right", "left"], default_turn="straight", horizon_m=9.0)
        wanted = [j["wanted"] for j in plan["junctions"]]
        self.assertEqual(wanted[:2], ["right", "left"])
        if len(wanted) > 2:
            self.assertEqual(wanted[2], "straight")

    def test_corner_ahead_is_reported_with_its_angle(self):
        pose = (street_x(0), street_y(1), -math.pi / 2)  # left street heading south to the bottom-left corner
        plan = self.plan(pose, turns=["straight"], horizon_m=4.0)
        self.assertTrue(plan["corners"] or plan["junctions"])
        angles = [c["angle_deg"] for c in plan["corners"]]
        turned = [j["took"] for j in plan["junctions"]]
        self.assertTrue(any(a > 60 for a in angles) or "left" in turned, (angles, turned))

    def test_heading_picks_the_travel_direction(self):
        east = self.plan((1.5, self.y0, 0.0), horizon_m=1.0)
        west = self.plan((1.5, self.y0, math.pi), horizon_m=1.0)
        self.assertGreater(east["points"][-1][0], east["points"][0][0])
        self.assertLess(west["points"][-1][0], west["points"][0][0])

    def test_pose_off_the_graph_gives_none(self):
        self.assertIsNone(self.plan((50.0, 50.0, 0.0)))

    def test_plan_stops_at_the_end_of_a_partial_map(self):
        cells = [100] * (60 * 24)
        for r in range(4, 20):
            for c in range(2, 40):
                cells[r * 60 + c] = 0  # a dead-end corridor, unknown beyond it
        graph = road_graph.build_graph(cells, 60, 24, RES)
        plan = graph.plan_ahead((0.5, 0.6, 0.0), horizon_m=6.0)
        self.assertTrue(plan["dead_end"])
        self.assertLess(plan["length_m"], 6.0)


if __name__ == "__main__":
    unittest.main()
