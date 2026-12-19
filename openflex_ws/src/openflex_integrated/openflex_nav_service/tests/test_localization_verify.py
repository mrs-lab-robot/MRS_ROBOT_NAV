import math
import unittest

from openflex_nav_service.localization_verify import OccupancyMap, transform_scan_points


class TestLocalizationVerify(unittest.TestCase):
    def make_map(self):
        width = height = 60
        data = [0] * (width * height)
        for x in range(width):
            data[x] = 100
            data[(height - 1) * width + x] = 100
        for y in range(height):
            data[y * width] = 100
            data[y * width + width - 1] = 100
        return OccupancyMap(width, height, 0.05, 0.0, 0.0, data)

    def test_aligned_scan_scores_high(self):
        grid = self.make_map()
        points = [(x * 0.05 + 0.025, 0.025) for x in range(5, 50)]
        points += [(0.025, y * 0.05 + 0.025) for y in range(5, 50)]
        result = grid.match(points, near_distance=0.25, min_known_points=10)
        self.assertTrue(result.valid)
        self.assertGreaterEqual(result.score, 0.95)

    def test_misaligned_scan_scores_low(self):
        grid = self.make_map()
        points = [(1.0 + 0.1 * i, 1.5) for i in range(30)]
        result = grid.match(points, near_distance=0.15, min_known_points=10)
        self.assertTrue(result.valid)
        self.assertLess(result.score, 0.1)

    def test_unknown_cells_are_ignored(self):
        width = height = 20
        data = [-1] * (width * height)
        data[0] = 100
        grid = OccupancyMap(width, height, 0.05, 0.0, 0.0, data)
        result = grid.match([(0.5, 0.5), (0.6, 0.5)], min_known_points=1)
        self.assertFalse(result.valid)

    def test_ray_visibility_rejects_occluded_endpoints(self):
        width = height = 60
        data = [0] * (width * height)
        # Outer walls plus a near wall and a far wall behind it.
        for x in range(width):
            data[x] = 100
            data[(height - 1) * width + x] = 100
        for y in range(height):
            data[y * width] = 100
            data[y * width + width - 1] = 100
        for y in range(5, height - 5):
            data[y * width + 30] = 100   # near wall at x=1.5 m
            data[y * width + 50] = 100   # far wall at x=2.5 m
        grid = OccupancyMap(width, height, 0.05, 0.0, 0.0, data)
        far_points = [(2.525, y * 0.05 + 0.025) for y in range(10, 50)]
        base = grid.match(far_points, near_distance=0.15, min_known_points=10)
        self.assertGreater(base.score, 0.9)
        occluded = grid.match(
            far_points, near_distance=0.15, min_known_points=10,
            ray_origin=(0.5, 1.5), min_clearance=0.1)
        self.assertLess(occluded.score, base.score * 0.5)
        self.assertGreater(occluded.blocked_fraction, 0.8)

    def test_clearance_rejects_pose_next_to_obstacle(self):
        width = height = 40
        data = [0] * (width * height)
        for x in range(width):
            data[x] = 100
        for y in range(height):
            data[y * width] = 100
        grid = OccupancyMap(width, height, 0.05, 0.0, 0.0, data)
        points = [(1.0 + 0.05 * i, 1.0) for i in range(20)]
        result = grid.match(
            points, near_distance=0.3, min_known_points=5,
            ray_origin=(0.06, 1.0), min_clearance=0.20)
        self.assertEqual(result.score, 0.0)

    def test_transform_scan_points(self):
        points = transform_scan_points(
            [1.0, float("nan"), 2.0], 0.0, math.pi / 4, 0.1, 1.5,
            1.0, 2.0, math.pi / 2)
        self.assertEqual(len(points), 1)
        self.assertAlmostEqual(points[0][0], 1.0, places=6)
        self.assertAlmostEqual(points[0][1], 3.0, places=6)


if __name__ == "__main__":
    unittest.main()
