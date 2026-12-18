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

    def test_transform_scan_points(self):
        points = transform_scan_points(
            [1.0, float("nan"), 2.0], 0.0, math.pi / 4, 0.1, 1.5,
            1.0, 2.0, math.pi / 2)
        self.assertEqual(len(points), 1)
        self.assertAlmostEqual(points[0][0], 1.0, places=6)
        self.assertAlmostEqual(points[0][1], 3.0, places=6)


if __name__ == "__main__":
    unittest.main()
