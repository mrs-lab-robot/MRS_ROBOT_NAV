"""Laser scan to occupancy-map consistency check.

The initial pose supplied by the operator is only a prior.  Before navigation
is declared ready, this module measures how much of the current 2D laser scan
lands on mapped obstacles.  A well aligned scan should mostly hit occupied
cells or stay within ``near_distance`` of them; a misaligned pose puts wall
returns into free space and produces a low score.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass


@dataclass(frozen=True)
class ScanMatchResult:
    score: float
    known_points: int
    matched_points: int
    mismatch_points: int
    unknown_points: int
    out_of_bounds_points: int
    total_points: int
    valid: bool
    detail: str = ""


class OccupancyMap:
    """Preprocessed occupancy grid with distance-to-obstacle lookup."""

    def __init__(self, width: int, height: int, resolution: float,
                 origin_x: float, origin_y: float, data):
        self.width = int(width)
        self.height = int(height)
        self.resolution = float(resolution)
        self.origin_x = float(origin_x)
        self.origin_y = float(origin_y)
        self.size = self.width * self.height
        self.unknown = bytearray(self.size)
        self.occupied = bytearray(self.size)
        for index in range(min(self.size, len(data))):
            value = int(data[index])
            if value < 0:
                self.unknown[index] = 1
            elif value >= 50:
                self.occupied[index] = 1
        self.has_obstacles = any(self.occupied)
        self.distance = self._build_distance_field() if self.has_obstacles else []

    def _build_distance_field(self) -> list[float]:
        """Multi-source 8-neighbour BFS from occupied cells; values in metres."""
        distance = [math.inf] * self.size
        queue: deque[int] = deque()
        for index, is_occupied in enumerate(self.occupied):
            if is_occupied:
                distance[index] = 0.0
                queue.append(index)
        neighbours = (
            (-1, -1, math.sqrt(2.0)), (-1, 0, 1.0), (-1, 1, math.sqrt(2.0)),
            (0, -1, 1.0), (0, 1, 1.0),
            (1, -1, math.sqrt(2.0)), (1, 0, 1.0), (1, 1, math.sqrt(2.0)),
        )
        while queue:
            index = queue.popleft()
            row, col = divmod(index, self.width)
            base = distance[index]
            for d_row, d_col, step in neighbours:
                n_row = row + d_row
                n_col = col + d_col
                if not (0 <= n_row < self.height and 0 <= n_col < self.width):
                    continue
                n_index = n_row * self.width + n_col
                candidate = base + step
                if candidate + 1e-9 < distance[n_index]:
                    distance[n_index] = candidate
                    queue.append(n_index)
        resolution = self.resolution
        return [value * resolution for value in distance]

    def pixel_index(self, x: float, y: float) -> int | None:
        col = int(math.floor((x - self.origin_x) / self.resolution))
        row = int(math.floor((y - self.origin_y) / self.resolution))
        if not (0 <= col < self.width and 0 <= row < self.height):
            return None
        return row * self.width + col

    def match(self, points, near_distance: float = 0.25,
              min_known_points: int = 20) -> ScanMatchResult:
        total = 0
        known = 0
        matched = 0
        mismatch = 0
        unknown = 0
        outside = 0
        if not self.has_obstacles:
            return ScanMatchResult(0.0, 0, 0, 0, 0, 0, 0, False,
                                   "地图中没有障碍物")
        for x, y in points:
            index = self.pixel_index(x, y)
            if index is None:
                outside += 1
                continue
            total += 1
            if self.unknown[index]:
                unknown += 1
                continue
            known += 1
            if self.distance[index] <= near_distance:
                matched += 1
            else:
                mismatch += 1
        if known < min_known_points:
            return ScanMatchResult(
                0.0, known, matched, mismatch, unknown, outside, total, False,
                f"已知区域扫描点不足（{known} < {min_known_points}）")
        score = matched / float(known)
        return ScanMatchResult(
            score=score,
            known_points=known,
            matched_points=matched,
            mismatch_points=mismatch,
            unknown_points=unknown,
            out_of_bounds_points=outside,
            total_points=total,
            valid=True,
            detail=f"扫描匹配 {matched}/{known} = {score:.2f}",
        )


def transform_scan_points(ranges, angle_min: float, angle_increment: float,
                          range_min: float, range_max: float,
                          translation_x: float, translation_y: float,
                          yaw: float, max_points: int = 720) -> list[tuple[float, float]]:
    """Project laser scan ranges into the map frame."""
    count = len(ranges)
    if count <= 0:
        return []
    stride = max(1, int(math.ceil(count / float(max_points))))
    cos_yaw = math.cos(yaw)
    sin_yaw = math.sin(yaw)
    points: list[tuple[float, float]] = []
    for index in range(0, count, stride):
        value = ranges[index]
        try:
            distance = float(value)
        except (TypeError, ValueError):
            continue
        if not math.isfinite(distance) or distance < range_min or distance > range_max:
            continue
        angle = angle_min + index * angle_increment
        local_x = distance * math.cos(angle)
        local_y = distance * math.sin(angle)
        map_x = translation_x + cos_yaw * local_x - sin_yaw * local_y
        map_y = translation_y + sin_yaw * local_x + cos_yaw * local_y
        points.append((map_x, map_y))
    return points
