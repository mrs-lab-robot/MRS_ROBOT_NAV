"""Deterministic 2-D scan-to-map global search helpers.

The matcher combines a precomputed occupancy distance field with a coarse
pose lattice and a local refinement.  It only returns ranked pose hypotheses;
the caller decides whether the evidence is strong enough to publish a prior to
RTAB-Map.  Keeping this module free of ROS makes the search unit-testable.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path

import cv2
import numpy as np
import yaml


@dataclass(frozen=True)
class PoseCandidate:
    score: float
    x: float
    y: float
    yaw: float
    margin: float = 0.0

    def as_dict(self) -> dict:
        return {
            "score": round(float(self.score), 4),
            "x": round(float(self.x), 3),
            "y": round(float(self.y), 3),
            "yaw": round(float(self.yaw), 4),
            "margin": round(float(self.margin), 4),
        }


class GlobalScanMatcher:
    """Search arbitrary free map poses for the best 2-D scan alignment."""

    def __init__(
        self,
        map_yaml: str,
        *,
        coarse_step: float = 0.25,
        yaw_step_deg: float = 10.0,
        max_scan_points: int = 180,
        score_sigma: float = 0.20,
        match_tolerance: float = 0.25,
        top_k: int = 5,
    ) -> None:
        self.map_yaml = str(map_yaml)
        self.coarse_step = max(0.10, float(coarse_step))
        self.yaw_step_deg = max(2.0, float(yaw_step_deg))
        self.max_scan_points = max(30, int(max_scan_points))
        self.score_sigma = max(0.05, float(score_sigma))
        self.match_tolerance = max(0.05, float(match_tolerance))
        self.top_k = max(1, int(top_k))

        with open(self.map_yaml, "r", encoding="utf-8") as stream:
            config = yaml.safe_load(stream)
        image_path = Path(str(config["image"]))
        if not image_path.is_absolute():
            image_path = Path(self.map_yaml).resolve().parent / image_path
        image = cv2.imread(str(image_path), cv2.IMREAD_GRAYSCALE)
        if image is None:
            raise RuntimeError(f"cannot load occupancy image: {image_path}")
        self.resolution = float(config["resolution"])
        origin = config.get("origin", [0.0, 0.0, 0.0])
        self.origin_x = float(origin[0])
        self.origin_y = float(origin[1])
        self.height, self.width = image.shape

        # ROS map_saver convention: 0 = occupied, 254 = free, 205 = unknown.
        self.occupied = image <= 10
        self.free = image >= 250
        self.known = self.occupied | self.free
        if not bool(self.occupied.any()) or not bool(self.free.any()):
            raise RuntimeError(f"map has no usable occupied/free cells: {image_path}")
        distance_pixels = cv2.distanceTransform(
            np.where(self.occupied, 0, 255).astype(np.uint8),
            cv2.DIST_L2,
            5,
        )
        self.distance_m = distance_pixels * self.resolution
        # Keep the robot centre away from mapped obstacles so coarse poses do
        # not start inside a wall or behind a door frame.
        clearance = cv2.erode(
            self.free.astype(np.uint8), np.ones((5, 5), np.uint8)) > 0
        cell_step = max(1, int(round(self.coarse_step / self.resolution)))
        rows, cols = np.where(clearance)
        selected = (rows % cell_step == 0) & (cols % cell_step == 0)
        rows, cols = rows[selected], cols[selected]
        if rows.size == 0:
            rows, cols = np.where(self.free)
        self.candidate_x = self.origin_x + (cols + 0.5) * self.resolution
        self.candidate_y = (
            self.origin_y
            + (self.height - 1 - rows + 0.5) * self.resolution
        )

    # ── scan preprocessing ──────────────────────────────────
    def scan_points(self, ranges, angle_min: float, angle_increment: float,
                    range_min: float, range_max: float,
                    max_points: int | None = None) -> np.ndarray:
        values = np.asarray(ranges, dtype=np.float64)
        if values.size == 0:
            return np.zeros((0, 2), dtype=np.float64)
        valid = (
            np.isfinite(values)
            & (values >= max(0.20, float(range_min)))
            & (values <= min(10.0, float(range_max)))
        )
        indices = np.flatnonzero(valid)
        if indices.size == 0:
            return np.zeros((0, 2), dtype=np.float64)
        limit = self.max_scan_points if max_points is None else max(20, int(max_points))
        stride = max(1, int(math.ceil(indices.size / float(limit))))
        indices = indices[::stride]
        angles = angle_min + indices * angle_increment
        distances = values[indices]
        return np.stack(
            [distances * np.cos(angles), distances * np.sin(angles)], axis=1)

    def combine_scan_frames(self, frames: list[dict]) -> np.ndarray:
        """Combine recent stationary scan frames into one bounded point set."""
        if not frames:
            return np.zeros((0, 2), dtype=np.float64)
        per_frame = max(20, int(self.max_scan_points // max(1, len(frames))))
        chunks = []
        for frame in frames:
            points = self.scan_points(
                frame["ranges"], frame["angle_min"], frame["angle_increment"],
                frame["range_min"], frame["range_max"], per_frame)
            if len(points):
                chunks.append(points)
        if not chunks:
            return np.zeros((0, 2), dtype=np.float64)
        combined = np.concatenate(chunks, axis=0)
        if len(combined) > self.max_scan_points * 2:
            stride = max(1, int(math.ceil(len(combined) / (self.max_scan_points * 2))))
            combined = combined[::stride]
        return combined

    # ── scoring / search ────────────────────────────────────
    def batch_score(self, points: np.ndarray, xs: np.ndarray, ys: np.ndarray,
                    yaw: float) -> np.ndarray:
        if len(points) == 0 or len(xs) == 0:
            return np.zeros((0,), dtype=np.float64)
        c, s = math.cos(yaw), math.sin(yaw)
        local_x = c * points[:, 0] - s * points[:, 1]
        local_y = s * points[:, 0] + c * points[:, 1]
        world_x = xs[:, None] + local_x[None, :]
        world_y = ys[:, None] + local_y[None, :]
        cols = np.floor((world_x - self.origin_x) / self.resolution).astype(np.int32)
        rows = (
            self.height - 1
            - np.floor((world_y - self.origin_y) / self.resolution).astype(np.int32)
        )
        inside = (
            (rows >= 0) & (rows < self.height)
            & (cols >= 0) & (cols < self.width)
        )
        rr = np.clip(rows, 0, self.height - 1)
        cc = np.clip(cols, 0, self.width - 1)
        distances = self.distance_m[rr, cc]
        known = self.known[rr, cc]
        usable = inside & known
        likelihood = np.where(
            usable,
            np.exp(-np.square(distances / self.score_sigma)),
            0.0,
        )
        hard_match = np.where(
            usable & (distances <= self.match_tolerance), 1.0, 0.0)
        # Equal weight on soft proximity and hard inlier ratio: neither a few
        # far points nor a loosely aligned wall can dominate the score.
        return 0.5 * likelihood.mean(axis=1) + 0.5 * hard_match.mean(axis=1)

    @staticmethod
    def _distinct(candidate: PoseCandidate, selected: list[PoseCandidate],
                  position_gap: float = 0.6, yaw_gap_deg: float = 25.0) -> bool:
        yaw_gap = math.radians(yaw_gap_deg)
        for other in selected:
            if math.hypot(candidate.x - other.x, candidate.y - other.y) <= position_gap:
                delta = math.atan2(
                    math.sin(candidate.yaw - other.yaw),
                    math.cos(candidate.yaw - other.yaw),
                )
                if abs(delta) <= yaw_gap:
                    return False
        return True

    def search(self, points: np.ndarray) -> tuple[list[PoseCandidate], float]:
        if len(points) < 15:
            return [], 0.0
        yaw_step = math.radians(self.yaw_step_deg)
        coarse: list[PoseCandidate] = []
        for yaw in np.arange(-math.pi, math.pi, yaw_step):
            scores = self.batch_score(points, self.candidate_x, self.candidate_y, yaw)
            if not len(scores):
                continue
            keep = min(15, len(scores))
            best_indices = np.argpartition(scores, -keep)[-keep:]
            for index in best_indices:
                coarse.append(PoseCandidate(
                    score=float(scores[index]),
                    x=float(self.candidate_x[index]),
                    y=float(self.candidate_y[index]),
                    yaw=float(yaw),
                ))
        if not coarse:
            return [], 0.0
        coarse.sort(key=lambda item: item.score, reverse=True)
        seeds: list[PoseCandidate] = []
        for candidate in coarse:
            if self._distinct(candidate, seeds):
                seeds.append(candidate)
            if len(seeds) >= self.top_k:
                break

        refined: list[PoseCandidate] = []
        for seed in seeds:
            x0, y0, yaw0 = seed.x, seed.y, seed.yaw
            best_score = seed.score
            for radius in (0.25, 0.08):
                step = radius / 2.0
                xs = np.arange(x0 - radius, x0 + radius + 1e-9, step)
                ys = np.arange(y0 - radius, y0 + radius + 1e-9, step)
                grid_x, grid_y = np.meshgrid(xs, ys)
                grid_x, grid_y = grid_x.ravel(), grid_y.ravel()
                local_best = (best_score, x0, y0, yaw0)
                for delta_yaw in np.arange(
                        -math.radians(6.0), math.radians(6.0) + 1e-9,
                        math.radians(1.5)):
                    yaw = yaw0 + delta_yaw
                    scores = self.batch_score(points, grid_x, grid_y, yaw)
                    index = int(np.argmax(scores))
                    if float(scores[index]) > local_best[0]:
                        local_best = (
                            float(scores[index]),
                            float(grid_x[index]),
                            float(grid_y[index]),
                            float(yaw),
                        )
                best_score, x0, y0, yaw0 = local_best
            refined.append(PoseCandidate(
                score=best_score, x=x0, y=y0, yaw=yaw0))
        refined.sort(key=lambda item: item.score, reverse=True)
        best = refined[0]
        second = next(
            (item for item in refined[1:] if self._distinct(item, [best])),
            None,
        )
        margin = best.score - second.score if second is not None else best.score
        if margin != best.margin:
            refined[0] = PoseCandidate(
                score=best.score, x=best.x, y=best.y, yaw=best.yaw, margin=margin)
        return refined, margin
