"""3-D map-cloud pose refinement for the 2-D global scan matcher.

The occupancy grid is convenient for a global scan search but can contain
clutter or ghost walls that make several 2-D poses score similarly.  The saved
3-D LiDAR cloud keeps vertical structure and is used here to rerank and locally
refine the few 2-D candidates before they become an ``/initialpose`` prior.
This module is ROS-free so it can also be exercised offline.
"""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np


def _load_ply_xyz(path: str):
    """Read x/y/z from a binary little-endian PLY point cloud."""
    try:
        from scipy.spatial import cKDTree  # noqa: F401
    except Exception as exc:  # noqa: BLE001
        raise RuntimeError('scipy is required for 3-D cloud refinement: %s' % exc)
    data = Path(path).read_bytes()
    marker = b'end_header\n'
    header_end = data.find(marker)
    if header_end < 0:
        marker = b'end_header\r\n'
        header_end = data.find(marker)
    if header_end < 0:
        raise RuntimeError('invalid PLY header: %s' % path)
    header = data[:header_end].decode('ascii', 'ignore')
    lines = header.splitlines()
    format_line = next(
        (line.strip() for line in lines if line.strip().startswith('format ')),
        '')
    if format_line != 'format binary_little_endian 1.0':
        raise RuntimeError(
            'unsupported PLY format in %s: %s' % (path, format_line or 'missing'))
    vertex_count = 0
    in_vertex = False
    properties: list[tuple[str, str]] = []
    for line in lines[1:]:
        parts = line.split()
        if not parts:
            continue
        if parts[0] == 'element':
            in_vertex = len(parts) >= 3 and parts[1] == 'vertex'
            if in_vertex:
                vertex_count = int(parts[2])
            continue
        if parts[0] == 'property' and in_vertex:
            if len(parts) < 3 or parts[1] == 'list':
                raise RuntimeError('list properties in PLY vertex are unsupported')
            properties.append((parts[1], parts[2]))
    if vertex_count <= 0:
        raise RuntimeError('PLY contains no vertices: %s' % path)
    sizes = {
        'char': 1, 'int8': 1, 'uchar': 1, 'uint8': 1,
        'short': 2, 'int16': 2, 'ushort': 2, 'uint16': 2,
        'int': 4, 'int32': 4, 'uint': 4, 'uint32': 4,
        'float': 4, 'float32': 4, 'double': 8, 'float64': 8,
    }
    offsets: dict[str, int] = {}
    stride = 0
    for kind, name in properties:
        offsets[name] = stride
        stride += sizes.get(kind, 4)
    if not all(name in offsets for name in ('x', 'y', 'z')):
        raise RuntimeError('PLY has no x/y/z vertex properties')
    start = header_end + len(marker)
    count = min(vertex_count, (len(data) - start) // max(1, stride))
    raw = np.frombuffer(
        data, dtype=np.uint8, count=count * stride, offset=start
    ).reshape(count, stride)
    xyz = np.empty((count, 3), dtype=np.float32)
    for column, name in enumerate(('x', 'y', 'z')):
        offset = offsets[name]
        xyz[:, column] = raw[:, offset:offset + 4].copy().view('<f4').reshape(-1)
    del data, raw
    return xyz


class CloudPoseRefiner:
    """Nearest-neighbour consistency score between live and saved 3-D clouds."""

    def __init__(
        self,
        map_cloud_path: str,
        *,
        tolerance: float = 0.25,
        max_cloud_points: int = 300,
        z_min: float = -1.0,
        z_max: float = 4.0,
    ) -> None:
        self.map_cloud_path = str(map_cloud_path)
        self.tolerance = max(0.05, float(tolerance))
        self.max_cloud_points = max(50, int(max_cloud_points))
        self.z_min = float(z_min)
        self.z_max = float(z_max)
        self.available = False
        self.tree = None
        self.map_points = None
        if not self.map_cloud_path or not Path(self.map_cloud_path).is_file():
            return
        try:
            from scipy.spatial import cKDTree
            points = _load_ply_xyz(self.map_cloud_path)
        except Exception as exc:  # noqa: BLE001
            print('[cloud_pose_refiner] unavailable: %s' % exc)
            return
        points = points[
            np.isfinite(points).all(axis=1)
            & (points[:, 2] > self.z_min)
            & (points[:, 2] < self.z_max)
        ]
        if len(points) < 100:
            return
        self.map_points = points.astype(np.float32, copy=False)
        self.tree = cKDTree(self.map_points)
        self.available = True

    def prepare_live_cloud(self, points: np.ndarray) -> np.ndarray:
        if points is None or len(points) == 0:
            return np.zeros((0, 3), dtype=np.float32)
        points = np.asarray(points, dtype=np.float32)
        points = points[
            np.isfinite(points).all(axis=1)
            & (points[:, 2] > -0.8)
            & (points[:, 2] < self.z_max)
        ]
        if len(points) > self.max_cloud_points:
            indices = np.linspace(
                0, len(points) - 1, self.max_cloud_points).astype(np.int64)
            points = points[indices]
        return points

    def score(self, cloud: np.ndarray, x: float, y: float, yaw: float):
        if not self.available or cloud is None or len(cloud) == 0:
            return 0.0, float('inf')
        c, s = math.cos(yaw), math.sin(yaw)
        query = np.empty_like(cloud)
        query[:, 0] = x + c * cloud[:, 0] - s * cloud[:, 1]
        query[:, 1] = y + s * cloud[:, 0] + c * cloud[:, 1]
        query[:, 2] = cloud[:, 2]
        distances, _ = self.tree.query(query, k=1, workers=1)
        inliers = float((distances <= self.tolerance).mean())
        median = float(np.median(distances)) if len(distances) else float('inf')
        return inliers, median

    def refine(self, cloud: np.ndarray, x: float, y: float, yaw: float):
        """Local coarse-to-fine maximization of the 3-D inlier fraction."""
        initial_score, initial_median = self.score(cloud, x, y, yaw)
        best = (initial_score, initial_median, float(x), float(y), float(yaw))
        if not self.available or cloud is None or len(cloud) == 0:
            return best
        stages = (
            (0.40, 0.20, 4.0, 8.0),
            (0.20, 0.10, 2.0, 8.0),
            (0.06, 0.03, 1.0, 8.0),
        )
        for radius, step, yaw_step, yaw_span in stages:
            bx, by, byaw = best[2], best[3], best[4]
            offsets = np.arange(-radius, radius + 1e-9, step)
            yaw_offsets = np.radians(np.arange(-yaw_span, yaw_span + 1e-9, yaw_step))
            for dx in offsets:
                for dy in offsets:
                    for dyaw in yaw_offsets:
                        px, py, pyaw = bx + float(dx), by + float(dy), byaw + float(dyaw)
                        score, median = self.score(cloud, px, py, pyaw)
                        if score > best[0] or (
                                abs(score - best[0]) < 1e-9 and median < best[1]):
                            best = (score, median, px, py, pyaw)
        return best
