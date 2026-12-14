#!/usr/bin/env python3
"""检查 places.yaml 中的地点是否离障碍物太近。

用法：
    python3 tools/check_places.py
    python3 tools/check_places.py --places maps/map_cli_02/places.yaml \
        --map maps/map_cli_02/export/map_cli_02.yaml
    python3 tools/check_places.py --target-clearance 0.70 --suggest

地图坐标转换遵循 ROS map_server 约定：origin 是地图左下角，
像素行号从图像顶部开始。障碍包括占据像素和未知像素。
"""

from __future__ import annotations

import argparse
import math
from collections import deque
from pathlib import Path

import yaml


def read_pgm(path: Path) -> tuple[int, int, bytearray]:
    data = path.read_bytes()
    index = 0
    tokens: list[bytes] = []
    while len(tokens) < 4:
        while index < len(data) and data[index:index + 1].isspace():
            index += 1
        if index >= len(data):
            raise ValueError(f"PGM 头部不完整：{path}")
        if data[index:index + 1] == b"#":
            while index < len(data) and data[index:index + 1] != b"\n":
                index += 1
            continue
        start = index
        while index < len(data) and not data[index:index + 1].isspace():
            index += 1
        tokens.append(data[start:index])
    if tokens[0] not in (b"P5", b"P2"):
        raise ValueError(f"只支持 P5/P2 PGM：{path}")
    width = int(tokens[1])
    height = int(tokens[2])
    maxval = int(tokens[3])
    if maxval > 255:
        raise ValueError("只支持 8 位 PGM")
    if tokens[0] == b"P2":
        values = [int(value) for value in data[index:].split()]
        pixels = bytearray(values[:width * height])
    else:
        index += 1
        pixels = bytearray(data[index:index + width * height])
    if len(pixels) < width * height:
        raise ValueError(f"PGM 像素数据不足：{path}")
    return width, height, pixels


def build_clearance(width: int, height: int, pixels: bytearray,
                    resolution: float, occupied_thresh: float,
                    free_thresh: float, negate: bool) -> list[float]:
    """返回每个像素到最近障碍/未知像素的距离（米）。"""
    blocked = bytearray(width * height)
    for row in range(height):
        offset = row * width
        for col in range(width):
            value = pixels[offset + col]
            probability = (value / 255.0) if negate else (1.0 - value / 255.0)
            if probability > occupied_thresh or probability >= free_thresh:
                blocked[offset + col] = 1
    # 多源 BFS：障碍像素距离 0，其余像素取 8 邻域最短步数。
    distance = [math.inf] * (width * height)
    queue: deque[int] = deque()
    for index, is_blocked in enumerate(blocked):
        if is_blocked:
            distance[index] = 0.0
            queue.append(index)
    neighbours = (
        (-1, -1, math.sqrt(2)), (-1, 0, 1.0), (-1, 1, math.sqrt(2)),
        (0, -1, 1.0), (0, 1, 1.0),
        (1, -1, math.sqrt(2)), (1, 0, 1.0), (1, 1, math.sqrt(2)),
    )
    while queue:
        index = queue.popleft()
        row, col = divmod(index, width)
        base = distance[index]
        for d_row, d_col, step in neighbours:
            n_row, n_col = row + d_row, col + d_col
            if not (0 <= n_row < height and 0 <= n_col < width):
                continue
            n_index = n_row * width + n_col
            candidate = base + step
            if candidate + 1e-9 < distance[n_index]:
                distance[n_index] = candidate
                queue.append(n_index)
    return [value * resolution for value in distance]


def load_map(path: Path):
    meta = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    image_name = meta.get("image")
    if not image_name:
        raise ValueError(f"地图 YAML 缺少 image：{path}")
    image_path = Path(image_name)
    if not image_path.is_absolute():
        image_path = path.parent / image_path
    width, height, pixels = read_pgm(image_path)
    resolution = float(meta.get("resolution", 0.05))
    origin = meta.get("origin") or [0.0, 0.0, 0.0]
    clearance = build_clearance(
        width, height, pixels, resolution,
        float(meta.get("occupied_thresh", 0.65)),
        float(meta.get("free_thresh", 0.196)),
        bool(meta.get("negate", 0)),
    )
    return width, height, resolution, origin, clearance


def world_to_pixel(x: float, y: float, resolution: float,
                   origin: list[float], height: int) -> tuple[int, int]:
    col = int((x - float(origin[0])) / resolution)
    row = int(height - (y - float(origin[1])) / resolution)
    return row, col


def find_suggestion(width: int, height: int, resolution: float,
                    origin: list[float], clearance: list[float],
                    x: float, y: float, target: float,
                    max_radius: float = 1.5) -> tuple[float, float, float] | None:
    row, col = world_to_pixel(x, y, resolution, origin, height)
    best = None
    radius_px = int(max_radius / resolution)
    for d_row in range(-radius_px, radius_px + 1):
        for d_col in range(-radius_px, radius_px + 1):
            n_row, n_col = row + d_row, col + d_col
            if not (0 <= n_row < height and 0 <= n_col < width):
                continue
            value = clearance[n_row * width + n_col]
            if value < target:
                continue
            dist = math.hypot(d_row, d_col)
            if best is None or dist < best[0]:
                best = (dist, n_row, n_col)
    if best is None:
        return None
    _, n_row, n_col = best
    new_x = float(origin[0]) + (n_col + 0.5) * resolution
    new_y = float(origin[1]) + (height - n_row - 0.5) * resolution
    return new_x, new_y, clearance[n_row * width + n_col]


def main() -> int:
    root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description="检查导航地点与障碍物的距离")
    parser.add_argument("--places", default=str(root / "maps/map_cli_02/places.yaml"))
    parser.add_argument("--map", default=str(root / "maps/map_cli_02/export/map_cli_02.yaml"))
    parser.add_argument("--target-clearance", type=float, default=0.70,
                        help="建议的最小离障距离（米），默认 0.70")
    parser.add_argument("--suggest", action="store_true",
                        help="为过近的地点输出最近的较安全坐标")
    args = parser.parse_args()

    places_path = Path(args.places).expanduser()
    map_path = Path(args.map).expanduser()
    width, height, resolution, origin, clearance = load_map(map_path)
    data = yaml.safe_load(places_path.read_text(encoding="utf-8")) or {}
    places = data.get("places") or {}
    if not isinstance(places, dict) or not places:
        print(f"地点表为空或格式错误：{places_path}")
        return 1

    print(f"地图：{map_path}")
    print(f"地点：{places_path}")
    print(f"分辨率：{resolution:.3f} m/px，原点：{origin}")
    print()
    too_close = 0
    for key, item in places.items():
        if not isinstance(item, dict):
            continue
        try:
            x = float(item["x"])
            y = float(item["y"])
        except (KeyError, TypeError, ValueError):
            print(f"{key}: 坐标无效，跳过")
            continue
        row, col = world_to_pixel(x, y, resolution, origin, height)
        if not (0 <= row < height and 0 <= col < width):
            print(f"{key}: ({x:.3f}, {y:.3f}) 超出地图范围")
            continue
        value = clearance[row * width + col]
        state = "安全" if value >= args.target_clearance else "过近"
        print(f"{key}: ({x:.3f}, {y:.3f}) 离障 {value:.2f} m  {state}")
        if value < args.target_clearance:
            too_close += 1
            if args.suggest:
                suggestion = find_suggestion(
                    width, height, resolution, origin, clearance, x, y,
                    args.target_clearance)
                if suggestion:
                    new_x, new_y, new_clearance = suggestion
                    print(f"    建议改为 ({new_x:.3f}, {new_y:.3f})，"
                          f"离障 {new_clearance:.2f} m")
                else:
                    print("    附近 1.5 m 内没有达到目标距离的自由点")
    print()
    if too_close:
        print(f"有 {too_close} 个地点低于 {args.target_clearance:.2f} m，"
              "Nav2 可能提示 Goal is occupied 并改去最近自由点。")
        return 2
    print("所有地点离障距离满足要求。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
