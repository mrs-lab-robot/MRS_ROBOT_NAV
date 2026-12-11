#!/usr/bin/env python3
"""Click named navigation places on an exported occupancy map.

Usage:
  python3 tools/mark_places.py \
    --map-yaml ~/openflex_all/openflex_maps/map_cli_02/export/map_cli_02.yaml \
    --names 门口 茶水间 会议室 \
    --out ~/openflex_all/openflex_ws/src/openflex_integrated/openflex_nav_service/config/places.yaml

Left-click once per name.  Add --heading to click a second point that indicates
the direction the robot should face on arrival.  ESC aborts without saving.
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path

import cv2
import numpy as np
import yaml


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--map-yaml", required=True, help="Nav2 map YAML")
    parser.add_argument("--names", nargs="+", required=True, help="Place names in click order")
    parser.add_argument("--out", required=True, help="Output places.yaml")
    parser.add_argument("--frame", default="map", help="Map frame name")
    parser.add_argument("--scale", type=float, default=2.0, help="Display scale")
    parser.add_argument("--tolerance", type=float, default=0.30, help="Arrival tolerance (m)")
    parser.add_argument("--heading", action="store_true",
                        help="Click a second point to set arrival heading")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    map_yaml = Path(args.map_yaml).expanduser().resolve()
    output = Path(args.out).expanduser().resolve()
    metadata = yaml.safe_load(map_yaml.read_text(encoding="utf-8")) or {}
    image_path = (map_yaml.parent / str(metadata["image"])).resolve()
    resolution = float(metadata["resolution"])
    origin = metadata.get("origin", [0.0, 0.0, 0.0])
    origin_x, origin_y = float(origin[0]), float(origin[1])

    image = cv2.imread(str(image_path), cv2.IMREAD_UNCHANGED)
    if image is None:
        raise SystemExit(f"无法读取地图图像: {image_path}")
    if image.ndim == 3:
        image = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    image = np.asarray(image, dtype=np.uint8)
    height, width = image.shape[:2]

    scale = max(0.5, float(args.scale))
    view = cv2.resize(
        cv2.cvtColor(image, cv2.COLOR_GRAY2BGR), None,
        fx=scale, fy=scale, interpolation=cv2.INTER_NEAREST,
    )
    window = "OpenFlex map places (ESC = abort)"
    cv2.namedWindow(window, cv2.WINDOW_AUTOSIZE)

    state = {"index": 0, "pending": None, "points": []}
    names = list(args.names)

    def to_map(view_x: float, view_y: float) -> tuple[float, float]:
        col = view_x / scale
        row = view_y / scale
        x = origin_x + (col + 0.5) * resolution
        y = origin_y + (height - row - 0.5) * resolution
        return x, y

    def to_view(map_x: float, map_y: float) -> tuple[int, int]:
        col = (map_x - origin_x) / resolution - 0.5
        row = height - (map_y - origin_y) / resolution - 0.5
        return int(round(col * scale)), int(round(row * scale))

    def draw_marker(x: int, y: int, text: str) -> None:
        cv2.drawMarker(view, (x, y), (0, 0, 255), cv2.MARKER_CROSS, 18, 2)
        cv2.putText(view, text, (x + 8, y - 8), cv2.FONT_HERSHEY_SIMPLEX,
                    0.5, (0, 0, 255), 1, cv2.LINE_AA)

    def on_mouse(event, x, y, _flags, _param) -> None:
        if event != cv2.EVENT_LBUTTONDOWN:
            return
        if state["index"] >= len(names):
            return
        x = min(max(int(x), 0), view.shape[1] - 1)
        y = min(max(int(y), 0), view.shape[0] - 1)
        name = names[state["index"]]
        map_x, map_y = to_map(x, y)
        sample = int(image[min(height - 1, int(y / scale)), min(width - 1, int(x / scale))])
        if sample < 50:
            print(f"警告：{name} 点在障碍物上，请确认位置")
        elif sample < 240:
            print(f"提示：{name} 点在未知区域，导航前请确认可通行")

        if not args.heading:
            state["points"].append((name, map_x, map_y, 0.0))
            draw_marker(x, y, f"{name} ({map_x:.2f},{map_y:.2f}) yaw=0")
            print(f"{name}: x={map_x:.3f} y={map_y:.3f} yaw=0.000")
            state["index"] += 1
            return

        if state["pending"] is None:
            state["pending"] = (map_x, map_y)
            draw_marker(x, y, f"{name} 位置")
            print(f"{name}: 位置 ({map_x:.3f},{map_y:.3f})；再点一下朝向")
            return

        px, py = state["pending"]
        yaw = math.atan2(map_y - py, map_x - px)
        state["points"].append((name, px, py, yaw))
        start = to_view(px, py)
        cv2.arrowedLine(view, start, (x, y), (0, 128, 0), 2, tipLength=0.2)
        draw_marker(start[0], start[1], f"{name} ({px:.2f},{py:.2f}) yaw={yaw:.2f}")
        print(f"{name}: x={px:.3f} y={py:.3f} yaw={yaw:.3f}")
        state["pending"] = None
        state["index"] += 1

    cv2.setMouseCallback(window, on_mouse)
    print("请按顺序点击：", "、".join(names))
    if args.heading:
        print("每个地点先点位置，再点朝向；ESC 取消。")
    else:
        print("每个地点点一次；到达朝向默认为 0，可在 places.yaml 中修改。ESC 取消。")

    while True:
        cv2.imshow(window, view)
        key = cv2.waitKey(30) & 0xFF
        if key == 27:
            cv2.destroyAllWindows()
            print("已取消，未写入文件")
            return 1
        if cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:
            break
        if state["index"] >= len(names):
            break

    cv2.destroyAllWindows()
    if len(state["points"]) != len(names):
        print(f"未完成：期望 {len(names)} 个地点，实际 {len(state['points'])} 个")
        return 1

    places = {}
    for name, x, y, yaw in state["points"]:
        key = name.strip().replace(" ", "_")
        places[key] = {
            "name": name,
            "aliases": [],
            "x": round(x, 3),
            "y": round(y, 3),
            "yaw": round(yaw, 3),
            "tolerance": float(args.tolerance),
        }
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(
        yaml.safe_dump({"map_frame": args.frame, "places": places},
                       allow_unicode=True, sort_keys=False),
        encoding="utf-8",
    )
    print(f"已保存 {len(places)} 个地点：{output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
