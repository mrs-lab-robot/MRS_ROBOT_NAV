from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
import math
import yaml


@dataclass(frozen=True)
class Place:
    key: str
    name: str
    aliases: tuple[str, ...]
    x: float
    y: float
    yaw: float
    tolerance: float = 0.30
    description: str = ""
    guide_text: str = ""


class PlaceBook:
    """Load named navigation targets from a small YAML file."""

    def __init__(self, path: str | None, map_frame: str = "map"):
        self.path = Path(path).expanduser() if path else None
        self.map_frame = map_frame
        self.places: dict[str, Place] = {}
        self._aliases: dict[str, Place] = {}
        self.load_error = ""
        self._mtime: float | None = None
        self.reload()

    def reload(self) -> None:
        self.places.clear()
        self._aliases.clear()
        self.load_error = ""
        self._mtime = None
        if self.path is None:
            self.load_error = "未配置 places_file"
            return
        try:
            self._mtime = self.path.stat().st_mtime
            data = yaml.safe_load(self.path.read_text(encoding="utf-8")) or {}
        except OSError as exc:
            self.load_error = f"地点表不可读: {exc}"
            return
        except Exception as exc:  # noqa: BLE001
            self.load_error = f"地点表解析失败: {exc}"
            return
        if not isinstance(data, dict):
            self.load_error = "地点表顶层必须是对象"
            return
        frame = data.get("map_frame")
        if isinstance(frame, str) and frame.strip():
            self.map_frame = frame.strip()
        raw_places = data.get("places")
        if not isinstance(raw_places, dict):
            self.load_error = "地点表缺少 places 对象"
            return
        for key, item in raw_places.items():
            if not isinstance(item, dict):
                continue
            try:
                x = float(item["x"])
                y = float(item["y"])
                yaw = float(item.get("yaw", 0.0))
                tolerance = float(item.get("tolerance", 0.30))
            except (KeyError, TypeError, ValueError):
                continue
            if not all(math.isfinite(v) for v in (x, y, yaw, tolerance)):
                continue
            name = str(item.get("name") or key)
            description = str(item.get("description") or "").strip()
            guide_text = str(item.get("guide_text") or "").strip()
            raw_aliases = item.get("aliases") or []
            aliases = tuple(
                str(alias).strip() for alias in raw_aliases
                if str(alias).strip()
            )
            place = Place(str(key), name, aliases, x, y, yaw,
                          max(0.05, tolerance), description, guide_text)
            self.places[place.key] = place
            for alias in (place.key, place.name, *place.aliases):
                for variant in (alias, alias.replace(" ", "")):
                    if variant:
                        self._aliases.setdefault(variant, place)

    def reload_if_changed(self) -> None:
        try:
            mtime = self.path.stat().st_mtime if self.path else None
        except OSError:
            mtime = None
        if mtime != self._mtime:
            self.reload()

    def resolve(self, text: str) -> Place | None:
        if not isinstance(text, str):
            return None
        cleaned = text.strip()
        return (self._aliases.get(cleaned)
                or self._aliases.get(cleaned.replace(" ", "")))

    def catalog(self) -> list[dict]:
        return [
            {
                "key": place.key,
                "name": place.name,
                "aliases": list(place.aliases),
                "x": place.x,
                "y": place.y,
                "yaw": place.yaw,
                "tolerance": place.tolerance,
                "description": place.description,
                "guide_text": place.guide_text,
            }
            for place in self.places.values()
        ]
