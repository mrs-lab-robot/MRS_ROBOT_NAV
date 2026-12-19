"""HTTP/Unix navigation task service for OpenFlex.

The voice application sends a place name; this node owns the Nav2
``navigate_to_pose`` action client and never publishes ``cmd_vel`` directly.
"""

from __future__ import annotations

import json
import math
import os
from pathlib import Path
import socket
import socketserver
import stat
import threading
import time
import uuid
from http.server import BaseHTTPRequestHandler

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from .localization_verify import OccupancyMap, transform_scan_points
from .places import Place, PlaceBook

TERMINAL_PHASES = {"completed", "failed", "cancelled", "rejected", "unknown"}
ACTIVE_PHASES = {"accepted", "navigating", "pausing", "paused", "cancelling"}


class NavigationService(Node):
    def __init__(self) -> None:
        super().__init__("openflex_nav_service")
        self.declare_parameter("socket_path", "")
        self.declare_parameter("places_file", "")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("max_nav_secs", 300.0)

        self.map_frame = str(self.get_parameter("map_frame").value)
        self.base_frame = str(self.get_parameter("base_frame").value)
        self.max_nav_secs = max(10.0, float(self.get_parameter("max_nav_secs").value))
        self.places = PlaceBook(self.get_parameter("places_file").value, self.map_frame)

        self.declare_parameter("require_localization_state", True)
        self.declare_parameter("localization_state_topic", "/rtabmap/localization_state")
        self.declare_parameter("localization_state_timeout", 3.0)
        self.require_localization_state = bool(
            self.get_parameter("require_localization_state").value)
        self.localization_state_timeout = max(
            0.5, float(self.get_parameter("localization_state_timeout").value))
        self._localization_state = ""
        self._localization_state_at = 0.0
        self.create_subscription(
            String,
            str(self.get_parameter("localization_state_topic").value),
            self._on_localization_state,
            10,
        )
        self.initial_pose_publisher = self.create_publisher(
            PoseWithCovarianceStamped, "/initialpose", 10)

        # Scan-to-map verification: the operator prior is only accepted after
        # the current laser scan has been checked against the loaded map.
        self.declare_parameter("require_scan_verification", True)
        self.declare_parameter("scan_match_min_score", 0.70)
        self.declare_parameter("scan_match_manual_min_score", 0.55)
        self.declare_parameter("scan_match_min_clearance", 0.20)
        self.declare_parameter("scan_match_near_distance", 0.25)
        self.declare_parameter("scan_match_min_known_points", 20)
        self.declare_parameter("scan_match_timeout", 3.0)
        self.declare_parameter("relocalize_verify_timeout", 20.0)
        self.declare_parameter("scan_topic", "/rtabmap/scan")
        self.declare_parameter("map_topic", "/map")
        self.require_scan_verification = bool(
            self.get_parameter("require_scan_verification").value)
        self.scan_match_min_score = max(
            0.0, min(1.0, float(self.get_parameter("scan_match_min_score").value)))
        self.scan_match_manual_min_score = max(
            0.0, min(1.0, float(
                self.get_parameter("scan_match_manual_min_score").value)))
        self.scan_match_min_clearance = max(
            0.0, float(self.get_parameter("scan_match_min_clearance").value))
        self.scan_match_near_distance = max(
            0.05, float(self.get_parameter("scan_match_near_distance").value))
        self.scan_match_min_known_points = max(
            5, int(self.get_parameter("scan_match_min_known_points").value))
        self.scan_match_timeout = max(
            0.5, float(self.get_parameter("scan_match_timeout").value))
        self.relocalize_verify_timeout = max(
            5.0, float(self.get_parameter("relocalize_verify_timeout").value))

        self._map_grid: OccupancyMap | None = None
        self._map_stamp: tuple[int, int] | None = None
        self._map_at = 0.0
        self._scan_score: float | None = None
        self._scan_score_detail = ""
        self._scan_score_at = 0.0
        self._scan_match_stats: dict | None = None
        self._scan_match_valid = False
        self._verified = not self.require_scan_verification
        self._verification_error = ""
        self._verification_deadline: float | None = None
        self._verification_prior: dict | None = None
        self._verification_prior_at = 0.0
        self._good_score_streak = 0
        self._bad_score_streak = 0
        self._active_min_score = None

        map_qos = QoSProfile(depth=1)
        map_qos.reliability = ReliabilityPolicy.RELIABLE
        map_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.create_subscription(
            OccupancyGrid,
            str(self.get_parameter("map_topic").value),
            self._on_map,
            map_qos,
        )
        self.create_subscription(
            LaserScan,
            str(self.get_parameter("scan_topic").value),
            self._on_scan,
            qos_profile_sensor_data,
        )

        self.action_client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.lock = threading.Lock()
        self.task: dict | None = None
        self._seq = 0
        self.create_timer(1.0, self._tick)
        self.get_logger().info(
            f"Navigation service: places_file={self.places.path} "
            f"places={len(self.places.places)} frame={self.map_frame}"
        )

    # ── state ──────────────────────────────────────────────
    def _tf_ready(self) -> tuple[bool, str]:
        try:
            self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time())
            return True, ""
        except Exception as exc:  # noqa: BLE001
            return False, f"定位未就绪：{exc}"

    def _current_pose(self) -> dict | None:
        try:
            transform = self.tf_buffer.lookup_transform(
                self.map_frame, self.base_frame, Time())
        except Exception:  # noqa: BLE001
            return None
        translation = transform.transform.translation
        rotation = transform.transform.rotation
        yaw = math.atan2(
            2.0 * (rotation.w * rotation.z + rotation.x * rotation.y),
            1.0 - 2.0 * (rotation.y * rotation.y + rotation.z * rotation.z),
        )
        return {
            "x": round(float(translation.x), 3),
            "y": round(float(translation.y), 3),
            "yaw": round(float(yaw), 4),
        }

    def _on_localization_state(self, message) -> None:
        self._localization_state = str(message.data or "").strip().lower()
        self._localization_state_at = time.monotonic()

    def _on_map(self, message: OccupancyGrid) -> None:
        stamp = (int(message.header.stamp.sec), int(message.header.stamp.nanosec))
        if stamp == self._map_stamp and self._map_grid is not None:
            return
        try:
            grid = OccupancyMap(
                message.info.width,
                message.info.height,
                float(message.info.resolution),
                float(message.info.origin.position.x),
                float(message.info.origin.position.y),
                message.data,
            )
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning(f"无法解析地图: {exc}")
            return
        self._map_grid = grid
        self._map_stamp = stamp
        self._map_at = time.monotonic()
        self.get_logger().info(
            f"Localization map loaded: {grid.width}x{grid.height} "
            f"resolution={grid.resolution:.3f}")

    def _on_scan(self, scan: LaserScan) -> None:
        if not self.require_scan_verification:
            return
        if self._map_grid is None:
            return
        state = self._localization_state
        if state not in {"global", "tracking", "odom_tracking"}:
            return
        try:
            transform = self.tf_buffer.lookup_transform(
                self.map_frame, scan.header.frame_id, Time())
        except Exception:  # noqa: BLE001
            return
        translation = transform.transform.translation
        rotation = transform.transform.rotation
        yaw = math.atan2(
            2.0 * (rotation.w * rotation.z + rotation.x * rotation.y),
            1.0 - 2.0 * (rotation.y * rotation.y + rotation.z * rotation.z),
        )
        points = transform_scan_points(
            scan.ranges, scan.angle_min, scan.angle_increment,
            scan.range_min, scan.range_max,
            float(translation.x), float(translation.y), yaw)
        result = self._map_grid.match(
            points,
            near_distance=self.scan_match_near_distance,
            min_known_points=self.scan_match_min_known_points,
            ray_origin=(float(translation.x), float(translation.y)),
            min_clearance=self.scan_match_min_clearance,
        )
        with self.lock:
            self._scan_score = result.score
            self._scan_score_detail = result.detail
            self._scan_score_at = time.monotonic()
            self._scan_match_valid = result.valid
            self._scan_match_stats = {
                "known_points": result.known_points,
                "matched_points": result.matched_points,
                "mismatch_points": result.mismatch_points,
                "unknown_points": result.unknown_points,
                "out_of_bounds_points": result.out_of_bounds_points,
                "blocked_fraction": round(result.blocked_fraction, 3),
                "clearance": round(result.clearance, 3),
            }

    def _evaluate_verification(self, state_ok: bool, now: float) -> None:
        if not self.require_scan_verification:
            self._verified = state_ok
            if not state_ok:
                self._verification_error = ""
            return
        score = self._scan_score
        score_fresh = (
            score is not None and self._scan_score_at > 0.0
            and now - self._scan_score_at <= self.scan_match_timeout)
        threshold = self.scan_match_min_score
        if self._verification_prior is not None:
            threshold = min(threshold, self.scan_match_manual_min_score)
        elif self._verified and self._active_min_score is not None:
            threshold = self._active_min_score
        good = bool(score_fresh and score >= threshold)
        if state_ok and good:
            self._good_score_streak += 1
            self._bad_score_streak = 0
        elif state_ok:
            self._bad_score_streak += 1
            self._good_score_streak = 0
        else:
            self._good_score_streak = 0
            self._bad_score_streak = 0
            self._verified = False
        required_streak = 2
        if state_ok and self._good_score_streak >= required_streak:
            if not self._verified:
                if score is not None:
                    self.get_logger().info(
                        f"Localization verified: score={score:.2f} "
                        f"{self._scan_score_detail}")
            self._verified = True
            self._active_min_score = threshold
            self._verification_error = ""
            self._verification_deadline = None
            self._verification_prior = None
        elif self._verified and state_ok and self._bad_score_streak >= 3:
            self._verified = False
            self._active_min_score = None
            self._verification_error = (
                f"定位匹配质量下降（得分 {score:.2f}）" if score is not None
                else "定位扫描匹配数据过期")
            self.get_logger().warning(self._verification_error)
        if (not self._verified and state_ok
                and self._verification_deadline is None):
            # Automatic start-up localization (global scan prior) must also
            # eventually report a failure instead of showing "verifying"
            # forever when the scan and map disagree.
            self._verification_deadline = now + self.relocalize_verify_timeout
        if (not self._verified and self._verification_deadline is not None
                and now > self._verification_deadline):
            if self._map_grid is None:
                reason = "未收到地图，无法验证初始定位"
            elif score is None:
                reason = "未收到激光扫描，无法验证初始定位"
            elif not score_fresh:
                reason = "扫描匹配结果过期，无法验证初始定位"
            else:
                reason = (
                    f"初始定位未通过扫描匹配验证（得分 {score:.2f}，"
                    f"要求 ≥ {threshold:.2f}）；"
                    "请检查位姿、地图重影或雷达遮挡")
            self._verification_error = reason
            self._verification_deadline = None
            self._verification_prior = None
            self._good_score_streak = 0
            self._bad_score_streak = 0
            self.get_logger().warning(reason)

    def _localization_status(self) -> tuple[bool, str]:
        if not self.require_localization_state:
            return True, ""
        state = self._localization_state
        age = (time.monotonic() - self._localization_state_at
               if self._localization_state_at else None)
        if not state or age is None or age > self.localization_state_timeout:
            return False, "定位未就绪（等待 RTAB-Map）"
        if state in {"global", "tracking", "odom_tracking"}:
            return True, ""
        return False, f"定位未就绪（RTAB-Map {state}）"

    def status(self) -> dict:
        self.places.reload_if_changed()
        server_ready = self.action_client.server_is_ready()
        tf_ready, tf_detail = self._tf_ready()
        loc_ready, loc_detail = self._localization_status()
        now = time.monotonic()
        with self.lock:
            self._evaluate_verification(loc_ready, now)
            verified = self._verified
            verification_error = self._verification_error
            score = self._scan_score
            score_detail = self._scan_score_detail
            score_at = self._scan_score_at
            map_grid = self._map_grid
            prior = dict(self._verification_prior) if self._verification_prior else None
            task = dict(self.task) if self.task else None
            if task:
                task.pop("goal_handle", None)
        ready = server_ready and tf_ready and loc_ready and (
            verified or not self.require_scan_verification)
        if not server_ready:
            detail = "Nav2 navigate_to_pose 未就绪"
        elif not tf_ready:
            detail = tf_detail
        elif not loc_ready:
            detail = loc_detail
        elif not verified:
            if verification_error:
                detail = verification_error
            elif score is not None:
                detail = f"正在验证初始定位（扫描匹配 {score:.2f}）"
            else:
                detail = "正在验证初始定位（等待扫描匹配）"
        else:
            detail = ""
        return {
            "status": "ready" if ready else "unavailable",
            "ready": ready,
            "detail": detail,
            "localization_state": self._localization_state,
            "localization_ready": loc_ready,
            "localization_verified": verified,
            "localization_score": round(score, 3) if score is not None else None,
            "localization_error": verification_error,
            "localization": {
                "state": self._localization_state,
                "state_ready": loc_ready,
                "verified": verified,
                "score": round(score, 3) if score is not None else None,
                "score_detail": score_detail,
                "score_age_sec": round(now - score_at, 2) if score_at else None,
                "error": verification_error,
                "map_loaded": map_grid is not None,
                "prior": prior,
            },
            "robot_pose": self._current_pose() if tf_ready else None,
            "map_frame": self.map_frame,
            "active_request": task.get("request_id") if task else None,
            "place": task.get("place") if task else None,
            "phase": task.get("phase") if task else "idle",
            "paused": bool(task and task.get("paused")),
            "remaining_distance": task.get("remaining_distance") if task else None,
            "recoveries": task.get("recoveries", 0) if task else 0,
            "places": self.places.catalog(),
            "places_error": self.places.load_error,
        }

    def go_to(self, payload: dict) -> tuple[int, dict]:
        self.places.reload_if_changed()
        request_id = payload.get("request_id")
        if request_id is None:
            request_id = uuid.uuid4().hex
        if not isinstance(request_id, str) or not 1 <= len(request_id) <= 128:
            return 400, {"status": "rejected", "error": "bad_request",
                         "detail": "request_id 必须是字符串"}

        place: Place | None = None
        place_text = payload.get("place")
        if place_text is not None:
            if not isinstance(place_text, str) or not place_text.strip():
                return 400, {"status": "rejected", "error": "bad_request",
                             "detail": "place 必须是非空字符串"}
            place = self.places.resolve(place_text)
            if place is None:
                return 404, {
                    "status": "rejected", "error": "unknown_place",
                    "detail": f"地点表里没有 {place_text}",
                    "places": [p["name"] for p in self.places.catalog()],
                }
            x, y, yaw = place.x, place.y, place.yaw
            label = place.name
        else:
            try:
                x = float(payload["x"])
                y = float(payload["y"])
                yaw = float(payload.get("yaw", 0.0))
            except (KeyError, TypeError, ValueError):
                return 400, {"status": "rejected", "error": "bad_request",
                             "detail": "需要 place 或 x/y/yaw"}
            if not all(math.isfinite(v) for v in (x, y, yaw)):
                return 400, {"status": "rejected", "error": "bad_request",
                             "detail": "坐标必须是有限数值"}
            label = f"({x:.2f}, {y:.2f})"

        if not self.action_client.server_is_ready():
            return 409, {"status": "rejected", "error": "not_ready",
                         "detail": "Nav2 navigate_to_pose 未就绪"}
        tf_ready, tf_detail = self._tf_ready()
        if not tf_ready:
            return 409, {"status": "rejected", "error": "not_ready",
                         "detail": tf_detail}
        loc_ready, loc_detail = self._localization_status()
        with self.lock:
            self._evaluate_verification(loc_ready, time.monotonic())
            verified = self._verified
            verification_error = self._verification_error
            score = self._scan_score
        if not loc_ready:
            return 409, {"status": "rejected", "error": "not_ready",
                         "detail": verification_error or loc_detail}
        if not verified and self.require_scan_verification:
            detail = verification_error or (
                f"定位尚未通过扫描匹配验证（得分 {score:.2f}）"
                if score is not None else "定位尚未通过扫描匹配验证")
            return 409, {"status": "rejected", "error": "not_ready",
                         "detail": detail}

        with self.lock:
            if self.task and self.task.get("phase") not in TERMINAL_PHASES:
                return 409, {"status": "rejected", "error": "busy",
                             "detail": "已有导航任务在执行"}
            self._seq += 1
            task = {
                "seq": self._seq,
                "request_id": request_id,
                "place": label,
                "x": x,
                "y": y,
                "yaw": yaw,
                "phase": "accepted",
                "detail": "导航请求已受理",
                "goal_handle": None,
                "cancel_requested": False,
                "pause_requested": False,
                "paused": False,
                "paused_at": None,
                "paused_total": 0.0,
                "remaining_distance": None,
                "recoveries": 0,
                "started": time.monotonic(),
            }
            self.task = task

        ok, error = self._send_goal(task)
        if not ok:
            with self.lock:
                if self.task is task:
                    task["phase"] = "failed"
                    task["detail"] = error
            return 500, {"status": "failed", "request_id": request_id,
                         "detail": error}
        return 200, {
            "status": "accepted",
            "request_id": request_id,
            "place": label,
            "target": {"x": x, "y": y, "yaw": yaw},
            "detail": "导航请求已受理",
        }

    def relocalize(self, payload: dict) -> tuple[int, dict]:
        """设置 RTAB-Map 初始位姿；只做定位先验，不修改地点表或导航目标的语义。"""
        self.places.reload_if_changed()
        with self.lock:
            if self.task and self.task.get("phase") not in TERMINAL_PHASES:
                return 409, {"status": "rejected", "error": "busy",
                             "detail": "已有导航任务在运行，请先取消后再设置初始位姿"}
        place_text = payload.get("place")
        if place_text is not None:
            if not isinstance(place_text, str) or not place_text.strip():
                return 400, {"status": "rejected", "error": "bad_request",
                             "detail": "place 必须是非空字符串"}
            place = self.places.resolve(place_text)
            if place is None:
                return 404, {"status": "rejected", "error": "unknown_place",
                             "detail": f"地点表里没有 {place_text}"}
            x, y, yaw = place.x, place.y, place.yaw
            label = place.name
        else:
            try:
                x = float(payload["x"])
                y = float(payload["y"])
                yaw = float(payload.get("yaw", 0.0))
            except (KeyError, TypeError, ValueError):
                return 400, {"status": "rejected", "error": "bad_request",
                             "detail": "需要 place 或 x/y/yaw"}
            if not all(math.isfinite(v) for v in (x, y, yaw)):
                return 400, {"status": "rejected", "error": "bad_request",
                             "detail": "坐标必须是有限数值"}
            label = f"({x:.2f}, {y:.2f})"

        message = PoseWithCovarianceStamped()
        message.header.frame_id = self.map_frame
        message.header.stamp = self.get_clock().now().to_msg()
        message.pose.pose.position.x = x
        message.pose.pose.position.y = y
        message.pose.pose.position.z = 0.0
        message.pose.pose.orientation.z = math.sin(yaw / 2.0)
        message.pose.pose.orientation.w = math.cos(yaw / 2.0)
        message.pose.covariance[0] = 0.25
        message.pose.covariance[7] = 0.25
        message.pose.covariance[35] = 0.25
        now = time.monotonic()
        with self.lock:
            self._verified = not self.require_scan_verification
            self._verification_error = ""
            self._verification_deadline = (
                now + self.relocalize_verify_timeout
                if self.require_scan_verification else None)
            self._verification_prior = {
                "place": label,
                "x": x,
                "y": y,
                "yaw": yaw,
                "requested_at": now,
            }
            self._verification_prior_at = now
            self._good_score_streak = 0
            self._bad_score_streak = 0
            self._active_min_score = None
            self._scan_score = None
            self._scan_score_detail = ""
            self._scan_score_at = 0.0
            self._localization_state = "initializing"
            self._localization_state_at = now
        for _ in range(3):
            self.initial_pose_publisher.publish(message)
            time.sleep(0.05)
        self.get_logger().info(
            f"Relocalize request: {label} x={x:.3f} y={y:.3f} yaw={yaw:.3f}")
        return 200, {
            "status": "accepted",
            "place": label,
            "target": {"x": x, "y": y, "yaw": yaw},
            "detail": "已发送初始位姿，正在验证扫描匹配",
        }

    def _send_goal(self, task: dict) -> tuple[bool, str]:
        """Send (or resume) the Nav2 goal for an existing task dictionary."""
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = self.map_frame
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = task["x"]
        goal.pose.pose.position.y = task["y"]
        goal.pose.pose.position.z = 0.0
        yaw = task["yaw"]
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        try:
            future = self.action_client.send_goal_async(
                goal, feedback_callback=lambda fb: self._on_feedback(task, fb))
        except Exception as exc:  # noqa: BLE001
            return False, f"发送导航目标失败: {exc}"
        future.add_done_callback(lambda f: self._on_goal_response(task, f))
        return True, ""

    def pause(self, payload: dict) -> tuple[int, dict]:
        """Pause the active navigation goal without ending the logical task.

        Nav2's NavigateToPose has no pause action, so we cancel the active goal
        and remember the target.  Once Nav2 acknowledges the cancel, the task
        enters ``paused`` (the robot is stopped) and ``/resume`` sends a fresh
        goal to the same target using the same request_id.
        """
        request_id = payload.get("request_id")
        with self.lock:
            task = self.task
            if task is None or task.get("phase") in TERMINAL_PHASES:
                return 200, {"status": "not_running",
                             "detail": "没有正在进行的导航任务"}
            if request_id is not None and request_id != task.get("request_id"):
                return 404, {"status": "not_running",
                             "detail": "request_id 与当前任务不匹配"}
            phase = str(task.get("phase") or "idle")
            if phase == "paused":
                return 200, {
                    "status": "paused", "request_id": task["request_id"],
                    "place": task.get("place"), "phase": "paused",
                    "detail": "导航已暂停",
                }
            if phase == "pausing":
                return 200, {
                    "status": "pausing", "request_id": task["request_id"],
                    "place": task.get("place"), "phase": "pausing",
                    "detail": "正在暂停导航",
                }
            if phase == "cancelling" or task.get("cancel_requested"):
                return 409, {
                    "status": "rejected", "error": "busy",
                    "request_id": task["request_id"],
                    "detail": "正在取消导航，无法暂停",
                }
            task["pause_requested"] = True
            task["cancel_requested"] = False
            task["phase"] = "pausing"
            task["detail"] = "正在暂停导航"
            handle = task.get("goal_handle")
            place = task.get("place")
        if handle is not None:
            handle.cancel_goal_async()
        # If the goal has not been accepted yet, _on_goal_response() will see
        # pause_requested and cancel it as soon as Nav2 responds.
        return 200, {
            "status": "pausing", "request_id": task["request_id"],
            "place": place, "phase": "pausing", "detail": "正在暂停导航",
        }

    def resume(self, payload: dict) -> tuple[int, dict]:
        """Resume a paused task by sending a new goal to its saved target."""
        request_id = payload.get("request_id")
        with self.lock:
            task = self.task
            if task is None or task.get("phase") in TERMINAL_PHASES:
                return 200, {"status": "not_running",
                             "detail": "没有可以继续的导航任务"}
            if request_id is not None and request_id != task.get("request_id"):
                return 404, {"status": "not_running",
                             "detail": "request_id 与当前任务不匹配"}
            phase = str(task.get("phase") or "idle")
            if phase in ("pausing", "pausing_stop"):
                return 409, {
                    "status": "rejected", "error": "busy",
                    "request_id": task["request_id"],
                    "detail": "正在暂停导航，请稍后再继续",
                }
            if phase != "paused" or not task.get("paused"):
                return 200, {
                    "status": "not_paused", "request_id": task["request_id"],
                    "place": task.get("place"), "phase": phase,
                    "detail": "导航没有暂停",
                }
            if not self.action_client.server_is_ready():
                return 409, {
                    "status": "rejected", "error": "not_ready",
                    "request_id": task["request_id"],
                    "detail": "Nav2 navigate_to_pose 未就绪",
                }
            now = time.monotonic()
            paused_at = task.get("paused_at")
            if paused_at is not None:
                task["paused_total"] = float(task.get("paused_total", 0.0)) + max(
                    0.0, now - float(paused_at))
            task["paused_at"] = None
            task["paused"] = False
            task["pause_requested"] = False
            task["cancel_requested"] = False
            task["phase"] = "accepted"
            task["detail"] = "正在恢复导航"
            task["goal_handle"] = None
            place = task.get("place")
        ok, error = self._send_goal(task)
        if not ok:
            with self.lock:
                if self.task is task:
                    task["phase"] = "paused"
                    task["paused"] = True
                    task["paused_at"] = time.monotonic()
                    task["detail"] = error
            return 500, {"status": "failed", "request_id": request_id,
                         "detail": error}
        return 200, {
            "status": "resumed", "request_id": task["request_id"],
            "place": place, "phase": "accepted", "detail": "继续导航",
        }

    def cancel(self, payload: dict) -> tuple[int, dict]:
        request_id = payload.get("request_id")
        with self.lock:
            task = self.task
            if task is None or task.get("phase") in TERMINAL_PHASES:
                return 200, {"status": "not_running",
                             "detail": "没有正在进行的导航任务"}
            if request_id is not None and request_id != task.get("request_id"):
                return 404, {"status": "not_running",
                             "detail": "request_id 与当前任务不匹配"}
            task["cancel_requested"] = True
            task["pause_requested"] = False
            task["paused"] = False
            task["paused_at"] = None
            if task.get("phase") == "paused":
                task["phase"] = "cancelled"
                task["detail"] = "导航已取消"
                task["goal_handle"] = None
                return 200, {"status": "cancelled",
                             "request_id": task["request_id"],
                             "detail": "导航已取消"}
            task["phase"] = "cancelling"
            task["detail"] = "正在取消导航"
            handle = task.get("goal_handle")
        if handle is not None:
            handle.cancel_goal_async()
        return 200, {"status": "cancelling", "request_id": task["request_id"],
                     "detail": "取消请求已发送"}

    # ── action callbacks ───────────────────────────────────
    def _on_goal_response(self, task: dict, future) -> None:
        try:
            handle = future.result()
        except Exception as exc:  # noqa: BLE001
            self._finish(task, "failed", f"导航目标响应失败: {exc}")
            return
        if handle is None or not handle.accepted:
            self._finish(task, "failed", "导航目标被拒绝，请检查地图和定位")
            return
        with self.lock:
            if self.task is not task:
                return
            task["goal_handle"] = handle
            if task.get("cancel_requested"):
                task["phase"] = "cancelling"
                task["detail"] = "正在取消导航"
            elif task.get("pause_requested"):
                task["phase"] = "pausing"
                task["detail"] = "正在暂停导航"
            else:
                task["phase"] = "navigating"
                task["detail"] = "正在导航"
        if task.get("cancel_requested") or task.get("pause_requested"):
            handle.cancel_goal_async()
        handle.get_result_async().add_done_callback(
            lambda f: self._on_result(task, f))

    def _on_feedback(self, task: dict, msg) -> None:
        with self.lock:
            if self.task is not task:
                return
            feedback = msg.feedback
            task["remaining_distance"] = float(feedback.distance_remaining)
            task["recoveries"] = int(getattr(feedback, "number_of_recoveries", 0))
            if task.get("phase") not in {
                    "pausing", "paused", "cancelling",
                    "completed", "failed", "cancelled"}:
                task["phase"] = "navigating"

    def _on_result(self, task: dict, future) -> None:
        try:
            result = future.result()
        except Exception as exc:  # noqa: BLE001
            self._finish(task, "failed", f"导航结果读取失败: {exc}")
            return
        status = result.status
        if status == GoalStatus.STATUS_SUCCEEDED:
            self._finish(task, "completed", "已到达目标地点")
        elif status == GoalStatus.STATUS_CANCELED:
            with self.lock:
                paused = bool(task.get("pause_requested")
                              and not task.get("cancel_requested"))
            if paused:
                self._finish_paused(task)
            else:
                self._finish(task, "cancelled", "导航已取消")
        elif status == GoalStatus.STATUS_ABORTED:
            self._finish(task, "failed", "导航失败，可能被障碍物挡住或目标不可达")
        else:
            self._finish(task, "failed", f"导航结束状态异常: {status}")

    def _finish_paused(self, task: dict) -> None:
        with self.lock:
            if self.task is not task:
                return
            task["phase"] = "paused"
            task["detail"] = "导航已暂停"
            task["goal_handle"] = None
            task["paused"] = True
            task["pause_requested"] = False
            task["cancel_requested"] = False
            if task.get("paused_at") is None:
                task["paused_at"] = time.monotonic()
        self.get_logger().info(
            f"导航暂停：{task.get('place')} request={task.get('request_id')}")

    def _finish(self, task: dict, phase: str, detail: str) -> None:
        with self.lock:
            if self.task is not task:
                return
            task["phase"] = phase
            task["detail"] = detail
            task["goal_handle"] = None
            task["paused"] = False
            task["pause_requested"] = False
            task["cancel_requested"] = False
            task["paused_at"] = None
        if phase == "completed":
            self.get_logger().info(
                f"导航完成：{task.get('place')} request={task.get('request_id')}")
        else:
            self.get_logger().warning(
                f"导航结束：{phase} {detail} request={task.get('request_id')}")

    def _tick(self) -> None:
        loc_ready, _ = self._localization_status()
        with self.lock:
            self._evaluate_verification(loc_ready, time.monotonic())
            task = self.task
            if task is None or task.get("phase") in TERMINAL_PHASES:
                return
            if task.get("phase") == "paused":
                return
            elapsed = (time.monotonic() - task["started"]
                       - float(task.get("paused_total", 0.0)))
            if elapsed > self.max_nav_secs and task.get("phase") != "cancelling":
                task["cancel_requested"] = True
                task["pause_requested"] = False
                task["phase"] = "cancelling"
                task["detail"] = "导航超时，正在取消"
                handle = task.get("goal_handle")
            else:
                handle = None
        if handle is not None:
            handle.cancel_goal_async()


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def reply(self, payload: dict, code: int = 200) -> None:
        data = json.dumps(payload, ensure_ascii=False).encode()
        try:
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)
        except (BrokenPipeError, ConnectionResetError, OSError):
            pass

    def do_GET(self) -> None:
        node: NavigationService = self.server.node
        if self.path == "/status":
            self.reply(node.status())
        elif self.path == "/places":
            node.places.reload_if_changed()
            self.reply({"status": "ok", "places": node.places.catalog(),
                        "error": node.places.load_error})
        elif self.path == "/health":
            self.reply({"status": "ok"})
        else:
            self.reply({"status": "rejected", "detail": "Unknown endpoint"}, 404)

    def do_POST(self) -> None:
        node: NavigationService = self.server.node
        try:
            length = int(self.headers.get("Content-Length", "0"))
            if not 0 < length <= 4096:
                raise ValueError("Invalid request size")
            self.connection.settimeout(3)
            payload = json.loads(self.rfile.read(length))
            if not isinstance(payload, dict):
                raise ValueError("Expected JSON object")
            if self.path == "/goto":
                code, result = node.go_to(payload)
            elif self.path == "/relocalize":
                code, result = node.relocalize(payload)
            elif self.path == "/pause":
                code, result = node.pause(payload)
            elif self.path == "/resume":
                code, result = node.resume(payload)
            elif self.path == "/cancel":
                code, result = node.cancel(payload)
            else:
                self.reply({"status": "rejected", "detail": "Unknown endpoint"}, 404)
                return
            self.reply(result, code)
        except (ValueError, TypeError, OSError) as exc:
            self.reply({"status": "rejected", "detail": str(exc)}, 400)


class Server(socketserver.ThreadingUnixStreamServer):
    daemon_threads = True
    allow_reuse_address = True


def main(args=None) -> None:
    rclpy.init(args=args)
    node: NavigationService | None = None
    server: Server | None = None
    path: Path | None = None
    try:
        node = NavigationService()
        socket_value = str(node.get_parameter("socket_path").value)
        if not socket_value:
            raise ValueError("socket_path 未配置")
        path = Path(socket_value).expanduser()
        if not path.is_absolute():
            raise ValueError("socket_path 必须是绝对路径")
        parent = path.parent.stat()
        if parent.st_uid != os.getuid() or stat.S_IMODE(parent.st_mode) & 0o077:
            raise ValueError("socket 父目录必须是当前用户的私有目录")
        if path.exists():
            active = False
            try:
                probe = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
                try:
                    probe.settimeout(0.3)
                    probe.connect(str(path))
                    active = True
                finally:
                    probe.close()
            except OSError:
                active = False
            if active:
                raise ValueError("socket 已存在；请确认旧服务已退出后再清理")
            try:
                path.unlink()
            except OSError:
                pass
        server = Server(str(path), Handler)
        server.node = node
        os.chmod(path, 0o600)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        node.get_logger().info(f"Navigation service listening on {path}")
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            with node.lock:
                task = node.task
                handle = task.get("goal_handle") if task else None
            if handle is not None:
                handle.cancel_goal_async()
        if server is not None:
            server.shutdown()
            server.server_close()
            # 只有成功创建 server 的实例才清理 socket；否则第二个实例启动
            # 失败时会误删第一个实例正在使用的 socket。
            if path is not None:
                try:
                    path.unlink()
                except OSError:
                    pass
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
