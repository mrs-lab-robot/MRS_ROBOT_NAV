"""Global 2-D laser-to-map initializer for RTAB-Map or AMCL.

The node collects a short stationary scan window, performs a multi-frame
distance-field search over free map poses, and only publishes a high-confidence
winner as an RTAB-Map/AMCL search prior.  It never publishes TF or velocity
commands; the owning localization system still verifies and publishes the
final map->odom correction.

The search runs in a worker thread so ROS scan/odometry callbacks keep running.
Set ``dry_run:=true`` to log candidates without publishing ``/initialpose``.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
import threading
import time

from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rtabmap_msgs.msg import Info
from sensor_msgs.msg import LaserScan, PointCloud2
from std_msgs.msg import String

from .cloud_pose_refiner import CloudPoseRefiner
from .scan_global_matcher import GlobalScanMatcher


def _yaw_quaternion(yaw: float):
    return (0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5))


def _odom_pose(message: Odometry):
    pose = message.pose.pose
    yaw = math.atan2(
        2.0 * (pose.orientation.w * pose.orientation.z
               + pose.orientation.x * pose.orientation.y),
        1.0 - 2.0 * (pose.orientation.y * pose.orientation.y
                     + pose.orientation.z * pose.orientation.z),
    )
    return (float(pose.position.x), float(pose.position.y), float(yaw))


def _pointcloud_xyz(message: PointCloud2):
    """Return an (N, 3) float32 array from a base_link PointCloud2."""
    if message.is_bigendian or message.point_step < 12:
        return None
    fields = {field.name: field for field in message.fields}
    if not all(name in fields for name in ('x', 'y', 'z')):
        return None
    # PointField.FLOAT32 == 7
    if any(fields[name].datatype != 7 for name in ('x', 'y', 'z')):
        return None
    count = int(message.width) * int(message.height)
    stride = int(message.point_step)
    if count <= 0 or len(message.data) < count * stride:
        return None
    raw = np.frombuffer(bytes(message.data), dtype=np.uint8,
                        count=count * stride).reshape(count, stride)
    points = np.empty((count, 3), dtype=np.float32)
    for column, name in enumerate(('x', 'y', 'z')):
        offset = int(fields[name].offset)
        points[:, column] = (
            raw[:, offset:offset + 4].copy().view('<f4').reshape(-1))
    return points


class GlobalScanLocalizer(Node):
    def __init__(self):
        super().__init__('global_scan_localizer')
        defaults = {
            'map_yaml': '',
            'scan_topic': '/rtabmap/scan',
            'odom_topic': '/odom_fused',
            'publish_topic': '/initialpose',
            'map_frame': 'map',
            'status_topic': '/rtabmap/global_scan_localization',
            'candidates_topic': '/rtabmap/global_scan_localization_candidates',
            'search_interval': 1.0,
            # Combined 2-D score = endpoint match * ray visibility factor.
            'min_score': 0.50,
            'min_margin': 0.06,
            'frame_count': 3,
            'max_scan_points': 180,
            'coarse_step': 0.25,
            'yaw_step_deg': 10.0,
            'score_sigma': 0.20,
            'match_tolerance': 0.25,
            'top_k': 8,
            'min_clearance': 0.20,
            # Optional 3-D map cloud reranking/refinement of 2-D candidates.
            'use_cloud_refinement': True,
            'map_cloud': '',
            'cloud_topic': '/rtabmap/scan_cloud',
            'cloud_tolerance': 0.25,
            'cloud_max_points': 300,
            'cloud_refine_candidates': 2,
            'cloud_candidate_min_score': 0.30,
            'min_cloud_score': 0.85,
            'cloud_wait_timeout': 6.0,
            'max_scan_span': 1.0,
            'require_stationary': True,
            'max_stationary_translation': 0.15,
            'max_stationary_rotation_deg': 12.0,
            'publish_initial_pose': True,
            'dry_run': False,
            # In the navigation stack, wait until RTAB-Map has loaded its
            # database and is processing frames before publishing the prior;
            # an early /initialpose sent while RTAB-Map is still loading is lost.
            'wait_for_rtabmap_info': True,
            'rtabmap_info_topic': '/rtabmap/info',
            'rtabmap_info_timeout': 8.0,
        }
        self.params = {
            key: self.declare_parameter(key, value).value
            for key, value in defaults.items()
        }
        self.map_yaml = str(self.params['map_yaml'])
        self.scan_topic = str(self.params['scan_topic'])
        self.odom_topic = str(self.params['odom_topic'])
        self.map_frame = str(self.params['map_frame'])
        self.search_interval = max(0.5, float(self.params['search_interval']))
        self.min_score = float(self.params['min_score'])
        self.min_margin = float(self.params['min_margin'])
        self.frame_count = max(1, int(self.params['frame_count']))
        self.max_scan_span = max(0.1, float(self.params['max_scan_span']))
        self.require_stationary = bool(self.params['require_stationary'])
        self.max_stationary_translation = float(
            self.params['max_stationary_translation'])
        self.max_stationary_rotation = math.radians(
            float(self.params['max_stationary_rotation_deg']))
        self.publish_initial_pose = bool(self.params['publish_initial_pose'])
        self.dry_run = bool(self.params['dry_run'])
        self.wait_for_rtabmap_info = bool(self.params['wait_for_rtabmap_info'])
        self.rtabmap_info_timeout = max(
            0.0, float(self.params['rtabmap_info_timeout']))

        if not self.map_yaml:
            raise RuntimeError('map_yaml is required')
        self.matcher = GlobalScanMatcher(
            self.map_yaml,
            coarse_step=float(self.params['coarse_step']),
            yaw_step_deg=float(self.params['yaw_step_deg']),
            max_scan_points=int(self.params['max_scan_points']),
            score_sigma=float(self.params['score_sigma']),
            match_tolerance=float(self.params['match_tolerance']),
            top_k=int(self.params['top_k']),
            min_clearance=float(self.params['min_clearance']),
        )
        self.use_cloud_refinement = bool(self.params['use_cloud_refinement'])
        self.min_cloud_score = float(self.params['min_cloud_score'])
        self.cloud_refine_candidates = max(
            1, int(self.params['cloud_refine_candidates']))
        self.cloud_candidate_min_score = float(
            self.params['cloud_candidate_min_score'])
        self.cloud_wait_timeout = max(0.0, float(self.params['cloud_wait_timeout']))
        cloud_path = str(self.params['map_cloud']).strip()
        if not cloud_path:
            map_path = Path(self.map_yaml)
            cloud_path = str(map_path.with_name(
                map_path.stem + '_lidar_cloud.ply'))
        self.refiner = None
        if self.use_cloud_refinement:
            self.refiner = CloudPoseRefiner(
                cloud_path,
                tolerance=float(self.params['cloud_tolerance']),
                max_cloud_points=int(self.params['cloud_max_points']),
            )
            if self.refiner.available:
                self.get_logger().info(
                    '3-D cloud refinement enabled: %s (%d map points)' % (
                        cloud_path, len(self.refiner.map_points)))
            else:
                self.get_logger().warning(
                    '3-D cloud refinement unavailable (%s); using 2-D only' %
                    cloud_path)
        self.lock = threading.Lock()
        self.scans: list[dict] = []
        self.latest_odom = None
        self.odom_samples: list[tuple[float, tuple[float, float, float]]] = []
        self.cloud_points = None
        self.cloud_at = 0.0
        self.cloud_warned_frame = False
        self.started_at = time.monotonic()
        self.running = False
        self.initialized = False
        self.last_search = 0.0
        self.pending = None
        self.pending_prior = None
        self.rtabmap_seen = False
        self.search_count = 0

        self.publisher = self.create_publisher(
            PoseWithCovarianceStamped, str(self.params['publish_topic']), 2)
        self.status_publisher = self.create_publisher(
            String, str(self.params['status_topic']), 2)
        self.candidates_publisher = self.create_publisher(
            String, str(self.params['candidates_topic']), 2)
        self.create_subscription(
            LaserScan, self.scan_topic, self.on_scan, qos_profile_sensor_data)
        self.create_subscription(
            Odometry, self.odom_topic, self.on_odom, qos_profile_sensor_data)
        self.create_subscription(
            PointCloud2, str(self.params['cloud_topic']), self.on_cloud,
            qos_profile_sensor_data)
        self.create_subscription(
            Info, str(self.params['rtabmap_info_topic']),
            self.on_rtabmap_info, 2)
        self.create_timer(0.2, self.tick)
        self.get_logger().info(
            'global scan localizer loaded %dx%d map at %.3f m/cell, '
            '%d coarse candidates' % (
                self.matcher.width, self.matcher.height,
                self.matcher.resolution,
                len(self.matcher.candidate_x)))

    def on_odom(self, message: Odometry) -> None:
        pose = _odom_pose(message)
        stamp = float(message.header.stamp.sec) + float(
            message.header.stamp.nanosec) * 1e-9
        with self.lock:
            self.latest_odom = (pose, time.monotonic())
            self.odom_samples.append((stamp, pose))
            if len(self.odom_samples) > 100:
                self.odom_samples = self.odom_samples[-60:]

    def on_scan(self, message: LaserScan) -> None:
        frame = {
            'stamp': float(message.header.stamp.sec)
            + float(message.header.stamp.nanosec) * 1e-9,
            'received': time.monotonic(),
            'ranges': list(message.ranges),
            'angle_min': float(message.angle_min),
            'angle_increment': float(message.angle_increment),
            'range_min': float(message.range_min),
            'range_max': float(message.range_max),
            'odom': self.latest_odom[0] if self.latest_odom else None,
        }
        with self.lock:
            self.scans.append(frame)
            if len(self.scans) > self.frame_count:
                self.scans = self.scans[-self.frame_count:]

    def on_cloud(self, message: PointCloud2) -> None:
        if self.refiner is None or not self.refiner.available:
            return
        frame = str(message.header.frame_id).lstrip('/')
        if frame != 'base_link':
            if not self.cloud_warned_frame:
                self.cloud_warned_frame = True
                self.get_logger().warning(
                    'Ignoring 3-D cloud in frame %s (need base_link)' % frame)
            return
        xyz = _pointcloud_xyz(message)
        if xyz is None or len(xyz) == 0:
            return
        points = self.refiner.prepare_live_cloud(xyz)
        if len(points) == 0:
            return
        with self.lock:
            self.cloud_points = points
            self.cloud_at = time.monotonic()

    def on_rtabmap_info(self, _message: Info) -> None:
        if not self.rtabmap_seen:
            self.rtabmap_seen = True
            self.get_logger().info(
                'RTAB-Map is ready; global scan prior may be published')
        self._maybe_publish_prior()

    def _stationary_ok(self, frames: list[dict]) -> bool:
        if not self.require_stationary or len(frames) < 2:
            return True
        first, last = frames[0].get('odom'), frames[-1].get('odom')
        if first is None or last is None:
            return True
        distance = math.hypot(last[0] - first[0], last[1] - first[1])
        yaw_delta = abs(math.atan2(
            math.sin(last[2] - first[2]), math.cos(last[2] - first[2])))
        return (distance <= self.max_stationary_translation
                and yaw_delta <= self.max_stationary_rotation)

    def tick(self) -> None:
        now = time.monotonic()
        with self.lock:
            pending = self.pending
            self.pending = None
        if pending is not None:
            self._handle_result(pending)
            return
        self._maybe_publish_prior()
        if self.initialized or self.running or now - self.last_search < self.search_interval:
            return
        with self.lock:
            if len(self.scans) < self.frame_count:
                return
            frames = list(self.scans[-self.frame_count:])
            cloud = self.cloud_points
            cloud_at = self.cloud_at
        if now - frames[-1]['received'] > 1.5:
            return
        if self.refiner is not None and self.refiner.available:
            cloud_fresh = cloud is not None and now - cloud_at <= 1.5
            if not cloud_fresh and now - self.started_at < self.cloud_wait_timeout:
                return
            if not cloud_fresh:
                cloud = None
        else:
            cloud = None
        if frames[-1]['stamp'] - frames[0]['stamp'] > self.max_scan_span:
            return
        if not self._stationary_ok(frames):
            self.get_logger().debug('robot is moving; skip global scan search')
            return
        self.last_search = now
        self.running = True
        threading.Thread(
            target=self._search_worker, args=(frames, cloud), daemon=True).start()

    def _search_worker(self, frames: list[dict], cloud) -> None:
        try:
            points = self.matcher.combine_scan_frames(frames)
            candidates, margin = self.matcher.search(points)
            payload = {
                'points': int(len(points)),
                'frames': len(frames),
                'margin': round(float(margin), 4),
                'cloud_used': False,
                'candidates': [candidate.as_dict() for candidate in candidates],
            }
            if (self.refiner is not None and self.refiner.available
                    and cloud is not None and len(cloud) > 0
                    and candidates):
                payload = self._refine_with_cloud(payload, points, cloud)
            with self.lock:
                self.pending = payload
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning('global scan search failed: %s' % exc)
            with self.lock:
                self.pending = None
        finally:
            self.running = False

    def _refine_with_cloud(self, payload: dict, points, cloud) -> dict:
        entries = []
        for candidate in payload['candidates']:
            x, y, yaw = candidate['x'], candidate['y'], candidate['yaw']
            cloud_score, cloud_median = self.refiner.score(cloud, x, y, yaw)
            score_2d = self.matcher.score_pose(points, x, y, yaw)
            entry = dict(candidate)
            entry.update({
                'score': round(float(cloud_score), 4),
                'cloud_score': round(float(cloud_score), 4),
                'cloud_median': round(float(cloud_median), 4),
                'score_2d': round(float(score_2d['score']), 4),
                'base_score_2d': round(float(score_2d['base_score']), 4),
                'blocked_fraction': round(
                    float(score_2d['blocked_fraction']), 4),
                'clearance': round(float(score_2d['clearance']), 3),
                'refined': False,
            })
            entries.append(entry)
        eligible = [
            entry for entry in entries
            if float(entry['score_2d']) >= self.cloud_candidate_min_score
        ]
        if not eligible:
            payload['cloud_used'] = False
            return payload
        seeds = []
        for entry in sorted(
                eligible, key=lambda item: item['cloud_score'], reverse=True):
            if all(
                math.hypot(entry['x'] - other['x'],
                           entry['y'] - other['y']) > 0.8
                or abs(math.atan2(
                    math.sin(entry['yaw'] - other['yaw']),
                    math.cos(entry['yaw'] - other['yaw']))) > math.radians(25.0)
                for other in seeds
            ):
                seeds.append(entry)
            if len(seeds) >= self.cloud_refine_candidates:
                break
        refined = []
        for seed in seeds:
            cloud_score, cloud_median, x, y, yaw = self.refiner.refine(
                cloud, seed['x'], seed['y'], seed['yaw'])
            score_2d = self.matcher.score_pose(points, x, y, yaw)
            refined.append({
                'x': round(float(x), 3),
                'y': round(float(y), 3),
                'yaw': round(float(yaw), 4),
                'score': round(float(cloud_score), 4),
                'cloud_score': round(float(cloud_score), 4),
                'cloud_median': round(float(cloud_median), 4),
                'score_2d': round(float(score_2d['score']), 4),
                'base_score_2d': round(float(score_2d['base_score']), 4),
                'blocked_fraction': round(
                    float(score_2d['blocked_fraction']), 4),
                'clearance': round(float(score_2d['clearance']), 3),
                'refined': True,
                'margin': 0.0,
            })
        # Merge refined and raw candidates, removing near duplicates, keeping
        # the pose with the largest 3-D inlier fraction.
        merged = []
        for entry in sorted(
                refined + entries,
                key=lambda item: item['cloud_score'], reverse=True):
            duplicate = False
            for kept in merged:
                position_gap = math.hypot(
                    entry['x'] - kept['x'], entry['y'] - kept['y'])
                yaw_gap = abs(math.atan2(
                    math.sin(entry['yaw'] - kept['yaw']),
                    math.cos(entry['yaw'] - kept['yaw'])))
                if position_gap <= 0.5 and yaw_gap <= math.radians(20.0):
                    duplicate = True
                    break
            if not duplicate:
                merged.append(entry)
        best = merged[0]
        distant = [
            entry for entry in merged[1:]
            if math.hypot(entry['x'] - best['x'], entry['y'] - best['y']) > 1.5
            or abs(math.atan2(
                math.sin(entry['yaw'] - best['yaw']),
                math.cos(entry['yaw'] - best['yaw']))) > math.radians(45.0)
        ]
        margin = float(best['cloud_score']) - (
            max(float(entry['cloud_score']) for entry in distant)
            if distant else 0.0)
        best['margin'] = round(margin, 4)
        for entry in merged[1:]:
            entry['margin'] = 0.0
        payload.update({
            'cloud_used': True,
            'margin': round(margin, 4),
            'candidates': merged[:6],
        })
        return payload

    def _handle_result(self, payload: dict) -> None:
        self.search_count += 1
        candidates = payload.get('candidates') or []
        margin = float(payload.get('margin', 0.0))
        cloud_used = bool(payload.get('cloud_used'))
        if not candidates:
            self.status_publisher.publish(String(data='no_candidate'))
            return
        best = candidates[0]
        self.candidates_publisher.publish(String(
            data=json.dumps(payload, ensure_ascii=False)))
        self.get_logger().info(
            'global scan #%d points=%d frames=%d best=(%.2f, %.2f, %.1f deg) '
            'score=%.3f score_2d=%.3f cloud=%s margin=%.3f' % (
                self.search_count, payload.get('points', 0),
                payload.get('frames', 0), best['x'], best['y'],
                math.degrees(best['yaw']), best['score'],
                best.get('score_2d', best['score']),
                best.get('cloud_score', '-'), margin))
        for index, candidate in enumerate(candidates[:3], 1):
            self.get_logger().info(
                '  candidate %d: (%.2f, %.2f, %.1f deg) score=%.3f '
                'score_2d=%.3f cloud=%s refined=%s' % (
                    index, candidate['x'], candidate['y'],
                    math.degrees(candidate['yaw']), candidate['score'],
                    candidate.get('score_2d', candidate['score']),
                    candidate.get('cloud_score', '-'),
                    candidate.get('refined', False)))
        if cloud_used:
            accepted = (
                float(best['cloud_score']) >= self.min_cloud_score
                and float(best['score_2d']) >= self.min_score
                and margin >= self.min_margin
            )
            reason = (
                'cloud score %.3f (need %.2f), 2-D score %.3f (need %.2f), '
                'margin %.3f (need %.2f)' % (
                    best['cloud_score'], self.min_cloud_score,
                    best['score_2d'], self.min_score,
                    margin, self.min_margin))
        else:
            accepted = (
                float(best['score']) >= self.min_score
                and margin >= self.min_margin
            )
            reason = (
                '2-D score %.3f (need %.2f), margin %.3f (need %.2f)' % (
                    best['score'], self.min_score, margin, self.min_margin))
        if not accepted:
            self.status_publisher.publish(String(data='rejected'))
            self.get_logger().warning(
                'global scan candidate rejected: %s' % reason)
            return
        if self.dry_run or not self.publish_initial_pose:
            self.get_logger().info(
                'global scan candidate high-confidence (dry_run=%s, publish=%s)' % (
                    self.dry_run, self.publish_initial_pose))
            return
        self.pending_prior = (best, margin, time.monotonic())
        self._maybe_publish_prior()

    def _maybe_publish_prior(self) -> None:
        if self.pending_prior is None or self.initialized:
            return
        best, margin, created = self.pending_prior
        ready = (
            not self.wait_for_rtabmap_info or self.rtabmap_seen or
            time.monotonic() - created >= self.rtabmap_info_timeout)
        if not ready:
            return
        self.pending_prior = None
        message = PoseWithCovarianceStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = self.map_frame
        message.pose.pose.position.x = float(best['x'])
        message.pose.pose.position.y = float(best['y'])
        message.pose.pose.position.z = 0.0
        qx, qy, qz, qw = _yaw_quaternion(float(best['yaw']))
        message.pose.pose.orientation.x = qx
        message.pose.pose.orientation.y = qy
        message.pose.pose.orientation.z = qz
        message.pose.pose.orientation.w = qw
        message.pose.covariance[0] = 0.09
        message.pose.covariance[7] = 0.09
        message.pose.covariance[35] = 0.09
        self.publisher.publish(message)
        self.status_publisher.publish(String(data='seeded'))
        self.initialized = True
        self.get_logger().info(
            'published global scan prior to %s: x=%.3f y=%.3f yaw=%.3f '
            'score=%.3f score_2d=%.3f cloud=%s margin=%.3f' % (
                str(self.params['publish_topic']), best['x'], best['y'],
                best['yaw'], best['score'],
                best.get('score_2d', best['score']),
                best.get('cloud_score', '-'), margin))


def main():
    rclpy.init()
    node = None
    try:
        node = GlobalScanLocalizer()
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
