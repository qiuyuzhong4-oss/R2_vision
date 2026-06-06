#!/usr/bin/env python3
"""Low-load D435 detection node for R2.

This node keeps the camera part usable while LiDAR/navigation are running:
it reads frames only on the timer, processes cameras in round-robin by default,
keeps display windows disabled by default, and resolves package-local YOLO
models from the rc_camera/model directory.
"""

from __future__ import annotations

import json
import math
import os
import sys
import threading
import time
from pathlib import Path
from typing import Optional

import cv2
import numpy as np
import rclpy
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from geometry_msgs.msg import PoseStamped
from rclpy.duration import Duration
from rclpy.node import Node
from std_msgs.msg import String
from tf2_geometry_msgs import PointStamped
from tf2_ros import Buffer, TransformListener

_here = Path(__file__).resolve()
for _candidate in (_here.parent, _here.parents[1] / 'driver'):
    if str(_candidate) not in sys.path:
        sys.path.insert(0, str(_candidate))

from realsense_camera import HAS_REALSENSE, RealSenseCamera, list_realsense_devices


def _as_bool(value) -> bool:
    if isinstance(value, bool):
        return value
    if isinstance(value, (int, float)):
        return value != 0
    if isinstance(value, str):
        return value.strip().lower() in {'1', 'true', 'yes', 'on'}
    return bool(value)


def _default_model_path(filename: str) -> str:
    try:
        return str(Path(get_package_share_directory('rc_camera_driver')) / 'model' / filename)
    except (PackageNotFoundError, LookupError):
        return str(Path(__file__).resolve().parents[1] / 'model' / filename)


def _resolve_model_path(raw_path: str, default_filename: str) -> str:
    if not raw_path:
        return _default_model_path(default_filename)
    path = Path(raw_path).expanduser()
    if path.is_absolute():
        return str(path)
    source_root = Path(__file__).resolve().parents[1]
    source_candidates = (source_root / path, source_root / 'model' / path.name)
    try:
        share_root = Path(get_package_share_directory('rc_camera_driver'))
        for candidate in (share_root / path, share_root / 'model' / path.name):
            if candidate.exists():
                return str(candidate)
    except (PackageNotFoundError, LookupError):
        pass
    for candidate in source_candidates:
        if candidate.exists():
            return str(candidate)
    return str(path)


def _load_yolo_model(path: str, logger, label: str):
    if not path:
        return None
    if not os.path.exists(path):
        logger.warn(f"{label} model path does not exist: {path}")
        return None
    try:
        from ultralytics import YOLO
    except Exception as exc:
        logger.error(f"ultralytics is required for {label} model: {exc}")
        return None
    try:
        return YOLO(path)
    except Exception as exc:
        logger.error(f"failed to load {label} model {path}: {exc}")
        return None


class CameraDetectionNode(Node):
    def __init__(self):
        super().__init__('camera_detection_node')
        self._declare_parameters()
        self._read_parameters()

        if not HAS_REALSENSE:
            raise RuntimeError("pyrealsense2 is not available")

        self.cameras: list[dict] = []
        self._open_cameras()
        if not self.cameras:
            raise RuntimeError("no enabled RealSense camera could be opened")

        self.kfs_model = _load_yolo_model(
            self.kfs_model_path, self.get_logger(), 'kfs') if self.enable_kfs_model else None
        self.gan_model = _load_yolo_model(
            self.gan_model_path, self.get_logger(), 'gan') if self.enable_gan_model else None
        self.weapon_model = _load_yolo_model(
            self.weapon_model_path, self.get_logger(), 'weapon') if self.enable_weapon_model else None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_timeout = Duration(seconds=0.15)

        self.pose_pub = self.create_publisher(PoseStamped, self.detected_pose_topic, 10)
        self.info_pub = self.create_publisher(String, self.detected_info_topic, 10)
        self.status_pub = self.create_publisher(String, self.camera_status_topic, 10)

        self.camera_index = 0
        self.has_model = self.kfs_model is not None or self.gan_model is not None or self.weapon_model is not None
        self.running = True
        self.detection_lock = threading.Lock()
        self.detection_thread = None
        if self.has_model:
            self.detection_thread = threading.Thread(target=self._detection_loop, daemon=True)
            self.detection_thread.start()

        period = 1.0 / max(self.inference_hz, 0.2)
        self.timer = self.create_timer(period, self._timer_callback)

        self.get_logger().info(
            "camera_detection_node ready: "
            f"cameras={len(self.cameras)}, hz={self.inference_hz:.1f}, "
            f"detection_hz={self.detection_hz:.1f}, "
            f"kfs_model={'on' if self.kfs_model else 'off'}, "
            f"gan_model={'on' if self.gan_model else 'off'}, "
            f"weapon_model={'on' if self.weapon_model else 'off'}, "
            f"debug={'on' if self.show_debug else 'off'}"
        )

    def _declare_parameters(self) -> None:
        self.declare_parameter('enable_camera1', True)
        self.declare_parameter('enable_camera2', False)
        self.declare_parameter('camera1_serial', '')
        self.declare_parameter('camera2_serial', '')
        self.declare_parameter('camera1_frame', 'camera1')
        self.declare_parameter('camera2_frame', 'camera2')
        self.declare_parameter('world_frame', 'map')
        self.declare_parameter('width', 640)
        self.declare_parameter('height', 480)
        self.declare_parameter('fps', 15)
        self.declare_parameter('camera_wait_ms', 80)
        self.declare_parameter('poll_attempts', 4)
        self.declare_parameter('inference_hz', 4.0)
        self.declare_parameter('detection_hz', 4.0)
        self.declare_parameter('round_robin_cameras', True)
        self.declare_parameter('show_debug', False)
        self.declare_parameter('enable_kfs_model', False)
        self.declare_parameter('enable_gan_model', False)
        self.declare_parameter('enable_weapon_model', False)
        self.declare_parameter('kfs_model_path', '')
        self.declare_parameter('gan_model_path', '')
        self.declare_parameter('weapon_model_path', '')
        self.declare_parameter('model_imgsz', 320)
        self.declare_parameter('conf_threshold', 0.5)
        self.declare_parameter('detected_pose_topic', '/detected_objects')
        self.declare_parameter('detected_info_topic', '/detected_objects_info')
        self.declare_parameter('camera_status_topic', '/camera_detection_status')

    def _read_parameters(self) -> None:
        self.enable_camera1 = _as_bool(self.get_parameter('enable_camera1').value)
        self.enable_camera2 = _as_bool(self.get_parameter('enable_camera2').value)
        self.camera1_serial = str(self.get_parameter('camera1_serial').value)
        self.camera2_serial = str(self.get_parameter('camera2_serial').value)
        self.camera1_frame = str(self.get_parameter('camera1_frame').value)
        self.camera2_frame = str(self.get_parameter('camera2_frame').value)
        self.world_frame = str(self.get_parameter('world_frame').value)
        self.width = int(self.get_parameter('width').value)
        self.height = int(self.get_parameter('height').value)
        self.fps = int(self.get_parameter('fps').value)
        self.camera_wait_ms = int(self.get_parameter('camera_wait_ms').value)
        self.poll_attempts = int(self.get_parameter('poll_attempts').value)
        self.inference_hz = float(self.get_parameter('inference_hz').value)
        self.detection_hz = float(self.get_parameter('detection_hz').value)
        self.round_robin_cameras = _as_bool(self.get_parameter('round_robin_cameras').value)
        self.show_debug = _as_bool(self.get_parameter('show_debug').value)
        self.enable_kfs_model = _as_bool(self.get_parameter('enable_kfs_model').value)
        self.enable_gan_model = _as_bool(self.get_parameter('enable_gan_model').value)
        self.enable_weapon_model = _as_bool(self.get_parameter('enable_weapon_model').value)
        self.kfs_model_path = _resolve_model_path(
            str(self.get_parameter('kfs_model_path').value), 'kfs.pt')
        self.gan_model_path = _resolve_model_path(
            str(self.get_parameter('gan_model_path').value), 'gan.pt')
        self.weapon_model_path = _resolve_model_path(
            str(self.get_parameter('weapon_model_path').value), 'weapon.pt')
        self.model_imgsz = int(self.get_parameter('model_imgsz').value)
        self.conf_threshold = float(self.get_parameter('conf_threshold').value)
        self.detected_pose_topic = str(self.get_parameter('detected_pose_topic').value)
        self.detected_info_topic = str(self.get_parameter('detected_info_topic').value)
        self.camera_status_topic = str(self.get_parameter('camera_status_topic').value)

    def _open_cameras(self) -> None:
        devices = list_realsense_devices()
        serials = [dev['serial'] for dev in devices]
        self.get_logger().info(f"detected RealSense devices: {serials}")

        specs = []
        if self.enable_camera1:
            specs.append(('camera1', self.camera1_serial, 0, self.camera1_frame))
        if self.enable_camera2:
            specs.append(('camera2', self.camera2_serial, 1, self.camera2_frame))

        for name, serial, index, frame in specs:
            try:
                camera = RealSenseCamera(
                    serial=serial,
                    device_index=index,
                    width=self.width,
                    height=self.height,
                    fps=self.fps,
                    enable_depth=True,
                    align_depth=True,
                    poll_attempts=self.poll_attempts,
                    wait_ms=self.camera_wait_ms,
                )
                self.cameras.append({
                    'name': name,
                    'frame': frame,
                    'camera': camera,
                    'last_detection_time': 0.0,
                    'last_detections': [],
                    'latest_color': None,
                    'latest_depth': None,
                })
                self.get_logger().info(
                    f"{name} opened: serial={camera.serial}, "
                    f"{camera.width}x{camera.height}@{camera.fps}, frame={frame}"
                )
            except Exception as exc:
                self.get_logger().warn(f"{name} open failed: {exc}")

    def _timer_callback(self) -> None:
        if self.round_robin_cameras and len(self.cameras) > 1:
            camera_items = [self.cameras[self.camera_index % len(self.cameras)]]
            self.camera_index += 1
        else:
            camera_items = self.cameras

        detections = []
        status = {
            'stamp': time.time(),
            'cameras': [],
            'model_enabled': {
                'kfs': self.kfs_model is not None,
                'gan': self.gan_model is not None,
                'weapon': self.weapon_model is not None,
            },
        }

        for item in camera_items:
            camera: RealSenseCamera = item['camera']
            color, depth = camera.read_latest()
            ok = color is not None and depth is not None
            status['cameras'].append({
                'name': item['name'],
                'serial': camera.serial,
                'frame': item['frame'],
                'frame_ok': ok,
            })
            if not ok:
                continue

            debug = color
            with self.detection_lock:
                item['latest_color'] = color.copy()
                item['latest_depth'] = depth.copy() if depth is not None else None
                last_detections = [dict(det) for det in item['last_detections']]

            if self.show_debug and last_detections:
                debug = self._draw_detections(color, last_detections)

            if self.show_debug:
                cv2.imshow(item['name'], debug if debug is not None else color)

        status_msg = String()
        status_msg.data = json.dumps(status, ensure_ascii=False)
        self.status_pub.publish(status_msg)

        if self.show_debug:
            cv2.waitKey(1)

    def _run_detection(self, color: np.ndarray, depth: np.ndarray, camera: RealSenseCamera):
        if self.kfs_model is None and self.gan_model is None and self.weapon_model is None:
            return [], color

        h, w = color.shape[:2]
        size = max(int(self.model_imgsz), 32)
        small = cv2.resize(color, (size, size))
        scale_x = w / float(size)
        scale_y = h / float(size)
        output = color.copy()
        detections = []

        if self.kfs_model is not None:
            for result in self.kfs_model(small, verbose=False):
                detections.extend(self._parse_kfs_result(result, color, depth, camera, scale_x, scale_y, output))

        if self.gan_model is not None:
            for result in self.gan_model(small, verbose=False):
                detections.extend(self._parse_track_result(
                    result, depth, camera, scale_x, scale_y, output,
                    det_class='GAN', action='TRACK', source='gan'))

        if self.weapon_model is not None:
            for result in self.weapon_model(small, verbose=False):
                detections.extend(self._parse_track_result(
                    result, depth, camera, scale_x, scale_y, output,
                    det_class='WEAPON', action='TRACK', source='weapon'))

        return detections, output

    def _detection_loop(self) -> None:
        detection_period = 1.0 / max(self.detection_hz, 0.1)
        while self.running:
            processed = False
            for item in self.cameras:
                if not self.running:
                    break
                now_s = time.monotonic()
                if now_s - item['last_detection_time'] < detection_period:
                    continue

                with self.detection_lock:
                    color = item['latest_color']
                    depth = item['latest_depth']
                    if color is None or depth is None:
                        continue
                    color = color.copy()
                    depth = depth.copy()

                camera: RealSenseCamera = item['camera']
                try:
                    camera_detections, _ = self._run_detection(color, depth, camera)
                    for det in camera_detections:
                        det['camera'] = item['name']
                        det['world_xyz'] = self._camera_to_world(det.get('cam_xyz'), item['frame'])
                    with self.detection_lock:
                        item['last_detection_time'] = time.monotonic()
                        item['last_detections'] = camera_detections
                    if camera_detections:
                        self._publish_detections(camera_detections)
                    processed = True
                except Exception as exc:
                    item['last_detection_time'] = time.monotonic()
                    self.get_logger().warn(
                        f"detection failed on {item['name']}: {exc}",
                        throttle_duration_sec=2.0,
                    )

            time.sleep(0.001 if processed else 0.01)

    def _parse_kfs_result(self, result, color, depth, camera, scale_x, scale_y, output):
        detections = []
        for box, conf, cls_id in zip(result.boxes.xyxy, result.boxes.conf, result.boxes.cls):
            conf = float(conf)
            if conf < self.conf_threshold:
                continue
            cls_id = int(cls_id)
            if 1 <= cls_id <= 15:
                det_class, action = 'R2_KFS', 'GRAB'
            elif cls_id == 0 or 16 <= cls_id <= 30:
                det_class, action = 'FAKE_KFS', 'AVOID'
            else:
                continue
            x1, y1, x2, y2, cx, cy = self._scale_box(box, scale_x, scale_y, color.shape)
            side = self._detect_side(color[y1:y2, x1:x2]) if det_class == 'R2_KFS' else 'UNKNOWN'
            cam_xyz = self._pixel_to_xyz(cx, cy, depth, camera)
            detections.append({
                'class': det_class,
                'action': action,
                'conf': conf,
                'side': side,
                'center': [cx, cy],
                'bbox': [x1, y1, x2, y2],
                'cam_xyz': cam_xyz,
            })
            if self.show_debug:
                cv2.rectangle(output, (x1, y1), (x2, y2), (0, 255, 0), 2)
        return detections

    def _parse_track_result(
        self,
        result,
        depth,
        camera,
        scale_x,
        scale_y,
        output,
        det_class: str,
        action: str,
        source: str,
    ):
        detections = []
        for box, conf, cls_id in zip(result.boxes.xyxy, result.boxes.conf, result.boxes.cls):
            conf = float(conf)
            if conf < self.conf_threshold:
                continue
            x1, y1, x2, y2, cx, cy = self._scale_box(box, scale_x, scale_y, output.shape)
            cam_xyz = self._pixel_to_xyz(cx, cy, depth, camera)
            detections.append({
                'class': det_class,
                'action': action,
                'conf': conf,
                'label_id': int(cls_id),
                'model': source,
                'side': 'UNKNOWN',
                'center': [cx, cy],
                'bbox': [x1, y1, x2, y2],
                'cam_xyz': cam_xyz,
            })
            if self.show_debug:
                cv2.rectangle(output, (x1, y1), (x2, y2), (255, 255, 0), 2)
        return detections

    def _scale_box(self, box, scale_x, scale_y, image_shape):
        h, w = image_shape[:2]
        x1 = max(0, min(w - 1, int(float(box[0]) * scale_x)))
        y1 = max(0, min(h - 1, int(float(box[1]) * scale_y)))
        x2 = max(0, min(w, int(float(box[2]) * scale_x)))
        y2 = max(0, min(h, int(float(box[3]) * scale_y)))
        cx = int((x1 + x2) * 0.5)
        cy = int((y1 + y2) * 0.5)
        return x1, y1, x2, y2, cx, cy

    def _draw_detections(self, image: np.ndarray, detections: list[dict]) -> np.ndarray:
        output = image.copy()
        for det in detections:
            bbox = det.get('bbox')
            if not bbox or len(bbox) != 4:
                continue
            x1, y1, x2, y2 = [int(v) for v in bbox]
            label = det.get('class', 'OBJ')
            conf = float(det.get('conf', 0.0))
            color = (0, 255, 0) if label == 'R2_KFS' else (255, 255, 0)
            cv2.rectangle(output, (x1, y1), (x2, y2), color, 2)
            cv2.putText(
                output,
                f"{label} {conf:.2f}",
                (x1, max(15, y1 - 5)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.45,
                color,
                1,
                cv2.LINE_AA,
            )
        return output

    def _pixel_to_xyz(self, x: int, y: int, depth: np.ndarray, camera: RealSenseCamera):
        intr = camera.intrinsics
        if intr is None or depth is None:
            return None
        h, w = depth.shape[:2]
        if not (0 <= x < w and 0 <= y < h):
            return None
        patch = depth[max(0, y - 2):min(h, y + 3), max(0, x - 2):min(w, x + 3)]
        valid = patch[patch > 0]
        if valid.size == 0:
            return None
        z = float(np.median(valid)) * 0.001
        if z <= 0.01 or z > 6.0:
            return None
        x_m = (float(x) - intr.cx) * z / intr.fx
        y_m = (float(y) - intr.cy) * z / intr.fy
        return [x_m, y_m, z]

    def _detect_side(self, roi: np.ndarray) -> str:
        if roi is None or roi.size == 0:
            return 'UNKNOWN'
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        red = cv2.inRange(hsv, np.array([0, 70, 50]), np.array([10, 255, 255]))
        red += cv2.inRange(hsv, np.array([160, 70, 50]), np.array([180, 255, 255]))
        blue = cv2.inRange(hsv, np.array([100, 70, 50]), np.array([130, 255, 255]))
        total = float(max(roi.shape[0] * roi.shape[1], 1))
        red_ratio = cv2.countNonZero(red) / total
        blue_ratio = cv2.countNonZero(blue) / total
        if red_ratio > 0.05 and red_ratio > blue_ratio:
            return 'RED'
        if blue_ratio > 0.05 and blue_ratio > red_ratio:
            return 'BLUE'
        return 'UNKNOWN'

    def _camera_to_world(self, cam_xyz: Optional[list[float]], frame_id: str):
        if cam_xyz is None:
            return None
        try:
            pt = PointStamped()
            pt.header.frame_id = frame_id
            pt.header.stamp = self.get_clock().now().to_msg()
            pt.point.x = float(cam_xyz[0])
            pt.point.y = float(cam_xyz[1])
            pt.point.z = float(cam_xyz[2])
            out = self.tf_buffer.transform(pt, self.world_frame, timeout=self.tf_timeout)
            return [out.point.x, out.point.y, out.point.z]
        except Exception as exc:
            self.get_logger().warn(
                f"TF transform {frame_id}->{self.world_frame} failed: {exc}",
                throttle_duration_sec=2.0,
            )
            return None

    def _publish_detections(self, detections: list[dict]) -> None:
        detections.sort(key=self._rank_detection, reverse=True)
        best = next((det for det in detections if det.get('world_xyz') is not None), None)
        if best is not None:
            msg = PoseStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = self.world_frame
            msg.pose.position.x = float(best['world_xyz'][0])
            msg.pose.position.y = float(best['world_xyz'][1])
            msg.pose.position.z = float(best['world_xyz'][2])
            msg.pose.orientation.w = 1.0
            self.pose_pub.publish(msg)

        payload = []
        for det in detections:
            world_xyz = det.get('world_xyz')
            payload.append({
                'class': det.get('class', 'UNKNOWN'),
                'action': det.get('action', 'UNKNOWN'),
                'confidence': round(float(det.get('conf', 0.0)), 3),
                'side': det.get('side', 'UNKNOWN'),
                'camera': det.get('camera', 'unknown'),
                'model': det.get('model', ''),
                'label_id': det.get('label_id', None),
                'world_xyz': [round(float(v), 4) for v in world_xyz] if world_xyz else None,
            })
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        self.info_pub.publish(msg)

    def _rank_detection(self, det: dict):
        priority = {'R2_KFS': 4, 'WEAPON': 3, 'GAN': 2, 'FAKE_KFS': 1}
        center = det.get('center') or [320, 240]
        center_dist = math.hypot(center[0] - self.width * 0.5, center[1] - self.height * 0.5)
        return (
            priority.get(det.get('class'), 0),
            1 if det.get('world_xyz') is not None else 0,
            float(det.get('conf', 0.0)),
            -center_dist,
        )

    def destroy_node(self):
        self.running = False
        if self.detection_thread is not None:
            self.detection_thread.join(timeout=1.0)
        for item in self.cameras:
            item['camera'].close()
        if self.show_debug:
            cv2.destroyAllWindows()
        return super().destroy_node()


def main():
    rclpy.init()
    node = None
    try:
        node = CameraDetectionNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
