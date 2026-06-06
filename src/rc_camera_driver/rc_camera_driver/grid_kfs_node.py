#!/usr/bin/env python3
"""
grid_kfs_node.py - LiDAR 3x3 grid corner detector + camera color occupancy.

Pipeline:
  1. Subscribe Livox PointCloud2.
  2. Fit the acrylic grid plane in a configurable LiDAR ROI.
  3. Estimate the 4x4 lattice intersections for the 3x3 grid.
  4. Transform corners into the camera frame and project onto the color image.
  5. Use HSV red/blue masks in each cell to decide whether a KFS block exists.
  6. Publish JSON with detailed cells plus compact masks for rc_serial_driver.
"""

import json
import math
import time
from dataclasses import dataclass
from typing import Optional

import cv2
import numpy as np

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

try:
    import pyrealsense2 as rs
except Exception:  # pragma: no cover - hardware dependency
    rs = None

try:
    from scipy.spatial.transform import Rotation as R
except Exception:  # pragma: no cover - package dependency
    R = None


@dataclass
class CameraIntrinsics:
    fx: float
    fy: float
    cx: float
    cy: float
    width: int
    height: int


class RealSenseColorSource:
    """Direct RealSense color stream source."""

    def __init__(self, serial_number: str, width: int, height: int, fps: int):
        if rs is None:
            raise RuntimeError("pyrealsense2 is not available")

        self.pipeline = rs.pipeline()
        self.config = rs.config()
        if serial_number:
            self.config.enable_device(serial_number)
        self.config.enable_stream(rs.stream.color, width, height, rs.format.bgr8, fps)

        profile = self.pipeline.start(self.config)
        stream = profile.get_stream(rs.stream.color).as_video_stream_profile()
        intr = stream.get_intrinsics()
        self.intrinsics = CameraIntrinsics(
            fx=float(intr.fx),
            fy=float(intr.fy),
            cx=float(intr.ppx),
            cy=float(intr.ppy),
            width=int(intr.width),
            height=int(intr.height),
        )

    def get_image(self) -> Optional[np.ndarray]:
        frames = self.pipeline.poll_for_frames()
        if not frames:
            return None
        color = frames.get_color_frame()
        if not color:
            return None
        return np.asanyarray(color.get_data()).copy()

    def stop(self) -> None:
        self.pipeline.stop()


class GridKfsNode(Node):
    """Detect 16 grid corners from LiDAR and classify 9 grid cells by color."""

    def __init__(self):
        super().__init__("grid_kfs_node")

        self._declare_parameters()
        self._read_parameters()

        self.latest_cloud_msg: Optional[PointCloud2] = None
        self.latest_cloud_points: Optional[np.ndarray] = None
        self.latest_cloud_time = 0.0
        self.latest_image: Optional[np.ndarray] = None
        self.latest_image_stamp = None
        self.latest_image_time = 0.0
        self.camera_intrinsics: Optional[CameraIntrinsics] = None

        self.rng = np.random.default_rng(2026)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.cloud_sub = self.create_subscription(
            PointCloud2, self.pointcloud_topic, self._cloud_callback, qos)

        self.color_source = None
        self.image_sub = None
        self.camera_info_sub = None
        if self.image_source == "realsense":
            self.color_source = RealSenseColorSource(
                self.camera_serial, self.color_width, self.color_height, self.color_fps)
            self.camera_intrinsics = self.color_source.intrinsics
            self.get_logger().info(
                "RealSense color stream started: "
                f"{self.camera_intrinsics.width}x{self.camera_intrinsics.height}")
        elif self.image_source == "ros_topic":
            self.image_sub = self.create_subscription(
                Image, self.image_topic, self._image_callback, qos)
            self.camera_info_sub = self.create_subscription(
                CameraInfo, self.camera_info_topic, self._camera_info_callback, 10)
        else:
            raise RuntimeError("image_source must be 'realsense' or 'ros_topic'")

        self.info_pub = self.create_publisher(String, self.output_topic, 10)
        self.debug_image_pub = None
        if self.debug_image_topic:
            self.debug_image_pub = self.create_publisher(Image, self.debug_image_topic, 10)

        period = 1.0 / max(self.publish_rate_hz, 0.1)
        self.timer = self.create_timer(period, self._timer_callback)

        self.get_logger().info(
            "grid_kfs_node ready: "
            f"cloud={self.pointcloud_topic}, camera_frame={self.camera_frame}, "
            f"output={self.output_topic}, image_source={self.image_source}")

    def _declare_parameters(self) -> None:
        self.declare_parameter("pointcloud_topic", "/livox/lidar/pointcloud")
        self.declare_parameter("pointcloud_frame_override", "")
        self.declare_parameter("camera_frame", "camera1")
        self.declare_parameter("output_topic", "/grid_kfs_info")
        self.declare_parameter("debug_image_topic", "/grid_kfs/debug_image")
        self.declare_parameter("publish_rate_hz", 5.0)

        self.declare_parameter("image_source", "realsense")
        self.declare_parameter("camera_serial", "")
        self.declare_parameter("color_width", 640)
        self.declare_parameter("color_height", 480)
        self.declare_parameter("color_fps", 30)
        self.declare_parameter("image_topic", "/camera/color/image_raw")
        self.declare_parameter("camera_info_topic", "/camera/color/camera_info")

        self.declare_parameter("roi_min", [0.2, -1.5, -1.0])
        self.declare_parameter("roi_max", [4.0, 1.5, 1.5])
        self.declare_parameter("max_cloud_points", 12000)
        self.declare_parameter("voxel_size", 0.015)
        self.declare_parameter("min_roi_points", 80)
        self.declare_parameter("min_plane_inliers", 60)
        self.declare_parameter("ransac_iterations", 120)
        self.declare_parameter("ransac_distance", 0.025)
        self.declare_parameter("bound_percentile", 2.0)
        self.declare_parameter("use_histogram_lines", True)
        self.declare_parameter("histogram_bins", 96)
        self.declare_parameter("line_peak_min_separation_ratio", 0.18)
        self.declare_parameter("line_peak_prominence_ratio", 0.18)
        self.declare_parameter("swap_axes", False)
        self.declare_parameter("flip_cols", False)
        self.declare_parameter("flip_rows", False)
        self.declare_parameter("auto_orient_by_image", True)

        self.declare_parameter("cell_sample_scale", 0.70)
        self.declare_parameter("min_cell_area_px", 120)
        self.declare_parameter("color_min_ratio", 0.035)
        self.declare_parameter("color_dominance_ratio", 1.20)
        self.declare_parameter("can_push_policy", "occupied")

        self.declare_parameter("cloud_timeout_sec", 0.5)
        self.declare_parameter("image_timeout_sec", 0.5)
        self.declare_parameter("tf_timeout_sec", 0.2)
        self.declare_parameter("use_latest_tf", True)
        self.declare_parameter("debug_view", True)

    def _read_parameters(self) -> None:
        self.pointcloud_topic = self.get_parameter("pointcloud_topic").value
        self.pointcloud_frame_override = self.get_parameter("pointcloud_frame_override").value
        self.camera_frame = self.get_parameter("camera_frame").value
        self.output_topic = self.get_parameter("output_topic").value
        self.debug_image_topic = self.get_parameter("debug_image_topic").value
        self.publish_rate_hz = float(self.get_parameter("publish_rate_hz").value)

        self.image_source = self.get_parameter("image_source").value
        self.camera_serial = self.get_parameter("camera_serial").value
        self.color_width = int(self.get_parameter("color_width").value)
        self.color_height = int(self.get_parameter("color_height").value)
        self.color_fps = int(self.get_parameter("color_fps").value)
        self.image_topic = self.get_parameter("image_topic").value
        self.camera_info_topic = self.get_parameter("camera_info_topic").value

        self.roi_min = np.asarray(self.get_parameter("roi_min").value, dtype=np.float32)
        self.roi_max = np.asarray(self.get_parameter("roi_max").value, dtype=np.float32)
        self.max_cloud_points = int(self.get_parameter("max_cloud_points").value)
        self.voxel_size = float(self.get_parameter("voxel_size").value)
        self.min_roi_points = int(self.get_parameter("min_roi_points").value)
        self.min_plane_inliers = int(self.get_parameter("min_plane_inliers").value)
        self.ransac_iterations = int(self.get_parameter("ransac_iterations").value)
        self.ransac_distance = float(self.get_parameter("ransac_distance").value)
        self.bound_percentile = float(self.get_parameter("bound_percentile").value)
        self.use_histogram_lines = bool(self.get_parameter("use_histogram_lines").value)
        self.histogram_bins = int(self.get_parameter("histogram_bins").value)
        self.line_peak_min_separation_ratio = float(
            self.get_parameter("line_peak_min_separation_ratio").value)
        self.line_peak_prominence_ratio = float(
            self.get_parameter("line_peak_prominence_ratio").value)
        self.swap_axes = bool(self.get_parameter("swap_axes").value)
        self.flip_cols = bool(self.get_parameter("flip_cols").value)
        self.flip_rows = bool(self.get_parameter("flip_rows").value)
        self.auto_orient_by_image = bool(self.get_parameter("auto_orient_by_image").value)

        self.cell_sample_scale = float(self.get_parameter("cell_sample_scale").value)
        self.min_cell_area_px = int(self.get_parameter("min_cell_area_px").value)
        self.color_min_ratio = float(self.get_parameter("color_min_ratio").value)
        self.color_dominance_ratio = float(self.get_parameter("color_dominance_ratio").value)
        self.can_push_policy = self.get_parameter("can_push_policy").value

        self.cloud_timeout_sec = float(self.get_parameter("cloud_timeout_sec").value)
        self.image_timeout_sec = float(self.get_parameter("image_timeout_sec").value)
        self.tf_timeout_sec = float(self.get_parameter("tf_timeout_sec").value)
        self.use_latest_tf = bool(self.get_parameter("use_latest_tf").value)
        self.debug_view = bool(self.get_parameter("debug_view").value)

    def _cloud_callback(self, msg: PointCloud2) -> None:
        try:
            points = point_cloud2.read_points_numpy(
                msg, field_names=("x", "y", "z"), skip_nans=True)
        except AttributeError:
            points = np.asarray(
                list(point_cloud2.read_points(
                    msg, field_names=("x", "y", "z"), skip_nans=True)),
                dtype=np.float32,
            )

        points = np.asarray(points, dtype=np.float32)
        if points.ndim != 2 or points.shape[1] < 3:
            return
        self.latest_cloud_msg = msg
        self.latest_cloud_points = points[:, :3]
        self.latest_cloud_time = time.time()

    def _image_callback(self, msg: Image) -> None:
        image = self._image_msg_to_bgr(msg)
        if image is None:
            return
        self.latest_image = image
        self.latest_image_stamp = msg.header.stamp
        self.latest_image_time = time.time()

    def _camera_info_callback(self, msg: CameraInfo) -> None:
        self.camera_intrinsics = CameraIntrinsics(
            fx=float(msg.k[0]),
            fy=float(msg.k[4]),
            cx=float(msg.k[2]),
            cy=float(msg.k[5]),
            width=int(msg.width),
            height=int(msg.height),
        )

    def _timer_callback(self) -> None:
        if self.image_source == "realsense" and self.color_source is not None:
            image = self.color_source.get_image()
            if image is not None:
                self.latest_image = image
                self.latest_image_time = time.time()
                self.latest_image_stamp = self.get_clock().now().to_msg()

        now = time.time()
        if (
            self.latest_cloud_points is None or
            self.latest_cloud_msg is None or
            now - self.latest_cloud_time > self.cloud_timeout_sec
        ):
            self._publish_failure("NO_FRESH_CLOUD")
            return
        if (
            self.latest_image is None or
            self.camera_intrinsics is None or
            now - self.latest_image_time > self.image_timeout_sec
        ):
            self._publish_failure("NO_FRESH_IMAGE")
            return

        try:
            result = self._process(self.latest_cloud_msg, self.latest_cloud_points,
                                   self.latest_image.copy())
        except Exception as exc:
            self.get_logger().warn(f"grid KFS process failed: {exc}", throttle_duration_sec=1.0)
            self._publish_failure("PROCESS_ERROR")
            return

        self.info_pub.publish(String(data=json.dumps(result, ensure_ascii=False)))

    def _process(self, cloud_msg: PointCloud2, points: np.ndarray, image: np.ndarray) -> dict:
        cloud_frame = self.pointcloud_frame_override or cloud_msg.header.frame_id
        roi_points = self._filter_roi(points)
        if len(roi_points) < self.min_roi_points:
            return self._result_failure("ROI_POINTS_TOO_FEW", cloud_frame)

        roi_points = self._downsample(roi_points)
        plane = self._fit_plane_ransac(roi_points)
        if plane is None:
            return self._result_failure("PLANE_NOT_FOUND", cloud_frame)

        plane_center, u_axis, v_axis, normal, inliers = plane
        if len(inliers) < self.min_plane_inliers:
            return self._result_failure("PLANE_INLIERS_TOO_FEW", cloud_frame)

        if self.swap_axes:
            u_axis, v_axis = v_axis, u_axis
        if self.flip_cols:
            u_axis = -u_axis
        if self.flip_rows:
            v_axis = -v_axis

        uv = np.column_stack([
            (inliers - plane_center) @ u_axis,
            (inliers - plane_center) @ v_axis,
        ])
        u_lines = self._estimate_grid_lines(uv[:, 0])
        v_lines = self._estimate_grid_lines(uv[:, 1])

        corners_cloud = self._build_corners(plane_center, u_axis, v_axis, u_lines, v_lines)
        corners_camera = self._transform_points(
            corners_cloud.reshape(-1, 3), cloud_frame, self.camera_frame, cloud_msg)
        if corners_camera is None:
            return self._result_failure("TF_FAILED", cloud_frame)
        corners_camera = corners_camera.reshape(4, 4, 3)

        corner_pixels = self._project_points(corners_camera.reshape(-1, 3))
        corner_pixels = corner_pixels.reshape(4, 4, 2)
        valid_projection = np.isfinite(corner_pixels).all()
        if self.auto_orient_by_image and valid_projection:
            corners_cloud, corners_camera, corner_pixels = self._orient_grid_by_image(
                corners_cloud, corners_camera, corner_pixels)

        cells, masks = self._classify_cells(image, corners_camera, corner_pixels)
        quality = self._quality_score(len(roi_points), len(inliers), valid_projection, cells)

        result = {
            "stamp": self.get_clock().now().nanoseconds,
            "grid_detected": True,
            "failure_reason": "",
            "source_frame": cloud_frame,
            "camera_frame": self.camera_frame,
            "rows": 3,
            "cols": 3,
            "quality": quality,
            "occupied_mask": masks["occupied_mask"],
            "red_mask": masks["red_mask"],
            "blue_mask": masks["blue_mask"],
            "can_push_mask": masks["can_push_mask"],
            "corners_camera": np.round(corners_camera, 4).tolist(),
            "corners_image": np.round(corner_pixels, 1).tolist(),
            "cells": cells,
        }

        self._publish_debug_image(image, corner_pixels, cells, result)
        return result

    def _filter_roi(self, points: np.ndarray) -> np.ndarray:
        finite = np.isfinite(points).all(axis=1)
        points = points[finite]
        mask = np.all((points >= self.roi_min) & (points <= self.roi_max), axis=1)
        points = points[mask]
        if self.max_cloud_points > 0 and len(points) > self.max_cloud_points:
            idx = self.rng.choice(len(points), size=self.max_cloud_points, replace=False)
            points = points[idx]
        return points

    def _downsample(self, points: np.ndarray) -> np.ndarray:
        if self.voxel_size <= 0.0 or len(points) < 2:
            return points
        keys = np.floor(points / self.voxel_size).astype(np.int32)
        _, unique_idx = np.unique(keys, axis=0, return_index=True)
        return points[np.sort(unique_idx)]

    def _fit_plane_ransac(self, points: np.ndarray):
        if len(points) < 3:
            return None

        best_inliers = None
        best_count = 0
        for _ in range(self.ransac_iterations):
            sample_idx = self.rng.choice(len(points), size=3, replace=False)
            p0, p1, p2 = points[sample_idx]
            normal = np.cross(p1 - p0, p2 - p0)
            norm = np.linalg.norm(normal)
            if norm < 1e-6:
                continue
            normal = normal / norm
            dist = np.abs((points - p0) @ normal)
            inlier_mask = dist <= self.ransac_distance
            count = int(np.count_nonzero(inlier_mask))
            if count > best_count:
                best_count = count
                best_inliers = points[inlier_mask]

        if best_inliers is None or len(best_inliers) < 3:
            return None

        center = np.mean(best_inliers, axis=0)
        centered = best_inliers - center
        _, _, vh = np.linalg.svd(centered, full_matrices=False)
        u_axis = vh[0]
        v_axis = vh[1]
        normal = vh[2]

        u_axis = u_axis / max(np.linalg.norm(u_axis), 1e-9)
        v_axis = v_axis - np.dot(v_axis, u_axis) * u_axis
        v_axis = v_axis / max(np.linalg.norm(v_axis), 1e-9)
        normal = np.cross(u_axis, v_axis)
        normal = normal / max(np.linalg.norm(normal), 1e-9)
        return center, u_axis, v_axis, normal, best_inliers

    def _estimate_grid_lines(self, values: np.ndarray) -> np.ndarray:
        low = np.percentile(values, self.bound_percentile)
        high = np.percentile(values, 100.0 - self.bound_percentile)
        if not self.use_histogram_lines or high <= low:
            return np.linspace(low, high, 4)

        hist, edges = np.histogram(values, bins=self.histogram_bins, range=(low, high))
        hist = hist.astype(np.float32)
        if hist.max() <= 0:
            return np.linspace(low, high, 4)

        kernel = np.asarray([1, 2, 3, 2, 1], dtype=np.float32)
        hist = np.convolve(hist, kernel / kernel.sum(), mode="same")

        peak_threshold = hist.max() * self.line_peak_prominence_ratio
        local_maxima = []
        for i in range(1, len(hist) - 1):
            if hist[i] >= peak_threshold and hist[i] >= hist[i - 1] and hist[i] >= hist[i + 1]:
                local_maxima.append(i)

        min_sep = max(1, int(self.histogram_bins * self.line_peak_min_separation_ratio))
        selected = []
        for idx in sorted(local_maxima, key=lambda i: hist[i], reverse=True):
            if all(abs(idx - chosen) >= min_sep for chosen in selected):
                selected.append(idx)
            if len(selected) == 4:
                break

        if len(selected) != 4:
            return np.linspace(low, high, 4)

        centers = 0.5 * (edges[:-1] + edges[1:])
        return np.asarray(sorted(centers[selected]), dtype=np.float32)

    def _build_corners(
        self,
        center: np.ndarray,
        u_axis: np.ndarray,
        v_axis: np.ndarray,
        u_lines: np.ndarray,
        v_lines: np.ndarray,
    ) -> np.ndarray:
        corners = np.zeros((4, 4, 3), dtype=np.float32)
        for row, v in enumerate(v_lines):
            for col, u in enumerate(u_lines):
                corners[row, col] = center + u * u_axis + v * v_axis
        return corners

    def _transform_points(
        self,
        points: np.ndarray,
        source_frame: str,
        target_frame: str,
        cloud_msg: PointCloud2,
    ) -> Optional[np.ndarray]:
        transform = self._lookup_transform(target_frame, source_frame, cloud_msg)
        if transform is None:
            return None
        rot, trans = self._transform_to_matrix(transform)
        return (rot @ points.T).T + trans

    def _lookup_transform(
        self,
        target_frame: str,
        source_frame: str,
        cloud_msg: PointCloud2,
    ) -> Optional[TransformStamped]:
        try:
            stamp = rclpy.time.Time() if self.use_latest_tf else rclpy.time.Time.from_msg(cloud_msg.header.stamp)
            return self.tf_buffer.lookup_transform(
                target_frame,
                source_frame,
                stamp,
                timeout=Duration(seconds=self.tf_timeout_sec),
            )
        except Exception as exc:
            self.get_logger().warn(
                f"TF lookup failed [{source_frame}->{target_frame}]: {exc}",
                throttle_duration_sec=1.0,
            )
            return None

    def _transform_to_matrix(self, transform: TransformStamped):
        if R is None:
            raise RuntimeError("scipy is required for TF matrix conversion")
        q = transform.transform.rotation
        t = transform.transform.translation
        rot = R.from_quat([q.x, q.y, q.z, q.w]).as_matrix().astype(np.float32)
        trans = np.asarray([t.x, t.y, t.z], dtype=np.float32)
        return rot, trans

    def _project_points(self, points_camera: np.ndarray) -> np.ndarray:
        intr = self.camera_intrinsics
        pixels = np.full((len(points_camera), 2), np.nan, dtype=np.float32)
        if intr is None:
            return pixels
        z = points_camera[:, 2]
        valid = z > 0.03
        pixels[valid, 0] = points_camera[valid, 0] * intr.fx / z[valid] + intr.cx
        pixels[valid, 1] = points_camera[valid, 1] * intr.fy / z[valid] + intr.cy
        return pixels

    def _orient_grid_by_image(self, corners_cloud, corners_camera, corner_pixels):
        left_x = np.nanmean(corner_pixels[:, 0, 0])
        right_x = np.nanmean(corner_pixels[:, -1, 0])
        top_y = np.nanmean(corner_pixels[0, :, 1])
        bottom_y = np.nanmean(corner_pixels[-1, :, 1])

        if right_x < left_x:
            corners_cloud = corners_cloud[:, ::-1, :]
            corners_camera = corners_camera[:, ::-1, :]
            corner_pixels = corner_pixels[:, ::-1, :]
        if bottom_y < top_y:
            corners_cloud = corners_cloud[::-1, :, :]
            corners_camera = corners_camera[::-1, :, :]
            corner_pixels = corner_pixels[::-1, :, :]
        return corners_cloud, corners_camera, corner_pixels

    def _classify_cells(self, image: np.ndarray, corners_camera: np.ndarray, corner_pixels: np.ndarray):
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        red1 = cv2.inRange(hsv, np.asarray([0, 70, 50]), np.asarray([10, 255, 255]))
        red2 = cv2.inRange(hsv, np.asarray([160, 70, 50]), np.asarray([180, 255, 255]))
        red_mask = cv2.bitwise_or(red1, red2)
        blue_mask = cv2.inRange(hsv, np.asarray([100, 70, 50]), np.asarray([130, 255, 255]))

        cells = []
        occupied_mask = 0
        red_bits = 0
        blue_bits = 0
        can_push_mask = 0

        for row in range(3):
            for col in range(3):
                idx = row * 3 + col
                poly = np.asarray([
                    corner_pixels[row, col],
                    corner_pixels[row, col + 1],
                    corner_pixels[row + 1, col + 1],
                    corner_pixels[row + 1, col],
                ], dtype=np.float32)

                center_px = np.nanmean(poly, axis=0)
                center_cam = np.mean([
                    corners_camera[row, col],
                    corners_camera[row, col + 1],
                    corners_camera[row + 1, col + 1],
                    corners_camera[row + 1, col],
                ], axis=0)

                valid_polygon = np.isfinite(poly).all()
                side = "UNKNOWN"
                occupied = False
                can_push = False
                red_ratio = 0.0
                blue_ratio = 0.0
                area_px = 0

                if valid_polygon:
                    sample_poly = center_px + (poly - center_px) * self.cell_sample_scale
                    mask = np.zeros(image.shape[:2], dtype=np.uint8)
                    cv2.fillConvexPoly(mask, np.round(sample_poly).astype(np.int32), 255)
                    area_px = int(cv2.countNonZero(mask))
                    if area_px >= self.min_cell_area_px:
                        red_count = int(cv2.countNonZero(cv2.bitwise_and(red_mask, red_mask, mask=mask)))
                        blue_count = int(cv2.countNonZero(cv2.bitwise_and(blue_mask, blue_mask, mask=mask)))
                        red_ratio = red_count / area_px
                        blue_ratio = blue_count / area_px

                        red_ok = (
                            red_ratio >= self.color_min_ratio and
                            red_ratio >= blue_ratio * self.color_dominance_ratio
                        )
                        blue_ok = (
                            blue_ratio >= self.color_min_ratio and
                            blue_ratio >= red_ratio * self.color_dominance_ratio
                        )
                        if red_ok:
                            side = "RED"
                            red_bits |= 1 << idx
                        elif blue_ok:
                            side = "BLUE"
                            blue_bits |= 1 << idx

                        occupied = side in ("RED", "BLUE")
                        if occupied:
                            occupied_mask |= 1 << idx

                        if self.can_push_policy == "empty":
                            can_push = not occupied
                        else:
                            can_push = occupied
                        if can_push:
                            can_push_mask |= 1 << idx

                cells.append({
                    "index": idx,
                    "row": row,
                    "col": col,
                    "occupied": occupied,
                    "side": side,
                    "can_push": can_push,
                    "red_ratio": round(float(red_ratio), 4),
                    "blue_ratio": round(float(blue_ratio), 4),
                    "area_px": area_px,
                    "center_camera": np.round(center_cam, 4).tolist(),
                    "center_image": np.round(center_px, 1).tolist(),
                })

        masks = {
            "occupied_mask": occupied_mask,
            "red_mask": red_bits,
            "blue_mask": blue_bits,
            "can_push_mask": can_push_mask,
        }
        return cells, masks

    def _quality_score(self, roi_count: int, inlier_count: int, valid_projection: bool, cells: list[dict]) -> int:
        inlier_score = min(1.0, inlier_count / max(float(self.min_plane_inliers * 3), 1.0))
        roi_score = min(1.0, roi_count / max(float(self.min_roi_points * 3), 1.0))
        projected_cells = sum(1 for cell in cells if cell["area_px"] >= self.min_cell_area_px)
        projection_score = projected_cells / 9.0 if valid_projection else 0.0
        score = 100.0 * (0.45 * inlier_score + 0.20 * roi_score + 0.35 * projection_score)
        return int(np.clip(round(score), 0, 100))

    def _image_msg_to_bgr(self, msg: Image) -> Optional[np.ndarray]:
        if msg.encoding not in ("bgr8", "rgb8", "mono8"):
            self.get_logger().warn(
                f"unsupported image encoding: {msg.encoding}",
                throttle_duration_sec=2.0,
            )
            return None

        channels = 1 if msg.encoding == "mono8" else 3
        arr = np.frombuffer(msg.data, dtype=np.uint8)
        if msg.step == 0 or msg.height == 0:
            return None
        row_bytes = int(msg.step)
        needed = row_bytes * int(msg.height)
        if arr.size < needed:
            return None
        arr = arr[:needed].reshape((int(msg.height), row_bytes))
        arr = arr[:, : int(msg.width) * channels]
        image = arr.reshape((int(msg.height), int(msg.width), channels)).copy()
        if msg.encoding == "rgb8":
            image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
        elif msg.encoding == "mono8":
            image = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
        return image

    def _publish_debug_image(
        self,
        image: np.ndarray,
        corner_pixels: np.ndarray,
        cells: list[dict],
        result: dict,
    ) -> None:
        debug = image.copy()
        if np.isfinite(corner_pixels).all():
            for row in range(4):
                pts = np.round(corner_pixels[row]).astype(np.int32)
                cv2.polylines(debug, [pts], isClosed=False, color=(0, 255, 255), thickness=2)
            for col in range(4):
                pts = np.round(corner_pixels[:, col]).astype(np.int32)
                cv2.polylines(debug, [pts], isClosed=False, color=(0, 255, 255), thickness=2)

            for row in range(4):
                for col in range(4):
                    u, v = corner_pixels[row, col]
                    if math.isfinite(float(u)) and math.isfinite(float(v)):
                        cv2.circle(debug, (int(round(u)), int(round(v))), 4, (0, 255, 0), -1)

        for cell in cells:
            center = cell["center_image"]
            if not np.isfinite(center).all():
                continue
            color = (80, 80, 80)
            if cell["side"] == "RED":
                color = (0, 0, 255)
            elif cell["side"] == "BLUE":
                color = (255, 0, 0)
            label = f"{cell['index']} {cell['side'][0]}"
            cv2.putText(
                debug,
                label,
                (int(center[0]) - 16, int(center[1]) + 5),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.45,
                color,
                1,
                cv2.LINE_AA,
            )

        cv2.putText(
            debug,
            f"q={result['quality']} occ={result['occupied_mask']:09b} push={result['can_push_mask']:09b}",
            (10, 24),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            (255, 255, 255),
            1,
            cv2.LINE_AA,
        )

        if self.debug_view:
            cv2.imshow("Grid KFS", debug)
            cv2.waitKey(1)

        if self.debug_image_pub is not None:
            msg = Image()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = self.camera_frame
            msg.height = debug.shape[0]
            msg.width = debug.shape[1]
            msg.encoding = "bgr8"
            msg.is_bigendian = False
            msg.step = debug.shape[1] * 3
            msg.data = debug.tobytes()
            self.debug_image_pub.publish(msg)

    def _result_failure(self, reason: str, cloud_frame: str = "") -> dict:
        return {
            "stamp": self.get_clock().now().nanoseconds,
            "grid_detected": False,
            "failure_reason": reason,
            "source_frame": cloud_frame,
            "camera_frame": self.camera_frame,
            "rows": 3,
            "cols": 3,
            "quality": 0,
            "occupied_mask": 0,
            "red_mask": 0,
            "blue_mask": 0,
            "can_push_mask": 0,
            "corners_camera": [],
            "corners_image": [],
            "cells": [],
        }

    def _publish_failure(self, reason: str) -> None:
        msg = String(data=json.dumps(self._result_failure(reason), ensure_ascii=False))
        self.info_pub.publish(msg)

    def destroy_node(self):
        if self.color_source is not None:
            self.color_source.stop()
        if self.debug_view:
            try:
                cv2.destroyWindow("Grid KFS")
            except cv2.error:
                pass
        super().destroy_node()


def main():
    rclpy.init()
    node = None
    try:
        node = GridKfsNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
