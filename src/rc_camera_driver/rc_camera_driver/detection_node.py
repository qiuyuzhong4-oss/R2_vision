#!/usr/bin/env python3
"""
detection_node.py — 主进程: 双相机YOLO推理 + TF坐标变换 + 结果发布

功能:
  1. 打开两台D435相机, 分别进行YOLO推理 (kfs.pt + gan.pt)
  2. 通过TF2将相机坐标系下的3D坐标变换到世界坐标系(map)
  3. 发布检测结果到 ROS2话题:
       /detected_objects      — PoseStamped (世界坐标)
       /detected_objects_info — String/JSON (类别、置信度、颜色)
  4. 串口节点订阅后, 统一通过串口发送给MCU

数据流:
  D435相机 → YOLO推理 → 相机3D坐标 → TF变换 → 世界坐标 → ROS2话题
                                                              ↓
                                        serial_driver → MCU

与原有代码的差异:
  - 支持双相机 (camera1=云台, camera2=吸盘杆舵机上方)
  - 增加ROS2 TF坐标变换
  - 不直接操作串口, 改为发布ROS2话题
  - 导航系统统一负责串口通信

依赖:
  - calibration_node 已启动 (提供 camera1/2 → map 的 TF 变换链)
  - 导航系统已启动 (提供 map 帧)
"""

# 设置 librealsense2 库路径 (必须在导入 pyrealsense2 之前)
import os
librealsense_path = '/opt/ros/humble/lib/x86_64-linux-gnu'
if os.path.exists(librealsense_path):
    os.environ['LD_LIBRARY_PATH'] = librealsense_path + ':' + os.environ.get('LD_LIBRARY_PATH', '')

import time
import math
import threading
import json

import numpy as np
import cv2
import pyrealsense2 as rs
from ultralytics import YOLO

import rclpy
from rclpy.node import Node
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String

from tf2_ros import Buffer, TransformListener
from tf2_geometry_msgs import PointStamped
from rclpy.duration import Duration

import yaml


def default_model_dir():
    """Return package-local model directory, with source-tree fallback."""
    try:
        return os.path.join(get_package_share_directory('rc_camera_driver'), 'models')
    except (PackageNotFoundError, LookupError):
        return os.path.join(os.path.dirname(os.path.dirname(__file__)), 'models')


# ==================== 单相机管理器 ====================

class SingleCamera:
    """管理单个D435相机: 采集 + YOLO推理 + 3D坐标计算"""

    def __init__(self, serial_number, camera_name, model_paths, intrinsics=None):
        """
        Args:
            serial_number: D435序列号 (用于区分多相机)
            camera_name: 相机名称 (如 'camera1')
            model_paths: {'kfs': '/path/kfs.pt', 'weapon': '/path/gan.pt'}
        """
        self.camera_name = camera_name
        self.serial_number = serial_number

        # YOLO模型
        self.kfs_model = YOLO(model_paths['kfs'])
        self.weapon_model = YOLO(model_paths['weapon'])

        # 相机初始化 (降低分辨率和FPS减少延迟)
        self.pipeline = rs.pipeline()
        self.config = rs.config()
        if serial_number:
            self.config.enable_device(serial_number)
        # 相机配置
        self.config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
        self.config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)

        profile = self.pipeline.start(self.config)
        self.intrinsics = profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
        self.align = rs.align(rs.stream.color)

        # 预热：不把超时当成致命错误，避免一台相机异常拖垮整个节点
        warmup_ok = False
        for _ in range(30):
            try:
                frames = self.pipeline.wait_for_frames(timeout_ms=2000)
                self.align.process(frames)
                warmup_ok = True
                break
            except Exception:
                time.sleep(0.1)
        if not warmup_ok:
            print(f"[{camera_name}] 预热阶段未收到帧，继续启动并等待后台线程补帧")

        # 帧缓存
        self.color_frame = None
        self.depth_frame = None
        self.frame_lock = threading.Lock()
        self.running = True

        # 推理结果缓存
        self.result_frame = None
        self.result_lock = threading.Lock()

        # 检测结果 (最新一帧)
        self.latest_detections = []  # [{class_name, cam_xyz, conf, side}, ...]

        # 深度稳态过滤：先做局部中值，再对同一区域的突变做时间去抖
        self.depth_patch_radius_px = 2
        self.depth_spatial_tolerance_mm = 80.0
        self.depth_spatial_tolerance_ratio = 0.08
        self.depth_state_cell_px = 24
        self.depth_jump_min_mm = 120.0
        self.depth_jump_ratio = 0.18
        self.depth_state_timeout_sec = 0.5
        self.depth_pending_confirm_frames = 2
        self.depth_smooth_keep_ratio = 0.65
        self.depth_filter_states = {}

        # 抓帧线程
        self.grab_thread = threading.Thread(target=self._grab_frames, daemon=True)
        self.grab_thread.start()

        print(f"[{camera_name}] 相机初始化完成, 内参: fx={self.intrinsics.fx:.1f}, fy={self.intrinsics.fy:.1f}")

    def _grab_frames(self):
        """后台线程: 持续抓取帧（使用poll丢弃旧帧，减少延迟）"""
        while self.running:
            try:
                # 使用 poll_for_frames 丢弃旧帧，获取最新帧
                # 这样可以减少 RealSense pipeline 队列延迟
                last_ok = False
                for _ in range(5):
                    frames = self.pipeline.poll_for_frames()
                    if not frames:
                        break
                    try:
                        frames = self.align.process(frames)
                        color = frames.get_color_frame()
                        depth = frames.get_depth_frame()
                        if color and depth:
                            with self.frame_lock:
                                self.color_frame = np.asanyarray(color.get_data())
                                self.depth_frame = np.asanyarray(depth.get_data())
                            last_ok = True
                    except Exception:
                        continue

                if not last_ok:
                    # 队列为空，短暂等待
                    time.sleep(0.001)
            except Exception as e:
                print(f"[{self.camera_name}] 抓帧异常: {e}")
                time.sleep(0.1)

    def get_frames(self):
        """获取最新帧 (线程安全)"""
        with self.frame_lock:
            if self.color_frame is None or self.depth_frame is None:
                return None, None
            return self.color_frame.copy(), self.depth_frame.copy()

    def _sample_depth_mm(self, x, y, depth_image):
        """在中心像素附近取稳健深度，过滤局部离群值。"""
        x, y = int(x), int(y)
        h, w = depth_image.shape
        if not (0 <= x < w and 0 <= y < h):
            return None

        r = self.depth_patch_radius_px
        x1 = max(0, x - r)
        x2 = min(w, x + r + 1)
        y1 = max(0, y - r)
        y2 = min(h, y + r + 1)

        patch = depth_image[y1:y2, x1:x2].reshape(-1).astype(np.float32)
        patch = patch[patch > 0]
        if patch.size == 0:
            return None

        median_mm = float(np.median(patch))
        tolerance_mm = max(
            self.depth_spatial_tolerance_mm,
            median_mm * self.depth_spatial_tolerance_ratio,
        )
        patch = patch[np.abs(patch - median_mm) <= tolerance_mm]
        if patch.size == 0:
            return None
        return float(np.median(patch))

    def _depth_state_key(self, x, y):
        return (int(x) // self.depth_state_cell_px, int(y) // self.depth_state_cell_px)

    def _filter_depth_jump(self, x, y, depth_mm):
        """
        过滤同一区域内单帧突变深度。

        新深度如果相对稳态值突然变大/变小，需要连续两帧一致才切换。
        """
        now = time.time()
        key = self._depth_state_key(x, y)
        state = self.depth_filter_states.get(key)

        if state is None or (now - state['last_time']) > self.depth_state_timeout_sec:
            self.depth_filter_states[key] = {
                'stable_mm': float(depth_mm),
                'pending_mm': None,
                'pending_count': 0,
                'last_time': now,
            }
            return float(depth_mm)

        stable_mm = float(state['stable_mm'])
        jump_tol_mm = max(self.depth_jump_min_mm, stable_mm * self.depth_jump_ratio)

        if abs(depth_mm - stable_mm) <= jump_tol_mm:
            state['stable_mm'] = (
                stable_mm * self.depth_smooth_keep_ratio +
                float(depth_mm) * (1.0 - self.depth_smooth_keep_ratio)
            )
            state['pending_mm'] = None
            state['pending_count'] = 0
            state['last_time'] = now
            return float(state['stable_mm'])

        pending_mm = state.get('pending_mm')
        if pending_mm is not None and abs(depth_mm - pending_mm) <= jump_tol_mm:
            state['pending_mm'] = 0.5 * float(pending_mm) + 0.5 * float(depth_mm)
            state['pending_count'] += 1
        else:
            state['pending_mm'] = float(depth_mm)
            state['pending_count'] = 1

        state['last_time'] = now
        if state['pending_count'] >= self.depth_pending_confirm_frames:
            state['stable_mm'] = float(state['pending_mm'])
            state['pending_mm'] = None
            state['pending_count'] = 0
            return float(state['stable_mm'])

        return stable_mm

    def calculate_3d(self, x, y, depth_image):
        """像素坐标 → 相机3D坐标 (米)"""
        x, y = int(x), int(y)
        depth_mm = self._sample_depth_mm(x, y, depth_image)
        if depth_mm is None:
            return None
        depth_mm = self._filter_depth_jump(x, y, depth_mm)

        Z = depth_mm * 0.001  # mm → m
        if Z <= 0.01 or Z > 6.0:
            return None

        fx, fy = self.intrinsics.fx, self.intrinsics.fy
        cx, cy = self.intrinsics.ppx, self.intrinsics.ppy
        X = (x - cx) * Z / fx
        Y = (y - cy) * Z / fy
        return (X, Y, Z)

    def detect_color_side(self, roi_bgr):
        """通过HSV判断红/蓝方"""
        if roi_bgr is None or roi_bgr.size == 0:
            return "UNKNOWN"
        hsv = cv2.cvtColor(roi_bgr, cv2.COLOR_BGR2HSV)

        mask_red1 = cv2.inRange(hsv, np.array([0, 70, 50]), np.array([10, 255, 255]))
        mask_red2 = cv2.inRange(hsv, np.array([160, 70, 50]), np.array([180, 255, 255]))
        mask_red = mask_red1 + mask_red2

        mask_blue = cv2.inRange(hsv, np.array([100, 70, 50]), np.array([130, 255, 255]))

        total = roi_bgr.shape[0] * roi_bgr.shape[1]
        if total == 0:
            return "UNKNOWN"
        red_ratio = cv2.countNonZero(mask_red) / total
        blue_ratio = cv2.countNonZero(mask_blue) / total

        if red_ratio > 0.05 and red_ratio > blue_ratio:
            return "RED"
        elif blue_ratio > 0.05 and blue_ratio > red_ratio:
            return "BLUE"
        return "UNKNOWN"

    def run_inference(self, color_image, depth_image):
        """
        执行YOLO推理, 返回检测结果列表
        
        Returns:
            detections: [{'class': 'R2_KFS'|'WEAPON', 'cam_xyz': (x,y,z),
                          'center': (cx,cy), 'conf': 0.95, 'side': 'RED'|'BLUE', 
                          'box': (x1,y1,x2,y2)}, ...]
            annotated_image: 标注后的图像
        """
        h, w = color_image.shape[:2]
        small = cv2.resize(color_image, (320, 320))
        scale_x, scale_y = w / 320.0, h / 320.0

        detections = []
        output = color_image.copy()

        # ----- KFS 模型推理 -----
        kfs_results = self.kfs_model(small)
        for result in kfs_results:
            for box, conf, cls_id in zip(result.boxes.xyxy, result.boxes.conf, result.boxes.cls):
                cls_id = int(cls_id)
                conf = float(conf)

                # 解析类别
                if 1 <= cls_id <= 15:
                    det_type, action = 'R2_KFS', 'GRAB'
                elif cls_id == 0 or 16 <= cls_id <= 30:
                    det_type, action = 'FAKE_KFS', 'AVOID'
                else:
                    continue

                # 恢复到原始分辨率
                x1 = int(box[0] * scale_x)
                y1 = int(box[1] * scale_y)
                x2 = int(box[2] * scale_x)
                y2 = int(box[3] * scale_y)
                cx, cy = (x1 + x2) // 2, (y1 + y2) // 2

                # 红蓝识别
                y1c = max(0, y1); y2c = min(h, y2)
                x1c = max(0, x1); x2c = min(w, x2)
                roi = color_image[y1c:y2c, x1c:x2c]
                side = self.detect_color_side(roi) if det_type == 'R2_KFS' else 'UNKNOWN'

                # 3D坐标
                cam_xyz = self.calculate_3d(cx, cy, depth_image)

                detections.append({
                    'class': det_type,
                    'action': action,
                    'cam_xyz': cam_xyz,
                    'center': (cx, cy),
                    'conf': conf,
                    'side': side,
                    'box': (x1, y1, x2, y2)
                })

                # 绘制
                color_map = {'RED': (0, 0, 255), 'BLUE': (255, 0, 0), 'UNKNOWN': (0, 255, 0)}
                cv2.rectangle(output, (x1, y1), (x2, y2), color_map.get(side, (0, 255, 255)), 2)
                label = f"KFS {det_type} [{side}] {conf:.2f}"
                cv2.putText(output, label, (x1, y1 - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
                if cam_xyz:
                    cv2.putText(output, f"Z:{cam_xyz[2]:.2f}m", (x1, y1 - 25),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.4, (200, 200, 200), 1)

        # ----- 武器头模型推理 -----
        weapon_results = self.weapon_model(small)
        for result in weapon_results:
            for box, conf, cls_id in zip(result.boxes.xyxy, result.boxes.conf, result.boxes.cls):
                conf = float(conf)
                if conf < 0.5 or int(cls_id) != 0:
                    continue

                x1 = int(box[0] * scale_x)
                y1 = int(box[1] * scale_y)
                x2 = int(box[2] * scale_x)
                y2 = int(box[3] * scale_y)
                cx, cy = (x1 + x2) // 2, (y1 + y2) // 2

                cam_xyz = self.calculate_3d(cx, cy, depth_image)

                detections.append({
                    'class': 'WEAPON',
                    'action': 'TRACK',
                    'cam_xyz': cam_xyz,
                    'center': (cx, cy),
                    'conf': conf,
                    'side': 'UNKNOWN',
                    'box': (x1, y1, x2, y2)
                })

                cv2.rectangle(output, (x1, y1), (x2, y2), (255, 255, 0), 2)
                label = f"WEAPON {conf:.2f}"
                cv2.putText(output, label, (x1, y1 - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 1)
                if cam_xyz:
                    cv2.putText(output, f"Z:{cam_xyz[2]:.2f}m", (x1, y1 - 25),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.4, (200, 200, 200), 1)

        with self.result_lock:
            self.result_frame = output
            self.latest_detections = detections

        return detections, output

    def stop(self):
        """停止相机"""
        self.running = False
        if hasattr(self, 'grab_thread') and self.grab_thread.is_alive():
            self.grab_thread.join(timeout=2.0)
        self.pipeline.stop()




# ==================== 主检测节点 ====================

class DetectionNode(Node):
    """主进程节点: 双相机YOLO检测 + TF变换 + ROS2话题发布

    发布话题:
      /detected_objects      — PoseStamped (世界坐标, 最高优先级目标)
      /detected_objects_info — String (JSON格式: 所有检测结果详情)
    """

    def __init__(self):
        super().__init__('detection_node')

        # ======== 模型路径 (ROS参数可配置) ========
        self.declare_parameter('model_dir', default_model_dir())
        model_dir = self.get_parameter('model_dir').get_parameter_value().string_value
        model_paths = {
            'kfs': os.path.join(model_dir, 'kfs_openvino_model'),
            'weapon': os.path.join(model_dir, 'gan_openvino_model')
        }

        # ======== 从 hand_eye_params.yaml 读取相机序列号 ========
        # camera1 = 云台相机, camera2 = 吸盘杆相机
        config_dir = os.path.join(get_package_share_directory('rc_camera_driver'), 'config')
        handeye_cfg = yaml.safe_load(open(os.path.join(config_dir, 'hand_eye_params.yaml')))
        camera1_serial = handeye_cfg.get('camera_serial', {}).get('camera1', '')
        camera2_serial = handeye_cfg.get('camera_serial', {}).get('camera2', '')

        # ======== 初始化双相机 ========
        ctx = rs.context()
        devices = ctx.query_devices()
        all_serials = [d.get_info(rs.camera_info.serial_number) for d in devices]
        print(f"检测到 {len(all_serials)} 台RealSense相机: {all_serials}")
        print(f"camera1 (云台相机) 序列号: {camera1_serial if camera1_serial else '未配置'}")
        print(f"camera2 (吸盘杆相机) 序列号: {camera2_serial if camera2_serial else '未配置'}")

        self.camera1 = None
        self.camera2 = None

        # 分配云台相机 (camera1)
        cam1_sn = camera1_serial if camera1_serial else (all_serials[0] if len(all_serials) > 0 else None)
        if cam1_sn:
            try:
                self.camera1 = SingleCamera(cam1_sn, 'camera1', model_paths)
                self.get_logger().info(f'camera1 (云台相机) 初始化成功: {cam1_sn}')
            except Exception as exc:
                self.get_logger().error(f'camera1 初始化失败: {exc}')
                self.camera1 = None

        # 两台相机分时初始化，避免USB带宽冲突
        time.sleep(0.5)

        # 分配吸盘杆相机 (camera2)
        cam2_sn = camera2_serial if camera2_serial else (all_serials[1] if len(all_serials) > 1 else None)
        if cam2_sn:
            try:
                self.camera2 = SingleCamera(cam2_sn, 'camera2', model_paths)
                self.get_logger().info(f'camera2 (吸盘杆相机) 初始化成功: {cam2_sn}')
            except Exception as exc:
                self.get_logger().warn(f'camera2 初始化失败（可能未连接）: {exc}')
                self.camera2 = None
        else:
            self.get_logger().warn('camera2 未配置或无可用相机')
            self.camera2 = None

        if self.camera1 is None and self.camera2 is None:
            self.get_logger().error('未检测到任何RealSense相机!')
            raise RuntimeError('No cameras found')

        self.get_logger().info(f'相机初始化完成: camera1=({"已连接" if self.camera1 else "未连接"}), camera2=({"已连接" if self.camera2 else "未连接"})')

        # ======== TF变换器 ========
        self.world_frame = 'map'
        self.tf_timeout = Duration(seconds=2.0)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # ======== 检测结果发布者 ========
        # /detected_objects: 最高优先级目标的世界坐标
        self.detection_pose_pub = self.create_publisher(
            PoseStamped, '/detected_objects', 10)
        # /detected_objects_info: 所有检测结果的JSON详情
        self.detection_info_pub = self.create_publisher(
            String, '/detected_objects_info', 10)

        # ======== 推理控制 ========
        self.infer_interval = 1.0 / 30.0  # ~30 fps
        self.last_infer_time = 0
        self.image_center = (320.0, 240.0)
        self.kfs_cluster_distance_m = 0.10
        self.clusterable_classes = {'R2_KFS', 'FAKE_KFS'}

        # ======== 主循环定时器 ========
        self.main_timer = self.create_timer(0.03, self._main_loop)  # ~30Hz

        self.get_logger().info('=' * 50)
        self.get_logger().info('检测节点已启动')
        self.get_logger().info(f'  相机1: {"已连接" if self.camera1 else "未连接"}')
        self.get_logger().info(f'  相机2: {"已连接" if self.camera2 else "未连接"}')
        self.get_logger().info(f'  TF目标帧: map')
        self.get_logger().info(f'  发布话题: /detected_objects (PoseStamped)')
        self.get_logger().info(f'  发布话题: /detected_objects_info (JSON)')
        self.get_logger().info(f'  → rc_serial_driver订阅后转串口发送MCU')
        self.get_logger().info('=' * 50)

    def _cam_to_world(self, x, y, z, camera_frame):
        try:
            pt = PointStamped()
            pt.header.frame_id = camera_frame
            pt.header.stamp = self.get_clock().now().to_msg()
            pt.point.x, pt.point.y, pt.point.z = float(x), float(y), float(z)
            out = self.tf_buffer.transform(pt, self.world_frame, timeout=self.tf_timeout)
            return (out.point.x, out.point.y, out.point.z)
        except Exception as e:
            self.get_logger().warn(
                f'TF变换失败 [{camera_frame}→{self.world_frame}]: {e}',
                throttle_duration_sec=2.0)
            return None

    def _center_distance_px(self, detection):
        center = detection.get('center')
        if center is None:
            return float('inf')
        return math.hypot(center[0] - self.image_center[0], center[1] - self.image_center[1])

    def _world_distance(self, xyz_a, xyz_b):
        return math.sqrt(
            (xyz_a[0] - xyz_b[0]) ** 2 +
            (xyz_a[1] - xyz_b[1]) ** 2 +
            (xyz_a[2] - xyz_b[2]) ** 2
        )

    def _candidate_rank_key(self, detection):
        depth_valid = 1 if detection.get('cam_xyz') is not None else 0
        return (
            depth_valid,
            float(detection.get('conf', 0.0)),
            -self._center_distance_px(detection),
        )

    def _publish_rank_key(self, detection):
        priority_order = {'R2_KFS': 3, 'WEAPON': 2, 'FAKE_KFS': 1}
        world_valid = 1 if detection.get('world_xyz') is not None else 0
        return (
            priority_order.get(detection.get('class'), 0),
            world_valid,
            *self._candidate_rank_key(detection),
        )

    def _cluster_kfs_detections(self, detections):
        clusterable_indices = [
            idx for idx, det in enumerate(detections)
            if det.get('class') in self.clusterable_classes and det.get('world_xyz') is not None
        ]
        if not clusterable_indices:
            return sorted(detections, key=self._publish_rank_key, reverse=True)

        visited = set()
        clustered_indices = set()
        merged_detections = []

        for idx in clusterable_indices:
            if idx in visited:
                continue

            stack = [idx]
            visited.add(idx)
            cluster_indices = []

            while stack:
                current_idx = stack.pop()
                cluster_indices.append(current_idx)
                current_det = detections[current_idx]
                current_xyz = current_det['world_xyz']

                for other_idx in clusterable_indices:
                    if other_idx in visited:
                        continue
                    other_det = detections[other_idx]
                    if other_det.get('class') != current_det.get('class'):
                        continue
                    if self._world_distance(current_xyz, other_det['world_xyz']) <= self.kfs_cluster_distance_m:
                        visited.add(other_idx)
                        stack.append(other_idx)

            representative = dict(
                max(
                    (detections[i] for i in cluster_indices),
                    key=self._candidate_rank_key,
                )
            )
            representative['merged_faces'] = len(cluster_indices)
            merged_detections.append(representative)
            clustered_indices.update(cluster_indices)

        for idx, det in enumerate(detections):
            if idx not in clustered_indices:
                merged_detections.append(det)

        return sorted(merged_detections, key=self._publish_rank_key, reverse=True)

    def _main_loop(self):
        """主循环: 推理 + TF变换 + ROS2发布 + 显示"""

        if time.time() - self.last_infer_time < self.infer_interval:
            return
        self.last_infer_time = time.time()

        all_detections = []

        # --- 处理相机1 ---
        if self.camera1:
            color, depth = self.camera1.get_frames()
            if color is not None and depth is not None:
                dets, annotated = self.camera1.run_inference(color, depth)
                for d in dets:
                    if d.get('cam_xyz'):
                        world_xyz = self._cam_to_world(
                            *d['cam_xyz'], camera_frame='camera1')
                        d['world_xyz'] = world_xyz
                    else:
                        d['world_xyz'] = None
                    d['camera'] = 'camera1'
                all_detections.extend(dets)
                cv2.imshow('Camera1 - End Effector', annotated)

        # --- 处理相机2 ---
        if self.camera2:
            color, depth = self.camera2.get_frames()
            if color is not None and depth is not None:
                dets, annotated = self.camera2.run_inference(color, depth)
                for d in dets:
                    if d.get('cam_xyz'):
                        world_xyz = self._cam_to_world(
                            *d['cam_xyz'], camera_frame='camera2')
                        d['world_xyz'] = world_xyz
                    else:
                        d['world_xyz'] = None
                    d['camera'] = 'camera2'
                all_detections.extend(dets)
                cv2.imshow('Camera2 - Suction Cup', annotated)

        # --- 发布检测结果到ROS2 (导航系统订阅后统一发串口) ---
        if all_detections:
            self._publish_detections(all_detections)

        cv2.waitKey(1)

    def _publish_detections(self, detections):
        """
        发布检测结果到ROS2话题
        
        /detected_objects: 最高优先级目标的世界坐标 (PoseStamped)
        /detected_objects_info: 所有检测结果的JSON详情 (String)
        """
        detections = self._cluster_kfs_detections(detections)
        best = next((d for d in detections if d.get('world_xyz') is not None), None)

        # 发布最高优先级目标的世界坐标
        if best:
            msg = PoseStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'map'
            wx, wy, wz = best['world_xyz']
            msg.pose.position.x = wx
            msg.pose.position.y = wy
            msg.pose.position.z = wz
            msg.pose.orientation.w = 1.0
            self.detection_pose_pub.publish(msg)

        # 发布所有检测结果的JSON详情
        info_list = []
        for d in detections:
            wxyz = d.get('world_xyz')
            info_list.append({
                'class': d['class'],
                'action': d.get('action', 'UNKNOWN'),
                'confidence': round(float(d['conf']), 3),
                'side': d.get('side', 'UNKNOWN'),
                'camera': d.get('camera', 'unknown'),
                'merged_faces': int(d.get('merged_faces', 1)),
                'world_xyz': [round(float(wxyz[0]), 4),
                              round(float(wxyz[1]), 4),
                              round(float(wxyz[2]), 4)] if wxyz else None
            })

        info_msg = String()
        info_msg.data = json.dumps(info_list, ensure_ascii=False)
        self.detection_info_pub.publish(info_msg)

    def shutdown(self):
        """清理资源"""
        self.get_logger().info('正在关闭...')
        if self.camera1:
            self.camera1.stop()
        if self.camera2:
            self.camera2.stop()
        cv2.destroyAllWindows()


def main():
    rclpy.init()

    try:
        node = DetectionNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as e:
        print(f"致命错误: {e}")
    finally:
        if 'node' in locals():
            node.shutdown()
            node.destroy_node()
        rclpy.shutdown()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
