"""Intel RealSense D435 相机封装

支持单相机和多相机（双相机方案）：

  单相机使用:
    with IntelCamera() as cam:
        ok, frame = cam.read()

  双相机使用:
    with DualCamera() as dual:
        ok_front, frame_front = dual.front.read()
        ok_rear, frame_rear = dual.rear.read()

提供与 HKCamera 一致的接口：
  - read() / read_latest()
  - set_exposure(value) / set_gain(value)
  - 上下文管理器 (with ... as cam)
  - width / height 属性

额外能力：
  - get_depth_frame()  获取对齐后的深度帧
  - get_aligned_frames()  同时获取 color + depth
  - get_depth_at(x, y)  查询像素深度（米）
  - get_intrinsics()  返回 (camera_matrix, dist_coeffs)
"""

from __future__ import annotations

import numpy as np
import cv2
from typing import Optional, Dict, List

try:
    import pyrealsense2 as rs  # type: ignore
    _HAS_RS = True
except ImportError:
    _HAS_RS = False


class IntelCamera:
    """Intel RealSense D435 统一接口。

    使用示例::

        with IntelCamera() as cam:
            ok, frame = cam.read()
    """

    def __init__(
        self,
        device_index: int = 0,
        width: int = 1280,
        height: int = 720,
        fps: int = 30,
        enable_depth: bool = True,
        align_depth: bool = True,
        serial: Optional[str] = None,
    ):
        if not _HAS_RS:
            raise RuntimeError(
                "pyrealsense2 未安装，请执行: pip install pyrealsense2\n"
                "或参考 https://github.com/IntelRealSense/librealsense"
            )

        self._width = width
        self._height = height
        self._fps = fps
        self._enable_depth = enable_depth
        self._align_depth = align_depth
        self._pipeline = None
        self._config = None
        self._align = None
        self._profile = None
        self._opened = False
        self._serial = serial

        # 深度帧缓存（最近一次 read 时更新）
        self._last_depth_frame = None

        self._start(device_index)

    # ── 启动 / 停止 ──────────────────────────────────────────────────────

    def _start(self, device_index: int = 0):
        ctx = rs.context()
        devices = ctx.query_devices()

        if len(devices) == 0:
            raise RuntimeError("未检测到 RealSense 设备，请检查 USB 连接")

        # 如果指定了 serial，优先通过 serial 选择设备
        if self._serial:
            self._pipeline = rs.pipeline()
            self._config = rs.config()
            self._config.enable_device(self._serial)
            print(f"[IntelCamera] 使用设备序列号: {self._serial}")
        elif device_index < len(devices):
            serial = devices[device_index].get_info(rs.camera_info.serial_number)
            print(f"[IntelCamera] 使用设备索引 {device_index}: {serial}")
            self._pipeline = rs.pipeline()
            self._config = rs.config()
            self._config.enable_device(serial)
            self._serial = serial
        else:
            raise RuntimeError(
                f"设备索引 {device_index} 超出范围，当前共 {len(devices)} 台设备"
            )

        # 彩色流
        self._config.enable_stream(
            rs.stream.color, self._width, self._height, rs.format.bgr8, self._fps
        )

        # 深度流
        if self._enable_depth:
            self._config.enable_stream(
                rs.stream.depth, self._width, self._height, rs.format.z16, self._fps
            )

        self._profile = self._pipeline.start(self._config)

        # 对齐器：将深度帧对齐到彩色帧坐标系
        if self._enable_depth and self._align_depth:
            self._align = rs.align(rs.stream.color)

        # 读取实际分辨率
        color_profile = self._profile.get_stream(rs.stream.color)
        intr = color_profile.as_video_stream_profile().get_intrinsics()
        self._width = intr.width
        self._height = intr.height

        self._opened = True
        print(f"[IntelCamera] 已启动: {self._width}x{self._height}@{self._fps}fps"
              f"  depth={'ON' if self._enable_depth else 'OFF'}")

    # ── 属性 ──────────────────────────────────────────────────────────────

    @property
    def width(self) -> int:
        return self._width

    @property
    def height(self) -> int:
        return self._height

    @property
    def serial(self) -> str:
        return self._serial or ""

    def isOpened(self) -> bool:
        return self._opened

    # ── 读帧 ──────────────────────────────────────────────────────────────

    def read(self) -> tuple[bool, Optional[np.ndarray]]:
        """读取一帧彩色图像（BGR），同时缓存深度帧。"""
        if not self._opened:
            return False, None
        try:
            frames = self._pipeline.wait_for_frames(timeout_ms=5000)
            if self._align is not None:
                frames = self._align.process(frames)

            color_frame = frames.get_color_frame()
            if not color_frame:
                return False, None

            if self._enable_depth:
                self._last_depth_frame = frames.get_depth_frame()

            frame = np.asanyarray(color_frame.get_data())
            return True, frame
        except Exception as e:
            print(f"[IntelCamera] 读帧异常: {e}")
            return False, None

    def read_latest(self) -> tuple[bool, Optional[np.ndarray]]:
        """返回最新帧（丢弃管线缓冲区旧帧），降低延迟。

        RealSense pipeline 内部有帧队列，poll_for_frames 可非阻塞取帧。
        连续 poll 直到队列为空，返回最后一帧。
        """
        if not self._opened:
            return False, None

        last_ok, last_frame = False, None
        for _ in range(10):
            frameset = self._pipeline.poll_for_frames()
            if not frameset:
                break
            if self._align is not None:
                frameset = self._align.process(frameset)
            color = frameset.get_color_frame()
            if color:
                if self._enable_depth:
                    self._last_depth_frame = frameset.get_depth_frame()
                last_ok = True
                last_frame = np.asanyarray(color.get_data())

        if last_ok:
            return True, last_frame
        # 队列为空，阻塞等一帧
        return self.read()

    # ── 深度相关 ──────────────────────────────────────────────────────────

    def get_depth_frame(self):
        """返回最近一次 read/read_latest 时缓存的深度帧。"""
        return self._last_depth_frame

    def get_depth_at(self, x: int, y: int) -> float:
        """查询像素 (x, y) 处的深度值（单位：米）。无深度返回 0.0。"""
        if self._last_depth_frame is None:
            return 0.0
        return self._last_depth_frame.get_distance(int(x), int(y))

    def get_aligned_frames(self) -> tuple:
        """同时返回 (color_image, depth_image)。

        depth_image 为 uint16 ndarray（单位 mm 级别，具体取决于 depth_scale）。
        """
        if not self._opened:
            return None, None
        try:
            frames = self._pipeline.wait_for_frames(timeout_ms=5000)
            if self._align is not None:
                frames = self._align.process(frames)
            color_frame = frames.get_color_frame()
            depth_frame = frames.get_depth_frame()
            color_image = np.asanyarray(color_frame.get_data()) if color_frame else None
            depth_image = np.asanyarray(depth_frame.get_data()) if depth_frame else None
            self._last_depth_frame = depth_frame
            return color_image, depth_image
        except Exception:
            return None, None

    # ── 内参获取 ──────────────────────────────────────────────────────────

    def get_intrinsics(self) -> tuple[np.ndarray, np.ndarray]:
        """从 RealSense 设备读取彩色相机内参。

        Returns:
            (camera_matrix, dist_coeffs)  与 OpenCV 格式一致
        """
        color_stream = self._profile.get_stream(rs.stream.color)
        intr = color_stream.as_video_stream_profile().get_intrinsics()

        camera_matrix = np.array([
            [intr.fx, 0.0, intr.ppx],
            [0.0, intr.fy, intr.ppy],
            [0.0, 0.0, 1.0],
        ], dtype=np.float64)

        # RealSense 返回 Brown-Conrady 畸变系数 [k1, k2, p1, p2, k3]
        dist_coeffs = np.array(intr.coeffs[:5], dtype=np.float64).reshape(1, 5)

        return camera_matrix, dist_coeffs

    # ── 曝光 / 增益 ──────────────────────────────────────────────────────

    def set_exposure(self, value) -> bool:
        """设置手动曝光（微秒）。设置后自动关闭自动曝光。"""
        try:
            sensor = self._profile.get_device().first_color_sensor()
            sensor.set_option(rs.option.enable_auto_exposure, 0)
            sensor.set_option(rs.option.exposure, float(value))
            return True
        except Exception as e:
            print(f"[IntelCamera] 设置曝光失败: {e}")
            return False

    def set_gain(self, value) -> bool:
        """设置增益。"""
        try:
            sensor = self._profile.get_device().first_color_sensor()
            sensor.set_option(rs.option.gain, float(value))
            return True
        except Exception as e:
            print(f"[IntelCamera] 设置增益失败: {e}")
            return False

    def set_auto_exposure(self, enable: bool = True) -> bool:
        """开启/关闭自动曝光。"""
        try:
            sensor = self._profile.get_device().first_color_sensor()
            sensor.set_option(rs.option.enable_auto_exposure, 1 if enable else 0)
            return True
        except Exception as e:
            print(f"[IntelCamera] 设置自动曝光失败: {e}")
            return False

    # ── 释放 ──────────────────────────────────────────────────────────────

    def release(self):
        if self._opened:
            try:
                self._pipeline.stop()
            except Exception:
                pass
            self._opened = False
            self._last_depth_frame = None
            print("[IntelCamera] 已释放")

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.release()

    def __del__(self):
        self.release()


class DualCamera:
    """双 D435 相机管理器。

    支持前后或左右两个相机的同步管理。

    使用示例::

        with DualCamera() as dual:
            ok_front, frame_front = dual.front.read()
            ok_rear, frame_rear = dual.rear.read()

    属性:
        front: 前相机 (IntelCamera)
        rear: 后相机 (IntelCamera)
        serials: 两个相机的序列号字典
    """

    def __init__(
        self,
        front_serial: Optional[str] = None,
        rear_serial: Optional[str] = None,
        width: int = 1280,
        height: int = 720,
        fps: int = 30,
        enable_depth: bool = True,
    ):
        if not _HAS_RS:
            raise RuntimeError(
                "pyrealsense2 未安装，请执行: pip install pyrealsense2"
            )

        self._width = width
        self._height = height
        self._fps = fps
        self._enable_depth = enable_depth
        self._front_serial = front_serial
        self._rear_serial = rear_serial

        self._front: Optional[IntelCamera] = None
        self._rear: Optional[IntelCamera] = None
        self._opened = False

        self._start()

    def _start(self):
        # 列出所有可用设备
        ctx = rs.context()
        devices = ctx.query_devices()

        if len(devices) < 2:
            raise RuntimeError(
                f"双相机模式需要至少 2 台 RealSense 设备，当前仅检测到 {len(devices)} 台"
            )

        # 获取所有设备的序列号
        serials = [d.get_info(rs.camera_info.serial_number) for d in devices]
        print(f"[DualCamera] 检测到 {len(devices)} 台设备: {serials}")

        # 如果未指定序列号，按顺序使用前两个设备
        front_serial = self._front_serial or serials[0]
        rear_serial = self._rear_serial or serials[1]

        print(f"[DualCamera] 初始化前相机: {front_serial}")
        self._front = IntelCamera(
            serial=front_serial,
            width=self._width,
            height=self._height,
            fps=self._fps,
            enable_depth=self._enable_depth,
        )

        print(f"[DualCamera] 初始化后相机: {rear_serial}")
        self._rear = IntelCamera(
            serial=rear_serial,
            width=self._width,
            height=self._height,
            fps=self._fps,
            enable_depth=self._enable_depth,
        )

        self._opened = True
        print("[DualCamera] 双相机初始化完成")

    @property
    def front(self) -> IntelCamera:
        """前相机实例。"""
        if self._front is None:
            raise RuntimeError("前相机未初始化")
        return self._front

    @property
    def rear(self) -> IntelCamera:
        """后相机实例。"""
        if self._rear is None:
            raise RuntimeError("后相机未初始化")
        return self._rear

    @property
    def serials(self) -> Dict[str, str]:
        """返回相机序列号字典。"""
        return {
            "front": self._front.serial if self._front else "",
            "rear": self._rear.serial if self._rear else "",
        }

    def isOpened(self) -> bool:
        """检查两个相机是否都已打开。"""
        return (
            self._opened
            and self._front is not None
            and self._front.isOpened()
            and self._rear is not None
            and self._rear.isOpened()
        )

    def release(self):
        """释放两个相机资源。"""
        if self._front is not None:
            self._front.release()
            self._front = None
        if self._rear is not None:
            self._rear.release()
            self._rear = None
        self._opened = False
        print("[DualCamera] 已释放")

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.release()

    def __del__(self):
        self.release()


def list_devices() -> List[Dict[str, str]]:
    """列出所有连接的 RealSense 设备。

    Returns:
        设备信息列表，每项包含 serial, name, firmware 等
    """
    if not _HAS_RS:
        return []

    ctx = rs.context()
    devices = ctx.query_devices()
    result = []

    for d in devices:
        info = {
            "serial": d.get_info(rs.camera_info.serial_number),
            "name": d.get_info(rs.camera_info.name),
            "firmware": d.get_info(rs.camera_info.firmware_version),
            "product_id": d.get_info(rs.camera_info.product_id),
        }
        result.append(info)

    return result
