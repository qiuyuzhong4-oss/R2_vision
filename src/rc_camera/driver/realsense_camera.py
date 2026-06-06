#!/usr/bin/env python3
"""Low-load Intel RealSense D435 wrapper used by rc_camera_driver.

The camera node polls frames only when it is ready to process them. This keeps
USB/CPU load lower than a background grab thread when LiDAR and navigation are
running at the same time.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

import numpy as np

try:
    import pyrealsense2 as rs  # type: ignore
    HAS_REALSENSE = True
except ImportError:  # pragma: no cover - hardware/runtime dependency
    rs = None
    HAS_REALSENSE = False


@dataclass(frozen=True)
class CameraIntrinsics:
    fx: float
    fy: float
    cx: float
    cy: float
    width: int
    height: int


class RealSenseCamera:
    """Single D435 color+depth camera with latest-frame polling."""

    def __init__(
        self,
        serial: str = "",
        device_index: int = 0,
        width: int = 640,
        height: int = 480,
        fps: int = 15,
        enable_depth: bool = True,
        align_depth: bool = True,
        poll_attempts: int = 6,
        wait_ms: int = 100,
    ) -> None:
        if not HAS_REALSENSE:
            raise RuntimeError("pyrealsense2 is not installed or not importable")

        self.serial = serial
        self.device_index = int(device_index)
        self.width = int(width)
        self.height = int(height)
        self.fps = int(fps)
        self.enable_depth = bool(enable_depth)
        self.align_depth = bool(align_depth)
        self.poll_attempts = max(int(poll_attempts), 1)
        self.wait_ms = max(int(wait_ms), 1)

        self.pipeline = None
        self.config = None
        self.align = None
        self.profile = None
        self.intrinsics: Optional[CameraIntrinsics] = None
        self._last_depth_frame = None
        self._opened = False

        self._open()

    def _select_serial(self) -> str:
        ctx = rs.context()
        devices = ctx.query_devices()
        if len(devices) == 0:
            raise RuntimeError("no RealSense device detected")
        if self.serial:
            return self.serial
        if self.device_index >= len(devices):
            raise RuntimeError(
                f"camera index {self.device_index} out of range; "
                f"detected {len(devices)} device(s)"
            )
        return devices[self.device_index].get_info(rs.camera_info.serial_number)

    def _open(self) -> None:
        selected_serial = self._select_serial()
        self.pipeline = rs.pipeline()
        self.config = rs.config()
        self.config.enable_device(selected_serial)
        self.config.enable_stream(
            rs.stream.color, self.width, self.height, rs.format.bgr8, self.fps)
        if self.enable_depth:
            self.config.enable_stream(
                rs.stream.depth, self.width, self.height, rs.format.z16, self.fps)

        self.profile = self.pipeline.start(self.config)
        if self.enable_depth and self.align_depth:
            self.align = rs.align(rs.stream.color)

        color_stream = self.profile.get_stream(rs.stream.color).as_video_stream_profile()
        intr = color_stream.get_intrinsics()
        self.serial = selected_serial
        self.width = int(intr.width)
        self.height = int(intr.height)
        self.intrinsics = CameraIntrinsics(
            fx=float(intr.fx),
            fy=float(intr.fy),
            cx=float(intr.ppx),
            cy=float(intr.ppy),
            width=int(intr.width),
            height=int(intr.height),
        )
        self._opened = True

    @property
    def opened(self) -> bool:
        return self._opened

    def read_latest(self) -> tuple[Optional[np.ndarray], Optional[np.ndarray]]:
        """Return latest aligned color/depth images.

        The method first drains available frames with ``poll_for_frames``. If no
        fresh frame is queued, it waits briefly instead of blocking for seconds.
        """
        if not self._opened:
            return None, None

        color_image = None
        depth_image = None
        for _ in range(self.poll_attempts):
            frames = self.pipeline.poll_for_frames()
            if not frames:
                break
            color_image, depth_image = self._frames_to_images(frames)

        if color_image is not None:
            return color_image, depth_image

        try:
            frames = self.pipeline.wait_for_frames(timeout_ms=self.wait_ms)
            return self._frames_to_images(frames)
        except Exception:
            return None, None

    def _frames_to_images(self, frames) -> tuple[Optional[np.ndarray], Optional[np.ndarray]]:
        if self.align is not None:
            frames = self.align.process(frames)
        color_frame = frames.get_color_frame()
        depth_frame = frames.get_depth_frame() if self.enable_depth else None
        if not color_frame:
            return None, None
        color_image = np.asanyarray(color_frame.get_data())
        depth_image = None
        if self.enable_depth and depth_frame:
            self._last_depth_frame = depth_frame
            depth_image = np.asanyarray(depth_frame.get_data())
        return color_image, depth_image

    def set_auto_exposure(self, enable: bool) -> bool:
        try:
            sensor = self.profile.get_device().first_color_sensor()
            sensor.set_option(rs.option.enable_auto_exposure, 1 if enable else 0)
            return True
        except Exception:
            return False

    def set_exposure(self, exposure_us: float) -> bool:
        try:
            sensor = self.profile.get_device().first_color_sensor()
            sensor.set_option(rs.option.enable_auto_exposure, 0)
            sensor.set_option(rs.option.exposure, float(exposure_us))
            return True
        except Exception:
            return False

    def set_gain(self, gain: float) -> bool:
        try:
            sensor = self.profile.get_device().first_color_sensor()
            sensor.set_option(rs.option.gain, float(gain))
            return True
        except Exception:
            return False

    def close(self) -> None:
        if self._opened:
            try:
                self.pipeline.stop()
            except Exception:
                pass
            self._opened = False
            self._last_depth_frame = None


def list_realsense_devices() -> list[dict[str, str]]:
    if not HAS_REALSENSE:
        return []
    ctx = rs.context()
    devices = ctx.query_devices()
    result = []
    for dev in devices:
        result.append({
            "serial": dev.get_info(rs.camera_info.serial_number),
            "name": dev.get_info(rs.camera_info.name),
            "firmware": dev.get_info(rs.camera_info.firmware_version),
            "product_id": dev.get_info(rs.camera_info.product_id),
        })
    return result
