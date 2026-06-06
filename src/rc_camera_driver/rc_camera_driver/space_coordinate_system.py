"""Intel RealSense D435 空间坐标系工具。

对应 C++ 库 `src/rc_space_coordinates_system` 的 Python 轻量实现。

命名对照：
  - 工作区目录名：rc_space_coordinates_system
  - CMake/colcon 包名：space_coordinates_system
  - 当前 Python 模块：rc_camera_driver.space_coordinate_system

功能：
  - 实时采集深度+彩色帧，构建三维彩色点云
  - 像素坐标 ↔ 三维空间坐标互转（反投影 / 投影）
  - 空间区域查询（球形、AABB 长方体）
  - K 最近邻搜索
  - 相机坐标系 ↔ 自定义世界坐标系变换
  - 点云导出 PLY 文件
  - 交互式可视化：鼠标点击查询 3D 坐标

坐标系约定（与 RealSense 一致）：
  X → 右,  Y → 下,  Z → 前（远离相机）
  默认原点位于当前彩色相机光心，单位：米
  若调用 set_camera_to_world(T)，则可自定义世界坐标原点和朝向

使用方法：
  python -m rc_camera_driver.space_coordinate_system
  python -m rc_camera_driver.space_coordinate_system --export scene.ply
  python -m rc_camera_driver.space_coordinate_system --no_vis
"""

from __future__ import annotations

import argparse
import math
import struct
import time
from dataclasses import dataclass, field
from typing import Optional

import numpy as np
import cv2
from .intel_camera import IntelCamera


# ═══════════════════════════════════════════════════════════════════════
# 数据类型
# ═══════════════════════════════════════════════════════════════════════

@dataclass
class CameraIntrinsics:
    """相机内参"""
    fx: float = 0.0
    fy: float = 0.0
    cx: float = 0.0
    cy: float = 0.0
    width: int = 0
    height: int = 0

    def deproject(self, u: float, v: float, depth_m: float) -> np.ndarray:
        """像素 + 深度 → 三维点 (反投影)"""
        x = (u - self.cx) * depth_m / self.fx
        y = (v - self.cy) * depth_m / self.fy
        return np.array([x, y, depth_m], dtype=np.float32)

    def project(self, point: np.ndarray) -> tuple[float, float]:
        """三维点 → 像素坐标 (投影)"""
        if abs(point[2]) < 1e-6:
            return 0.0, 0.0
        u = point[0] * self.fx / point[2] + self.cx
        v = point[1] * self.fy / point[2] + self.cy
        return u, v

    @staticmethod
    def from_camera_matrix(mat: np.ndarray, width: int, height: int) -> 'CameraIntrinsics':
        """从 OpenCV camera_matrix 构造"""
        return CameraIntrinsics(
            fx=float(mat[0, 0]), fy=float(mat[1, 1]),
            cx=float(mat[0, 2]), cy=float(mat[1, 2]),
            width=width, height=height,
        )


@dataclass
class BoundingBox:
    """轴对齐包围盒 (AABB)"""
    x_min: float = 0.0; x_max: float = 0.0
    y_min: float = 0.0; y_max: float = 0.0
    z_min: float = 0.0; z_max: float = 0.0

    def contains(self, point: np.ndarray) -> bool:
        return (self.x_min <= point[0] <= self.x_max and
                self.y_min <= point[1] <= self.y_max and
                self.z_min <= point[2] <= self.z_max)


@dataclass
class BuilderParams:
    """点云构建参数"""
    min_depth_m: float = 0.1
    max_depth_m: float = 10.0
    downsample: int = 1


# ═══════════════════════════════════════════════════════════════════════
# 空间坐标系核心类
# ═══════════════════════════════════════════════════════════════════════

class SpaceCoordinateSystem:
    """基于 D435 点云的空间坐标系 (Python 版)

    用法::

        scs = SpaceCoordinateSystem()
        scs.init(cam)                       # 从 IntelCamera 获取内参
        scs.update(cam)                     # 采集一帧
        pt = scs.get_point_at(640, 360)     # 像素 → 3D
        nearby = scs.query_sphere([0, 0, 1.5], 0.3)
        scs.export_ply("scene.ply")
    """

    def __init__(self, params: Optional[BuilderParams] = None):
        self.params = params or BuilderParams()
        self.intrinsics = CameraIntrinsics()
        self.depth_scale: float = 0.001

        # 点云: Nx6 数组 [x, y, z, r, g, b]
        self._cloud: Optional[np.ndarray] = None
        # 深度图缓存
        self._depth_image: Optional[np.ndarray] = None

        # 坐标系变换 (4x4 齐次矩阵)
        # 默认是单位阵：world 系与 camera 系重合（原点都在相机光心）
        self._T_cam2world = np.eye(4, dtype=np.float32)
        self._T_world2cam = np.eye(4, dtype=np.float32)

        self._initialized = False

    # ── 初始化 ────────────────────────────────────────────────────────

    def init(self, cam: IntelCamera):
        """从 IntelCamera 获取内参并初始化"""
        mat, _ = cam.get_intrinsics()
        self.intrinsics = CameraIntrinsics.from_camera_matrix(mat, cam.width, cam.height)
        self._initialized = True
        print(f"[SCS-Py] 初始化: {self.intrinsics.width}x{self.intrinsics.height}  "
              f"fx={self.intrinsics.fx:.1f} fy={self.intrinsics.fy:.1f}")

    def init_offline(self, intrinsics: CameraIntrinsics, depth_scale: float = 0.001):
        """离线模式初始化 (不需要相机)"""
        self.intrinsics = intrinsics
        self.depth_scale = depth_scale
        self._initialized = True

    @property
    def is_initialized(self) -> bool:
        return self._initialized

    # ── 点云更新 ──────────────────────────────────────────────────────

    def update(self, cam: IntelCamera) -> bool:
        """从相机采集一帧并更新点云"""
        if not self._initialized:
            return False

        color_image, depth_image = cam.get_aligned_frames()
        if color_image is None or depth_image is None:
            return False

        self._depth_image = depth_image
        self._cloud = self._build_cloud(depth_image, color_image)
        return True

    def update_from_raw(self, depth_image: np.ndarray,
                        color_image: Optional[np.ndarray] = None):
        """从原始数组更新点云 (离线模式)"""
        if not self._initialized:
            return
        self._depth_image = depth_image
        self._cloud = self._build_cloud(depth_image, color_image)

    def _build_cloud(self, depth_image: np.ndarray,
                     color_image: Optional[np.ndarray] = None) -> np.ndarray:
        """从深度图 + 彩色图构建点云 (向量化)"""
        h, w = depth_image.shape[:2]
        ds = self.params.downsample

        # 降采样
        depth_ds = depth_image[::ds, ::ds].astype(np.float32)
        h_ds, w_ds = depth_ds.shape

        # 像素网格
        us, vs = np.meshgrid(
            np.arange(0, w, ds, dtype=np.float32),
            np.arange(0, h, ds, dtype=np.float32),
        )

        # 深度 → 米
        depth_m = depth_ds * self.depth_scale

        # 有效点掩码
        valid = (depth_m > self.params.min_depth_m) & (depth_m < self.params.max_depth_m)

        # 反投影
        x = (us[valid] - self.intrinsics.cx) * depth_m[valid] / self.intrinsics.fx
        y = (vs[valid] - self.intrinsics.cy) * depth_m[valid] / self.intrinsics.fy
        z = depth_m[valid]

        n = int(valid.sum())

        # 颜色
        if color_image is not None:
            color_ds = color_image[::ds, ::ds]
            bgr = color_ds.reshape(-1, 3)[valid.ravel()]
            r = bgr[:, 2].astype(np.float32)
            g = bgr[:, 1].astype(np.float32)
            b = bgr[:, 0].astype(np.float32)
        else:
            r = np.zeros(n, dtype=np.float32)
            g = np.zeros(n, dtype=np.float32)
            b = np.zeros(n, dtype=np.float32)

        cloud = np.column_stack([x, y, z, r, g, b])
        return cloud

    # ── 点云访问 ──────────────────────────────────────────────────────

    @property
    def cloud(self) -> Optional[np.ndarray]:
        """Nx6 点云 [x, y, z, r, g, b]"""
        return self._cloud

    @property
    def cloud_xyz(self) -> Optional[np.ndarray]:
        """Nx3 仅坐标"""
        return self._cloud[:, :3] if self._cloud is not None else None

    @property
    def cloud_size(self) -> int:
        return len(self._cloud) if self._cloud is not None else 0

    # ── 坐标查询 ──────────────────────────────────────────────────────

    def get_point_at(self, u: int, v: int) -> np.ndarray:
        """查询像素 (u, v) 对应的三维坐标 (相机坐标系)

        Returns:
            np.ndarray [x, y, z]，深度无效时返回 [0, 0, 0]
        """
        if self._depth_image is None:
            return np.zeros(3, dtype=np.float32)
        if u < 0 or u >= self.intrinsics.width or v < 0 or v >= self.intrinsics.height:
            return np.zeros(3, dtype=np.float32)

        d_raw = int(self._depth_image[v, u])
        if d_raw == 0:
            return np.zeros(3, dtype=np.float32)

        depth_m = d_raw * self.depth_scale
        return self.intrinsics.deproject(float(u), float(v), depth_m)

    def get_depth_at(self, u: int, v: int) -> float:
        """查询像素 (u, v) 处的深度值 (米)"""
        if self._depth_image is None:
            return 0.0
        if u < 0 or u >= self.intrinsics.width or v < 0 or v >= self.intrinsics.height:
            return 0.0
        return int(self._depth_image[v, u]) * self.depth_scale

    def project_to_pixel(self, point: np.ndarray) -> tuple[float, float]:
        """三维点 → 像素坐标"""
        return self.intrinsics.project(point)

    # ── 空间区域查询 ──────────────────────────────────────────────────

    def query_sphere(self, center: np.ndarray, radius: float) -> np.ndarray:
        """球形区域查询

        Args:
            center: 球心 [x, y, z]
            radius: 半径 (米)

        Returns:
            Mx6 点云子集
        """
        if self._cloud is None or len(self._cloud) == 0:
            return np.empty((0, 6), dtype=np.float32)

        center = np.asarray(center, dtype=np.float32)
        diff = self._cloud[:, :3] - center
        dist2 = np.sum(diff * diff, axis=1)
        mask = dist2 <= radius * radius
        return self._cloud[mask]

    def query_box(self, box: BoundingBox) -> np.ndarray:
        """AABB 长方体区域查询

        Returns:
            Mx6 点云子集
        """
        if self._cloud is None or len(self._cloud) == 0:
            return np.empty((0, 6), dtype=np.float32)

        xyz = self._cloud[:, :3]
        mask = ((xyz[:, 0] >= box.x_min) & (xyz[:, 0] <= box.x_max) &
                (xyz[:, 1] >= box.y_min) & (xyz[:, 1] <= box.y_max) &
                (xyz[:, 2] >= box.z_min) & (xyz[:, 2] <= box.z_max))
        return self._cloud[mask]

    def nearest_k(self, target: np.ndarray, k: int) -> np.ndarray:
        """K 最近邻搜索 (暴力)

        Args:
            target: 目标点 [x, y, z]
            k: 返回最近的 k 个点

        Returns:
            Kx6 点云子集，按距离排序
        """
        if self._cloud is None or len(self._cloud) == 0 or k <= 0:
            return np.empty((0, 6), dtype=np.float32)

        target = np.asarray(target, dtype=np.float32)
        diff = self._cloud[:, :3] - target
        dist2 = np.sum(diff * diff, axis=1)
        k = min(k, len(self._cloud))
        indices = np.argpartition(dist2, k)[:k]
        indices = indices[np.argsort(dist2[indices])]
        return self._cloud[indices]

    # ── 坐标系变换 ────────────────────────────────────────────────────

    def set_camera_to_world(self, T: np.ndarray):
        """设置相机坐标系 → 世界坐标系的 4x4 变换矩阵。

        约定:
            p_world = T_cam2world @ [p_cam, 1]

        默认情况下 T=I，world 与 camera 重合（原点在相机光心）。
        你可以通过平移项 T[:3, 3] 指定“相机原点在世界系中的位置”，
        从而定义新的世界坐标原点。
        """
        self._T_cam2world = np.asarray(T, dtype=np.float32)
        # 刚体变换求逆: R^T | -R^T * t
        R = self._T_cam2world[:3, :3]
        t = self._T_cam2world[:3, 3]
        inv = np.eye(4, dtype=np.float32)
        inv[:3, :3] = R.T
        inv[:3, 3] = -R.T @ t
        self._T_world2cam = inv

    def transform_to_world(self, p_cam: np.ndarray) -> np.ndarray:
        """相机坐标系 → 世界坐标系（默认与相机系重合）"""
        p = np.append(p_cam[:3], 1.0)
        return (self._T_cam2world @ p)[:3]

    def transform_to_camera(self, p_world: np.ndarray) -> np.ndarray:
        """世界坐标系 → 相机坐标系"""
        p = np.append(p_world[:3], 1.0)
        return (self._T_world2cam @ p)[:3]

    def transform_cloud_to_world(self) -> Optional[np.ndarray]:
        """将整个点云变换到世界坐标系

        Returns:
            Nx6 世界坐标系点云
        """
        if self._cloud is None:
            return None
        xyz = self._cloud[:, :3]
        ones = np.ones((len(xyz), 1), dtype=np.float32)
        xyz_h = np.hstack([xyz, ones])  # Nx4
        xyz_world = (self._T_cam2world @ xyz_h.T).T[:, :3]
        result = self._cloud.copy()
        result[:, :3] = xyz_world
        return result

    # ── 点云统计 ──────────────────────────────────────────────────────

    def centroid(self) -> np.ndarray:
        """点云质心"""
        if self._cloud is None or len(self._cloud) == 0:
            return np.zeros(3, dtype=np.float32)
        return self._cloud[:, :3].mean(axis=0)

    def bounding_box(self) -> BoundingBox:
        """点云 AABB"""
        if self._cloud is None or len(self._cloud) == 0:
            return BoundingBox()
        xyz = self._cloud[:, :3]
        return BoundingBox(
            x_min=float(xyz[:, 0].min()), x_max=float(xyz[:, 0].max()),
            y_min=float(xyz[:, 1].min()), y_max=float(xyz[:, 1].max()),
            z_min=float(xyz[:, 2].min()), z_max=float(xyz[:, 2].max()),
        )

    # ── 导出 PLY ─────────────────────────────────────────────────────

    def export_ply(self, path: str) -> bool:
        """导出点云为 PLY 文件 (binary little-endian)"""
        if self._cloud is None or len(self._cloud) == 0:
            print("[SCS-Py] 点云为空，无法导出")
            return False

        n = len(self._cloud)
        header = (
            "ply\n"
            "format binary_little_endian 1.0\n"
            f"element vertex {n}\n"
            "property float x\n"
            "property float y\n"
            "property float z\n"
            "property uchar red\n"
            "property uchar green\n"
            "property uchar blue\n"
            "end_header\n"
        )

        with open(path, 'wb') as f:
            f.write(header.encode('ascii'))
            for pt in self._cloud:
                f.write(struct.pack('<fff', pt[0], pt[1], pt[2]))
                f.write(struct.pack('BBB', int(pt[3]), int(pt[4]), int(pt[5])))

        print(f"[SCS-Py] 已导出 {n} 个点到 {path}")
        return True


# ═══════════════════════════════════════════════════════════════════════
# 交互式演示
# ═══════════════════════════════════════════════════════════════════════

def main():
    parser = argparse.ArgumentParser(description="D435 空间坐标系工具")
    parser.add_argument('--device', '-d', type=int, default=0, help='RealSense 设备索引')
    parser.add_argument('--width', type=int, default=1280, help='分辨率宽度')
    parser.add_argument('--height', type=int, default=720, help='分辨率高度')
    parser.add_argument('--fps', type=int, default=30, help='帧率')
    parser.add_argument('--downsample', type=int, default=4, help='点云降采样步长')
    parser.add_argument('--min_depth', type=float, default=0.1, help='最小深度 (米)')
    parser.add_argument('--max_depth', type=float, default=10.0, help='最大深度 (米)')
    parser.add_argument('--export', type=str, default=None, help='导出 PLY 文件路径')
    parser.add_argument('--no_vis', action='store_true', help='无窗口模式')
    parser.add_argument('--exposure', type=float, default=0, help='手动曝光 (us)，0=自动')
    parser.add_argument('--query_radius', type=float, default=0.3, help='球形查询半径 (米)')
    args = parser.parse_args()

    # ── 打开相机 ──────────────────────────────────────────────────────
    cam = IntelCamera(
        device_index=args.device,
        width=args.width,
        height=args.height,
        fps=args.fps,
        enable_depth=True,
    )

    if args.exposure > 0:
        cam.set_exposure(args.exposure)

    # ── 初始化空间坐标系 ──────────────────────────────────────────────
    params = BuilderParams(
        min_depth_m=args.min_depth,
        max_depth_m=args.max_depth,
        downsample=args.downsample,
    )
    scs = SpaceCoordinateSystem(params)
    scs.init(cam)

    # ── 鼠标回调：点击查询 3D 坐标 ───────────────────────────────────
    click_info = {'u': -1, 'v': -1, 'point': None}

    def on_mouse(event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN:
            pt = scs.get_point_at(x, y)
            click_info['u'] = x
            click_info['v'] = y
            click_info['point'] = pt
            depth = scs.get_depth_at(x, y)
            print(f"[点击] 像素({x}, {y}) → 3D({pt[0]:.4f}, {pt[1]:.4f}, {pt[2]:.4f})m  "
                  f"深度={depth:.3f}m")

    if not args.no_vis:
        cv2.namedWindow('SCS-D435', cv2.WINDOW_NORMAL)
        cv2.resizeWindow('SCS-D435', 1000, 720)
        cv2.setMouseCallback('SCS-D435', on_mouse)

    # ── 主循环 ────────────────────────────────────────────────────────
    print(f"[SCS-Py] 分辨率: {cam.width}x{cam.height}  降采样: {args.downsample}")
    print("[SCS-Py] 坐标系约定: X向右, Y向下, Z向前(远离相机)")
    print("[SCS-Py] 默认原点: 当前彩色相机光心 (camera frame)")
    print("[SCS-Py] 鼠标左键点击查询 3D 坐标 | 按 's' 导出 PLY | 按 'q'/ESC 退出")

    frame_count = 0
    t_start = time.time()

    try:
        while True:
            ok, frame = cam.read_latest()
            if not ok or frame is None:
                continue

            # 更新点云
            scs.update(cam)
            frame_count += 1

            # 仅导出模式
            if args.no_vis:
                if args.export:
                    scs.export_ply(args.export)
                    bb = scs.bounding_box()
                    c = scs.centroid()
                    print(f"[SCS-Py] 点云: {scs.cloud_size} 点  "
                          f"质心=({c[0]:.3f}, {c[1]:.3f}, {c[2]:.3f})  "
                          f"范围 X=[{bb.x_min:.2f}, {bb.x_max:.2f}] "
                          f"Y=[{bb.y_min:.2f}, {bb.y_max:.2f}] "
                          f"Z=[{bb.z_min:.2f}, {bb.z_max:.2f}]")
                    break
                continue

            # ── 绘制信息 ─────────────────────────────────────────────
            display = frame.copy()

            # FPS
            elapsed = time.time() - t_start
            fps = frame_count / elapsed if elapsed > 0 else 0

            # 点云统计
            info_text = f"FPS:{fps:.1f}  点云:{scs.cloud_size}点"
            cv2.putText(display, info_text, (10, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)

            # 显示点击查询结果
            if click_info['point'] is not None:
                pt = click_info['point']
                u, v = click_info['u'], click_info['v']
                cv2.circle(display, (u, v), 6, (0, 0, 255), 2)
                coord_text = f"({pt[0]:.3f}, {pt[1]:.3f}, {pt[2]:.3f})m"
                cv2.putText(display, coord_text, (u + 10, v - 10),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 255), 2)

                # 球形查询结果
                nearby = scs.query_sphere(pt, args.query_radius)
                cv2.putText(display,
                            f"球形查询(r={args.query_radius}m): {len(nearby)}点",
                            (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 200, 0), 2)

            # 深度热力图 (右下角小图)
            if scs._depth_image is not None:
                depth_vis = cv2.applyColorMap(
                    cv2.convertScaleAbs(scs._depth_image, alpha=0.03),
                    cv2.COLORMAP_JET,
                )
                thumb_h, thumb_w = 180, 240
                depth_thumb = cv2.resize(depth_vis, (thumb_w, thumb_h))
                dh, dw = display.shape[:2]
                display[dh - thumb_h:dh, dw - thumb_w:dw] = depth_thumb
                cv2.putText(display, "Depth", (dw - thumb_w + 5, dh - thumb_h + 18),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)

            cv2.imshow('SCS-D435', display)

            key = cv2.waitKey(1) & 0xFF
            if key in (27, ord('q')):
                break
            elif key == ord('s'):
                export_path = args.export or 'scene.ply'
                scs.export_ply(export_path)
                bb = scs.bounding_box()
                c = scs.centroid()
                print(f"[SCS-Py] 质心=({c[0]:.3f}, {c[1]:.3f}, {c[2]:.3f})  "
                      f"范围 X=[{bb.x_min:.2f}, {bb.x_max:.2f}] "
                      f"Y=[{bb.y_min:.2f}, {bb.y_max:.2f}] "
                      f"Z=[{bb.z_min:.2f}, {bb.z_max:.2f}]")

    except KeyboardInterrupt:
        pass
    finally:
        cam.release()
        cv2.destroyAllWindows()
        print("[SCS-Py] 已退出")


if __name__ == '__main__':
    main()
