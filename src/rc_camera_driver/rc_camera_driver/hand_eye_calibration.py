#!/usr/bin/env python3
"""
hand_eye_calibration.py — 离线手眼标定脚本

原理 (v2 云台+吸盘杆结构):
  解 AX = XB 方程, 其中:
    A = 云台/杆在不同姿态间的相对运动
    B = 相机观测固定目标点的相对运动 (从深度相机观测获得)
    X = camera → 安装基座的固定变换 (待求解)
      - camera1: gimbal_base → camera1
      - camera2: suction_servo → camera2

无标定板方法:
  利用环境中一个自然固定点 (如桌面角、墙角、LiDAR特征点),
  移动机械臂到多个姿态, 在每个姿态下:
    1. 记录末端在 base_link 下的位姿 (正运动学)
    2. 记录固定点在相机下的3D坐标 (深度相机)
  
  通过多个姿态的数据对, 解出相机→末端的固定变换。

前置条件:
  - 导航系统已启动 (提供 map→base_link TF)
  - D435相机已连接
  - 环境中有一个固定的自然特征点 (如桌角、突出的墙角等)

用法:
  python3 ros2_nodes/hand_eye_calibration.py --camera 1
"""

import argparse
import os
import sys
import time
import json

import numpy as np
import cv2
import pyrealsense2 as rs
import yaml

# 尝试导入ROS2
try:
    import rclpy
    from rclpy.node import Node
    from tf2_ros import Buffer, TransformListener
    HAS_ROS2 = True
except ImportError:
    HAS_ROS2 = False
    print("⚠ ROS2未安装, 只能手动输入末端位姿")


# ==================== 数据采集 ====================

class CalibrationDataCollector:
    """采集手眼标定所需的数据对"""

    def __init__(self, serial_number=None):
        # 初始化相机
        self.pipeline = rs.pipeline()
        self.config = rs.config()
        if serial_number:
            self.config.enable_device(serial_number)
        self.config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
        self.config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
        profile = self.pipeline.start(self.config)
        self.intrinsics = profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()

        for _ in range(30):
            self.pipeline.wait_for_frames()

        self.data_pairs = []  # [(T_base_end, point_in_cam), ...]
        print(f"相机初始化完成, fx={self.intrinsics.fx:.1f}")

    def capture(self, T_base_end=None):
        """
        采集一次数据:
          - T_base_end: 末端在base_link下的4x4位姿矩阵
          - 用户在图像上点击固定特征点

        如果没有T_base_end, 将提示手动输入。
        """
        # 获取当前帧
        frames = self.pipeline.wait_for_frames()
        color = np.asanyarray(frames.get_color_frame().get_data())
        depth = np.asanyarray(frames.get_depth_frame().get_data())

        # 显示图像,让用户点击固定特征点
        click_point = {'x': -1, 'y': -1}

        def mouse_callback(event, x, y, flags, param):
            if event == cv2.EVENT_LBUTTONDOWN:
                click_point['x'] = x
                click_point['y'] = y
                print(f"  点击位置: ({x}, {y})")

        cv2.imshow('Click on FIXED feature point (桌角/墙角), then press SPACE', color)
        cv2.setMouseCallback('Click on FIXED feature point (桌角/墙角), then press SPACE', mouse_callback)

        while True:
            display = color.copy()
            if click_point['x'] >= 0:
                cv2.circle(display, (click_point['x'], click_point['y']), 5, (0, 255, 0), -1)
                cv2.putText(display, f"({click_point['x']},{click_point['y']})",
                            (click_point['x'] + 10, click_point['y'] - 10),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
            cv2.imshow('Click on FIXED feature point (桌角/墙角), then press SPACE', display)

            key = cv2.waitKey(1) & 0xFF
            if key == ord(' ') and click_point['x'] >= 0:  # 空格确认
                break
            elif key == ord('q'):  # Q退出
                return None

        cv2.destroyAllWindows()

        # 计算相机3D坐标
        x, y = click_point['x'], click_point['y']
        depth_mm = depth[y, x] if 0 <= y < depth.shape[0] and 0 <= x < depth.shape[1] else 0
        if depth_mm == 0:
            print("  ⚠ 该点深度为0, 请重新选择!")
            return None

        Z = depth_mm * 0.001
        fx, fy = self.intrinsics.fx, self.intrinsics.fy
        cx, cy = self.intrinsics.ppx, self.intrinsics.ppy
        X = (x - cx) * Z / fx
        Y = (y - cy) * Z / fy
        point_cam = np.array([X, Y, Z])

        print(f"  相机坐标: ({X:.3f}, {Y:.3f}, {Z:.3f}) m")

        # 获取末端位姿
        if T_base_end is None:
            print("  请输入末端在base_link下的位姿 (手动):")
            try:
                px = float(input("    x (m): "))
                py = float(input("    y (m): "))
                pz = float(input("    z (m): "))
                roll  = float(input("    roll (deg): "))
                pitch = float(input("    pitch (deg): "))
                yaw   = float(input("    yaw (deg): "))
                from scipy.spatial.transform import Rotation as R
                T_base_end = np.eye(4)
                T_base_end[:3, :3] = R.from_euler('xyz', [roll, pitch, yaw], degrees=True).as_matrix()
                T_base_end[:3, 3] = [px, py, pz]
            except (ValueError, EOFError):
                print("  输入无效, 跳过")
                return None

        self.data_pairs.append({
            'T_base_end': T_base_end.tolist(),
            'point_cam': point_cam.tolist()
        })

        print(f"  ✅ 已采集 {len(self.data_pairs)} 组数据\n")
        return True

    def stop(self):
        self.pipeline.stop()


# ==================== AX=XB 求解 ====================

def solve_hand_eye(data_pairs):
    """
    从多组 (T_base_end, point_cam) 数据求解 T_end_cam

    方法:
      对于固定世界点 P_w:
        P_cam_i = T_cam_end * T_end_base_i * P_w
        P_cam_j = T_cam_end * T_end_base_j * P_w

      可以转为经典 AX=XB:
        A = T_end_base_j^{-1} * T_end_base_i  (末端相对运动)
        B = T_cam_end * A * T_end_cam^{-1}  的等价形式...

    简化: 直接用多组数据最小二乘拟合。

    Returns:
        T_end_cam: 4x4 矩阵, 相机在末端坐标系下的位姿
    """
    from scipy.spatial.transform import Rotation as R

    n = len(data_pairs)
    if n < 3:
        print("❌ 至少需要3组数据!")
        return None

    print(f"\n求解手眼标定 (共{n}组数据)...")

    # 提取数据
    T_base_ends = [np.array(d['T_base_end']) for d in data_pairs]
    points_cam = [np.array(d['point_cam']) for d in data_pairs]

    # 方法1: 使用OpenCV calibrateHandEye (需要目标位姿, 不是点)
    # 这里使用简化方法: 假设固定点在世界系原点(0,0,0)

    # 假设世界点在 base_link 系下的位置是未知的
    # 我们用最小二乘求解: 对于每个姿态i, P_cam_i = T_cam_end * T_end_base_i * P_base
    # 其中 T_cam_end 和 P_base 都是未知的

    # 简化: 假设P_base在base_link原点附近
    # 实际使用中, P_base可以从LiDAR地图中获取

    # 构建方程系统
    # 对每对(i,j):
    #   T_end_base_i * P_base = T_end_cam^{-1} * P_cam_i
    #   T_end_base_j * P_base = T_end_cam^{-1} * P_cam_j

    # 使用数值优化
    from scipy.optimize import minimize

    def cost(params):
        """优化目标: 所有姿态下反投影误差"""
        tx, ty, tz, rx, ry, rz, pbx, pby, pbz = params

        T_cam_end_inv = np.eye(4)
        T_cam_end_inv[:3, :3] = R.from_euler('xyz', [rx, ry, rz], degrees=True).as_matrix()
        T_cam_end_inv[:3, 3] = [tx, ty, tz]

        P_base = np.array([pbx, pby, pbz, 1.0])

        total_error = 0.0
        for T_be, P_cam in zip(T_base_ends, points_cam):
            # T_end_base * P_base 应该等于 T_cam_end^{-1} * P_cam
            P_pred = T_be @ P_base
            P_obs = T_cam_end_inv @ np.append(P_cam, 1.0)
            error = np.linalg.norm(P_pred[:3] - P_obs[:3])
            total_error += error

        return total_error

    # 初始猜测
    x0 = [0.05, 0.0, -0.10,  # T_cam_end_inv 平移 (相机在末端前方、下方)
          0.0, -30.0, 0.0,    # T_cam_end_inv RPY
          0.0, 0.0, 0.0]      # P_base

    result = minimize(cost, x0, method='Nelder-Mead',
                      options={'maxiter': 10000, 'xatol': 1e-8})

    if not result.success:
        print(f"  ⚠ 优化未完全收敛: {result.message}")

    tx, ty, tz, rx, ry, rz, pbx, pby, pbz = result.x

    T_cam_end_inv = np.eye(4)
    T_cam_end_inv[:3, :3] = R.from_euler('xyz', [rx, ry, rz], degrees=True).as_matrix()
    T_cam_end_inv[:3, 3] = [tx, ty, tz]

    T_end_cam = np.linalg.inv(T_cam_end_inv)

    print(f"\n  ✅ 手眼标定结果 T_end_cam:")
    print(f"     平移: ({T_end_cam[0,3]:.4f}, {T_end_cam[1,3]:.4f}, {T_end_cam[2,3]:.4f}) m")
    rpy = R.from_matrix(T_end_cam[:3, :3]).as_euler('xyz', degrees=True)
    print(f"     旋转: roll={rpy[0]:.1f}°, pitch={rpy[1]:.1f}°, yaw={rpy[2]:.1f}°")
    print(f"  固定点P_base: ({pbx:.3f}, {pby:.3f}, {pbz:.3f}) m")

    # 计算残差
    residual = result.fun
    mean_residual = residual / len(data_pairs)
    print(f"  平均残差: {mean_residual:.4f} m")

    return T_end_cam, np.array([pbx, pby, pbz])


# ==================== 主程序 ====================

def load_camera_serial_from_yaml(camera_num):
    """从 hand_eye_params.yaml 读取相机序列号"""
    try:
        from ament_index_python.packages import get_package_share_directory
        config_dir = os.path.join(get_package_share_directory('rc_camera_driver'), 'config')
        yaml_path = os.path.join(config_dir, 'hand_eye_params.yaml')
        with open(yaml_path, 'r') as f:
            cfg = yaml.safe_load(f)
        serial_key = f'camera{camera_num}'
        serial = cfg.get('camera_serial', {}).get(serial_key, '')
        if serial:
            print(f"  从 yaml 读取相机序号: {serial}")
            return serial
        else:
            print(f"  警告: camera_serial.{serial_key} 未配置")
            return None
    except Exception as e:
        print(f"  警告: 无法从 yaml 读取相机序号: {e}")
        return None


def main():
    parser = argparse.ArgumentParser(description='手眼标定 (无标定板)')
    parser.add_argument('--camera', type=int, default=1, choices=[1, 2],
                        help='标定哪台相机 (1=云台相机, 2=吸盘杆相机)')
    parser.add_argument('--serial', type=str, default=None,
                        help='D435相机序列号 (不指定则从 hand_eye_params.yaml 读取)')
    parser.add_argument('--output', type=str, default=None,
                        help='输出结果到文件')
    args = parser.parse_args()

    print("=" * 60)
    print(f"手眼标定 - Camera {args.camera}")
    print("=" * 60)
    print()
    print("相机序号:")
    if args.serial:
        print(f"  使用命令行指定: {args.serial}")
        serial = args.serial
    else:
        serial = load_camera_serial_from_yaml(args.camera)
        if not serial:
            print("  错误: 请通过 --serial 参数指定相机序号")
            return
    print()
    print()
    print("步骤:")
    print("  1. 将机械臂移到不同姿态 (建议≥10个)")
    print("  2. 每个姿态下, 在图像上点击同一个固定特征点")
    print("  3. 按空格确认, 继续下一个姿态")
    print("  4. 采集完成后按 Q, 自动求解")
    print()
    print("注意: 固定特征点必须始终是同一个物理点!")
    print("      (如桌角、墙角、地面标记等)")
    print()

    collector = CalibrationDataCollector(serial_number=args.serial)

    pose_idx = 0
    while True:
        pose_idx += 1
        print(f"--- 姿态 {pose_idx} ---")
        print("移动机械臂到新姿态, 然后按Enter继续 (输入q退出)")

        user_input = input().strip().lower()
        if user_input == 'q':
            break

        result = collector.capture()
        if result is None:
            print("采集失败或用户取消")
            pose_idx -= 1
            continue

        if pose_idx >= 3:
            print(f"已采集 {pose_idx} 组数据, 是否开始求解? (y/n, 默认n)")
            if input().strip().lower() == 'y':
                break

    collector.stop()

    if len(collector.data_pairs) < 3:
        print("❌ 数据不足 (至少3组)")
        return

    # 求解
    T_end_cam, P_base = solve_hand_eye(collector.data_pairs)

    # 输出到配置文件格式
    if T_end_cam is not None:
        from scipy.spatial.transform import Rotation as R
        rpy = R.from_matrix(T_end_cam[:3, :3]).as_euler('xyz', degrees=True)
        t = T_end_cam[:3, 3]

        yaml_output = f"""
# 手眼标定结果 (自动生成)
# 标定时间: {time.strftime('%Y-%m-%d %H:%M:%S')}
# 数据组数: {len(collector.data_pairs)}
# 固定点P_base: ({P_base[0]:.3f}, {P_base[1]:.3f}, {P_base[2]:.3f})

translation:
  x: {t[0]:.4f}
  y: {t[1]:.4f}
  z: {t[2]:.4f}
rotation_rpy_deg:
  roll: {rpy[0]:.1f}
  pitch: {rpy[1]:.1f}
  yaw: {rpy[2]:.1f}
"""
        print(yaml_output)

        if args.output:
            with open(args.output, 'w') as f:
                f.write(yaml_output)
            print(f"结果已保存到: {args.output}")
        else:
            print("\n请将以上结果复制到 config/hand_eye_params.yaml 中对应的camera部分")


if __name__ == '__main__':
    main()
