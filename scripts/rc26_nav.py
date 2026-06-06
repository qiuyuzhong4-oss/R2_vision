#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import argparse
import math
import os
import sys
import time
from dataclasses import dataclass
from typing import Optional

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import SpeedLimit
from rc_msgs.msg import DataAI, DataMCU, NavGoal, NavStatus, StepCmd
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


DEFAULT_WAYPOINTS_FILE = (
    'src/rc_nav/rc_nav_bringup/waypoints/RC_2026.yaml'
)

PC_STEP_TEMPLATE_NONE = 0
PC_STEP_DIR_HEAD_FORWARD = 0
PC_FEEDBACK_STEP = 0x92
PC_STEP_RESULT_SUCCESS = 2
PC_STEP_RESULT_FAIL = 3
PC_STEP_RESULT_ABORTED = 4
DEFAULT_POLE_MODE = 0
DEFAULT_POLE_LIFT = 0.0
DEFAULT_STEP_YAW_TOLERANCE_RAD = math.radians(5.0)


@dataclass
class Waypoint:
    name: str
    x: float
    y: float
    yaw: float
    speed: Optional[float]
    wait_time: float
    step_template: int
    step_travel_dir: int
    step_target_yaw_rad: float
    step_yaw_tolerance_rad: float
    pole_mode: int
    pole_lift_front: float
    pole_lift_back: float


@dataclass(frozen=True)
class PoleConfig:
    mode: int
    lift_front: float
    lift_back: float


def parse_cli_args(argv):
    parser = argparse.ArgumentParser(
        description='实机 Nav2 航点导航脚本，支持 YAML 设置航点和速度'
    )
    parser.add_argument(
        '--waypoints-file',
        default=DEFAULT_WAYPOINTS_FILE,
        help='航点 YAML 文件路径',
    )
    parser.add_argument(
        '--speed',
        type=float,
        default=None,
        help='覆盖所有航点速度，单位 m/s；不填则使用 YAML 中的 speed',
    )
    parser.add_argument(
        '--max-speed',
        type=float,
        default=1.2,
        help='脚本允许的最大速度保护值，单位 m/s',
    )
    parser.add_argument(
        '--frame-id',
        default=None,
        help='目标点坐标系；不填则使用 YAML 中的 frame_id，默认 map',
    )
    parser.add_argument(
        '--action-name',
        default='navigate_to_pose',
        help='Nav2 NavigateToPose action 名称',
    )
    parser.add_argument(
        '--speed-limit-topic',
        default='/speed_limit',
        help='Nav2 速度限制话题',
    )
    parser.add_argument(
        '--nav-goal-topic',
        default='/nav_goal',
        help='rc_simple_move 导航目标话题；backend=simple_move 时使用',
    )
    parser.add_argument(
        '--nav-status-topic',
        default='/nav_status',
        help='rc_simple_move 导航状态话题；backend=simple_move 时使用',
    )
    parser.add_argument(
        '--data-ai-topic',
        default='/data_ai',
        help='发给串口驱动的 pole 兼容控制话题',
    )
    parser.add_argument(
        '--step-cmd-topic',
        default='/step_cmd',
        help='发给串口驱动的独立台阶命令话题；YAML 有 step_template 时使用',
    )
    parser.add_argument(
        '--data-mcu-topic',
        default='/data_mcu',
        help='串口驱动解析后的下位机反馈话题，用于判断台阶完成',
    )
    parser.add_argument(
        '--step-repeat-period',
        type=float,
        default=0.1,
        help='台阶未完成时重复发布 /step_cmd 的周期，单位秒',
    )
    parser.add_argument(
        '--skip-data-ai-commands',
        action='store_true',
        help='不发布 pole/step DataAI 命令，只跑航点导航',
    )
    parser.add_argument(
        '--backend',
        choices=['simple_move', 'nav2'],
        default='simple_move',
        help='simple_move 会走 /nav_goal -> /cmd_vel_move -> 串口；nav2 只直接调用 Nav2 action',
    )
    parser.add_argument(
        '--simple-move-control-mode',
        type=int,
        choices=[0, 1],
        default=0,
        help='simple_move 控制模式：0=PID 直接输出 x 方向速度，1=NAV 转发 Nav2 /cmd_vel',
    )
    parser.add_argument(
        '--server-timeout',
        type=float,
        default=30.0,
        help='等待 Nav2 action 服务的超时时间，单位秒',
    )
    parser.add_argument(
        '--continue-on-failure',
        action='store_true',
        help='某个点失败后继续执行后面的点；默认失败即停止',
    )
    parser.add_argument(
        '--keep-speed-limit',
        action='store_true',
        help='脚本退出时保留最后一次速度限制；默认退出时清除速度限制',
    )
    parser.add_argument(
        '--list-only',
        action='store_true',
        help='只读取并打印航点，不发送导航目标',
    )
    args, ros_args = parser.parse_known_args(argv[1:])
    return args, [argv[0], *ros_args]


def expand_path(path):
    return os.path.abspath(os.path.expanduser(path))


def yaw_from_waypoint(raw):
    if 'yaw_deg' in raw:
        return math.radians(float(raw['yaw_deg']))
    if 'yaw' in raw:
        return float(raw['yaw'])
    theta = float(raw.get('theta', 0.0))
    # Historical RC_2026.yaml files used theta values like -8.5/-96.3/-179.4
    # while the comment said radians. Treat large theta values as degrees.
    if abs(theta) > math.tau:
        return math.radians(theta)
    return theta


def parse_pole_config(data, default=None):
    if default is None:
        default = PoleConfig(DEFAULT_POLE_MODE, DEFAULT_POLE_LIFT, DEFAULT_POLE_LIFT)

    mode = int(round(float(data.get('mode', data.get('pole_mode', default.mode)))))
    raw_lift = data.get('pole_lift', data.get('lift', [default.lift_front, default.lift_back]))
    if isinstance(raw_lift, (list, tuple)):
        if not raw_lift:
            return PoleConfig(mode, default.lift_front, default.lift_back)
        lift_front = float(raw_lift[0])
        lift_back = float(raw_lift[1]) if len(raw_lift) > 1 else lift_front
        return PoleConfig(mode, lift_front, lift_back)
    lift = float(raw_lift)
    return PoleConfig(mode, lift, lift)


def parse_step_template(raw):
    value = raw.get('step_template', raw.get('step', PC_STEP_TEMPLATE_NONE))
    if value is None:
        return PC_STEP_TEMPLATE_NONE
    if isinstance(value, str):
        aliases = {
            'none': PC_STEP_TEMPLATE_NONE,
            'ascend_200_head': 1,
            'ascend_400_head': 2,
            'descend_200_head': 3,
            'descend_400_head': 4,
            'ascend_200_tail': 5,
            'ascend_400_tail': 6,
            'descend_200_tail': 7,
            'descend_400_tail': 8,
        }
        key = value.strip().lower()
        if key in aliases:
            return aliases[key]
    return int(value)


def read_yaw_rad_field(raw, rad_name, deg_name, default_rad):
    if rad_name in raw:
        return float(raw[rad_name])
    if deg_name in raw:
        return math.radians(float(raw[deg_name]))
    return float(default_rad)


def load_waypoints(path, cli_speed, cli_frame_id, max_speed):
    path = expand_path(path)
    if not os.path.exists(path):
        raise FileNotFoundError(f'航点文件不存在: {path}')

    with open(path, 'r', encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}

    frame_id = cli_frame_id or data.get('frame_id', 'map')
    default_speed = cli_speed if cli_speed is not None else float(data.get('default_speed', 0.4))
    default_wait_time = float(data.get('wait_time', 0.0))
    default_step_yaw_tolerance_rad = read_yaw_rad_field(
        data,
        'step_yaw_tolerance_rad',
        'step_yaw_tolerance_deg',
        DEFAULT_STEP_YAW_TOLERANCE_RAD,
    )
    pole_config = parse_pole_config(data)
    raw_waypoints = data.get('waypoints', [])

    if not raw_waypoints:
        raise ValueError('航点文件中没有 waypoints')

    waypoints = []
    for index, raw in enumerate(raw_waypoints, start=1):
        if 'x' not in raw or 'y' not in raw:
            raise ValueError(f'第 {index} 个航点缺少 x 或 y')

        speed = cli_speed if cli_speed is not None else raw.get('speed', default_speed)
        if speed is not None:
            speed = float(speed)
            if speed <= 0.0:
                raise ValueError(f'第 {index} 个航点速度必须大于 0: {speed}')
            if speed > max_speed:
                raise ValueError(
                    f'第 {index} 个航点速度 {speed} 超过 max-speed {max_speed}'
                )

        name = str(raw.get('name', f'point_{index}'))
        yaw = yaw_from_waypoint(raw)
        step_template = parse_step_template(raw)
        step_travel_dir = int(raw.get('step_travel_dir', raw.get('travel_dir', PC_STEP_DIR_HEAD_FORWARD)))
        step_target_yaw_rad = read_yaw_rad_field(
            raw,
            'step_target_yaw_rad',
            'step_target_yaw_deg',
            yaw,
        )
        step_yaw_tolerance_rad = read_yaw_rad_field(
            raw,
            'step_yaw_tolerance_rad',
            'step_yaw_tolerance_deg',
            default_step_yaw_tolerance_rad,
        )
        waypoint_pole_config = parse_pole_config(raw, pole_config)
        waypoints.append(Waypoint(
            name=name,
            x=float(raw['x']),
            y=float(raw['y']),
            yaw=yaw,
            speed=speed,
            wait_time=float(raw.get('wait_time', default_wait_time)),
            step_template=step_template,
            step_travel_dir=step_travel_dir,
            step_target_yaw_rad=step_target_yaw_rad,
            step_yaw_tolerance_rad=step_yaw_tolerance_rad,
            pole_mode=waypoint_pole_config.mode,
            pole_lift_front=waypoint_pole_config.lift_front,
            pole_lift_back=waypoint_pole_config.lift_back,
        ))

    return path, frame_id, default_speed, pole_config, waypoints


class Rc26Nav(Node):
    def __init__(self, args, frame_id, pole_config, waypoints):
        super().__init__('rc26_nav')
        self.args = args
        self.frame_id = frame_id
        self.pole_config = pole_config
        self.waypoints = waypoints
        self.current_goal_handle = None
        self.last_feedback_log_time = 0.0
        self.active_step_waypoint = None
        self.active_step_cmd = None
        self.active_step_done = True
        self.active_step_failed = False

        qos = QoSProfile(depth=1)
        qos.reliability = ReliabilityPolicy.RELIABLE
        qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.speed_pub = self.create_publisher(
            SpeedLimit,
            args.speed_limit_topic,
            qos,
        )
        self.nav_goal_pub = self.create_publisher(NavGoal, args.nav_goal_topic, 10)
        self.data_ai_pub = self.create_publisher(DataAI, args.data_ai_topic, 10)
        self.step_cmd_pub = self.create_publisher(StepCmd, args.step_cmd_topic, 10)
        self.nav_status_sub = self.create_subscription(
            NavStatus,
            args.nav_status_topic,
            self.nav_status_callback,
            10,
        )
        self.data_mcu_sub = self.create_subscription(
            DataMCU,
            args.data_mcu_topic,
            self.data_mcu_callback,
            10,
        )
        self.step_repeat_timer = self.create_timer(
            max(float(args.step_repeat_period), 0.02),
            self.step_repeat_timer_callback,
        )
        self.action_client = ActionClient(self, NavigateToPose, args.action_name)
        self.nav_status = None

    def has_step_commands(self):
        if self.args.skip_data_ai_commands:
            return False
        return any(wp.step_template != PC_STEP_TEMPLATE_NONE for wp in self.waypoints)

    def nav_status_callback(self, msg):
        self.nav_status = msg

    def data_mcu_callback(self, msg):
        if int(msg.feedback_cmd) != PC_FEEDBACK_STEP:
            return
        if self.active_step_cmd is None:
            return
        if int(msg.step_template) != int(self.active_step_cmd.template_id):
            return

        result = int(msg.step_result)
        if result == PC_STEP_RESULT_SUCCESS:
            self.get_logger().info(
                f'台阶完成: template={msg.step_template}, progress={msg.step_progress:.2f}'
            )
            self.finish_active_step(send_none=True, failed=False)
        elif result in (PC_STEP_RESULT_FAIL, PC_STEP_RESULT_ABORTED):
            self.get_logger().error(
                f'台阶失败/中止: template={msg.step_template}, result={msg.step_result}, fault={msg.step_fault}'
            )
            self.finish_active_step(send_none=True, failed=True)

    def wait_for_nav2(self):
        self.get_logger().info(f'等待 Nav2 action: {self.args.action_name}')
        deadline = time.time() + self.args.server_timeout
        while rclpy.ok() and time.time() < deadline:
            if self.action_client.wait_for_server(timeout_sec=1.0):
                self.get_logger().info('Nav2 action 已就绪')
                return True
            self.get_logger().info('Nav2 action 未就绪，继续等待...')
        self.get_logger().error('等待 Nav2 action 超时，请确认实机导航已启动')
        return False

    def wait_for_simple_move(self):
        self.get_logger().info(
            f'等待 rc_simple_move 订阅 {self.args.nav_goal_topic} 并发布 {self.args.nav_status_topic}'
        )
        deadline = time.time() + self.args.server_timeout
        while rclpy.ok() and time.time() < deadline:
            goal_sub_count = self.count_subscribers(self.args.nav_goal_topic)
            status_pub_count = self.count_publishers(self.args.nav_status_topic)
            if goal_sub_count > 0 and status_pub_count > 0:
                self.get_logger().info('rc_simple_move 已就绪')
                return True
            self.get_logger().info(
                f'rc_simple_move 未就绪，/nav_goal订阅={goal_sub_count}, /nav_status发布={status_pub_count}'
            )
            rclpy.spin_once(self, timeout_sec=0.2)
            time.sleep(0.8)
        self.get_logger().error('等待 rc_simple_move 超时，请确认 bringup_real.launch.py 已启动 simple_move:=True')
        return False

    def wait_for_velocity_pipeline(self):
        self.get_logger().info('等待速度链路 /cmd_vel_move 发布者和订阅者')
        deadline = time.time() + self.args.server_timeout
        while rclpy.ok() and time.time() < deadline:
            pub_count = self.count_publishers('/cmd_vel_move')
            sub_count = self.count_subscribers('/cmd_vel_move')
            if pub_count > 0 and sub_count > 0:
                self.get_logger().info(
                    f'速度链路已就绪: /cmd_vel_move发布={pub_count}, 订阅={sub_count}'
                )
                return True
            self.get_logger().info(
                f'速度链路未就绪: /cmd_vel_move发布={pub_count}, 订阅={sub_count}; '
                '请确认 global_position_listener 和 rc_serial_driver 都已启动'
            )
            rclpy.spin_once(self, timeout_sec=0.2)
            time.sleep(0.8)
        self.get_logger().error('等待 /cmd_vel_move 速度链路超时')
        return False

    def wait_for_step_cmd_subscriber(self):
        self.get_logger().info(f'等待串口驱动订阅 {self.args.step_cmd_topic}')
        while rclpy.ok():
            sub_count = self.count_subscribers(self.args.step_cmd_topic)
            if sub_count > 0:
                self.get_logger().info('串口驱动 /step_cmd 订阅已就绪')
                return True
            self.get_logger().info(f'{self.args.step_cmd_topic} 暂无订阅者，请确认 rc_serial_driver 已启动')
            rclpy.spin_once(self, timeout_sec=0.2)
            time.sleep(0.8)
        return False

    def publish_speed_limit(self, speed):
        msg = SpeedLimit()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.percentage = False
        msg.speed_limit = float(speed)

        for _ in range(3):
            msg.header.stamp = self.get_clock().now().to_msg()
            self.speed_pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.05)
            time.sleep(0.05)

        if speed > 0.0:
            self.get_logger().info(f'速度限制已设置为 {speed:.2f} m/s')
        else:
            self.get_logger().info('速度限制已清除')

    def fill_pole_command(self, msg, waypoint):
        msg.pole_command_valid = True
        msg.pole_mode = int(waypoint.pole_mode)
        msg.pole_lift_front = float(waypoint.pole_lift_front)
        msg.pole_lift_back = float(waypoint.pole_lift_back)

    def publish_pole_command(self, waypoint):
        if self.args.skip_data_ai_commands:
            return
        msg = DataAI()
        self.fill_pole_command(msg, waypoint)
        for _ in range(3):
            self.data_ai_pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.05)
            time.sleep(0.05)
        self.get_logger().info(
            f'下发 pole / {waypoint.name}: mode={waypoint.pole_mode}, '
            f'lift=[{waypoint.pole_lift_front:.3f}, {waypoint.pole_lift_back:.3f}]'
        )

    def make_step_cmd(self, waypoint):
        msg = StepCmd()
        msg.template_id = int(waypoint.step_template)
        msg.travel_dir = int(waypoint.step_travel_dir)
        msg.target_yaw_rad = float(waypoint.step_target_yaw_rad)
        msg.yaw_tolerance_rad = float(waypoint.step_yaw_tolerance_rad)
        return msg

    def publish_step_msg(self, msg):
        self.step_cmd_pub.publish(msg)

    def publish_stop_step_command(self):
        msg = StepCmd()
        msg.template_id = 3  # PC_STEP_TEMPLATE_DESCEND_200_HEAD
        msg.travel_dir = PC_STEP_DIR_HEAD_FORWARD
        msg.target_yaw_rad = 0.0
        msg.yaw_tolerance_rad = DEFAULT_STEP_YAW_TOLERANCE_RAD
        self.publish_step_msg(msg)

    def start_step_command(self, index, waypoint):
        msg = self.make_step_cmd(waypoint)
        self.active_step_waypoint = waypoint
        self.active_step_cmd = msg
        self.active_step_done = False
        self.active_step_failed = False
        self.publish_step_msg(msg)
        rclpy.spin_once(self, timeout_sec=0.05)
        self.get_logger().info(
            f'[{index}/{len(self.waypoints)}] 开始持续下发台阶命令 {self.args.step_cmd_topic} / {waypoint.name}: '
            f'template={waypoint.step_template}, travel_dir={waypoint.step_travel_dir}, '
            f'target_yaw={waypoint.step_target_yaw_rad:.4f}rad, '
            f'tolerance={waypoint.step_yaw_tolerance_rad:.4f}rad'
        )

    def step_repeat_timer_callback(self):
        if self.active_step_done or self.active_step_cmd is None:
            return
        self.publish_step_msg(self.active_step_cmd)

    def finish_active_step(self, send_none, failed):
        if self.active_step_done:
            return
        if send_none:
            self.publish_stop_step_command()
            self.get_logger().info('已下发台阶停止模板 template=0')
        self.active_step_cmd = None
        self.active_step_waypoint = None
        self.active_step_done = True
        self.active_step_failed = bool(failed)

    def wait_for_active_step_done(self):
        while rclpy.ok() and not self.active_step_done:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.active_step_failed:
                return False
        return not self.active_step_failed

    def create_pose(self, waypoint):
        pose = PoseStamped()
        pose.header.frame_id = self.frame_id
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = waypoint.x
        pose.pose.position.y = waypoint.y
        pose.pose.position.z = 0.0
        pose.pose.orientation.x = 0.0
        pose.pose.orientation.y = 0.0
        pose.pose.orientation.z = math.sin(waypoint.yaw / 2.0)
        pose.pose.orientation.w = math.cos(waypoint.yaw / 2.0)
        return pose

    def feedback_callback(self, feedback_msg):
        now = time.time()
        if now - self.last_feedback_log_time < 1.0:
            return
        self.last_feedback_log_time = now

        feedback = feedback_msg.feedback
        distance = getattr(feedback, 'distance_remaining', None)
        recoveries = getattr(feedback, 'number_of_recoveries', None)
        if distance is not None:
            self.get_logger().info(
                f'剩余距离 {distance:.2f} m，恢复次数 {recoveries}'
            )

    def navigate_to(self, index, waypoint):
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = self.create_pose(waypoint)
        self.last_feedback_log_time = 0.0

        self.get_logger().info(
            f'[{index}/{len(self.waypoints)}] 导航到 {waypoint.name}: '
            f'x={waypoint.x:.3f}, y={waypoint.y:.3f}, yaw={waypoint.yaw:.3f}'
        )

        send_future = self.action_client.send_goal_async(
            goal_msg,
            feedback_callback=self.feedback_callback,
        )
        rclpy.spin_until_future_complete(self, send_future)
        self.current_goal_handle = send_future.result()

        if self.current_goal_handle is None or not self.current_goal_handle.accepted:
            self.get_logger().error(f'{waypoint.name} 目标被拒绝')
            return False

        result_future = self.current_goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        result = result_future.result()
        self.current_goal_handle = None

        if result is None:
            self.get_logger().error(f'{waypoint.name} 没有返回导航结果')
            return False

        if result.status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info(f'{waypoint.name} 到达成功')
            return True

        self.get_logger().error(
            f'{waypoint.name} 导航失败，status={result.status}'
        )
        return False

    def navigate_to_simple_move(self, index, waypoint):
        msg = NavGoal()
        msg.control_mode = int(self.args.simple_move_control_mode)
        msg.x = float(waypoint.x)
        msg.y = float(waypoint.y)
        msg.angle = float(waypoint.yaw)
        msg.max_speed = float(waypoint.speed if waypoint.speed is not None else 0.4)
        msg.tolerance = 0.4

        self.nav_status = None
        self.get_logger().info(
            f'[{index}/{len(self.waypoints)}] 通过 /nav_goal(mode={msg.control_mode}) 导航到 {waypoint.name}: '
            f'x={msg.x:.3f}, y={msg.y:.3f}, yaw={msg.angle:.3f}, max_speed={msg.max_speed:.2f}'
        )
        for _ in range(3):
            self.nav_goal_pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.05)
            time.sleep(0.05)

        last_log_time = 0.0
        seen_running = False
        accept_reached_after = time.time() + 0.5
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.nav_status is None:
                continue

            status = int(self.nav_status.status)
            if status == 1:
                seen_running = True
            if status == 2:
                if not seen_running and time.time() < accept_reached_after:
                    continue
                if self.nav_status.distance > msg.tolerance:
                    self.get_logger().warn(
                        f'{waypoint.name} 收到到达状态但距离={self.nav_status.distance:.2f} m '
                        f'> 容差={msg.tolerance:.2f} m，继续等待'
                    )
                    continue
                self.get_logger().info(f'{waypoint.name} 到达成功')
                return True
            if status == 3:
                self.get_logger().error(f'{waypoint.name} 导航失败: {self.nav_status.message}')
                return False

            now = time.time()
            if now - last_log_time >= 1.0:
                last_log_time = now
                self.get_logger().info(
                    f'{waypoint.name} 运行中，距离={self.nav_status.distance:.2f} m'
                )

    def cancel_current_goal(self):
        if self.current_goal_handle is None:
            return
        self.get_logger().warn('正在取消当前导航目标...')
        cancel_future = self.current_goal_handle.cancel_goal_async()
        rclpy.spin_until_future_complete(self, cancel_future, timeout_sec=3.0)
        self.current_goal_handle = None

    def run(self):
        if self.args.backend == 'nav2':
            if not self.wait_for_nav2():
                return False
        else:
            if not self.wait_for_simple_move():
                return False
            if not self.wait_for_velocity_pipeline():
                return False

        if self.has_step_commands():
            if not self.wait_for_step_cmd_subscriber():
                return False

        all_ok = True
        for index, waypoint in enumerate(self.waypoints, start=1):
            if waypoint.speed is not None:
                self.publish_speed_limit(waypoint.speed)
            self.publish_pole_command(waypoint)

            if self.args.backend == 'nav2':
                ok = self.navigate_to(index, waypoint)
            else:
                ok = self.navigate_to_simple_move(index, waypoint)
            if not ok:
                all_ok = False
                if not self.args.continue_on_failure:
                    break

            if not self.wait_for_active_step_done():
                all_ok = False
                if not self.args.continue_on_failure:
                    break

            if (
                self.has_step_commands()
                and waypoint.step_template != PC_STEP_TEMPLATE_NONE
                and index < len(self.waypoints)
            ):
                self.start_step_command(index, waypoint)

            if ok and waypoint.wait_time > 0.0:
                self.get_logger().info(f'到点等待 {waypoint.wait_time:.1f} 秒')
                time.sleep(waypoint.wait_time)

        if all_ok:
            self.wait_for_active_step_done()
            self.get_logger().info('所有实机导航航点执行完成')
        else:
            self.get_logger().warn('实机导航航点未全部完成')
        return all_ok


def main(argv=None):
    if argv is None:
        argv = sys.argv

    args, ros_args = parse_cli_args(argv)
    path, frame_id, default_speed, pole_config, waypoints = load_waypoints(
        args.waypoints_file,
        args.speed,
        args.frame_id,
        args.max_speed,
    )

    print(f'航点文件: {path}')
    print(f'坐标系: {frame_id}')
    print(f'默认速度: {default_speed:.2f} m/s')
    print(
        f'pole: mode={pole_config.mode}, '
        f'lift=[{pole_config.lift_front:.3f}, {pole_config.lift_back:.3f}]'
    )
    for index, waypoint in enumerate(waypoints, start=1):
        speed_text = '不修改' if waypoint.speed is None else f'{waypoint.speed:.2f} m/s'
        step_text = ''
        if waypoint.step_template != PC_STEP_TEMPLATE_NONE:
            step_text = (
                f', arrive_then_step_template={waypoint.step_template}, '
                f'travel_dir={waypoint.step_travel_dir}, '
                f'step_yaw={waypoint.step_target_yaw_rad:.4f}rad'
            )
        print(
            f'{index}. {waypoint.name}: x={waypoint.x:.3f}, y={waypoint.y:.3f}, '
            f'yaw={waypoint.yaw:.3f}, speed={speed_text}, wait={waypoint.wait_time:.1f}s'
            f', pole_mode={waypoint.pole_mode}, '
            f'pole_lift=[{waypoint.pole_lift_front:.3f}, {waypoint.pole_lift_back:.3f}]'
            f'{step_text}'
        )

    if args.list_only:
        return 0

    rclpy.init(args=ros_args)
    node = Rc26Nav(args, frame_id, pole_config, waypoints)
    ok = False
    try:
        ok = node.run()
    except KeyboardInterrupt:
        node.get_logger().warn('收到 Ctrl+C，停止脚本')
        node.cancel_current_goal()
    finally:
        if rclpy.ok() and not node.active_step_done:
            node.finish_active_step(send_none=True, failed=True)
        if rclpy.ok() and not args.keep_speed_limit:
            node.publish_speed_limit(0.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
