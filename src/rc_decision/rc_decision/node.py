from __future__ import annotations

import math
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Optional

import rclpy
import yaml
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from rclpy.node import Node

from geometry_msgs.msg import Twist
from rc_msgs.msg import DataAI, DataMCU, NavGoal, NavStatus, StepCmd
from sensor_msgs.msg import Imu


PC_STEP_TEMPLATE_NONE = 0
PC_STEP_TEMPLATE_ASCEND_200_HEAD = 1
PC_STEP_TEMPLATE_DESCEND_200_HEAD = 3
PC_STEP_DIR_HEAD_FORWARD = 0
DEFAULT_POLE_MODE = 1
DEFAULT_POLE_LIFT = 3.0
PC_FEEDBACK_STEP = 0x92

PC_STEP_STATE_PREALIGN = 1
PC_STEP_STATE_RUNNING = 2
PC_STEP_STATE_SUCCESS = 3
PC_STEP_STATE_FAIL = 4
PC_STEP_STATE_ABORT = 5

PC_STEP_RESULT_NONE = 0
PC_STEP_RESULT_RUNNING = 1
PC_STEP_RESULT_SUCCESS = 2
PC_STEP_RESULT_FAIL = 3
PC_STEP_RESULT_ABORTED = 4

NAV_STATUS_REACHED = 2
NAV_STATUS_FAILED = 3


@dataclass(frozen=True)
class Waypoint:
    name: str
    x: float
    y: float
    speed: Optional[float]
    tolerance: Optional[float]


@dataclass(frozen=True)
class MissionAction:
    """一段台阶任务。

    1. start_waypoint_index: 台阶动作开始前，先导航到这个航点。
    2. nav_yaw_deg: 导航到起始航点时要求达到的车身 yaw。
    3. step_template: 起始航点到终止航点之间要发给下位机的台阶模板。
    4. step_yaw_deg: 发台阶模板时一起下发给下位机的目标 yaw。
    5. end_waypoint_index: 台阶模板执行完成后，车辆理论上到达的航点。
    6. post_step_yaw_deg: 如果不为空，台阶完成后先在终止航点原地转到这个 yaw，再进入下一段。
    7. travel_dir: 台阶行进方向，0=头部向前，1=尾部向前。
    """

    index: int
    start_waypoint_index: int
    end_waypoint_index: int
    nav_yaw_deg: float
    step_template: int
    step_yaw_deg: float
    post_step_yaw_deg: Optional[float] = None
    travel_dir: int = PC_STEP_DIR_HEAD_FORWARD
    comment: str = ""


def _normalize_deg(angle: float) -> float:
    return (angle + 180.0) % 360.0 - 180.0


def _default_waypoints_file() -> str:
    try:
        share_dir = Path(get_package_share_directory("rc_nav_bringup"))
        return str(share_dir / "waypoints" / "RC_2026.yaml")
    except (PackageNotFoundError, LookupError):
        src_dir = Path(__file__).resolve().parents[2]
        return str(src_dir / "rc_nav" / "rc_nav_bringup" / "waypoints" / "RC_2026.yaml")


class DecisionNode(Node):
    def __init__(self) -> None:
        super().__init__("rc_decision")

        self.declare_parameter("waypoints_file", _default_waypoints_file())
        self.declare_parameter("default_speed", 0.4)
        self.declare_parameter("waypoint_tolerance", 0.15)
        self.declare_parameter("yaw_tolerance_deg", 3.0)
        self.declare_parameter("step_yaw_tolerance_rad", 0.0872664626)
        self.declare_parameter("nav_control_mode", 1)
        self.declare_parameter("publish_rate_hz", 10.0)
        self.declare_parameter("data_ai_topic", "/data_ai")
        self.declare_parameter("step_cmd_topic", "/step_cmd")
        self.declare_parameter("data_mcu_topic", "/data_mcu")
        self.declare_parameter("nav_goal_topic", "/nav_goal")
        self.declare_parameter("nav_status_topic", "/nav_status")

        self._default_speed = float(self.get_parameter("default_speed").value)
        self._default_tolerance = float(self.get_parameter("waypoint_tolerance").value)
        self._yaw_tolerance_deg = float(self.get_parameter("yaw_tolerance_deg").value)
        self._step_yaw_tolerance_rad = float(self.get_parameter("step_yaw_tolerance_rad").value)
        self._nav_control_mode = int(self.get_parameter("nav_control_mode").value)
        self._pole_mode = DEFAULT_POLE_MODE
        self._pole_lift_front = DEFAULT_POLE_LIFT
        self._pole_lift_back = DEFAULT_POLE_LIFT

        self._data_ai_pub = self.create_publisher(
            DataAI, str(self.get_parameter("data_ai_topic").value), 10)
        self._step_cmd_pub = self.create_publisher(
            StepCmd, str(self.get_parameter("step_cmd_topic").value), 10)
        self._nav_goal_pub = self.create_publisher(
            NavGoal, str(self.get_parameter("nav_goal_topic").value), 10)
        self._data_mcu_sub = self.create_subscription(
            DataMCU,
            str(self.get_parameter("data_mcu_topic").value),
            self._on_mcu,
            10,
        )
        self._nav_status_sub = self.create_subscription(
            NavStatus,
            str(self.get_parameter("nav_status_topic").value),
            self._on_nav_status,
            10,
        )
        self._imu_sub = self.create_subscription(
            Imu,
            "/imu/data",
            self._on_imu,
            10,
        )

        self._waypoints: list[Waypoint] = []
        self._mission: list[MissionAction] = []
        self._mission_index = 0
        self._state = "IDLE"
        self._state_enter_time = time.monotonic()
        self._nav_status: Optional[NavStatus] = None
        self._last_step_feedback_time = 0.0
        self._last_step_result = PC_STEP_RESULT_NONE
        self._last_step_state = 0
        self._last_step_template = PC_STEP_TEMPLATE_NONE
        self._step_command_time = 0.0
        self._waiting_step_template: Optional[int] = None
        self._seen_step_running = False
        self._abort_sent_none = False

        self._load_mission()

        period = 1.0 / max(float(self.get_parameter("publish_rate_hz").value), 1.0)
        self._timer = self.create_timer(period, self._tick)

        # 订阅导航速度，用于转发到底盘
        self._cmd_vel_move_sub = self.create_subscription(
            Twist,
            "/cmd_vel_move",
            self._on_cmd_vel_move,
            10,
        )
        self._last_cmd_vel = Twist()
        self._last_cmd_vel_time = 0.0
        self._last_imu_yaw = 0.0
        self.get_logger().info(
            f"decision ready: waypoints={len(self._waypoints)}, actions={len(self._mission)}"
        )

    def destroy_node(self) -> bool:
        if self._state not in ("DONE", "ABORTED"):
            self._publish_step_command(PC_STEP_TEMPLATE_NONE, self._current_step_yaw_deg())
        return super().destroy_node()

    def _load_mission(self) -> None:
        raw_path = Path(str(self.get_parameter("waypoints_file").value)).expanduser()
        path = raw_path if raw_path.is_absolute() else Path.cwd() / raw_path
        if not path.exists() and not raw_path.is_absolute():
            fallback = Path(_default_waypoints_file())
            if fallback.exists():
                path = fallback

        try:
            with path.open("r", encoding="utf-8") as f:
                data = yaml.safe_load(f) or {}
        except OSError as exc:
            self._state = "ABORTED"
            self.get_logger().error(f"waypoints 加载失败: {path}: {exc}")
            return

        self._load_pole_lift_config(data)

        raw_waypoints = data.get("waypoints", [])
        for index, raw in enumerate(raw_waypoints, start=1):
            if "x" not in raw or "y" not in raw:
                self.get_logger().warn(f"跳过缺少 x/y 的航点 {index}")
                continue
            self._waypoints.append(Waypoint(
                name=str(raw.get("name", f"p{index}")),
                x=float(raw["x"]),
                y=float(raw["y"]),
                speed=float(raw["speed"]) if raw.get("speed") is not None else None,
                tolerance=float(raw["tolerance"]) if raw.get("tolerance") is not None else None,
            ))

        # 台阶任务表按“航点 A -> 航点 B”写，index 是人工调试时看的阶段号。
        #
        # 执行规则：
        # 1. 先导航到 start_waypoint_index，并检查 nav_yaw_deg 已到位。
        # 2. 再发布 step_template 到 /step_cmd，由串口节点转成 PC_CMD_STEP 发给下位机。
        # 3. 进入 WAIT_STEP_RESULT，只等待 PC_FEEDBACK_STEP / PC_StepFeedback_t。
        # 4. 只有收到 PC_STEP_RESULT_SUCCESS 才能进入下一阶段。
        # 5. 如果该阶段有 post_step_yaw_deg，则成功后先转向，再进入下一阶段。
        self._mission = [
            # 1. 航点 1 -> 2：车头向前，上 200 台阶，yaw 保持 -8.5deg。
            MissionAction(
                1, 0, 1, -8.5,
                PC_STEP_TEMPLATE_ASCEND_200_HEAD,
                -8.5,
                comment="航点1->2 上200台阶",
            ),
            # 2. 航点 2 -> 3：车头向前，上 200 台阶，继续保持 -8.5deg。
            MissionAction(
                2, 1, 2, -8.5,
                PC_STEP_TEMPLATE_ASCEND_200_HEAD,
                -8.5,
                comment="航点2->3 上200台阶",
            ),
            # 3. 航点 3 -> 4：车头向前，上 200 台阶，继续保持 -8.5deg。
            MissionAction(
                3, 2, 3, -8.5,
                PC_STEP_TEMPLATE_ASCEND_200_HEAD,
                -8.5,
                comment="航点3->4 上200台阶",
            ),
            # 4. 航点 4 -> 5：先按 -8.5deg 下 200 台阶，完成后在航点 5 转到 -96.3deg。
            MissionAction(
                4, 3, 4, -8.5,
                PC_STEP_TEMPLATE_DESCEND_200_HEAD,
                -8.5,
                post_step_yaw_deg=-96.3,
                comment="航点4->5 下200台阶，完成后转向-96.3deg",
            ),
            # 5. 航点 5 -> 6：转到 -96.3deg 后再下 200 台阶，完成后在航点 6 转到 -179.4deg。
            MissionAction(
                5, 4, 5, -96.3,
                PC_STEP_TEMPLATE_DESCEND_200_HEAD,
                -96.3,
                post_step_yaw_deg=-179.4,
                comment="航点5->6 下200台阶，完成后转向-179.4deg",
            ),
            # 6. 航点 6 -> 7：转到 -179.4deg 后，上 200 台阶。
            MissionAction(
                6, 5, 6, -179.4,
                PC_STEP_TEMPLATE_ASCEND_200_HEAD,
                -179.4,
                comment="航点6->7 上200台阶",
            ),
            # 7. 航点 7 -> 8：保持 -179.4deg，下 200 台阶。
            MissionAction(
                7, 6, 7, -179.4,
                PC_STEP_TEMPLATE_DESCEND_200_HEAD,
                -179.4,
                comment="航点7->8 下200台阶",
            ),
        ]

        required_waypoint_count = max(action.end_waypoint_index for action in self._mission) + 1
        if len(self._waypoints) < required_waypoint_count:
            self._state = "ABORTED"
            self.get_logger().error(
                f"waypoints 需要至少 {required_waypoint_count} 个点，当前只有 {len(self._waypoints)} 个"
            )
            return

        self.get_logger().info(f"已加载航点文件: {path}")
        self.get_logger().info(
            f"pole command: mode={self._pole_mode}, "
            f"lift=[{self._pole_lift_front:.3f}, {self._pole_lift_back:.3f}]"
        )

    def _load_pole_lift_config(self, data: dict) -> None:
        self._pole_mode = int(round(float(data.get("mode", data.get("pole_mode", DEFAULT_POLE_MODE)))))

        raw_lift = data.get("pole_lift", DEFAULT_POLE_LIFT)
        if isinstance(raw_lift, (list, tuple)):
            if not raw_lift:
                self.get_logger().warn("pole_lift 为空，使用默认值 3.0")
                self._pole_lift_front = DEFAULT_POLE_LIFT
                self._pole_lift_back = DEFAULT_POLE_LIFT
                return
            self._pole_lift_front = float(raw_lift[0])
            self._pole_lift_back = float(raw_lift[1]) if len(raw_lift) > 1 else self._pole_lift_front
            return

        self._pole_lift_front = float(raw_lift)
        self._pole_lift_back = float(raw_lift)

    def _on_mcu(self, msg: DataMCU) -> None:
        # 只处理串口驱动从 PC_FEEDBACK_STEP(0x92) 解析出来的 PC_StepFeedback_t。
        # 其他 /data_mcu 消息可能是底盘反馈或状态反馈，里面的 step_* 字段可能只是旧值，
        # 不能拿来判断“台阶任务完成”。
        if int(msg.feedback_cmd) != PC_FEEDBACK_STEP:
            return

        # 记录本次台阶反馈。后面 _fresh_step_terminal_result() 会用时间戳判断：
        # 这条反馈必须晚于本次台阶指令发布时间，才算本次任务的新反馈。
        self._last_step_feedback_time = time.monotonic()
        self._last_step_result = int(msg.step_result)
        self._last_step_state = int(msg.step_state)
        self._last_step_template = int(msg.step_template)

        # 下位机进入 PREALIGN/RUNNING 后，说明模板确实被执行过。
        # 这样可以避免刚发命令时误把旧的 SUCCESS 当成本次完成。
        if self._last_step_result == PC_STEP_RESULT_RUNNING or self._last_step_state in (
            PC_STEP_STATE_PREALIGN,
            PC_STEP_STATE_RUNNING,
        ):
            self._seen_step_running = True

    def _on_imu(self, msg: Imu) -> None:
        q = msg.orientation
        if q.w == 0 and q.x == 0 and q.y == 0 and q.z == 0:
            return
        _, _, self._last_imu_yaw = self._quaternion_to_euler(q.w, q.x, q.y, q.z)

    def _quaternion_to_euler(self, qw: float, qx: float, qy: float, qz: float) -> tuple:
        """将四元数转换为 roll, pitch, yaw（弧度）"""
        import math
        # Roll (x-axis rotation)
        sinr_cosp = 2 * (qw * qx + qy * qz)
        cosr_cosp = 1 - 2 * (qx * qx + qy * qy)
        roll = math.atan2(sinr_cosp, cosr_cosp)
        # Pitch (y-axis rotation)
        sinp = 2 * (qw * qy - qz * qx)
        if abs(sinp) >= 1:
            pitch = math.copysign(math.pi / 2, sinp)
        else:
            pitch = math.asin(sinp)
        # Yaw (z-axis rotation)
        siny_cosp = 2 * (qw * qz + qx * qy)
        cosy_cosp = 1 - 2 * (qy * qy + qz * qz)
        yaw = math.atan2(siny_cosp, cosy_cosp)
        return roll, pitch, yaw

    def _on_nav_status(self, msg: NavStatus) -> None:
        self._nav_status = msg

    def _on_cmd_vel_move(self, msg: Twist) -> None:
        self._last_cmd_vel = msg
        self._last_cmd_vel_time = time.monotonic()

    def _current_action(self) -> MissionAction:
        return self._mission[self._mission_index]

    def _current_waypoint(self) -> Waypoint:
        return self._waypoints[self._current_action().start_waypoint_index]

    def _current_step_yaw_deg(self) -> float:
        if not self._mission or self._mission_index >= len(self._mission):
            return 0.0
        action = self._current_action()
        return action.post_step_yaw_deg if action.post_step_yaw_deg is not None else action.step_yaw_deg

    def _set_state(self, state: str) -> None:
        if self._state != state:
            self.get_logger().info(f"state: {self._state} -> {state}")
            self._state = state
            self._state_enter_time = time.monotonic()

    def _publish_nav_goal(self, action: MissionAction, waypoint_index: int, yaw_deg: float) -> None:
        wp = self._waypoints[waypoint_index]
        msg = NavGoal()
        msg.control_mode = self._nav_control_mode
        msg.x = wp.x
        msg.y = wp.y
        msg.angle = math.radians(yaw_deg)
        msg.max_speed = float(wp.speed if wp.speed is not None else self._default_speed)
        msg.tolerance = float(wp.tolerance if wp.tolerance is not None else self._default_tolerance)
        self._nav_goal_pub.publish(msg)
        self.get_logger().info(
            f"阶段{action.index} {action.comment}: 导航到航点 {waypoint_index + 1} {wp.name}, "
            f"x={wp.x:.3f}, y={wp.y:.3f}, yaw={yaw_deg:.1f}deg"
        )

    def _publish_start_nav_goal(self, action: MissionAction) -> None:
        # 阶段开始：去本阶段起始航点，准备发台阶模板。
        self._publish_nav_goal(action, action.start_waypoint_index, action.nav_yaw_deg)

    def _publish_end_yaw_goal(self, action: MissionAction, yaw_deg: float) -> None:
        # 阶段完成后的转向：位置保持在本阶段终止航点，只改变 yaw。
        self._publish_nav_goal(action, action.end_waypoint_index, yaw_deg)

    def _fill_pole_command(self, msg: DataAI) -> None:
        msg.pole_command_valid = True
        msg.pole_mode = self._pole_mode
        msg.pole_lift_front = self._pole_lift_front
        msg.pole_lift_back = self._pole_lift_back

    def _publish_pole_command(self) -> None:
        msg = DataAI()
        self._fill_pole_command(msg)
        self._data_ai_pub.publish(msg)

        self.get_logger().info(
            f"发送极坐标命令 mode={self._pole_mode}, "
            f"lift=[{self._pole_lift_front:.3f}, {self._pole_lift_back:.3f}]"
        )

    def _publish_combined_data_ai(self) -> None:
        """每周期发布 /data_ai，包含底盘速度和极坐标兼容字段。"""
        msg = DataAI()

        # 底盘速度：从导航速度获取，vy限速0.2
        msg.vx = float(self._last_cmd_vel.linear.x)
        msg.vy = max(min(float(self._last_cmd_vel.linear.y), 0.2), -0.2)
        msg.wz = -float(self._last_cmd_vel.angular.z)

        # 极坐标命令
        self._fill_pole_command(msg)

        # 台阶命令现在走独立 /step_cmd。这里保留 false，兼容仍订阅 /data_ai 的旧串口节点。
        msg.step_command_valid = False
        msg.step_template = 0
        msg.step_travel_dir = PC_STEP_DIR_HEAD_FORWARD
        msg.step_target_yaw_rad = 0.0
        msg.step_yaw_tolerance_rad = self._step_yaw_tolerance_rad

        self._data_ai_pub.publish(msg)

    def _publish_step_cmd_frame(self, template_id: int, action: MissionAction) -> StepCmd:
        msg = StepCmd()
        msg.template_id = int(template_id)
        msg.travel_dir = action.travel_dir  # 使用动作定义的方向
        msg.target_yaw_rad = math.radians(action.step_yaw_deg)  # 使用动作定义的目标yaw
        msg.yaw_tolerance_rad = self._step_yaw_tolerance_rad
        self._step_cmd_pub.publish(msg)
        return msg

    def _publish_waiting_step_command(self) -> None:
        if self._waiting_step_template is None:
            return
        self._publish_step_cmd_frame(self._waiting_step_template, self._current_action())

    def _publish_step_command(self, template_id: int, yaw_deg: float) -> None:
        # 发布自动台阶命令到 /step_cmd。
        #
        # 数据流：
        # 1. 本节点发布 StepCmd。
        # 2. rc_serial_driver 收到 /step_cmd 后调用 write_step_cmd()。
        # 3. write_step_cmd() 组 PC_CMD_STEP(0x12) 串口帧发给下位机。
        # 4. 下位机执行完成后回 PC_FEEDBACK_STEP(0x92)。
        action = self._current_action()
        msg = self._publish_step_cmd_frame(template_id, action)

        self._step_command_time = time.monotonic()
        self._waiting_step_template = int(template_id)
        self._seen_step_running = False
        self.get_logger().info(
            f"阶段{action.index} {action.comment}: "
            f"发送台阶模板到 /step_cmd template={template_id}, travel_dir={action.travel_dir}, "
            f"target_yaw={msg.target_yaw_rad:.4f}rad({action.step_yaw_deg:.1f}deg), "
            f"yaw_tolerance={msg.yaw_tolerance_rad:.4f}rad, "
            f"pole_mode={self._pole_mode}, "
            f"pole_lift=[{self._pole_lift_front:.3f}, {self._pole_lift_back:.3f}]"
        )

    def _yaw_reached(self, target_yaw_deg: float) -> bool:
        if self._nav_status is None:
            return False
        current_yaw_deg = math.degrees(float(self._nav_status.current_angle))
        error = abs(_normalize_deg(current_yaw_deg - target_yaw_deg))
        return error <= self._yaw_tolerance_deg

    def _nav_reached(self, yaw_deg: float) -> bool:
        if self._nav_status is None:
            return False
        if int(self._nav_status.status) == NAV_STATUS_FAILED:
            self._abort("导航状态失败")
            return False
        return int(self._nav_status.status) == NAV_STATUS_REACHED and self._yaw_reached(yaw_deg)

    def _nav_position_reached(self) -> bool:
        """只检查位置是否到达，不检查yaw"""
        if self._nav_status is None:
            return False
        if int(self._nav_status.status) == NAV_STATUS_FAILED:
            self._abort("导航状态失败")
            return False
        return int(self._nav_status.status) == NAV_STATUS_REACHED

    def _yaw_reached_for_turning(self, target_yaw_deg: float) -> bool:
        """只检查 yaw 是否到达（用于转向完成判断）"""
        if self._nav_status is None:
            return False
        current_yaw_deg = math.degrees(float(self._nav_status.current_angle))
        error = abs(_normalize_deg(current_yaw_deg - target_yaw_deg))
        return error <= self._yaw_tolerance_deg

    def _fresh_step_terminal_result(self) -> Optional[int]:
        # 等待台阶结果时，必须同时满足下面几层过滤，才允许状态机往后走。
        #
        # 1. 必须已经发过台阶模板。
        if self._waiting_step_template is None:
            return None
        # 2. 必须是本次台阶指令之后收到的新反馈。
        if self._last_step_feedback_time < self._step_command_time:
            return None
        # 3. FAIL/ABORTED 是终止结果，立即返回，让上层进入 ABORTED。
        if self._last_step_result in (PC_STEP_RESULT_FAIL, PC_STEP_RESULT_ABORTED):
            return self._last_step_result
        # 4. 反馈模板号必须和本次等待的模板一致。
        if self._last_step_template != self._waiting_step_template:
            return None

        # 5. PREALIGN/RUNNING 表示下位机还在执行，继续等待。
        if self._last_step_result == PC_STEP_RESULT_RUNNING or self._last_step_state in (
            PC_STEP_STATE_PREALIGN,
            PC_STEP_STATE_RUNNING,
        ):
            self._seen_step_running = True
            return None

        # 6. SUCCESS 才能放行下一阶段。额外保留 0.2s 保护，防止刚发命令就吃到旧成功值。
        if self._last_step_result in (
            PC_STEP_RESULT_SUCCESS,
        ):
            if self._seen_step_running or time.monotonic() - self._step_command_time > 0.2:
                return self._last_step_result
        return None

    def _advance_to_next_action(self) -> None:
        # 当前阶段完成：清掉等待模板号，切到下一段航点 A->B。
        self._waiting_step_template = None
        self._mission_index += 1
        if self._mission_index >= len(self._mission):
            self._set_state("DONE")
            self.get_logger().info("全部航点和台阶动作完成")
            return

        self._publish_start_nav_goal(self._current_action())
        self._set_state("NAVIGATING")

    def _abort(self, reason: str) -> None:
        # 任何导航失败、台阶失败或台阶中止都会走这里。
        # 发送 PC_STEP_TEMPLATE_NONE 用来通知下位机退出/清空当前台阶模板。
        if self._state == "ABORTED":
            return
        self.get_logger().error(reason)
        if not self._abort_sent_none:
            self._publish_step_command(PC_STEP_TEMPLATE_NONE, self._current_step_yaw_deg())
            self._abort_sent_none = True
        self._set_state("ABORTED")

    def _tick(self) -> None:
        # 主状态机，每个 timer 周期执行一次。
        #
        # 状态流转：
        # 1. IDLE -> NAVIGATING
        #    发布本阶段起始航点和进入台阶前 yaw。
        # 2. NAVIGATING -> TURNING_BEFORE_STEP 或 WAIT_STEP_RESULT
        #    到达起始航点后，如果 yaw 已满足 step_yaw_deg，直接发台阶模板；
        #    如果 yaw 未满足，先补一次原地转向。
        # 3. TURNING_BEFORE_STEP -> WAIT_STEP_RESULT
        #    转向完成后发台阶模板。
        # 4. WAIT_STEP_RESULT -> TURNING_AFTER_STEP 或下一阶段
        #    只根据 PC_StepFeedback_t 判断。SUCCESS 才能继续，FAIL/ABORTED 会停机。
        # 5. TURNING_AFTER_STEP -> 下一阶段
        #    用于第 4、5 段：台阶完成后先转到 -96.3 或 -179.4，再继续。
        #
        # 每周期都发布 /data_ai，包含底盘速度和极坐标；台阶命令单独走 /step_cmd。
        self._publish_combined_data_ai()

        if self._state == "ABORTED" or not self._mission:
            return
        if self._state == "DONE":
            return

        if self._state == "IDLE":
            self._publish_start_nav_goal(self._current_action())
            self._set_state("NAVIGATING")
            return

        action = self._current_action()

        if self._state == "NAVIGATING":
            # 1. 还没到起始航点，继续等导航节点回 REACHED。
            if not self._nav_reached(action.nav_yaw_deg):
                return
            # 2. 到点且 yaw 已经满足台阶模板需要，直接发模板。
            if self._yaw_reached(action.step_yaw_deg):
                self._publish_step_command(action.step_template, action.step_yaw_deg)
                self._set_state("WAIT_STEP_RESULT")
            else:
                # 3. 到点但 yaw 不满足，留在起始航点补一次转向。
                self._publish_nav_goal(action, action.start_waypoint_index, action.step_yaw_deg)
                self._set_state("TURNING_BEFORE_STEP")
            return

        if self._state == "TURNING_BEFORE_STEP":
            # 转向到 step_yaw_deg 后，才允许发台阶模板。
            if self._nav_reached(action.step_yaw_deg):
                self._publish_step_command(action.step_template, action.step_yaw_deg)
                self._set_state("WAIT_STEP_RESULT")
            return

        if self._state == "WAIT_STEP_RESULT":
            # 等待下位机执行时持续重发当前台阶模板，让 /data_pc 能稳定看到 command_cmd=18。
            self._publish_waiting_step_command()

            # 条件1：到达终止航点（只检查位置，不检查yaw），认为台阶完成
            if self._nav_position_reached():
                if action.post_step_yaw_deg is not None:
                    # 第 4、5 段会走这里：台阶完成后，先在终止航点转向。
                    self._publish_end_yaw_goal(action, action.post_step_yaw_deg)
                    self._set_state("TURNING_AFTER_STEP")
                else:
                    self._advance_to_next_action()
                return

            # 条件2：收到 SUCCESS
            result = self._fresh_step_terminal_result()
            if result == PC_STEP_RESULT_SUCCESS:
                if action.post_step_yaw_deg is not None:
                    self._publish_end_yaw_goal(action, action.post_step_yaw_deg)
                    self._set_state("TURNING_AFTER_STEP")
                else:
                    self._advance_to_next_action()
                return
            if result == PC_STEP_RESULT_FAIL:
                self._abort("收到 PC_STEP_RESULT_FAIL，已发送 PC_STEP_TEMPLATE_NONE")
                return
            if result == PC_STEP_RESULT_ABORTED:
                self._abort("收到 PC_STEP_RESULT_ABORTED，已发送 PC_STEP_TEMPLATE_NONE")
            return

        if self._state == "TURNING_AFTER_STEP":
            # 完成台阶后的补转向，然后开始下一段。
            # 转向完成只检查 yaw 是否到达，不检查位置
            target_yaw = action.post_step_yaw_deg if action.post_step_yaw_deg is not None else action.step_yaw_deg
            if self._yaw_reached_for_turning(target_yaw):
                self._advance_to_next_action()


def main(args: Optional[list[str]] = None) -> None:
    rclpy.init(args=args)
    node = DecisionNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
