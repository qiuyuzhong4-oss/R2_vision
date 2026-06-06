# R2 任务节点框架设计

本文档描述 R2 从出生点到放矿点的任务节点框架。目标不是把所有逻辑塞进一个脚本，而是拆成几个边界清晰的 ROS2 节点，让导航、取武器头、梅林路径规划、台阶触发和串口动作各自负责一块。

## 任务流程

```text
1. 出生点
2. 导航到取武器头点
3. 取武器头
4. 等待对接
5. 对接完成后进入梅林阶段
6. 梅林路径规划并执行，包括入口点和出口点决定
7. 到三区，执行两个固定航点
8. 跑到放矿点
9. 任务结束，后续可接放矿动作
```

## 总体节点图

```mermaid
flowchart LR
    Operator[遥控器/裁判/上层输入] --> Mission[mission_manager_node]
    Mission --> Weapon[weapon_head_node]
    Mission --> Route[route_executor_node]
    Mission --> MerlinAdapter[merlin_route_adapter_node]

    MerlinAdapter -->|/operator/kfs_info| KFS[kfs_planner_node 已有]
    KFS -->|/r2/waypoint_sequence| MerlinAdapter
    KFS -->|/r2/step_sequence| Step[step_node 已有]
    KFS -->|/r2/plan_status| MerlinAdapter

    MerlinAdapter -->|动态梅林航点| Route
    Route -->|/nav_goal| SimpleMove[rc_simpal_move 已有]
    SimpleMove -->|/nav_status| Route
    SimpleMove -->|/cmd_vel_move| Serial[rc_serial_driver 已有]

    Step -->|/step_cmd| Serial
    Weapon -->|/data_ai 或 /step_cmd| Serial
    Serial -->|/data_mcu| Weapon
    Serial -->|/data_mcu| Step
    Serial -->|/data_mcu| Mission

    Route -->|阶段完成/失败| Mission
    Weapon -->|取武器头/对接状态| Mission
    MerlinAdapter -->|规划完成/失败| Mission
```

## 状态机设计

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> NAV_TO_WEAPON: 收到 start
    NAV_TO_WEAPON --> WEAPON_PICK: 到达取武器头点
    WEAPON_PICK --> WAIT_DOCKING: 取武器头动作完成
    WAIT_DOCKING --> REQUEST_MERLIN_PLAN: 对接完成
    REQUEST_MERLIN_PLAN --> EXEC_MERLIN_ROUTE: 梅林规划成功
    EXEC_MERLIN_ROUTE --> NAV_ZONE3_A: 到达梅林出口
    NAV_ZONE3_A --> NAV_ZONE3_B: 到达三区航点1
    NAV_ZONE3_B --> NAV_ORE_DROP: 到达三区航点2
    NAV_ORE_DROP --> FINISHED: 到达放矿点

    NAV_TO_WEAPON --> FAILED: 导航失败超过重试次数
    WEAPON_PICK --> FAILED: 机构动作失败
    WAIT_DOCKING --> FAILED: 对接超时或失败
    REQUEST_MERLIN_PLAN --> FAILED: 无可行路径
    EXEC_MERLIN_ROUTE --> FAILED: 导航/台阶失败
    NAV_ZONE3_A --> FAILED: 导航失败
    NAV_ZONE3_B --> FAILED: 导航失败
    NAV_ORE_DROP --> FAILED: 导航失败
    FAILED --> IDLE: 人工复位
    FINISHED --> IDLE: reset
```

## 新增节点

### 1. mission_manager_node

任务总控节点，只负责状态机和阶段切换，不直接写底盘速度。

职责：

- 读取 `mission.yaml` 中的任务航点、超时、重试次数和动作参数。
- 按状态机触发取武器头、梅林规划、固定航点执行。
- 监听各子节点状态，决定进入下一阶段、重试或失败。
- 发布任务总状态，方便 RViz、日志或上层控制查看。

建议话题：

| 方向 | 话题 | 类型 | 说明 |
| --- | --- | --- | --- |
| 订阅 | `/r2/mission_cmd` | `std_msgs/String` | `start`、`pause`、`resume`、`reset`、`skip_current` |
| 发布 | `/r2/mission_state` | `std_msgs/String` | JSON 字符串，包含当前状态、阶段、错误码 |
| 发布 | `/r2/route_command` | `std_msgs/String` | 给 `route_executor_node` 的执行命令 |
| 发布 | `/r2/weapon_command` | `std_msgs/String` | 给 `weapon_head_node` 的动作命令 |
| 发布 | `/r2/merlin_command` | `std_msgs/String` | 请求梅林规划或重规划 |
| 订阅 | `/r2/route_state` | `std_msgs/String` | 航点执行状态 |
| 订阅 | `/r2/weapon_state` | `std_msgs/String` | 取武器头/对接状态 |
| 订阅 | `/r2/merlin_state` | `std_msgs/String` | 梅林规划状态 |
| 订阅 | `/data_mcu` | `rc_msgs/DataMCU` | 可选，用于兜底监控机构反馈 |

状态字段建议：

```json
{
  "state": "EXEC_MERLIN_ROUTE",
  "active_phase": "merlin",
  "active_goal": "cell_4_to_cell_7",
  "retry_count": 0,
  "last_error": ""
}
```

### 2. route_executor_node

统一执行航点序列。它只关心“把一组点按顺序跑完”，不关心这些点来自固定 YAML 还是梅林规划。

职责：

- 订阅 `mission_manager_node` 的执行命令。
- 支持执行固定航点组：`weapon_pick_point`、`zone3_a`、`zone3_b`、`ore_drop`。
- 支持执行梅林动态航点组：来自 `/r2/waypoint_sequence` 的 `[kind, src, dst, x, y, yaw, step_height_cm, pole_mode, pole_lift_front, pole_lift_back]`。
- 将每个航点转换成 `/nav_goal`，交给已有 `rc_simpal_move`。
- 监听 `/nav_status`，判断到达、失败、超时。
- 每个点到达后向 `mission_manager_node` 汇报。

复用现有接口：

| 方向 | 话题 | 类型 | 说明 |
| --- | --- | --- | --- |
| 发布 | `/nav_goal` | `rc_msgs/NavGoal` | 发给 `rc_simpal_move` |
| 订阅 | `/nav_status` | `rc_msgs/NavStatus` | 监听导航状态 |
| 订阅 | `/r2/route_command` | `std_msgs/String` | 总控发来的路线命令 |
| 订阅 | `/r2/merlin_waypoints_ready` | `std_msgs/Float32MultiArray` | 梅林动态航点，可直接复用 planner 输出 |
| 发布 | `/r2/route_state` | `std_msgs/String` | 当前航点、到达、失败、超时 |

执行固定航点命令示例：

```json
{
  "command": "run_fixed_route",
  "route": "zone3",
  "goals": ["zone3_a", "zone3_b"]
}
```

执行梅林动态航点命令示例：

```json
{
  "command": "run_merlin_route",
  "source": "/r2/merlin_waypoints_ready"
}
```

### 3. weapon_head_node

取武器头和等待对接节点。这个节点把机构动作和对接判断从任务总控里拆出来。

职责：

- 收到 `start_pick_weapon_head` 后，下发取武器头动作。
- 等待下位机反馈动作完成。
- 进入 `WAIT_DOCKING`，等待对接完成信号。
- 对接完成后发布 `DONE`，总控再进入梅林阶段。

建议输入来源：

- 下位机自动动作反馈：`/data_mcu` 中的 `auto_action_result`、`auto_action_fault`。
- 人工确认兜底：`/r2/docking_done`，类型 `std_msgs/Bool`。
- 如果对接信号后续由下位机提供，优先用 `/data_mcu`，人工确认只作为调试接口。

建议话题：

| 方向 | 话题 | 类型 | 说明 |
| --- | --- | --- | --- |
| 订阅 | `/r2/weapon_command` | `std_msgs/String` | `start_pick_weapon_head`、`reset` |
| 发布 | `/data_ai` | `rc_msgs/DataAI` | 下发机构动作，建议使用 `auto_action_command_valid` |
| 订阅 | `/data_mcu` | `rc_msgs/DataMCU` | 读取动作结果和故障 |
| 订阅 | `/r2/docking_done` | `std_msgs/Bool` | 人工/外部对接完成确认 |
| 发布 | `/r2/weapon_state` | `std_msgs/String` | `PICKING`、`WAIT_DOCKING`、`DONE`、`FAILED` |

动作建议：

```text
PC_AUTO_ACTION_ROD_SPEARHEAD = 7  # 取武器头/取矛头动作，可复用协议中的 auto_action
```

如果下位机没有单独的“对接完成”反馈，先用 `/r2/docking_done` 做调试闭环；等下位机字段确定后，再把判断切到 `/data_mcu`。

### 4. merlin_route_adapter_node

梅林路径规划适配节点。已有 `kfs_planner_node` 负责真正的 KFS 路径搜索，本节点负责把它接进完整任务状态机。

职责：

- 收到总控 `request_plan` 后，准备或转发 `/operator/kfs_info`。
- 等待已有 `kfs_planner_node` 输出 `/r2/waypoint_sequence`、`/r2/step_sequence` 和 `/r2/plan_status`。
- 从 planner 结果中提取梅林入口点和出口点。
- 把可执行航点转发给 `route_executor_node`。
- 保持 `/r2/step_sequence` 给已有 `step_node` 使用。

复用已有 planner 输入输出：

| 方向 | 话题 | 类型 | 说明 |
| --- | --- | --- | --- |
| 发布或转发 | `/operator/kfs_info` | `std_msgs/Int32MultiArray` | `[r2_mask, fake_mask, r1_mask, target_count, prefer, start_dir]` |
| 订阅 | `/r2/waypoint_sequence` | `std_msgs/Float32MultiArray` | planner 输出的动态航点 |
| 订阅 | `/r2/step_sequence` | `std_msgs/Float32MultiArray` | planner 输出的台阶触发序列 |
| 订阅 | `/r2/plan_status` | `std_msgs/Int32` | `0=OK`，非 0 表示失败 |
| 发布 | `/r2/merlin_waypoints_ready` | `std_msgs/Float32MultiArray` | 转发给 route executor |
| 发布 | `/r2/merlin_state` | `std_msgs/String` | 规划状态、入口、出口、错误 |

入口/出口提取规则：

```text
waypoint_sequence 每 10 个数一组:
[kind, src, dst, x, y, yaw, step_height_cm, pole_mode, pole_lift_front, pole_lift_back]

入口点:
  找第一条 src == -1 且 dst in [0, 1, 2] 的记录。
  dst 即梅林入口方块。

出口点:
  找最后一条 dst == 12 且 src in [9, 10, 11] 的记录。
  src 即梅林出口方块。
```

状态示例：

```json
{
  "state": "PLAN_OK",
  "entry_cell": 1,
  "exit_cell": 10,
  "waypoint_count": 14,
  "step_count": 5
}
```

## 现有节点保留职责

### kfs_planner_node 已有

保持现状，继续负责梅林/KFS 路径规划。

输入：

```text
/operator/kfs_info
data = [r2_mask, fake_mask, r1_mask, target_count, prefer, start_dir]
```

输出：

```text
/r2/action_sequence
/r2/waypoint_sequence
/r2/step_sequence
/r2/plan_status
```

### step_node 已有

保持现状，继续负责台阶动作触发。

它监听：

```text
/r2/step_sequence
/nav_status
/data_mcu
```

它发布：

```text
/step_cmd
```

执行梅林动态航点时，`route_executor_node` 只负责导航到触发点；`step_node` 根据 `/nav_status` 到点后下发台阶模板。

### rc_simpal_move 已有

继续作为导航目标到速度输出的桥：

```text
/nav_goal -> /navigate_to_pose 或 PID -> /cmd_vel_move
/nav_status
```

### rc_serial_driver 已有

继续作为 ROS 和下位机协议桥：

```text
/cmd_vel_move -> PC_CMD_CHASSIS
/step_cmd -> PC_CMD_STEP
/data_ai -> PC_CMD_POLE / PC_CMD_AUTO_ACTION / ...
MCU feedback -> /data_mcu
```

## 已生成文件

本框架已经按以下文件落地：

```text
src/rc_decision/
├── config/
│   └── mission.yaml                  # 唯一任务配置，包含航点、KFS、台阶和任务参数
├── launch/
│   └── rc_decision.launch.py         # 已更新，可启动新任务节点
└── src/
    ├── kfs_planner_node.cpp          # 梅林/KFS 路径规划
    ├── step_node.cpp                 # 台阶触发
    ├── mission_manager_node.cpp      # 任务总控状态机
    ├── route_executor_node.cpp       # 固定/动态航点执行
    ├── weapon_head_node.cpp          # 取武器头和等待对接
    └── merlin_route_adapter_node.cpp # 接入已有 KFS planner
```

`src/rc_decision/CMakeLists.txt` 已加入新增节点安装项。启动时使用同一个 `rc_decision.launch.py`。

## 航点配置

固定任务航点、KFS 规划参数、台阶触发参数都合并在一个文件：

```text
src/rc_decision/config/mission.yaml
```

后续调点只改 `mission.yaml`，不要把固定航点写进节点代码。当前文件已经给每个航点写了注释，保留了占位坐标，实机前需要替换：

```text
birth
weapon_pick
zone3_a
zone3_b
ore_drop
```

梅林内部航点不写死在 `mission.yaml`。它由 `kfs_planner_node.cpp` 根据 `/operator/kfs_info` 动态生成，输出 `/r2/waypoint_sequence`，再由 `merlin_route_adapter_node.cpp` 转给 `route_executor_node.cpp` 执行。

`mission.yaml` 中的配置分区：

```text
mission                 # 任务总控、固定航点、固定路线、话题、取头和默认梅林输入
kfs_planner            # 已有 kfs_planner_node 的全部 ROS 参数
step_node              # 已有 step_node 的全部 ROS 参数
```

## 运行方式

编译：

```bash
cd ~/桌面/26_R2_version
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select rc_msgs rc_decision
source install/setup.bash
```

启动导航和串口后，启动决策节点：

```bash
ros2 launch rc_decision rc_decision.launch.py
```

开始任务：

```bash
ros2 topic pub --once /r2/mission_cmd std_msgs/msg/String "{data: start}"
```

调试时，如果没有下位机对接完成反馈，可以手动确认对接完成：

```bash
ros2 topic pub --once /r2/docking_done std_msgs/msg/Bool "{data: true}"
```

查看状态：

```bash
ros2 topic echo /r2/mission_state
ros2 topic echo /r2/route_state
ros2 topic echo /r2/weapon_state
ros2 topic echo /r2/merlin_state
```

## 配置文件设计

当前只维护一个配置文件：

```text
src/rc_decision/config/mission.yaml
```

实际结构按三块组织：

```yaml
mission:
  frame_id: map
  auto_start: false
  max_nav_retry: 2
  nav_timeout_s: 30.0

  topics:
    mission_cmd: /r2/mission_cmd
    route_command: /r2/route_command
    weapon_command: /r2/weapon_command
    merlin_command: /r2/merlin_command
    nav_goal: /nav_goal
    nav_status: /nav_status

  waypoints:
    birth:       # 出生点，只记录起点
    weapon_pick: # 取武器头点
    zone3_a:     # 三区第一个航点
    zone3_b:     # 三区第二个航点
    ore_drop:    # 放矿点

  routes:
    to_weapon: [weapon_pick]
    zone3_a: [zone3_a]
    zone3_b: [zone3_b]
    ore_drop: [ore_drop]

  weapon:
    pick_auto_action_id: 7
    pick_timeout_s: 10.0
    docking_timeout_s: 0.0

  merlin_plan:
    r2_mask: 18
    fake_mask: 32
    r1_mask: 1
    target_count: 2
    prefer: 1
    start_dir: 2

kfs_planner:
  ros__parameters:
    input_topic: /operator/kfs_info
    waypoint_sequence_topic: /r2/waypoint_sequence
    step_sequence_topic: /r2/step_sequence
    plan_status_topic: /r2/plan_status

step_node:
  ros__parameters:
    waypoint_sequence_topic: /r2/waypoint_sequence
    step_sequence_topic: /r2/step_sequence
    nav_status_topic: /nav_status
    step_cmd_topic: /step_cmd
```

固定任务航点在 `mission.waypoints` 下，每个航点已经在 YAML 里写明用途注释。节点代码只读名字，不写死坐标。

## 推荐调试顺序

### 阶段 1：固定航点和总控闭环

先单独验证：

```text
mission_manager_node
route_executor_node
mission.yaml 固定航点
```

验证流程：

```text
start -> 取武器头点 -> 三区两个点 -> 放矿点
```

调试时可以先跳过机构动作和梅林规划，只验证 `/nav_goal`、`/nav_status`、超时、重试、状态发布。

### 阶段 2：接入取武器头和对接等待

验证节点：

```text
weapon_head_node
```

验证流程：

```text
到取武器头点 -> 下发 auto_action=7 -> 等待 /data_mcu 成功
到 WAIT_DOCKING -> 人工发布 /r2/docking_done true -> 进入下一阶段
```

调试命令：

```bash
ros2 topic pub --once /r2/docking_done std_msgs/msg/Bool "{data: true}"
```

### 阶段 3：接入梅林规划

验证节点：

```text
merlin_route_adapter_node
```

验证流程：

```text
对接完成 -> 请求 planner -> 收到 waypoint_sequence -> 执行梅林动态航点 -> step_node 自动触发台阶
```

重点检查：

```bash
ros2 topic echo /r2/plan_status
ros2 topic echo /r2/waypoint_sequence
ros2 topic echo /r2/step_sequence
ros2 topic echo /step_cmd
```

### 阶段 4：完整任务串联

最终流程：

```text
start
  -> NAV_TO_WEAPON
  -> WEAPON_PICK
  -> WAIT_DOCKING
  -> REQUEST_MERLIN_PLAN
  -> EXEC_MERLIN_ROUTE
  -> NAV_ZONE3_A
  -> NAV_ZONE3_B
  -> NAV_ORE_DROP
  -> FINISHED
```

## 失败处理策略

| 阶段 | 失败条件 | 处理 |
| --- | --- | --- |
| 导航 | `/nav_status.status == 3` 或超时 | 重试当前航点，超过次数进入 `FAILED` |
| 取武器头 | 下位机反馈失败或超时 | 发布 `FAILED`，等待人工 reset |
| 等待对接 | 超时或收到失败反馈 | 可配置为继续等待、重试取头或失败 |
| 梅林规划 | `/r2/plan_status != 0` | 重发一次 KFS 输入，仍失败则 `FAILED` |
| 梅林执行 | 导航失败或 `step_node` 中止 | 停止后续航点，进入 `FAILED` |
| 放矿点 | 导航失败 | 重试，仍失败则 `FAILED` |

## 启动开关

`rc_decision.launch.py` 已增加这些参数：

```text
enable_mission_manager
enable_route_executor
enable_weapon_head
enable_merlin_adapter
enable_kfs_planner
enable_step_node
```

这样可以单独启动某个节点调试，也可以一次启动完整决策系统。

## 最小可行闭环

优先验证这个闭环：

```text
mission_manager_node
  -> route_executor_node 发布 /nav_goal
  -> rc_simpal_move 发布 /nav_status
  -> route_executor_node 汇报 DONE
  -> mission_manager_node 切换下一阶段
```

这个闭环稳定后，再把 `weapon_head_node`、`merlin_route_adapter_node` 和 `step_node` 接进来做完整串联。
