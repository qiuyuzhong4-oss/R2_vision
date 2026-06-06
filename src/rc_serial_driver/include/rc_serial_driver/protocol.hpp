#pragma once

#include <cstdint>

#define ID_MCU (0xC4)
#define ID_AI  (0xB5)

// =============================================================================
// 下位机 -> 上位机 接收
// =============================================================================

/* 通信命令 ID */
typedef enum {
    PC_CMD_HEARTBEAT = 0x01,
    PC_CMD_CHASSIS = 0x10,
    PC_CMD_POLE = 0x11,
    PC_CMD_STEP = 0x12,       /* 自动上台阶命令 */
    PC_CMD_ARM_SIMPLE = 0x13, /* 简易机械臂关节/吸盘控制命令 */
    PC_CMD_ROD_NEW = 0x14,    /* 取矛头机构舵机/夹爪控制命令 */
    PC_CMD_ORE_STORE = 0x15,  /* 矿仓平台控制命令 */
    PC_CMD_AUTO_ACTION = 0x16,/* 一键动作命令 */
    PC_CMD_IMU = 0x20,        /* 车身姿态四元数/欧拉角命令 */
} PC_CMD_t;

/* 反馈命令 ID */
typedef enum {
    PC_FEEDBACK_HEARTBEAT = 0x81,
    PC_FEEDBACK_CHASSIS = 0x90,
    PC_FEEDBACK_POLE = 0x91,
    PC_FEEDBACK_STEP = 0x92,  /* 自动上台阶反馈 */
    PC_FEEDBACK_ARM_SIMPLE = 0x93,
    PC_FEEDBACK_ROD_NEW = 0x94,
    PC_FEEDBACK_ORE_STORE = 0x95,
    PC_FEEDBACK_AUTO_ACTION = 0x96,
    PC_FEEDBACK_IR_ORE = 0x97,
    PC_FEEDBACK_STATUS = 0xA0,
} PC_FeedbackCMD_t;

/* 控制模式 */
typedef enum {
    PC_MODE_RC = 0,
    PC_MODE_PC = 1,
} PC_ControlMode_t;

/* 命令来源 */
typedef enum {
    PC_COMMAND_SOURCE_RC = 0,
    PC_COMMAND_SOURCE_PC = 1,
} PC_CommandSource_t;

/* 撑杆模式。 */
typedef enum {
    PC_POLE_MODE_RELAX = 0,
    PC_POLE_MODE_ACTIVE = 1,
} PC_PoleMode_t;

/* 简易机械臂模式。 */
typedef enum {
    PC_ARM_SIMPLE_MODE_RELAX = 0,
    PC_ARM_SIMPLE_MODE_JOINT = 1,
    PC_ARM_SIMPLE_MODE_POS_VEL = 2,
} PC_ArmSimpleMode_t;

/* 吸盘控制。 */
typedef enum {
    PC_SUCTION_OFF = 0,
    PC_SUCTION_ON = 1,
} PC_SuctionState_t;

/* 取矛头机构模式、姿态和夹爪状态。 */
typedef enum {
    PC_ROD_NEW_MODE_RELAX = 0,
    PC_ROD_NEW_MODE_ACTIVE = 1,
} PC_RodNewMode_t;

typedef enum {
    PC_ROD_NEW_POSE_STANDBY = 0,
    PC_ROD_NEW_POSE_GRAB_HIGH = 1,
    PC_ROD_NEW_POSE_DOCK_WAIT = 2,
    PC_ROD_NEW_POSE_MANUAL = 3,
} PC_RodNewPose_t;

typedef enum {
    PC_ROD_NEW_GRIP_OPEN = 0,
    PC_ROD_NEW_GRIP_CLOSED = 1,
} PC_RodNewGripState_t;

/* 矿仓模式。 */
typedef enum {
    PC_ORE_STORE_MODE_RELAX = 0,
    PC_ORE_STORE_MODE_HOME = 1,
    PC_ORE_STORE_MODE_ACTIVE = 2,
} PC_OreStoreMode_t;

/* 上台阶模板 */
typedef enum {
    PC_STEP_TEMPLATE_NONE = 0,
    PC_STEP_TEMPLATE_ASCEND_200_HEAD = 1,  /* 头向上 200mm 台阶 */
    PC_STEP_TEMPLATE_ASCEND_400_HEAD = 2,  
    PC_STEP_TEMPLATE_DESCEND_200_HEAD = 3,  /* 头向下 200mm 台阶 */
    PC_STEP_TEMPLATE_DESCEND_400_HEAD = 4,
    PC_STEP_TEMPLATE_ASCEND_200_TAIL = 5,
    PC_STEP_TEMPLATE_ASCEND_400_TAIL = 6,
    PC_STEP_TEMPLATE_DESCEND_200_TAIL = 7,
    PC_STEP_TEMPLATE_DESCEND_400_TAIL = 8,
} PC_StepTemplate_t;

/* 行进方向 */
typedef enum {
    PC_STEP_DIR_HEAD_FORWARD = 0,  /* 头部向前 */
    PC_STEP_DIR_TAIL_FORWARD = 1,  /* 尾部向前 */
} PC_StepDir_t;

/* 上台阶执行状态 */
typedef enum {
    PC_STEP_STATE_IDLE = 0,       /* 空闲态 */
    PC_STEP_STATE_PREALIGN = 1,   /* 姿态预对齐阶段 */
    PC_STEP_STATE_RUNNING = 2,    /* 模板执行阶段 */
    PC_STEP_STATE_SUCCESS = 3,    /* 任务成功结束 */
    PC_STEP_STATE_FAIL = 4,       /* 任务失败结束 */
    PC_STEP_STATE_ABORT = 5,      /* 外部中止 */
} PC_StepState_t;

/* 任务结果 */
typedef enum {
    PC_STEP_RESULT_NONE = 0,
    PC_STEP_RESULT_RUNNING = 1,
    PC_STEP_RESULT_SUCCESS = 2,
    PC_STEP_RESULT_FAIL = 3,
    PC_STEP_RESULT_ABORTED = 4,
} PC_StepResult_t;

/* 故障码 */
typedef enum {
    PC_STEP_FAULT_NONE = 0,
    PC_STEP_FAULT_INVALID_TEMPLATE = 1,
    PC_STEP_FAULT_PREALIGN_TIMEOUT = 2,
    PC_STEP_FAULT_TEMPLATE_TIMEOUT = 3,
    PC_STEP_FAULT_SENSOR_INVALID = 4,
    PC_STEP_FAULT_UNSUPPORTED = 5,
    PC_STEP_FAULT_ABORTED = 6,
} PC_StepFault_t;

// =============================================================================
// 上位机 -> 下位机 发送 (命令)
// =============================================================================

/* 底盘控制命令 */
typedef struct __attribute__((packed))
{
    float vx;
    float vy;
    float wz;
} PC_ChassisCMD_t;

/* 极坐标控制命令 */
typedef struct __attribute__((packed))
{
    uint8_t mode;
    float lift[2];
} PC_PoleCMD_t;

typedef struct __attribute__((packed))
{
    uint8_t mode;
    uint8_t point_mode;
    uint8_t suction;
    float target_joint1_rad;
    float target_joint2_rad;
} PC_ArmSimpleCMD_t;

typedef struct __attribute__((packed))
{
    uint8_t mode;
    uint8_t pose;
    uint8_t grip;
    float target_angle_rad;
} PC_RodNewCMD_t;

typedef struct __attribute__((packed))
{
    uint8_t mode;
    uint8_t force_rehome;
    float platform_target_rad;
} PC_OreStoreCMD_t;

typedef enum {
    PC_AUTO_ACTION_NONE = 0,
    PC_AUTO_ACTION_STORE = 1,
    PC_AUTO_ACTION_RELEASE = 2,
    PC_AUTO_ACTION_CHAMBER = 3,
    PC_AUTO_ACTION_PICK_POS_400 = 4,
    PC_AUTO_ACTION_PICK_POS_200 = 5,
    PC_AUTO_ACTION_PICK_NEG_200 = 6,
    PC_AUTO_ACTION_ROD_SPEARHEAD = 7,
    PC_AUTO_ACTION_ABORT = 8,
} PC_AutoAction_t;

/* 一键动作所属子系统。 */
typedef enum {
    PC_AUTO_ACTION_SUBSYSTEM_NONE = 0,
    PC_AUTO_ACTION_SUBSYSTEM_ORE = 1,
    PC_AUTO_ACTION_SUBSYSTEM_ROD_SPEARHEAD = 2,
} PC_AutoActionSubsystem_t;

/* 一键动作状态机状态。 */
typedef enum {
    PC_AUTO_ACTION_STATE_IDLE = 0,
    PC_AUTO_ACTION_STATE_RUNNING = 1,
    PC_AUTO_ACTION_STATE_SUCCESS = 2,
    PC_AUTO_ACTION_STATE_FAIL = 3,
    PC_AUTO_ACTION_STATE_ABORT = 4,
} PC_AutoActionState_t;

/* 一键动作结果，描述当前或最近一次执行结果。 */
typedef enum {
    PC_AUTO_ACTION_RESULT_NONE = 0,
    PC_AUTO_ACTION_RESULT_RUNNING = 1,
    PC_AUTO_ACTION_RESULT_SUCCESS = 2,
    PC_AUTO_ACTION_RESULT_FAIL = 3,
    PC_AUTO_ACTION_RESULT_ABORTED = 4,
} PC_AutoActionResult_t;

/* 一键动作故障码。 */
typedef enum {
    PC_AUTO_ACTION_FAULT_NONE = 0,
    PC_AUTO_ACTION_FAULT_INVALID_OCCUPANCY = 1,
    PC_AUTO_ACTION_FAULT_INVALID_PARAM = 2,
    PC_AUTO_ACTION_FAULT_NOT_HOMED = 3,
    PC_AUTO_ACTION_FAULT_TIMEOUT = 4,
    PC_AUTO_ACTION_FAULT_ABORTED = 5,
    PC_AUTO_ACTION_FAULT_NO_SPEARHEAD = 6,
} PC_AutoActionFault_t;

/* 一键取矿/存矿流程中的矿位。 */
typedef enum {
    PC_AUTO_ORE_POSITION_NONE = 0,
    PC_AUTO_ORE_POSITION_LOW = 1,
    PC_AUTO_ORE_POSITION_HIGH = 2,
    PC_AUTO_ORE_POSITION_ARM = 3,
} PC_AutoOrePosition_t;

#define PC_AUTO_ACTION_FLAG_ORE_INITED (1u << 0)
#define PC_AUTO_ACTION_FLAG_ORE_BUSY (1u << 1)
#define PC_AUTO_ACTION_FLAG_ROD_INITED (1u << 2)
#define PC_AUTO_ACTION_FLAG_ROD_BUSY (1u << 3)

typedef struct __attribute__((packed))
{
    uint8_t action;
} PC_AutoActionCMD_t;

/* 上台阶命令 */
typedef struct __attribute__((packed))
{
    uint8_t template_id;
    uint8_t travel_dir;
    float target_yaw_rad;
    float yaw_tolerance_rad;
} PC_StepCMD_t;

/* 车身姿态命令
 * 默认表示导航坐标系 fixed_frame -> base_link 的车身四元数和欧拉角。
 * 字段顺序保持不变，方便下位机沿用原 PC_CMD_IMU 解析。
 */
typedef struct __attribute__((packed))
{
    float qw;
    float qx;
    float qy;
    float qz;
    float roll;
    float pitch;
    float yaw;
} PC_ImuCMD_t;

// =============================================================================
// 下位机 -> 上位机 接收 (反馈)
// =============================================================================

/* 底盘反馈 */
typedef struct __attribute__((packed))
{
    float vx;
    float vy;
    float wz;
} PC_ChassisFeedback_t;

/* 极坐标反馈 */
typedef struct __attribute__((packed))
{
    float lift[2];
    float motor_total_angle[4];
} PC_PoleFeedback_t;

typedef struct __attribute__((packed))
{
    uint8_t mode;
    uint8_t point_mode;
    uint8_t suction;
    float joint1_angle_rad;
    float joint1_velocity_rad_s;
    float joint2_angle_rad;
} PC_ArmSimpleFeedback_t;

typedef struct __attribute__((packed))
{
    uint8_t mode;
    uint8_t pose;
    uint8_t grip;
    uint8_t at_target;
    float target_angle_rad;
    float tracked_angle_rad;
    float tracked_velocity_rad_s;
    float feedback_angle_rad;
} PC_RodNewFeedback_t;

typedef struct __attribute__((packed))
{
    uint8_t mode;
    uint8_t all_homed;
    uint8_t online_mask;
    uint8_t homed_mask;
    float platform_position_rad;
} PC_OreStoreFeedback_t;

typedef struct __attribute__((packed))
{
    uint8_t action;
    uint8_t busy;
    uint8_t subsystem;
    uint8_t state;
    uint8_t result;
    uint8_t fault;
    uint8_t step_index;
    uint8_t step_phase;
    uint8_t active_position;
    uint8_t occupancy_mask;
    uint8_t ore_action;
    uint8_t ore_state;
    uint8_t ore_result;
    uint8_t ore_fault;
    uint8_t ore_step_index;
    uint8_t ore_step_phase;
    uint8_t ore_active_position;
    uint8_t ore_occupancy_mask;
    uint8_t rod_state;
    uint8_t rod_result;
    uint8_t rod_fault;
    uint8_t rod_step_index;
    uint8_t flags;
    uint8_t reserved;
} PC_AutoActionFeedback_t;

/* 红外对接矿种类型。 */
typedef enum {
    PC_ORE_TYPE_UNKNOWN = 0,
    PC_ORE_TYPE_R1 = 1,
    PC_ORE_TYPE_R2 = 2,
    PC_ORE_TYPE_FAKE = 3,
} PC_OreType_t;

#define PC_IR_ORE_POSITION_COUNT (12u)

typedef struct __attribute__((packed))
{
    uint8_t valid;
    uint8_t fresh;
    uint8_t status;
    uint8_t count;
    uint8_t ore_type[PC_IR_ORE_POSITION_COUNT];
    uint32_t age_ms;
    uint32_t rx_count;
} PC_IrOreFeedback_t;

/* 上台阶反馈 */
typedef struct __attribute__((packed))
{
    uint8_t state;
    uint8_t result;
    uint8_t fault;
    uint8_t template_id;
    uint8_t step_index;
    uint8_t reserved;
    float progress;
} PC_StepFeedback_t;

/* 系统状态反馈 */
typedef struct __attribute__((packed))
{
    uint8_t online;
    uint32_t recv_count;
    float cpu_temp;
    uint8_t command_source;
} PC_StatusFeedback_t;

// =============================================================================
// 帧结构
// =============================================================================

/* 帧头 */
#define PC_FRAME_HEADER_0 (0x4D)
#define PC_FRAME_HEADER_1 (0x52)
#define PC_FRAME_MAX_PAYLOAD (64)
#define PC_FRAME_MAX_SIZE (2 + 1 + 1 + PC_FRAME_MAX_PAYLOAD + 2)  /* 70 bytes */
#define MRLINK_PC_MAX_PAYLOAD_SIZE PC_FRAME_MAX_PAYLOAD
#define MRLINK_PC_MAX_FRAME_SIZE PC_FRAME_MAX_SIZE

/* 发送帧: 心跳 (0x01) - 无数据 */
typedef struct __attribute__((packed))
{
    uint8_t header[2];
    uint8_t len;
    uint8_t cmd;
    uint16_t crc16;
} PC_FrameHeartbeat_t;

/* 发送帧: 底盘控制 (0x10) */
typedef struct __attribute__((packed))
{
    uint8_t header[2];
    uint8_t len;
    uint8_t cmd;
    PC_ChassisCMD_t data;
    uint16_t crc16;
} PC_FrameChassisCMD_t;

/* 发送帧: 极坐标控制 (0x11) */
typedef struct __attribute__((packed))
{
    uint8_t header[2];
    uint8_t len;
    uint8_t cmd;
    PC_PoleCMD_t data;
    uint16_t crc16;
} PC_FramePoleCMD_t;

/* 发送帧: 上台阶命令 (0x12) */
typedef struct __attribute__((packed))
{
    uint8_t header[2];
    uint8_t len;
    uint8_t cmd;
    PC_StepCMD_t data;
    uint16_t crc16;
} PC_FrameStepCMD_t;

/* 发送帧: 简易机械臂控制 (0x13) */
typedef struct __attribute__((packed))
{
    uint8_t header[2];
    uint8_t len;
    uint8_t cmd;
    PC_ArmSimpleCMD_t data;
    uint16_t crc16;
} PC_FrameArmSimpleCMD_t;

/* 发送帧: 取矛头机构控制 (0x14) */
typedef struct __attribute__((packed))
{
    uint8_t header[2];
    uint8_t len;
    uint8_t cmd;
    PC_RodNewCMD_t data;
    uint16_t crc16;
} PC_FrameRodNewCMD_t;

/* 发送帧: 矿仓控制 (0x15) */
typedef struct __attribute__((packed))
{
    uint8_t header[2];
    uint8_t len;
    uint8_t cmd;
    PC_OreStoreCMD_t data;
    uint16_t crc16;
} PC_FrameOreStoreCMD_t;

/* 发送帧: 一键动作命令 (0x16) */
typedef struct __attribute__((packed))
{
    uint8_t header[2];
    uint8_t len;
    uint8_t cmd;
    PC_AutoActionCMD_t data;
    uint16_t crc16;
} PC_FrameAutoActionCMD_t;

/* 发送帧: IMU命令 (0x20) */
typedef struct __attribute__((packed))
{
    uint8_t header[2];
    uint8_t len;
    uint8_t cmd;
    PC_ImuCMD_t data;
    uint16_t crc16;
} PC_FrameImuCMD_t;

/* 接收帧: 心跳响应 (0x81) */
typedef struct __attribute__((packed))
{
    uint8_t header[2];
    uint8_t len;
    uint8_t cmd;
    uint16_t crc16;
} PC_FrameHeartbeatACK_t;

/* 接收帧: 底盘反馈 (0x90) */
typedef struct __attribute__((packed))
{
    uint8_t header[2];
    uint8_t len;
    uint8_t cmd;
    PC_ChassisFeedback_t data;
    uint16_t crc16;
} PC_FrameChassisFeedback_t;

/* 接收帧: 极坐标反馈 (0x91) */
typedef struct __attribute__((packed))
{
    uint8_t header[2];
    uint8_t len;
    uint8_t cmd;
    PC_PoleFeedback_t data;
    uint16_t crc16;
} PC_FramePoleFeedback_t;

/* 接收帧: 简易机械臂反馈 (0x93) */
typedef struct __attribute__((packed))
{
    uint8_t header[2];
    uint8_t len;
    uint8_t cmd;
    PC_ArmSimpleFeedback_t data;
    uint16_t crc16;
} PC_FrameArmSimpleFeedback_t;

/* 接收帧: 取矛头机构反馈 (0x94) */
typedef struct __attribute__((packed))
{
    uint8_t header[2];
    uint8_t len;
    uint8_t cmd;
    PC_RodNewFeedback_t data;
    uint16_t crc16;
} PC_FrameRodNewFeedback_t;

/* 接收帧: 矿仓反馈 (0x95) */
typedef struct __attribute__((packed))
{
    uint8_t header[2];
    uint8_t len;
    uint8_t cmd;
    PC_OreStoreFeedback_t data;
    uint16_t crc16;
} PC_FrameOreStoreFeedback_t;

/* 接收帧: 一键动作反馈 (0x96) */
typedef struct __attribute__((packed))
{
    uint8_t header[2];
    uint8_t len;
    uint8_t cmd;
    PC_AutoActionFeedback_t data;
    uint16_t crc16;
} PC_FrameAutoActionFeedback_t;

/* 接收帧: 红外矿石识别反馈 (0x97) */
typedef struct __attribute__((packed))
{
    uint8_t header[2];
    uint8_t len;
    uint8_t cmd;
    PC_IrOreFeedback_t data;
    uint16_t crc16;
} PC_FrameIrOreFeedback_t;

/* 接收帧: 上台阶反馈 (0x92) */
typedef struct __attribute__((packed))
{
    uint8_t header[2];
    uint8_t len;
    uint8_t cmd;
    PC_StepFeedback_t data;
    uint16_t crc16;
} PC_FrameStepFeedback_t;

/* 接收帧: 系统状态 (0xA0) */
typedef struct __attribute__((packed))
{
    uint8_t header[2];
    uint8_t len;
    uint8_t cmd;
    PC_StatusFeedback_t data;
    uint16_t crc16;
} PC_FrameStatusFeedback_t;

static_assert(sizeof(PC_ChassisCMD_t) == 12, "PC_ChassisCMD_t payload size changed");
static_assert(sizeof(PC_PoleCMD_t) == 9, "PC_PoleCMD_t payload size changed");
static_assert(sizeof(PC_ArmSimpleCMD_t) == 11, "PC_ArmSimpleCMD_t payload size changed");
static_assert(sizeof(PC_RodNewCMD_t) == 7, "PC_RodNewCMD_t payload size changed");
static_assert(sizeof(PC_OreStoreCMD_t) == 6, "PC_OreStoreCMD_t payload size changed");
static_assert(sizeof(PC_AutoActionCMD_t) == 1, "PC_AutoActionCMD_t payload size changed");
static_assert(sizeof(PC_StepCMD_t) == 10, "PC_StepCMD_t payload size changed");
static_assert(sizeof(PC_ImuCMD_t) == 28, "PC_ImuCMD_t payload size changed");
static_assert(sizeof(PC_ChassisFeedback_t) == 12, "PC_ChassisFeedback_t payload size changed");
static_assert(sizeof(PC_PoleFeedback_t) == 24, "PC_PoleFeedback_t payload size changed");
static_assert(sizeof(PC_ArmSimpleFeedback_t) == 15, "PC_ArmSimpleFeedback_t payload size changed");
static_assert(sizeof(PC_RodNewFeedback_t) == 20, "PC_RodNewFeedback_t payload size changed");
static_assert(sizeof(PC_OreStoreFeedback_t) == 8, "PC_OreStoreFeedback_t payload size changed");
static_assert(sizeof(PC_AutoActionFeedback_t) == 24, "PC_AutoActionFeedback_t payload size changed");
static_assert(sizeof(PC_IrOreFeedback_t) == 24, "PC_IrOreFeedback_t payload size changed");
static_assert(sizeof(PC_StepFeedback_t) == 10, "PC_StepFeedback_t payload size changed");
static_assert(sizeof(PC_StatusFeedback_t) == 10, "PC_StatusFeedback_t payload size changed");


// =============================================================================
// 原有结构体 (保留)
// =============================================================================

typedef struct __attribute__((packed))
{
  float Vx;
  float Vy;
  
} DataMCU_t;

typedef struct __attribute__((packed))
{
  uint8_t id;
  DataMCU_t data;
  uint16_t crc16;
} PackageMCU_t;

typedef struct __attribute__((packed))
{
  float distance;
  float Vx;
  float Vy;
} DataAI_t;

typedef struct __attribute__((packed))
{
  uint8_t id;
  DataAI_t data;
  uint16_t crc16;
} PackageAI_t;
