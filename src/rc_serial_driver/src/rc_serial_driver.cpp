#include "rc_serial_driver/rc_serial_driver.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <iomanip>
#include <sstream>
#include <memory>
#include <thread>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp_components/register_node_macro.hpp"

namespace rc_serial_driver
{
namespace
{

constexpr size_t kPcFrameHeaderSize = 2U;
constexpr size_t kPcFrameLengthSize = 1U;
constexpr size_t kPcFrameCmdSize = 1U;
constexpr size_t kPcFrameCrcSize = 2U;
constexpr size_t kPcFrameMinSize =
  kPcFrameHeaderSize + kPcFrameLengthSize + kPcFrameCmdSize + kPcFrameCrcSize;
constexpr size_t kPcFramePayloadOffset = 4U;
constexpr uint8_t kPcRxFrameHeader0 = 0x4DU;
constexpr uint8_t kPcRxFrameHeader1 = 0x52U;
constexpr float kTwo = 2.0F;
constexpr float kOne = 1.0F;
constexpr float kPi = 3.14159265358979323846F;
constexpr float kVelocityEpsilon = 1e-6F;

void write_float(uint8_t *dst, float value)
{
  std::memcpy(dst, &value, sizeof(float));
}

float read_float(const uint8_t *src)
{
  float value = 0.0F;
  std::memcpy(&value, src, sizeof(float));
  return value;
}

bool has_mechanism_command(const rc_msgs::msg::DataAI &msg)
{
  return msg.pole_command_valid ||
         msg.step_command_valid ||
         msg.arm_simple_command_valid ||
         msg.rod_new_command_valid ||
         msg.ore_store_command_valid ||
         msg.auto_action_command_valid;
}

bool has_chassis_command(const rc_msgs::msg::DataAI &msg)
{
  return std::fabs(msg.vx) > kVelocityEpsilon ||
         std::fabs(msg.vy) > kVelocityEpsilon ||
         std::fabs(msg.wz) > kVelocityEpsilon;
}

void quaternion_to_rpy(
  float qw, float qx, float qy, float qz, float &roll, float &pitch, float &yaw)
{
  const float sinr_cosp = kTwo * (qw * qx + qy * qz);
  const float cosr_cosp = kOne - kTwo * (qx * qx + qy * qy);
  roll = std::atan2(sinr_cosp, cosr_cosp);

  const float sinp = kTwo * (qw * qy - qz * qx);
  if (std::fabs(sinp) >= kOne)
  {
    pitch = std::copysign(kPi / kTwo, sinp);
  }
  else
  {
    pitch = std::asin(sinp);
  }

  const float siny_cosp = kTwo * (qw * qz + qx * qy);
  const float cosy_cosp = kOne - kTwo * (qy * qy + qz * qz);
  yaw = std::atan2(siny_cosp, cosy_cosp);
}

bool is_pc_header(const std::string &buffer, size_t index)
{
  return index + 1U < buffer.size() &&
         static_cast<uint8_t>(buffer[index]) == kPcRxFrameHeader0 &&
         static_cast<uint8_t>(buffer[index + 1U]) == kPcRxFrameHeader1;
}

size_t find_pc_header(const std::string &buffer)
{
  for (size_t i = 0; i + 1U < buffer.size(); ++i)
  {
    if (is_pc_header(buffer, i))
    {
      return i;
    }
  }
  return std::string::npos;
}

}  // namespace

RCSerialDriver::RCSerialDriver(const rclcpp::NodeOptions &options)
: Node("rc_serial_driver", options),
  running_(true),
  is_connected_(false),
  last_receive_time_(std::chrono::steady_clock::now())
{
  device_name_ = this->declare_parameter("device_name", std::string("/dev/ttyUSB0"));
  baud_rate_ = this->declare_parameter("baud_rate", 115200);
  reconnect_interval_ms_ = this->declare_parameter("reconnect_interval_ms", 1000);
  enable_statistics_ = this->declare_parameter("enable_statistics", true);
  heartbeat_period_ms_ = this->declare_parameter("heartbeat_period_ms", 100);
  enable_imu_forward_ = this->declare_parameter("enable_imu_forward", true);
  imu_period_ms_ = this->declare_parameter("imu_period_ms", 20);
  step_cmd_repeat_period_ms_ = this->declare_parameter("step_cmd_repeat_period_ms", 100);
  step_cmd_repeat_timeout_ms_ = this->declare_parameter("step_cmd_repeat_timeout_ms", 3000);
  enable_chassis_vx_filter_ = this->declare_parameter("enable_chassis_vx_filter", true);
  invert_chassis_vx_ = this->declare_parameter("invert_chassis_vx", false);
  invert_chassis_wz_ = this->declare_parameter("invert_chassis_wz", false);
  chassis_vx_filter_alpha_ = this->declare_parameter("chassis_vx_filter_alpha", 0.35);
  chassis_vx_accel_limit_ = this->declare_parameter("chassis_vx_accel_limit", 0.8);
  chassis_vx_deadband_ = this->declare_parameter("chassis_vx_deadband", 0.01);
  chassis_vy_deadband_ = this->declare_parameter("chassis_vy_deadband", 0.03);
  attitude_source_ = this->declare_parameter("attitude_source", std::string("tf"));
  attitude_fixed_frame_ = this->declare_parameter("attitude_fixed_frame", std::string("map"));
  attitude_fallback_fixed_frame_ =
    this->declare_parameter("attitude_fallback_fixed_frame", std::string("lidar_odom"));
  attitude_child_frame_ = this->declare_parameter("attitude_child_frame", std::string("base_link"));
  const auto data_mcu_topic = this->declare_parameter("data_mcu_topic", std::string("/data_mcu"));
  const auto data_pc_topic = this->declare_parameter("data_pc_topic", std::string("/data_pc"));
  const auto data_pc_step_topic =
    this->declare_parameter("data_pc_step_topic", std::string("/data_pc_step"));
  const auto serial_tx_raw_topic =
    this->declare_parameter("serial_tx_raw_topic", std::string("/serial_tx_raw"));
  const auto data_ai_topic = this->declare_parameter("data_ai_topic", std::string("/data_ai"));
  const auto step_cmd_topic = this->declare_parameter("step_cmd_topic", std::string("/step_cmd"));
  const auto cmd_vel_topic = this->declare_parameter("cmd_vel_topic", std::string("/cmd_vel_move"));
  const auto imu_topic = this->declare_parameter("imu_topic", std::string("/imu/data"));

  data_mcu_pub_ = this->create_publisher<rc_msgs::msg::DataMCU>(data_mcu_topic, 10);
  data_pc_pub_ = this->create_publisher<rc_msgs::msg::DataPC>(data_pc_topic, 10);
  data_pc_step_pub_ = this->create_publisher<rc_msgs::msg::DataPC>(data_pc_step_topic, 10);
  serial_tx_raw_pub_ = this->create_publisher<std_msgs::msg::String>(serial_tx_raw_topic, 10);
  data_ai_sub_ = this->create_subscription<rc_msgs::msg::DataAI>(
    data_ai_topic, 10,
    std::bind(&RCSerialDriver::data_ai_callback, this, std::placeholders::_1));
  step_cmd_sub_ = this->create_subscription<rc_msgs::msg::StepCmd>(
    step_cmd_topic, 10,
    std::bind(&RCSerialDriver::step_cmd_callback, this, std::placeholders::_1));
  cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
    cmd_vel_topic, 10,
    std::bind(&RCSerialDriver::cmd_vel_callback, this, std::placeholders::_1));
  step_cmd_repeat_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(std::max(step_cmd_repeat_period_ms_, 1)),
    std::bind(&RCSerialDriver::step_cmd_repeat_timer_callback, this));

  if (enable_imu_forward_ && attitude_source_ == "tf")
  {
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
    attitude_tf_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(std::max(imu_period_ms_, 1)),
      std::bind(&RCSerialDriver::attitude_tf_timer_callback, this));
    RCLCPP_INFO(
      get_logger(),
      "body attitude forward source=tf, primary=%s -> %s, fallback=%s -> %s",
      attitude_fixed_frame_.c_str(), attitude_child_frame_.c_str(),
      attitude_fallback_fixed_frame_.c_str(), attitude_child_frame_.c_str());
  }
  else if (enable_imu_forward_)
  {
    imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
      imu_topic, rclcpp::SensorDataQoS(),
      std::bind(&RCSerialDriver::imu_callback, this, std::placeholders::_1));
    RCLCPP_INFO(get_logger(), "body attitude forward source=imu, topic=%s", imu_topic.c_str());
  }
  last_chassis_vx_time_ = std::chrono::steady_clock::now();

  if (open_port())
  {
    is_connected_ = true;
    RCLCPP_INFO(get_logger(), "opened serial port %s @ %d", device_name_.c_str(), baud_rate_);
  }
  else
  {
    RCLCPP_WARN(get_logger(), "failed to open serial port %s, retrying in background", device_name_.c_str());
  }

  read_thread_ = std::thread(&RCSerialDriver::receive_data, this);

  heartbeat_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(std::max(heartbeat_period_ms_, 20)),
    std::bind(&RCSerialDriver::send_heartbeat, this));

  if (enable_statistics_)
  {
    statistics_timer_ = this->create_wall_timer(
      std::chrono::seconds(5),
      std::bind(&RCSerialDriver::statistics_timer_callback, this));
  }
}

RCSerialDriver::~RCSerialDriver()
{
  running_.store(false);
  if (read_thread_.joinable())
  {
    read_thread_.join();
  }
  close_port();
}

bool RCSerialDriver::open_port()
{
  std::lock_guard<std::mutex> lock(serial_mutex_);
  serial_port_ = std::make_unique<SerialPort>();
  return serial_port_->open(device_name_, baud_rate_, 100);
}

void RCSerialDriver::close_port()
{
  std::lock_guard<std::mutex> lock(serial_mutex_);
  if (serial_port_ != nullptr)
  {
    serial_port_->close();
  }
}

void RCSerialDriver::data_ai_callback(const rc_msgs::msg::DataAI::SharedPtr msg)
{
  // 兼容旧的 /data_ai 速度控制，同时避免机构命令的默认 0 速度抢占底盘输出。
  if (!has_mechanism_command(*msg) || has_chassis_command(*msg))
  {
    write_chassis_cmd(msg->vx, msg->vy, msg->wz);
  }

  if (msg->pole_command_valid)
  {
    write_pole_cmd(
      msg->pole_mode,
      msg->pole_lift_front,
      msg->pole_lift_back);
  }

  if (msg->step_command_valid)
  {
    last_step_cmd_.template_id = msg->step_template;
    last_step_cmd_.travel_dir = msg->step_travel_dir;
    last_step_cmd_.target_yaw_rad = msg->step_target_yaw_rad;
    last_step_cmd_.yaw_tolerance_rad = msg->step_yaw_tolerance_rad;
    last_step_cmd_time_ = std::chrono::steady_clock::now();
    has_recent_step_cmd_ = true;
    write_step_cmd(
      msg->step_template,
      msg->step_travel_dir,
      msg->step_target_yaw_rad,
      msg->step_yaw_tolerance_rad);
  }

  if (msg->arm_simple_command_valid)
  {
    write_arm_simple_cmd(
      msg->arm_simple_mode,
      msg->arm_simple_point_mode,
      msg->arm_simple_suction,
      msg->arm_simple_target_joint1_rad,
      msg->arm_simple_target_joint2_rad);
  }

  if (msg->rod_new_command_valid)
  {
    write_rod_new_cmd(
      msg->rod_new_mode,
      msg->rod_new_pose,
      msg->rod_new_grip,
      msg->rod_new_target_angle_rad);
  }

  if (msg->ore_store_command_valid)
  {
    write_ore_store_cmd(
      msg->ore_store_mode,
      msg->ore_store_force_rehome,
      msg->ore_store_platform_target_rad);
  }

  if (msg->auto_action_command_valid)
  {
    write_auto_action_cmd(msg->auto_action);
  }
}

void RCSerialDriver::step_cmd_callback(const rc_msgs::msg::StepCmd::SharedPtr msg)
{
  last_step_cmd_ = *msg;
  last_step_cmd_time_ = std::chrono::steady_clock::now();
  has_recent_step_cmd_ = true;
  write_step_cmd(
    msg->template_id,
    msg->travel_dir,
    msg->target_yaw_rad,
    msg->yaw_tolerance_rad);
}

void RCSerialDriver::step_cmd_repeat_timer_callback()
{
  if (!has_recent_step_cmd_)
  {
    return;
  }

  const auto now = std::chrono::steady_clock::now();
  const auto elapsed_ms =
    std::chrono::duration_cast<std::chrono::milliseconds>(now - last_step_cmd_time_).count();
  if (elapsed_ms > step_cmd_repeat_timeout_ms_)
  {
    has_recent_step_cmd_ = false;
    return;
  }

  write_step_cmd(
    last_step_cmd_.template_id,
    last_step_cmd_.travel_dir,
    last_step_cmd_.target_yaw_rad,
    last_step_cmd_.yaw_tolerance_rad);
}

void RCSerialDriver::cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
{
  write_chassis_cmd(
    static_cast<float>(msg->linear.x),
    static_cast<float>(msg->linear.y),
    static_cast<float>(msg->angular.z));
}

void RCSerialDriver::imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg)
{
  if (!enable_imu_forward_ || attitude_source_ != "imu")
  {
    return;
  }

  try_send_attitude(
    static_cast<float>(msg->orientation.w),
    static_cast<float>(msg->orientation.x),
    static_cast<float>(msg->orientation.y),
    static_cast<float>(msg->orientation.z));
}

void RCSerialDriver::attitude_tf_timer_callback()
{
  if (!enable_imu_forward_ || attitude_source_ != "tf" || tf_buffer_ == nullptr)
  {
    return;
  }

  try
  {
    const auto transform = tf_buffer_->lookupTransform(
      attitude_fixed_frame_, attitude_child_frame_, tf2::TimePointZero);

    try_send_attitude(
      static_cast<float>(transform.transform.rotation.w),
      static_cast<float>(transform.transform.rotation.x),
      static_cast<float>(transform.transform.rotation.y),
      static_cast<float>(transform.transform.rotation.z));
    return;
  }
  catch (const tf2::TransformException &primary_ex)
  {
    if (!attitude_fallback_fixed_frame_.empty() &&
        attitude_fallback_fixed_frame_ != attitude_fixed_frame_)
    {
      try
      {
        const auto transform = tf_buffer_->lookupTransform(
          attitude_fallback_fixed_frame_, attitude_child_frame_, tf2::TimePointZero);

        try_send_attitude(
          static_cast<float>(transform.transform.rotation.w),
          static_cast<float>(transform.transform.rotation.x),
          static_cast<float>(transform.transform.rotation.y),
          static_cast<float>(transform.transform.rotation.z));
        return;
      }
      catch (const tf2::TransformException &fallback_ex)
      {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "body attitude TF lookup failed primary %s -> %s: %s; fallback %s -> %s: %s",
          attitude_fixed_frame_.c_str(), attitude_child_frame_.c_str(), primary_ex.what(),
          attitude_fallback_fixed_frame_.c_str(), attitude_child_frame_.c_str(), fallback_ex.what());
        return;
      }
    }

    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "body attitude TF lookup failed %s -> %s: %s",
      attitude_fixed_frame_.c_str(), attitude_child_frame_.c_str(), primary_ex.what());
  }
}

void RCSerialDriver::try_send_attitude(float qw, float qx, float qy, float qz)
{
  const auto now = std::chrono::steady_clock::now();
  const auto period = std::chrono::milliseconds(std::max(imu_period_ms_, 1));
  if (now - last_attitude_send_time_ < period)
  {
    return;
  }
  last_attitude_send_time_ = now;

  if (!std::isfinite(qw) || !std::isfinite(qx) || !std::isfinite(qy) || !std::isfinite(qz))
  {
    return;
  }

  float roll = 0.0F;
  float pitch = 0.0F;
  float yaw = 0.0F;
  quaternion_to_rpy(qw, qx, qy, qz, roll, pitch, yaw);
  write_imu_cmd(qw, qx, qy, qz, roll, pitch, yaw);
}

bool RCSerialDriver::write_pc_frame(uint8_t cmd, const uint8_t *payload, uint8_t payload_len)
{
  if (payload_len > PC_FRAME_MAX_PAYLOAD)
  {
    return false;
  }
  if (!is_connected_.load())
  {
    return false;
  }

  std::array<uint8_t, PC_FRAME_MAX_SIZE> frame{};
  frame[0] = PC_FRAME_HEADER_0;
  frame[1] = PC_FRAME_HEADER_1;
  frame[2] = payload_len;
  frame[3] = cmd;
  if (payload_len > 0U && payload != nullptr)
  {
    std::memcpy(&frame[kPcFramePayloadOffset], payload, payload_len);
  }

  const size_t crc_offset = kPcFramePayloadOffset + payload_len;
  const uint16_t crc = crc16::CRC16_Calc(frame.data(), crc_offset, CRC16_INIT);
  frame[crc_offset] = static_cast<uint8_t>(crc & 0xFFU);
  frame[crc_offset + 1U] = static_cast<uint8_t>((crc >> 8U) & 0xFFU);
  const size_t frame_size = crc_offset + kPcFrameCrcSize;

  size_t bytes_written = 0;
  {
    std::lock_guard<std::mutex> lock(serial_mutex_);
    if (serial_port_ == nullptr || !serial_port_->is_open())
    {
      is_connected_ = false;
      return false;
    }
    bytes_written = serial_port_->write(frame.data(), frame_size);
  }

  if (bytes_written == frame_size)
  {
    ++tx_count_;
    if (serial_tx_raw_pub_ != nullptr)
    {
      std_msgs::msg::String msg;
      std::ostringstream out;
      out << "cmd=0x" << std::uppercase << std::hex << std::setw(2) << std::setfill('0')
          << static_cast<int>(cmd) << " len=" << std::dec << payload_len << " frame=";
      for (size_t i = 0; i < frame_size; ++i)
      {
        if (i > 0)
        {
          out << ' ';
        }
        out << std::uppercase << std::hex << std::setw(2) << std::setfill('0')
            << static_cast<int>(frame[i]);
      }
      msg.data = out.str();
      serial_tx_raw_pub_->publish(msg);
    }
    return true;
  }

  RCLCPP_WARN(get_logger(), "partial serial write: %zu/%zu", bytes_written, frame_size);
  is_connected_ = false;
  return false;
}

float RCSerialDriver::filter_chassis_vx(float vx)
{
  if (!enable_chassis_vx_filter_)
  {
    return vx;
  }

  if (std::fabs(vx) <= static_cast<float>(chassis_vx_deadband_))
  {
    filtered_chassis_vx_ = 0.0F;
    has_filtered_chassis_vx_ = true;
    last_chassis_vx_time_ = std::chrono::steady_clock::now();
    return 0.0F;
  }

  const auto now = std::chrono::steady_clock::now();
  float dt = std::chrono::duration<float>(now - last_chassis_vx_time_).count();
  last_chassis_vx_time_ = now;
  if (!has_filtered_chassis_vx_)
  {
    filtered_chassis_vx_ = 0.0F;
    has_filtered_chassis_vx_ = true;
  }
  if (dt <= 0.0F || dt > 0.2F)
  {
    dt = 0.02F;
  }

  const float alpha = std::clamp(static_cast<float>(chassis_vx_filter_alpha_), 0.0F, 1.0F);
  float target_vx = filtered_chassis_vx_ + alpha * (vx - filtered_chassis_vx_);

  if (chassis_vx_accel_limit_ > 0.0)
  {
    const float max_delta = static_cast<float>(chassis_vx_accel_limit_ * dt);
    const float delta = target_vx - filtered_chassis_vx_;
    if (delta > max_delta)
    {
      target_vx = filtered_chassis_vx_ + max_delta;
    }
    else if (delta < -max_delta)
    {
      target_vx = filtered_chassis_vx_ - max_delta;
    }
  }

  filtered_chassis_vx_ = target_vx;
  return filtered_chassis_vx_;
}

void RCSerialDriver::write_chassis_cmd(float vx, float vy, float wz)
{
  const float filtered_vx = filter_chassis_vx(vx);
  const float mcu_vx = invert_chassis_vx_ ? -filtered_vx : filtered_vx;
  const float mcu_vy = vy;
  const float mcu_wz = invert_chassis_wz_ ? -wz : wz;

  std::array<uint8_t, 12U> payload{};
  write_float(&payload[0], mcu_vx);
  write_float(&payload[4], mcu_vy);
  write_float(&payload[8], mcu_wz);

  rc_msgs::msg::DataPC debug_msg{};
  debug_msg.command_cmd = PC_CMD_CHASSIS;
  debug_msg.vx = mcu_vx;
  debug_msg.vy = mcu_vy;
  debug_msg.wz = mcu_wz;
  publish_pc_debug(
    debug_msg,
    write_pc_frame(PC_CMD_CHASSIS, payload.data(), static_cast<uint8_t>(payload.size())));
}

void RCSerialDriver::write_pole_cmd(uint8_t mode, float lift_front, float lift_back)
{
  std::array<uint8_t, 9U> payload{};
  payload[0] = mode;
  write_float(&payload[1], lift_front);
  write_float(&payload[5], lift_back);

  rc_msgs::msg::DataPC debug_msg{};
  debug_msg.command_cmd = PC_CMD_POLE;
  debug_msg.pole_mode = mode;
  debug_msg.pole_lift_front = lift_front;
  debug_msg.pole_lift_back = lift_back;
  publish_pc_debug(
    debug_msg,
    write_pc_frame(PC_CMD_POLE, payload.data(), static_cast<uint8_t>(payload.size())));
}

void RCSerialDriver::write_step_cmd(
  uint8_t template_id, uint8_t travel_dir, float target_yaw_rad, float yaw_tolerance_rad)
{
  std::array<uint8_t, 10U> payload{};

  // payload[0] 是 PC_StepTemplate_t，payload[1] 是 PC_StepDir_t。
  // 两个 yaw 字段从 ROS 命令开始就是弧度制，这里只按协议打包。
  payload[0] = template_id;
  payload[1] = travel_dir;
  write_float(&payload[2], target_yaw_rad);
  write_float(&payload[6], yaw_tolerance_rad);

  rc_msgs::msg::DataPC debug_msg{};
  debug_msg.command_cmd = PC_CMD_STEP;
  debug_msg.step_template = template_id;
  debug_msg.step_travel_dir = travel_dir;
  debug_msg.step_target_yaw_rad = target_yaw_rad;
  debug_msg.step_yaw_tolerance_rad = yaw_tolerance_rad;
  publish_pc_debug(
    debug_msg,
    write_pc_frame(PC_CMD_STEP, payload.data(), static_cast<uint8_t>(payload.size())));
}

void RCSerialDriver::write_arm_simple_cmd(
  uint8_t mode, uint8_t point_mode, uint8_t suction,
  float target_joint1_rad, float target_joint2_rad)
{
  std::array<uint8_t, 11U> payload{};
  payload[0] = mode;
  payload[1] = point_mode;
  payload[2] = suction;
  write_float(&payload[3], target_joint1_rad);
  write_float(&payload[7], target_joint2_rad);

  rc_msgs::msg::DataPC debug_msg{};
  debug_msg.command_cmd = PC_CMD_ARM_SIMPLE;
  debug_msg.arm_simple_mode = mode;
  debug_msg.arm_simple_point_mode = point_mode;
  debug_msg.arm_simple_suction = suction;
  debug_msg.arm_simple_target_joint1_rad = target_joint1_rad;
  debug_msg.arm_simple_target_joint2_rad = target_joint2_rad;
  publish_pc_debug(
    debug_msg,
    write_pc_frame(PC_CMD_ARM_SIMPLE, payload.data(), static_cast<uint8_t>(payload.size())));
}

void RCSerialDriver::write_rod_new_cmd(
  uint8_t mode, uint8_t pose, uint8_t grip, float target_angle_rad)
{
  std::array<uint8_t, 7U> payload{};
  payload[0] = mode;
  payload[1] = pose;
  payload[2] = grip;
  write_float(&payload[3], target_angle_rad);

  rc_msgs::msg::DataPC debug_msg{};
  debug_msg.command_cmd = PC_CMD_ROD_NEW;
  debug_msg.rod_new_mode = mode;
  debug_msg.rod_new_pose = pose;
  debug_msg.rod_new_grip = grip;
  debug_msg.rod_new_target_angle_rad = target_angle_rad;
  publish_pc_debug(
    debug_msg,
    write_pc_frame(PC_CMD_ROD_NEW, payload.data(), static_cast<uint8_t>(payload.size())));
}

void RCSerialDriver::write_ore_store_cmd(
  uint8_t mode, uint8_t force_rehome, float platform_target_rad)
{
  std::array<uint8_t, 6U> payload{};
  payload[0] = mode;
  payload[1] = force_rehome;
  write_float(&payload[2], platform_target_rad);

  rc_msgs::msg::DataPC debug_msg{};
  debug_msg.command_cmd = PC_CMD_ORE_STORE;
  debug_msg.ore_store_mode = mode;
  debug_msg.ore_store_force_rehome = force_rehome;
  debug_msg.ore_store_platform_target_rad = platform_target_rad;
  publish_pc_debug(
    debug_msg,
    write_pc_frame(PC_CMD_ORE_STORE, payload.data(), static_cast<uint8_t>(payload.size())));
}

void RCSerialDriver::write_auto_action_cmd(uint8_t action)
{
  std::array<uint8_t, 1U> payload{};
  payload[0] = action;

  rc_msgs::msg::DataPC debug_msg{};
  debug_msg.command_cmd = PC_CMD_AUTO_ACTION;
  debug_msg.auto_action = action;
  publish_pc_debug(
    debug_msg,
    write_pc_frame(PC_CMD_AUTO_ACTION, payload.data(), static_cast<uint8_t>(payload.size())));
}

void RCSerialDriver::write_imu_cmd(
  float qw, float qx, float qy, float qz, float roll, float pitch, float yaw)
{
  std::array<uint8_t, 28U> payload{};
  write_float(&payload[0], qw);
  write_float(&payload[4], qx);
  write_float(&payload[8], qy);
  write_float(&payload[12], qz);
  write_float(&payload[16], roll);
  write_float(&payload[20], pitch);
  write_float(&payload[24], yaw);

  rc_msgs::msg::DataPC debug_msg{};
  debug_msg.command_cmd = PC_CMD_IMU;
  debug_msg.qw = qw;
  debug_msg.qx = qx;
  debug_msg.qy = qy;
  debug_msg.qz = qz;
  debug_msg.roll = roll;
  debug_msg.pitch = pitch;
  debug_msg.yaw = yaw;
  publish_pc_debug(
    debug_msg,
    write_pc_frame(PC_CMD_IMU, payload.data(), static_cast<uint8_t>(payload.size())));
}

void RCSerialDriver::send_heartbeat()
{
  rc_msgs::msg::DataPC debug_msg{};
  debug_msg.command_cmd = PC_CMD_HEARTBEAT;
  publish_pc_debug(debug_msg, write_pc_frame(PC_CMD_HEARTBEAT, nullptr, 0U));
}

void RCSerialDriver::publish_pc_debug(const rc_msgs::msg::DataPC &msg, bool sent)
{
  if (sent && data_pc_pub_ != nullptr)
  {
    data_pc_pub_->publish(msg);
  }
  if (sent && msg.command_cmd == PC_CMD_STEP && data_pc_step_pub_ != nullptr)
  {
    data_pc_step_pub_->publish(msg);
  }
}

void RCSerialDriver::process_pc_frame(uint8_t cmd, const uint8_t *payload, uint8_t payload_len)
{
  bool publish_mcu = false;
  rc_msgs::msg::DataMCU mcu_msg{};
  mcu_msg.feedback_cmd = cmd;

  switch (cmd)
  {
    case PC_FEEDBACK_HEARTBEAT:
      if (payload_len != 0U)
      {
        ++frame_error_count_;
        return;
      }
      break;

    case PC_FEEDBACK_CHASSIS:
      if (payload_len != sizeof(PC_ChassisFeedback_t))
      {
        ++frame_error_count_;
        return;
      }
      mcu_msg.vx = read_float(&payload[0]);
      mcu_msg.vy = read_float(&payload[4]);
      mcu_msg.wz = read_float(&payload[8]);
      publish_mcu = true;
      break;

    case PC_FEEDBACK_POLE:
      // Older lower firmware returned only lift[2] (8 bytes); current protocol
      // returns full PC_PoleFeedback_t with lift[2] and motor_total_angle[4].
      if (payload_len != 8U && payload_len != sizeof(PC_PoleFeedback_t))
      {
        ++frame_error_count_;
        return;
      }
      mcu_msg.pole_lift_front = read_float(&payload[0]);
      mcu_msg.pole_lift_back = read_float(&payload[4]);
      if (payload_len == sizeof(PC_PoleFeedback_t))
      {
        mcu_msg.pole_motor_total_angle_0 = read_float(&payload[8]);
        mcu_msg.pole_motor_total_angle_1 = read_float(&payload[12]);
        mcu_msg.pole_motor_total_angle_2 = read_float(&payload[16]);
        mcu_msg.pole_motor_total_angle_3 = read_float(&payload[20]);
      }
      publish_mcu = true;
      break;

    case PC_FEEDBACK_STEP:
      if (payload_len != sizeof(PC_StepFeedback_t))
      {
        ++frame_error_count_;
        return;
      }
      mcu_msg.step_state = payload[0];
      mcu_msg.step_result = payload[1];
      mcu_msg.step_fault = payload[2];
      mcu_msg.step_template = payload[3];
      mcu_msg.step_index = payload[4];
      mcu_msg.step_progress = read_float(&payload[6]);
      publish_mcu = true;
      break;

    case PC_FEEDBACK_ARM_SIMPLE:
      if (payload_len != sizeof(PC_ArmSimpleFeedback_t))
      {
        ++frame_error_count_;
        return;
      }
      mcu_msg.arm_simple_mode = payload[0];
      mcu_msg.arm_simple_point_mode = payload[1];
      mcu_msg.arm_simple_suction = payload[2];
      mcu_msg.arm_simple_joint1_angle_rad = read_float(&payload[3]);
      mcu_msg.arm_simple_joint1_velocity_rad_s = read_float(&payload[7]);
      mcu_msg.arm_simple_joint2_angle_rad = read_float(&payload[11]);
      publish_mcu = true;
      break;

    case PC_FEEDBACK_ROD_NEW:
      if (payload_len != sizeof(PC_RodNewFeedback_t))
      {
        ++frame_error_count_;
        return;
      }
      mcu_msg.rod_new_mode = payload[0];
      mcu_msg.rod_new_pose = payload[1];
      mcu_msg.rod_new_grip = payload[2];
      mcu_msg.rod_new_at_target = payload[3];
      mcu_msg.rod_new_target_angle_rad = read_float(&payload[4]);
      mcu_msg.rod_new_tracked_angle_rad = read_float(&payload[8]);
      mcu_msg.rod_new_tracked_velocity_rad_s = read_float(&payload[12]);
      mcu_msg.rod_new_feedback_angle_rad = read_float(&payload[16]);
      publish_mcu = true;
      break;

    case PC_FEEDBACK_ORE_STORE:
      if (payload_len != sizeof(PC_OreStoreFeedback_t))
      {
        ++frame_error_count_;
        return;
      }
      mcu_msg.ore_store_mode = payload[0];
      mcu_msg.ore_store_all_homed = payload[1];
      mcu_msg.ore_store_online_mask = payload[2];
      mcu_msg.ore_store_homed_mask = payload[3];
      mcu_msg.ore_store_platform_position_rad = read_float(&payload[4]);
      publish_mcu = true;
      break;

    case PC_FEEDBACK_AUTO_ACTION:
      if (payload_len != sizeof(PC_AutoActionFeedback_t))
      {
        ++frame_error_count_;
        return;
      }
      mcu_msg.auto_action_action = payload[0];
      mcu_msg.auto_action_busy = payload[1];
      mcu_msg.auto_action_subsystem = payload[2];
      mcu_msg.auto_action_state = payload[3];
      mcu_msg.auto_action_result = payload[4];
      mcu_msg.auto_action_fault = payload[5];
      mcu_msg.auto_action_step_index = payload[6];
      mcu_msg.auto_action_step_phase = payload[7];
      mcu_msg.auto_action_active_position = payload[8];
      mcu_msg.auto_action_occupancy_mask = payload[9];
      mcu_msg.auto_action_ore_action = payload[10];
      mcu_msg.auto_action_ore_state = payload[11];
      mcu_msg.auto_action_ore_result = payload[12];
      mcu_msg.auto_action_ore_fault = payload[13];
      mcu_msg.auto_action_ore_step_index = payload[14];
      mcu_msg.auto_action_ore_step_phase = payload[15];
      mcu_msg.auto_action_ore_active_position = payload[16];
      mcu_msg.auto_action_ore_occupancy_mask = payload[17];
      mcu_msg.auto_action_rod_state = payload[18];
      mcu_msg.auto_action_rod_result = payload[19];
      mcu_msg.auto_action_rod_fault = payload[20];
      mcu_msg.auto_action_rod_step_index = payload[21];
      mcu_msg.auto_action_flags = payload[22];
      mcu_msg.auto_action_reserved = payload[23];
      publish_mcu = true;
      break;

    case PC_FEEDBACK_IR_ORE:
      if (payload_len != sizeof(PC_IrOreFeedback_t))
      {
        ++frame_error_count_;
        return;
      }
      mcu_msg.ir_ore_valid = payload[0];
      mcu_msg.ir_ore_fresh = payload[1];
      mcu_msg.ir_ore_status = payload[2];
      mcu_msg.ir_ore_count = payload[3];
      mcu_msg.ir_ore_type.assign(&payload[4], &payload[4 + PC_IR_ORE_POSITION_COUNT]);
      std::memcpy(&mcu_msg.ir_ore_age_ms, &payload[16], sizeof(uint32_t));
      std::memcpy(&mcu_msg.ir_ore_rx_count, &payload[20], sizeof(uint32_t));
      publish_mcu = true;
      break;

    case PC_FEEDBACK_STATUS:
      if (payload_len != sizeof(PC_StatusFeedback_t))
      {
        ++frame_error_count_;
        return;
      }
      mcu_msg.status_online = payload[0];
      std::memcpy(&mcu_msg.status_recv_count, &payload[1], sizeof(uint32_t));
      mcu_msg.status_cpu_temp = read_float(&payload[5]);
      mcu_msg.status_command_source = payload[9];
      publish_mcu = true;
      break;

    default:
      ++frame_error_count_;
      return;
  }

  ++rx_count_;
  last_receive_time_ = std::chrono::steady_clock::now();
  if (publish_mcu)
  {
    data_mcu_pub_->publish(mcu_msg);
  }
}

void RCSerialDriver::process_serial_buffer()
{
  while (true)
  {
    if (serial_buffer_.size() < kPcFrameMinSize)
    {
      return;
    }

    const size_t header_pos = find_pc_header(serial_buffer_);
    if (header_pos == std::string::npos)
    {
      const bool keep_possible_header =
        static_cast<uint8_t>(serial_buffer_.back()) == kPcRxFrameHeader0;
      serial_buffer_.erase(0, keep_possible_header ? serial_buffer_.size() - 1U : serial_buffer_.size());
      return;
    }
    if (header_pos > 0U)
    {
      serial_buffer_.erase(0, header_pos);
    }
    if (serial_buffer_.size() < kPcFrameMinSize)
    {
      return;
    }

    const auto payload_len = static_cast<uint8_t>(serial_buffer_[2]);
    if (payload_len > PC_FRAME_MAX_PAYLOAD)
    {
      ++frame_error_count_;
      serial_buffer_.erase(0, 1);
      continue;
    }

    const size_t frame_size = kPcFramePayloadOffset + payload_len + kPcFrameCrcSize;
    if (serial_buffer_.size() < frame_size)
    {
      return;
    }

    const auto *frame = reinterpret_cast<const uint8_t *>(serial_buffer_.data());
    if (!crc16::CRC16_Verify(frame, frame_size))
    {
      ++crc_error_count_;
      serial_buffer_.erase(0, 1);
      continue;
    }

    process_pc_frame(frame[3], &frame[kPcFramePayloadOffset], payload_len);
    serial_buffer_.erase(0, frame_size);

    if (serial_buffer_.size() > 4096U)
    {
      ++frame_error_count_;
      serial_buffer_.clear();
      return;
    }
  }
}

void RCSerialDriver::receive_data()
{
  while (rclcpp::ok() && running_.load())
  {
    if (!is_connected_)
    {
      reopen_port();
      std::this_thread::sleep_for(std::chrono::milliseconds(reconnect_interval_ms_));
      continue;
    }

    size_t available = 0;
    std::string buffer;
    {
      std::lock_guard<std::mutex> lock(serial_mutex_);
      if (serial_port_ == nullptr || !serial_port_->is_open())
      {
        is_connected_ = false;
        continue;
      }
      available = serial_port_->available();
      if (available > 0U)
      {
        buffer = serial_port_->read(available);
      }
    }

    if (available == 0U)
    {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
      continue;
    }

    if (buffer.empty())
    {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
      continue;
    }

    serial_buffer_ += buffer;
    process_serial_buffer();
  }
}

void RCSerialDriver::reopen_port()
{
  close_port();
  if (open_port())
  {
    is_connected_ = true;
    serial_buffer_.clear();
    RCLCPP_INFO(get_logger(), "serial port reconnected");
  }
}

void RCSerialDriver::statistics_timer_callback()
{
  if (!is_connected_)
  {
    RCLCPP_WARN(get_logger(), "serial status: disconnected");
    return;
  }

  const auto now = std::chrono::steady_clock::now();
  const auto duration = std::chrono::duration_cast<std::chrono::seconds>(
    now - last_receive_time_).count();

  RCLCPP_INFO(
    get_logger(),
    "rx=%lu tx=%lu crc_errors=%lu frame_errors=%lu last_rx=%lds",
    rx_count_.load(),
    tx_count_.load(),
    crc_error_count_.load(),
    frame_error_count_.load(),
    duration);
}

}  // namespace rc_serial_driver

RCLCPP_COMPONENTS_REGISTER_NODE(rc_serial_driver::RCSerialDriver)
