#pragma once

#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "geometry_msgs/msg/twist.hpp"
#include "rc_msgs/msg/data_ai.hpp"
#include "rc_msgs/msg/data_mcu.hpp"
#include "rc_msgs/msg/data_pc.hpp"
#include "rc_msgs/msg/step_cmd.hpp"
#include "rc_serial_driver/crc.hpp"
#include "rc_serial_driver/protocol.hpp"
#include "rc_serial_driver/serial_port.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "std_msgs/msg/string.hpp"

namespace rc_serial_driver
{

class RCSerialDriver : public rclcpp::Node
{
public:
  explicit RCSerialDriver(const rclcpp::NodeOptions &options);
  ~RCSerialDriver() override;

private:
  bool write_pc_frame(uint8_t cmd, const uint8_t *payload, uint8_t payload_len);
  float filter_chassis_vx(float vx);
  void write_chassis_cmd(float vx, float vy, float wz);
  void write_pole_cmd(uint8_t mode, float lift_front, float lift_back);
  void write_step_cmd(
    uint8_t template_id, uint8_t travel_dir, float target_yaw_rad, float yaw_tolerance_rad);
  void write_arm_simple_cmd(
    uint8_t mode, uint8_t point_mode, uint8_t suction,
    float target_joint1_rad, float target_joint2_rad);
  void write_rod_new_cmd(uint8_t mode, uint8_t pose, uint8_t grip, float target_angle_rad);
  void write_ore_store_cmd(uint8_t mode, uint8_t force_rehome, float platform_target_rad);
  void write_auto_action_cmd(uint8_t action);
  void write_imu_cmd(float qw, float qx, float qy, float qz, float roll, float pitch, float yaw);
  void send_heartbeat();
  void publish_pc_debug(const rc_msgs::msg::DataPC &msg, bool sent);
  void process_pc_frame(uint8_t cmd, const uint8_t *payload, uint8_t payload_len);
  void process_serial_buffer();

  bool open_port();
  void close_port();
  void receive_data();
  void reopen_port();

  void data_ai_callback(const rc_msgs::msg::DataAI::SharedPtr msg);
  void step_cmd_callback(const rc_msgs::msg::StepCmd::SharedPtr msg);
  void cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg);
  void imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg);
  void step_cmd_repeat_timer_callback();
  void attitude_tf_timer_callback();
  void statistics_timer_callback();
  void try_send_attitude(float qw, float qx, float qy, float qz);

  std::string device_name_;
  int baud_rate_;
  int reconnect_interval_ms_;
  bool enable_statistics_;
  int heartbeat_period_ms_;
  bool enable_imu_forward_;
  int imu_period_ms_;
  int step_cmd_repeat_period_ms_;
  int step_cmd_repeat_timeout_ms_;
  bool enable_chassis_vx_filter_;
  bool invert_chassis_vx_;
  bool invert_chassis_wz_;
  double chassis_vx_filter_alpha_;
  double chassis_vx_accel_limit_;
  double chassis_vx_deadband_;
  double chassis_vy_deadband_;
  std::string attitude_source_;
  std::string attitude_fixed_frame_;
  std::string attitude_fallback_fixed_frame_;
  std::string attitude_child_frame_;

  std::unique_ptr<SerialPort> serial_port_;
  std::mutex serial_mutex_;

  rclcpp::Publisher<rc_msgs::msg::DataMCU>::SharedPtr data_mcu_pub_;
  rclcpp::Publisher<rc_msgs::msg::DataPC>::SharedPtr data_pc_pub_;
  rclcpp::Publisher<rc_msgs::msg::DataPC>::SharedPtr data_pc_step_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr serial_tx_raw_pub_;
  rclcpp::Subscription<rc_msgs::msg::DataAI>::SharedPtr data_ai_sub_;
  rclcpp::Subscription<rc_msgs::msg::StepCmd>::SharedPtr step_cmd_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;

  rclcpp::TimerBase::SharedPtr statistics_timer_;
  rclcpp::TimerBase::SharedPtr heartbeat_timer_;
  rclcpp::TimerBase::SharedPtr step_cmd_repeat_timer_;
  rclcpp::TimerBase::SharedPtr attitude_tf_timer_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

  std::thread read_thread_;
  std::atomic<bool> running_;
  std::atomic<bool> is_connected_;

  std::string serial_buffer_;
  std::chrono::steady_clock::time_point last_attitude_send_time_;
  std::chrono::steady_clock::time_point last_chassis_vx_time_;
  std::chrono::steady_clock::time_point last_step_cmd_time_;
  rc_msgs::msg::StepCmd last_step_cmd_;
  float filtered_chassis_vx_{0.0F};
  bool has_filtered_chassis_vx_{false};
  bool has_recent_step_cmd_{false};

  std::atomic<uint64_t> rx_count_{0};
  std::atomic<uint64_t> tx_count_{0};
  std::atomic<uint64_t> crc_error_count_{0};
  std::atomic<uint64_t> frame_error_count_{0};
  std::chrono::steady_clock::time_point last_receive_time_;
};

}  // namespace rc_serial_driver
