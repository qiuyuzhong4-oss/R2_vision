#pragma once

#include <optional>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/int32_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <yaml-cpp/yaml.h>

#include "rc_decision/common.hpp"

namespace rc_decision
{

class MerlinRouteAdapterNode : public rclcpp::Node
{
public:
  MerlinRouteAdapterNode();

private:
  void on_command(const std_msgs::msg::String::SharedPtr msg);
  void request_plan(const CommandMap & cmd);
  std::vector<int32_t> build_kfs_request(const CommandMap & cmd) const;
  void publish_kfs_request();
  void on_plan_status(const std_msgs::msg::Int32::SharedPtr msg);
  void on_waypoints(const std_msgs::msg::Float32MultiArray::SharedPtr msg);
  void on_steps(const std_msgs::msg::Float32MultiArray::SharedPtr msg);
  void tick();
  void try_finalize_plan();
  std::optional<std::vector<float>> normalize_waypoints(const std::vector<float> & data) const;
  std::pair<std::optional<int>, std::optional<int>> extract_entry_exit(
    const std::vector<float> & data) const;
  void fail(const std::string & reason);
  void reset();
  void publish_state();

  YAML::Node config_;
  YAML::Node plan_cfg_;

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr command_sub_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr plan_status_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr waypoints_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr steps_sub_;
  rclcpp::Publisher<std_msgs::msg::Int32MultiArray>::SharedPtr kfs_info_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr ready_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::string state_{"IDLE"};
  std::string command_id_;
  rclcpp::Time request_started_at_;
  std::optional<int> last_plan_status_;
  std::optional<std::vector<float>> latest_waypoints_;
  std::vector<float> latest_steps_;
  std::vector<int32_t> latest_kfs_request_;
  std::string last_error_;
  std::optional<int> entry_cell_;
  std::optional<int> exit_cell_;
  rclcpp::Time last_kfs_request_publish_at_;

  double plan_timeout_s_{3.0};
  double kfs_request_repeat_period_s_{0.2};
  double default_wait_{0.0};
  double default_speed_{0.4};
  double default_tolerance_{0.35};
  int default_pole_mode_{0};
  std::vector<double> default_pole_lift_{0.0, 0.0};
  double default_yaw_tolerance_{0.0523598776};
};

bool looks_like_waypoint_sequence(const std::vector<float> & data, size_t stride);
bool looks_like_full_waypoint_sequence(const std::vector<float> & data);
bool looks_like_tolerance_waypoint_sequence(const std::vector<float> & data);

}  // namespace rc_decision
