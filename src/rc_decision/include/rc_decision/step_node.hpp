#pragma once

#include <optional>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>

#include <rc_msgs/msg/data_mcu.hpp>
#include <rc_msgs/msg/nav_status.hpp>
#include <rc_msgs/msg/step_cmd.hpp>

namespace rc_decision
{

struct StepTarget
{
  int index{0};
  int kind{0};
  int src{0};
  int dst{0};
  double trigger_x{0.0};
  double trigger_y{0.0};
  double trigger_yaw{0.0};
  int template_id{0};
  int travel_dir{0};
  double target_yaw_rad{0.0};
  double yaw_tolerance_rad{0.0};
};

class StepNode : public rclcpp::Node
{
public:
  StepNode();
  ~StepNode() override;

private:
  void on_waypoint_sequence(const std_msgs::msg::Float32MultiArray::SharedPtr msg);
  void on_step_sequence(const std_msgs::msg::Float32MultiArray::SharedPtr msg);
  void on_nav_status(const rc_msgs::msg::NavStatus::SharedPtr msg);
  void on_mcu(const rc_msgs::msg::DataMCU::SharedPtr msg);
  void tick();

  bool target_reached(const StepTarget & target, const rc_msgs::msg::NavStatus & status) const;
  void start_target(const StepTarget & target);
  void repeat_active_step(bool force = false);
  rc_msgs::msg::StepCmd make_step_cmd(const StepTarget & target) const;
  void publish_clear(const StepTarget & target);
  void finish_active(bool success);
  void abort_active();

  rclcpp::Publisher<rc_msgs::msg::StepCmd>::SharedPtr step_pub_;
  rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr step_seq_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr waypoint_seq_sub_;
  rclcpp::Subscription<rc_msgs::msg::NavStatus>::SharedPtr nav_status_sub_;
  rclcpp::Subscription<rc_msgs::msg::DataMCU>::SharedPtr mcu_sub_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::vector<StepTarget> targets_;
  size_t target_index_{0};
  std::optional<StepTarget> active_target_;
  rclcpp::Time active_started_at_;
  rclcpp::Time last_step_publish_at_;
  std::optional<rc_msgs::msg::NavStatus> last_nav_status_;
  rclcpp::Time last_nav_status_at_;
  rclcpp::Time sequence_received_at_;
  bool aborted_{false};

  double step_repeat_period_s_{0.1};
  double trigger_position_tolerance_{0.20};
  double trigger_yaw_tolerance_rad_{0.0872665};
  bool require_trigger_yaw_{true};
  bool clear_template_on_finish_{true};
  bool abort_on_step_failure_{true};
};

}  // namespace rc_decision
