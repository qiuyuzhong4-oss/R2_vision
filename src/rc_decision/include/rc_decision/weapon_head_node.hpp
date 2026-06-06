#pragma once

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>

#include <rc_msgs/msg/data_ai.hpp>
#include <rc_msgs/msg/data_mcu.hpp>

#include "rc_decision/common.hpp"

namespace rc_decision
{

class WeaponHeadNode : public rclcpp::Node
{
public:
  WeaponHeadNode();

private:
  void on_command(const std_msgs::msg::String::SharedPtr msg);
  void on_mcu(const rc_msgs::msg::DataMCU::SharedPtr msg);
  void on_docking_done(const std_msgs::msg::Bool::SharedPtr msg);
  void tick();

  void start_pick(const std::string & command_id);
  void publish_pick_action();
  void enter_wait_docking();
  void finish_done();
  void fail(const std::string & reason);
  void reset();
  void publish_state();

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr command_sub_;
  rclcpp::Subscription<rc_msgs::msg::DataMCU>::SharedPtr mcu_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr docking_sub_;
  rclcpp::Publisher<rc_msgs::msg::DataAI>::SharedPtr data_ai_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  int pick_auto_action_id_{7};
  double pick_timeout_s_{10.0};
  double docking_timeout_s_{0.0};
  double repeat_period_s_{0.5};
  bool accept_manual_pick_done_{true};

  std::string state_{"IDLE"};
  std::string command_id_;
  rclcpp::Time started_at_;
  rclcpp::Time last_publish_at_;
  std::string last_error_;
};

}  // namespace rc_decision
