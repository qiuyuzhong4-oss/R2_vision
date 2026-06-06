#pragma once

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <yaml-cpp/yaml.h>

#include "rc_decision/common.hpp"

namespace rc_decision
{

class MissionManagerNode : public rclcpp::Node
{
public:
  MissionManagerNode();

private:
  void on_mission_cmd(const std_msgs::msg::String::SharedPtr msg);
  void on_route_state(const std_msgs::msg::String::SharedPtr msg);
  void on_weapon_state(const std_msgs::msg::String::SharedPtr msg);
  void on_merlin_state(const std_msgs::msg::String::SharedPtr msg);

  void start_mission(const CommandMap & cmd);
  void start_fixed_route(const std::string & next_state, const std::vector<std::string> & goals);
  void start_configured_route(
    const std::string & next_state, const std::string & route_name,
    const std::vector<std::string> & fallback_goals);
  std::vector<std::string> pick_goals_from_command(const CommandMap & cmd) const;
  void start_weapon_pick();
  void request_merlin_plan();
  void start_merlin_route();
  void skip_current();
  void transition(const std::string & state, const std::string & phase);
  void fail(const std::string & reason);
  void reset();
  std::string new_command_id(const std::string & prefix);
  void publish_json(const rclcpp::Publisher<std_msgs::msg::String>::SharedPtr & pub,
    const std::string & payload);
  void publish_state();

  YAML::Node config_;
  YAML::Node routes_;
  YAML::Node weapon_cfg_;

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mission_cmd_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr route_state_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr weapon_state_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr merlin_state_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr mission_state_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr route_command_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr weapon_command_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr merlin_command_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::string state_{"IDLE"};
  std::string active_phase_;
  std::string expected_route_id_;
  std::string expected_weapon_id_;
  std::string expected_merlin_id_;
  std::vector<std::string> weapon_pick_goals_;
  bool pending_weapon_done_{false};
  std::string last_error_;
};

}  // namespace rc_decision
