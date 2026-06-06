#pragma once

#include <optional>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <yaml-cpp/yaml.h>

#include <rc_msgs/msg/data_ai.hpp>
#include <rc_msgs/msg/data_mcu.hpp>
#include <rc_msgs/msg/nav_goal.hpp>
#include <rc_msgs/msg/nav_status.hpp>

#include "rc_decision/common.hpp"

namespace rc_decision
{

struct RouteGoal
{
  std::string name;
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
  double speed{0.4};
  double tolerance{0.35};
  double yaw_tolerance{0.0523598776};
  double wait_time{0.0};
  int control_mode{0};
  int pole_mode{0};
  std::vector<double> pole_lift{0.0, 0.0};
  bool has_travel_pole_override{false};
  int travel_pole_mode{0};
  std::vector<double> travel_pole_lift{0.0, 0.0};
  double arrival_pole_feedback_tolerance{0.1};
  bool has_post_pole_action{false};
  int post_pole_mode{0};
  std::vector<double> post_pole_lift{0.0, 0.0};
  double post_pole_feedback_tolerance{0.1};
  double post_pole_wait_time{0.0};
  bool has_pre_post_pole_auto_action{false};
  int pre_post_pole_auto_action{0};
  double pre_post_pole_auto_action_timeout_s{10.0};
  double pre_post_pole_auto_action_repeat_period_s{0.5};
  bool has_pre_next_pole_action{false};
  int pre_next_pole_mode{0};
  std::vector<double> pre_next_pole_lift{0.0, 0.0};
  double pre_next_pole_feedback_tolerance{0.1};
  std::string kind{"fixed"};
  int src{-99};
  int dst{-99};
  double step_height_cm{0.0};
};

class RouteExecutorNode : public rclcpp::Node
{
public:
  RouteExecutorNode();

private:
  void on_command(const std_msgs::msg::String::SharedPtr msg);
  void on_nav_status(const rc_msgs::msg::NavStatus::SharedPtr msg);
  void on_mcu(const rc_msgs::msg::DataMCU::SharedPtr msg);
  void on_merlin_waypoints(const std_msgs::msg::Float32MultiArray::SharedPtr msg);
  void tick();

  void start_fixed_route(const CommandMap & cmd);
  void start_merlin_route(const CommandMap & cmd);
  void start_route(
    const std::string & command_id, const std::string & route_name,
    const std::vector<RouteGoal> & goals);
  std::optional<RouteGoal> fixed_goal(const std::string & name) const;
  std::vector<RouteGoal> decode_merlin_waypoints(const std::vector<float> & data);
  void send_current_goal();

  RouteGoal travel_pole_goal(const RouteGoal & goal) const;
  void set_active_pole_goal(const RouteGoal & goal);
  void clear_active_pole_goal();
  void tick_active_pole_command(const rclcpp::Time & current);
  void publish_pole_command(const RouteGoal & goal, int repeat_count = 3);
  void publish_pole_command_direct(int pole_mode, const std::vector<double> & pole_lift, int repeat_count = 3);
  void start_arrival_pole_action(const RouteGoal & goal);
  void tick_arrival_pole_action(const rclcpp::Time & current);
  void clear_arrival_pole_action();
  bool arrival_pole_feedback_matches_target() const;
  void start_pre_post_pole_auto_action(const RouteGoal & goal);
  void tick_pre_post_pole_auto_action(const rclcpp::Time & current);
  void clear_pre_post_pole_auto_action();
  bool pre_post_pole_feedback_matches_target(const RouteGoal & goal) const;
  void start_post_goal_pole_action(const RouteGoal & goal);
  void tick_post_goal_pole_action(const rclcpp::Time & current);
  void clear_post_goal_pole_action();
  bool pole_feedback_matches_target() const;
  void start_pre_next_pole_action(const RouteGoal & goal);
  void tick_pre_next_pole_action(const rclcpp::Time & current);
  void clear_pre_next_pole_action();
  bool pre_next_pole_feedback_matches_target() const;
  void start_initial_pole_publish();
  void stop_initial_pole_publish();
  void publish_initial_pole_command();

  std::optional<double> height_for_pos(int pos) const;
  std::optional<int> pick_action_for_goal(const RouteGoal & goal) const;
  void start_pick_action(const RouteGoal & goal);
  void start_chamber_action();
  void start_suction_release();
  void publish_auto_action(int action);
  void publish_chamber_frame();
  void publish_suction_release_frame();
  void tick_pick_action(const rclcpp::Time & current);
  void clear_pick_action_state();

  void advance_goal();
  void advance_goal_after_arrival_pole();
  void finish_goal_wait();
  void finish_goal_actions();
  void complete_current_goal();
  void handle_goal_failure(const std::string & reason);
  void stop(const std::string & status);
  void fail(const std::string & command_id, const std::string & route_name, const std::string & reason);
  void clear_goal_wait();
  void publish_state(const std::string & status);

  YAML::Node root_config_;
  YAML::Node config_;
  YAML::Node kfs_params_;
  YAML::Node waypoints_;
  YAML::Node routes_;

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr command_sub_;
  rclcpp::Subscription<rc_msgs::msg::NavStatus>::SharedPtr nav_status_sub_;
  rclcpp::Subscription<rc_msgs::msg::DataMCU>::SharedPtr data_mcu_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr merlin_wp_sub_;
  rclcpp::Publisher<rc_msgs::msg::NavGoal>::SharedPtr nav_goal_pub_;
  rclcpp::Publisher<rc_msgs::msg::DataAI>::SharedPtr data_ai_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::TimerBase::SharedPtr initial_pole_timer_;

  int max_nav_retry_{2};
  double nav_timeout_s_{30.0};
  double merlin_waypoint_wait_timeout_s_{2.0};
  int default_control_mode_{0};
  double default_wait_{0.0};
  double default_speed_{0.4};
  double default_tolerance_{0.35};
  double default_yaw_tolerance_{0.0523598776};
  int default_pole_mode_{0};
  std::vector<double> default_pole_lift_{0.0, 0.0};
  std::string initial_pole_waypoint_{"birth"};
  bool initial_pole_publish_forever_{false};
  int initial_pole_publish_count_{10};
  double initial_pole_publish_period_s_{0.2};
  double pole_repeat_period_s_{0.2};
  std::vector<double> step_heights_cm_;
  double outside_height_cm_{0.0};

  double pick_action_timeout_s_{10.0};
  double pick_action_repeat_period_s_{0.2};
  int chamber_frame_count_{10};
  double chamber_repeat_period_s_{0.05};
  int suction_release_frames_{1};
  double suction_release_repeat_period_s_{0.05};
  int suction_release_mode_{0};
  int suction_release_point_mode_{0};

  bool active_{false};
  std::string command_id_;
  std::string route_name_;
  std::vector<RouteGoal> goals_;
  size_t goal_index_{0};
  int goal_retry_{0};
  rclcpp::Time goal_started_at_;
  rclcpp::Time accept_reached_after_;
  bool seen_running_{false};
  std::optional<rc_msgs::msg::NavStatus> last_status_;
  std::optional<rc_msgs::msg::DataMCU> last_mcu_;
  std::optional<rc_msgs::msg::DataMCU> last_pole_mcu_;
  rclcpp::Time waiting_until_;
  std::string waiting_goal_name_;
  rclcpp::Time waiting_status_next_publish_at_;

  std::string pick_action_state_;
  int pick_action_id_{0};
  std::string pick_action_goal_name_;
  rclcpp::Time pick_action_started_at_;
  rclcpp::Time pick_action_last_publish_at_;
  int chamber_frames_sent_{0};
  int suction_release_frames_sent_{0};

  std::vector<RouteGoal> latest_merlin_goals_;
  std::optional<CommandMap> pending_merlin_command_;
  rclcpp::Time pending_merlin_started_at_;
  std::string last_error_;

  std::optional<RouteGoal> active_pole_goal_;
  rclcpp::Time last_pole_publish_at_;
  std::optional<RouteGoal> arrival_pole_goal_;
  rclcpp::Time arrival_pole_last_publish_at_;
  std::optional<RouteGoal> pre_post_pole_auto_action_goal_;
  rclcpp::Time pre_post_pole_auto_action_started_at_;
  rclcpp::Time pre_post_pole_auto_action_last_publish_at_;
  bool pre_post_pole_auto_action_sent_{false};
  std::optional<RouteGoal> post_goal_pole_goal_;
  rclcpp::Time post_goal_pole_last_publish_at_;
  std::optional<RouteGoal> pre_next_pole_goal_;
  rclcpp::Time pre_next_pole_last_publish_at_;
  std::optional<RouteGoal> initial_pole_goal_;
  int initial_pole_remaining_{0};
};

}  // namespace rc_decision
