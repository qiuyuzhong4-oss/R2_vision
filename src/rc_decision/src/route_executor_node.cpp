#include "rc_decision/route_executor_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <sstream>
#include <unordered_map>

namespace rc_decision
{
namespace
{

constexpr int NAV_STATUS_RUNNING = 1;
constexpr int NAV_STATUS_REACHED = 2;
constexpr int NAV_STATUS_FAILED = 3;
constexpr int PC_FEEDBACK_POLE = 0x91;
constexpr int PC_FEEDBACK_AUTO_ACTION = 0x96;
constexpr int PC_AUTO_ACTION_CHAMBER = 3;
constexpr int PC_AUTO_ACTION_PICK_POS_400 = 4;
constexpr int PC_AUTO_ACTION_PICK_POS_200 = 5;
constexpr int PC_AUTO_ACTION_PICK_NEG_200 = 6;
constexpr int PC_AUTO_ACTION_ROD_SPEARHEAD = 7;
constexpr int AUTO_RESULT_RUNNING = 1;
constexpr int AUTO_RESULT_SUCCESS = 2;
constexpr int AUTO_RESULT_FAIL = 3;
constexpr int AUTO_RESULT_ABORTED = 4;
constexpr size_t WAYPOINT_SEQUENCE_STRIDE = 14;
constexpr size_t TOLERANCE_WAYPOINT_SEQUENCE_STRIDE = 12;
constexpr size_t POLE_WAYPOINT_SEQUENCE_STRIDE = 10;
constexpr size_t LEGACY_WAYPOINT_SEQUENCE_STRIDE = 7;

std::vector<std::string> string_list_from_yaml(const YAML::Node & node)
{
  if (!node) {
    return {};
  }
  try {
    if (node.IsScalar()) {
      return {node.as<std::string>()};
    }
    if (node.IsSequence()) {
      std::vector<std::string> values;
      for (const auto & item : node) {
        values.push_back(item.as<std::string>());
      }
      return values;
    }
  } catch (const YAML::Exception &) {
  }
  return {};
}

std::vector<double> pole_lift_from_goal(const RouteGoal & goal, const std::vector<double> & fallback)
{
  if (goal.pole_lift.size() >= 2) {
    return {goal.pole_lift[0], goal.pole_lift[1]};
  }
  return fallback;
}

std::string active_goal_json(const std::optional<std::string> & value)
{
  if (value) {
    return json_field("active_goal", *value);
  }
  return json_field("active_goal", "null", false);
}

bool looks_like_waypoint_sequence(const std::vector<float> & data, size_t stride)
{
  if (data.empty() || data.size() % stride != 0) {
    return false;
  }
  for (size_t offset = 0; offset < data.size(); offset += stride) {
    const int kind = static_cast<int>(std::lround(data[offset]));
    const int src = static_cast<int>(std::lround(data[offset + 1]));
    const int dst = static_cast<int>(std::lround(data[offset + 2]));
    if (kind < 0 || kind > 3) {
      return false;
    }
    if (src < -1 || src > 12 || dst < -1 || dst > 12) {
      return false;
    }
  }
  return true;
}

bool looks_like_full_waypoint_sequence(const std::vector<float> & data)
{
  if (!looks_like_waypoint_sequence(data, WAYPOINT_SEQUENCE_STRIDE)) {
    return false;
  }
  for (size_t offset = 0; offset < data.size(); offset += WAYPOINT_SEQUENCE_STRIDE) {
    const double wait_time = data[offset + 7];
    const double speed = data[offset + 8];
    const double tolerance = data[offset + 9];
    const int pole_mode = static_cast<int>(std::lround(data[offset + 10]));
    const double yaw_tolerance = data[offset + 13];
    if (wait_time < 0.0 || speed <= 0.0 || tolerance <= 0.0 || yaw_tolerance <= 0.0) {
      return false;
    }
    if (pole_mode < 0 || pole_mode > 255) {
      return false;
    }
  }
  return true;
}

bool looks_like_tolerance_waypoint_sequence(const std::vector<float> & data)
{
  if (!looks_like_waypoint_sequence(data, TOLERANCE_WAYPOINT_SEQUENCE_STRIDE)) {
    return false;
  }
  for (size_t offset = 0; offset < data.size(); offset += TOLERANCE_WAYPOINT_SEQUENCE_STRIDE) {
    const double tolerance = data[offset + 7];
    const int pole_mode = static_cast<int>(std::lround(data[offset + 8]));
    const double yaw_tolerance = data[offset + 11];
    if (tolerance <= 0.0 || yaw_tolerance <= 0.0) {
      return false;
    }
    if (pole_mode < 0 || pole_mode > 255) {
      return false;
    }
  }
  return true;
}

}  // namespace

RouteExecutorNode::RouteExecutorNode()
: Node("route_executor_node")
{
  declare_parameter<std::string>("mission_config_path", default_config_path());
  const auto config_path = get_parameter("mission_config_path").as_string();
  root_config_ = load_yaml_file(config_path);
  config_ = mission_node_from_root(root_config_);
  kfs_params_ = root_config_["kfs_planner"] ? root_config_["kfs_planner"]["ros__parameters"] : YAML::Node();
  const auto topics = config_["topics"];
  waypoints_ = config_["waypoints"];
  routes_ = config_["routes"];

  const auto command_topic = yaml_get<std::string>(topics, "route_command", "/r2/route_command");
  const auto state_topic = yaml_get<std::string>(topics, "route_state", "/r2/route_state");
  const auto nav_goal_topic = yaml_get<std::string>(topics, "nav_goal", "/nav_goal");
  const auto nav_status_topic = yaml_get<std::string>(topics, "nav_status", "/nav_status");
  const auto data_mcu_topic = yaml_get<std::string>(topics, "data_mcu", "/data_mcu");
  const auto data_ai_topic = yaml_get<std::string>(topics, "data_ai", "/data_ai");
  const auto merlin_waypoints_topic =
    yaml_get<std::string>(topics, "merlin_waypoints_ready", "/r2/merlin_waypoints_ready");

  max_nav_retry_ = yaml_get<int>(config_, "max_nav_retry", 2);
  nav_timeout_s_ = yaml_get<double>(config_, "nav_timeout_s", 30.0);
  merlin_waypoint_wait_timeout_s_ =
    yaml_get<double>(config_, "merlin_waypoint_wait_timeout_s", 2.0);
  default_control_mode_ = yaml_get<int>(config_, "default_control_mode", 0);
  default_wait_ = yaml_get<double>(config_, "default_wait", 0.0);
  default_speed_ = yaml_get<double>(config_, "default_speed", 0.4);
  default_tolerance_ = yaml_get<double>(config_, "default_tolerance", 0.35);
  default_yaw_tolerance_ = yaml_get<double>(config_, "default_yaw_tolerance", 0.0523598776);
  default_pole_mode_ = yaml_get<int>(config_, "default_pole_mode", 0);
  default_pole_lift_ = parse_pole_lift(config_["default_pole_lift"], {0.0, 0.0});
  initial_pole_waypoint_ = yaml_get<std::string>(config_, "initial_pole_waypoint", "birth");
  const int initial_count = yaml_get<int>(config_, "initial_pole_publish_count", 10);
  initial_pole_publish_forever_ = initial_count <= 0;
  initial_pole_publish_count_ = std::max(initial_count, 0);
  initial_pole_publish_period_s_ =
    std::max(0.05, yaml_get<double>(config_, "initial_pole_publish_period_s", 0.2));
  pole_repeat_period_s_ = yaml_get<double>(config_, "pole_repeat_period_s", initial_pole_publish_period_s_);
  step_heights_cm_ = yaml_vector<double>(kfs_params_, "step_heights_cm", {});
  outside_height_cm_ = yaml_get<double>(kfs_params_, "outside_height", 0.0) * 20.0;

  const auto merlin_pick_cfg = config_["merlin_pick"];
  pick_action_timeout_s_ = yaml_get<double>(merlin_pick_cfg, "pick_action_timeout_s", 10.0);
  pick_action_repeat_period_s_ =
    std::max(yaml_get<double>(merlin_pick_cfg, "pick_action_repeat_period_s", 0.2), 0.05);
  chamber_frame_count_ = std::max(1, yaml_get<int>(merlin_pick_cfg, "chamber_frame_count", 10));
  chamber_repeat_period_s_ =
    std::max(yaml_get<double>(merlin_pick_cfg, "chamber_repeat_period_s", 0.05), 0.01);
  suction_release_frames_ = std::max(1, yaml_get<int>(merlin_pick_cfg, "suction_release_frames", 1));
  suction_release_repeat_period_s_ =
    std::max(yaml_get<double>(merlin_pick_cfg, "suction_release_repeat_period_s", 0.05), 0.01);
  suction_release_mode_ = yaml_get<int>(merlin_pick_cfg, "suction_release_mode", 0);
  suction_release_point_mode_ = yaml_get<int>(merlin_pick_cfg, "suction_release_point_mode", 0);

  command_sub_ = create_subscription<std_msgs::msg::String>(
    command_topic, 10, std::bind(&RouteExecutorNode::on_command, this, std::placeholders::_1));
  nav_status_sub_ = create_subscription<rc_msgs::msg::NavStatus>(
    nav_status_topic, 10,
    std::bind(&RouteExecutorNode::on_nav_status, this, std::placeholders::_1));
  data_mcu_sub_ = create_subscription<rc_msgs::msg::DataMCU>(
    data_mcu_topic, 10, std::bind(&RouteExecutorNode::on_mcu, this, std::placeholders::_1));
  merlin_wp_sub_ = create_subscription<std_msgs::msg::Float32MultiArray>(
    merlin_waypoints_topic, 10,
    std::bind(&RouteExecutorNode::on_merlin_waypoints, this, std::placeholders::_1));
  nav_goal_pub_ = create_publisher<rc_msgs::msg::NavGoal>(nav_goal_topic, 10);
  data_ai_pub_ = create_publisher<rc_msgs::msg::DataAI>(data_ai_topic, 10);
  state_pub_ = create_publisher<std_msgs::msg::String>(state_topic, 10);
  timer_ = create_wall_timer(std::chrono::milliseconds(50), std::bind(&RouteExecutorNode::tick, this));

  const auto zero = rclcpp::Time(0, 0, get_clock()->get_clock_type());
  goal_started_at_ = zero;
  accept_reached_after_ = zero;
  waiting_until_ = zero;
  waiting_status_next_publish_at_ = zero;
  pick_action_started_at_ = zero;
  pick_action_last_publish_at_ = zero;
  pre_post_pole_auto_action_started_at_ = zero;
  pre_post_pole_auto_action_last_publish_at_ = zero;
  pending_merlin_started_at_ = zero;
  last_pole_publish_at_ = zero;
  arrival_pole_last_publish_at_ = zero;
  pre_next_pole_last_publish_at_ = zero;

  RCLCPP_INFO(
    get_logger(), "route_executor_node ready: command=%s, nav_goal=%s, data_ai=%s",
    command_topic.c_str(), nav_goal_topic.c_str(), data_ai_topic.c_str());
  publish_state("IDLE");
  start_initial_pole_publish();
}

void RouteExecutorNode::on_command(const std_msgs::msg::String::SharedPtr msg)
{
  const auto cmd = parse_command(msg->data);
  const auto command = command_string(cmd, "command");
  if (command == "stop" || command == "reset" || command == "abort") {
    stop(command == "reset" ? "IDLE" : "STOPPED");
  } else if (command == "run_fixed_route") {
    start_fixed_route(cmd);
  } else if (command == "run_merlin_route") {
    start_merlin_route(cmd);
  } else {
    RCLCPP_WARN(get_logger(), "unknown route command: %s", msg->data.c_str());
  }
}

void RouteExecutorNode::on_nav_status(const rc_msgs::msg::NavStatus::SharedPtr msg)
{
  last_status_ = *msg;
}

void RouteExecutorNode::on_mcu(const rc_msgs::msg::DataMCU::SharedPtr msg)
{
  last_mcu_ = *msg;
  if (static_cast<int>(msg->feedback_cmd) == PC_FEEDBACK_POLE) {
    last_pole_mcu_ = *msg;
  }
  if (pre_post_pole_auto_action_goal_ &&
    pre_post_pole_auto_action_sent_ &&
    static_cast<int>(msg->feedback_cmd) == PC_FEEDBACK_AUTO_ACTION)
  {
    const auto goal = *pre_post_pole_auto_action_goal_;
    const int expected_action = goal.pre_post_pole_auto_action;
    const int feedback_action = msg->auto_action_action;
    if (feedback_action == 0 || feedback_action == expected_action) {
      const int result = msg->auto_action_result;
      const int rod_result = msg->auto_action_rod_result;
      if (result == AUTO_RESULT_SUCCESS || rod_result == AUTO_RESULT_SUCCESS) {
        RCLCPP_INFO(
          get_logger(), "pre-post-pole auto_action succeeded at %s; lowering pole",
          goal.name.c_str());
        clear_pre_post_pole_auto_action();
        start_post_goal_pole_action(goal);
        return;
      }
      if (result == AUTO_RESULT_FAIL || result == AUTO_RESULT_ABORTED ||
        rod_result == AUTO_RESULT_FAIL || rod_result == AUTO_RESULT_ABORTED)
      {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "pre-post-pole auto_action failed at %s; keep retrying: action=%d, result=%d, fault=%d, rod_result=%d, rod_fault=%d",
          goal.name.c_str(), expected_action, result, static_cast<int>(msg->auto_action_fault),
          rod_result, static_cast<int>(msg->auto_action_rod_fault));
        return;
      }
      if (result == AUTO_RESULT_RUNNING || rod_result == AUTO_RESULT_RUNNING) {
        RCLCPP_DEBUG(
          get_logger(), "pre-post-pole auto_action running at %s", goal.name.c_str());
      }
    }
  }
  if (pick_action_state_ != "PICKING" ||
    static_cast<int>(msg->feedback_cmd) != PC_FEEDBACK_AUTO_ACTION)
  {
    return;
  }
  const int feedback_action = msg->auto_action_action;
  if (feedback_action != 0 && feedback_action != pick_action_id_) {
    return;
  }

  const int result = msg->auto_action_result;
  const int ore_result = msg->auto_action_ore_result;
  if (result == AUTO_RESULT_SUCCESS || ore_result == AUTO_RESULT_SUCCESS) {
    RCLCPP_INFO(get_logger(), "Merlin pick succeeded at %s; sending chamber", pick_action_goal_name_.c_str());
    start_chamber_action();
  } else if (result == AUTO_RESULT_FAIL || result == AUTO_RESULT_ABORTED ||
    ore_result == AUTO_RESULT_FAIL || ore_result == AUTO_RESULT_ABORTED)
  {
    std::ostringstream reason;
    reason << "Merlin pick failed at " << pick_action_goal_name_ << ": action=" << pick_action_id_
           << ", result=" << result << ", fault=" << static_cast<int>(msg->auto_action_fault)
           << ", ore_result=" << ore_result
           << ", ore_fault=" << static_cast<int>(msg->auto_action_ore_fault);
    handle_goal_failure(reason.str());
  } else if (result == AUTO_RESULT_RUNNING || ore_result == AUTO_RESULT_RUNNING) {
    RCLCPP_DEBUG(get_logger(), "Merlin pick running at %s", pick_action_goal_name_.c_str());
  }
}

void RouteExecutorNode::on_merlin_waypoints(const std_msgs::msg::Float32MultiArray::SharedPtr msg)
{
  latest_merlin_goals_ = decode_merlin_waypoints(msg->data);
  RCLCPP_INFO(get_logger(), "received Merlin route: %zu goals", latest_merlin_goals_.size());
  if (pending_merlin_command_ && !latest_merlin_goals_.empty()) {
    const auto cmd = *pending_merlin_command_;
    pending_merlin_command_.reset();
    start_route(command_string(cmd, "command_id"), "merlin", latest_merlin_goals_);
  }
}

void RouteExecutorNode::start_fixed_route(const CommandMap & cmd)
{
  const auto route = command_string(cmd, "route");
  auto goal_names = command_string_list(cmd, "goals");
  if (goal_names.empty() && !route.empty()) {
    goal_names = string_list_from_yaml(routes_[route]);
  }
  if (goal_names.empty()) {
    fail(command_string(cmd, "command_id"), route, "fixed route has no goals");
    return;
  }

  std::vector<RouteGoal> goals;
  for (const auto & name : goal_names) {
    const auto goal = fixed_goal(name);
    if (!goal) {
      fail(command_string(cmd, "command_id"), route, "unknown waypoint: " + name);
      return;
    }
    goals.push_back(*goal);
  }
  start_route(command_string(cmd, "command_id"), route.empty() ? "fixed" : route, goals);
}

void RouteExecutorNode::start_merlin_route(const CommandMap & cmd)
{
  if (latest_merlin_goals_.empty()) {
    pending_merlin_command_ = cmd;
    pending_merlin_started_at_ = now();
    command_id_ = command_string(cmd, "command_id");
    route_name_ = "merlin";
    last_error_.clear();
    publish_state("WAITING_MERLIN_WAYPOINTS");
    RCLCPP_WARN(get_logger(), "Merlin route command received before waypoints; waiting briefly");
    return;
  }
  start_route(command_string(cmd, "command_id"), "merlin", latest_merlin_goals_);
}

void RouteExecutorNode::start_route(
  const std::string & command_id, const std::string & route_name,
  const std::vector<RouteGoal> & goals)
{
  active_ = true;
  command_id_ = command_id.empty() ?
    route_name + "_" + std::to_string(static_cast<int64_t>(now().seconds() * 1000.0)) :
    command_id;
  route_name_ = route_name;
  goals_ = goals;
  goal_index_ = 0;
  goal_retry_ = 0;
  clear_goal_wait();
  clear_pick_action_state();
  clear_arrival_pole_action();
  clear_pre_post_pole_auto_action();
  clear_post_goal_pole_action();
  clear_pre_next_pole_action();
  stop_initial_pole_publish();
  last_error_.clear();
  send_current_goal();
}

std::optional<RouteGoal> RouteExecutorNode::fixed_goal(const std::string & name) const
{
  const auto raw = waypoints_[name];
  if (!raw || !raw.IsMap()) {
    return std::nullopt;
  }
  RouteGoal goal;
  goal.name = name;
  goal.x = yaml_get<double>(raw, "x", 0.0);
  goal.y = yaml_get<double>(raw, "y", 0.0);
  goal.yaw = raw["yaw"] ? yaml_get<double>(raw, "yaw", 0.0) : yaml_get<double>(raw, "theta", 0.0);
  goal.speed = yaml_get<double>(raw, "speed", default_speed_);
  goal.tolerance = yaml_get<double>(raw, "tolerance", default_tolerance_);
  goal.yaw_tolerance = yaml_get<double>(raw, "yaw_tolerance", default_yaw_tolerance_);
  goal.wait_time = std::max(0.0, raw["wait"] ? yaml_get<double>(raw, "wait", default_wait_) :
    yaml_get<double>(raw, "wait_time", default_wait_));
  goal.control_mode = yaml_get<int>(raw, "control_mode", default_control_mode_);
  goal.pole_mode = raw["mode"] ? yaml_get<int>(raw, "mode", default_pole_mode_) :
    yaml_get<int>(raw, "pole_mode", default_pole_mode_);
  if (raw["pole_lift"]) {
    goal.pole_lift = parse_pole_lift(raw["pole_lift"], default_pole_lift_);
  } else if (raw["pole_lift_front"] && raw["pole_lift_back"]) {
    goal.pole_lift = {yaml_get<double>(raw, "pole_lift_front", default_pole_lift_[0]),
      yaml_get<double>(raw, "pole_lift_back", default_pole_lift_[1])};
  } else {
    goal.pole_lift = default_pole_lift_;
  }
  if (raw["travel_pole_lift"] ||
    (raw["travel_pole_lift_front"] && raw["travel_pole_lift_back"]))
  {
    goal.has_travel_pole_override = true;
    goal.travel_pole_mode = raw["travel_pole_mode"] ?
      yaml_get<int>(raw, "travel_pole_mode", goal.pole_mode) : goal.pole_mode;
    if (raw["travel_pole_lift"]) {
      goal.travel_pole_lift = parse_pole_lift(raw["travel_pole_lift"], goal.pole_lift);
    } else {
      goal.travel_pole_lift = {
        yaml_get<double>(raw, "travel_pole_lift_front", goal.pole_lift[0]),
        yaml_get<double>(raw, "travel_pole_lift_back", goal.pole_lift[1])};
    }
    goal.arrival_pole_feedback_tolerance =
      std::max(0.01, yaml_get<double>(raw, "arrival_pole_feedback_tolerance", 0.1));
  }
  if (raw["post_pole_lift"] || (raw["post_pole_lift_front"] && raw["post_pole_lift_back"])) {
    goal.has_post_pole_action = true;
    goal.post_pole_mode = raw["post_pole_mode"] ?
      yaml_get<int>(raw, "post_pole_mode", goal.pole_mode) : goal.pole_mode;
    if (raw["post_pole_lift"]) {
      goal.post_pole_lift = parse_pole_lift(raw["post_pole_lift"], goal.pole_lift);
    } else {
      goal.post_pole_lift = {
        yaml_get<double>(raw, "post_pole_lift_front", goal.pole_lift[0]),
        yaml_get<double>(raw, "post_pole_lift_back", goal.pole_lift[1])};
    }
    goal.post_pole_feedback_tolerance =
      std::max(0.01, yaml_get<double>(raw, "post_pole_feedback_tolerance", 0.1));
    goal.post_pole_wait_time = std::max(0.0, raw["post_pole_wait"] ?
      yaml_get<double>(raw, "post_pole_wait", 0.0) :
      yaml_get<double>(raw, "post_pole_wait_time", 0.0));
    if (raw["pre_post_pole_auto_action"]) {
      const int pre_action =
        yaml_get<int>(raw, "pre_post_pole_auto_action", PC_AUTO_ACTION_ROD_SPEARHEAD);
      goal.has_pre_post_pole_auto_action = true;
      goal.pre_post_pole_auto_action = pre_action;
      goal.pre_post_pole_auto_action_timeout_s =
        std::max(0.0, yaml_get<double>(raw, "pre_post_pole_auto_action_timeout_s", 10.0));
      goal.pre_post_pole_auto_action_repeat_period_s =
        std::max(0.05, yaml_get<double>(raw, "pre_post_pole_auto_action_repeat_period_s", 0.5));
    }
  }
  if (raw["pre_next_pole_lift"] ||
    (raw["pre_next_pole_lift_front"] && raw["pre_next_pole_lift_back"]))
  {
    goal.has_pre_next_pole_action = true;
    goal.pre_next_pole_mode = raw["pre_next_pole_mode"] ?
      yaml_get<int>(raw, "pre_next_pole_mode", goal.pole_mode) : goal.pole_mode;
    if (raw["pre_next_pole_lift"]) {
      goal.pre_next_pole_lift = parse_pole_lift(raw["pre_next_pole_lift"], goal.pole_lift);
    } else {
      goal.pre_next_pole_lift = {
        yaml_get<double>(raw, "pre_next_pole_lift_front", goal.pole_lift[0]),
        yaml_get<double>(raw, "pre_next_pole_lift_back", goal.pole_lift[1])};
    }
    goal.pre_next_pole_feedback_tolerance =
      std::max(0.01, yaml_get<double>(raw, "pre_next_pole_feedback_tolerance", 0.1));
  }
  goal.kind = "fixed";
  return goal;
}

std::vector<RouteGoal> RouteExecutorNode::decode_merlin_waypoints(const std::vector<float> & data)
{
  size_t stride = 0;
  if (looks_like_full_waypoint_sequence(data)) {
    stride = WAYPOINT_SEQUENCE_STRIDE;
  } else if (looks_like_tolerance_waypoint_sequence(data)) {
    stride = TOLERANCE_WAYPOINT_SEQUENCE_STRIDE;
    RCLCPP_WARN(get_logger(), "received 12-field Merlin waypoint sequence; using defaults");
  } else if (looks_like_waypoint_sequence(data, POLE_WAYPOINT_SEQUENCE_STRIDE)) {
    stride = POLE_WAYPOINT_SEQUENCE_STRIDE;
    RCLCPP_WARN(get_logger(), "received 10-field Merlin waypoint sequence; using defaults");
  } else if (looks_like_waypoint_sequence(data, LEGACY_WAYPOINT_SEQUENCE_STRIDE)) {
    stride = LEGACY_WAYPOINT_SEQUENCE_STRIDE;
    RCLCPP_WARN(get_logger(), "received 7-field Merlin waypoint sequence; using defaults");
  } else {
    RCLCPP_ERROR(get_logger(), "invalid Merlin waypoint sequence length: %zu", data.size());
    return {};
  }

  const std::unordered_map<int, std::string> kind_names = {
    {0, "move"}, {1, "pick"}, {2, "exit"}, {3, "turn"}};
  std::vector<RouteGoal> goals;
  for (size_t offset = 0; offset < data.size(); offset += stride) {
    const int kind_i = static_cast<int>(std::lround(data[offset]));
    const int src_i = static_cast<int>(std::lround(data[offset + 1]));
    const int dst_i = static_cast<int>(std::lround(data[offset + 2]));
    double wait_time = default_wait_;
    double speed = default_speed_;
    double tolerance = default_tolerance_;
    double yaw_tolerance = default_yaw_tolerance_;
    int pole_mode = default_pole_mode_;
    std::vector<double> pole_lift = default_pole_lift_;

    if (stride == WAYPOINT_SEQUENCE_STRIDE) {
      wait_time = data[offset + 7];
      speed = data[offset + 8];
      tolerance = data[offset + 9];
      pole_mode = static_cast<int>(std::lround(data[offset + 10]));
      pole_lift = {data[offset + 11], data[offset + 12]};
      yaw_tolerance = data[offset + 13];
    } else if (stride == TOLERANCE_WAYPOINT_SEQUENCE_STRIDE) {
      tolerance = data[offset + 7];
      pole_mode = static_cast<int>(std::lround(data[offset + 8]));
      pole_lift = {data[offset + 9], data[offset + 10]};
      yaw_tolerance = data[offset + 11];
    } else if (stride == POLE_WAYPOINT_SEQUENCE_STRIDE) {
      pole_mode = static_cast<int>(std::lround(data[offset + 7]));
      pole_lift = {data[offset + 8], data[offset + 9]};
    }

    RouteGoal goal;
    const auto kind_iter = kind_names.find(kind_i);
    goal.kind = kind_iter == kind_names.end() ? "action" : kind_iter->second;
    goal.name = "merlin_" + std::to_string(goals.size() + 1) + "_" + goal.kind + "_" +
      std::to_string(src_i) + "_" + std::to_string(dst_i);
    goal.src = src_i;
    goal.dst = dst_i;
    goal.x = data[offset + 3];
    goal.y = data[offset + 4];
    goal.yaw = data[offset + 5];
    goal.step_height_cm = data[offset + 6];
    goal.wait_time = std::max(0.0, wait_time);
    goal.speed = speed;
    goal.tolerance = tolerance;
    goal.yaw_tolerance = yaw_tolerance;
    goal.control_mode = default_control_mode_;
    goal.pole_mode = pole_mode;
    goal.pole_lift = pole_lift;
    goals.push_back(goal);
  }
  return goals;
}

void RouteExecutorNode::send_current_goal()
{
  if (!active_ || goal_index_ >= goals_.size()) {
    return;
  }
  const auto & goal = goals_[goal_index_];
  const auto pole_goal = travel_pole_goal(goal);
  set_active_pole_goal(pole_goal);
  publish_pole_command(pole_goal);
  last_pole_publish_at_ = now();

  rc_msgs::msg::NavGoal msg;
  msg.control_mode = static_cast<uint8_t>(goal.control_mode);
  msg.x = static_cast<float>(goal.x);
  msg.y = static_cast<float>(goal.y);
  msg.angle = static_cast<float>(goal.yaw);
  msg.max_speed = static_cast<float>(goal.speed);
  msg.tolerance = static_cast<float>(goal.tolerance);
  msg.yaw_tolerance = static_cast<float>(goal.yaw_tolerance);
  for (int i = 0; i < 3; ++i) {
    nav_goal_pub_->publish(msg);
  }

  const auto current = now();
  goal_started_at_ = current;
  accept_reached_after_ = current + rclcpp::Duration::from_seconds(0.5);
  seen_running_ = false;
  clear_goal_wait();
  last_status_.reset();
  publish_state("RUNNING");
  RCLCPP_INFO(
    get_logger(),
    "route %s: goal %zu/%zu %s x=%.3f, y=%.3f, yaw=%.3f, speed=%.3f, tol=%.3f, yaw_tol=%.3f, wait=%.1fs, pole_mode=%d, travel_pole=%s",
    route_name_.c_str(), goal_index_ + 1, goals_.size(), goal.name.c_str(), msg.x, msg.y,
    msg.angle, msg.max_speed, msg.tolerance, msg.yaw_tolerance, goal.wait_time,
    pole_goal.pole_mode, goal.has_travel_pole_override ? "override" : "target");
}

RouteGoal RouteExecutorNode::travel_pole_goal(const RouteGoal & goal) const
{
  if (!goal.has_travel_pole_override) {
    return goal;
  }
  auto travel_goal = goal;
  travel_goal.pole_mode = goal.travel_pole_mode;
  travel_goal.pole_lift = goal.travel_pole_lift;
  return travel_goal;
}

void RouteExecutorNode::set_active_pole_goal(const RouteGoal & goal)
{
  active_pole_goal_ = goal;
  last_pole_publish_at_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
}

void RouteExecutorNode::clear_active_pole_goal()
{
  active_pole_goal_.reset();
  last_pole_publish_at_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
}

void RouteExecutorNode::tick_active_pole_command(const rclcpp::Time & current)
{
  if (!active_pole_goal_ || pole_repeat_period_s_ <= 0.0) {
    return;
  }
  if (last_pole_publish_at_.nanoseconds() != 0 &&
    (current - last_pole_publish_at_).seconds() < pole_repeat_period_s_)
  {
    return;
  }
  publish_pole_command(*active_pole_goal_, 1);
  last_pole_publish_at_ = current;
}

void RouteExecutorNode::publish_pole_command(const RouteGoal & goal, int repeat_count)
{
  publish_pole_command_direct(goal.pole_mode, pole_lift_from_goal(goal, default_pole_lift_), repeat_count);
}

void RouteExecutorNode::publish_pole_command_direct(
  int pole_mode, const std::vector<double> & pole_lift, int repeat_count)
{
  const auto lift = parse_pole_lift(YAML::Node(), pole_lift);
  rc_msgs::msg::DataAI msg;
  msg.pole_command_valid = true;
  msg.pole_mode = clamp_uint8(pole_mode);
  msg.pole_lift_front = static_cast<float>(lift[0]);
  msg.pole_lift_back = static_cast<float>(lift[1]);
  for (int i = 0; i < std::max(1, repeat_count); ++i) {
    data_ai_pub_->publish(msg);
  }
}

void RouteExecutorNode::start_arrival_pole_action(const RouteGoal & goal)
{
  clear_active_pole_goal();
  arrival_pole_goal_ = goal;
  arrival_pole_last_publish_at_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
  publish_pole_command_direct(goal.pole_mode, goal.pole_lift);
  arrival_pole_last_publish_at_ = now();
  publish_state("WAITING_ARRIVAL_POLE");
  RCLCPP_INFO(
    get_logger(),
    "route %s: reached %s, raising pole to target front=%.3f back=%.3f",
    route_name_.c_str(), goal.name.c_str(), goal.pole_lift[0], goal.pole_lift[1]);
}

void RouteExecutorNode::tick_arrival_pole_action(const rclcpp::Time & current)
{
  if (!arrival_pole_goal_) {
    return;
  }
  const auto goal = *arrival_pole_goal_;
  if (arrival_pole_last_publish_at_.nanoseconds() == 0 ||
    (current - arrival_pole_last_publish_at_).seconds() >= pole_repeat_period_s_)
  {
    publish_pole_command_direct(goal.pole_mode, goal.pole_lift, 1);
    arrival_pole_last_publish_at_ = current;
  }

  if (!arrival_pole_feedback_matches_target()) {
    return;
  }

  RCLCPP_INFO(
    get_logger(),
    "route %s: arrival pole reached for %s, front=%.3f back=%.3f",
    route_name_.c_str(), goal.name.c_str(), goal.pole_lift[0], goal.pole_lift[1]);
  clear_arrival_pole_action();
  advance_goal_after_arrival_pole();
}

void RouteExecutorNode::clear_arrival_pole_action()
{
  arrival_pole_goal_.reset();
  arrival_pole_last_publish_at_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
}

bool RouteExecutorNode::arrival_pole_feedback_matches_target() const
{
  if (!arrival_pole_goal_ || !last_pole_mcu_) {
    return false;
  }
  if (static_cast<int>(last_pole_mcu_->feedback_cmd) != PC_FEEDBACK_POLE) {
    return false;
  }
  const auto & goal = *arrival_pole_goal_;
  const double tol = std::max(0.01, goal.arrival_pole_feedback_tolerance);
  return std::fabs(last_pole_mcu_->pole_lift_front - goal.pole_lift[0]) <= tol &&
         std::fabs(last_pole_mcu_->pole_lift_back - goal.pole_lift[1]) <= tol;
}

void RouteExecutorNode::start_pre_post_pole_auto_action(const RouteGoal & goal)
{
  clear_active_pole_goal();
  pre_post_pole_auto_action_goal_ = goal;
  pre_post_pole_auto_action_started_at_ = now();
  pre_post_pole_auto_action_last_publish_at_ =
    rclcpp::Time(0, 0, get_clock()->get_clock_type());
  pre_post_pole_auto_action_sent_ = false;
  publish_pole_command_direct(goal.pole_mode, goal.pole_lift);
  pre_post_pole_auto_action_last_publish_at_ = now();
  publish_state("WAITING_PRE_POST_POLE_FEEDBACK");
  RCLCPP_INFO(
    get_logger(),
    "route %s: reached %s, waiting pole feedback before auto_action=%d, target front=%.3f back=%.3f",
    route_name_.c_str(), goal.name.c_str(), goal.pre_post_pole_auto_action,
    goal.pole_lift[0], goal.pole_lift[1]);
}

void RouteExecutorNode::tick_pre_post_pole_auto_action(const rclcpp::Time & current)
{
  if (!pre_post_pole_auto_action_goal_) {
    return;
  }
  const auto goal = *pre_post_pole_auto_action_goal_;

  if (!pre_post_pole_auto_action_sent_) {
    if (pre_post_pole_auto_action_last_publish_at_.nanoseconds() == 0 ||
      (current - pre_post_pole_auto_action_last_publish_at_).seconds() >= pole_repeat_period_s_)
    {
      publish_pole_command_direct(goal.pole_mode, goal.pole_lift, 1);
      pre_post_pole_auto_action_last_publish_at_ = current;
    }
    if (!pre_post_pole_feedback_matches_target(goal)) {
      return;
    }

    RCLCPP_INFO(
      get_logger(),
      "route %s: pole feedback reached for %s, sending auto_action=%d",
      route_name_.c_str(), goal.name.c_str(), goal.pre_post_pole_auto_action);
    publish_auto_action(goal.pre_post_pole_auto_action);
    pre_post_pole_auto_action_sent_ = true;
    pre_post_pole_auto_action_last_publish_at_ = current;
    publish_state("WAITING_PRE_POST_POLE_AUTO_ACTION");
    return;
  }

  if (pre_post_pole_auto_action_last_publish_at_.nanoseconds() == 0 ||
    (current - pre_post_pole_auto_action_last_publish_at_).seconds() >=
      goal.pre_post_pole_auto_action_repeat_period_s)
  {
    publish_auto_action(goal.pre_post_pole_auto_action);
    pre_post_pole_auto_action_last_publish_at_ = current;
  }
}

void RouteExecutorNode::clear_pre_post_pole_auto_action()
{
  pre_post_pole_auto_action_goal_.reset();
  pre_post_pole_auto_action_started_at_ =
    rclcpp::Time(0, 0, get_clock()->get_clock_type());
  pre_post_pole_auto_action_last_publish_at_ =
    rclcpp::Time(0, 0, get_clock()->get_clock_type());
  pre_post_pole_auto_action_sent_ = false;
}

bool RouteExecutorNode::pre_post_pole_feedback_matches_target(const RouteGoal & goal) const
{
  if (!last_pole_mcu_) {
    return false;
  }
  if (static_cast<int>(last_pole_mcu_->feedback_cmd) != PC_FEEDBACK_POLE) {
    return false;
  }
  const double tol = std::max(0.01, goal.arrival_pole_feedback_tolerance);
  return std::fabs(last_pole_mcu_->pole_lift_front - goal.pole_lift[0]) <= tol &&
         std::fabs(last_pole_mcu_->pole_lift_back - goal.pole_lift[1]) <= tol;
}

void RouteExecutorNode::start_post_goal_pole_action(const RouteGoal & goal)
{
  clear_active_pole_goal();
  post_goal_pole_goal_ = goal;
  post_goal_pole_last_publish_at_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
  publish_pole_command_direct(goal.post_pole_mode, goal.post_pole_lift);
  post_goal_pole_last_publish_at_ = now();
  publish_state("WAITING_POLE_FEEDBACK");
  RCLCPP_INFO(
    get_logger(),
    "route %s: reached %s, waiting pole feedback front=%.3f back=%.3f",
    route_name_.c_str(), goal.name.c_str(),
    goal.post_pole_lift[0], goal.post_pole_lift[1]);
}

bool RouteExecutorNode::pole_feedback_matches_target() const
{
  if (!post_goal_pole_goal_ || !last_pole_mcu_) {
    return false;
  }
  if (static_cast<int>(last_pole_mcu_->feedback_cmd) != PC_FEEDBACK_POLE) {
    return false;
  }
  const auto & goal = *post_goal_pole_goal_;
  const double tol = std::max(0.01, goal.post_pole_feedback_tolerance);
  return std::fabs(last_pole_mcu_->pole_lift_front - goal.post_pole_lift[0]) <= tol &&
         std::fabs(last_pole_mcu_->pole_lift_back - goal.post_pole_lift[1]) <= tol;
}

void RouteExecutorNode::tick_post_goal_pole_action(const rclcpp::Time & current)
{
  if (!post_goal_pole_goal_) {
    return;
  }
  auto goal = *post_goal_pole_goal_;
  if (post_goal_pole_last_publish_at_.nanoseconds() == 0 ||
    (current - post_goal_pole_last_publish_at_).seconds() >= pole_repeat_period_s_)
  {
    publish_pole_command_direct(goal.post_pole_mode, goal.post_pole_lift, 1);
    post_goal_pole_last_publish_at_ = current;
  }

  if (!pole_feedback_matches_target()) {
    return;
  }

  RCLCPP_INFO(
    get_logger(),
    "route %s: pole feedback reached for %s, front=%.3f back=%.3f",
    route_name_.c_str(), goal.name.c_str(), goal.post_pole_lift[0], goal.post_pole_lift[1]);
  clear_post_goal_pole_action();
  if (goal.post_pole_wait_time > 0.0) {
    waiting_until_ = current + rclcpp::Duration::from_seconds(goal.post_pole_wait_time);
    waiting_goal_name_ = goal.name + "_post_pole_wait";
    waiting_status_next_publish_at_ = current + rclcpp::Duration::from_seconds(0.5);
    publish_state("WAITING");
    return;
  }
  finish_goal_actions();
}

void RouteExecutorNode::clear_post_goal_pole_action()
{
  post_goal_pole_goal_.reset();
  post_goal_pole_last_publish_at_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
}

void RouteExecutorNode::start_pre_next_pole_action(const RouteGoal & goal)
{
  clear_active_pole_goal();
  pre_next_pole_goal_ = goal;
  pre_next_pole_last_publish_at_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
  publish_pole_command_direct(goal.pre_next_pole_mode, goal.pre_next_pole_lift);
  pre_next_pole_last_publish_at_ = now();
  publish_state("WAITING_PRE_NEXT_POLE_FEEDBACK");
  RCLCPP_INFO(
    get_logger(),
    "route %s: preparing next navigation after %s, waiting pole feedback front=%.3f back=%.3f",
    route_name_.c_str(), goal.name.c_str(),
    goal.pre_next_pole_lift[0], goal.pre_next_pole_lift[1]);
}

bool RouteExecutorNode::pre_next_pole_feedback_matches_target() const
{
  if (!pre_next_pole_goal_ || !last_pole_mcu_) {
    return false;
  }
  if (static_cast<int>(last_pole_mcu_->feedback_cmd) != PC_FEEDBACK_POLE) {
    return false;
  }
  const auto & goal = *pre_next_pole_goal_;
  const double tol = std::max(0.01, goal.pre_next_pole_feedback_tolerance);
  return std::fabs(last_pole_mcu_->pole_lift_front - goal.pre_next_pole_lift[0]) <= tol &&
         std::fabs(last_pole_mcu_->pole_lift_back - goal.pre_next_pole_lift[1]) <= tol;
}

void RouteExecutorNode::tick_pre_next_pole_action(const rclcpp::Time & current)
{
  if (!pre_next_pole_goal_) {
    return;
  }
  auto goal = *pre_next_pole_goal_;
  if (pre_next_pole_last_publish_at_.nanoseconds() == 0 ||
    (current - pre_next_pole_last_publish_at_).seconds() >= pole_repeat_period_s_)
  {
    publish_pole_command_direct(goal.pre_next_pole_mode, goal.pre_next_pole_lift, 1);
    pre_next_pole_last_publish_at_ = current;
  }

  if (!pre_next_pole_feedback_matches_target()) {
    return;
  }

  RCLCPP_INFO(
    get_logger(),
    "route %s: pole ready for next navigation after %s, front=%.3f back=%.3f",
    route_name_.c_str(), goal.name.c_str(),
    goal.pre_next_pole_lift[0], goal.pre_next_pole_lift[1]);
  clear_pre_next_pole_action();
  complete_current_goal();
}

void RouteExecutorNode::clear_pre_next_pole_action()
{
  pre_next_pole_goal_.reset();
  pre_next_pole_last_publish_at_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
}

void RouteExecutorNode::start_initial_pole_publish()
{
  if (!initial_pole_publish_forever_ && initial_pole_publish_count_ <= 0) {
    return;
  }
  const auto goal = fixed_goal(initial_pole_waypoint_);
  if (!goal) {
    RCLCPP_WARN(get_logger(), "initial pole waypoint '%s' not found", initial_pole_waypoint_.c_str());
    return;
  }
  initial_pole_goal_ = *goal;
  initial_pole_remaining_ = initial_pole_publish_count_;
  initial_pole_timer_ = create_wall_timer(
    std::chrono::duration<double>(initial_pole_publish_period_s_),
    std::bind(&RouteExecutorNode::publish_initial_pole_command, this));
}

void RouteExecutorNode::stop_initial_pole_publish()
{
  if (initial_pole_timer_) {
    initial_pole_timer_->cancel();
    initial_pole_timer_.reset();
  }
  initial_pole_goal_.reset();
  initial_pole_remaining_ = 0;
}

void RouteExecutorNode::publish_initial_pole_command()
{
  if (!initial_pole_goal_) {
    stop_initial_pole_publish();
    return;
  }
  if (!initial_pole_publish_forever_ && initial_pole_remaining_ <= 0) {
    stop_initial_pole_publish();
    return;
  }
  publish_pole_command(*initial_pole_goal_);
  if (!initial_pole_publish_forever_) {
    --initial_pole_remaining_;
    if (initial_pole_remaining_ <= 0) {
      stop_initial_pole_publish();
    }
  }
}

std::optional<double> RouteExecutorNode::height_for_pos(int pos) const
{
  if (pos == -1 || pos == 12) {
    return outside_height_cm_;
  }
  if (pos >= 0 && static_cast<size_t>(pos) < step_heights_cm_.size()) {
    return step_heights_cm_[static_cast<size_t>(pos)];
  }
  return std::nullopt;
}

std::optional<int> RouteExecutorNode::pick_action_for_goal(const RouteGoal & goal) const
{
  const auto src_height = height_for_pos(goal.src);
  const auto dst_height = height_for_pos(goal.dst);
  if (!src_height || !dst_height) {
    return std::nullopt;
  }
  if (*dst_height < *src_height && *dst_height <= 25.0) {
    return PC_AUTO_ACTION_PICK_NEG_200;
  }
  if (*dst_height <= 25.0) {
    return PC_AUTO_ACTION_PICK_POS_200;
  }
  return PC_AUTO_ACTION_PICK_POS_400;
}

void RouteExecutorNode::start_pick_action(const RouteGoal & goal)
{
  const auto action = pick_action_for_goal(goal);
  if (!action) {
    handle_goal_failure("cannot choose Merlin pick action for " + goal.name);
    return;
  }
  pick_action_state_ = "PICKING";
  pick_action_id_ = *action;
  pick_action_goal_name_ = goal.name;
  pick_action_started_at_ = now();
  pick_action_last_publish_at_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
  chamber_frames_sent_ = 0;
  suction_release_frames_sent_ = 0;
  publish_auto_action(pick_action_id_);
  pick_action_last_publish_at_ = now();
  publish_state("PICKING");
  RCLCPP_INFO(get_logger(), "Merlin pick start at %s: auto_action=%d", goal.name.c_str(), pick_action_id_);
}

void RouteExecutorNode::start_chamber_action()
{
  pick_action_state_ = "CHAMBERING";
  pick_action_last_publish_at_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
  chamber_frames_sent_ = 0;
  publish_chamber_frame();
  publish_state("CHAMBERING");
}

void RouteExecutorNode::start_suction_release()
{
  pick_action_state_ = "RELEASING_SUCTION";
  pick_action_last_publish_at_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
  suction_release_frames_sent_ = 0;
  publish_suction_release_frame();
  publish_state("RELEASING_SUCTION");
}

void RouteExecutorNode::publish_auto_action(int action)
{
  rc_msgs::msg::DataAI msg;
  msg.auto_action_command_valid = true;
  msg.auto_action = clamp_uint8(action);
  data_ai_pub_->publish(msg);
}

void RouteExecutorNode::publish_chamber_frame()
{
  publish_auto_action(PC_AUTO_ACTION_CHAMBER);
  ++chamber_frames_sent_;
  pick_action_last_publish_at_ = now();
}

void RouteExecutorNode::publish_suction_release_frame()
{
  rc_msgs::msg::DataAI msg;
  msg.arm_simple_command_valid = true;
  msg.arm_simple_mode = clamp_uint8(suction_release_mode_);
  msg.arm_simple_point_mode = clamp_uint8(suction_release_point_mode_);
  msg.arm_simple_suction = 0;
  data_ai_pub_->publish(msg);
  ++suction_release_frames_sent_;
  pick_action_last_publish_at_ = now();
}

void RouteExecutorNode::tick_pick_action(const rclcpp::Time & current)
{
  if (pick_action_state_ == "PICKING") {
    if (pick_action_timeout_s_ > 0.0 &&
      (current - pick_action_started_at_).seconds() > pick_action_timeout_s_)
    {
      handle_goal_failure("Merlin pick timeout at " + pick_action_goal_name_);
      return;
    }
    if ((current - pick_action_last_publish_at_).seconds() >= pick_action_repeat_period_s_) {
      publish_auto_action(pick_action_id_);
      pick_action_last_publish_at_ = current;
    }
  } else if (pick_action_state_ == "CHAMBERING") {
    if (chamber_frames_sent_ >= chamber_frame_count_) {
      start_suction_release();
    } else if ((current - pick_action_last_publish_at_).seconds() >= chamber_repeat_period_s_) {
      publish_chamber_frame();
    }
  } else if (pick_action_state_ == "RELEASING_SUCTION") {
    if (suction_release_frames_sent_ >= suction_release_frames_) {
      RCLCPP_INFO(get_logger(), "Merlin pick post-action finished at %s", pick_action_goal_name_.c_str());
      clear_pick_action_state();
      finish_goal_actions();
    } else if ((current - pick_action_last_publish_at_).seconds() >= suction_release_repeat_period_s_) {
      publish_suction_release_frame();
    }
  }
}

void RouteExecutorNode::clear_pick_action_state()
{
  pick_action_state_.clear();
  pick_action_id_ = 0;
  pick_action_goal_name_.clear();
  pick_action_started_at_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
  pick_action_last_publish_at_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
  chamber_frames_sent_ = 0;
  suction_release_frames_sent_ = 0;
}

void RouteExecutorNode::tick()
{
  const auto current = now();
  if (pending_merlin_command_) {
    if (merlin_waypoint_wait_timeout_s_ > 0.0 &&
      (current - pending_merlin_started_at_).seconds() > merlin_waypoint_wait_timeout_s_)
    {
      const auto cmd = *pending_merlin_command_;
      pending_merlin_command_.reset();
      fail(command_string(cmd, "command_id"), "merlin", "no Merlin waypoints ready");
    }
    return;
  }
  if (!active_) {
    return;
  }
  tick_active_pole_command(current);
  if (pre_post_pole_auto_action_goal_) {
    tick_pre_post_pole_auto_action(current);
    return;
  }
  if (arrival_pole_goal_) {
    tick_arrival_pole_action(current);
    return;
  }
  if (post_goal_pole_goal_) {
    tick_post_goal_pole_action(current);
    return;
  }
  if (pre_next_pole_goal_) {
    tick_pre_next_pole_action(current);
    return;
  }
  if (!pick_action_state_.empty()) {
    tick_pick_action(current);
    return;
  }
  if (waiting_until_.nanoseconds() != 0) {
    if (current < waiting_until_) {
      if (current >= waiting_status_next_publish_at_) {
        waiting_status_next_publish_at_ = current + rclcpp::Duration::from_seconds(0.5);
        publish_state("WAITING");
      }
      return;
    }
    finish_goal_wait();
    return;
  }
  if (nav_timeout_s_ > 0.0 && (current - goal_started_at_).seconds() > nav_timeout_s_) {
    handle_goal_failure("navigation timeout");
    return;
  }
  if (!last_status_ || goal_index_ >= goals_.size()) {
    return;
  }
  const int status = last_status_->status;
  if (status == NAV_STATUS_RUNNING) {
    seen_running_ = true;
    return;
  }
  if (status == NAV_STATUS_FAILED) {
    handle_goal_failure(last_status_->message.empty() ? "nav_status failed" : last_status_->message);
    return;
  }
  if (status == NAV_STATUS_REACHED) {
    const auto & goal = goals_[goal_index_];
    if (!seen_running_ && current < accept_reached_after_) {
      return;
    }
    const double map_dx = static_cast<double>(last_status_->current_x) - goal.x;
    const double map_dy = static_cast<double>(last_status_->current_y) - goal.y;
    const double map_distance = std::hypot(map_dx, map_dy);
    if (map_distance > goal.tolerance) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "ignore reached status for %s: current pose distance %.3f > tolerance %.3f",
        goal.name.c_str(), map_distance, goal.tolerance);
      return;
    }
    if (last_status_->distance > goal.tolerance) {
      return;
    }
    advance_goal();
  }
}

void RouteExecutorNode::advance_goal()
{
  const auto & goal = goals_[goal_index_];
  RCLCPP_INFO(get_logger(), "route %s: reached %s", route_name_.c_str(), goal.name.c_str());
  if (goal.has_travel_pole_override) {
    start_arrival_pole_action(goal);
    return;
  }
  advance_goal_after_arrival_pole();
}

void RouteExecutorNode::advance_goal_after_arrival_pole()
{
  const auto & goal = goals_[goal_index_];
  if (goal.kind == "pick") {
    start_pick_action(goal);
    return;
  }
  if (goal.has_post_pole_action) {
    if (goal.has_pre_post_pole_auto_action) {
      start_pre_post_pole_auto_action(goal);
      return;
    }
    start_post_goal_pole_action(goal);
    return;
  }
  if (goal.wait_time > 0.0) {
    const auto current = now();
    waiting_until_ = current + rclcpp::Duration::from_seconds(goal.wait_time);
    waiting_goal_name_ = goal.name;
    waiting_status_next_publish_at_ = current + rclcpp::Duration::from_seconds(0.5);
    publish_state("WAITING");
    return;
  }
  finish_goal_actions();
}

void RouteExecutorNode::finish_goal_wait()
{
  const auto goal_name = waiting_goal_name_;
  clear_goal_wait();
  RCLCPP_INFO(get_logger(), "route %s: wait finished at %s", route_name_.c_str(), goal_name.c_str());
  finish_goal_actions();
}

void RouteExecutorNode::finish_goal_actions()
{
  if (goal_index_ >= goals_.size()) {
    return;
  }
  const auto & goal = goals_[goal_index_];
  if (goal.has_pre_next_pole_action) {
    start_pre_next_pole_action(goal);
    return;
  }
  complete_current_goal();
}

void RouteExecutorNode::complete_current_goal()
{
  ++goal_index_;
  goal_retry_ = 0;
  if (goal_index_ >= goals_.size()) {
    active_ = false;
    clear_active_pole_goal();
    clear_arrival_pole_action();
    clear_pre_post_pole_auto_action();
    clear_post_goal_pole_action();
    clear_pre_next_pole_action();
    publish_state("DONE");
    return;
  }
  send_current_goal();
}

void RouteExecutorNode::handle_goal_failure(const std::string & reason)
{
  clear_pick_action_state();
  clear_pre_post_pole_auto_action();
  clear_post_goal_pole_action();
  clear_pre_next_pole_action();
  if (goal_retry_ < max_nav_retry_) {
    ++goal_retry_;
    const auto goal_name = goal_index_ < goals_.size() ? goals_[goal_index_].name : "unknown";
    RCLCPP_WARN(
      get_logger(), "route %s: retry %d/%d for %s: %s",
      route_name_.c_str(), goal_retry_, max_nav_retry_, goal_name.c_str(), reason.c_str());
    send_current_goal();
    return;
  }
  active_ = false;
  clear_goal_wait();
  clear_pick_action_state();
  clear_arrival_pole_action();
  clear_active_pole_goal();
  clear_pre_post_pole_auto_action();
  clear_post_goal_pole_action();
  clear_pre_next_pole_action();
  last_error_ = reason;
  publish_state("FAILED");
}

void RouteExecutorNode::stop(const std::string & status)
{
  active_ = false;
  pending_merlin_command_.reset();
  clear_goal_wait();
  clear_pick_action_state();
  clear_arrival_pole_action();
  clear_active_pole_goal();
  clear_pre_post_pole_auto_action();
  clear_post_goal_pole_action();
  clear_pre_next_pole_action();
  goals_.clear();
  goal_index_ = 0;
  goal_retry_ = 0;
  last_error_.clear();
  publish_state(status);
}

void RouteExecutorNode::fail(
  const std::string & command_id, const std::string & route_name, const std::string & reason)
{
  active_ = false;
  clear_goal_wait();
  clear_pick_action_state();
  clear_arrival_pole_action();
  clear_active_pole_goal();
  clear_pre_post_pole_auto_action();
  clear_post_goal_pole_action();
  clear_pre_next_pole_action();
  command_id_ = command_id;
  route_name_ = route_name;
  last_error_ = reason;
  RCLCPP_ERROR(get_logger(), "%s", reason.c_str());
  publish_state("FAILED");
}

void RouteExecutorNode::clear_goal_wait()
{
  waiting_until_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
  waiting_goal_name_.clear();
  waiting_status_next_publish_at_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
}

void RouteExecutorNode::publish_state(const std::string & status)
{
  std::optional<std::string> active_goal;
  if (active_ && goal_index_ < goals_.size()) {
    active_goal = goals_[goal_index_].name;
  }
  double wait_remaining = 0.0;
  if (waiting_until_.nanoseconds() != 0) {
    wait_remaining = std::max(0.0, (waiting_until_ - now()).seconds());
  }
  std_msgs::msg::String msg;
  msg.data = "{" +
    json_field("status", status) + "," +
    json_field("command_id", command_id_) + "," +
    json_field("route", route_name_) + "," +
    active_goal_json(active_goal) + "," +
    json_field("goal_index", static_cast<int>(goal_index_)) + "," +
    json_field("goal_count", static_cast<int>(goals_.size())) + "," +
    json_field("retry", goal_retry_) + "," +
    json_field("wait_remaining", wait_remaining) + "," +
    json_field("pick_action_state", pick_action_state_) + "," +
    json_field("pick_action", pick_action_id_) + "," +
    json_field("arrival_pole_active", arrival_pole_goal_.has_value()) + "," +
    json_field("pre_post_pole_auto_action_active", pre_post_pole_auto_action_goal_.has_value()) + "," +
    json_field("post_pole_active", post_goal_pole_goal_.has_value()) + "," +
    json_field("pre_next_pole_active", pre_next_pole_goal_.has_value()) + "," +
    json_field("chamber_frames_sent", chamber_frames_sent_) + "," +
    json_field("error", last_error_) + "}";
  state_pub_->publish(msg);
}

}  // namespace rc_decision

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<rc_decision::RouteExecutorNode>());
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return 0;
}
