#include "rc_decision/mission_manager_node.hpp"

#include <chrono>
#include <sstream>

namespace rc_decision
{
namespace
{

std::vector<std::string> route_goals_from_yaml(
  const YAML::Node & routes, const std::string & route_name,
  const std::vector<std::string> & fallback)
{
  const auto raw = routes ? routes[route_name] : YAML::Node();
  if (!raw) {
    return fallback;
  }
  try {
    if (raw.IsScalar()) {
      return {raw.as<std::string>()};
    }
    if (raw.IsSequence()) {
      std::vector<std::string> goals;
      for (const auto & item : raw) {
        goals.push_back(item.as<std::string>());
      }
      if (!goals.empty()) {
        return goals;
      }
    }
  } catch (const YAML::Exception &) {
  }
  return fallback;
}

}  // namespace

MissionManagerNode::MissionManagerNode()
: Node("mission_manager_node")
{
  declare_parameter<std::string>("mission_config_path", default_config_path());
  const auto config_path = get_parameter("mission_config_path").as_string();
  config_ = mission_node_from_root(load_yaml_file(config_path));
  routes_ = config_["routes"];
  weapon_cfg_ = config_["weapon"];
  const auto topics = config_["topics"];

  const auto mission_cmd_topic = yaml_get<std::string>(topics, "mission_cmd", "/r2/mission_cmd");
  const auto mission_state_topic = yaml_get<std::string>(topics, "mission_state", "/r2/mission_state");
  const auto route_command_topic = yaml_get<std::string>(topics, "route_command", "/r2/route_command");
  const auto route_state_topic = yaml_get<std::string>(topics, "route_state", "/r2/route_state");
  const auto weapon_command_topic = yaml_get<std::string>(topics, "weapon_command", "/r2/weapon_command");
  const auto weapon_state_topic = yaml_get<std::string>(topics, "weapon_state", "/r2/weapon_state");
  const auto merlin_command_topic = yaml_get<std::string>(topics, "merlin_command", "/r2/merlin_command");
  const auto merlin_state_topic = yaml_get<std::string>(topics, "merlin_state", "/r2/merlin_state");

  mission_cmd_sub_ = create_subscription<std_msgs::msg::String>(
    mission_cmd_topic, 10, std::bind(&MissionManagerNode::on_mission_cmd, this, std::placeholders::_1));
  route_state_sub_ = create_subscription<std_msgs::msg::String>(
    route_state_topic, 10, std::bind(&MissionManagerNode::on_route_state, this, std::placeholders::_1));
  weapon_state_sub_ = create_subscription<std_msgs::msg::String>(
    weapon_state_topic, 10, std::bind(&MissionManagerNode::on_weapon_state, this, std::placeholders::_1));
  merlin_state_sub_ = create_subscription<std_msgs::msg::String>(
    merlin_state_topic, 10, std::bind(&MissionManagerNode::on_merlin_state, this, std::placeholders::_1));
  mission_state_pub_ = create_publisher<std_msgs::msg::String>(mission_state_topic, 10);
  route_command_pub_ = create_publisher<std_msgs::msg::String>(route_command_topic, 10);
  weapon_command_pub_ = create_publisher<std_msgs::msg::String>(weapon_command_topic, 10);
  merlin_command_pub_ = create_publisher<std_msgs::msg::String>(merlin_command_topic, 10);
  timer_ = create_wall_timer(std::chrono::milliseconds(500), std::bind(&MissionManagerNode::publish_state, this));

  RCLCPP_INFO(get_logger(), "mission_manager_node ready: command=%s", mission_cmd_topic.c_str());
  publish_state();
  if (yaml_get<bool>(config_, "auto_start", false)) {
    start_mission(CommandMap{});
  }
}

void MissionManagerNode::on_mission_cmd(const std_msgs::msg::String::SharedPtr msg)
{
  const auto cmd = parse_command(msg->data);
  const auto command = command_string(cmd, "command");
  if (command == "start") {
    start_mission(cmd);
  } else if (command == "reset") {
    reset();
  } else if (command == "skip_current") {
    skip_current();
  } else if (command == "pause" || command == "resume") {
    RCLCPP_WARN(get_logger(), "%s is reserved but not implemented", command.c_str());
  } else {
    RCLCPP_WARN(get_logger(), "unknown mission command: %s", msg->data.c_str());
  }
}

void MissionManagerNode::on_route_state(const std_msgs::msg::String::SharedPtr msg)
{
  const auto state = parse_command(msg->data);
  if (command_string(state, "command_id") != expected_route_id_) {
    return;
  }
  const auto status = command_string(state, "status");
  if (status == "FAILED") {
    fail("route failed: " + command_string(state, "error"));
    return;
  }
  if (status != "DONE") {
    return;
  }

  if (state_ == "NAV_TO_WEAPON") {
    start_fixed_route("NAV_TO_WEAPON_PICK", weapon_pick_goals_);
  } else if (state_ == "NAV_TO_WEAPON_PICK") {
    request_merlin_plan();
  } else if (state_ == "EXEC_MERLIN_ROUTE") {
    start_fixed_route("NAV_ZONE3_A", {"zone3_a"});
  } else if (state_ == "NAV_ZONE3_A") {
    start_fixed_route("NAV_ZONE3_B", {"zone3_b"});
  } else if (state_ == "NAV_ZONE3_B") {
    start_fixed_route("NAV_ORE_DROP", {"ore_drop"});
  } else if (state_ == "NAV_ORE_DROP") {
    transition("FINISHED", "done");
  }
}

void MissionManagerNode::on_weapon_state(const std_msgs::msg::String::SharedPtr msg)
{
  const auto state = parse_command(msg->data);
  if (command_string(state, "command_id") != expected_weapon_id_) {
    return;
  }
  const auto status = command_string(state, "status");
  if (status == "FAILED") {
    fail("weapon failed: " + command_string(state, "error"));
  } else if (status == "WAIT_DOCKING") {
    if (state_ == "WEAPON_PICK") {
      start_configured_route("NAV_TO_DOCKING_WAIT", "docking_wait", {"docking"});
    }
  } else if (status == "DONE") {
    if (state_ == "WAIT_DOCKING") {
      request_merlin_plan();
    } else if (state_ == "NAV_TO_DOCKING_WAIT") {
      pending_weapon_done_ = true;
      publish_state();
    }
  }
}

void MissionManagerNode::on_merlin_state(const std_msgs::msg::String::SharedPtr msg)
{
  const auto state = parse_command(msg->data);
  if (command_string(state, "command_id") != expected_merlin_id_) {
    return;
  }
  const auto status = command_string(state, "status");
  if (status == "FAILED") {
    fail("Merlin plan failed: " + command_string(state, "error"));
  } else if (status == "PLAN_OK") {
    start_merlin_route();
  }
}

void MissionManagerNode::start_mission(const CommandMap & cmd)
{
  if (state_ != "IDLE" && state_ != "FAILED" && state_ != "FINISHED") {
    RCLCPP_WARN(get_logger(), "mission already running: %s", state_.c_str());
    return;
  }
  last_error_.clear();
  pending_weapon_done_ = false;
  weapon_pick_goals_ = pick_goals_from_command(cmd);
  start_configured_route("NAV_TO_WEAPON", "to_weapon", {"weapon_pick"});
}

void MissionManagerNode::start_fixed_route(
  const std::string & next_state, const std::vector<std::string> & goals)
{
  transition(next_state, "route");
  const auto command_id = new_command_id(next_state);
  expected_route_id_ = command_id;

  std::string payload = "{" +
    json_field("command", "run_fixed_route") + "," +
    json_field("command_id", command_id) + "," +
    json_string_array("goals", goals) + "}";
  publish_json(route_command_pub_, payload);
}

void MissionManagerNode::start_configured_route(
  const std::string & next_state, const std::string & route_name,
  const std::vector<std::string> & fallback_goals)
{
  start_fixed_route(next_state, route_goals_from_yaml(routes_, route_name, fallback_goals));
}

std::vector<std::string> MissionManagerNode::pick_goals_from_command(const CommandMap & cmd) const
{
  auto route_goals = route_goals_from_yaml(routes_, "weapon_pick_action", {});
  const auto pick_waypoint = command_string(cmd, "pick_waypoint");
  if (!pick_waypoint.empty()) {
    std::vector<std::string> goals{pick_waypoint};
    if (!route_goals.empty()) {
      goals.insert(goals.end(), route_goals.begin() + 1, route_goals.end());
    }
    return goals;
  }
  if (cmd.find("pick_index") != cmd.end()) {
    const auto index = std::max(1, std::min(6, command_int(cmd, "pick_index", 3)));
    std::vector<std::string> goals{"weapon_pick_" + std::to_string(index)};
    if (!route_goals.empty()) {
      goals.insert(goals.end(), route_goals.begin() + 1, route_goals.end());
    }
    return goals;
  }
  if (!route_goals.empty()) {
    return route_goals;
  }
  const auto default_pick = yaml_get<std::string>(weapon_cfg_, "default_pick_waypoint", "weapon_pick_3");
  return {default_pick.empty() ? "weapon_pick_3" : default_pick};
}

void MissionManagerNode::start_weapon_pick()
{
  transition("WEAPON_PICK", "weapon");
  const auto command_id = new_command_id("WEAPON_PICK");
  expected_weapon_id_ = command_id;
  publish_json(
    weapon_command_pub_,
    "{" + json_field("command", "start_pick_weapon_head") + "," +
      json_field("command_id", command_id) + "}");
}

void MissionManagerNode::request_merlin_plan()
{
  transition("REQUEST_MERLIN_PLAN", "merlin");
  const auto command_id = new_command_id("REQUEST_MERLIN_PLAN");
  expected_merlin_id_ = command_id;
  publish_json(
    merlin_command_pub_,
    "{" + json_field("command", "request_plan") + "," +
      json_field("command_id", command_id) + "}");
}

void MissionManagerNode::start_merlin_route()
{
  transition("EXEC_MERLIN_ROUTE", "route");
  const auto command_id = new_command_id("EXEC_MERLIN_ROUTE");
  expected_route_id_ = command_id;
  publish_json(
    route_command_pub_,
    "{" + json_field("command", "run_merlin_route") + "," +
      json_field("command_id", command_id) + "}");
}

void MissionManagerNode::skip_current()
{
  if (state_ == "NAV_TO_WEAPON_PICK") {
    start_fixed_route("NAV_ZONE3_A", {"zone3_a"});
  } else if (state_ == "REQUEST_MERLIN_PLAN") {
    start_fixed_route("NAV_ZONE3_A", {"zone3_a"});
  } else {
    RCLCPP_WARN(get_logger(), "skip_current is not defined for state %s", state_.c_str());
  }
}

void MissionManagerNode::transition(const std::string & state, const std::string & phase)
{
  if (state_ != state) {
    RCLCPP_INFO(get_logger(), "mission state: %s -> %s", state_.c_str(), state.c_str());
  }
  state_ = state;
  active_phase_ = phase;
  last_error_.clear();
  publish_state();
}

void MissionManagerNode::fail(const std::string & reason)
{
  state_ = "FAILED";
  active_phase_ = "failed";
  last_error_ = reason;
  publish_state();
  RCLCPP_ERROR(get_logger(), "%s", reason.c_str());
}

void MissionManagerNode::reset()
{
  state_ = "IDLE";
  active_phase_.clear();
  expected_route_id_.clear();
  expected_weapon_id_.clear();
  expected_merlin_id_.clear();
  weapon_pick_goals_.clear();
  pending_weapon_done_ = false;
  last_error_.clear();
  publish_json(route_command_pub_, "{" + json_field("command", "reset") + "}");
  publish_json(weapon_command_pub_, "{" + json_field("command", "reset") + "}");
  publish_json(merlin_command_pub_, "{" + json_field("command", "reset") + "}");
  publish_state();
}

std::string MissionManagerNode::new_command_id(const std::string & prefix)
{
  return prefix + "_" + std::to_string(static_cast<int64_t>(now().seconds() * 1000.0));
}

void MissionManagerNode::publish_json(
  const rclcpp::Publisher<std_msgs::msg::String>::SharedPtr & pub, const std::string & payload)
{
  std_msgs::msg::String msg;
  msg.data = payload;
  pub->publish(msg);
}

void MissionManagerNode::publish_state()
{
  std_msgs::msg::String msg;
  msg.data = "{" +
    json_field("state", state_) + "," +
    json_field("active_phase", active_phase_) + "," +
    json_field("expected_route_id", expected_route_id_) + "," +
    json_field("expected_weapon_id", expected_weapon_id_) + "," +
    json_field("expected_merlin_id", expected_merlin_id_) + "," +
    json_string_array("weapon_pick_goals", weapon_pick_goals_) + "," +
    json_field("pending_weapon_done", pending_weapon_done_) + "," +
    json_field("error", last_error_) + "}";
  mission_state_pub_->publish(msg);
}

}  // namespace rc_decision

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<rc_decision::MissionManagerNode>());
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return 0;
}
