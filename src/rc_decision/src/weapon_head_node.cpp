#include "rc_decision/weapon_head_node.hpp"

#include <algorithm>
#include <chrono>
#include <sstream>

namespace rc_decision
{
namespace
{

constexpr int PC_FEEDBACK_AUTO_ACTION = 0x96;
constexpr int AUTO_RESULT_RUNNING = 1;
constexpr int AUTO_RESULT_SUCCESS = 2;
constexpr int AUTO_RESULT_FAIL = 3;
constexpr int AUTO_RESULT_ABORTED = 4;

}  // namespace

WeaponHeadNode::WeaponHeadNode()
: Node("weapon_head_node")
{
  declare_parameter<std::string>("mission_config_path", default_config_path());
  const auto config_path = get_parameter("mission_config_path").as_string();
  const auto config = mission_node_from_root(load_yaml_file(config_path));
  const auto topics = config["topics"];
  const auto weapon_cfg = config["weapon"];

  const auto command_topic = yaml_get<std::string>(topics, "weapon_command", "/r2/weapon_command");
  const auto state_topic = yaml_get<std::string>(topics, "weapon_state", "/r2/weapon_state");
  const auto data_ai_topic = yaml_get<std::string>(topics, "data_ai", "/data_ai");
  const auto data_mcu_topic = yaml_get<std::string>(topics, "data_mcu", "/data_mcu");
  const auto docking_done_topic = yaml_get<std::string>(topics, "docking_done", "/r2/docking_done");

  pick_auto_action_id_ = yaml_get<int>(weapon_cfg, "pick_auto_action_id", 7);
  pick_timeout_s_ = yaml_get<double>(weapon_cfg, "pick_timeout_s", 10.0);
  docking_timeout_s_ = yaml_get<double>(weapon_cfg, "docking_timeout_s", 0.0);
  repeat_period_s_ = std::max(yaml_get<double>(weapon_cfg, "auto_action_repeat_period_s", 0.5), 0.05);
  accept_manual_pick_done_ = yaml_get<bool>(weapon_cfg, "accept_manual_pick_done", true);

  command_sub_ = create_subscription<std_msgs::msg::String>(
    command_topic, 10, std::bind(&WeaponHeadNode::on_command, this, std::placeholders::_1));
  mcu_sub_ = create_subscription<rc_msgs::msg::DataMCU>(
    data_mcu_topic, 10, std::bind(&WeaponHeadNode::on_mcu, this, std::placeholders::_1));
  docking_sub_ = create_subscription<std_msgs::msg::Bool>(
    docking_done_topic, 10, std::bind(&WeaponHeadNode::on_docking_done, this, std::placeholders::_1));
  data_ai_pub_ = create_publisher<rc_msgs::msg::DataAI>(data_ai_topic, 10);
  state_pub_ = create_publisher<std_msgs::msg::String>(state_topic, 10);
  timer_ = create_wall_timer(std::chrono::milliseconds(50), std::bind(&WeaponHeadNode::tick, this));

  started_at_ = now();
  last_publish_at_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());

  RCLCPP_INFO(
    get_logger(), "weapon_head_node ready: command=%s, data_ai=%s",
    command_topic.c_str(), data_ai_topic.c_str());
  publish_state();
}

void WeaponHeadNode::on_command(const std_msgs::msg::String::SharedPtr msg)
{
  const auto cmd = parse_command(msg->data);
  const auto command = command_string(cmd, "command");
  if (command == "start_pick_weapon_head") {
    start_pick(command_string(cmd, "command_id"));
  } else if (command == "pick_done" && accept_manual_pick_done_) {
    enter_wait_docking();
  } else if (command == "docking_done") {
    finish_done();
  } else if (command == "reset" || command == "stop" || command == "abort") {
    reset();
  } else {
    RCLCPP_WARN(get_logger(), "unknown weapon command: %s", msg->data.c_str());
  }
}

void WeaponHeadNode::on_mcu(const rc_msgs::msg::DataMCU::SharedPtr msg)
{
  if (state_ != "PICKING" || static_cast<int>(msg->feedback_cmd) != PC_FEEDBACK_AUTO_ACTION) {
    return;
  }
  if (static_cast<int>(msg->auto_action_action) != 0 &&
    static_cast<int>(msg->auto_action_action) != pick_auto_action_id_)
  {
    return;
  }

  const int result = msg->auto_action_result;
  const int rod_result = msg->auto_action_rod_result;
  if (result == AUTO_RESULT_SUCCESS || rod_result == AUTO_RESULT_SUCCESS) {
    RCLCPP_INFO(get_logger(), "weapon pick action succeeded");
    enter_wait_docking();
  } else if (result == AUTO_RESULT_FAIL || result == AUTO_RESULT_ABORTED ||
    rod_result == AUTO_RESULT_FAIL || rod_result == AUTO_RESULT_ABORTED)
  {
    std::ostringstream reason;
    reason << "weapon pick failed: result=" << result
           << ", fault=" << static_cast<int>(msg->auto_action_fault)
           << ", rod_result=" << rod_result
           << ", rod_fault=" << static_cast<int>(msg->auto_action_rod_fault);
    fail(reason.str());
  } else if (result == AUTO_RESULT_RUNNING || rod_result == AUTO_RESULT_RUNNING) {
    RCLCPP_DEBUG(get_logger(), "weapon pick action running");
  }
}

void WeaponHeadNode::on_docking_done(const std_msgs::msg::Bool::SharedPtr msg)
{
  if (msg->data && state_ == "WAIT_DOCKING") {
    finish_done();
  }
}

void WeaponHeadNode::tick()
{
  const auto current = now();
  if (state_ == "PICKING") {
    if (pick_timeout_s_ > 0.0 && (current - started_at_).seconds() > pick_timeout_s_) {
      fail("weapon pick timeout");
      return;
    }
    if (last_publish_at_.nanoseconds() == 0 ||
      (current - last_publish_at_).seconds() >= repeat_period_s_)
    {
      publish_pick_action();
    }
  } else if (state_ == "WAIT_DOCKING") {
    if (docking_timeout_s_ > 0.0 && (current - started_at_).seconds() > docking_timeout_s_) {
      fail("docking timeout");
    }
  }
}

void WeaponHeadNode::start_pick(const std::string & command_id)
{
  command_id_ = command_id.empty() ?
    "weapon_" + std::to_string(static_cast<int64_t>(now().seconds() * 1000.0)) :
    command_id;
  state_ = "PICKING";
  started_at_ = now();
  last_publish_at_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
  last_error_.clear();
  publish_state();
  publish_pick_action();
  RCLCPP_INFO(get_logger(), "start weapon-head action: auto_action=%d", pick_auto_action_id_);
}

void WeaponHeadNode::publish_pick_action()
{
  rc_msgs::msg::DataAI msg;
  msg.auto_action_command_valid = true;
  msg.auto_action = clamp_uint8(pick_auto_action_id_);
  data_ai_pub_->publish(msg);
  last_publish_at_ = now();
}

void WeaponHeadNode::enter_wait_docking()
{
  state_ = "WAIT_DOCKING";
  started_at_ = now();
  last_error_.clear();
  publish_state();
  RCLCPP_INFO(get_logger(), "weapon pick done, waiting for docking completion");
}

void WeaponHeadNode::finish_done()
{
  state_ = "DONE";
  last_error_.clear();
  publish_state();
  RCLCPP_INFO(get_logger(), "docking done");
}

void WeaponHeadNode::fail(const std::string & reason)
{
  state_ = "FAILED";
  last_error_ = reason;
  publish_state();
  RCLCPP_ERROR(get_logger(), "%s", reason.c_str());
}

void WeaponHeadNode::reset()
{
  state_ = "IDLE";
  command_id_.clear();
  started_at_ = now();
  last_publish_at_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
  last_error_.clear();
  publish_state();
}

void WeaponHeadNode::publish_state()
{
  std_msgs::msg::String msg;
  msg.data = "{" +
    json_field("status", state_) + "," +
    json_field("command_id", command_id_) + "," +
    json_field("auto_action", pick_auto_action_id_) + "," +
    json_field("error", last_error_) + "}";
  state_pub_->publish(msg);
}

}  // namespace rc_decision

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<rc_decision::WeaponHeadNode>());
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return 0;
}
