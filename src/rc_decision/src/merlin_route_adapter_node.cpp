#include "rc_decision/merlin_route_adapter_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <sstream>

namespace rc_decision
{
namespace
{

constexpr int PLAN_OK = 0;
constexpr size_t WAYPOINT_SEQUENCE_STRIDE = 14;
constexpr size_t TOLERANCE_WAYPOINT_SEQUENCE_STRIDE = 12;
constexpr size_t POLE_WAYPOINT_SEQUENCE_STRIDE = 10;
constexpr size_t LEGACY_WAYPOINT_SEQUENCE_STRIDE = 7;
constexpr size_t STEP_SEQUENCE_STRIDE = 10;

template<typename T>
std::vector<T> floats_to_vector(const std::vector<float> & values)
{
  std::vector<T> out;
  out.reserve(values.size());
  for (const auto value : values) {
    out.push_back(static_cast<T>(value));
  }
  return out;
}

std::string optional_int_json(const std::string & key, const std::optional<int> & value)
{
  if (value.has_value()) {
    return json_field(key, *value);
  }
  return json_field(key, "null", false);
}

}  // namespace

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

MerlinRouteAdapterNode::MerlinRouteAdapterNode()
: Node("merlin_route_adapter_node")
{
  declare_parameter<std::string>("mission_config_path", default_config_path());
  const auto config_path = get_parameter("mission_config_path").as_string();
  config_ = mission_node_from_root(load_yaml_file(config_path));
  const auto topics = config_["topics"];
  plan_cfg_ = config_["merlin_plan"];

  default_wait_ = yaml_get<double>(config_, "default_wait", 0.0);
  default_speed_ = yaml_get<double>(config_, "default_speed", 0.4);
  default_tolerance_ = yaml_get<double>(config_, "default_tolerance", 0.35);
  default_pole_mode_ = yaml_get<int>(config_, "default_pole_mode", 0);
  default_pole_lift_ = parse_pole_lift(config_["default_pole_lift"], {0.0, 0.0});
  default_yaw_tolerance_ = yaml_get<double>(config_, "default_yaw_tolerance", 0.0523598776);
  plan_timeout_s_ = yaml_get<double>(config_, "merlin_plan_timeout_s", 3.0);
  kfs_request_repeat_period_s_ = std::max(
    0.05, yaml_get<double>(config_, "kfs_request_repeat_period_s", 0.2));

  const auto command_topic = yaml_get<std::string>(topics, "merlin_command", "/r2/merlin_command");
  const auto state_topic = yaml_get<std::string>(topics, "merlin_state", "/r2/merlin_state");
  const auto kfs_info_topic = yaml_get<std::string>(topics, "kfs_info", "/operator/kfs_info");
  const auto plan_status_topic = yaml_get<std::string>(topics, "plan_status", "/r2/plan_status");
  const auto waypoint_sequence_topic =
    yaml_get<std::string>(topics, "waypoint_sequence", "/r2/waypoint_sequence");
  const auto step_sequence_topic = yaml_get<std::string>(topics, "step_sequence", "/r2/step_sequence");
  const auto output_topic =
    yaml_get<std::string>(topics, "merlin_waypoints_ready", "/r2/merlin_waypoints_ready");

  command_sub_ = create_subscription<std_msgs::msg::String>(
    command_topic, 10,
    std::bind(&MerlinRouteAdapterNode::on_command, this, std::placeholders::_1));
  plan_status_sub_ = create_subscription<std_msgs::msg::Int32>(
    plan_status_topic, 10,
    std::bind(&MerlinRouteAdapterNode::on_plan_status, this, std::placeholders::_1));
  waypoints_sub_ = create_subscription<std_msgs::msg::Float32MultiArray>(
    waypoint_sequence_topic, 10,
    std::bind(&MerlinRouteAdapterNode::on_waypoints, this, std::placeholders::_1));
  steps_sub_ = create_subscription<std_msgs::msg::Float32MultiArray>(
    step_sequence_topic, 10,
    std::bind(&MerlinRouteAdapterNode::on_steps, this, std::placeholders::_1));
  kfs_info_pub_ = create_publisher<std_msgs::msg::Int32MultiArray>(kfs_info_topic, 10);
  ready_pub_ = create_publisher<std_msgs::msg::Float32MultiArray>(output_topic, 10);
  state_pub_ = create_publisher<std_msgs::msg::String>(state_topic, 10);
  timer_ = create_wall_timer(
    std::chrono::milliseconds(100), std::bind(&MerlinRouteAdapterNode::tick, this));

  request_started_at_ = now();
  last_kfs_request_publish_at_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
  RCLCPP_INFO(
    get_logger(), "merlin_route_adapter_node ready: command=%s, kfs_info=%s",
    command_topic.c_str(), kfs_info_topic.c_str());
  publish_state();
}

void MerlinRouteAdapterNode::on_command(const std_msgs::msg::String::SharedPtr msg)
{
  const auto cmd = parse_command(msg->data);
  const auto command = command_string(cmd, "command");
  if (command == "request_plan") {
    request_plan(cmd);
  } else if (command == "reset" || command == "stop" || command == "abort") {
    reset();
  } else {
    RCLCPP_WARN(get_logger(), "unknown Merlin command: %s", msg->data.c_str());
  }
}

void MerlinRouteAdapterNode::request_plan(const CommandMap & cmd)
{
  command_id_ = command_string(cmd, "command_id");
  if (command_id_.empty()) {
    command_id_ = "merlin_" + std::to_string(static_cast<int64_t>(now().seconds() * 1000.0));
  }
  state_ = "PLANNING";
  request_started_at_ = now();
  last_plan_status_.reset();
  latest_waypoints_.reset();
  latest_steps_.clear();
  latest_kfs_request_ = build_kfs_request(cmd);
  entry_cell_.reset();
  exit_cell_.reset();
  last_error_.clear();
  last_kfs_request_publish_at_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
  publish_kfs_request();
  publish_state();

  std::ostringstream out;
  out << "[";
  for (size_t i = 0; i < latest_kfs_request_.size(); ++i) {
    if (i > 0) {
      out << ", ";
    }
    out << latest_kfs_request_[i];
  }
  out << "]";
  RCLCPP_INFO(get_logger(), "requested Merlin plan: %s", out.str().c_str());
}

std::vector<int32_t> MerlinRouteAdapterNode::build_kfs_request(const CommandMap & cmd) const
{
  return {
    static_cast<int32_t>(command_int(cmd, "r2_mask", yaml_get<int>(plan_cfg_, "r2_mask", 0))),
    static_cast<int32_t>(command_int(cmd, "fake_mask", yaml_get<int>(plan_cfg_, "fake_mask", 0))),
    static_cast<int32_t>(command_int(cmd, "r1_mask", yaml_get<int>(plan_cfg_, "r1_mask", 0))),
    static_cast<int32_t>(
      command_int(cmd, "target_count", yaml_get<int>(plan_cfg_, "target_count", 0))),
    static_cast<int32_t>(command_int(cmd, "prefer", yaml_get<int>(plan_cfg_, "prefer", 1))),
    static_cast<int32_t>(command_int(cmd, "start_dir", yaml_get<int>(plan_cfg_, "start_dir", 2))),
  };
}

void MerlinRouteAdapterNode::publish_kfs_request()
{
  if (latest_kfs_request_.empty()) {
    return;
  }

  if (kfs_info_pub_->get_subscription_count() == 0) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 1000,
      "waiting for kfs_planner subscriber on /operator/kfs_info");
  }

  std_msgs::msg::Int32MultiArray msg;
  msg.data = latest_kfs_request_;
  kfs_info_pub_->publish(msg);
  last_kfs_request_publish_at_ = now();
}

void MerlinRouteAdapterNode::on_plan_status(const std_msgs::msg::Int32::SharedPtr msg)
{
  if (state_ != "PLANNING") {
    return;
  }
  last_plan_status_ = msg->data;
  if (*last_plan_status_ != PLAN_OK) {
    fail("KFS planner failed: status=" + std::to_string(*last_plan_status_));
    return;
  }
  try_finalize_plan();
}

void MerlinRouteAdapterNode::on_waypoints(const std_msgs::msg::Float32MultiArray::SharedPtr msg)
{
  if (state_ != "PLANNING") {
    return;
  }
  latest_waypoints_ = floats_to_vector<float>(msg->data);
  try_finalize_plan();
}

void MerlinRouteAdapterNode::on_steps(const std_msgs::msg::Float32MultiArray::SharedPtr msg)
{
  if (state_ == "PLANNING" || state_ == "PLAN_OK") {
    latest_steps_ = floats_to_vector<float>(msg->data);
    if (state_ == "PLAN_OK") {
      publish_state();
    }
  }
}

void MerlinRouteAdapterNode::tick()
{
  if (state_ != "PLANNING") {
    return;
  }
  const auto current = now();
  if (plan_timeout_s_ > 0.0 && (now() - request_started_at_).seconds() > plan_timeout_s_) {
    fail("Merlin plan timeout");
    return;
  }
  if ((current - last_kfs_request_publish_at_).seconds() >= kfs_request_repeat_period_s_) {
    publish_kfs_request();
  }
}

void MerlinRouteAdapterNode::try_finalize_plan()
{
  if (!last_plan_status_.has_value() || *last_plan_status_ != PLAN_OK || !latest_waypoints_) {
    return;
  }

  const auto normalized = normalize_waypoints(*latest_waypoints_);
  if (!normalized) {
    fail("invalid waypoint sequence length: " + std::to_string(latest_waypoints_->size()));
    return;
  }
  latest_waypoints_ = *normalized;
  const auto entry_exit = extract_entry_exit(*latest_waypoints_);
  entry_cell_ = entry_exit.first;
  exit_cell_ = entry_exit.second;

  std_msgs::msg::Float32MultiArray msg;
  msg.data = *latest_waypoints_;
  ready_pub_->publish(msg);

  state_ = "PLAN_OK";
  latest_kfs_request_.clear();
  last_error_.clear();
  publish_state();
  RCLCPP_INFO(
    get_logger(), "Merlin plan ready: waypoints=%zu, steps=%zu, entry=%s, exit=%s",
    latest_waypoints_->size() / WAYPOINT_SEQUENCE_STRIDE,
    latest_steps_.size() / STEP_SEQUENCE_STRIDE,
    entry_cell_ ? std::to_string(*entry_cell_).c_str() : "null",
    exit_cell_ ? std::to_string(*exit_cell_).c_str() : "null");
}

std::optional<std::vector<float>> MerlinRouteAdapterNode::normalize_waypoints(
  const std::vector<float> & data) const
{
  if (data.empty()) {
    return data;
  }
  if (looks_like_full_waypoint_sequence(data)) {
    return data;
  }

  std::vector<float> normalized;
  if (looks_like_tolerance_waypoint_sequence(data)) {
    for (size_t offset = 0; offset < data.size(); offset += TOLERANCE_WAYPOINT_SEQUENCE_STRIDE) {
      normalized.insert(normalized.end(), data.begin() + offset, data.begin() + offset + 7);
      normalized.push_back(static_cast<float>(default_wait_));
      normalized.push_back(static_cast<float>(default_speed_));
      normalized.push_back(data[offset + 7]);
      normalized.push_back(data[offset + 8]);
      normalized.push_back(data[offset + 9]);
      normalized.push_back(data[offset + 10]);
      normalized.push_back(data[offset + 11]);
    }
    RCLCPP_WARN(get_logger(), "received 12-field waypoint_sequence; prepended default wait/speed");
    return normalized;
  }

  if (looks_like_waypoint_sequence(data, POLE_WAYPOINT_SEQUENCE_STRIDE)) {
    for (size_t offset = 0; offset < data.size(); offset += POLE_WAYPOINT_SEQUENCE_STRIDE) {
      normalized.insert(normalized.end(), data.begin() + offset, data.begin() + offset + 7);
      normalized.push_back(static_cast<float>(default_wait_));
      normalized.push_back(static_cast<float>(default_speed_));
      normalized.push_back(static_cast<float>(default_tolerance_));
      normalized.push_back(data[offset + 7]);
      normalized.push_back(data[offset + 8]);
      normalized.push_back(data[offset + 9]);
      normalized.push_back(static_cast<float>(default_yaw_tolerance_));
    }
    RCLCPP_WARN(get_logger(), "received 10-field waypoint_sequence; appended default fields");
    return normalized;
  }

  if (looks_like_waypoint_sequence(data, LEGACY_WAYPOINT_SEQUENCE_STRIDE)) {
    for (size_t offset = 0; offset < data.size(); offset += LEGACY_WAYPOINT_SEQUENCE_STRIDE) {
      normalized.insert(normalized.end(), data.begin() + offset, data.begin() + offset + 7);
      normalized.push_back(static_cast<float>(default_wait_));
      normalized.push_back(static_cast<float>(default_speed_));
      normalized.push_back(static_cast<float>(default_tolerance_));
      normalized.push_back(static_cast<float>(default_pole_mode_));
      normalized.push_back(static_cast<float>(default_pole_lift_[0]));
      normalized.push_back(static_cast<float>(default_pole_lift_[1]));
      normalized.push_back(static_cast<float>(default_yaw_tolerance_));
    }
    RCLCPP_WARN(get_logger(), "received 7-field waypoint_sequence; appended default fields");
    return normalized;
  }
  return std::nullopt;
}

std::pair<std::optional<int>, std::optional<int>> MerlinRouteAdapterNode::extract_entry_exit(
  const std::vector<float> & data) const
{
  std::optional<int> entry;
  std::optional<int> exit_cell;
  for (size_t offset = 0; offset + WAYPOINT_SEQUENCE_STRIDE <= data.size();
    offset += WAYPOINT_SEQUENCE_STRIDE)
  {
    const int src = static_cast<int>(std::lround(data[offset + 1]));
    const int dst = static_cast<int>(std::lround(data[offset + 2]));
    if (!entry && src == -1 && dst >= 0 && dst <= 2) {
      entry = dst;
    }
    if (dst == 12 && src >= 9 && src <= 11) {
      exit_cell = src;
    }
  }
  return {entry, exit_cell};
}

void MerlinRouteAdapterNode::fail(const std::string & reason)
{
  state_ = "FAILED";
  latest_kfs_request_.clear();
  last_error_ = reason;
  publish_state();
  RCLCPP_ERROR(get_logger(), "%s", reason.c_str());
}

void MerlinRouteAdapterNode::reset()
{
  state_ = "IDLE";
  command_id_.clear();
  request_started_at_ = now();
  last_plan_status_.reset();
  latest_waypoints_.reset();
  latest_steps_.clear();
  latest_kfs_request_.clear();
  entry_cell_.reset();
  exit_cell_.reset();
  last_error_.clear();
  last_kfs_request_publish_at_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
  publish_state();
}

void MerlinRouteAdapterNode::publish_state()
{
  const int waypoint_count = latest_waypoints_ ?
    static_cast<int>(latest_waypoints_->size() / WAYPOINT_SEQUENCE_STRIDE) : 0;
  const int step_count = static_cast<int>(latest_steps_.size() / STEP_SEQUENCE_STRIDE);
  std_msgs::msg::String msg;
  msg.data = "{" +
    json_field("status", state_) + "," +
    json_field("command_id", command_id_) + "," +
    optional_int_json("entry_cell", entry_cell_) + "," +
    optional_int_json("exit_cell", exit_cell_) + "," +
    json_field("waypoint_count", waypoint_count) + "," +
    json_field("step_count", step_count) + "," +
    (last_plan_status_ ? json_field("plan_status", *last_plan_status_) :
      json_field("plan_status", "null", false)) + "," +
    json_field("error", last_error_) + "}";
  state_pub_->publish(msg);
}

}  // namespace rc_decision

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<rc_decision::MerlinRouteAdapterNode>());
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return 0;
}
