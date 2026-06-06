#include "rc_decision/step_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

#include "rc_decision/common.hpp"

namespace rc_decision
{
namespace
{

constexpr size_t WAYPOINT_SEQUENCE_STRIDE = 14;
constexpr size_t TOLERANCE_WAYPOINT_SEQUENCE_STRIDE = 12;
constexpr size_t POLE_WAYPOINT_SEQUENCE_STRIDE = 10;
constexpr size_t LEGACY_WAYPOINT_SEQUENCE_STRIDE = 7;
constexpr size_t STEP_SEQUENCE_STRIDE = 10;

constexpr int PC_FEEDBACK_STEP = 0x92;
constexpr int PC_STEP_TEMPLATE_NONE = 0;
constexpr int PC_STEP_RESULT_RUNNING = 1;
constexpr int PC_STEP_RESULT_SUCCESS = 2;
constexpr int PC_STEP_RESULT_FAIL = 3;
constexpr int PC_STEP_RESULT_ABORTED = 4;
constexpr int PC_STEP_STATE_PREALIGN = 1;
constexpr int PC_STEP_STATE_RUNNING = 2;
constexpr int NAV_STATUS_REACHED = 2;
constexpr int NAV_STATUS_FAILED = 3;

}  // namespace

StepNode::StepNode()
: Node("step_node")
{
  declare_parameter<std::string>("waypoint_sequence_topic", "/r2/waypoint_sequence");
  declare_parameter<std::string>("step_sequence_topic", "/r2/step_sequence");
  declare_parameter<std::string>("nav_status_topic", "/nav_status");
  declare_parameter<std::string>("data_mcu_topic", "/data_mcu");
  declare_parameter<std::string>("step_cmd_topic", "/step_cmd");
  declare_parameter<double>("publish_rate_hz", 20.0);
  declare_parameter<double>("step_repeat_period_s", 0.1);
  declare_parameter<double>("trigger_position_tolerance", 0.20);
  declare_parameter<double>("trigger_yaw_tolerance_rad", 0.0872665);
  declare_parameter<bool>("require_trigger_yaw", true);
  declare_parameter<bool>("clear_template_on_finish", true);
  declare_parameter<bool>("abort_on_step_failure", true);

  const auto waypoint_sequence_topic = get_parameter("waypoint_sequence_topic").as_string();
  const auto step_sequence_topic = get_parameter("step_sequence_topic").as_string();
  const auto nav_status_topic = get_parameter("nav_status_topic").as_string();
  const auto data_mcu_topic = get_parameter("data_mcu_topic").as_string();
  const auto step_cmd_topic = get_parameter("step_cmd_topic").as_string();
  const double publish_rate_hz = std::max(get_parameter("publish_rate_hz").as_double(), 1.0);

  step_repeat_period_s_ = std::max(get_parameter("step_repeat_period_s").as_double(), 0.02);
  trigger_position_tolerance_ =
    std::max(get_parameter("trigger_position_tolerance").as_double(), 0.01);
  trigger_yaw_tolerance_rad_ =
    std::max(get_parameter("trigger_yaw_tolerance_rad").as_double(), 0.001);
  require_trigger_yaw_ = get_parameter("require_trigger_yaw").as_bool();
  clear_template_on_finish_ = get_parameter("clear_template_on_finish").as_bool();
  abort_on_step_failure_ = get_parameter("abort_on_step_failure").as_bool();

  step_pub_ = create_publisher<rc_msgs::msg::StepCmd>(step_cmd_topic, 10);
  step_seq_sub_ = create_subscription<std_msgs::msg::Float32MultiArray>(
    step_sequence_topic, 10, std::bind(&StepNode::on_step_sequence, this, std::placeholders::_1));
  waypoint_seq_sub_ = create_subscription<std_msgs::msg::Float32MultiArray>(
    waypoint_sequence_topic, 10,
    std::bind(&StepNode::on_waypoint_sequence, this, std::placeholders::_1));
  nav_status_sub_ = create_subscription<rc_msgs::msg::NavStatus>(
    nav_status_topic, 10, std::bind(&StepNode::on_nav_status, this, std::placeholders::_1));
  mcu_sub_ = create_subscription<rc_msgs::msg::DataMCU>(
    data_mcu_topic, 10, std::bind(&StepNode::on_mcu, this, std::placeholders::_1));
  timer_ = create_wall_timer(
    std::chrono::duration<double>(1.0 / publish_rate_hz), std::bind(&StepNode::tick, this));

  active_started_at_ = now();
  last_step_publish_at_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
  last_nav_status_at_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
  sequence_received_at_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());

  RCLCPP_INFO(
    get_logger(), "step_node ready: step_sequence=%s, nav_status=%s, step_cmd=%s",
    step_sequence_topic.c_str(), nav_status_topic.c_str(), step_cmd_topic.c_str());
}

StepNode::~StepNode()
{
  if (active_target_ && clear_template_on_finish_) {
    publish_clear(*active_target_);
  }
}

void StepNode::on_waypoint_sequence(const std_msgs::msg::Float32MultiArray::SharedPtr msg)
{
  size_t count = 0;
  if (!msg->data.empty()) {
    if (msg->data.size() % WAYPOINT_SEQUENCE_STRIDE == 0) {
      count = msg->data.size() / WAYPOINT_SEQUENCE_STRIDE;
    } else if (msg->data.size() % TOLERANCE_WAYPOINT_SEQUENCE_STRIDE == 0) {
      count = msg->data.size() / TOLERANCE_WAYPOINT_SEQUENCE_STRIDE;
    } else if (msg->data.size() % POLE_WAYPOINT_SEQUENCE_STRIDE == 0) {
      count = msg->data.size() / POLE_WAYPOINT_SEQUENCE_STRIDE;
    } else if (msg->data.size() % LEGACY_WAYPOINT_SEQUENCE_STRIDE == 0) {
      count = msg->data.size() / LEGACY_WAYPOINT_SEQUENCE_STRIDE;
    }
  }
  RCLCPP_INFO(get_logger(), "收到 KFS 航点序列: %zu records", count);
}

void StepNode::on_step_sequence(const std_msgs::msg::Float32MultiArray::SharedPtr msg)
{
  const auto & data = msg->data;
  if (data.empty()) {
    targets_.clear();
    target_index_ = 0;
    active_target_.reset();
    aborted_ = false;
    sequence_received_at_ = now();
    RCLCPP_INFO(get_logger(), "收到空台阶序列，已清空 step_node 状态");
    return;
  }
  if (data.size() % STEP_SEQUENCE_STRIDE != 0) {
    RCLCPP_ERROR(
      get_logger(), "台阶序列长度错误: len=%zu, stride=%zu", data.size(), STEP_SEQUENCE_STRIDE);
    return;
  }

  std::vector<StepTarget> targets;
  for (size_t offset = 0; offset < data.size(); offset += STEP_SEQUENCE_STRIDE) {
    const int template_id = static_cast<int>(std::lround(data[offset + 6]));
    if (template_id == PC_STEP_TEMPLATE_NONE) {
      continue;
    }
    StepTarget target;
    target.index = static_cast<int>(targets.size() + 1);
    target.kind = static_cast<int>(std::lround(data[offset]));
    target.src = static_cast<int>(std::lround(data[offset + 1]));
    target.dst = static_cast<int>(std::lround(data[offset + 2]));
    target.trigger_x = data[offset + 3];
    target.trigger_y = data[offset + 4];
    target.trigger_yaw = data[offset + 5];
    target.template_id = template_id;
    target.travel_dir = static_cast<int>(std::lround(data[offset + 7]));
    target.target_yaw_rad = data[offset + 8];
    target.yaw_tolerance_rad = data[offset + 9];
    targets.push_back(target);
  }

  targets_ = std::move(targets);
  target_index_ = 0;
  active_target_.reset();
  aborted_ = false;
  sequence_received_at_ = now();
  RCLCPP_INFO(get_logger(), "收到 KFS 台阶序列: %zu targets", targets_.size());
}

void StepNode::on_nav_status(const rc_msgs::msg::NavStatus::SharedPtr msg)
{
  last_nav_status_ = *msg;
  last_nav_status_at_ = now();
  if (static_cast<int>(msg->status) == NAV_STATUS_FAILED && active_target_) {
    RCLCPP_ERROR(get_logger(), "导航状态失败，停止当前台阶触发");
    abort_active();
  }
}

void StepNode::on_mcu(const rc_msgs::msg::DataMCU::SharedPtr msg)
{
  if (!active_target_) {
    return;
  }
  const auto & target = *active_target_;
  if (static_cast<int>(msg->feedback_cmd) != PC_FEEDBACK_STEP) {
    return;
  }
  if (static_cast<int>(msg->step_template) != target.template_id) {
    return;
  }

  const int result = msg->step_result;
  const int state = msg->step_state;
  if (result == PC_STEP_RESULT_SUCCESS) {
    RCLCPP_INFO(
      get_logger(), "KFS %d->%d 台阶完成: template=%d, progress=%.2f",
      target.src, target.dst, msg->step_template, msg->step_progress);
    finish_active(true);
  } else if (result == PC_STEP_RESULT_FAIL || result == PC_STEP_RESULT_ABORTED) {
    RCLCPP_ERROR(
      get_logger(), "KFS %d->%d 台阶失败: result=%d, fault=%d",
      target.src, target.dst, msg->step_result, msg->step_fault);
    finish_active(false);
  } else if (result == PC_STEP_RESULT_RUNNING || state == PC_STEP_STATE_PREALIGN ||
    state == PC_STEP_STATE_RUNNING)
  {
    RCLCPP_DEBUG(
      get_logger(), "KFS %d->%d 台阶执行中: state=%d, result=%d",
      target.src, target.dst, state, result);
  }
}

void StepNode::tick()
{
  if (aborted_) {
    return;
  }
  if (active_target_) {
    repeat_active_step();
    return;
  }
  if (target_index_ >= targets_.size() || !last_nav_status_) {
    return;
  }
  if (last_nav_status_at_ < sequence_received_at_) {
    return;
  }

  const auto & target = targets_[target_index_];
  if (target_reached(target, *last_nav_status_)) {
    start_target(target);
  }
}

bool StepNode::target_reached(
  const StepTarget & target, const rc_msgs::msg::NavStatus & status) const
{
  if (static_cast<int>(status.status) != NAV_STATUS_REACHED) {
    return false;
  }
  const double dx = static_cast<double>(status.current_x) - target.trigger_x;
  const double dy = static_cast<double>(status.current_y) - target.trigger_y;
  if (std::hypot(dx, dy) > trigger_position_tolerance_) {
    return false;
  }
  if (require_trigger_yaw_) {
    const double yaw_error = std::fabs(angle_error(status.current_angle, target.trigger_yaw));
    if (yaw_error > trigger_yaw_tolerance_rad_) {
      return false;
    }
  }
  return true;
}

void StepNode::start_target(const StepTarget & target)
{
  active_target_ = target;
  active_started_at_ = now();
  last_step_publish_at_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
  RCLCPP_INFO(
    get_logger(),
    "KFS %d->%d 到达触发点，开始下发台阶: template=%d, travel_dir=%d, target_yaw=%.4f, tol=%.4f",
    target.src, target.dst, target.template_id, target.travel_dir, target.target_yaw_rad,
    target.yaw_tolerance_rad);
  repeat_active_step(true);
}

void StepNode::repeat_active_step(bool force)
{
  if (!active_target_) {
    return;
  }
  const auto current = now();
  if (!force && last_step_publish_at_.nanoseconds() != 0 &&
    (current - last_step_publish_at_).seconds() < step_repeat_period_s_)
  {
    return;
  }
  last_step_publish_at_ = current;
  step_pub_->publish(make_step_cmd(*active_target_));
}

rc_msgs::msg::StepCmd StepNode::make_step_cmd(const StepTarget & target) const
{
  rc_msgs::msg::StepCmd msg;
  msg.template_id = clamp_uint8(target.template_id);
  msg.travel_dir = clamp_uint8(target.travel_dir);
  msg.target_yaw_rad = static_cast<float>(target.target_yaw_rad);
  msg.yaw_tolerance_rad = static_cast<float>(target.yaw_tolerance_rad);
  return msg;
}

void StepNode::publish_clear(const StepTarget & target)
{
  rc_msgs::msg::StepCmd msg;
  msg.template_id = PC_STEP_TEMPLATE_NONE;
  msg.travel_dir = clamp_uint8(target.travel_dir);
  msg.target_yaw_rad = static_cast<float>(target.target_yaw_rad);
  msg.yaw_tolerance_rad = static_cast<float>(target.yaw_tolerance_rad);
  step_pub_->publish(msg);
}

void StepNode::finish_active(bool success)
{
  if (!active_target_) {
    return;
  }
  const auto target = *active_target_;
  if (clear_template_on_finish_) {
    publish_clear(target);
  }
  active_target_.reset();
  ++target_index_;
  if (!success && abort_on_step_failure_) {
    aborted_ = true;
    RCLCPP_ERROR(get_logger(), "step_node 已中止，等待新的 /r2/step_sequence");
  }
}

void StepNode::abort_active()
{
  if (active_target_ && clear_template_on_finish_) {
    publish_clear(*active_target_);
  }
  active_target_.reset();
  aborted_ = true;
}

}  // namespace rc_decision

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<rc_decision::StepNode>());
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return 0;
}
