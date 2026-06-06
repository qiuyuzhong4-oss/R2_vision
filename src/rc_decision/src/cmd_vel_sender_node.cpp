#include "rc_decision/cmd_vel_sender_node.hpp"

#include <algorithm>
#include <chrono>
#include <thread>

namespace rc_decision
{

CmdVelSenderNode::CmdVelSenderNode()
: Node("cmd_vel_sender_node")
{
  declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel_move");
  declare_parameter<double>("vx", 0.0);
  declare_parameter<double>("vy", 0.0);
  declare_parameter<double>("wz", 0.0);
  declare_parameter<double>("publish_rate_hz", 20.0);
  declare_parameter<double>("duration_s", 0.0);
  declare_parameter<bool>("stop_on_exit", true);

  cmd_vel_topic_ = get_parameter("cmd_vel_topic").as_string();
  vx_ = get_parameter("vx").as_double();
  vy_ = get_parameter("vy").as_double();
  wz_ = get_parameter("wz").as_double();
  publish_rate_hz_ = std::max(get_parameter("publish_rate_hz").as_double(), 1.0);
  duration_s_ = std::max(get_parameter("duration_s").as_double(), 0.0);
  stop_on_exit_ = get_parameter("stop_on_exit").as_bool();

  publisher_ = create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic_, 10);
  started_at_ = now();
  timer_ = create_wall_timer(
    std::chrono::duration<double>(1.0 / publish_rate_hz_),
    std::bind(&CmdVelSenderNode::tick, this));

  const auto duration_text = duration_s_ <= 0.0 ? std::string("continuous") :
    std::to_string(duration_s_) + "s";
  RCLCPP_INFO(
    get_logger(),
    "cmd_vel_sender ready: topic=%s, vx=%.3f, vy=%.3f, wz=%.3f, rate=%.1fHz, duration=%s",
    cmd_vel_topic_.c_str(), vx_, vy_, wz_, publish_rate_hz_, duration_text.c_str());
}

CmdVelSenderNode::~CmdVelSenderNode()
{
  if (stop_on_exit_) {
    publish_stop(5);
  }
}

bool CmdVelSenderNode::done() const
{
  return done_;
}

void CmdVelSenderNode::tick()
{
  if (duration_s_ > 0.0 && (now() - started_at_).seconds() >= duration_s_) {
    RCLCPP_INFO(get_logger(), "duration reached, publishing zero velocity");
    publish_stop(5);
    done_ = true;
    return;
  }
  publisher_->publish(make_twist(vx_, vy_, wz_));
}

void CmdVelSenderNode::publish_stop(int repeat)
{
  if (stop_sent_) {
    return;
  }
  const auto msg = make_twist(0.0, 0.0, 0.0);
  for (int i = 0; i < std::max(repeat, 1); ++i) {
    publisher_->publish(msg);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  stop_sent_ = true;
}

geometry_msgs::msg::Twist CmdVelSenderNode::make_twist(
  double vx, double vy, double wz) const
{
  geometry_msgs::msg::Twist msg;
  msg.linear.x = vx;
  msg.linear.y = vy;
  msg.angular.z = wz;
  return msg;
}

}  // namespace rc_decision

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rc_decision::CmdVelSenderNode>();
  try {
    while (rclcpp::ok() && !node->done()) {
      rclcpp::spin_some(node);
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
  } catch (const std::exception & ex) {
    RCLCPP_ERROR(node->get_logger(), "cmd_vel_sender exception: %s", ex.what());
  }
  node.reset();
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return 0;
}
