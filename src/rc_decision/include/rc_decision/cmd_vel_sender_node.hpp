#pragma once

#include <optional>

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>

namespace rc_decision
{

class CmdVelSenderNode : public rclcpp::Node
{
public:
  CmdVelSenderNode();
  ~CmdVelSenderNode() override;

  bool done() const;

private:
  void tick();
  void publish_stop(int repeat = 1);
  geometry_msgs::msg::Twist make_twist(double vx, double vy, double wz) const;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Time started_at_;

  std::string cmd_vel_topic_;
  double vx_{0.0};
  double vy_{0.0};
  double wz_{0.0};
  double publish_rate_hz_{20.0};
  double duration_s_{0.0};
  bool stop_on_exit_{true};
  bool stop_sent_{false};
  bool done_{false};
};

}  // namespace rc_decision
