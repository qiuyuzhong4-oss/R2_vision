#pragma once

#include <atomic>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>

#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <rc_msgs/msg/nav_goal.hpp>
#include <rc_msgs/msg/nav_status.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

namespace rc_simpal_move
{

struct AHRS_Eulr_t
{
  float yaw;
  float rol;
  float pit;
};

struct Goal_t
{
  float x;
  float y;
  float angle;
  float max_speed;
  float tolerance;
  float yaw_tolerance;
};

class RMSimpleMove : public rclcpp::Node
{
public:
  explicit RMSimpleMove(const rclcpp::NodeOptions & options);
  ~RMSimpleMove() override = default;

private:
  void timer_callback();
  void nav_goal_callback(const rc_msgs::msg::NavGoal::SharedPtr msg);
  void clicked_point_callback(const geometry_msgs::msg::PointStamped::SharedPtr msg);

  int8_t AHRS_GetEulr(AHRS_Eulr_t * eulr, const geometry_msgs::msg::Quaternion & quat);
  float calc_linear_velocity(float distance, float max_speed) const;
  float calc_angular_velocity(float yaw, float target_yaw) const;
  bool is_position_reached(float x, float y, float tolerance) const;
  bool is_yaw_reached(float yaw, float target_yaw, float tolerance) const;
  float normalize_angle(float angle) const;
  void publish_cmd_vel(const geometry_msgs::msg::Twist & msg);
  void publish_status(float current_x, float current_y, float current_yaw, float distance, bool reached);
  void publish_stop(const AHRS_Eulr_t & current_eulr, float current_x, float current_y);

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Subscription<rc_msgs::msg::NavGoal>::SharedPtr nav_goal_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr clicked_point_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Publisher<rc_msgs::msg::NavStatus>::SharedPtr nav_status_pub_;

  std::mutex goal_mutex_;
  std::atomic<bool> has_goal_;
  std::atomic<bool> goal_reached_;
  Goal_t goal_pose_;

  std::string map_frame_;
  std::string base_frame_;
  std::string goal_frame_;
  float linear_gain_;
  float angular_gain_;
  float max_angular_speed_;
  float default_yaw_tolerance_;
  float clicked_point_default_angle_;
  float clicked_point_default_max_speed_;
  float clicked_point_default_tolerance_;
  float clicked_point_default_yaw_tolerance_;
  bool clicked_point_use_current_yaw_;
};

}  // namespace rc_simpal_move
