#include "rc_simpal_move/simple_move.hpp"

#include <algorithm>
#include <chrono>
#include <functional>

#include <rclcpp_components/register_node_macro.hpp>
#include <tf2/LinearMath/Quaternion.h>

namespace rc_simpal_move
{

int8_t RMSimpleMove::AHRS_GetEulr(
  AHRS_Eulr_t * eulr, const geometry_msgs::msg::Quaternion & quat)
{
  if (!eulr) {
    return -1;
  }

  const float sinr_cosp = 2.0f * (quat.w * quat.x + quat.y * quat.z);
  const float cosr_cosp = 1.0f - 2.0f * (quat.x * quat.x + quat.y * quat.y);
  eulr->rol = std::atan2(sinr_cosp, cosr_cosp);

  const float sinp = 2.0f * (quat.w * quat.y - quat.z * quat.x);
  eulr->pit = std::abs(sinp) >= 1.0f ?
    std::copysign(static_cast<float>(M_PI) / 2.0f, sinp) : std::asin(sinp);

  const float siny_cosp = 2.0f * (quat.w * quat.z + quat.x * quat.y);
  const float cosy_cosp = 1.0f - 2.0f * (quat.y * quat.y + quat.z * quat.z);
  eulr->yaw = std::atan2(siny_cosp, cosy_cosp);

  return 0;
}

RMSimpleMove::RMSimpleMove(const rclcpp::NodeOptions & options)
: Node("global_position_listener", options),
  tf_buffer_(this->get_clock()),
  tf_listener_(tf_buffer_),
  has_goal_(false),
  goal_reached_(false),
  goal_pose_{0.0f, 0.0f, 0.0f, 0.5f, 0.15f, 0.0523598776f}
{
  map_frame_ = this->declare_parameter("map_frame", std::string("map"));
  base_frame_ = this->declare_parameter("base_frame", std::string("base_link"));
  goal_frame_ = this->declare_parameter("goal_frame", std::string("goal_pose"));
  const auto clicked_point_topic =
    this->declare_parameter("clicked_point_topic", std::string("/clicked_point"));
  const auto nav_goal_topic =
    this->declare_parameter("nav_goal_topic", std::string("/nav_goal"));
  const auto cmd_vel_output_topic =
    this->declare_parameter("cmd_vel_output_topic", std::string("/cmd_vel_move"));
  const auto nav_status_topic =
    this->declare_parameter("nav_status_topic", std::string("/nav_status"));

  const double control_rate_hz = this->declare_parameter("control_rate_hz", 50.0);
  linear_gain_ = static_cast<float>(this->declare_parameter("linear_gain", 0.5));
  angular_gain_ = static_cast<float>(this->declare_parameter("angular_gain", 1.0));
  max_angular_speed_ =
    static_cast<float>(this->declare_parameter("max_angular_speed", 1.5));
  default_yaw_tolerance_ =
    static_cast<float>(this->declare_parameter("yaw_tolerance_rad", 0.0523598776));
  clicked_point_default_angle_ =
    static_cast<float>(this->declare_parameter("clicked_point_default_angle", 0.0));
  clicked_point_default_max_speed_ =
    static_cast<float>(this->declare_parameter("clicked_point_default_max_speed", 0.5));
  clicked_point_default_tolerance_ =
    static_cast<float>(this->declare_parameter("clicked_point_default_tolerance", 0.15));
  clicked_point_default_yaw_tolerance_ =
    static_cast<float>(this->declare_parameter("clicked_point_default_yaw_tolerance", default_yaw_tolerance_));
  clicked_point_use_current_yaw_ =
    this->declare_parameter("clicked_point_use_current_yaw", true);

  tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);

  const double safe_rate_hz = std::max(1.0, control_rate_hz);
  const auto timer_period = std::chrono::milliseconds(
    std::max<int64_t>(1, static_cast<int64_t>(std::llround(1000.0 / safe_rate_hz))));
  timer_ = this->create_wall_timer(
    timer_period, std::bind(&RMSimpleMove::timer_callback, this));

  nav_goal_sub_ = this->create_subscription<rc_msgs::msg::NavGoal>(
    nav_goal_topic, 10,
    std::bind(&RMSimpleMove::nav_goal_callback, this, std::placeholders::_1));
  clicked_point_sub_ = this->create_subscription<geometry_msgs::msg::PointStamped>(
    clicked_point_topic, 10,
    std::bind(&RMSimpleMove::clicked_point_callback, this, std::placeholders::_1));
  cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(cmd_vel_output_topic, 10);
  nav_status_pub_ = this->create_publisher<rc_msgs::msg::NavStatus>(nav_status_topic, 10);

  RCLCPP_INFO(
    this->get_logger(),
    "RMSimpleMove MOVE_AI mode: %.1f Hz, nav_goal=%s, cmd_vel=%s, nav_status=%s",
    safe_rate_hz, nav_goal_topic.c_str(), cmd_vel_output_topic.c_str(),
    nav_status_topic.c_str());
}

void RMSimpleMove::timer_callback()
{
  try {
    const auto base_in_map = tf_buffer_.lookupTransform(
      map_frame_, base_frame_, tf2::TimePointZero);

    AHRS_Eulr_t current_eulr{};
    AHRS_GetEulr(&current_eulr, base_in_map.transform.rotation);
    const float current_x = static_cast<float>(base_in_map.transform.translation.x);
    const float current_y = static_cast<float>(base_in_map.transform.translation.y);

    Goal_t goal{};
    {
      std::lock_guard<std::mutex> lock(goal_mutex_);
      goal = goal_pose_;
    }

    if (!has_goal_.load()) {
      publish_stop(current_eulr, current_x, current_y);
      return;
    }

    geometry_msgs::msg::TransformStamped goal_transform;
    goal_transform.header.stamp = this->get_clock()->now();
    goal_transform.header.frame_id = map_frame_;
    goal_transform.child_frame_id = goal_frame_;
    goal_transform.transform.translation.x = goal.x;
    goal_transform.transform.translation.y = goal.y;
    goal_transform.transform.translation.z = 0.0;
    tf2::Quaternion goal_q;
    goal_q.setRPY(0.0, 0.0, goal.angle);
    goal_transform.transform.rotation = tf2::toMsg(goal_q);
    tf_broadcaster_->sendTransform(goal_transform);

    const float goal_dx_map = goal.x - current_x;
    const float goal_dy_map = goal.y - current_y;
    const float cos_yaw = std::cos(current_eulr.yaw);
    const float sin_yaw = std::sin(current_eulr.yaw);

    const float goal_x_base = cos_yaw * goal_dx_map + sin_yaw * goal_dy_map;
    const float goal_y_base = -sin_yaw * goal_dx_map + cos_yaw * goal_dy_map;
    const float distance = std::hypot(goal_x_base, goal_y_base);
    const bool position_reached = is_position_reached(
      goal_x_base, goal_y_base, goal.tolerance);
    const bool yaw_reached = is_yaw_reached(
      current_eulr.yaw, goal.angle, goal.yaw_tolerance);
    const bool reached = position_reached && yaw_reached;
    goal_reached_.store(reached);

    geometry_msgs::msg::Twist cmd_vel_msg;
    cmd_vel_msg.linear.x = position_reached ? 0.0f :
      calc_linear_velocity(goal_x_base, goal.max_speed);
    cmd_vel_msg.linear.y = position_reached ? 0.0f :
      calc_linear_velocity(goal_y_base, goal.max_speed);
    cmd_vel_msg.angular.z = yaw_reached ? 0.0f :
      calc_angular_velocity(current_eulr.yaw, goal.angle);
    publish_cmd_vel(cmd_vel_msg);

    publish_status(current_x, current_y, current_eulr.yaw, distance, reached);

    RCLCPP_DEBUG_THROTTLE(
      this->get_logger(), *this->get_clock(), 1000,
      "goal in %s: x=%.3f y=%.3f pos_reached=%d yaw_reached=%d cmd vx=%.3f vy=%.3f wz=%.3f",
      base_frame_.c_str(), goal_x_base, goal_y_base, position_reached, yaw_reached,
      cmd_vel_msg.linear.x, cmd_vel_msg.linear.y, cmd_vel_msg.angular.z);
  } catch (const tf2::TransformException & ex) {
    publish_cmd_vel(geometry_msgs::msg::Twist());
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 1000,
      "SimpleMove TF lookup failed: %s", ex.what());
  }
}

void RMSimpleMove::publish_stop(
  const AHRS_Eulr_t & current_eulr, float current_x, float current_y)
{
  publish_cmd_vel(geometry_msgs::msg::Twist());
  publish_status(current_x, current_y, current_eulr.yaw, 0.0f, false);
}

void RMSimpleMove::nav_goal_callback(const rc_msgs::msg::NavGoal::SharedPtr msg)
{
  Goal_t goal;
  goal.x = msg->x;
  goal.y = msg->y;
  goal.angle = normalize_angle(msg->angle);
  goal.max_speed = msg->max_speed;
  goal.tolerance = msg->tolerance;
  goal.yaw_tolerance = msg->yaw_tolerance > 0.0f ? msg->yaw_tolerance : default_yaw_tolerance_;

  {
    std::lock_guard<std::mutex> lock(goal_mutex_);
    goal_pose_ = goal;
  }
  has_goal_.store(true);
  goal_reached_.store(false);
  RCLCPP_INFO(
    this->get_logger(), "Received nav_goal: mode=%u x=%.3f y=%.3f yaw=%.3f speed=%.3f tol=%.3f yaw_tol=%.3f",
    static_cast<unsigned>(msg->control_mode), goal.x, goal.y, goal.angle,
    goal.max_speed, goal.tolerance, goal.yaw_tolerance);
}

void RMSimpleMove::clicked_point_callback(const geometry_msgs::msg::PointStamped::SharedPtr msg)
{
  geometry_msgs::msg::PointStamped point_in_map;
  try {
    const std::string source_frame =
      msg->header.frame_id.empty() ? map_frame_ : msg->header.frame_id;
    if (source_frame == map_frame_) {
      point_in_map = *msg;
      point_in_map.header.frame_id = map_frame_;
    } else {
      const auto to_map = tf_buffer_.lookupTransform(
        map_frame_, source_frame, tf2::TimePointZero);
      tf2::doTransform(*msg, point_in_map, to_map);
    }
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN(
      this->get_logger(), "Ignored clicked point: cannot transform to %s: %s",
      map_frame_.c_str(), ex.what());
    return;
  }

  float target_yaw = clicked_point_default_angle_;
  if (clicked_point_use_current_yaw_) {
    try {
      const auto base_in_map = tf_buffer_.lookupTransform(
        map_frame_, base_frame_, tf2::TimePointZero);
      AHRS_Eulr_t current_eulr{};
      AHRS_GetEulr(&current_eulr, base_in_map.transform.rotation);
      target_yaw = current_eulr.yaw;
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 1000,
        "Using clicked_point_default_angle because current yaw lookup failed: %s",
        ex.what());
    }
  }

  Goal_t goal;
  goal.x = static_cast<float>(point_in_map.point.x);
  goal.y = static_cast<float>(point_in_map.point.y);
  goal.angle = normalize_angle(target_yaw);
  goal.max_speed = clicked_point_default_max_speed_;
  goal.tolerance = clicked_point_default_tolerance_;
  goal.yaw_tolerance = clicked_point_default_yaw_tolerance_;

  {
    std::lock_guard<std::mutex> lock(goal_mutex_);
    goal_pose_ = goal;
  }
  has_goal_.store(true);
  goal_reached_.store(false);
  RCLCPP_INFO(
    this->get_logger(), "Clicked goal: x=%.3f y=%.3f yaw=%.3f",
    goal.x, goal.y, goal.angle);
}

float RMSimpleMove::calc_linear_velocity(float distance, float max_speed) const
{
  const float speed_limit = std::max(0.0f, max_speed);
  const float velocity = linear_gain_ * distance;
  return std::max(-speed_limit, std::min(speed_limit, velocity));
}

float RMSimpleMove::calc_angular_velocity(float yaw, float target_yaw) const
{
  const float angle_diff = normalize_angle(target_yaw - yaw);
  const float velocity = angular_gain_ * angle_diff;
  return std::max(-max_angular_speed_, std::min(max_angular_speed_, velocity));
}

bool RMSimpleMove::is_position_reached(float x, float y, float tolerance) const
{
  return std::hypot(x, y) <= std::max(0.0f, tolerance);
}

bool RMSimpleMove::is_yaw_reached(float yaw, float target_yaw, float tolerance) const
{
  return std::abs(normalize_angle(target_yaw - yaw)) <= std::max(0.0f, tolerance);
}

float RMSimpleMove::normalize_angle(float angle) const
{
  while (angle > static_cast<float>(M_PI)) {
    angle -= 2.0f * static_cast<float>(M_PI);
  }
  while (angle < -static_cast<float>(M_PI)) {
    angle += 2.0f * static_cast<float>(M_PI);
  }
  return angle;
}

void RMSimpleMove::publish_cmd_vel(const geometry_msgs::msg::Twist & msg)
{
  cmd_vel_pub_->publish(msg);
}

void RMSimpleMove::publish_status(
  float current_x, float current_y, float current_yaw, float distance, bool reached)
{
  rc_msgs::msg::NavStatus status_msg;
  status_msg.current_x = current_x;
  status_msg.current_y = current_y;
  status_msg.current_angle = current_yaw;
  status_msg.status = has_goal_.load() ? (reached ? 2 : 1) : 0;
  status_msg.distance = distance;
  nav_status_pub_->publish(status_msg);
}

}  // namespace rc_simpal_move

RCLCPP_COMPONENTS_REGISTER_NODE(rc_simpal_move::RMSimpleMove)
