#ifndef RC_NAVIGATION__COORDINATE_PANEL_HPP_
#define RC_NAVIGATION__COORDINATE_PANEL_HPP_

#include <memory>

#include <QLabel>
#include <QTimer>

#include "geometry_msgs/msg/point_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rviz_common/panel.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.hpp"

namespace rc_navigation
{

class CoordinatePanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit CoordinatePanel(QWidget * parent = nullptr);
  ~CoordinatePanel() override = default;

  void onInitialize() override;

private Q_SLOTS:
  void updateRobotPose();

private:
  void clickedPointCallback(const geometry_msgs::msg::PointStamped::SharedPtr msg);
  void setWaitingRobotPose();
  static double yawFromQuaternion(double x, double y, double z, double w);

  QLabel * robot_x_value_;
  QLabel * robot_y_value_;
  QLabel * robot_yaw_value_;
  QLabel * clicked_x_value_;
  QLabel * clicked_y_value_;
  QLabel * clicked_z_value_;
  QLabel * clicked_frame_value_;

  QTimer * timer_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr clicked_point_sub_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
};

}  // namespace rc_navigation

#endif  // RC_NAVIGATION__COORDINATE_PANEL_HPP_
