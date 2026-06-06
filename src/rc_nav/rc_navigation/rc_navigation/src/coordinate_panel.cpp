#include "rc_navigation/coordinate_panel.hpp"

#include <cmath>
#include <memory>
#include <string>

#include <QFont>
#include <QGridLayout>
#include <QGroupBox>
#include <QMetaObject>
#include <QString>
#include <QVBoxLayout>

#include "pluginlib/class_list_macros.hpp"
#include "rviz_common/display_context.hpp"
#include "rviz_common/ros_integration/ros_node_abstraction_iface.hpp"

namespace rc_navigation
{

namespace
{

QLabel * makeValueLabel(const QString & text = "--")
{
  auto * label = new QLabel(text);
  QFont font = label->font();
  font.setPointSize(11);
  font.setBold(true);
  label->setFont(font);
  label->setTextInteractionFlags(Qt::TextSelectableByMouse);
  return label;
}

QString formatDouble(double value)
{
  return QString::number(value, 'f', 6);
}

}  // namespace

CoordinatePanel::CoordinatePanel(QWidget * parent)
: rviz_common::Panel(parent),
  robot_x_value_(makeValueLabel()),
  robot_y_value_(makeValueLabel()),
  robot_yaw_value_(makeValueLabel()),
  clicked_x_value_(makeValueLabel()),
  clicked_y_value_(makeValueLabel()),
  clicked_z_value_(makeValueLabel()),
  clicked_frame_value_(makeValueLabel()),
  timer_(new QTimer(this))
{
  auto * root_layout = new QVBoxLayout;

  auto * robot_group = new QGroupBox("Robot Pose");
  auto * robot_layout = new QGridLayout;
  robot_layout->addWidget(new QLabel("x"), 0, 0);
  robot_layout->addWidget(robot_x_value_, 0, 1);
  robot_layout->addWidget(new QLabel("y"), 1, 0);
  robot_layout->addWidget(robot_y_value_, 1, 1);
  robot_layout->addWidget(new QLabel("yaw"), 2, 0);
  robot_layout->addWidget(robot_yaw_value_, 2, 1);
  robot_group->setLayout(robot_layout);

  auto * clicked_group = new QGroupBox("Last Clicked Point");
  auto * clicked_layout = new QGridLayout;
  clicked_layout->addWidget(new QLabel("x"), 0, 0);
  clicked_layout->addWidget(clicked_x_value_, 0, 1);
  clicked_layout->addWidget(new QLabel("y"), 1, 0);
  clicked_layout->addWidget(clicked_y_value_, 1, 1);
  clicked_layout->addWidget(new QLabel("z"), 2, 0);
  clicked_layout->addWidget(clicked_z_value_, 2, 1);
  clicked_layout->addWidget(new QLabel("frame"), 3, 0);
  clicked_layout->addWidget(clicked_frame_value_, 3, 1);
  clicked_group->setLayout(clicked_layout);

  root_layout->addWidget(robot_group);
  root_layout->addWidget(clicked_group);
  root_layout->addStretch();
  setLayout(root_layout);

  connect(timer_, &QTimer::timeout, this, &CoordinatePanel::updateRobotPose);
}

void CoordinatePanel::onInitialize()
{
  auto ros_node_abstraction = getDisplayContext()->getRosNodeAbstraction().lock();
  if (!ros_node_abstraction) {
    setWaitingRobotPose();
    return;
  }

  node_ = ros_node_abstraction->get_raw_node();
  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(node_->get_clock());
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_, node_, false);

  clicked_point_sub_ = node_->create_subscription<geometry_msgs::msg::PointStamped>(
    "/clicked_point", rclcpp::QoS(10),
    std::bind(&CoordinatePanel::clickedPointCallback, this, std::placeholders::_1));

  timer_->start(200);
}

void CoordinatePanel::updateRobotPose()
{
  if (!tf_buffer_) {
    setWaitingRobotPose();
    return;
  }

  try {
    const auto transform = tf_buffer_->lookupTransform(
      "map", "base_link", tf2::TimePointZero);
    const auto & t = transform.transform.translation;
    const auto & q = transform.transform.rotation;
    const double yaw = yawFromQuaternion(q.x, q.y, q.z, q.w);

    robot_x_value_->setText(formatDouble(t.x));
    robot_y_value_->setText(formatDouble(t.y));
    robot_yaw_value_->setText(QString("%1 rad").arg(formatDouble(yaw)));
  } catch (const tf2::TransformException &) {
    setWaitingRobotPose();
  }
}

void CoordinatePanel::clickedPointCallback(
  const geometry_msgs::msg::PointStamped::SharedPtr msg)
{
  const double x = msg->point.x;
  const double y = msg->point.y;
  const double z = msg->point.z;
  const std::string frame_id = msg->header.frame_id;

  QMetaObject::invokeMethod(this, [this, x, y, z, frame_id]() {
    clicked_x_value_->setText(formatDouble(x));
    clicked_y_value_->setText(formatDouble(y));
    clicked_z_value_->setText(formatDouble(z));
    clicked_frame_value_->setText(QString::fromStdString(frame_id));
  }, Qt::QueuedConnection);
}

void CoordinatePanel::setWaitingRobotPose()
{
  robot_x_value_->setText("--");
  robot_y_value_->setText("--");
  robot_yaw_value_->setText("--");
}

double CoordinatePanel::yawFromQuaternion(double x, double y, double z, double w)
{
  const double siny_cosp = 2.0 * (w * z + x * y);
  const double cosy_cosp = 1.0 - 2.0 * (y * y + z * z);
  return std::atan2(siny_cosp, cosy_cosp);
}

}  // namespace rc_navigation

PLUGINLIB_EXPORT_CLASS(rc_navigation::CoordinatePanel, rviz_common::Panel)
