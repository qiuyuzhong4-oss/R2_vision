#pragma once

#include <optional>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/int32_multi_array.hpp>

namespace rc_decision
{

struct KfsAction
{
  int kind{0};
  int src{0};
  int dst{0};
  int cost{0};
};

struct KfsRequest
{
  int r2_mask{0};
  int fake_mask{0};
  int r1_mask{0};
  int target_count{0};
  int prefer{1};
  int start_dir{2};
};

struct KfsWaypoint
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
  double wait{0.0};
  double speed{0.0};
  double tolerance{0.0};
  int pole_mode{0};
  std::vector<double> pole_lift{0.0, 0.0};
  double yaw_tolerance{0.0};
};

struct KfsConfig
{
  int move_cost{10};
  int up_cost{8};
  int down_cost{4};
  int turn90_cost{5};
  int turn180_cost{10};
  int pickup_cost{15};
  int exit_cost{3};
  int r1_clear_cost{20};
  bool allow_r1_clear{true};
  int near_fake_cost{30};
  int near_r1_cost{10};
  std::vector<int> exit_bias;
  std::vector<int> heights;
  std::vector<double> step_heights_cm;
  int outside_height{0};
  int start_dir{2};
  int straight_dir{2};
  double step_yaw_tolerance_rad{0.0523598776};
  int default_travel_dir{0};
  double default_wait{0.0};
  double default_speed{0.45};
  double default_tolerance{0.35};
  int default_pole_mode{1};
  std::vector<double> default_pole_lift{3.0, 3.0};
  double default_yaw_tolerance{0.0523598776};
  std::vector<KfsWaypoint> cell_wp;
  std::vector<KfsWaypoint> entrance_wp;
  std::vector<KfsWaypoint> exit_wp;
  std::vector<std::vector<double>> cell_side_radar_yaws;
};

struct KfsResult
{
  int clear_mask{0};
  int taken_mask{0};
  int r2_cost{0};
  int collected_count{0};
  std::vector<KfsAction> actions;
};

class KFSPlannerNode : public rclcpp::Node
{
public:
  KFSPlannerNode();

private:
  void load_params();
  void on_kfs_info(const std_msgs::msg::Int32MultiArray::SharedPtr msg);
  void publish_status(int status);
  void log_result(
    const KfsResult & result, const std::vector<float> & waypoint_data,
    const std::vector<float> & step_data);

  rclcpp::Subscription<std_msgs::msg::Int32MultiArray>::SharedPtr sub_;
  rclcpp::Publisher<std_msgs::msg::Int32MultiArray>::SharedPtr pub_actions_;
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr pub_waypoints_;
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr pub_steps_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr pub_status_;

  KfsConfig cfg_;
};

int kfs_plan(const KfsRequest & req, const KfsConfig & cfg, KfsResult & result);
std::vector<float> action_waypoints(const std::vector<KfsAction> & actions, const KfsConfig & cfg);
std::vector<float> action_step_records(const std::vector<KfsAction> & actions, const KfsConfig & cfg);

}  // namespace rc_decision
