#pragma once
// Nav2 local controller plugin: EMRA receding-horizon trajectory optimisation (see controller_core.hpp).
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "agrobot_emra_controller/controller_core.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav2_core/controller.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

namespace agrobot_emra_controller
{

class EmraController : public nav2_core::Controller
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf, std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;
  void cleanup() override;
  void activate() override;
  void deactivate() override;
  void setPlan(const nav_msgs::msg::Path & path) override;
  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override;
  void setSpeedLimit(const double & speed_limit, const bool & percentage) override;
  void reset() override;

private:
  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  rclcpp::Logger logger_{rclcpp::get_logger("EmraController")};
  rclcpp::Clock::SharedPtr clock_;
  std::string name_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  std::unique_ptr<ControllerCore> core_;
  nav_msgs::msg::Path global_plan_;
  size_t plan_idx_{0};
  double max_v_{0.26};
  double max_w_{1.0};
  double min_drive_speed_{0.0};
  double speed_limit_{-1.0};       // from setSpeedLimit(); <= 0 = none
  double violation_stop_{0.02};
  int fail_limit_{20};
  int fail_count_{0};
  double stall_time_s_{4.0};
  double stall_since_{-1.0};
  double plan_window_m_{3.0};
  double rotate_gain_{2.0};
  double rotate_max_w_{0.6};
  bool aligning_{false};
  std::vector<Vec2> local_plan_;
  // moving obstacles (dynamic_obstacles.enabled): lidar tracker in the costmap frame
  bool dyn_enabled_{false};
  double dyn_hold_stall_m_{2.5};
  DynamicTracker tracker_;
  std::mutex tracker_mutex_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  void onScan(const sensor_msgs::msg::LaserScan::SharedPtr msg);
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>::SharedPtr moving_pub_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>::SharedPtr traj_pub_;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Float64MultiArray>::SharedPtr stats_pub_;
};

}  // namespace agrobot_emra_controller
