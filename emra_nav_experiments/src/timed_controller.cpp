// Measurement wrapper: loads the controller named in <name>.inner_plugin under the SAME plugin name (so all of its
// parameters stay where they are) and publishes /bench/controller_cycle = [wall_ms, thread_cpu_ms, failed] per call.
// It changes nothing in the command. Used for every controller alike, EMRA_C and the baselines.
#include <chrono>
#include <ctime>
#include <memory>
#include <string>

#include "nav2_core/controller.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

namespace emra_nav_experiments
{

class TimedController : public nav2_core::Controller
{
public:
  TimedController()
  : loader_("nav2_core", "nav2_core::Controller") {}
  ~TimedController() override {inner_.reset();}

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap) override
  {
    auto node = parent.lock();
    nav2_util::declare_parameter_if_not_declared(node, name + ".inner_plugin", rclcpp::ParameterValue(std::string()));
    const std::string type = node->get_parameter(name + ".inner_plugin").as_string();
    inner_ = loader_.createSharedInstance(type);
    inner_->configure(parent, name, tf, costmap);
    pub_ = node->create_publisher<std_msgs::msg::Float64MultiArray>("/bench/controller_cycle", 100);
    RCLCPP_INFO(node->get_logger(), "TimedController: timing %s", type.c_str());
  }
  void cleanup() override {inner_->cleanup(); pub_.reset();}
  void activate() override {inner_->activate(); pub_->on_activate();}
  void deactivate() override {inner_->deactivate(); pub_->on_deactivate();}
  void setPlan(const nav_msgs::msg::Path & path) override {inner_->setPlan(path);}
  void setSpeedLimit(const double & limit, const bool & percentage) override {inner_->setSpeedLimit(limit, percentage);}
  void reset() override {inner_->reset();}
  bool cancel() override {return inner_->cancel();}

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override
  {
    const auto t0 = std::chrono::steady_clock::now();
    const double c0 = threadCpu();
    try {
      auto cmd = inner_->computeVelocityCommands(pose, velocity, goal_checker);
      report(t0, c0, false);
      return cmd;
    } catch (...) {
      report(t0, c0, true);
      throw;
    }
  }

private:
  static double threadCpu()
  {
    timespec t{};
    clock_gettime(CLOCK_THREAD_CPUTIME_ID, &t);
    return t.tv_sec * 1e3 + t.tv_nsec * 1e-6;
  }
  void report(const std::chrono::steady_clock::time_point & t0, double c0, bool failed)
  {
    std_msgs::msg::Float64MultiArray m;
    m.data = {std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count(),
      threadCpu() - c0, failed ? 1.0 : 0.0};
    pub_->publish(m);
  }

  pluginlib::ClassLoader<nav2_core::Controller> loader_;
  nav2_core::Controller::Ptr inner_;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_;
};

}  // namespace emra_nav_experiments

PLUGINLIB_EXPORT_CLASS(emra_nav_experiments::TimedController, nav2_core::Controller)
