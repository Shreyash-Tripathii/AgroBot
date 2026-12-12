// Nav2 smoother plugin: the global planner's path is smoothed by the AS-EMRA pipeline (smooth_core.hpp).
#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "agrobot_emra_smoother/smooth_core.hpp"
#include "nav2_core/smoother.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav2_costmap_2d/costmap_subscriber.hpp"
#include "nav2_costmap_2d/footprint_subscriber.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace agrobot_emra_smoother
{

class EmraSmoother : public nav2_core::Smoother
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name, std::shared_ptr<tf2_ros::Buffer>,
    std::shared_ptr<nav2_costmap_2d::CostmapSubscriber> costmap_sub,
    std::shared_ptr<nav2_costmap_2d::FootprintSubscriber>) override
  {
    node_ = parent;
    auto node = node_.lock();
    if (!node) {throw std::runtime_error("EmraSmoother: invalid parent node");}
    name_ = name;
    costmap_sub_ = costmap_sub;
    logger_ = node->get_logger();
    clock_ = node->get_clock();
    loadParams();
    stats_pub_ = node->create_publisher<std_msgs::msg::String>("emra_smoother/stats", 1);
    RCLCPP_INFO(logger_, "EMRA smoother '%s' configured: safe_radius %.2f m, budget %.2f s, pop %d",
      name_.c_str(), p_.safe_radius, p_.emra.max_time_s, p_.emra.pop_size);
  }
  void cleanup() override {stats_pub_.reset();}
  void activate() override {stats_pub_->on_activate();}
  void deactivate() override {stats_pub_->on_deactivate();}

  bool smooth(nav_msgs::msg::Path & path, const rclcpp::Duration & max_time) override
  {
    const auto t0 = std::chrono::steady_clock::now();
    if (path.poses.size() < 3) {return true;}
    std::vector<Vec2> in;
    in.reserve(path.poses.size());
    for (const auto & ps : path.poses) {in.push_back({ps.pose.position.x, ps.pose.position.y});}

    // ---- snapshot of the costmap around the path (+ margin), distance transform and Voronoi field ----
    GridView g;
    {
      auto cm = costmap_sub_ ? costmap_sub_->getCostmap() : nullptr;
      if (!cm) {return true;}   // no costmap yet: leave the path as planned
      std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(cm->getMutex()));
      const double res = cm->getResolution();
      const int W = static_cast<int>(cm->getSizeInCellsX()), H = static_cast<int>(cm->getSizeInCellsY());
      if (W <= 0 || H <= 0 || !(res > 0.0)) {return true;}
      double xmin = 1e18, ymin = 1e18, xmax = -1e18, ymax = -1e18;
      for (const Vec2 & v : in) {xmin = std::min(xmin, v.x); ymin = std::min(ymin, v.y); xmax = std::max(xmax, v.x); ymax = std::max(ymax, v.y);}
      const double m = margin_;
      const int x0 = std::clamp(static_cast<int>(std::floor((xmin - m - cm->getOriginX()) / res)), 0, W - 1);
      const int y0 = std::clamp(static_cast<int>(std::floor((ymin - m - cm->getOriginY()) / res)), 0, H - 1);
      const int x1 = std::clamp(static_cast<int>(std::ceil((xmax + m - cm->getOriginX()) / res)), 0, W - 1);
      const int y1 = std::clamp(static_cast<int>(std::ceil((ymax + m - cm->getOriginY()) / res)), 0, H - 1);
      const int w = x1 - x0 + 1, h = y1 - y0 + 1;
      g.init(w, h, res, cm->getOriginX() + x0 * res, cm->getOriginY() + y0 * res, allow_unknown_);
      const unsigned char * map = cm->getCharMap();
      for (int y = 0; y < h; ++y) {
        std::copy(map + static_cast<size_t>(y0 + y) * W + x0, map + static_cast<size_t>(y0 + y) * W + x0 + w,
          g.cost.begin() + static_cast<size_t>(y) * w);
      }
    }
    g.computeEdt();
    g.computeVoronoiField(p_.safe_radius, p_.voronoi_max_dist, p_.voronoi_alpha);

    SmoothParams p = p_;
    const double prep = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    p.emra.max_time_s = std::max(0.02, std::min(p_.emra.max_time_s, 0.8 * max_time.seconds() - prep));
    SmoothResult r;
    try {
      r = smoothPath(g, in, p, []() {return false;});
    } catch (const std::exception & e) {   // bad sizes in the optimiser: keep the planner's path
      RCLCPP_WARN(logger_, "EMRA smoother skipped: %s", e.what());
      return true;
    }

    if (r.changed) {
      nav_msgs::msg::Path outp;
      outp.header = path.header;
      const size_t n = r.path.size();
      outp.poses.reserve(n);
      for (size_t i = 0; i < n; ++i) {
        geometry_msgs::msg::PoseStamped ps;
        ps.header = path.header;
        ps.pose.position.x = r.path[i].x;
        ps.pose.position.y = r.path[i].y;
        const double yaw = i + 1 < n ? std::atan2(r.path[i + 1].y - r.path[i].y, r.path[i + 1].x - r.path[i].x)
                                     : tf2::getYaw(path.poses.back().pose.orientation);
        tf2::Quaternion q;
        q.setRPY(0, 0, yaw);
        ps.pose.orientation = tf2::toMsg(q);
        outp.poses.push_back(ps);
      }
      outp.poses.back().pose.orientation = path.poses.back().pose.orientation;   // keep the goal heading
      path = outp;
    }
    const double total = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    std::ostringstream os;
    os << "source=" << r.source << " changed=" << r.changed << " input_valid=" << r.input_valid
       << " score " << r.input_score << "->" << r.output_score << " length " << r.input_length << "->" << r.output_length
       << " min_clearance=" << r.min_clearance << " iterations=" << r.iterations << " evaluations=" << r.evaluations
       << " emra_s=" << r.emra_time_s << " total_s=" << total;
    RCLCPP_DEBUG(logger_, "%s", os.str().c_str());
    if (stats_pub_ && stats_pub_->is_activated()) {
      std_msgs::msg::String m;
      m.data = os.str();
      stats_pub_->publish(m);
    }
    return true;
  }

private:
  template<typename T>
  T param(const std::string & key, T def)
  {
    auto node = node_.lock();
    nav2_util::declare_parameter_if_not_declared(node, name_ + "." + key, rclcpp::ParameterValue(def));
    T v{};
    node->get_parameter(name_ + "." + key, v);
    return v;
  }

  void loadParams()
  {
    p_.safe_radius = param<double>("safe_radius", 0.23);
    p_.escape_dist = param<double>("start_escape_dist", 0.5);
    p_.control_spacing = param<double>("control_spacing", 0.75);
    p_.max_ctrl = static_cast<int>(param<int>("max_control_points", 24));
    p_.search_radius = param<double>("search_radius", 0.6);
    p_.output_spacing = param<double>("output_spacing", 0.05);
    p_.voronoi_max_dist = param<double>("voronoi_max_dist", 1.0);
    p_.voronoi_alpha = param<double>("voronoi_alpha", 0.3);
    p_.cost.w_len = param<double>("w_length", 1.0);
    p_.cost.w_smooth = param<double>("w_smoothness", 0.5);
    p_.cost.w_curv = param<double>("w_curvature", 1.0);
    p_.cost.max_curvature = param<double>("max_curvature", 2.0);
    p_.cost.w_voronoi = param<double>("w_voronoi", 2.0);
    p_.cost.w_clear = param<double>("w_clearance", 0.5);
    p_.cost.w_cost = param<double>("w_cost", 0.2);
    p_.cost.desired_extra = param<double>("desired_extra_clearance", 0.25);
    p_.cost.opt_margin = param<double>("optimizer_margin", 0.03);
    p_.emra.pop_size = static_cast<int>(param<int>("population_size", 30));
    p_.emra.max_iterations = static_cast<int>(param<int>("max_iterations", 400));
    p_.emra.stall_iterations = static_cast<int>(param<int>("stall_iterations", 120));
    p_.emra.max_time_s = param<double>("max_smoothing_time", 0.4);
    p_.emra.adaptive_iterations = true;
    p_.emra.num_threads = static_cast<int>(param<int>("num_threads", 2));
    const int rs = static_cast<int>(param<int>("random_seed", 1));
    p_.emra.seed = rs > 0 ? static_cast<uint64_t>(rs) : 0ULL;
    allow_unknown_ = param<bool>("allow_unknown", false);
    margin_ = param<double>("corridor_margin", 1.5);
  }

  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::string name_;
  std::shared_ptr<nav2_costmap_2d::CostmapSubscriber> costmap_sub_;
  rclcpp::Logger logger_{rclcpp::get_logger("EmraSmoother")};
  rclcpp::Clock::SharedPtr clock_;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::String>::SharedPtr stats_pub_;
  SmoothParams p_;
  bool allow_unknown_{false};
  double margin_{1.5};
};

}  // namespace agrobot_emra_smoother

PLUGINLIB_EXPORT_CLASS(agrobot_emra_smoother::EmraSmoother, nav2_core::Smoother)
