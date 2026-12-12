#include "agrobot_emra_controller/emra_controller.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

#include "nav2_core/controller_exceptions.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace agrobot_emra_controller
{

namespace
{
double steadySeconds()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
double wrapAngle(double a)
{
  while (a > M_PI) {a -= 2 * M_PI;}
  while (a < -M_PI) {a += 2 * M_PI;}
  return a;
}
}  // namespace

void EmraController::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf, std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  node_ = parent;
  auto node = node_.lock();
  if (!node) {throw std::runtime_error("EmraController: invalid parent node");}
  name_ = name;
  tf_ = tf;
  costmap_ros_ = costmap_ros;
  logger_ = node->get_logger();
  clock_ = node->get_clock();

  auto dbl = [&](const std::string & k, double def) {
      nav2_util::declare_parameter_if_not_declared(node, name_ + "." + k, rclcpp::ParameterValue(def));
      return node->get_parameter(name_ + "." + k).as_double();
    };
  auto integer = [&](const std::string & k, int def) {
      nav2_util::declare_parameter_if_not_declared(node, name_ + "." + k, rclcpp::ParameterValue(def));
      return static_cast<int>(node->get_parameter(name_ + "." + k).as_int());
    };
  CoreParams p;
  p.emra.time_budget_s = dbl("time_budget_ms", 20.0) * 1e-3;
  p.emra.pop_size = integer("population_size", 24);
  p.emra.max_iterations = integer("max_iterations", 60);
  p.emra.stall_iterations = integer("stall_iterations", 15);
  p.emra.seed = static_cast<uint64_t>(integer("random_seed", 1));
  p.horizon_s = dbl("horizon_s", 2.0);
  p.num_knots = integer("num_knots", 6);
  p.rollout_dt = dbl("rollout_dt", 0.1);
  p.apply_at_s = dbl("apply_at_s", 0.15);
  p.max_v = dbl("max_vel_x", 0.26);
  p.min_v = dbl("min_vel_x", 0.0);
  p.max_w = dbl("max_vel_theta", 1.0);
  p.acc_v = std::abs(dbl("acc_lim_x", 2.5));
  p.dec_v = std::abs(dbl("decel_lim_x", -2.5));
  p.acc_w = std::abs(dbl("acc_lim_theta", 3.2));
  p.foot_length = dbl("footprint_length", 0.345);
  p.foot_width = dbl("footprint_width", 0.305);
  p.foot_padding = dbl("footprint_padding", 0.0);
  p.margin = dbl("collision_margin", 0.0);
  p.escape_speed = dbl("escape_speed", 0.12);
  p.escape_max_w = dbl("escape_max_w", 0.6);
  p.escape_reverse_penalty = dbl("escape_reverse_penalty", 2.0);
  p.escape_slack = dbl("escape_slack_m", 0.03);
  p.escape_pen_weight = dbl("escape_pen_weight", 10.0);
  stall_time_s_ = dbl("stall_time_s", 4.0);
  min_drive_speed_ = dbl("min_drive_speed", 0.0);
  p.w_path = dbl("w_path", 8.0);
  p.w_path_heading = dbl("w_path_heading", 1.5);
  p.path_huber_m = dbl("path_huber_m", 0.03);
  p.w_progress = dbl("w_progress", 4.0);
  p.w_heading = dbl("w_heading", 1.0);
  p.w_obstacle = dbl("w_obstacle", 1.0);
  p.w_smooth = dbl("w_smooth", 0.2);
  p.w_change = dbl("w_change", 0.3);
  p.lookahead = dbl("lookahead_m", 1.2);
  p.goal_slowdown = dbl("goal_slowdown_m", 0.6);
  nav2_util::declare_parameter_if_not_declared(node, name_ + ".curvature_slowdown", rclcpp::ParameterValue(true));
  p.curvature_slowdown = node->get_parameter(name_ + ".curvature_slowdown").as_bool();
  p.curvature_w_frac = dbl("curvature_w_frac", 0.7);
  p.curvature_min_v = dbl("curvature_min_v", 0.1);
  p.curvature_window_m = dbl("curvature_window_m", 0.8);
  violation_stop_ = dbl("violation_stop_m", 0.02);
  fail_limit_ = integer("fail_limit", 20);
  plan_window_m_ = dbl("plan_window_m", 3.0);
  rotate_gain_ = dbl("final_rotate_gain", 2.0);
  rotate_max_w_ = dbl("final_rotate_max_w", 0.6);
  // moving obstacles: off by default (previous behaviour)
  nav2_util::declare_parameter_if_not_declared(node, name_ + ".dynamic_obstacles.enabled", rclcpp::ParameterValue(false));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".dynamic_obstacles.scan_topic", rclcpp::ParameterValue(std::string("scan")));
  dyn_enabled_ = node->get_parameter(name_ + ".dynamic_obstacles.enabled").as_bool();
  p.dyn_tail_s = dbl("dynamic_obstacles.tail_s", 2.0);
  p.dyn_margin = dbl("dynamic_obstacles.margin_m", 0.3);
  p.w_dynamic = dbl("dynamic_obstacles.w_dynamic", 3.0);
  dyn_hold_stall_m_ = dbl("dynamic_obstacles.hold_stall_within_m", 2.5);
  TrackerParams tp;
  tp.cluster_gap = dbl("dynamic_obstacles.cluster_gap_m", tp.cluster_gap);
  tp.max_extent = dbl("dynamic_obstacles.max_extent_m", tp.max_extent);
  tp.max_range = dbl("dynamic_obstacles.max_range_m", tp.max_range);
  tp.gate = dbl("dynamic_obstacles.gate_m", tp.gate);
  tp.window_s = dbl("dynamic_obstacles.window_s", tp.window_s);
  tp.min_speed = dbl("dynamic_obstacles.min_speed", tp.min_speed);
  tp.min_hits = integer("dynamic_obstacles.min_hits", tp.min_hits);
  tp.radius_pad = dbl("dynamic_obstacles.radius_pad_m", tp.radius_pad);
  tracker_.setParams(tp);
  if (dyn_enabled_) {
    scan_sub_ = node->create_subscription<sensor_msgs::msg::LaserScan>(
      node->get_parameter(name_ + ".dynamic_obstacles.scan_topic").as_string(), rclcpp::SensorDataQoS(),
      std::bind(&EmraController::onScan, this, std::placeholders::_1));
    moving_pub_ = node->create_publisher<nav_msgs::msg::Path>("emra_moving_obstacles", 1);
  }
  max_v_ = p.max_v;
  max_w_ = p.max_w;
  core_ = std::make_unique<ControllerCore>(p);

  traj_pub_ = node->create_publisher<nav_msgs::msg::Path>("emra_trajectory", 1);
  stats_pub_ = node->create_publisher<std_msgs::msg::Float64MultiArray>("emra_stats", 1);
  RCLCPP_INFO(
    logger_, "%s configured: budget %.1f ms, pop %d, horizon %.1f s, %d knots", name_.c_str(),
    p.emra.time_budget_s * 1e3, p.emra.pop_size, p.horizon_s, p.num_knots);
}

void EmraController::onScan(const sensor_msgs::msg::LaserScan::SharedPtr msg)
{
  geometry_msgs::msg::TransformStamped tf;
  try {
    tf = tf_->lookupTransform(costmap_ros_->getGlobalFrameID(), msg->header.frame_id, msg->header.stamp,
        rclcpp::Duration::from_seconds(0.05));
  } catch (const tf2::TransformException &) {
    return;
  }
  tf2::Transform T;
  tf2::fromMsg(tf.transform, T);
  std::vector<Vec2> pts;
  pts.reserve(msg->ranges.size());
  for (size_t i = 0; i < msg->ranges.size(); ++i) {
    const float r = msg->ranges[i];
    if (!std::isfinite(r) || r < msg->range_min || r > msg->range_max) {pts.push_back({NAN, NAN}); continue;}
    const double a = msg->angle_min + i * msg->angle_increment;
    const tf2::Vector3 q = T * tf2::Vector3(r * std::cos(a), r * std::sin(a), 0.0);
    pts.push_back({q.x(), q.y()});
  }
  const tf2::Vector3 o = T.getOrigin();
  std::lock_guard<std::mutex> lk(tracker_mutex_);
  tracker_.update(rclcpp::Time(msg->header.stamp).seconds(), pts, {o.x(), o.y()});
}

void EmraController::cleanup()
{
  scan_sub_.reset();
  moving_pub_.reset();
  traj_pub_.reset();
  stats_pub_.reset();
  core_.reset();
}

void EmraController::activate()
{
  traj_pub_->on_activate();
  stats_pub_->on_activate();
  if (moving_pub_) {moving_pub_->on_activate();}
}

void EmraController::deactivate()
{
  traj_pub_->on_deactivate();
  stats_pub_->on_deactivate();
  if (moving_pub_) {moving_pub_->on_deactivate();}
}

void EmraController::reset()
{
  fail_count_ = 0;
  stall_since_ = -1.0;
  aligning_ = false;
  if (core_) {core_->reset();}
}

void EmraController::setPlan(const nav_msgs::msg::Path & path)
{
  const bool new_goal = global_plan_.poses.empty() || path.poses.empty() ||
    std::hypot(
    path.poses.back().pose.position.x - global_plan_.poses.back().pose.position.x,
    path.poses.back().pose.position.y - global_plan_.poses.back().pose.position.y) > 0.1;
  global_plan_ = path;
  plan_idx_ = 0;
  if (new_goal && core_) {core_->reset(); fail_count_ = 0; stall_since_ = -1.0; aligning_ = false;}
}

void EmraController::setSpeedLimit(const double & speed_limit, const bool & percentage)
{
  if (!core_) {return;}
  speed_limit_ = speed_limit <= 0.0 ? -1.0 : (percentage ? max_v_ * speed_limit / 100.0 : speed_limit);
  core_->setSpeedLimit(speed_limit_);
}

geometry_msgs::msg::TwistStamped EmraController::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & velocity,
  nav2_core::GoalChecker * goal_checker)
{
  geometry_msgs::msg::TwistStamped cmd;
  cmd.header = pose.header;
  if (global_plan_.poses.empty()) {throw nav2_core::InvalidPath("EMRA controller: empty plan");}
  const auto t_start = std::chrono::steady_clock::now();

  // ---- plan -> costmap frame (map -> odom), cropped to the part near the robot ----
  const std::string cm_frame = costmap_ros_->getGlobalFrameID();
  tf2::Transform to_plan;                       // costmap frame -> plan frame
  try {
    const auto ts = tf_->lookupTransform(
      global_plan_.header.frame_id, cm_frame, tf2::TimePointZero);
    tf2::fromMsg(ts.transform, to_plan);
  } catch (const tf2::TransformException & e) {
    throw nav2_core::ControllerTFError(std::string("EMRA controller: ") + e.what());
  }
  const tf2::Transform to_cm = to_plan.inverse();
  tf2::Transform robot_cm;
  tf2::fromMsg(pose.pose, robot_cm);
  const tf2::Vector3 rp = (to_plan * robot_cm).getOrigin();

  const auto & poses = global_plan_.poses;
  size_t best = plan_idx_;
  double bd = 1e18;
  const size_t end_search = std::min(poses.size(), plan_idx_ + 400);
  for (size_t i = plan_idx_; i < end_search; ++i) {
    const double d = std::hypot(poses[i].pose.position.x - rp.x(), poses[i].pose.position.y - rp.y());
    if (d < bd) {bd = d; best = i;}
  }
  plan_idx_ = best;
  double remaining = 0.0;
  for (size_t i = best; i + 1 < poses.size(); ++i) {
    remaining += std::hypot(
      poses[i + 1].pose.position.x - poses[i].pose.position.x,
      poses[i + 1].pose.position.y - poses[i].pose.position.y);
  }
  remaining += bd;
  local_plan_.clear();
  double acc = 0.0;
  for (size_t i = best; i < poses.size(); ++i) {
    if (i > best) {
      acc += std::hypot(
        poses[i].pose.position.x - poses[i - 1].pose.position.x,
        poses[i].pose.position.y - poses[i - 1].pose.position.y);
    }
    const tf2::Vector3 q = to_cm * tf2::Vector3(poses[i].pose.position.x, poses[i].pose.position.y, 0.0);
    local_plan_.push_back({q.x(), q.y()});
    if (acc > plan_window_m_) {break;}
  }
  if (local_plan_.size() < 2) {local_plan_.push_back(local_plan_.back());}

  const double robot_yaw = tf2::getYaw(pose.pose.orientation);

  // ---- final alignment: inside the goal tolerance only the heading is left ----
  double xy_tol = 0.25;
  if (goal_checker) {
    geometry_msgs::msg::Pose ptol;
    geometry_msgs::msg::Twist vtol;
    if (goal_checker->getTolerances(ptol, vtol) && ptol.position.x > 0.0) {xy_tol = ptol.position.x;}
  }
  const tf2::Transform gl = to_cm * [&]() {
      tf2::Transform g;
      tf2::fromMsg(poses.back().pose, g);
      return g;
    }();
  const double yaw_err = wrapAngle(tf2::getYaw(gl.getRotation()) - robot_yaw);
  const double goal_dist = std::hypot(
    gl.getOrigin().x() - pose.pose.position.x, gl.getOrigin().y() - pose.pose.position.y);
  aligning_ = finalAlignment(aligning_, remaining, goal_dist, yaw_err, xy_tol);
  if (aligning_) {
    double w = std::clamp(rotate_gain_ * yaw_err, -rotate_max_w_, rotate_max_w_);
    if (std::abs(w) < 0.12 && std::abs(yaw_err) > 0.04) {w = std::copysign(0.12, yaw_err);}
    cmd.twist.angular.z = (speed_limit_ > 0.0 && speed_limit_ < 0.01) ? 0.0 : w;   // scanner pause holds the turn too
    return cmd;
  }

  // ---- optimise ----
  {
    auto * cm = costmap_ros_->getCostmap();
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*cm->getMutex());
    core_->grid().setCosts(
      static_cast<int>(cm->getSizeInCellsX()), static_cast<int>(cm->getSizeInCellsY()), cm->getResolution(),
      cm->getOriginX(), cm->getOriginY(), cm->getCharMap());
  }
  core_->setPlan(local_plan_);
  core_->setRemainingDistance(remaining);
  std::vector<MovingObstacle> moving;
  if (dyn_enabled_) {
    {
      std::lock_guard<std::mutex> lk(tracker_mutex_);
      moving = tracker_.obstacles(rclcpp::Time(pose.header.stamp).seconds());
    }
    core_->setMovingObstacles(moving);
    if (moving_pub_->get_subscription_count() > 0) {
      nav_msgs::msg::Path m;
      m.header = pose.header;
      m.header.frame_id = cm_frame;
      for (const auto & o : moving) {
        geometry_msgs::msg::PoseStamped ps;
        ps.header = m.header;
        ps.pose.position.x = o.x; ps.pose.position.y = o.y; ps.pose.position.z = o.r;
        ps.pose.orientation = tf2::toMsg([&]() {tf2::Quaternion q; q.setRPY(0, 0, std::atan2(o.vy, o.vx)); return q;}());
        m.poses.push_back(ps);
      }
      moving_pub_->publish(m);
    }
  }
  const Pose2 rob{pose.pose.position.x, pose.pose.position.y, robot_yaw};
  const CoreOutput out = core_->compute(rob, velocity.linear.x, velocity.angular.z, steadySeconds());

  if (!out.feasible && out.stats.violation > violation_stop_) {
    if (++fail_count_ > fail_limit_) {
      throw nav2_core::NoValidControl("EMRA controller: no collision-free trajectory");
    }
    RCLCPP_WARN_THROTTLE(
      logger_, *clock_, 1000, "EMRA controller: best trajectory penetrates the footprint margin by %.3f - stopping",
      out.stats.violation);
    return cmd;                                  // zero velocity
  }
  fail_count_ = 0;
  cmd.twist.linear.x = out.v;
  cmd.twist.angular.z = out.w;
  applyMinDriveSpeed(
    cmd.twist.linear.x, cmd.twist.angular.z, min_drive_speed_,
    speed_limit_ > 0.0 ? std::min(max_v_, speed_limit_) : max_v_, max_w_);
  // Not moving although the goal is still far away (e.g. every escape is blocked): fail so the BT recovery runs
  // instead of waiting for the 10 s progress checker.
  const double now_s = steadySeconds();
  // waiting for a moving obstacle to pass is not a stall
  const bool paused = speed_limit_ > 0.0 && speed_limit_ < 0.01;   // the crop scanner holds the base: not a stall
  const bool waiting = paused || std::any_of(moving.begin(), moving.end(), [&](const MovingObstacle & o) {
      return std::hypot(o.x - pose.pose.position.x, o.y - pose.pose.position.y) < dyn_hold_stall_m_;});
  if (std::abs(out.v) < 0.01 && std::abs(out.w) < 0.03 && remaining > 1.5 * xy_tol && !waiting) {
    if (stall_since_ < 0.0) {stall_since_ = now_s;}
    if (now_s - stall_since_ > stall_time_s_) {
      stall_since_ = -1.0;
      throw nav2_core::NoValidControl("EMRA controller: stalled (no motion for " + std::to_string(stall_time_s_) + " s)");
    }
  } else {
    stall_since_ = -1.0;
  }

  if (traj_pub_->get_subscription_count() > 0) {
    nav_msgs::msg::Path path;
    path.header.frame_id = cm_frame;
    path.header.stamp = pose.header.stamp;
    for (int i = 0; i < out.n_traj; ++i) {
      geometry_msgs::msg::PoseStamped ps;
      ps.header = path.header;
      ps.pose.position.x = out.traj[i].x;
      ps.pose.position.y = out.traj[i].y;
      ps.pose.orientation = tf2::toMsg([&]() {tf2::Quaternion q; q.setRPY(0, 0, out.traj[i].th); return q;}());
      path.poses.push_back(ps);
    }
    traj_pub_->publish(path);
  }
  if (stats_pub_->get_subscription_count() > 0) {
    std_msgs::msg::Float64MultiArray s;
    const double total_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_start).count();
    // [total_ms, optimiser_ms, iterations, evaluations, t_max, cost, violation, warm_start, seed_best, v, w, remaining,
    //  escape_mode, start_penetration]
    s.data = {total_ms, out.stats.compute_ms, static_cast<double>(out.stats.iterations),
      static_cast<double>(out.stats.evaluations), static_cast<double>(out.stats.t_max), out.stats.cost,
      out.stats.violation, out.stats.warm_start ? 1.0 : 0.0, static_cast<double>(out.stats.seed_best),
      out.v, out.w, remaining, out.stats.escape ? 1.0 : 0.0, out.stats.start_pen};
    stats_pub_->publish(s);
  }
  return cmd;
}

}  // namespace agrobot_emra_controller

PLUGINLIB_EXPORT_CLASS(agrobot_emra_controller::EmraController, nav2_core::Controller)
