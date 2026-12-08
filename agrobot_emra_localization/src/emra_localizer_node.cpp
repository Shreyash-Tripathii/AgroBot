// emra_localizer: replaces AMCL. Global pose from one standing 360-degree scan (EMRA), a short spin ONLY at startup
// and only if that scan is ambiguous, then scan-matching tracking with an odometry prior (EMRA). Publishes
// map -> odom, /amcl_pose (same type and QoS as AMCL) and /particle_cloud (the candidate poses).
//
// States: WAIT_MAP -> GLOBAL_SEARCH -> [DISAMBIGUATE (startup only, spins)] -> LOCALIZED
//         AMBIGUOUS (no fix, waits for /initialpose or a unique global result), LOST (keeps odometry, re-searches
//         without moving). After the first fix the node never commands motion again.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

#include "agrobot_emra_localization/localization_core.hpp"
#include "geometry_msgs/msg/pose_array.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav2_msgs/msg/particle_cloud.hpp"
#include "nav2_msgs/srv/clear_entire_costmap.hpp"
#include "nav2_util/lifecycle_node.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_ros/transform_listener.h"

using namespace std::chrono_literals;
using agrobot_emra_localization::Pose2;
namespace loc = agrobot_emra_localization;
using CallbackReturn = nav2_util::CallbackReturn;

namespace
{
const char * kStateNames[] = {"WAIT_MAP", "GLOBAL_SEARCH", "DISAMBIGUATE", "LOCALIZED", "AMBIGUOUS", "LOST"};
enum class State {WAIT_MAP, GLOBAL_SEARCH, DISAMBIGUATE, LOCALIZED, AMBIGUOUS, LOST};

Pose2 fromTf(const geometry_msgs::msg::Transform & t)
{
  return {t.translation.x, t.translation.y, tf2::getYaw(t.rotation)};
}

geometry_msgs::msg::Quaternion yawQ(double yaw)
{
  tf2::Quaternion q;
  q.setRPY(0, 0, yaw);
  return tf2::toMsg(q);
}
}  // namespace

class EmraLocalizer : public nav2_util::LifecycleNode
{
public:
  explicit EmraLocalizer(const rclcpp::NodeOptions & o = rclcpp::NodeOptions())
  : nav2_util::LifecycleNode("emra_localizer", "", o)
  {
    auto d = [&](const std::string & n, const rclcpp::ParameterValue & v) {declare_parameter(n, v);};
    d("base_frame_id", rclcpp::ParameterValue("base_footprint"));
    d("odom_frame_id", rclcpp::ParameterValue("odom"));
    d("global_frame_id", rclcpp::ParameterValue("map"));
    d("scan_topic", rclcpp::ParameterValue("scan"));
    d("map_topic", rclcpp::ParameterValue("map"));
    d("pose_topic", rclcpp::ParameterValue("amcl_pose"));
    d("cmd_vel_topic", rclcpp::ParameterValue("/cmd_vel"));
    d("publish_tf", rclcpp::ParameterValue(true));
    d("transform_tolerance", rclcpp::ParameterValue(0.5));
    d("tf_publish_rate", rclcpp::ParameterValue(20.0));
    d("max_beams", rclcpp::ParameterValue(180));
    d("range_min", rclcpp::ParameterValue(0.15));
    d("range_max", rclcpp::ParameterValue(8.0));
    d("sigma_hit", rclcpp::ParameterValue(0.1));
    d("max_field_dist", rclcpp::ParameterValue(0.5));
<<<<<<< HEAD
=======
    // scan de-skew: correct every beam for the robot's motion during the sweep (odometry at scan start and end)
    d("deskew", rclcpp::ParameterValue(false));
    d("scan_time_reversed", rclcpp::ParameterValue(false));   // beams measured from the last index to the first
>>>>>>> 7200076ac0c03d8e653ff471ba1a25b68ba8c457
    // global search
    d("global.screen_xy_step", rclcpp::ParameterValue(0.2));
    d("global.screen_th_step_deg", rclcpp::ParameterValue(10.0));
    d("global.screen_beams", rclcpp::ParameterValue(40));
    d("global.min_clearance", rclcpp::ParameterValue(0.15));
    d("global.num_seeds", rclcpp::ParameterValue(16));
    d("global.min_score", rclcpp::ParameterValue(0.30));
    d("global.min_ratio", rclcpp::ParameterValue(1.20));
    d("global.retry_period_s", rclcpp::ParameterValue(2.0));
    // startup disambiguation spin (only before the first fix, only if ambiguous)
    d("startup_spin.enabled", rclcpp::ParameterValue(false));   // never move the robot unless enabled
    d("startup_spin.max_deg", rclcpp::ParameterValue(90.0));
    d("startup_spin.speed", rclcpp::ParameterValue(0.3));
    d("startup_spin.win_ratio", rclcpp::ParameterValue(1.3));
    d("startup_spin.min_scans", rclcpp::ParameterValue(3));
    // tracking
    d("track.window_xy", rclcpp::ParameterValue(0.25));
    d("track.window_th", rclcpp::ParameterValue(0.17));
    d("track.pop", rclcpp::ParameterValue(16));
    d("track.iters", rclcpp::ParameterValue(25));
    d("track.prior_weight", rclcpp::ParameterValue(0.05));
    d("track.prior_sigma_xy", rclcpp::ParameterValue(0.15));
    d("track.prior_sigma_th", rclcpp::ParameterValue(0.20));
    d("track.update_min_d", rclcpp::ParameterValue(0.02));
    d("track.update_min_a", rclcpp::ParameterValue(0.02));
    d("track.update_max_interval_s", rclcpp::ParameterValue(1.0));
    d("track.min_score", rclcpp::ParameterValue(0.20));
<<<<<<< HEAD
=======
    // a scan-match correction is applied only if it beats the odometry prediction's score by min_improvement, and
    // then only `blend` of the way (1 = jump to it); suppresses the optimiser's scan-to-scan noise
    d("track.min_improvement", rclcpp::ParameterValue(0.0));
    d("track.blend", rclcpp::ParameterValue(1.0));
>>>>>>> 7200076ac0c03d8e653ff471ba1a25b68ba8c457
    d("track.gate_xy", rclcpp::ParameterValue(0.30));
    d("track.gate_th", rclcpp::ParameterValue(0.35));
    d("track.lost_scans", rclcpp::ParameterValue(15));
    // kidnap detection (LossDetector); false = the fixed min_score / lost_scans rule above
    d("track.loss.adaptive", rclcpp::ParameterValue(false));
    d("track.loss.floor", rclcpp::ParameterValue(0.35));
    d("track.loss.ratio", rclcpp::ParameterValue(0.65));
    d("track.loss.reference_alpha", rclcpp::ParameterValue(0.05));
    d("track.loss.window", rclcpp::ParameterValue(8));
    d("track.loss.window_count", rclcpp::ParameterValue(5));
    d("clear_costmaps_on_relocalize", rclcpp::ParameterValue(false));   // also clear after a fix that ends LOST
    // fixed start pose (simulation trials) and costmap clearing at the first fix
    d("set_initial_pose", rclcpp::ParameterValue(false));
    d("initial_pose.x", rclcpp::ParameterValue(0.0));
    d("initial_pose.y", rclcpp::ParameterValue(0.0));
    d("initial_pose.yaw", rclcpp::ParameterValue(0.0));
    d("clear_costmaps_on_fix", rclcpp::ParameterValue(true));
    d("random_seed", rclcpp::ParameterValue(0));     // offset of the search seeds (experiments: independent repeats)
  }

protected:
  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override
  {
    auto s = [&](const std::string & n) {return get_parameter(n).as_string();};
    auto f = [&](const std::string & n) {return get_parameter(n).as_double();};
    auto i = [&](const std::string & n) {return static_cast<int>(get_parameter(n).as_int());};
    auto b = [&](const std::string & n) {return get_parameter(n).as_bool();};
    base_frame_ = s("base_frame_id"); odom_frame_ = s("odom_frame_id"); map_frame_ = s("global_frame_id");
    publish_tf_ = b("publish_tf"); tf_tol_ = f("transform_tolerance");
    max_beams_ = i("max_beams"); range_min_ = f("range_min"); range_max_ = f("range_max");
    sigma_ = f("sigma_hit"); max_field_dist_ = f("max_field_dist");
<<<<<<< HEAD
=======
    deskew_ = b("deskew"); scan_reversed_ = b("scan_time_reversed");
    min_improve_ = f("track.min_improvement"); blend_ = std::clamp(f("track.blend"), 0.0, 1.0);
>>>>>>> 7200076ac0c03d8e653ff471ba1a25b68ba8c457
    gp_.screen_xy_step = f("global.screen_xy_step"); gp_.screen_th_step_deg = f("global.screen_th_step_deg");
    gp_.screen_beams = i("global.screen_beams"); gp_.min_clearance = f("global.min_clearance");
    gp_.num_seeds = i("global.num_seeds"); gp_.min_score = f("global.min_score"); gp_.min_ratio = f("global.min_ratio");
    retry_period_ = f("global.retry_period_s");
    spin_enabled_ = b("startup_spin.enabled"); spin_max_ = f("startup_spin.max_deg") * M_PI / 180.0;
    spin_speed_ = f("startup_spin.speed"); spin_win_ratio_ = f("startup_spin.win_ratio");
    spin_min_scans_ = i("startup_spin.min_scans");
    lp_.window_xy = f("track.window_xy"); lp_.window_th = f("track.window_th"); lp_.pop = i("track.pop");
    lp_.iters = i("track.iters"); lp_.prior_weight = f("track.prior_weight");
    lp_.prior_sigma_xy = f("track.prior_sigma_xy"); lp_.prior_sigma_th = f("track.prior_sigma_th");
    upd_d_ = f("track.update_min_d"); upd_a_ = f("track.update_min_a"); upd_t_ = f("track.update_max_interval_s");
    gate_xy_ = f("track.gate_xy"); gate_th_ = f("track.gate_th");
    loc::LossParams loss;
    loss.min_score = f("track.min_score"); loss.lost_scans = i("track.lost_scans");
    loss.adaptive = b("track.loss.adaptive"); loss.floor = f("track.loss.floor"); loss.ratio = f("track.loss.ratio");
    loss.reference_alpha = f("track.loss.reference_alpha"); loss.window = i("track.loss.window");
    loss.window_count = i("track.loss.window_count");
    loss_.configure(loss);
    clear_on_reloc_ = b("clear_costmaps_on_relocalize");
    clear_on_fix_ = b("clear_costmaps_on_fix");
    seed_offset_ = i("random_seed");
    if (b("set_initial_pose")) {
      pending_init_ = true;
      init_pose_ = {f("initial_pose.x"), f("initial_pose.y"), f("initial_pose.yaw")};
    }

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    tf_bcast_ = std::make_shared<tf2_ros::TransformBroadcaster>(shared_from_this());

    pose_pub_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
      s("pose_topic"), rclcpp::QoS(1).transient_local().reliable());
    cloud_pub_ = create_publisher<nav2_msgs::msg::ParticleCloud>("particle_cloud", rclcpp::SensorDataQoS());
    cand_pub_ = create_publisher<geometry_msgs::msg::PoseArray>("emra_localizer/candidates", rclcpp::QoS(1).transient_local());
    state_pub_ = create_publisher<std_msgs::msg::String>("emra_localizer/state", rclcpp::QoS(1).transient_local());
    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>(s("cmd_vel_topic"), 10);
    status_pub_ = rclcpp::create_publisher<std_msgs::msg::String>(
      get_node_topics_interface(), "emra_localizer/status", rclcpp::QoS(10));
    clear_clients_ = {
      create_client<nav2_msgs::srv::ClearEntireCostmap>("/global_costmap/clear_entirely_global_costmap"),
      create_client<nav2_msgs::srv::ClearEntireCostmap>("/local_costmap/clear_entirely_local_costmap")};
    map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      s("map_topic"), rclcpp::QoS(1).transient_local().reliable(),
      std::bind(&EmraLocalizer::onMap, this, std::placeholders::_1));
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      s("scan_topic"), rclcpp::SensorDataQoS(), std::bind(&EmraLocalizer::onScan, this, std::placeholders::_1));
    init_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "initialpose", 10, std::bind(&EmraLocalizer::onInitialPose, this, std::placeholders::_1));
    tf_timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / std::max(1.0, f("tf_publish_rate"))), [this]() {publishTf();});
    RCLCPP_INFO(get_logger(), "EMRA localizer configured (publish_tf=%s)", publish_tf_ ? "true" : "false");
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override
  {
    pose_pub_->on_activate(); cloud_pub_->on_activate(); cand_pub_->on_activate(); state_pub_->on_activate();
    active_ = true;
    setState(field_.empty() ? State::WAIT_MAP : State::GLOBAL_SEARCH);
    createBond();
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override
  {
    active_ = false;
    stopSpin();
    pose_pub_->on_deactivate(); cloud_pub_->on_deactivate(); cand_pub_->on_deactivate(); state_pub_->on_deactivate();
    destroyBond();
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override
  {
    tf_timer_.reset(); map_sub_.reset(); scan_sub_.reset(); init_sub_.reset();
    pose_pub_.reset(); cloud_pub_.reset(); cand_pub_.reset(); state_pub_.reset(); cmd_pub_.reset();
    tf_listener_.reset(); tf_bcast_.reset(); tf_buffer_.reset();
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_shutdown(const rclcpp_lifecycle::State &) override {stopSpin(); return CallbackReturn::SUCCESS;}

private:
  // ------------------------------------------------------------------ map / scan helpers
  void onMap(const nav_msgs::msg::OccupancyGrid::SharedPtr m)
  {
    const auto t0 = std::chrono::steady_clock::now();
    field_.build(static_cast<int>(m->info.width), static_cast<int>(m->info.height), m->info.resolution,
      m->info.origin.position.x, m->info.origin.position.y, m->data.data(), sigma_, max_field_dist_);
    RCLCPP_INFO(get_logger(), "map %ux%u @ %.3f m: likelihood field built in %.0f ms", m->info.width,
      m->info.height, m->info.resolution,
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
    if (active_ && state_ == State::WAIT_MAP) {setState(State::GLOBAL_SEARCH);}
  }

  bool lidarPose(const std::string & frame, Pose2 & out)
  {
    if (lidar_ok_ && frame == lidar_frame_) {out = lidar_; return true;}
    try {
      lidar_ = fromTf(tf_buffer_->lookupTransform(base_frame_, frame, tf2::TimePointZero).transform);
      lidar_frame_ = frame;
      lidar_ok_ = true;
      out = lidar_;
      return true;
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "no TF %s -> %s: %s", base_frame_.c_str(), frame.c_str(), e.what());
      return false;
    }
  }

  bool odomAt(const rclcpp::Time & stamp, Pose2 & out)
  {
    try {
      out = fromTf(tf_buffer_->lookupTransform(odom_frame_, base_frame_, stamp, 50ms).transform);
      return true;
    } catch (const tf2::TransformException &) {
      try {
        out = fromTf(tf_buffer_->lookupTransform(odom_frame_, base_frame_, tf2::TimePointZero).transform);
        return true;
      } catch (const tf2::TransformException & e) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "no odometry TF: %s", e.what());
        return false;
      }
    }
  }

  // ------------------------------------------------------------------ main loop (one call per scan)
  void onScan(const sensor_msgs::msg::LaserScan::SharedPtr scan)
  {
    if (!active_ || field_.empty()) {return;}
    Pose2 lidar, odom;
    if (!lidarPose(scan->header.frame_id, lidar) || !odomAt(scan->header.stamp, odom)) {return;}
<<<<<<< HEAD
    const loc::ScanPoints pts = loc::makeScanPoints(scan->ranges.data(), static_cast<int>(scan->ranges.size()),
      scan->angle_min, scan->angle_increment, std::max<double>(range_min_, scan->range_min),
      std::min<double>(range_max_, scan->range_max), lidar, max_beams_);
=======
    const int n = static_cast<int>(scan->ranges.size());
    Pose2 motion;                                  // robot motion during the sweep, in the base frame at the stamp
    if (deskew_) {
      const double dur = scan->scan_time > 0.0f ? scan->scan_time : scan->time_increment * std::max(0, n - 1);
      try {
        const Pose2 end = fromTf(tf_buffer_->lookupTransform(odom_frame_, base_frame_,
          rclcpp::Time(scan->header.stamp) + rclcpp::Duration::from_seconds(dur), 50ms).transform);
        motion = loc::between(odom, end);
      } catch (const tf2::TransformException & e) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "de-skew skipped (no odometry at scan end): %s", e.what());
      }
    }
    const loc::ScanPoints pts = loc::makeScanPoints(scan->ranges.data(), n,
      scan->angle_min, scan->angle_increment, std::max<double>(range_min_, scan->range_min),
      std::min<double>(range_max_, scan->range_max), lidar, max_beams_, motion, scan_reversed_);
>>>>>>> 7200076ac0c03d8e653ff471ba1a25b68ba8c457
    if (pts.size() < 30) {return;}
    const rclcpp::Time stamp(scan->header.stamp);

    if (pending_init_) {                       // fixed start pose (parameter or /initialpose)
      pending_init_ = false;
      loc::LocalParams lp = lp_;
      lp.window_xy = 0.3; lp.window_th = 0.3; lp.iters = 40;
      const loc::LocalResult r = loc::refine(field_, pts, init_pose_, lp, true);
      fix(r.pose, odom, r, stamp, "initial pose");
      return;
    }

    switch (state_) {
      case State::GLOBAL_SEARCH:
      case State::AMBIGUOUS:
      case State::LOST:
        globalStep(pts, odom, stamp);
        break;
      case State::DISAMBIGUATE:
        disambiguateStep(pts, odom, stamp);
        break;
      case State::LOCALIZED:
        trackStep(pts, odom, stamp);
        break;
      default:
        break;
    }
  }

  void globalStep(const loc::ScanPoints & pts, const Pose2 & odom, const rclcpp::Time & stamp)
  {
    const double now = get_clock()->now().seconds();
    if (last_global_ > 0.0 && now - last_global_ < retry_period_) {
      if (state_ == State::LOST) {propagate(odom, stamp);}      // LOST: keep the odometry pose meanwhile
      return;
    }
    if (state_ == State::LOST) {propagate(odom, stamp);}
    last_global_ = now;
    gp_.seed = static_cast<uint64_t>(seed_offset_) + ++search_count_;
    const loc::Attempt attempt = loc::localizeGlobal(field_, pts, gp_, lp_);
    const loc::GlobalResult & g = attempt.global;
    publishCandidates(g.candidates, stamp);
    if (g.candidates.empty()) {return;}
    publishStatus(g.candidates.front().score, g.ratio, attempt.accepted, attempt.elapsed_s);
    const loc::Candidate & best = g.candidates.front();
    RCLCPP_INFO(get_logger(), "global search: best (%.2f, %.2f, %.0f deg) score %.3f, ratio %.2f, %zu modes, %d evals, %.0f ms",
      best.pose.x, best.pose.y, best.pose.th * 180 / M_PI, best.score, g.ratio, g.candidates.size(), g.evaluations,
      g.elapsed_s * 1e3);
    if (attempt.accepted) {
      fix(attempt.fix.pose, odom, attempt.fix, stamp, "global search");
      return;
    }
    if (best.score < gp_.min_score) {
      RCLCPP_WARN(get_logger(), "global search: best score %.3f below %.2f (scan does not match the map here?) - "
        "retrying in %.0f s", best.score, gp_.min_score, retry_period_);
      return;
    }
    // ambiguous
    if (!had_fix_ && spin_enabled_ && state_ == State::GLOBAL_SEARCH) {
      hyps_.clear();
      for (size_t k = 0; k < g.candidates.size() && k < 5; ++k) {
        if (g.candidates[k].score >= 0.5 * gp_.min_score) {hyps_.push_back({g.candidates[k].pose, odom, g.candidates[k].score, 1});}
      }
      spin_start_yaw_ = odom.th;
      spin_turned_ = 0.0;
      spin_last_yaw_ = odom.th;
      RCLCPP_WARN(get_logger(), "first scan is ambiguous (ratio %.2f): startup spin of up to %.0f deg to decide between %zu poses",
        g.ratio, spin_max_ * 180 / M_PI, hyps_.size());
      setState(State::DISAMBIGUATE);
      return;
    }
    if (state_ != State::LOST) {setState(State::AMBIGUOUS);}
  }

  struct Hyp {Pose2 pose; Pose2 odom; double score_sum; int n;};

  void disambiguateStep(const loc::ScanPoints & pts, const Pose2 & odom, const rclcpp::Time & stamp)
  {
    spin_turned_ += std::abs(loc::wrapAngle(odom.th - spin_last_yaw_));
    spin_last_yaw_ = odom.th;
    loc::LocalParams lp = lp_;
    lp.window_xy = 0.15; lp.window_th = 0.1;
    std::vector<loc::Candidate> show;
    for (Hyp & h : hyps_) {
      const Pose2 pred = loc::compose(h.pose, loc::between(h.odom, odom));
      lp.seed = static_cast<uint64_t>(h.n) * 7 + 1;
      const loc::LocalResult r = loc::refine(field_, pts, pred, lp, true);
      h.pose = r.pose; h.odom = odom; h.score_sum += r.score; ++h.n;
      show.push_back({h.pose, h.score_sum / h.n});
    }
    std::sort(hyps_.begin(), hyps_.end(), [](const Hyp & a, const Hyp & b) {return a.score_sum / a.n > b.score_sum / b.n;});
    std::sort(show.begin(), show.end(), [](const loc::Candidate & a, const loc::Candidate & b) {return a.score > b.score;});
    publishCandidates(show, stamp);
    const double s1 = hyps_.empty() ? 0.0 : hyps_[0].score_sum / hyps_[0].n;
    const double s2 = hyps_.size() > 1 ? hyps_[1].score_sum / hyps_[1].n : 0.0;
    const double ratio = s2 > 1e-9 ? s1 / s2 : 1e9;
    const bool enough = !hyps_.empty() && hyps_[0].n > spin_min_scans_;
    if (enough && ratio >= spin_win_ratio_ && s1 >= gp_.min_score) {
      stopSpin();
      loc::LocalResult r = loc::refine(field_, pts, hyps_[0].pose, lp_, true);
      RCLCPP_INFO(get_logger(), "startup spin decided after %.0f deg: ratio %.2f", spin_turned_ * 180 / M_PI, ratio);
      fix(r.pose, odom, r, stamp, "startup spin");
      return;
    }
    if (spin_turned_ >= spin_max_) {
      stopSpin();
      RCLCPP_ERROR(get_logger(), "still ambiguous after the startup spin (ratio %.2f): set the pose with /initialpose "
        "(Foxglove / RViz 2D Pose Estimate)", ratio);
      setState(State::AMBIGUOUS);
      return;
    }
    geometry_msgs::msg::Twist t;
    t.angular.z = spin_speed_;
    cmd_pub_->publish(t);
  }

  void trackStep(const loc::ScanPoints & pts, const Pose2 & odom, const rclcpp::Time & stamp)
  {
    const Pose2 delta = loc::between(odom_ref_, odom);
    const Pose2 pred = loc::compose(pose_, delta);
    const double dt = (stamp - last_update_).seconds();
    if (std::hypot(delta.x, delta.y) < upd_d_ && std::abs(delta.th) < upd_a_ && dt < upd_t_) {
      return;                                     // not moved enough: keep the current map->odom correction
    }
    lp_.seed = ++track_count_;
    const loc::LocalResult r = loc::refine(field_, pts, pred, lp_, true);
    const bool in_gate = std::hypot(r.pose.x - pred.x, r.pose.y - pred.y) <= gate_xy_ &&
      std::abs(loc::wrapAngle(r.pose.th - pred.th)) <= gate_th_;
    const loc::LossDetector::Verdict v = loss_.update(r.score, in_gate);
    if (!v.weak) {
<<<<<<< HEAD
      setPose(r.pose, odom, r, stamp);
=======
      Pose2 p = pred;                               // no clear improvement over odometry: keep the prediction
      if (r.score - field_.score(pred, pts) >= min_improve_) {
        p = {pred.x + blend_ * (r.pose.x - pred.x), pred.y + blend_ * (r.pose.y - pred.y),
          loc::wrapAngle(pred.th + blend_ * loc::wrapAngle(r.pose.th - pred.th))};
      }
      setPose(p, odom, r, stamp);
>>>>>>> 7200076ac0c03d8e653ff471ba1a25b68ba8c457
    } else {
      loc::LocalResult keep = r;
      keep.cov_xx = keep.cov_yy = 0.05; keep.cov_tt = 0.05;
      setPose(pred, odom, keep, stamp);           // odometry only for this scan
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "tracking: weak match (score %.3f, threshold %.3f, %s) - %d/%d",
        r.score, v.threshold, in_gate ? "in gate" : "outside gate", v.count, v.needed);
      if (v.lost) {
        RCLCPP_ERROR(get_logger(), "tracking lost (score %.3f, threshold %.3f) - re-searching globally WITHOUT moving "
          "(keeping the odometry pose)", r.score, v.threshold);
        last_global_ = 0.0;
        setState(State::LOST);
      }
    }
  }

  void propagate(const Pose2 & odom, const rclcpp::Time & stamp)
  {
    if (!had_fix_) {return;}
    loc::LocalResult keep;
    keep.cov_xx = keep.cov_yy = 0.1; keep.cov_tt = 0.1;
    setPose(loc::compose(pose_, loc::between(odom_ref_, odom)), odom, keep, stamp);
  }

  // ------------------------------------------------------------------ outputs
  void fix(const Pose2 & p, const Pose2 & odom, const loc::LocalResult & r, const rclcpp::Time & stamp, const char * why)
  {
    const bool first = !had_fix_;
    const bool relocalized = state_ == State::LOST;
    loss_.reset(r.score);
    setPose(p, odom, r, stamp);
    RCLCPP_INFO(get_logger(), "localized by %s: (%.3f, %.3f, %.1f deg) score %.3f, inliers %.0f %%", why, p.x, p.y,
      p.th * 180 / M_PI, r.score, r.inliers * 100);
    setState(State::LOCALIZED);
    if ((first && clear_on_fix_) || (relocalized && clear_on_reloc_)) {
      for (auto & c : clear_clients_) {
        if (c->service_is_ready()) {c->async_send_request(std::make_shared<nav2_msgs::srv::ClearEntireCostmap::Request>());}
      }
      RCLCPP_INFO(get_logger(), "%s: cleared the global and local costmaps", first ? "first fix" : "re-localized");
    }
  }

  void setPose(const Pose2 & p, const Pose2 & odom, const loc::LocalResult & r, const rclcpp::Time & stamp)
  {
    pose_ = p;
    odom_ref_ = odom;
    last_update_ = stamp;
    map_odom_ = loc::compose(p, loc::inverse(odom));
    had_fix_ = true;
    geometry_msgs::msg::PoseWithCovarianceStamped m;
    m.header.frame_id = map_frame_;
    m.header.stamp = stamp;
    m.pose.pose.position.x = p.x;
    m.pose.pose.position.y = p.y;
    m.pose.pose.orientation = yawQ(p.th);
    m.pose.covariance[0] = r.cov_xx;
    m.pose.covariance[7] = r.cov_yy;
    m.pose.covariance[35] = r.cov_tt;
    pose_pub_->publish(m);
    nav2_msgs::msg::ParticleCloud c;
    c.header = m.header;
    nav2_msgs::msg::Particle pa;
    pa.pose = m.pose.pose;
    pa.weight = 1.0;
    c.particles.push_back(pa);
    cloud_pub_->publish(c);
    publishTf();
  }

  void publishTf()
  {
    if (!publish_tf_ || !had_fix_ || !active_) {return;}
    if (state_ != State::LOCALIZED && state_ != State::LOST) {return;}
    geometry_msgs::msg::TransformStamped t;
    t.header.frame_id = map_frame_;
    t.child_frame_id = odom_frame_;
    t.header.stamp = get_clock()->now() + rclcpp::Duration::from_seconds(tf_tol_);
    t.transform.translation.x = map_odom_.x;
    t.transform.translation.y = map_odom_.y;
    t.transform.rotation = yawQ(map_odom_.th);
    tf_bcast_->sendTransform(t);
  }

  // confidence of the latest global search, for logging (plain publisher: also readable while not active)
  void publishStatus(double score, double ratio, bool accepted, double elapsed_s)
  {
    std_msgs::msg::String m;
    char buf[200];
    std::snprintf(buf, sizeof(buf), "{\"score\": %.4f, \"ratio\": %.4f, \"accepted\": %s, \"search_ms\": %.2f, \"search\": %lu}",
      score, std::min(ratio, 1e6), accepted ? "true" : "false", elapsed_s * 1e3, static_cast<unsigned long>(search_count_));
    m.data = buf;
    status_pub_->publish(m);
  }

  void publishCandidates(const std::vector<loc::Candidate> & c, const rclcpp::Time & stamp)
  {
    geometry_msgs::msg::PoseArray a;
    a.header.frame_id = map_frame_;
    a.header.stamp = stamp;
    nav2_msgs::msg::ParticleCloud pc;
    pc.header = a.header;
    for (const auto & k : c) {
      geometry_msgs::msg::Pose p;
      p.position.x = k.pose.x; p.position.y = k.pose.y; p.orientation = yawQ(k.pose.th);
      a.poses.push_back(p);
      nav2_msgs::msg::Particle pa;
      pa.pose = p; pa.weight = k.score;
      pc.particles.push_back(pa);
    }
    cand_pub_->publish(a);
    cloud_pub_->publish(pc);
  }

  void onInitialPose(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr m)
  {
    if (!active_) {return;}
    if (state_ == State::DISAMBIGUATE) {stopSpin();}
    init_pose_ = {m->pose.pose.position.x, m->pose.pose.position.y, tf2::getYaw(m->pose.pose.orientation)};
    pending_init_ = true;
    RCLCPP_INFO(get_logger(), "initial pose received: (%.2f, %.2f, %.0f deg) - refining on the next scan",
      init_pose_.x, init_pose_.y, init_pose_.th * 180 / M_PI);
  }

  void stopSpin()
  {
    if (!cmd_pub_) {return;}
    geometry_msgs::msg::Twist z;
    for (int k = 0; k < 5; ++k) {cmd_pub_->publish(z);}
  }

  void setState(State s)
  {
    if (s != state_ || !state_published_) {
      RCLCPP_INFO(get_logger(), "State: %s -> %s", kStateNames[static_cast<int>(state_)], kStateNames[static_cast<int>(s)]);
    }
    state_ = s;
    state_published_ = true;
    std_msgs::msg::String m;
    m.data = kStateNames[static_cast<int>(s)];
    if (state_pub_ && state_pub_->is_activated()) {state_pub_->publish(m);}
  }

  // parameters
  std::string base_frame_, odom_frame_, map_frame_;
  bool publish_tf_{true}, clear_on_fix_{true}, clear_on_reloc_{false}, spin_enabled_{true};
  double tf_tol_{0.5}, range_min_{0.15}, range_max_{8.0}, sigma_{0.1}, max_field_dist_{0.5}, retry_period_{2.0};
  double spin_max_{1.57}, spin_speed_{0.3}, spin_win_ratio_{1.3};
  int spin_min_scans_{3}, max_beams_{180};
  double upd_d_{0.02}, upd_a_{0.02}, upd_t_{1.0}, gate_xy_{0.3}, gate_th_{0.35};
<<<<<<< HEAD
=======
  bool deskew_{false}, scan_reversed_{false};
  double min_improve_{0.0}, blend_{1.0};
>>>>>>> 7200076ac0c03d8e653ff471ba1a25b68ba8c457
  loc::GlobalParams gp_;
  loc::LocalParams lp_;
  // state
  bool active_{false}, had_fix_{false}, pending_init_{false}, lidar_ok_{false}, state_published_{false};
  State state_{State::WAIT_MAP};
  double last_global_{0.0};
  uint64_t search_count_{0}, track_count_{0};
  loc::LossDetector loss_;
  Pose2 pose_, odom_ref_, map_odom_, init_pose_, lidar_;
  std::string lidar_frame_;
  rclcpp::Time last_update_{0, 0, RCL_ROS_TIME};
  std::vector<Hyp> hyps_;
  double spin_start_yaw_{0.0}, spin_turned_{0.0}, spin_last_yaw_{0.0};
  loc::LikelihoodField field_;
  // ROS
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_bcast_;
  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_pub_;
  rclcpp_lifecycle::LifecyclePublisher<nav2_msgs::msg::ParticleCloud>::SharedPtr cloud_pub_;
  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::PoseArray>::SharedPtr cand_pub_;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  int seed_offset_{0};
  std::vector<rclcpp::Client<nav2_msgs::srv::ClearEntireCostmap>::SharedPtr> clear_clients_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr init_sub_;
  rclcpp::TimerBase::SharedPtr tf_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<EmraLocalizer>();
  // autostart (shadow mode / standalone): configure + activate without a lifecycle manager
  node->declare_parameter("autostart", false);
  if (node->get_parameter("autostart").as_bool()) {
    node->configure();
    node->activate();
  }
  rclcpp::spin(node->get_node_base_interface());
  rclcpp::shutdown();
  return 0;
}
