#pragma once
// ROS-free receding-horizon controller built on EMRA.
//
// Decision vector: K knots of (v, w) spread over the horizon; the robot is rolled out with a unicycle model
// and scored against the local costmap and the global plan. The decision variables are OFFSETS from a base
// profile (the previous solution shifted by the elapsed time, or pure pursuit when there is none), so the
// zero vector - the warm start - is always inside the bounds and the mud-ring move D*sin(2 pi l) - K A
// contracts towards it. Bounds come from the velocity / acceleration limits, so every candidate is
// dynamically feasible; collisions are a hard constraint handled by Deb's rules.
#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

#include "agrobot_emra_controller/emra.hpp"
#include "agrobot_emra_controller/dynamic_tracker.hpp"
#include "agrobot_emra_controller/local_grid.hpp"

namespace agrobot_emra_controller
{

constexpr int kMaxKnots = 8;
constexpr int kMaxSteps = 40;

struct Pose2
{
  double x{0.0}, y{0.0}, th{0.0};
};

struct CoreParams
{
  EmraParams emra;
  // trajectory
  double horizon_s{2.0};
  int num_knots{6};
  double rollout_dt{0.1};
  double apply_at_s{0.15};          // the command sent is the profile value at this time
  // limits
  double max_v{0.26}, min_v{0.0}, max_w{1.0};
  double acc_v{2.5}, dec_v{2.5}, acc_w{3.2};
  // footprint (rectangle + padding, covered by three circles along the x axis)
  double foot_length{0.345}, foot_width{0.305}, foot_padding{0.0}, margin{0.0};
  // escape mode (the robot already stands inside the collision envelope): gentle, goal-oriented exit
  double escape_speed{0.12}, escape_max_w{0.6}, escape_reverse_penalty{2.0}, escape_pen_tol{0.002}, escape_slack{0.03}, escape_pen_weight{10.0};
  // cost weights. Path distance is linear beyond path_huber_m (a 10-20 cm deviation must cost something), progress is
  // measured ALONG the plan (a chord across a bend earns nothing), heading is compared with the plan at every step.
  double w_path{8.0}, w_path_heading{1.5}, w_progress{4.0}, w_heading{1.0}, w_obstacle{1.0}, w_smooth{0.2}, w_change{0.3};
  double path_huber_m{0.03};
  double lookahead{1.2}, goal_slowdown{0.6};
  // slow down before bends so the turn is physically followable: v <= curvature_w_frac * max_w / curvature
  bool curvature_slowdown{true};
  double curvature_w_frac{0.7}, curvature_min_v{0.1}, curvature_window_m{0.8};
  double warm_start_max_age_s{0.4};
  // moving obstacles (setMovingObstacles; none = previous behaviour): constant-velocity prediction. No footprint circle
  // may come closer to a predicted obstacle than it is now, during the rollout AND while the robot would stand still
  // at the end of it for dyn_tail_s more (so it never stops in an obstacle's way); soft cost inside dyn_margin.
  double dyn_tail_s{2.0}, dyn_margin{0.3}, w_dynamic{3.0};
};

struct CoreStats
{
  double compute_ms{0.0};
  int iterations{0}, evaluations{0}, t_max{0};
  int seed_best{-1};                // which seed was best at the start (-1: a random individual)
  bool warm_start{false};
  bool escape{false};               // escape mode was active this cycle
  double start_pen{0.0};            // deepest penetration at the start pose (m)
  double cost{0.0}, violation{0.0};
  double dyn_violation{0.0};         // part of the optimiser's violation caused by predicted moving obstacles
  int moving{0};                    // moving obstacles considered this cycle
};

/// The real motors stall and slip below a certain speed. A command to drive forward slower than `min_speed` is raised
/// to it, the turn rate with it so the arc stays the same (less if that would exceed `max_w`). Left alone: standing,
/// turning on the spot, reversing, and a speed cap in force below `min_speed`. A speed cap under 1 cm/s is the crop
/// scanner pausing the base: that becomes a full stop, because the core never plans below 0.04 m/s. min_speed 0 = no minimum (the pause still stops).
inline void applyMinDriveSpeed(double & v, double & w, double min_speed, double speed_cap, double max_w)
{
  if (speed_cap < 0.01) {v = 0.0; w = 0.0; return;}   // also with min_speed 0 (sim): the pause must stop the base
  if (min_speed <= 0.0) {return;}
  if (v < 0.01 || v >= min_speed || speed_cap < min_speed) {return;}
  double k = min_speed / v;
  if (std::abs(w) * k > max_w) {k = std::max(1.0, max_w / std::abs(w));}
  v *= k;
  w *= k;
}

struct CoreOutput
{
  double v{0.0}, w{0.0};
  bool feasible{true};
  CoreStats stats;
  int n_traj{0};
  std::array<Pose2, kMaxSteps + 1> traj{};
};

// Final alignment (only the goal heading is left). Entered when the path left is within 80 % of the goal tolerance.
// A skid-steer drifts while turning on the spot, so once entered it is judged by the straight distance to the goal (the
// path left grows beside an old path) and kept up to 1.5 x the tolerance until the heading is done; left earlier it
// alternates between turning to the goal heading and back to the goal point.
inline bool finalAlignment(bool aligning, double remaining, double goal_dist, double yaw_err, double xy_tol)
{
  if (!aligning) {return remaining <= 0.8 * xy_tol;}
  return goal_dist <= xy_tol || (goal_dist <= 1.5 * xy_tol && std::abs(yaw_err) > 0.05);
}

class ControllerCore
{
public:
  explicit ControllerCore(const CoreParams & p) {setParams(p);}
  void setParams(const CoreParams & p);
  const CoreParams & params() const {return p_;}

  LocalGrid & grid() {return grid_;}
  // Plan in the grid frame, ordered from the robot towards the goal (the plugin prunes behind the robot).
  void setPlan(const std::vector<Vec2> & plan);
  // Where a point lies relative to the plan: arc length from the plan start, distance and plan heading there.
  struct Projection
  {
    int idx{0};
    double s{0.0}, dist{0.0}, tangent{0.0};
  };
  Projection project(double x, double y, int hint) const;   // local search around the sample `hint`
  int nearestSample(double x, double y) const;
  void reset() {prev_valid_ = false;}
  void setSpeedLimit(double v) {speed_limit_ = v;}
  // Path length from the robot to the true goal (the plan given to setPlan may be cropped to the window).
  void setRemainingDistance(double d) {remaining_ = d;}
  // Moving obstacles in the grid frame, positions at the time of the next compute().
  void setMovingObstacles(const std::vector<MovingObstacle> & o) {moving_ = o;}

  // `now_s` is any monotonic time in seconds (used for the age of the warm start).
  CoreOutput compute(const Pose2 & robot, double v0, double w0, double now_s);

private:
  struct Target
  {
    Vec2 p;
    double tangent{0.0};
    double goal_dist{0.0};          // straight-line distance robot -> end of plan
    int idx{0};                     // plan sample closest to the robot
    double s{0.0};                  // arc length of the target point
  };
  Target findTarget(const Pose2 & robot) const;
  Evaluation evaluate(const double * x, const Pose2 & robot, double v0, double w0, const Target & tg,
    const double * base, CoreOutput * out) const;
  void profile(const double * knots, double v0, double w0, double * vs, double * ws) const;

  CoreParams p_;
  LocalGrid grid_;
  std::vector<Vec2> plan_;
  std::vector<Vec2> samples_;       // the plan resampled to a uniform spacing ds_
  std::vector<double> tangent_;     // plan heading at every sample
  double ds_{0.05};
  // knot values of a rollout that steers back onto the plan and follows it (seed and cold start)
  void followSeed(const Pose2 & robot, double v0, double w0, int idx, double vcap, double wmax,
    double * knots) const;
  double curvatureCap(int idx, double wmax) const;
  Emra emra_;
  double speed_limit_{-1.0};
  double remaining_{-1.0};
  // previous solution (absolute knot values) for the warm start
  bool prev_valid_{false};
  double prev_time_{0.0};
  std::array<double, kMaxKnots> prev_v_{}, prev_w_{};
  double prev_cmd_v_{0.0}, prev_cmd_w_{0.0};
  // circles covering the footprint
  std::array<double, 3> cx_{};
  double cr_{0.19};
  // per cycle: penetration of every circle at the start pose and the resulting mode
  std::array<double, 3> pen0_{};     // per circle; in escape mode every circle may reach start_pen + escape_slack
  double pen_allow_{0.0};
  bool escape_{false};
  std::vector<MovingObstacle> moving_;
  std::vector<double> dyn_allow_;    // per moving obstacle: penetration already present at the start
  double dynPen(const MovingObstacle & o, double t, const Pose2 & p, double rr) const;
};

}  // namespace agrobot_emra_controller
