#pragma once
// ROS-free core of the EMRA localizer: likelihood field of the map, scan model, global pose search and tracking.
//
// Score of a pose = mean likelihood-field value at the (subsampled) beam end points, in [0, 1]; the field is
// exp(-d^2 / 2 sigma^2) of the distance d to the nearest occupied cell (0 beyond max_dist). The optimiser is the
// Enhanced Mud Ring Algorithm from agrobot_emra_controller (emra.hpp); variables are offsets from a centre pose
// (zero = the centre), which suits EMRA's mud-ring move that contracts towards the origin.
#include <cstdint>
#include <vector>

#include "agrobot_emra_controller/emra.hpp"

namespace agrobot_emra_localization
{

struct Pose2
{
  double x{0.0}, y{0.0}, th{0.0};
};

double wrapAngle(double a);
Pose2 compose(const Pose2 & a, const Pose2 & b);          // a * b
Pose2 inverse(const Pose2 & a);
Pose2 between(const Pose2 & a, const Pose2 & b);          // a^-1 * b

// Beam end points in the robot base frame.
struct ScanPoints
{
  std::vector<float> x, y;
  size_t size() const {return x.size();}
};

<<<<<<< HEAD
// ranges in the lidar frame; lidar pose in the base frame; keeps at most max_beams evenly spread valid beams
ScanPoints makeScanPoints(
  const float * ranges, int n, double angle_min, double angle_inc, double range_min, double range_max,
  const Pose2 & lidar_in_base, int max_beams);
=======
// ranges in the lidar frame; lidar pose in the base frame; keeps at most max_beams evenly spread valid beams.
// motion: base displacement during the whole scan, in the base frame at the scan stamp (zero = no de-skew). Each beam
// is moved by the fraction of it that had happened when the beam was measured; beams are measured in index order,
// or from the last index to the first when time_reversed (sllidar_ros2 publishes them reversed).
ScanPoints makeScanPoints(
  const float * ranges, int n, double angle_min, double angle_inc, double range_min, double range_max,
  const Pose2 & lidar_in_base, int max_beams, const Pose2 & motion = Pose2{}, bool time_reversed = false);
>>>>>>> 7200076ac0c03d8e653ff471ba1a25b68ba8c457
ScanPoints subsample(const ScanPoints & s, int max_beams);

class LikelihoodField
{
public:
  // data: nav_msgs/OccupancyGrid values (-1 unknown, 0..100), row-major from the lower-left cell
  void build(int width, int height, double resolution, double origin_x, double origin_y, const int8_t * data,
    double sigma = 0.1, double max_dist = 0.5, int occupied_threshold = 65, int free_threshold = 25);
  bool empty() const {return field_.empty();}
  double score(const Pose2 & p, const ScanPoints & s) const;            // mean field value, [0, 1]
  double inlierFraction(const Pose2 & p, const ScanPoints & s, double thr = 0.5) const;
  bool freeAt(double x, double y, double min_clearance) const;         // free cell with clearance (m)
  int w{0}, h{0};
  double res{0.05}, ox{0.0}, oy{0.0};
  const std::vector<float> & dist() const {return dist_;}
  const std::vector<uint8_t> & freeMask() const {return free_;}

private:
  std::vector<float> field_, dist_;
  std::vector<uint8_t> free_;
};

struct Candidate
{
  Pose2 pose;
  double score{0.0};
};

struct GlobalParams
{
  double screen_xy_step{0.2};      // m, stratified screening grid over free space
  double screen_th_step_deg{10.0};
  int screen_beams{40};
  double min_clearance{0.15};      // the robot centre cannot be closer than this to an obstacle
  int num_seeds{16};               // best distinct screening poses refined with EMRA
  double refine_xy{0.3}, refine_th{0.35};
  int refine_pop{16}, refine_iters{40};
  int global_pop{40}, global_iters{120};
  double distinct_xy{0.5}, distinct_th{0.5};
  double min_score{0.30};          // accept a fix only above this score ...
  double min_ratio{1.20};          // ... and this much better than the best distinct alternative
  uint64_t seed{1};
};

struct GlobalResult
{
  std::vector<Candidate> candidates;   // distinct modes, best first
  bool ok{false};                       // best is good enough AND unique
  bool ambiguous{false};
  double ratio{0.0};
  int evaluations{0};
  double elapsed_s{0.0};
};

GlobalResult globalSearch(const LikelihoodField & f, const ScanPoints & scan, const GlobalParams & p);

// Local refinement of one pose with EMRA (window +-xy, +-th), optionally with a Gaussian prior around `prior`.
struct LocalParams
{
  double window_xy{0.25}, window_th{0.17};
  int pop{16}, iters{25};
  double prior_weight{0.05};          // cost per unit of normalised squared deviation from the prior
  double prior_sigma_xy{0.15}, prior_sigma_th{0.20};
  double time_budget_s{0.05};
  uint64_t seed{1};
};

struct LocalResult
{
  Pose2 pose;
  double score{0.0};
  double inliers{0.0};
  double cov_xx{0.0}, cov_yy{0.0}, cov_tt{0.0};
  int evaluations{0};
};

LocalResult refine(const LikelihoodField & f, const ScanPoints & scan, const Pose2 & centre, const LocalParams & p,
  bool use_prior);

// One complete global localization attempt, exactly as the node performs it: global search and, when the result is
// accepted, the final refinement on the same scan.
struct Attempt
{
  GlobalResult global;
  bool accepted{false};
  LocalResult fix;                  // valid when accepted
  double elapsed_s{0.0};
};

Attempt localizeGlobal(const LikelihoodField & f, const ScanPoints & scan, const GlobalParams & gp, const LocalParams & lp);

// When is tracking lost (kidnapped robot)? Judged from the score of every tracking update.
//   adaptive = false : weak = score < min_score or outside the gate; lost after lost_scans weak updates IN A ROW.
//   adaptive = true  : weak = score < max(floor, ratio * reference) or outside the gate, where the reference is a slow
//                      average of the healthy scores (it starts at the score of the fix, so it follows what this map
//                      and lidar normally reach); lost when window_count of the last `window` updates are weak, so one
//                      lucky score does not clear the evidence.
struct LossParams
{
  double min_score{0.20};
  int lost_scans{15};
  bool adaptive{false};
  double floor{0.35}, ratio{0.65}, reference_alpha{0.05};
  int window{8}, window_count{5};          // window <= 32
};

class LossDetector
{
public:
  struct Verdict {bool weak{false}; bool lost{false}; int count{0}; int needed{0}; double threshold{0.0};};
  explicit LossDetector(const LossParams & p = LossParams{}) {configure(p);}
  void configure(const LossParams & p);
  void reset(double fix_score);            // after every (re-)localization
  Verdict update(double score, bool in_gate);
  double threshold() const;
  double reference() const {return reference_;}

private:
  LossParams p_;
  double reference_{0.0};
  uint32_t history_{0};                    // bit 0 = newest update, 1 = weak
  int in_a_row_{0};
};

// Ray-cast a synthetic 360-degree scan (tests / benchmark).
std::vector<float> simulateScan(const LikelihoodField & f, const Pose2 & robot, const Pose2 & lidar_in_base,
  int n, double angle_min, double angle_inc, double max_range);

}  // namespace agrobot_emra_localization
