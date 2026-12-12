#pragma once
// ROS-free path smoothing with the original AS-EMRA planner pipeline (paper-experiments branch), minus its own A*:
// the path from Nav2's global planner is the seed. Cubic B-spline whose control points follow the input path,
// EMRA optimises their offsets under the Voronoi-field + bending-energy + curvature + clearance cost, and only
// candidates that pass the exact footprint-circle validator can be returned. If nothing better validates, the
// input path is returned unchanged.
#include <functional>
#include <string>
#include <vector>

#include "agrobot_emra_smoother/emra_optimizer.hpp"
#include "agrobot_emra_smoother/grid_map_view.hpp"
#include "agrobot_emra_smoother/path_problem.hpp"

namespace agrobot_emra_smoother
{

struct SmoothParams
{
  double safe_radius{0.23};       // circle around the robot centre that must stay clear (footprint half-diagonal)
  double escape_dist{0.5};        // near the start the requirement relaxes to the clearance the robot has there
  double control_spacing{0.75};
  int min_ctrl{3};
  int max_ctrl{24};
  double search_radius{0.6};      // how far EMRA may move a control point from the input path (m)
  double output_spacing{0.05};
  double min_opt_length{0.4};     // shorter paths are returned as-is
  double voronoi_max_dist{1.0};
  double voronoi_alpha{0.3};
  CostParams cost;
  EmraParams emra;
};

struct SmoothResult
{
  std::vector<Vec2> path;         // dense
  std::string source;             // emra | emra_scaled | spline_input | spline_input_fine | input_rounded | input
  bool input_valid{false};        // the input path itself passes the validator
  bool changed{false};
  double input_score{0}, output_score{0};
  double input_length{0}, output_length{0};
  double min_clearance{0};
  int iterations{0}, evaluations{0};
  double emra_time_s{0}, total_time_s{0};
};

// g must have computeEdt() and computeVoronoiField() done.
SmoothResult smoothPath(
  const GridView & g, const std::vector<Vec2> & input, const SmoothParams & p, const std::function<bool()> & cancel);

}  // namespace agrobot_emra_smoother
