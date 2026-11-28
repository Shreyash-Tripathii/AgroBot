#pragma once
// End-to-end ROS-free planning pipeline: validate -> seed -> EMRA -> select validated best.
#include <functional>
#include <stdexcept>
#include <string>
#include <vector>

#include "agrobot_emra_planner/emra_optimizer.hpp"
#include "agrobot_emra_planner/grid_map_view.hpp"
#include "agrobot_emra_planner/path_problem.hpp"
#include "agrobot_emra_planner/seed_planner.hpp"

namespace agrobot_emra_planner
{

struct PlanParams
{
  double safe_radius{0.17};
  double escape_dist{0.5};
  double goal_tolerance{0.3};
  double control_spacing{0.75};
  int min_ctrl{3};
  int max_ctrl{24};
  double search_radius{1.0};
  double output_spacing{0.0};     // 0 -> grid resolution
  double min_opt_length{0.4};     // shorter seeds are returned as-is
  bool base_from_chain{true};     // B-spline control points from the (Voronoi-centred) A* chain, not the
                                  // string-pulled polyline (which touches the clearance limit at corners)
  // Voronoi field (see GridView::computeVoronoiField); the caller computes it on the GridView.
  double voronoi_max_dist{1.0};   // m beyond the safety radius where the field fades to 0
  double voronoi_alpha{0.3};      // m; falloff rate near obstacles
  SeedParams seed;
  CostParams cost;
  EmraParams emra;
  bool optimize{true};            // false => "seed only": the A* seed fitted with the B-spline, no EMRA
  bool use_astar_seed{true};      // false => the A* control points are NOT put into the initial population
  bool use_fallback{true};        // false => only the EMRA leader is accepted; if it fails the final check
                                  //          the plan fails. With use_astar_seed=false too, A* is not run at all
                                  //          and the B-spline is encoded around the straight start-goal line.
};

enum class PlanError {kNone, kStartOutside, kGoalOutside, kStartOccupied, kGoalOccupied, kNoPath, kCancelled};

class PlanException : public std::runtime_error
{
public:
  PlanException(PlanError e, const std::string & m) : std::runtime_error(m), code(e) {}
  PlanError code;
};

struct PlanStats
{
  bool fallback_used{false};      // the EMRA leader did not pass the final check (or optimisation was off)
  double voronoi_time_s{0};       // filled by the caller that builds the Voronoi field
  CostTerms seed_terms, final_terms;
  std::vector<double> history;    // leader cost per iteration (index 0 = initial population)
  int t_max{0};                   // T_max after the adaptive shrink (tau = iteration / t_max)
  std::string source;             // emra | emra_scaled | spline_seed | seed_polyline (fallback only) | trivial
  double seed_time_s{0}, emra_time_s{0}, total_time_s{0};
  int iterations{0}, evaluations{0};
  double seed_length{0}, final_length{0};
  double min_clearance{0};        // exact
  int n_ctrl{0};
  bool emra_feasible{false};
  Vec2 goal_used;
};

struct PlanResult
{
  std::vector<Vec2> path;         // dense, validated
  std::vector<Vec2> seed;         // string-pulled seed polyline
  std::vector<Vec2> ctrl;         // B-spline control points (start, interior..., goal) of the returned path, if any
  PlanStats stats;
};

PlanResult planPath(
  const GridView & g, Vec2 start, Vec2 goal, const PlanParams & p,
  const std::function<bool()> & cancel);

}  // namespace agrobot_emra_planner
