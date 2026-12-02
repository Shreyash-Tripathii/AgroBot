#pragma once
// Encodes a path as displacements of B-spline control points from a validated seed path and
// scores it. Evaluate() is thread-safe. Objective (all integrals along arc length s):
//   J = w_len*L + w_smooth*Int |r''(s)|^2 + w_curv*Int max(0,|k|-k_max)^2 + w_voronoi*Int rho_V
//       + w_clear*Int max(0, d_des - d)^2 + w_cost*Int c/252
// rho_V is the Voronoi field (GridView::computeVoronoiField): it pulls the path onto the centre
// line between obstacles where space is tight, and vanishes in open space.
#include <memory>
#include <vector>

#include "agrobot_emra_smoother/bspline.hpp"
#include "agrobot_emra_smoother/emra_optimizer.hpp"
#include "agrobot_emra_smoother/grid_map_view.hpp"

namespace agrobot_emra_smoother
{

// evaluate()/decode() keep control points in fixed stack arrays: start + interior + goal <= 40.
constexpr int kMaxInteriorCtrl = 38;

struct CostParams
{
  double w_len{1.0};
  double w_smooth{0.1};        // weight of integral of curvature^2 ds
  double w_clear{0.5};         // weight of squared clearance deficit below `desired_extra`
  double w_cost{0.2};          // weight of costmap cost integral
  double w_voronoi{0.0};       // weight of the Voronoi-field integral (0 disables)
  double w_curv{0.0};          // weight of the curvature-limit penalty
  double max_curvature{2.0};   // 1/m; curvature above this is penalised by w_curv
  bool inflation_cost{false};  // ablation: the w_voronoi term integrates Nav2's inflation cost c/252
                               // instead of the Voronoi field
  double safe_radius{0.17};
  double opt_margin{0.03};     // extra clearance the optimiser demands (exact validator decides)
  double desired_extra{0.25};  // soft preferred clearance above safe_radius
  double escape_dist{0.5};
};

// Resample a polyline at (approximately) constant arc-length spacing; keeps first/last points.
std::vector<Vec2> densify(const std::vector<Vec2> & poly, double spacing);
double polylineLength(const std::vector<Vec2> & poly);

// Unweighted objective terms of a dense path (integrals along the polyline). `total` is the weighted sum,
// i.e. the score used to rank candidates. `collision` = Int max(0, d_req - clearance) ds is reported only
// (a validated path has 0); it is not part of `total`.
struct CostTerms
{
  double length{0}, voronoi{0}, bending{0}, curvature{0}, clearance{0}, cost{0}, collision{0}, total{0};
};
CostTerms termsDense(const GridView & g, const std::vector<Vec2> & dense, Vec2 start, const CostParams & cp);

// Score an already-dense path with the same terms as the optimiser objective (= termsDense().total).
double scoreDense(const GridView & g, const std::vector<Vec2> & dense, Vec2 start, const CostParams & cp);

class PathProblem
{
public:
  PathProblem(
    const GridView & g, const std::vector<Vec2> & seed_poly, Vec2 start, Vec2 goal,
    const CostParams & cp, int n_interior, int n_samples);

  int dim() const {return 2 * n_int_;}
  Evaluation evaluate(const double * x) const;
  // Dense, arc-length-spaced path for decision vector x (x may be null => zero displacement).
  std::vector<Vec2> decode(const double * x, double spacing) const;
  const std::vector<Vec2> & base() const {return base_;}
  // start, interior control points (base + displacement x), goal
  std::vector<Vec2> controlPolygon(const double * x) const;

private:
  void controlPoints(const double * x, double * cx, double * cy) const;

  const GridView & g_;
  CostParams cp_;
  Vec2 start_, goal_;
  int n_int_;
  std::vector<Vec2> base_;     // seed-derived interior control points
  BSplineBasis basis_;
  double c0_est_;              // estimated clearance at start (for the escape zone)
  double seed_len_;
};

}  // namespace agrobot_emra_smoother
