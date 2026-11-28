#include "agrobot_emra_planner/planning_core.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

#include "agrobot_emra_planner/path_validator.hpp"

namespace agrobot_emra_planner
{

namespace
{
using clock = std::chrono::steady_clock;
double since(const clock::time_point & t) {return std::chrono::duration<double>(clock::now() - t).count();}

// Chaikin corner cutting that never leaves the valid set: a corner P_i is replaced by the cut
// R_{i-1} -> Q_i only if that new segment validates; otherwise the corner is kept. The kept pieces
// are sub-segments of already-valid segments, so the result is valid whenever the input is.
std::vector<Vec2> chaikinValidated(std::vector<Vec2> poly, const PathValidator & v, int iterations)
{
  for (int it = 0; it < iterations && poly.size() >= 3; ++it) {
    std::vector<Vec2> out{poly.front()};
    for (size_t i = 1; i + 1 < poly.size(); ++i) {
      const Vec2 & a = poly[i - 1], & b = poly[i], & c = poly[i + 1];
      // first/last segment: do not move the start/goal, cut at 1/2 instead of 1/4
      const double fa = (i == 1) ? 0.5 : 0.75, fc = (i + 2 == poly.size()) ? 0.5 : 0.25;
      const Vec2 r{fa * b.x + (1 - fa) * a.x, fa * b.y + (1 - fa) * a.y};
      const Vec2 q{(1 - fc) * b.x + fc * c.x, (1 - fc) * b.y + fc * c.y};
      if (v.segmentOk(r, q)) {out.push_back(r); out.push_back(q);} else {out.push_back(r); out.push_back(b); out.push_back(q);}
    }
    out.push_back(poly.back());
    // drop the duplicates that appear where a kept corner meets its cut points
    std::vector<Vec2> dedup{out.front()};
    for (size_t k = 1; k < out.size(); ++k) {if (dist(out[k], dedup.back()) > 1e-6) {dedup.push_back(out[k]);}}
    poly.swap(dedup);
  }
  return poly;
}
}  // namespace

PlanResult planPath(
  const GridView & g, Vec2 start, Vec2 goal, const PlanParams & pin,
  const std::function<bool()> & cancel)
{
  const auto t_all = clock::now();
  PlanParams p = pin;
  p.seed.safe_radius = p.cost.safe_radius = p.safe_radius;
  p.seed.escape_dist = p.cost.escape_dist = p.escape_dist;
  const double spacing = p.output_spacing > 0.0 ? p.output_spacing : g.res;

  int cx, cy;
  if (!g.worldToCell(start.x, start.y, cx, cy)) {
    throw PlanException(PlanError::kStartOutside, "start outside planning region");
  }
  if (g.blockedCell(cx, cy)) {throw PlanException(PlanError::kStartOccupied, "start cell is lethal/unknown");}
  if (!g.worldToCell(goal.x, goal.y, cx, cy)) {
    throw PlanException(PlanError::kGoalOutside, "goal outside planning region");
  }

  const PathValidator validator(g, p.safe_radius, p.escape_dist, start);

  // ---- goal adjustment: nearest safe point within goal_tolerance ----
  if (!validator.pointOk(goal)) {
    bool found = false;
    Vec2 best = goal;
    double bd = p.goal_tolerance + 1e-9;
    const int r = static_cast<int>(std::ceil(p.goal_tolerance / g.res));
    for (int dy = -r; dy <= r; ++dy) {
      for (int dx = -r; dx <= r; ++dx) {
        const int x = cx + dx, y = cy + dy;
        if (!g.inside(x, y)) {continue;}
        const Vec2 c = g.cellCenter(x, y);
        const double d = dist(c, goal);
        if (d < bd && validator.pointOk(c)) {bd = d; best = c; found = true;}
      }
    }
    if (!found) {throw PlanException(PlanError::kGoalOccupied, "goal (and tolerance region) not safe");}
    goal = best;
  }

  PlanResult out;
  out.stats.goal_used = goal;

  if (dist(start, goal) < 0.5 * g.res) {
    out.path = {start, goal};
    out.stats.source = "trivial";
    out.stats.total_time_s = since(t_all);
    out.stats.min_clearance = validator.minClearance(out.path, 1.0);
    return out;
  }

  // ---- guaranteed-valid seed ----
  const bool need_astar = p.use_astar_seed || p.use_fallback || !p.optimize;
  SeedResult seed;
  const auto t_seed = clock::now();
  if (need_astar) {
    seed = planSeed(g, start, goal, p.seed, cancel);
    out.stats.seed_time_s = since(t_seed);
    if (seed.cancelled) {throw PlanException(PlanError::kCancelled, "cancelled during seed search");}
    if (!seed.ok) {throw PlanException(PlanError::kNoPath, "no collision-free path found");}
  } else {                       // EMRA-RAND: no A* anywhere; encode around the straight line
    seed.ok = true;
    seed.poly = {start, goal};
    seed.chain = {start, goal};
  }
  out.seed = seed.poly;
  out.stats.seed_length = polylineLength(seed.poly);

  const std::vector<Vec2> seed_dense = densify(seed.poly, spacing);
  out.stats.seed_terms = termsDense(g, seed_dense, start, p.cost);
  auto finish = [&](std::vector<Vec2> path, const std::string & src) {
      out.path = std::move(path);
      out.stats.source = src;
      out.stats.final_length = polylineLength(out.path);
      out.stats.min_clearance = validator.minClearance(out.path, 1.0);
      out.stats.final_terms = termsDense(g, out.path, start, p.cost);
      out.stats.total_time_s = since(t_all);
      return out;
    };

  if (out.stats.seed_length < p.min_opt_length) {out.stats.fallback_used = true; return finish(seed_dense, "seed_polyline");}

  // ---- EMRA ----
  // Control points follow the A* chain: with the Voronoi field in the A* cost it already runs along the
  // corridor centre. The string-pulled polyline (shortest, but tangent to obstacles) is offered to the
  // population as a second individual so EMRA can still choose a tighter line where it pays off.
  const std::vector<Vec2> & base_poly = (p.base_from_chain && seed.chain.size() >= 2) ? seed.chain : seed.poly;
  const double Ls = out.stats.seed_length;
  const int max_ctrl = std::clamp(p.max_ctrl, p.min_ctrl, kMaxInteriorCtrl);
  const int N = std::clamp(static_cast<int>(std::lround(Ls / p.control_spacing)), p.min_ctrl, max_ctrl);
  const int M = std::clamp(static_cast<int>(std::ceil(Ls * 1.3 / 0.08)) + 1, 40, 400);
  out.stats.n_ctrl = N;
  PathProblem problem(g, base_poly, start, goal, p.cost, N, M);

  const int dim = problem.dim();
  std::vector<double> lb(dim, -p.search_radius), ub(dim, p.search_radius);
  std::vector<std::vector<double>> init;
  if (p.use_astar_seed) {init.emplace_back(dim, 0.0);}      // the unmodified A* control points
  if (p.use_astar_seed && &base_poly != &seed.poly) {
    const PathProblem pulled(g, seed.poly, start, goal, p.cost, N, M);
    std::vector<double> d(dim);
    for (int k = 0; k < N; ++k) {
      d[2 * k] = std::clamp(pulled.base()[k].x - problem.base()[k].x, lb[2 * k], ub[2 * k]);
      d[2 * k + 1] = std::clamp(pulled.base()[k].y - problem.base()[k].y, lb[2 * k + 1], ub[2 * k + 1]);
    }
    init.push_back(std::move(d));
  }
  EmraResult er;
  if (p.optimize) {
    er = emraOptimize(
      [&](const double * x) {return problem.evaluate(x);}, lb, ub, p.emra, init, cancel);
  } else {
    er.best.assign(dim, 0.0);           // "seed only": zero displacement = the fitted A* spline
  }
  if (er.cancelled) {throw PlanException(PlanError::kCancelled, "cancelled during EMRA");}
  out.stats.history = er.history;
  out.stats.t_max = er.t_max;
  out.stats.emra_time_s = er.elapsed_s;
  out.stats.iterations = er.iterations;
  out.stats.evaluations = er.evaluations;
  out.stats.emra_feasible = er.eval.violation <= 1e-9;

  // ---- candidate selection: only exactly-validated paths may be returned ----
  struct Cand {std::vector<Vec2> path; double score; std::string src;};
  std::vector<Cand> valid;
  auto consider = [&](std::vector<Vec2> path, const std::string & src) {
      if (validator.checkPolyline(path).ok) {
        const double sc = scoreDense(g, path, start, p.cost);
        valid.push_back({std::move(path), sc, src});
      }
    };
  // The EMRA leader itself (alpha = 1): "the final check" of the feasibility guarantee.
  bool leader_ok = false;
  if (p.optimize) {
    auto lp = problem.decode(er.best.data(), spacing);
    leader_ok = validator.checkPolyline(lp).ok;
    if (leader_ok) {consider(std::move(lp), "emra");}
  }
  out.stats.fallback_used = !p.optimize || !leader_ok;
  if (p.use_fallback || !p.optimize) {
    const double alphas[3] = {0.7, 0.4, 0.0};
    const char * names[3] = {"emra_scaled", "emra_scaled", "spline_seed"};
    for (int k = 0; k < 3; ++k) {
      if (k == 2 && !p.use_astar_seed) {continue;}            // zero displacement is only meaningful as the A* spline
      if (!p.optimize && k < 2) {continue;}                   // seed-only: scaled copies of zero are the same path
      std::vector<double> x(er.best);
      for (double & v : x) {v *= alphas[k];}
      consider(problem.decode(x.data(), spacing), names[k]);
    }
    // Smooth alternatives, always scored next to the EMRA candidates. EMRA can return a poor result
    // that still validates: when the robot starts in a tight spot (e.g. between crop rows) no sample
    // meets the optimiser's clearance target, every individual is "infeasible" and Deb's rules then
    // minimise the violation only, ignoring smoothness. The full dense score below decides instead.
    {
      // (1) a finer spline that follows the centred A* chain closely (coarse splines cut corners)
      const int N2 = std::min(kMaxInteriorCtrl, std::max(N + 1, static_cast<int>(std::lround(Ls / 0.3))));
      const int M2 = std::clamp(static_cast<int>(std::ceil(Ls * 1.3 / 0.08)) + 1, 40, 400);
      const PathProblem fine(g, base_poly, start, goal, p.cost, N2, M2);
      consider(fine.decode(nullptr, spacing), "spline_seed_fine");
      // (2) the validated polyline with its corners rounded (valid by construction)
      consider(densify(chaikinValidated(seed.poly, validator, 5), spacing), "seed_rounded");
    }
    // The raw polyline has corners (and hugs obstacles): only a last resort.
    if (valid.empty()) {consider(seed_dense, "seed_polyline");}
  }
  if (valid.empty()) {throw PlanException(PlanError::kNoPath, "no candidate passed validation");}
  auto bestIt = std::min_element(valid.begin(), valid.end(), [](const Cand & a, const Cand & b) {return a.score < b.score;});
  if (bestIt->src == "emra") {out.ctrl = problem.controlPolygon(er.best.data());}
  else if (bestIt->src == "spline_seed") {out.ctrl = problem.controlPolygon(nullptr);}
  return finish(bestIt->path, bestIt->src);
}

}  // namespace agrobot_emra_planner
