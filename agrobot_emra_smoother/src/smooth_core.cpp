#include "agrobot_emra_smoother/smooth_core.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

#include "agrobot_emra_smoother/path_validator.hpp"

namespace agrobot_emra_smoother
{

namespace
{
using clock = std::chrono::steady_clock;
double since(const clock::time_point & t) {return std::chrono::duration<double>(clock::now() - t).count();}

// Chaikin corner cutting that never leaves the valid set (from the original planner).
std::vector<Vec2> chaikinValidated(std::vector<Vec2> poly, const PathValidator & v, int iterations)
{
  for (int it = 0; it < iterations && poly.size() >= 3; ++it) {
    std::vector<Vec2> out{poly.front()};
    for (size_t i = 1; i + 1 < poly.size(); ++i) {
      const Vec2 & a = poly[i - 1], & b = poly[i], & c = poly[i + 1];
      const double fa = (i == 1) ? 0.5 : 0.75, fc = (i + 2 == poly.size()) ? 0.5 : 0.25;
      const Vec2 r{fa * b.x + (1 - fa) * a.x, fa * b.y + (1 - fa) * a.y};
      const Vec2 q{(1 - fc) * b.x + fc * c.x, (1 - fc) * b.y + fc * c.y};
      if (v.segmentOk(r, q)) {out.push_back(r); out.push_back(q);} else {out.push_back(r); out.push_back(b); out.push_back(q);}
    }
    out.push_back(poly.back());
    std::vector<Vec2> dedup{out.front()};
    for (size_t k = 1; k < out.size(); ++k) {if (dist(out[k], dedup.back()) > 1e-6) {dedup.push_back(out[k]);}}
    poly.swap(dedup);
  }
  return poly;
}

// Greedy line-of-sight simplification that keeps every segment valid (only used if the input is valid).
std::vector<Vec2> stringPull(const std::vector<Vec2> & in, const PathValidator & v)
{
  std::vector<Vec2> out{in.front()};
  size_t i = 0;
  while (i + 1 < in.size()) {
    size_t j = in.size() - 1;
    while (j > i + 1 && !v.segmentOk(in[i], in[j])) {--j;}
    out.push_back(in[j]);
    i = j;
  }
  return out;
}
}  // namespace

SmoothResult smoothPath(
  const GridView & g, const std::vector<Vec2> & input, const SmoothParams & pin, const std::function<bool()> & cancel)
{
  const auto t_all = clock::now();
  SmoothParams p = pin;
  p.cost.safe_radius = p.safe_radius;
  p.cost.escape_dist = p.escape_dist;
  SmoothResult out;
  out.path = input;
  out.source = "input";
  if (input.size() < 2) {return out;}
  const Vec2 start = input.front(), goal = input.back();
  const double spacing = p.output_spacing > 0.0 ? p.output_spacing : g.res;
  const PathValidator validator(g, p.safe_radius, p.escape_dist, start);
  const std::vector<Vec2> in_dense = densify(input, spacing);
  out.input_length = polylineLength(in_dense);
  out.input_valid = validator.checkPolyline(in_dense).ok;
  out.input_score = scoreDense(g, in_dense, start, p.cost);
  out.output_score = out.input_score;
  out.output_length = out.input_length;
  out.min_clearance = validator.minClearance(in_dense, 1.0);
  if (out.input_length < p.min_opt_length) {out.total_time_s = since(t_all); return out;}

  // ---- EMRA over the offsets of B-spline control points placed along the input path ----
  const double L = out.input_length;
  const int max_ctrl = std::clamp(p.max_ctrl, p.min_ctrl, kMaxInteriorCtrl);
  const int N = std::clamp(static_cast<int>(std::lround(L / p.control_spacing)), p.min_ctrl, max_ctrl);
  const int M = std::clamp(static_cast<int>(std::ceil(L * 1.3 / 0.08)) + 1, 40, 400);
  const PathProblem problem(g, in_dense, start, goal, p.cost, N, M);
  const int dim = problem.dim();
  std::vector<double> lb(dim, -p.search_radius), ub(dim, p.search_radius);
  std::vector<std::vector<double>> init;
  init.emplace_back(dim, 0.0);                                  // the spline fitted to the input path
  std::vector<Vec2> pulled;
  if (out.input_valid) {
    pulled = stringPull(in_dense, validator);
    const PathProblem pp(g, pulled, start, goal, p.cost, N, M);
    std::vector<double> d(dim);
    for (int k = 0; k < N; ++k) {
      d[2 * k] = std::clamp(pp.base()[k].x - problem.base()[k].x, lb[2 * k], ub[2 * k]);
      d[2 * k + 1] = std::clamp(pp.base()[k].y - problem.base()[k].y, lb[2 * k + 1], ub[2 * k + 1]);
    }
    init.push_back(std::move(d));
  }
  const EmraResult er = emraOptimize([&](const double * x) {return problem.evaluate(x);}, lb, ub, p.emra, init, cancel);
  out.iterations = er.iterations;
  out.evaluations = er.evaluations;
  out.emra_time_s = er.elapsed_s;
  if (er.cancelled) {out.total_time_s = since(t_all); return out;}

  // ---- candidates: only exactly validated paths ----
  struct Cand {std::vector<Vec2> path; double score; std::string src;};
  std::vector<Cand> valid;
  auto consider = [&](std::vector<Vec2> path, const std::string & src) {
      if (validator.checkPolyline(path).ok) {
        const double sc = scoreDense(g, path, start, p.cost);
        valid.push_back({std::move(path), sc, src});
      }
    };
  consider(problem.decode(er.best.data(), spacing), "emra");
  for (double a : {0.7, 0.4}) {
    std::vector<double> x(er.best);
    for (double & v : x) {v *= a;}
    consider(problem.decode(x.data(), spacing), "emra_scaled");
  }
  consider(problem.decode(nullptr, spacing), "spline_input");
  {
    const int N2 = std::min(kMaxInteriorCtrl, std::max(N + 1, static_cast<int>(std::lround(L / 0.3))));
    const PathProblem fine(g, in_dense, start, goal, p.cost, N2, M);
    consider(fine.decode(nullptr, spacing), "spline_input_fine");
  }
  if (out.input_valid) {
    consider(densify(chaikinValidated(pulled, validator, 5), spacing), "input_rounded");
    consider(in_dense, "input");
  }
  if (!valid.empty()) {
    auto best = std::min_element(valid.begin(), valid.end(), [](const Cand & a, const Cand & b) {return a.score < b.score;});
    // never trade a valid input for something worse
    if (!out.input_valid || best->score <= out.input_score) {
      out.path = best->path;
      out.source = best->src;
      out.output_score = best->score;
      out.output_length = polylineLength(out.path);
      out.min_clearance = validator.minClearance(out.path, 1.0);
      out.changed = out.source != "input";
    }
  }
  out.total_time_s = since(t_all);
  return out;
}

}  // namespace agrobot_emra_smoother
