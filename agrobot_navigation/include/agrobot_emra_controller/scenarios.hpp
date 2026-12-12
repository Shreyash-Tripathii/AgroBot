#pragma once
// Synthetic worlds + a closed-loop runner shared by the unit tests and emra_ctrl_bench (no ROS).
#include <algorithm>
#include <chrono>
#include <cmath>
#include <random>
#include <string>
#include <vector>

#include "agrobot_emra_controller/controller_core.hpp"

namespace agrobot_emra_controller
{

struct World
{
  std::string name;
  int w{0}, h{0};
  double res{0.05}, ox{0.0}, oy{0.0};
  std::vector<uint8_t> cost;      // 0 free, 254 lethal, inflated values around obstacles
  std::vector<Vec2> plan;         // global plan, start -> goal (dense)
  Pose2 start;
  // moving cylinders (not in the costmap): present from t0 to t1, constant velocity
  struct Mover {double x0, y0, vx, vy, r, t0, t1;};
  std::vector<Mover> movers;

  void init(double x0, double y0, double x1, double y1)
  {
    ox = x0; oy = y0;
    w = static_cast<int>(std::round((x1 - x0) / res));
    h = static_cast<int>(std::round((y1 - y0) / res));
    cost.assign(static_cast<size_t>(w) * h, 0);
  }
  void box(double x0, double y0, double x1, double y1)
  {
    for (int j = 0; j < h; ++j) {
      for (int i = 0; i < w; ++i) {
        const double x = ox + (i + 0.5) * res, y = oy + (j + 0.5) * res;
        if (x >= x0 && x <= x1 && y >= y0 && y <= y1) {cost[static_cast<size_t>(j) * w + i] = 254;}
      }
    }
  }
  // Nav2-like inflation: 253 inside the inscribed radius, exponential decay to `radius`
  void inflate(double inscribed = 0.1525, double radius = 0.35, double scale = 3.0)
  {
    LocalGrid g;
    g.setCosts(w, h, res, ox, oy, cost.data());
    for (size_t k = 0; k < cost.size(); ++k) {
      if (cost[k] >= 254) {continue;}
      const double d = g.obst[k];
      if (d <= inscribed) {cost[k] = 253;}
      else if (d < radius) {cost[k] = static_cast<uint8_t>(252.0 * std::exp(-scale * (d - inscribed)));}
    }
  }
  void line(const std::vector<Vec2> & pts)
  {
    plan.clear();
    for (size_t i = 0; i + 1 < pts.size(); ++i) {
      const double len = std::hypot(pts[i + 1].x - pts[i].x, pts[i + 1].y - pts[i].y);
      const int n = std::max(1, static_cast<int>(len / 0.05));
      for (int k = 0; k < n; ++k) {
        const double t = static_cast<double>(k) / n;
        plan.push_back({pts[i].x + t * (pts[i + 1].x - pts[i].x), pts[i].y + t * (pts[i + 1].y - pts[i].y)});
      }
    }
    plan.push_back(pts.back());
  }
  // Cut the (win x win)-cell window centred on (cx, cy) out of the world.
  void window(double cx, double cy, int win, std::vector<uint8_t> & out, double & wox, double & woy) const
  {
    const int ix0 = static_cast<int>(std::round((cx - ox) / res)) - win / 2;
    const int iy0 = static_cast<int>(std::round((cy - oy) / res)) - win / 2;
    wox = ox + ix0 * res; woy = oy + iy0 * res;
    out.assign(static_cast<size_t>(win) * win, 0);
    for (int j = 0; j < win; ++j) {
      for (int i = 0; i < win; ++i) {
        const int wi = ix0 + i, wj = iy0 + j;
        if (wi >= 0 && wj >= 0 && wi < w && wj < h) {out[static_cast<size_t>(j) * win + i] = cost[static_cast<size_t>(wj) * w + wi];}
      }
    }
  }
  bool lethalAt(double x, double y) const
  {
    const int i = static_cast<int>(std::floor((x - ox) / res)), j = static_cast<int>(std::floor((y - oy) / res));
    return i < 0 || j < 0 || i >= w || j >= h || cost[static_cast<size_t>(j) * w + i] >= 254;
  }
};

inline World makeOpen()
{
  World s; s.name = "open";
  s.init(-2, -2, 8, 2); s.line({{-1.0, 0.0}, {6.0, 0.0}}); s.start = {-1.0, 0.0, 0.0}; s.inflate();
  return s;
}
// the global plan goes around a box that sits next to the straight line (as the planner would route it)
inline World makeBox()
{
  World s; s.name = "box_beside_path";
  s.init(-2, -2, 8, 2); s.box(2.0, -0.2, 2.4, 0.2);
  s.line({{-1.0, 0.0}, {1.2, 0.0}, {1.9, 0.5}, {2.5, 0.5}, {3.2, 0.0}, {6.0, 0.0}});
  s.start = {-1.0, 0.0, 0.0}; s.inflate();
  return s;
}
// STALE plan straight through the box: a short-horizon controller cannot pass it, but it must never hit it
inline World makeBoxStale()
{
  World s; s.name = "box_on_path";
  s.init(-2, -2, 8, 2); s.box(2.0, -0.2, 2.4, 0.2);
  s.line({{-1.0, 0.0}, {6.0, 0.0}}); s.start = {-1.0, 0.0, 0.0}; s.inflate();
  return s;
}
// chicane: three walls with offset gaps (1.1 m, 1.5 m, 1.1 m wide) across a 3 m wide hall
inline World makeCorridor()
{
  World s; s.name = "chicane";
  s.init(-2, -2.5, 10, 2.5);
  s.box(-2, 1.5, 10, 1.55); s.box(-2, -1.55, 10, -1.5);              // outer walls y = +-1.5
  s.box(1.95, -1.5, 2.05, 0.4);                                      // gap y in [0.4, 1.5]
  s.box(3.95, 0.0, 4.05, 1.5);                                       // gap y in [-1.5, 0.0]
  s.box(5.95, -1.5, 6.05, 0.4);                                      // gap y in [0.4, 1.5]
  s.line({{-1.0, 0.0}, {1.0, 0.95}, {2.6, 0.95}, {3.5, -0.75}, {4.6, -0.75}, {5.4, 0.95}, {6.6, 0.95}, {8.0, 0.0}});
  s.start = {-1.0, 0.0, 0.0}; s.inflate();
  return s;
}
// boxes scattered at least 0.5 m beside the plan
inline World makeClutter(unsigned seed = 3)
{
  World s; s.name = "clutter";
  s.init(-2, -3, 10, 3);
  std::mt19937 g(seed);
  std::uniform_real_distribution<double> ux(1.0, 7.5), uy(0.0, 1.6), us(0.2, 0.45), usg(0.0, 1.0);
  for (int k = 0; k < 14; ++k) {
    const double r = us(g), x = ux(g);
    const double y = (usg(g) < 0.5 ? -1.0 : 1.0) * (0.45 + 0.5 * r + uy(g));
    s.box(x - r / 2, y - r / 2, x + r / 2, y + r / 2);
  }
  s.line({{-1.0, 0.0}, {8.5, 0.0}}); s.start = {-1.0, 0.0, 0.0}; s.inflate();
  return s;
}

// a box next to the straight line, the plan bends tightly around its right side (where corner cutting hurts)
inline World makeBend()
{
  World s; s.name = "bend_round_box";
  s.init(-2, -2, 8, 2); s.box(2.0, -0.15, 2.6, 0.45);
  s.line({{-1.0, 0.0}, {1.0, 0.0}, {1.7, -0.52}, {2.9, -0.52}, {3.6, 0.0}, {6.0, 0.0}});
  s.start = {-1.0, 0.0, 0.0}; s.inflate();
  return s;
}

// A cylinder (0.35 m, 0.4 m/s) crosses a straight path at `angle_deg` to it and reaches the crossing point at the moment
// a robot driving max_v (0.26 m/s) from the start would: a collision course for a robot that does not react.
inline World makeCrossing(double angle_deg = 90.0, double side = 1.0)
{
  World s; s.name = "crossing_cylinder";
  s.init(-1, -4, 10, 4);
  s.line({{0.0, 0.0}, {8.0, 0.0}});
  s.start = {0.0, 0.0, 0.0};
  const double xc = 4.0, warn = 6.0, u = 0.4, a = angle_deg * M_PI / 180.0;
  const double t_meet = xc / 0.26 + 0.1;                  // + the short acceleration
  const double dx = -std::cos(a) * u, dy = -side * std::sin(a) * u;   // velocity
  s.movers.push_back({xc - dx * warn, -dy * warn, dx, dy, 0.175, t_meet - warn, t_meet + 3.0});
  return s;
}

struct RunStats
{
  std::string scenario;
  bool reached{false};
  int collisions{0};
  int steps{0};
  double sim_time_s{0.0};
  std::vector<double> total_ms;         // per cycle: window copy + EDTs + plan field + optimiser
  std::vector<double> opt_ms;           // optimiser only
  double mean_iterations{0.0};
  double warm_fraction{0.0};
  double min_clearance{1e9};
  double max_xtrack{0.0}, sum_xtrack{0.0};        // distance of the robot centre to the plan (m)
  int mover_hits{0};                              // control steps in contact with a moving cylinder
  double min_mover_gap{1e9};                      // footprint rectangle to cylinder (m)
};

// Gap between the robot rectangle (0.345 x 0.305) and a circle; <= 0 is contact.
inline double rectCircleGap(const Pose2 & r, double cx, double cy, double cr)
{
  const double dx = cx - r.x, dy = cy - r.y, c = std::cos(r.th), s = std::sin(r.th);
  const double lx = c * dx + s * dy, ly = -s * dx + c * dy;
  return std::hypot(std::max(std::abs(lx) - 0.1725, 0.0), std::max(std::abs(ly) - 0.1525, 0.0)) - cr;
}

inline double percentile(std::vector<double> v, double p)
{
  if (v.empty()) {return 0.0;}
  std::sort(v.begin(), v.end());
  const double k = p * (v.size() - 1);
  const size_t i = static_cast<size_t>(k);
  const double f = k - i;
  return i + 1 < v.size() ? v[i] * (1 - f) + v[i + 1] * f : v[i];
}

// Closed loop at `ctrl_hz`; the robot follows the commanded velocity exactly (the controller already
// respects acceleration limits). Stops at the goal or after `max_s` simulated seconds.
// `sense_movers`: the controller is told the moving cylinders (position, velocity, radius) as a perfect tracker would.
inline RunStats runClosedLoop(
  const World & world, const CoreParams & cp, double ctrl_hz = 20.0, double max_s = -1.0, bool sense_movers = false)
{
  RunStats rs;
  rs.scenario = world.name;
  ControllerCore core(cp);
  Pose2 r = world.start;
  double v = 0.0, w = 0.0;
  const double dt = 1.0 / ctrl_hz;
  const int win = 60;
  std::vector<uint8_t> buf;
  const Vec2 goal = world.plan.back();
  size_t idx = 0;
  double t = 0.0, iters = 0.0, warm = 0.0;
  const double rr = 0.5 * 0.305 + 0.03;
  if (max_s <= 0.0) {
    double len = 0.0;
    for (size_t i = 1; i < world.plan.size(); ++i) {len += std::hypot(world.plan[i].x - world.plan[i - 1].x, world.plan[i].y - world.plan[i - 1].y);}
    max_s = 2.0 * len / std::max(0.05, cp.max_v) + 5.0;      // twice the ideal time
  }
  for (int step = 0; t < max_s; ++step, t += dt) {
    if (std::hypot(goal.x - r.x, goal.y - r.y) < 0.2) {rs.reached = true; break;}
    const auto t0 = std::chrono::steady_clock::now();
    double wox, woy;
    world.window(r.x, r.y, win, buf, wox, woy);
    core.grid().setCosts(win, win, world.res, wox, woy, buf.data());
    double bd = 1e18;
    for (size_t i = idx; i < std::min(world.plan.size(), idx + 200); ++i) {
      const double d = std::hypot(world.plan[i].x - r.x, world.plan[i].y - r.y);
      if (d < bd) {bd = d; idx = i;}
    }
    std::vector<Vec2> local;
    double acc = 0.0, remaining = bd;
    for (size_t i = idx; i < world.plan.size(); ++i) {
      if (i > idx) {
        const double d = std::hypot(world.plan[i].x - world.plan[i - 1].x, world.plan[i].y - world.plan[i - 1].y);
        remaining += d;
        if (acc <= 3.0) {acc += d;}
      }
      if (acc <= 3.0) {local.push_back(world.plan[i]);}
    }
    if (local.size() < 2) {local.push_back(local.back());}
    double xt = 1e9;
    for (size_t i = 0; i + 1 < world.plan.size(); ++i) {
      const Vec2 & a = world.plan[i];
      const double dx = world.plan[i + 1].x - a.x, dy = world.plan[i + 1].y - a.y, l2 = dx * dx + dy * dy;
      const double u = l2 > 1e-12 ? std::clamp(((r.x - a.x) * dx + (r.y - a.y) * dy) / l2, 0.0, 1.0) : 0.0;
      xt = std::min(xt, std::hypot(a.x + u * dx - r.x, a.y + u * dy - r.y));
    }
    rs.max_xtrack = std::max(rs.max_xtrack, xt);
    rs.sum_xtrack += xt;
    core.setPlan(local);
    core.setRemainingDistance(remaining);
    std::vector<MovingObstacle> seen;
    for (const auto & m : world.movers) {
      if (t >= m.t0 && t <= m.t1 && sense_movers) {
        seen.push_back({m.x0 + m.vx * (t - m.t0), m.y0 + m.vy * (t - m.t0), m.vx, m.vy, m.r + 0.05});
      }
    }
    core.setMovingObstacles(seen);
    const CoreOutput o = core.compute(r, v, w, t);
    rs.total_ms.push_back(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
    rs.opt_ms.push_back(o.stats.compute_ms);
    iters += o.stats.iterations;
    warm += o.stats.warm_start ? 1.0 : 0.0;
    v = o.feasible || o.stats.violation < 0.02 ? o.v : 0.0;
    w = o.feasible || o.stats.violation < 0.02 ? o.w : 0.0;
    const double thm = r.th + 0.5 * w * dt;
    r.x += v * std::cos(thm) * dt; r.y += v * std::sin(thm) * dt; r.th += w * dt;
    for (const auto & m : world.movers) {
      if (t + dt < m.t0 || t + dt > m.t1) {continue;}
      const double g = rectCircleGap(r, m.x0 + m.vx * (t + dt - m.t0), m.y0 + m.vy * (t + dt - m.t0), m.r);
      rs.min_mover_gap = std::min(rs.min_mover_gap, g);
      if (g <= 0.0) {++rs.mover_hits;}
    }
    // ground truth collision test against the lethal cells with the three-circle footprint
    const double cxs[3] = {-0.06, 0.0, 0.06};
    for (double c : cxs) {
      const double px = r.x + c * std::cos(r.th), py = r.y + c * std::sin(r.th);
      double dmin = 1e9;
      for (double a = 0; a < 2 * M_PI; a += M_PI / 8) {                       // coarse ring probe
        for (double rad : {0.1, rr}) {
          if (world.lethalAt(px + rad * std::cos(a), py + rad * std::sin(a))) {dmin = std::min(dmin, rad);}
        }
      }
      if (world.lethalAt(px, py)) {++rs.collisions; break;}
      rs.min_clearance = std::min(rs.min_clearance, dmin);
    }
    ++rs.steps;
  }
  rs.sim_time_s = t;
  rs.mean_iterations = rs.steps ? iters / rs.steps : 0.0;
  rs.warm_fraction = rs.steps ? warm / rs.steps : 0.0;
  return rs;
}

}  // namespace agrobot_emra_controller
