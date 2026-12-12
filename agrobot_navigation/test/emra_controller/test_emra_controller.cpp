#include <array>
#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <fstream>

#include "agrobot_emra_controller/controller_core.hpp"
#include "agrobot_emra_controller/emra.hpp"
#include "agrobot_emra_controller/scenarios.hpp"

using namespace agrobot_emra_controller;

namespace
{
Evaluation sphere(const double * x, int d)
{
  Evaluation e;
  for (int j = 0; j < d; ++j) {e.cost += (x[j] - 0.5) * (x[j] - 0.5);}
  return e;
}
}  // namespace

TEST(Emra, SolvesSphere)
{
  Emra emra;
  EmraParams p;
  p.max_iterations = 200; p.stall_iterations = 1000; p.time_budget_s = 5.0; p.min_iterations = 200;
  double lb[8], ub[8];
  for (int j = 0; j < 8; ++j) {lb[j] = -5; ub[j] = 5;}
  const auto & r = emra.run([](const double * x) {return sphere(x, 8);}, 8, lb, ub, p, Seeds{});
  EXPECT_LT(r.eval.cost, 1.0);   // random search would stay above ~20; the mud-ring move is biased towards 0
}

TEST(Emra, DeterministicWithSeed)
{
  Emra a, b;
  EmraParams p;
  p.max_iterations = 30; p.min_iterations = 30; p.time_budget_s = 5.0;
  double lb[4] = {-1, -1, -1, -1}, ub[4] = {1, 1, 1, 1};
  const auto ra = a.run([](const double * x) {return sphere(x, 4);}, 4, lb, ub, p, Seeds{});
  const auto rb = b.run([](const double * x) {return sphere(x, 4);}, 4, lb, ub, p, Seeds{});
  EXPECT_DOUBLE_EQ(ra.eval.cost, rb.eval.cost);
  EXPECT_EQ(ra.iterations, rb.iterations);
}

TEST(Emra, SeedIsNeverWorsened)
{
  Emra emra;
  EmraParams p;
  double lb[4] = {-1, -1, -1, -1}, ub[4] = {1, 1, 1, 1};
  Seeds s;
  Vec v{}; v[0] = 0.5; v[1] = 0.5; v[2] = 0.5; v[3] = 0.5;      // the optimum
  s.add(v);
  const auto & r = emra.run([](const double * x) {return sphere(x, 4);}, 4, lb, ub, p, s);
  EXPECT_LE(r.eval.cost, 1e-12);
}

TEST(Emra, DebRulesPreferFeasible)
{
  Emra emra;
  EmraParams p;
  p.time_budget_s = 1.0;
  double lb[2] = {-2, -2}, ub[2] = {2, 2};
  // minimise x0 subject to x0 >= 1 (violation = 1 - x0): the optimum is the boundary
  const auto & r = emra.run([](const double * x) {
      Evaluation e; e.cost = x[0]; e.violation = std::max(0.0, 1.0 - x[0]); return e;
    }, 2, lb, ub, p, Seeds{});
  EXPECT_LE(r.eval.violation, 1e-9);
  EXPECT_LT(r.eval.cost, 1.3);
}

TEST(Emra, RespectsTimeBudget)
{
  Emra emra;
  EmraParams p;
  p.time_budget_s = 0.005; p.max_iterations = 100000; p.stall_iterations = 100000;
  double lb[4] = {-1, -1, -1, -1}, ub[4] = {1, 1, 1, 1};
  const auto t0 = std::chrono::steady_clock::now();
  emra.run([](const double * x) {
      volatile double s = 0; for (int i = 0; i < 2000; ++i) {s = s + std::sin(x[0] + i);} return Evaluation{s, 0.0};
    }, 4, lb, ub, p, Seeds{});
  const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  EXPECT_LT(ms, 20.0);
}

TEST(LocalGrid, DistanceFields)
{
  LocalGrid g;
  std::vector<uint8_t> c(60 * 60, 0);
  c[30 * 60 + 30] = 254;
  g.setCosts(60, 60, 0.05, -1.5, -1.5, c.data());
  // cell (30,30) centre = (0.025, 0.025)
  EXPECT_NEAR(g.obstacleDist(0.025 + 0.5, 0.025), 0.5, 0.03);
  EXPECT_NEAR(g.obstacleDist(0.025 + 0.3, 0.025 + 0.4), 0.5, 0.03);
  EXPECT_LT(g.obstacleDist(5.0, 5.0), 0.0);                       // outside the window
  g.setPlan({{-1.0, 0.0}, {1.0, 0.0}});
  EXPECT_NEAR(g.pathDist(0.0, 0.3), 0.3, 0.05);
}

TEST(Core, DrivesForwardInFreeSpace)
{
  CoreParams cp;
  cp.emra.time_budget_s = 0.1;
  const World w = makeOpen();
  const RunStats s = runClosedLoop(w, cp);
  EXPECT_TRUE(s.reached);
  EXPECT_EQ(s.collisions, 0);
  EXPECT_GT(s.warm_fraction, 0.9);
}

TEST(Core, GoesAroundABoxOnThePath)
{
  CoreParams cp;
  cp.emra.time_budget_s = 0.1;
  const RunStats s = runClosedLoop(makeBox(), cp);
  EXPECT_TRUE(s.reached);
  EXPECT_EQ(s.collisions, 0);
}

TEST(Core, FollowsATightBendWithoutCuttingIt)
{
  for (double vmax : {0.26, 0.5}) {
    CoreParams cp;
    cp.max_v = vmax;
    cp.max_w = vmax > 0.3 ? 1.5 : 1.0;
    cp.emra.time_budget_s = 0.02;
    const RunStats s = runClosedLoop(makeBend(), cp);
    EXPECT_TRUE(s.reached) << vmax;
    EXPECT_EQ(s.collisions, 0) << vmax;
    EXPECT_LT(s.max_xtrack, 0.10) << vmax;
  }
}

TEST(Core, NeverHitsABoxOnAStalePlan)
{
  CoreParams cp;
  cp.emra.time_budget_s = 0.1;
  const RunStats s = runClosedLoop(makeBoxStale(), cp, 20.0, 25.0);
  EXPECT_EQ(s.collisions, 0);
}

TEST(Core, DrivesAChicaneAndClutter)
{
  CoreParams cp;
  cp.emra.time_budget_s = 0.1;
  for (const World & w : {makeCorridor(), makeClutter(3)}) {
    const RunStats s = runClosedLoop(w, cp);
    EXPECT_TRUE(s.reached) << w.name;
    EXPECT_EQ(s.collisions, 0) << w.name;
  }
}

TEST(Core, StaysInsideTheTimeBudgetAt20Hz)
{
  CoreParams cp;                                    // default 20 ms budget
  const RunStats s = runClosedLoop(makeClutter(11), cp);
  EXPECT_LT(percentile(s.total_ms, 0.99), 40.0);
}

// Real local costmap taken from the Pi on 2026-12-01 (open room, thin obstacles -> isolated inflated blobs; the robot
// stood 0.19 m from a lethal cell). The first EMRA controller version output exactly (0, 0) for most headings here.
TEST(Core, DoesNotDeadlockInTheRealRoomCostmap)
{
  std::vector<uint8_t> c(3600);
  std::ifstream f(std::string(TEST_DATA_DIR) + "/pi_room_blobs_local_costmap.bin", std::ios::binary);
  ASSERT_TRUE(f.good());
  f.read(reinterpret_cast<char *>(c.data()), 3600);
  const double rx = 1.688, ry = -3.566;
  for (int k = 0; k < 8; ++k) {
    const double th = k * M_PI / 4;
    CoreParams cp;
    cp.emra.time_budget_s = 0.05;
    ControllerCore core(cp);
    core.grid().setCosts(60, 60, 0.05, 0.25, -5.05, c.data());
    std::vector<Vec2> plan;
    for (int i = 0; i <= 30; ++i) {plan.push_back({rx + 0.05 * i * std::cos(th), ry + 0.05 * i * std::sin(th)});}
    core.setPlan(plan);
    core.setRemainingDistance(3.0);
    // closed loop for 1 s on the frozen costmap: the robot must actually move (drive or turn), never freeze
    Pose2 r{rx, ry, th};
    double v = 0.0, w = 0.0, moved = 0.0, turned = 0.0;
    for (int c = 0; c < 20; ++c) {
      const CoreOutput o = core.compute(r, v, w, 0.05 * c);
      EXPECT_TRUE(o.feasible || o.stats.violation < 0.02) << "heading " << k * 45 << " cycle " << c;
      v = o.v; w = o.w;
      r.x += v * std::cos(r.th) * 0.05; r.y += v * std::sin(r.th) * 0.05; r.th += w * 0.05;
      moved += std::abs(v) * 0.05; turned += std::abs(w) * 0.05;
    }
    EXPECT_TRUE(moved > 0.03 || turned > 0.15) << "stuck at heading " << k * 45 << ": moved " << moved << " m, turned " << turned << " rad";
  }
}

// Escape mode: the robot starts INSIDE the collision envelope (a wall 12 cm beside it). It must leave on a gentle
// trajectory that still heads for the goal (no reverse, no stop) and then reach the goal without touching anything.
TEST(Core, EscapesFromAPenetratingStartTowardsTheGoal)
{
  World w;
  w.name = "escape_side_wall";
  w.init(-2, -2, 8, 2);
  w.box(-2, -0.19, 8, -0.12);      // lethal cell centres 15.5 cm from the robot axis (start y = 0.03): just inside the envelope
  w.line({{-1.0, 0.03}, {6.0, 0.03}});
  w.start = {-1.0, 0.03, 0.0};
  w.inflate();
  CoreParams cp;
  cp.emra.time_budget_s = 0.05;
  ControllerCore core(cp);
  core.grid().setCosts(w.w, w.h, w.res, w.ox, w.oy, w.cost.data());
  core.setPlan(w.plan);
  core.setRemainingDistance(7.0);
  const CoreOutput o = core.compute(w.start, 0.0, 0.0, 0.0);
  EXPECT_TRUE(o.stats.escape);
  EXPECT_GT(o.stats.start_pen, 0.005);
  EXPECT_TRUE(o.feasible);
  EXPECT_GT(o.v, 0.0);                     // towards the goal, not backwards
  EXPECT_LE(o.v, cp.escape_speed + 1e-9);  // gentle
  const RunStats s = runClosedLoop(w, cp);
  EXPECT_TRUE(s.reached);
  EXPECT_EQ(s.collisions, 0);
}

// Facing an obstacle 10 cm too close: any exit is allowed (arc or short reverse) but the output must not be zero.
TEST(Core, EscapesFromAnObstacleRightAhead)
{
  World w;
  w.name = "escape_front";
  w.init(-2, -2, 8, 2);
  w.box(-0.80, -0.5, -0.5, 0.5);
  w.line({{-1.0, 0.0}, {-1.0, 0.0}, {-0.9, 0.9}, {0.2, 0.9}, {1.0, 0.0}, {6.0, 0.0}});
  w.start = {-1.0, 0.0, 0.0};
  w.inflate();
  CoreParams cp;
  cp.emra.time_budget_s = 0.05;
  ControllerCore core(cp);
  core.grid().setCosts(w.w, w.h, w.res, w.ox, w.oy, w.cost.data());
  core.setPlan(w.plan);
  core.setRemainingDistance(9.0);
  const CoreOutput o = core.compute(w.start, 0.0, 0.0, 0.0);
  EXPECT_TRUE(o.stats.escape);
  EXPECT_TRUE(o.feasible);
  EXPECT_TRUE(std::abs(o.v) > 0.01 || std::abs(o.w) > 0.05) << "v=" << o.v << " w=" << o.w;
}

TEST(Core, FinalAlignmentDoesNotFlipAtOneThreshold)
{
  EXPECT_FALSE(finalAlignment(false, 0.22, 0.15, 1.0, 0.25));   // path left not yet within 0.2
  EXPECT_TRUE(finalAlignment(false, 0.19, 0.19, 3.0, 0.25));
  EXPECT_TRUE(finalAlignment(true, 0.40, 0.23, 1.0, 0.25));     // long way along an old path, goal still close
  EXPECT_TRUE(finalAlignment(true, 0.40, 0.33, 1.0, 0.25));     // drifted out while turning: finish the turn
  EXPECT_FALSE(finalAlignment(true, 0.40, 0.33, 0.0, 0.25));    // heading done but still outside: drive back
  EXPECT_FALSE(finalAlignment(true, 0.50, 0.40, 1.0, 0.25));    // far off: drive back
}

// ---- moving obstacles ----
TEST(Dynamic, TheCrossingIsACollisionCourseWithoutPrediction)
{
  const RunStats rs = runClosedLoop(makeCrossing(), CoreParams(), 20.0, 60.0, false);
  EXPECT_GT(rs.mover_hits, 0);
}

TEST(Dynamic, PredictionAvoidsACrossingCylinder)
{
  for (double angle : {60.0, 90.0, 120.0}) {
    for (double side : {1.0, -1.0}) {
      const RunStats rs = runClosedLoop(makeCrossing(angle, side), CoreParams(), 20.0, 60.0, true);
      EXPECT_EQ(rs.mover_hits, 0) << "angle " << angle << " side " << side << " gap " << rs.min_mover_gap;
      EXPECT_TRUE(rs.reached) << "angle " << angle << " side " << side;
      EXPECT_EQ(rs.collisions, 0);
      EXPECT_LT(rs.sim_time_s, 8.0 / 0.26 + 10.0);           // at most ~10 s lost waiting
    }
  }
}

TEST(Dynamic, NoMovingObstaclesMeansNoChange)
{
  World w = makeBend();
  const RunStats a = runClosedLoop(w, CoreParams(), 20.0, -1.0, false);
  const RunStats b = runClosedLoop(w, CoreParams(), 20.0, -1.0, true);   // nothing to sense
  EXPECT_EQ(a.steps, b.steps);
  EXPECT_DOUBLE_EQ(a.max_xtrack, b.max_xtrack);
}

namespace
{
// Ideal scan from `s` of a static wall segment, a small static box and a cylinder.
std::vector<Vec2> fakeScan(const Vec2 & s, const Vec2 & cyl, double r)
{
  std::vector<Vec2> pts;
  for (int i = 0; i < 720; ++i) {
    const double a = -M_PI + i * M_PI / 360.0, dx = std::cos(a), dy = std::sin(a);
    double best = 1e9;
    if (std::abs(dy) > 1e-9) {                                   // wall y = 2.0, x in [-3, 6]
      const double t = (2.0 - s.y) / dy, x = s.x + t * dx;
      if (t > 0 && x > -3 && x < 6) {best = t;}
    }
    for (const auto & c : {std::array<double, 3>{cyl.x, cyl.y, r}, std::array<double, 3>{1.0, -1.0, 0.08}}) {
      const double ox = s.x - c[0], oy = s.y - c[1], b = ox * dx + oy * dy, disc = b * b - (ox * ox + oy * oy - c[2] * c[2]);
      if (disc >= 0) {const double t = -b - std::sqrt(disc); if (t > 0) {best = std::min(best, t);}}
    }
    pts.push_back(best < 8.0 ? Vec2{s.x + best * dx, s.y + best * dy} : Vec2{NAN, NAN});
  }
  return pts;
}
}  // namespace

TEST(Dynamic, TrackerFindsOnlyTheMovingCylinder)
{
  DynamicTracker tr;
  std::mt19937 rng(3);
  std::normal_distribution<double> noise(0.0, 0.01);
  for (int k = 0; k <= 20; ++k) {                                 // 2 s at 10 Hz, the robot itself drives +x at 0.26
    const double t = 0.1 * k;
    const Vec2 s{0.26 * t, 0.0}, cyl{2.0 + 0.0 * t, -1.5 + 0.4 * t};
    auto pts = fakeScan(s, cyl, 0.175);
    for (auto & p : pts) {if (std::isfinite(p.x)) {p.x += noise(rng); p.y += noise(rng);}}
    tr.update(t, pts, s);
  }
  const auto obs = tr.obstacles(2.0);
  ASSERT_EQ(obs.size(), 1u);
  EXPECT_NEAR(obs[0].vx, 0.0, 0.06);
  EXPECT_NEAR(obs[0].vy, 0.4, 0.06);
  EXPECT_NEAR(obs[0].x, 2.0, 0.08);
  EXPECT_NEAR(obs[0].y, -0.7, 0.08);
  EXPECT_GT(obs[0].r, 0.12);
  EXPECT_LT(obs[0].r, 0.35);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}

TEST(MinDriveSpeed, RaisesSlowDrivingButNeverAStopATurnOrAPause)
{
  auto run = [](double v, double w, double cap) {
      applyMinDriveSpeed(v, w, 0.1, cap, 1.0);
      return std::array<double, 2>{v, w};
    };
  EXPECT_NEAR(run(0.025, 0.06, 0.2)[0], 0.1, 1e-9);       // slow drive: raised ...
  EXPECT_NEAR(run(0.025, 0.06, 0.2)[1], 0.24, 1e-9);      // ... on the same arc
  EXPECT_EQ(run(0.0, 0.3, 0.2)[0], 0.0);                  // turning on the spot
  EXPECT_EQ(run(0.0, 0.3, 0.2)[1], 0.3);
  EXPECT_EQ(run(0.04, 0.05, 0.001)[0], 0.0);              // paused by the scanner's speed limit: full stop
  EXPECT_EQ(run(0.04, 0.05, 0.001)[1], 0.0);
  double v0 = 0.04, w0 = 0.05;                           // the pause also stops when there is no minimum speed (sim)
  applyMinDriveSpeed(v0, w0, 0.0, 0.001, 1.0);
  EXPECT_EQ(v0, 0.0);
  EXPECT_EQ(w0, 0.0);
  EXPECT_EQ(run(0.03, 0.0, 0.07)[0], 0.03);               // a real limit below the minimum is respected
  EXPECT_EQ(run(-0.05, 0.0, 0.2)[0], -0.05);              // reversing
  EXPECT_EQ(run(0.15, 0.1, 0.2)[0], 0.15);                // already fast enough
  const auto sharp = run(0.02, 0.8, 0.2);                 // sharp turn: capped by the turn rate, same arc
  EXPECT_NEAR(sharp[1], 1.0, 1e-9);
  EXPECT_NEAR(sharp[0] / sharp[1], 0.02 / 0.8, 1e-9);
}
