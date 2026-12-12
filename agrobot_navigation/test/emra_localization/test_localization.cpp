#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>
#include <fstream>
#include <random>
#include <string>

#include "agrobot_emra_localization/localization_core.hpp"
#include "agrobot_emra_localization/map_io.hpp"

using namespace agrobot_emra_localization;

namespace
{
const Pose2 kLidar{0.1, 0.0, 0.0};      // lidar_link in base_footprint (URDF)

LikelihoodField fieldOf(const OccMap & m)
{
  LikelihoodField f;
  f.build(m.w, m.h, m.res, m.ox, m.oy, m.data.data());
  return f;
}

ScanPoints sim(const LikelihoodField & f, const Pose2 & p, int beams = 1080, double noise = 0.0, unsigned seed = 1)
{
  std::vector<float> r = simulateScan(f, p, kLidar, beams, -M_PI, 2 * M_PI / beams, 8.0);
  std::mt19937 g(seed);
  std::normal_distribution<float> n(0.0f, static_cast<float>(noise));
  for (float & v : r) {if (std::isfinite(v)) {v += n(g);}}
  return makeScanPoints(r.data(), beams, -M_PI, 2 * M_PI / beams, 0.15, 8.0, kLidar, 180);
}

double angDiff(double a, double b) {return std::abs(wrapAngle(a - b));}
}  // namespace

TEST(Field, RejectsABadMapOrSigma)
{
  const int8_t cell = 0;
  LikelihoodField f;
  EXPECT_THROW(f.build(0, 5, 0.05, 0, 0, &cell, 0.1, 0.5), std::invalid_argument);
  EXPECT_THROW(f.build(5, 5, 0.0, 0, 0, &cell, 0.1, 0.5), std::invalid_argument);
  EXPECT_THROW(f.build(5, 5, 0.05, 0, 0, &cell, 0.0, 0.5), std::invalid_argument);
}

TEST(Pose, ComposeInverse)
{
  const Pose2 a{1.0, 2.0, 0.7}, b{-0.3, 0.5, -1.2};
  const Pose2 c = between(a, compose(a, b));
  EXPECT_NEAR(c.x, b.x, 1e-9); EXPECT_NEAR(c.y, b.y, 1e-9); EXPECT_NEAR(c.th, b.th, 1e-9);
}

// The real room map + a real /scan from the Pi (2026-12-01); AMCL's estimate at that moment was (2.25, -3.46, -96 deg).
TEST(Global, FindsThePoseInTheRealRoomFromOneScan)
{
  OccMap m;
  ASSERT_TRUE(loadPgmMap(std::string(TEST_DATA_DIR) + "/room_map.pgm", 0.05, -4.562791, -7.721363, m));
  const LikelihoodField f = fieldOf(m);
  std::ifstream in(std::string(TEST_DATA_DIR) + "/room_scan.txt");
  double amin, ainc;
  int n;
  in >> amin >> ainc >> n;
  std::vector<float> r(n);
  for (int i = 0; i < n; ++i) {std::string t; in >> t; r[i] = t == "inf" ? INFINITY : std::stof(t);}
  Pose2 amcl;
  in >> amcl.x >> amcl.y >> amcl.th;
  const ScanPoints s = makeScanPoints(r.data(), n, amin, ainc, 0.15, 8.0, kLidar, 180);
  const GlobalResult g = globalSearch(f, s, GlobalParams{});
  ASSERT_FALSE(g.candidates.empty());
  const Pose2 b = g.candidates.front().pose;
  printf("room: best (%.3f, %.3f, %.1f deg) score %.3f ratio %.2f, %d evals, %.0f ms; AMCL (%.3f, %.3f, %.1f deg)\n",
    b.x, b.y, b.th * 180 / M_PI, g.candidates.front().score, g.ratio, g.evaluations, g.elapsed_s * 1e3,
    amcl.x, amcl.y, amcl.th * 180 / M_PI);
  EXPECT_TRUE(g.ok);
  EXPECT_LT(std::hypot(b.x - amcl.x, b.y - amcl.y), 0.25);
  EXPECT_LT(angDiff(b.th, amcl.th), 10 * M_PI / 180);
}

// An empty rectangle is 180-degree symmetric: one scan cannot tell the two poses apart -> must report ambiguous.
TEST(Global, ReportsAmbiguityInASymmetricRoom)
{
  const LikelihoodField f = fieldOf(boxMap(6.0, 4.0, {}));
  const GlobalResult g = globalSearch(f, sim(f, Pose2{2.2, 1.4, 0.5}), GlobalParams{});
  EXPECT_FALSE(g.ok);
  EXPECT_TRUE(g.ambiguous);
}

TEST(Global, FindsThePoseInAnAsymmetricRoom)
{
  const LikelihoodField f = fieldOf(boxMap(7.0, 5.0, {{{1.0, 3.5, 1.6, 4.2}}, {{4.5, 0.0, 5.0, 1.6}}, {{5.8, 3.0, 7.0, 3.3}}}));
  for (const Pose2 & truth : {Pose2{2.5, 1.5, 0.3}, Pose2{6.0, 4.2, -2.0}, Pose2{3.2, 3.0, 2.8}}) {
    const GlobalResult g = globalSearch(f, sim(f, truth, 1080, 0.01), GlobalParams{});
    ASSERT_FALSE(g.candidates.empty());
    const Pose2 b = g.candidates.front().pose;
    EXPECT_TRUE(g.ok) << "ratio " << g.ratio;
    EXPECT_LT(std::hypot(b.x - truth.x, b.y - truth.y), 0.05);
    EXPECT_LT(angDiff(b.th, truth.th), 2 * M_PI / 180);
  }
}

// Tracking: odometry with 5 % scale error + heading drift, scan matching with an odometry prior keeps the pose.
TEST(Track, FollowsATrajectoryWithDriftingOdometry)
{
  const LikelihoodField f = fieldOf(boxMap(7.0, 5.0, {{{1.0, 3.5, 1.6, 4.2}}, {{4.5, 0.0, 5.0, 1.6}}, {{5.8, 3.0, 7.0, 3.3}}}));
  Pose2 truth{1.0, 1.0, 0.0}, est = truth, odom{0, 0, 0}, odom_prev{0, 0, 0};
  double max_err = 0.0, max_th = 0.0;
  std::mt19937 g(5);
  std::normal_distribution<double> n(0.0, 1.0);
  for (int k = 0; k < 160; ++k) {
    const double v = 0.05, w = (k < 60) ? 0.0 : (k < 90 ? 0.05 : -0.02);   // ~0.25 m/s at 5 Hz
    const Pose2 step{v, 0.0, w};
    truth = compose(truth, step);
    odom = compose(odom, Pose2{v * 1.05 + 0.002 * n(g), 0.0, w + 0.004 + 0.002 * n(g)});
    const Pose2 pred = compose(est, between(odom_prev, odom));
    odom_prev = odom;
    LocalParams lp;
    lp.seed = 1 + k;
    const LocalResult r = refine(f, sim(f, truth, 1080, 0.01, 10 + k), pred, lp, true);
    est = r.pose;
    max_err = std::max(max_err, std::hypot(est.x - truth.x, est.y - truth.y));
    max_th = std::max(max_th, angDiff(est.th, truth.th));
  }
  printf("tracking: max position error %.3f m, max heading error %.2f deg\n", max_err, max_th * 180 / M_PI);
  EXPECT_LT(max_err, 0.08);
  EXPECT_LT(max_th, 3 * M_PI / 180);
}

// ---------------------------------------------------------------- kidnap detection
TEST(Loss, DefaultRuleNeedsWeakMatchesInARow)
{
  LossDetector d;                                           // adaptive off: 0.20 and 15 in a row, as before
  d.reset(0.9);
  for (int k = 0; k < 40; ++k) {EXPECT_FALSE(d.update(0.30, true).weak);}       // a kidnapped score passes
  for (int k = 0; k < 14; ++k) {EXPECT_FALSE(d.update(0.10, true).lost);}
  EXPECT_FALSE(d.update(0.50, true).lost);                                       // one good score resets
  for (int k = 0; k < 14; ++k) {EXPECT_FALSE(d.update(0.10, true).lost);}
  EXPECT_TRUE(d.update(0.10, true).lost);
}

TEST(Loss, AdaptiveThresholdFollowsTheNormalScore)
{
  LossParams p;
  p.adaptive = true;
  LossDetector d(p);
  d.reset(0.94);                                            // clean simulated arena
  EXPECT_NEAR(d.threshold(), 0.611, 1e-3);
  d.reset(0.69);                                            // the real room scan scores this when RIGHT
  EXPECT_NEAR(d.threshold(), 0.4485, 1e-3);
  for (int k = 0; k < 200; ++k) {EXPECT_FALSE(d.update(0.62 + 0.1 * std::sin(k * 0.3), true).weak);}
  d.reset(0.3);
  EXPECT_NEAR(d.threshold(), 0.35, 1e-9);                   // floor
  d.reset(0.94);
  for (int k = 0; k < 100; ++k) {d.update(0.80, true);}     // a slowly poorer environment lowers the reference
  EXPECT_NEAR(d.reference(), 0.80, 0.01);
  const double ref = d.reference();
  d.update(0.2, true);
  EXPECT_DOUBLE_EQ(d.reference(), ref);                     // weak scores never move it
}

TEST(Loss, FiveOfEightTriggersAndOneLuckyScoreDoesNotReset)
{
  LossParams p;
  p.adaptive = true;
  LossDetector d(p);
  d.reset(0.94);
  const double s[] = {0.3, 0.3, 0.9, 0.3, 0.3, 0.3};         // fifth weak update at the sixth sample
  for (int k = 0; k < 5; ++k) {EXPECT_FALSE(d.update(s[k], true).lost) << k;}
  EXPECT_TRUE(d.update(s[5], true).lost);
  d.reset(0.94);                                             // reset clears the evidence
  EXPECT_FALSE(d.update(0.3, true).lost);
  for (int k = 0; k < 100; ++k) {EXPECT_FALSE(d.update(k % 2 ? 0.3 : 0.9, true).lost);}     // 4 of 8 is not enough
  d.reset(0.94);
  LossDetector::Verdict v;
  for (int k = 0; k < 5; ++k) {v = d.update(0.9, false);}    // outside the gate counts as weak
  EXPECT_TRUE(v.lost);
}

// Drive with the real tracker, teleport the robot, and see which rule notices.
TEST(Loss, NoticesAKidnapDuringTracking)
{
  const LikelihoodField f = fieldOf(boxMap(7.0, 5.0, {{{1.0, 3.5, 1.6, 4.2}}, {{4.5, 0.0, 5.0, 1.6}}, {{5.8, 3.0, 7.0, 3.3}}}));
  const Pose2 jumps[] = {{5.6, 4.2, 2.4}, {1.2, 1.0, -2.0}, {3.2, 4.0, 3.0}, {6.2, 1.0, 1.0}};
  int adaptive_found = 0;
  for (const Pose2 & jump : jumps) {
    LossParams ap;
    ap.adaptive = true;
    LossDetector adaptive(ap);
    Pose2 truth{2.0, 2.0, 0.3}, est = truth;
    int detected_at = -1;
    for (int k = 0; k < 60; ++k) {
      const Pose2 step{0.02, 0.0, 0.01};
      truth = compose(truth, step);
      if (k == 30) {truth = jump;}                           // kidnapped
      LocalParams lp;
      lp.seed = 1 + k;
      lp.time_budget_s = 1.0;
      const ScanPoints s = sim(f, truth, 360, 0.01, 100 + k);
      const Pose2 pred = compose(est, step);
      const LocalResult r = refine(f, s, pred, lp, true);
      if (k == 0) {adaptive.reset(r.score);}
      const bool in_gate = std::hypot(r.pose.x - pred.x, r.pose.y - pred.y) <= 0.3 && angDiff(r.pose.th, pred.th) <= 0.35;
      const auto v = adaptive.update(r.score, in_gate);
      est = v.weak ? pred : r.pose;
      if (k < 30) {EXPECT_FALSE(v.weak) << "false alarm at update " << k << " score " << r.score;}
      if (v.lost && detected_at < 0) {detected_at = k;}
    }
    if (detected_at >= 30 && detected_at <= 40) {++adaptive_found;}
  }
  EXPECT_EQ(adaptive_found, 4);
}

// A scan taken while turning (0.25 rad over the sweep, beams measured last index first like sllidar_ros2) fits the map
// at the scan-start pose only after de-skew with the right beam order.
TEST(Scan, DeskewUndoesTheTurnDuringTheSweep)
{
  const LikelihoodField f = fieldOf(boxMap(7.0, 5.0, {{{1.0, 3.5, 1.6, 4.2}}, {{4.5, 0.0, 5.0, 1.6}}, {{5.8, 3.0, 7.0, 3.3}}}));
  const Pose2 start{3.0, 2.4, 0.4}, motion{0.03, 0.0, 0.25};
  const int n = 360;
  const double amin = -M_PI, ainc = 2 * M_PI / n;
  std::vector<float> r(n);
  for (int i = 0; i < n; ++i) {
    const double frac = 1.0 - static_cast<double>(i) / (n - 1);          // time order reversed
    const Pose2 at = compose(start, Pose2{frac * motion.x, frac * motion.y, frac * motion.th});
    r[i] = simulateScan(f, at, kLidar, n, amin, ainc, 8.0)[i];
  }
  const double raw = f.score(start, makeScanPoints(r.data(), n, amin, ainc, 0.15, 8.0, kLidar, 180));
  const double right = f.score(start, makeScanPoints(r.data(), n, amin, ainc, 0.15, 8.0, kLidar, 180, motion, true));
  const double wrong = f.score(start, makeScanPoints(r.data(), n, amin, ainc, 0.15, 8.0, kLidar, 180, motion, false));
  printf("deskew: raw %.3f, right order %.3f, wrong order %.3f\n", raw, right, wrong);
  EXPECT_GT(right, 0.95);
  EXPECT_GT(right, raw + 0.1);
  EXPECT_LT(wrong, right);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
