#include <gtest/gtest.h>

#include <cmath>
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

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
