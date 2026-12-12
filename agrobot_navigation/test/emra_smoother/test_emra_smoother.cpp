#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>
#include <vector>

#include "agrobot_emra_smoother/bspline.hpp"
#include "agrobot_emra_smoother/path_validator.hpp"
#include "agrobot_emra_smoother/smooth_core.hpp"

using namespace agrobot_emra_smoother;

namespace
{
// 8 x 6 m room with an L-shaped wall: a 2 m wide corridor going east then north
GridView lRoom()
{
  GridView g;
  const double res = 0.05;
  g.init(160, 120, res, 0.0, 0.0, false);
  for (int j = 0; j < g.h; ++j) {
    for (int i = 0; i < g.w; ++i) {
      const double x = (i + 0.5) * res, y = (j + 0.5) * res;
      const bool wall = x < 0.1 || y < 0.1 || x > 7.9 || y > 5.9 || (x < 5.5 && y > 2.2);
      g.cost[g.idx(i, j)] = wall ? 254 : 0;
    }
  }
  g.computeEdt();
  g.computeVoronoiField(0.23, 1.0, 0.3);
  return g;
}

// grid-planner-like path: 8-connected staircase that cuts the inner corner close to the wall
std::vector<Vec2> staircase()
{
  std::vector<Vec2> p;
  for (double x = 0.8; x <= 5.85; x += 0.05) {p.push_back({x, 0.9});}
  double x = 5.85, y = 0.9;
  while (y < 2.6) {x += 0.05; y += 0.05; p.push_back({x, y});}
  for (; y <= 5.2; y += 0.05) {p.push_back({x, y});}
  return p;
}

double bending(const std::vector<Vec2> & d)
{
  double b = 0.0;
  for (size_t i = 1; i + 1 < d.size(); ++i) {
    const double h1 = std::atan2(d[i].y - d[i - 1].y, d[i].x - d[i - 1].x);
    const double h2 = std::atan2(d[i + 1].y - d[i].y, d[i + 1].x - d[i].x);
    double t = h2 - h1;
    while (t > M_PI) {t -= 2 * M_PI;}
    while (t < -M_PI) {t += 2 * M_PI;}
    b += t * t;
  }
  return b;
}
}  // namespace

TEST(BSpline, RejectsSizesTheOptimiserCannotHold)
{
  using agrobot_emra_smoother::BSplineBasis;
  EXPECT_THROW(BSplineBasis(3, 10), std::invalid_argument);
  EXPECT_THROW(BSplineBasis(41, 10), std::invalid_argument);
  EXPECT_THROW(BSplineBasis(10, 1), std::invalid_argument);
  EXPECT_NO_THROW(BSplineBasis(10, 50));
}

TEST(Smoother, MakesAGridPathSmoothAndKeepsItValid)
{
  const GridView g = lRoom();
  const std::vector<Vec2> in = staircase();
  SmoothParams p;
  p.emra.max_time_s = 2.0;
  p.emra.seed = 1;
  const SmoothResult r = smoothPath(g, in, p, []() {return false;});
  const PathValidator v(g, p.safe_radius, p.escape_dist, in.front());
  printf("source %s, input valid %d, score %.3f -> %.3f, length %.2f -> %.2f m, min clearance %.3f m, %d it, %.0f ms\n",
    r.source.c_str(), r.input_valid, r.input_score, r.output_score, r.input_length, r.output_length, r.min_clearance,
    r.iterations, r.total_time_s * 1e3);
  EXPECT_TRUE(r.changed);
  EXPECT_TRUE(v.checkPolyline(r.path).ok);
  EXPECT_LT(r.output_score, r.input_score);
  EXPECT_LT(bending(r.path), bending(densify(in, 0.05)));
  EXPECT_NEAR(r.path.front().x, in.front().x, 1e-9);
  EXPECT_NEAR(r.path.back().y, in.back().y, 1e-9);
}

TEST(Smoother, NeverReturnsAnInvalidReplacement)
{
  // a corridor too narrow for safe_radius everywhere: no candidate can validate -> the input comes back unchanged
  GridView g;
  g.init(120, 40, 0.05, 0.0, 0.0, false);
  for (int j = 0; j < g.h; ++j) {
    for (int i = 0; i < g.w; ++i) {
      const double y = (j + 0.5) * 0.05;
      g.cost[g.idx(i, j)] = (y < 0.8 || y > 1.2) ? 254 : 0;
    }
  }
  g.computeEdt();
  g.computeVoronoiField(0.23, 1.0, 0.3);
  std::vector<Vec2> in;
  for (double x = 0.5; x <= 5.5; x += 0.05) {in.push_back({x, 1.0});}
  SmoothParams p;
  p.emra.max_time_s = 0.3;
  const SmoothResult r = smoothPath(g, in, p, []() {return false;});
  EXPECT_FALSE(r.input_valid);
  EXPECT_FALSE(r.changed);
  EXPECT_EQ(r.path.size(), in.size());
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
