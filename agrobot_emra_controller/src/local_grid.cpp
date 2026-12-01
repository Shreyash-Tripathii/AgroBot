#include "agrobot_emra_controller/local_grid.hpp"

#include <algorithm>
#include <cmath>

namespace agrobot_emra_controller
{

namespace
{
constexpr double kInf = 1e20;
constexpr float kFar = 1000.0f;

// Felzenszwalb & Huttenlocher 1-D squared distance transform of f[0..n) into d[0..n).
void dt1d(const double * f, int n, double * d, int * v, double * z)
{
  int k = 0;
  v[0] = 0;
  z[0] = -kInf;
  z[1] = kInf;
  for (int q = 1; q < n; ++q) {
    double s = ((f[q] + static_cast<double>(q) * q) - (f[v[k]] + static_cast<double>(v[k]) * v[k])) / (2.0 * (q - v[k]));
    while (s <= z[k]) {
      --k;
      s = ((f[q] + static_cast<double>(q) * q) - (f[v[k]] + static_cast<double>(v[k]) * v[k])) / (2.0 * (q - v[k]));
    }
    ++k;
    v[k] = q;
    z[k] = s;
    z[k + 1] = kInf;
  }
  k = 0;
  for (int q = 0; q < n; ++q) {
    while (z[k + 1] < q) {++k;}
    const double dq = static_cast<double>(q - v[k]);
    d[q] = dq * dq + f[v[k]];
  }
}
}  // namespace

void LocalGrid::edt(const std::vector<uint8_t> & src, std::vector<float> & out)
{
  const int n = std::max(w, h);
  g_.assign(static_cast<size_t>(w) * h, kInf);
  col_.resize(static_cast<size_t>(n) + 2);
  colo_.resize(static_cast<size_t>(n) + 2);
  z_.resize(static_cast<size_t>(n) + 2);
  v_.resize(static_cast<size_t>(n) + 2);
  bool any = false;
  for (size_t i = 0; i < src.size(); ++i) {if (src[i]) {g_[i] = 0.0; any = true;}}
  out.resize(static_cast<size_t>(w) * h);
  if (!any) {std::fill(out.begin(), out.end(), kFar); return;}
  for (int x = 0; x < w; ++x) {                       // columns
    for (int y = 0; y < h; ++y) {col_[y] = g_[static_cast<size_t>(y) * w + x];}
    dt1d(col_.data(), h, colo_.data(), v_.data(), z_.data());
    for (int y = 0; y < h; ++y) {g_[static_cast<size_t>(y) * w + x] = colo_[y];}
  }
  for (int y = 0; y < h; ++y) {                       // rows
    dt1d(&g_[static_cast<size_t>(y) * w], w, colo_.data(), v_.data(), z_.data());
    for (int x = 0; x < w; ++x) {
      out[static_cast<size_t>(y) * w + x] = std::min(kFar, static_cast<float>(res * std::sqrt(colo_[x])));
    }
  }
}

void LocalGrid::setCosts(int width, int height, double resolution, double ox_, double oy_, const uint8_t * data)
{
  w = width; h = height; res = resolution; ox = ox_; oy = oy_;
  cost.assign(data, data + static_cast<size_t>(w) * h);
  mask_.resize(cost.size());
  for (size_t i = 0; i < cost.size(); ++i) {mask_[i] = cost[i] >= 254 ? 1 : 0;}
  edt(mask_, obst);
  path.assign(cost.size(), kFar);
}

void LocalGrid::setPlan(const std::vector<Vec2> & plan)
{
  mask_.assign(static_cast<size_t>(w) * h, 0);
  for (size_t i = 0; i < plan.size(); ++i) {
    const Vec2 & a = plan[i];
    const Vec2 & b = plan[std::min(i + 1, plan.size() - 1)];
    const double len = std::hypot(b.x - a.x, b.y - a.y);
    const int n = std::max(1, static_cast<int>(std::ceil(len / (0.5 * res))));
    for (int k = 0; k <= n; ++k) {
      const double t = static_cast<double>(k) / n;
      int cx, cy;
      if (worldToCell(a.x + t * (b.x - a.x), a.y + t * (b.y - a.y), cx, cy)) {mask_[static_cast<size_t>(cy) * w + cx] = 1;}
    }
  }
  edt(mask_, path);
}

bool LocalGrid::worldToCell(double x, double y, int & cx, int & cy) const
{
  cx = static_cast<int>(std::floor((x - ox) / res));
  cy = static_cast<int>(std::floor((y - oy) / res));
  return cx >= 0 && cy >= 0 && cx < w && cy < h;
}

double LocalGrid::sample(const std::vector<float> & f, double x, double y) const
{
  const double gx = (x - ox) / res - 0.5, gy = (y - oy) / res - 0.5;
  if (gx < -0.5 || gy < -0.5 || gx > w - 0.5 || gy > h - 0.5) {return -1.0;}
  const int x0 = std::clamp(static_cast<int>(std::floor(gx)), 0, w - 1);
  const int y0 = std::clamp(static_cast<int>(std::floor(gy)), 0, h - 1);
  const int x1 = std::min(x0 + 1, w - 1), y1 = std::min(y0 + 1, h - 1);
  const double fx = std::clamp(gx - x0, 0.0, 1.0), fy = std::clamp(gy - y0, 0.0, 1.0);
  const double a = f[static_cast<size_t>(y0) * w + x0], b = f[static_cast<size_t>(y0) * w + x1];
  const double c = f[static_cast<size_t>(y1) * w + x0], d = f[static_cast<size_t>(y1) * w + x1];
  return (a * (1 - fx) + b * fx) * (1 - fy) + (c * (1 - fx) + d * fx) * fy;
}

bool LocalGrid::obstacleGrad(double x, double y, double & gx, double & gy) const
{
  const double h = res;
  const double a = obstacleDist(x + h, y), b = obstacleDist(x - h, y), c = obstacleDist(x, y + h), d = obstacleDist(x, y - h);
  if (a < 0 || b < 0 || c < 0 || d < 0) {return false;}
  gx = a - b; gy = c - d;
  const double n = std::hypot(gx, gy);
  if (n < 1e-9) {return false;}
  gx /= n; gy /= n;
  return true;
}

double LocalGrid::cost01(double x, double y) const
{
  int cx, cy;
  if (!worldToCell(x, y, cx, cy)) {return 1.0;}
  const uint8_t c = cost[static_cast<size_t>(cy) * w + cx];
  return c >= 254 ? 1.0 : c / 252.0;
}

}  // namespace agrobot_emra_controller
