#include "agrobot_emra_smoother/grid_map_view.hpp"

#include <limits>

namespace agrobot_emra_smoother
{

void GridView::init(int width, int height, double resolution, double origin_x, double origin_y, bool allow_unk)
{
  w = width; h = height; res = resolution; ox = origin_x; oy = origin_y; allow_unknown = allow_unk;
  cost.assign(static_cast<size_t>(w) * h, 0);
  edt.assign(static_cast<size_t>(w) * h, 0.0f);
}

bool GridView::worldToCell(double wx, double wy, int & cx, int & cy) const
{
  const double fx = (wx - ox) / res, fy = (wy - oy) / res;
  if (fx < 0.0 || fy < 0.0) {return false;}
  cx = static_cast<int>(fx); cy = static_cast<int>(fy);
  return cx < w && cy < h;
}

bool GridView::blockedCell(int x, int y) const
{
  if (!inside(x, y)) {return true;}
  const uint8_t c = cost[idx(x, y)];
  return c == kCostLethal || (c == kCostUnknown && !allow_unknown);
}

// Felzenszwalb & Huttenlocher squared-distance transform, one dimension.
// arg[q] receives the index of the sample that realises the minimum (for the feature transform).
static void edt1d(const double * f, int n, double * d, int * v, double * z, int * arg)
{
  int k = 0;
  v[0] = 0; z[0] = -1e30; z[1] = 1e30;
  for (int q = 1; q < n; ++q) {
    double s = ((f[q] + static_cast<double>(q) * q) - (f[v[k]] + static_cast<double>(v[k]) * v[k])) /
      (2.0 * q - 2.0 * v[k]);
    while (s <= z[k]) {
      --k;
      s = ((f[q] + static_cast<double>(q) * q) - (f[v[k]] + static_cast<double>(v[k]) * v[k])) /
        (2.0 * q - 2.0 * v[k]);
    }
    ++k; v[k] = q; z[k] = s; z[k + 1] = 1e30;
  }
  k = 0;
  for (int q = 0; q < n; ++q) {
    while (z[k + 1] < q) {++k;}
    d[q] = static_cast<double>(q - v[k]) * (q - v[k]) + f[v[k]];
    arg[q] = v[k];
  }
}

// Squared EDT (in cells) of a padded W x H grid whose sources have g == 0 (others INF).
// If feat != nullptr it receives, per cell, the padded index of its nearest source.
static void edt2d(std::vector<double> & g, int W, int H, std::vector<int> * feat)
{
  const int m = std::max(W, H);
  std::vector<double> f(m), d(m), z(m + 1);
  std::vector<int> v(m), arg(m);
  std::vector<int> col_arg(feat ? static_cast<size_t>(W) * H : 0);
  for (int x = 0; x < W; ++x) {
    for (int y = 0; y < H; ++y) {f[y] = g[static_cast<size_t>(y) * W + x];}
    edt1d(f.data(), H, d.data(), v.data(), z.data(), arg.data());
    for (int y = 0; y < H; ++y) {
      g[static_cast<size_t>(y) * W + x] = d[y];
      if (feat) {col_arg[static_cast<size_t>(y) * W + x] = arg[y];}
    }
  }
  if (feat) {feat->assign(static_cast<size_t>(W) * H, -1);}
  for (int y = 0; y < H; ++y) {
    for (int x = 0; x < W; ++x) {f[x] = g[static_cast<size_t>(y) * W + x];}
    edt1d(f.data(), W, d.data(), v.data(), z.data(), arg.data());
    for (int x = 0; x < W; ++x) {
      g[static_cast<size_t>(y) * W + x] = d[x];
      if (feat) {
        const int xs = arg[x];
        (*feat)[static_cast<size_t>(y) * W + x] = col_arg[static_cast<size_t>(y) * W + xs] * W + xs;
      }
    }
  }
}

void GridView::computeEdt()
{
  // Pad by one cell of "blocked" so the view border counts as an obstacle.
  const int W = w + 2, H = h + 2;
  const double INF = 1e12;
  std::vector<double> g(static_cast<size_t>(W) * H);
  for (int y = 0; y < H; ++y) {
    for (int x = 0; x < W; ++x) {
      const bool border = (x == 0 || y == 0 || x == W - 1 || y == H - 1);
      g[static_cast<size_t>(y) * W + x] = (border || blockedCell(x - 1, y - 1)) ? 0.0 : INF;
    }
  }
  edt2d(g, W, H, nullptr);
  edt.resize(static_cast<size_t>(w) * h);
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      edt[idx(x, y)] = static_cast<float>(std::sqrt(g[static_cast<size_t>(y + 1) * W + (x + 1)]) * res);
    }
  }
  vfield.clear();
  vdist.clear();
}

void GridView::computeVoronoiField(double body_radius, double d_max, double alpha)
{
  const int W = w + 2, H = h + 2;
  vfield.clear(); vdist.clear();
  if (edt.size() != static_cast<size_t>(w) * h || d_max <= 0.0) {return;}
  // Only real obstacles count here. The view border is where the planner cropped the costmap; it
  // stays a hard limit through `edt`, but must not create centre lines or push paths around.
  auto blockedP = [&](int x, int y) {
      return x > 0 && y > 0 && x < W - 1 && y < H - 1 && blockedCell(x - 1, y - 1);
    };
  const double INF0 = 1e12;
  std::vector<double> go(static_cast<size_t>(W) * H);
  bool any_obstacle = false;
  for (int y = 0; y < H; ++y) {
    for (int x = 0; x < W; ++x) {
      const bool b = blockedP(x, y);
      any_obstacle |= b;
      go[static_cast<size_t>(y) * W + x] = b ? 0.0 : INF0;
    }
  }
  vfield.assign(static_cast<size_t>(w) * h, 0.0f);
  vdist.assign(static_cast<size_t>(w) * h, std::numeric_limits<float>::infinity());
  if (!any_obstacle) {return;}
  std::vector<int> feat;
  edt2d(go, W, H, &feat);
  // 1) obstacle clusters: 8-connected components of blocked padded cells (the border ring is one).
  std::vector<int> label(static_cast<size_t>(W) * H, -1);
  std::vector<int> stack;
  int n_labels = 0;
  for (int y = 0; y < H; ++y) {
    for (int x = 0; x < W; ++x) {
      const int i = y * W + x;
      if (label[i] >= 0 || !blockedP(x, y)) {continue;}
      label[i] = n_labels;
      stack.assign(1, i);
      while (!stack.empty()) {
        const int c = stack.back();
        stack.pop_back();
        const int cx = c % W, cy = c / W;
        for (int dy = -1; dy <= 1; ++dy) {
          for (int dx = -1; dx <= 1; ++dx) {
            const int nx = cx + dx, ny = cy + dy;
            if (nx < 0 || ny < 0 || nx >= W || ny >= H) {continue;}
            const int ni = ny * W + nx;
            if (label[ni] < 0 && blockedP(nx, ny)) {label[ni] = n_labels; stack.push_back(ni);}
          }
        }
      }
      ++n_labels;
    }
  }
  // 2) generalised Voronoi diagram (ridge of the distance field): a free cell is on it when its
  //    4-neighbour's nearest obstacle point is in another cluster, or in the same cluster (walls joined
  //    around a room, the view border) but clearly elsewhere: >= 2 cells apart and seen under an
  //    angle > ~100 deg. Small wall bumps subtend small angles and do not create spurious ridges.
  const double kCosMin = -0.17;   // cos(100 deg)
  auto ridge = [&](int i, int ni) {
      const int fi = feat[i], fn = feat[ni];
      if (label[fi] != label[fn]) {return true;}
      const int fix = fi % W, fiy = fi / W, fnx = fn % W, fny = fn / W;
      if ((fix - fnx) * (fix - fnx) + (fiy - fny) * (fiy - fny) < 4) {return false;}
      const double ax = fix - i % W, ay = fiy - i / W, bx = fnx - ni % W, by = fny - ni / W;
      const double na = std::hypot(ax, ay), nbn = std::hypot(bx, by);
      if (na < 1e-9 || nbn < 1e-9) {return false;}
      return (ax * bx + ay * by) / (na * nbn) < kCosMin;
    };
  const double INF = 1e12;
  std::vector<double> gv(static_cast<size_t>(W) * H, INF);
  bool any = false;
  for (int y = 1; y < H - 1; ++y) {
    for (int x = 1; x < W - 1; ++x) {
      const int i = y * W + x;
      if (blockedP(x, y)) {continue;}
      const int nb[2] = {i + 1, i + W};     // right and up; each pair checked once
      for (int ni : nb) {
        const int nx = ni % W, ny = ni / W;
        if (blockedP(nx, ny)) {continue;}
        if (ridge(i, ni)) {
          // mark the cell of the pair that is farther from its obstacle (the ridge)
          const int pick = (edt[idx(x - 1, y - 1)] >= edt[idx(nx - 1, ny - 1)]) ? i : ni;
          gv[pick] = 0.0;
          any = true;
        }
      }
    }
  }
  if (any) {edt2d(gv, W, H, nullptr);}
  // 3) the field itself
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      const int i = idx(x, y);
      if (blockedCell(x, y)) {vfield[i] = 1.0f; vdist[i] = 0.0f; continue;}
      const double dV = any ? std::sqrt(gv[static_cast<size_t>(y + 1) * W + (x + 1)]) * res :
        std::numeric_limits<double>::infinity();
      vdist[i] = static_cast<float>(dV);
      const double dO = std::max(0.0, std::sqrt(go[static_cast<size_t>(y + 1) * W + (x + 1)]) * res - body_radius);
      if (dO >= d_max) {continue;}
      const double shape = (dO - d_max) * (dO - d_max) / (d_max * d_max);
      const double ratio = std::isinf(dV) ? 1.0 : ((dO + dV) > 1e-9 ? dV / (dO + dV) : 1.0);
      vfield[i] = static_cast<float>(alpha / (alpha + dO) * ratio * shape);
    }
  }
}

double GridView::voronoiEst(double px, double py) const
{
  if (vfield.empty()) {return 0.0;}
  if (px < ox || py < oy || px >= ox + w * res || py >= oy + h * res) {return 1.0;}
  const double fx = (px - ox) / res - 0.5, fy = (py - oy) / res - 0.5;
  const int x0 = static_cast<int>(std::floor(fx)), y0 = static_cast<int>(std::floor(fy));
  const double tx = fx - x0, ty = fy - y0;
  const int xa = std::clamp(x0, 0, w - 1), xb = std::clamp(x0 + 1, 0, w - 1);
  const int ya = std::clamp(y0, 0, h - 1), yb = std::clamp(y0 + 1, 0, h - 1);
  const double v00 = vfield[idx(xa, ya)], v10 = vfield[idx(xb, ya)];
  const double v01 = vfield[idx(xa, yb)], v11 = vfield[idx(xb, yb)];
  return (v00 * (1 - tx) + v10 * tx) * (1 - ty) + (v01 * (1 - tx) + v11 * tx) * ty;
}

double GridView::clearanceEst(double px, double py) const
{
  if (px < ox || py < oy || px >= ox + w * res || py >= oy + h * res) {return -1.0;}
  const double fx = (px - ox) / res - 0.5, fy = (py - oy) / res - 0.5;
  const int x0 = static_cast<int>(std::floor(fx)), y0 = static_cast<int>(std::floor(fy));
  const double tx = fx - x0, ty = fy - y0;
  const int xa = std::clamp(x0, 0, w - 1), xb = std::clamp(x0 + 1, 0, w - 1);
  const int ya = std::clamp(y0, 0, h - 1), yb = std::clamp(y0 + 1, 0, h - 1);
  const double v00 = edt[idx(xa, ya)], v10 = edt[idx(xb, ya)];
  const double v01 = edt[idx(xa, yb)], v11 = edt[idx(xb, yb)];
  const double v = (v00 * (1 - tx) + v10 * tx) * (1 - ty) + (v01 * (1 - tx) + v11 * tx) * ty;
  return v - 0.5 * res;
}

double GridView::exactClearance(double px, double py, double cap) const
{
  if (px < ox || py < oy || px >= ox + w * res || py >= oy + h * res) {return 0.0;}
  double best = std::min({px - ox, ox + w * res - px, py - oy, oy + h * res - py});
  best = std::min(best, cap);
  const int cx = std::clamp(static_cast<int>((px - ox) / res), 0, w - 1);
  const int cy = std::clamp(static_cast<int>((py - oy) / res), 0, h - 1);
  // Rigorous lower bound on the true distance: edt - 2*(half diagonal of a cell).
  if (edt[idx(cx, cy)] - 1.4143 * res >= cap) {return best;}
  const int x0 = std::max(0, static_cast<int>(std::floor((px - cap - ox) / res)));
  const int x1 = std::min(w - 1, static_cast<int>(std::floor((px + cap - ox) / res)));
  const int y0 = std::max(0, static_cast<int>(std::floor((py - cap - oy) / res)));
  const int y1 = std::min(h - 1, static_cast<int>(std::floor((py + cap - oy) / res)));
  for (int y = y0; y <= y1; ++y) {
    const double ry0 = oy + y * res, ry1 = ry0 + res;
    const double dy = std::max({ry0 - py, 0.0, py - ry1});
    for (int x = x0; x <= x1; ++x) {
      if (!blockedCell(x, y)) {continue;}
      const double rx0 = ox + x * res, rx1 = rx0 + res;
      const double dx = std::max({rx0 - px, 0.0, px - rx1});
      const double d = std::hypot(dx, dy);
      if (d < best) {best = d;}
    }
  }
  return best;
}

}  // namespace agrobot_emra_smoother
