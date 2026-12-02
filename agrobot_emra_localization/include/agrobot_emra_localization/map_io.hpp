#pragma once
// Minimal map loading without ROS (tests, benchmark): PGM (P5) + the map_server trinary rule.
#include <array>
#include <cstdint>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

namespace agrobot_emra_localization
{

struct OccMap
{
  int w{0}, h{0};
  double res{0.05}, ox{0.0}, oy{0.0};
  std::vector<int8_t> data;       // nav_msgs/OccupancyGrid convention, row 0 = lowest y
};

// map_server trinary: occ = (255 - p) / 255; >= occ_thresh -> 100, <= free_thresh -> 0, else -1
inline bool loadPgmMap(const std::string & pgm, double res, double ox, double oy, OccMap & m,
  double occ_thresh = 0.65, double free_thresh = 0.25)
{
  std::ifstream f(pgm, std::ios::binary);
  if (!f) {return false;}
  std::string magic;
  f >> magic;
  if (magic != "P5") {return false;}
  auto next = [&](int & v) {
      std::string t;
      while (f >> t) {if (t[0] == '#') {std::getline(f, t); continue;} v = std::stoi(t); return;}
    };
  int maxv = 255;
  next(m.w); next(m.h); next(maxv);
  f.get();
  std::vector<unsigned char> px(static_cast<size_t>(m.w) * m.h);
  f.read(reinterpret_cast<char *>(px.data()), static_cast<std::streamsize>(px.size()));
  m.res = res; m.ox = ox; m.oy = oy;
  m.data.assign(px.size(), -1);
  for (int r = 0; r < m.h; ++r) {
    for (int c = 0; c < m.w; ++c) {
      const double occ = (255.0 - px[static_cast<size_t>(r) * m.w + c]) / 255.0;
      int8_t v = -1;
      if (occ >= occ_thresh) {v = 100;} else if (occ <= free_thresh) {v = 0;}
      m.data[static_cast<size_t>(m.h - 1 - r) * m.w + c] = v;
    }
  }
  return true;
}

// Synthetic map: free rectangle inside walls plus optional extra boxes (x0, y0, x1, y1).
inline OccMap boxMap(double W, double H, const std::vector<std::array<double, 4>> & boxes, double res = 0.05)
{
  OccMap m;
  m.res = res; m.ox = -0.5; m.oy = -0.5;
  m.w = static_cast<int>((W + 1.0) / res); m.h = static_cast<int>((H + 1.0) / res);
  m.data.assign(static_cast<size_t>(m.w) * m.h, 0);
  for (int j = 0; j < m.h; ++j) {
    for (int i = 0; i < m.w; ++i) {
      const double x = m.ox + (i + 0.5) * res, y = m.oy + (j + 0.5) * res;
      bool occ = x < 0.0 || y < 0.0 || x > W || y > H;                    // walls are 0.5 m thick outside
      if (x < -0.3 || y < -0.3 || x > W + 0.3 || y > H + 0.3) {occ = false;}  // outside: unknown/free, no echo
      for (const auto & b : boxes) {if (x >= b[0] && x <= b[2] && y >= b[1] && y <= b[3]) {occ = true;}}
      m.data[static_cast<size_t>(j) * m.w + i] = occ ? 100 : 0;
    }
  }
  return m;
}

}  // namespace agrobot_emra_localization
