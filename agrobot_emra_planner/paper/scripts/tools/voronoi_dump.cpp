// voronoi_dump <map.yaml> <out.bin> [safe_radius d_max alpha]: the plugin's own Voronoi field of a map as the planner sees it
// (static layer: occupied pixels = lethal; unknown loads as free under free_thresh 0.25). Binary: int32 w,h; double res,ox,oy; float rho[w*h]; float dV[w*h]
#include <cstdio>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>
#include "agrobot_emra_planner/grid_map_view.hpp"
using namespace agrobot_emra_planner;
static std::string trim(std::string s) {while (!s.empty() && (s.back() == ' ' || s.back() == '\r')) s.pop_back(); size_t i = 0; while (i < s.size() && s[i] == ' ') ++i; return s.substr(i);}
int main(int argc, char ** argv)
{
  if (argc < 3) return 1;
  const double rs = argc > 3 ? std::stod(argv[3]) : 0.24, dmax = argc > 4 ? std::stod(argv[4]) : 1.0, al = argc > 5 ? std::stod(argv[5]) : 0.3;
  std::string yaml = argv[1], dir = yaml.substr(0, yaml.find_last_of('/') + 1), image; double res = 0.05, ox = 0, oy = 0, occ_t = 0.65;
  std::ifstream yf(yaml); std::string line;
  while (std::getline(yf, line)) {
    auto c = line.find(':'); if (c == std::string::npos) continue;
    std::string k = trim(line.substr(0, c)), v = trim(line.substr(c + 1));
    if (k == "image") image = v; if (k == "resolution") res = std::stod(v); if (k == "origin") sscanf(v.c_str(), "[%lf, %lf", &ox, &oy); if (k == "occupied_thresh") occ_t = std::stod(v);
  }
  std::ifstream pf(dir + image, std::ios::binary); std::string magic; int W, H, mx; pf >> magic >> W >> H >> mx; pf.get();
  std::vector<unsigned char> img(W * H); pf.read(reinterpret_cast<char *>(img.data()), W * H);
  GridView g; g.init(W, H, res, ox, oy, false);
  for (int y = 0; y < H; ++y) for (int x = 0; x < W; ++x) g.cost[g.idx(x, y)] = ((255.0 - img[(H - 1 - y) * W + x]) / 255.0 > occ_t) ? kCostLethal : 0;
  g.computeEdt(); g.computeVoronoiField(rs, dmax, al);
  std::ofstream o(argv[2], std::ios::binary);
  o.write(reinterpret_cast<char *>(&W), 4); o.write(reinterpret_cast<char *>(&H), 4);
  o.write(reinterpret_cast<char *>(&res), 8); o.write(reinterpret_cast<char *>(&ox), 8); o.write(reinterpret_cast<char *>(&oy), 8);
  o.write(reinterpret_cast<char *>(g.vfield.data()), 4 * W * H); o.write(reinterpret_cast<char *>(g.vdist.data()), 4 * W * H);
  return 0;
}
