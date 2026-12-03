// Parser of the ultrasonic firmware's line (firmware_ultrasonic): $US,<seq>,<mm1>,<mm2>,<mm3>*<XOR hex>
#ifndef AGROBOT_HARDWARE__ULTRASONIC_LINE_HPP_
#define AGROBOT_HARDWARE__ULTRASONIC_LINE_HPP_

#include <array>
#include <cstdio>
#include <limits>
#include <string>

namespace agrobot_hardware
{

// Ranges in metres; no echo (-1 mm) is +infinity (REP 117). False for anything that is not a complete, intact line.
inline bool parse_ultrasonic_line(const std::string & line, std::array<double, 3> & range_m)
{
  const auto start = line.find('$');
  const auto star = line.find('*', start == std::string::npos ? 0 : start);
  if (start == std::string::npos || star == std::string::npos || star + 2 >= line.size()) {return false;}
  unsigned sum = 0, given = 0;
  for (auto i = start + 1; i < star; ++i) {sum ^= static_cast<unsigned char>(line[i]);}
  if (std::sscanf(line.c_str() + star + 1, "%2x", &given) != 1 || given != sum) {return false;}
  unsigned long seq = 0;
  std::array<int, 3> mm{};
  if (std::sscanf(line.c_str() + start, "$US,%lu,%d,%d,%d*", &seq, &mm[0], &mm[1], &mm[2]) != 4) {return false;}
  for (int i = 0; i < 3; ++i) {
    range_m[i] = mm[i] < 0 ? std::numeric_limits<double>::infinity() : mm[i] / 1000.0;
  }
  return true;
}

// What a range is published as. Beyond max_range (incl. no echo, +inf) becomes exactly max_range = "nothing within
// reach": Nav2's RangeSensorLayer clears its cone on that and would ignore +inf. No fresh data becomes -1, below any
// min_range, so consumers discard it (that layer does not reject NaN).
inline double published_range(double range_m, double max_range)
{
  return range_m > max_range ? max_range : range_m;
}
constexpr double kNoData = -1.0;

}  // namespace agrobot_hardware

#endif  // AGROBOT_HARDWARE__ULTRASONIC_LINE_HPP_
