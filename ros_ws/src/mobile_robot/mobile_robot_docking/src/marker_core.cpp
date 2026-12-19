#include "mobile_robot_docking/marker_watch.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace mobile_robot_docking::marker
{

double Found::side() const
{
  double s = 0;
  for (int k = 0; k < 4; ++k) {
    const int n = (k + 1) % 4;
    s += std::hypot(c[2 * n] - c[2 * k], c[2 * n + 1] - c[2 * k + 1]);
  }
  return s / 4;
}

double Found::u() const {return (c[0] + c[2] + c[4] + c[6]) / 4;}
double Found::v() const {return (c[1] + c[3] + c[5] + c[7]) / 4;}

std::vector<double> to_msg(double stamp, std::vector<Found> f)
{
  std::stable_sort(f.begin(), f.end(), [](const Found & a, const Found & b) {return a.id < b.id;});
  std::vector<double> out{stamp, static_cast<double>(f.size())};
  for (const auto & m : f) {
    out.push_back(m.id);
    out.insert(out.end(), m.c.begin(), m.c.end());
  }
  return out;
}

std::string line(const std::vector<Found> & f)
{
  std::string s;
  for (const auto & m : f) {
    const double px = m.side();
    char b[48];
    std::snprintf(b, sizeof(b), "%s id%d %.0fpx", px >= 50 ? "✅" : px >= 35 ? "🟡" : "🔴", m.id, px);
    s += (s.empty() ? "" : "  ") + std::string(b);
  }
  return s;
}

std::string json_line(int i, double t, double stamp, const std::vector<Found> & f)
{
  char b[96];
  std::snprintf(b, sizeof(b), "{\"i\": %d, \"t\": %.3f, \"stamp\": %.6f, \"markers\": [", i, t, stamp);
  std::string s = b;
  for (size_t k = 0; k < f.size(); ++k) {
    const auto & m = f[k];
    std::snprintf(b, sizeof(b), "{\"id\": %d, \"px\": %.1f, \"u\": %.1f, \"v\": %.1f, \"c\": [", m.id, m.side(), m.u(), m.v());
    s += (k ? ", " : "") + std::string(b);
    for (int p = 0; p < 4; ++p) {
      std::snprintf(b, sizeof(b), "%s[%.1f, %.1f]", p ? ", " : "", m.c[2 * p], m.c[2 * p + 1]);
      s += b;
    }
    s += "]}";
  }
  return s + "]}";
}

}  // namespace mobile_robot_docking::marker
