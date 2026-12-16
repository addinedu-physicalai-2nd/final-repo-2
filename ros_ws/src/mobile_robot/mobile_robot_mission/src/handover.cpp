#include "mobile_robot_mission/handover.hpp"

#include <algorithm>
#include <array>
#include <cmath>

namespace mobile_robot_mission
{
namespace ho
{

namespace
{
// 파이썬 p.get(k) 가 참인 키포인트 [u, v, conf] (없거나 빈 것은 nullptr)
const Json * kp(const Json & p, const std::string & k)
{
  const Json & v = p.get(k);
  return v.truthy() ? &v : nullptr;
}
double c(const Json * k) {return (*k)[2].num();}
}  // namespace

const Json * biggest(const Json & msg)
{
  const Json & people = msg.get("people");
  if (!people.truthy()) {return nullptr;}
  const Json * best = nullptr;
  double best_a = 0;
  for (const auto & x : people.arr()) {
    const Json & b = x.get("box");
    double a = (b[2].num() - b[0].num()) * (b[3].num() - b[1].num());
    if (!best || a > best_a) {                         // max(): 같으면 앞의 것
      best = &x;
      best_a = a;
    }
  }
  return best;
}

std::optional<double> reach_score(const Json & p, const std::string & side, double min_conf)
{
  const Json * sh = kp(p, side + "s"), * el = kp(p, side + "e"), * wr = kp(p, side + "w");
  if (!(sh && el && wr) || std::min({c(sh), c(el), c(wr)}) < min_conf) {return std::nullopt;}
  double upper = std::hypot((*el)[0].num() - (*sh)[0].num(), (*el)[1].num() - (*sh)[1].num());
  if (upper == 0) {upper = 1.0;}
  double lift = ((*el)[1].num() - (*wr)[1].num()) / upper;
  double fore = std::hypot((*wr)[0].num() - (*el)[0].num(), (*wr)[1].num() - (*el)[1].num()) / upper;
  return lift + 0.5 * (1 - std::min(1.0, fore));
}

std::optional<double> forearm_score(const Json & p, const std::string & side, double min_conf)
{
  const Json * el = kp(p, side + "e"), * wr = kp(p, side + "w");
  if (!(el && wr) || std::min(c(el), c(wr)) < min_conf) {return std::nullopt;}
  double d = std::hypot((*wr)[0].num() - (*el)[0].num(), (*wr)[1].num() - (*el)[1].num());
  if (d == 0) {d = 1.0;}
  return ((*el)[1].num() - (*wr)[1].num()) / d;
}

std::optional<double> side_score(const Json & p, const std::string & side, double min_conf)
{
  auto s = reach_score(p, side, min_conf);
  const Json * sh = kp(p, side + "s");
  if (!s && (!sh || c(sh) < min_conf)) {s = forearm_score(p, side, min_conf);}
  return s;
}

double torso_u(const Json & p, double min_conf)
{
  double sum = 0;
  int n = 0;
  for (const char * k : {"ls", "rs", "lh", "rh"}) {
    const Json * q = kp(p, k);
    if (q && c(q) >= min_conf) {
      sum += (*q)[0].num();
      ++n;
    }
  }
  if (n) {return sum / n;}
  const Json & b = p.get("box");
  return (b[0].num() + b[2].num()) / 2;
}

std::optional<std::string> reaching_side(const Json & p, double min_conf)
{
  auto sl = side_score(p, "l", min_conf), sr = side_score(p, "r", min_conf);
  bool okl = sl && *sl > REACH_MIN, okr = sr && *sr > REACH_MIN;
  if (!okl && !okr) {return std::nullopt;}
  // max(ok, key=ok.get): 같으면 앞의 것 ('l')
  std::string best = (okl && (!okr || *sl >= *sr)) ? "l" : "r";
  double vb = best == "l" ? *sl : *sr;
  auto other = best == "l" ? sr : sl;
  if (!other || vb - *other >= REACH_MARGIN) {return best;}
  return std::nullopt;
}

std::pair<double, std::optional<double>> body_band(const Json & p, double v, double min_conf)
{
  std::vector<double> sh, hp;
  for (const char * k : {"ls", "rs"}) {
    if (p.has(k) && p.get(k)[2].num() >= min_conf) {sh.push_back(p.get(k)[1].num());}
  }
  for (const char * k : {"lh", "rh"}) {
    if (p.has(k) && p.get(k)[2].num() >= min_conf) {hp.push_back(p.get(k)[1].num());}
  }
  if (sh.empty() || hp.empty()) {return {v, std::nullopt};}
  double s_v = 0, h_v = 0;
  for (double x : sh) {s_v += x;}
  for (double x : hp) {h_v += x;}
  s_v /= sh.size();
  h_v /= hp.size();
  double span = h_v - s_v;
  if (span < 20) {return {v, std::nullopt};}
  double r = (v - s_v) / span;
  double rc = std::min(BAND_HI, std::max(BAND_LO, r));
  return {s_v + rc * span, r};
}

std::optional<Offered> offered_hand(const Json & msg, std::pair<double, double> ref_uv, double min_conf,
  const std::optional<std::string> & side)
{
  const Json * pp = biggest(msg);
  if (!pp) {return std::nullopt;}
  const Json & p = *pp;
  bool found = false;
  double bd = 0, bu = 0, bv = 0;
  std::string bs;
  std::vector<std::string> sides = side ? std::vector<std::string>{*side} : std::vector<std::string>{"l", "r"};
  for (const auto & sd : sides) {
    const Json & w = p.get(sd + "w");
    if (w[2].num() < min_conf) {continue;}
    double u = w[0].num(), v = w[1].num();
    double d = std::hypot(u - ref_uv.first, v - ref_uv.second);
    if (!found || d < bd) {
      found = true;
      bd = d;
      bu = u;
      bv = v;
      bs = sd;
    }
  }
  if (!found) {return std::nullopt;}
  Offered o;
  if (p.get("ls")[2].num() >= min_conf && p.get("rs")[2].num() >= min_conf) {
    o.sh_w = std::abs(p.get("ls")[0].num() - p.get("rs")[0].num());
  }
  auto band = body_band(p, bv, min_conf);
  o.u = bu;
  o.v = band.first;
  o.v_raw = bv;
  o.r = band.second;
  o.id = p.get("id");
  o.side = bs;
  return o;
}

double median(std::vector<double> v)
{
  std::sort(v.begin(), v.end());
  size_t n = v.size();
  if (n % 2 == 1) {return v[n / 2];}
  return (v[n / 2 - 1] + v[n / 2]) / 2;
}

void HandFilter::add(double t, double u, double v)
{
  buf_.push_back({t, u, v});
  std::vector<std::array<double, 3>> keep;
  for (const auto & b : buf_) {
    if (t - b[0] <= window_ + 0.25) {keep.push_back(b);}
  }
  buf_ = keep;
}

std::optional<std::pair<double, double>> HandFilter::stable() const
{
  if (buf_.size() < min_n_ || buf_.back()[0] - buf_.front()[0] < 0.8 * window_) {return std::nullopt;}
  std::vector<double> us, vs;
  for (const auto & b : buf_) {
    us.push_back(b[1]);
    vs.push_back(b[2]);
  }
  double mu = median(us), mv = median(vs);
  std::vector<double> du, dv;
  for (const auto & b : buf_) {
    du.push_back(std::abs(b[1] - mu));
    dv.push_back(std::abs(b[2] - mv));
  }
  double mad = std::max(median(du), median(dv));
  if (mad <= tol_) {return std::make_pair(mu, mv);}
  return std::nullopt;
}

double yaw_error_deg(double u, double u_ref, double width, double hfov_deg)
{
  return (u - u_ref) / width * hfov_deg;
}

std::vector<std::pair<double, Json>> grid_by_v(const Json & calib, const Json & grid_q)
{
  std::vector<std::pair<double, Json>> out;
  for (const auto & p : calib.get("points").arr()) {
    int64_t i = static_cast<int64_t>(p.get("i").num()) - 1;
    if (0 <= i && i < static_cast<int64_t>(grid_q.size())) {out.emplace_back(p.get("v").num(), grid_q[i]);}
  }
  std::stable_sort(out.begin(), out.end(), [](const auto & a, const auto & b) {return a.first < b.first;});
  return out;
}

Json blend_height(double v, const std::vector<std::pair<double, Json>> & pairs)
{
  if (pairs.empty()) {return Json();}
  if (v <= pairs.front().first) {return pairs.front().second;}
  if (v >= pairs.back().first) {return pairs.back().second;}
  for (size_t k = 0; k + 1 < pairs.size(); ++k) {
    double v0 = pairs[k].first, v1 = pairs[k + 1].first;
    const Json & q0 = pairs[k].second, & q1 = pairs[k + 1].second;
    if (v0 <= v && v <= v1) {
      double s = v1 > v0 ? (v - v0) / (v1 - v0) : 0.0;
      Json out = Json::object();
      for (const auto & kv : q0.items()) {
        out.set(kv.first, kv.second.num() + (q1.get(kv.first).num() - kv.second.num()) * s);
      }
      return out;
    }
  }
  return pairs.back().second;
}

}  // namespace ho
}  // namespace mobile_robot_mission
