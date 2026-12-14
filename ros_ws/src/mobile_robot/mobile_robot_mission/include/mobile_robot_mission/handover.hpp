// 손 건네기 계산 (ROS 없음) — 파이썬 mobile_robot_common/handover.py 중 임무가 쓰는 것 그대로 (12-14 C++ 전환 ⑤).
// 사람 = /person/wrists 의 people[] 한 명 (Json: "ls"/"rs"/"le"/"re"/"lw"/"rw"/"lh"/"rh" = [u, v, 신뢰도], "box", "id").
#pragma once

#include <array>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "mobile_robot_mission/json.hpp"

namespace mobile_robot_mission
{
namespace ho
{
constexpr double MIN_CONF = 0.5;
constexpr double REACH_MIN = -0.2, REACH_MARGIN = 0.3;
constexpr double BAND_LO = -0.5, BAND_HI = 1.0;

const Json * biggest(const Json & msg);                   // 박스가 가장 큰 사람 (없으면 nullptr)
std::optional<double> reach_score(const Json & p, const std::string & side, double min_conf = MIN_CONF);
std::optional<double> forearm_score(const Json & p, const std::string & side, double min_conf = MIN_CONF);
std::optional<double> side_score(const Json & p, const std::string & side, double min_conf = MIN_CONF);
double torso_u(const Json & p, double min_conf = MIN_CONF);
std::optional<std::string> reaching_side(const Json & p, double min_conf = MIN_CONF);
std::pair<double, std::optional<double>> body_band(const Json & p, double v, double min_conf = MIN_CONF);

struct Offered
{
  double u = 0, v = 0, v_raw = 0;
  std::optional<double> r, sh_w;
  Json id;
  std::string side;
};
std::optional<Offered> offered_hand(const Json & msg, std::pair<double, double> ref_uv, double min_conf = MIN_CONF,
  const std::optional<std::string> & side = std::nullopt);

class HandFilter
{
public:
  explicit HandFilter(double window = 0.6, double tol = 20.0, size_t min_n = 3)
  : window_(window), tol_(tol), min_n_(min_n) {}
  void add(double t, double u, double v);
  void clear() {buf_.clear();}
  std::optional<std::pair<double, double>> stable() const;
  const std::vector<std::array<double, 3>> & buf() const {return buf_;}

private:
  double window_, tol_;
  size_t min_n_;
  std::vector<std::array<double, 3>> buf_;
};

double median(std::vector<double> v);                     // statistics.median
double yaw_error_deg(double u, double u_ref, double width, double hfov_deg);
// [(v, 자세 q)] v 오름차순 (calib.points[i].i 번째 give_grid 자세)
std::vector<std::pair<double, Json>> grid_by_v(const Json & calib, const Json & grid_q);
Json blend_height(double v, const std::vector<std::pair<double, Json>> & pairs);   // 자세 (없으면 null)

}  // namespace ho
}  // namespace mobile_robot_mission
