// marker_watch 판단 (ROS·OpenCV 없음, 12-17 C++ 전환). 노드는 OpenCV 로 마커를 찾고 이걸로 숫자·글을 만듦.
// /dock/markers (Float64MultiArray) = [사진 시각, 수, (id, 모서리 x0 y0 x1 y1 x2 y2 x3 y3) × 수] — openarm_dock 이 읽음 (D136)
#pragma once

#include <array>
#include <string>
#include <vector>

namespace mobile_robot_docking::marker
{

struct Found
{
  int id = 0;
  std::array<double, 8> c{};       // 네 모서리 (x0 y0 … x3 y3) px
  double side() const;             // 한 변 평균 px
  double u() const;                // 가운데
  double v() const;
};

// id 순으로 정렬해 메시지 값으로
std::vector<double> to_msg(double stamp, std::vector<Found> f);
// 화면 한 줄: ✅ id2 63px (50 px 이상 ✅, 35~50 🟡, 그 아래 🔴)
std::string line(const std::vector<Found> & f);
// index.jsonl 한 줄 (파이썬 판과 같은 키: i·t·stamp·markers[id,px,u,v,c])
std::string json_line(int i, double t, double stamp, const std::vector<Found> & f);

}  // namespace mobile_robot_docking::marker
