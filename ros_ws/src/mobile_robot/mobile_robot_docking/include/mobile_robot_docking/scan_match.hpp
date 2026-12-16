// 라이다로 도킹 자리 바깥 측정 (ROS 없음) — 12-15 D108. 정답 = 파이썬 scan_match.py (ros-repo-2 사용자 코드 그대로).
// 지금 스캔을 가르칠 때 최종 자리 스캔에 겹침 (2D 점-선 ICP) → 가르친 자리 기준 지금 로봇 자세 (x 앞, y 왼쪽, th).
#pragma once

#include <array>
#include <string>
#include <vector>

namespace mobile_robot_docking
{

using Pt = std::array<double, 2>;
using Pts = std::vector<Pt>;

struct ScanParams
{
  double r{0.8};                 // 이 반지름 안 점만
  int max_pts{400}, max_ref{900};
  double cell{0.01};
  int normal_k{12};
  double min_inlier{0.6}, max_rms{0.012}, max_t{0.08}, max_th_deg{8.0};
};

struct ScanRef
{
  Pts B, BC, NB;                 // 정답 점, 벽 조각 중심, 법선
};

struct IcpResult
{
  bool ok{false};
  bool has_pose{false};
  double x{0}, y{0}, th{0}, inlier{0}, rms{0};
  int n{0};
  std::string why;
};

Pts trim(const Pts & pts, double r, int n, double cell);
void normals(const Pts & B, int k, Pts & centers, Pts & norms);
ScanRef prep(const Pts & ref, const ScanParams & p = {});
IcpResult icp(const Pts & cur, const ScanRef & ref, const ScanParams & p = {}, double th0 = 0.0);

}  // namespace mobile_robot_docking
