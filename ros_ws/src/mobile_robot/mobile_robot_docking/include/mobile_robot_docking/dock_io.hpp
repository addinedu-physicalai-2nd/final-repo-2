// 가르치기 기록·결과 파일 (ROS 없음) — 12-15 D107. 파이썬 dock_teach.py·dock_assembly.py 와 같은 JSON 모양:
// 파이썬으로 가르친 기록을 C++ 도킹이, C++ 로 가르친 기록을 파이썬(_py)·dock_make_config 가 그대로 읽음.
#pragma once

#include <optional>
#include <string>
#include <vector>

#include "mobile_robot_docking/dock_machine.hpp"

namespace mobile_robot_docking
{

std::string now_text();                                   // 2026-12-15 14:30:04
std::string home_dir(const std::string & sub);           // ~/sub (없으면 만듦)
void save_text(const std::string & path, const std::string & text);   // 있으면 .bak 로 옮기고 씀
void append_line(const std::string & path, const std::string & line);

std::string rec_json(const Rec & r);                      // x..yaw, *_std, n
std::string opt_rec_json(const std::optional<Rec> & r);   // 없으면 null

struct CamInfo
{
  double x{0.13}, z{0.61}, pitch_deg{36.0};
};

std::string teach_json(const std::string & t, const std::string & station, const CamInfo & cam, double speed,
  const TeachResult & r, const std::vector<PathPoint> & path);
std::string pose_json(const Rec & r, const std::string & t, const std::string & topic);   // dock_make_config 용
std::string path_json(const std::string & t, const std::string & result, double last_s, int n_table, double odom_gap,
  int odom_n, const Rec & final_rec, const std::vector<PathPoint> & path);
std::string run_json(const RunResult & r, const std::string & t, const std::string & station, const std::string & teach_t);

struct TeachFile
{
  std::string path, t;
  std::optional<CamInfo> cam;
  double s_mid{0}, s_start{0};
  Rec final_rec, mid;
  std::optional<Rec> start_ceiling;    // 천장 정렬 (D109)
  Pts lidar_final;                     // 없으면 비어 있음 (예전 기록·라이다 없을 때)
};

// 읽기 (yaml-cpp: JSON 은 YAML 의 일부). 못 읽으면 std::runtime_error
TeachFile read_teach(const std::string & path);
// 찾는 순서: given → ~/dock_snaps/dock_teach_<station>.json → share_data/dock_teach_<station>.json
std::optional<std::string> find_teach(const std::string & given, const std::string & station,
  const std::string & share_data);
// 회전 보정 (D113): ~/dock_snaps/odom_calib.json — {"t", "yaw_scale", "samples": [[odom_deg, real_deg], ...]}
std::string yaw_calib_json(const std::string & t, double k, const std::vector<std::array<double, 2>> & pairs_rad);
std::optional<double> read_yaw_scale(const std::string & path);   // 파일이 없거나 이상하면 nullopt
// 설치된 config/docking_assembly.yaml 의 dock_assembly 카메라 값 (없으면 nullopt)
std::optional<CamInfo> read_cam_yaml(const std::string & path);

}  // namespace mobile_robot_docking
