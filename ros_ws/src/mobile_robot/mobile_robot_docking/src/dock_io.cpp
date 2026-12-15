// 가르치기 기록·결과 파일 (ROS 없음) — 12-15 D107
#include "mobile_robot_docking/dock_io.hpp"

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>

namespace fs = std::filesystem;

namespace mobile_robot_docking
{

namespace
{
std::string num(double v)
{
  if (!std::isfinite(v)) {return "null";}
  char buf[40];
  std::snprintf(buf, sizeof(buf), "%.17g", v);
  return buf;
}

std::string str(const std::string & s)
{
  std::string o = "\"";
  for (char c : s) {
    if (c == '"' || c == '\\') {o += '\\'; o += c;} else if (c == '\n') {o += "\\n";} else {o += c;}
  }
  return o + "\"";
}

Rec rec_of(const YAML::Node & n)
{
  Rec r;
  r.x = n["x"].as<double>();
  r.y = n["y"].as<double>();
  r.z = n["z"].as<double>();
  r.roll = n["roll"].as<double>();
  r.pitch = n["pitch"].as<double>();
  r.yaw = n["yaw"].as<double>();
  if (n["n"]) {r.n = n["n"].as<int>();}
  return r;
}

std::string pts_array(const Pts & pts)
{
  std::ostringstream o;
  o << "[";
  for (size_t i = 0; i < pts.size(); ++i) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "[%.5f, %.5f]", pts[i][0], pts[i][1]);
    o << (i ? (i % 8 ? ", " : ",\n  ") : "") << buf;
  }
  o << "]";
  return o.str();
}

std::string path_array(const std::vector<PathPoint> & path)
{
  std::ostringstream o;
  o << "[";
  for (size_t i = 0; i < path.size(); ++i) {
    const auto & p = path[i];
    char buf[256];
    std::snprintf(buf, sizeof(buf), "{\"t\": %.3f, \"s\": %.4f, \"lat\": %.4f, \"dth\": %.5f, \"m\": \"%s\", "
      "\"x\": %.4f, \"y\": %.4f, \"z\": %.4f, \"yaw\": %.4f}", p.t, p.s, p.lat, p.dth, p.m.c_str(), p.x, p.y, p.z, p.yaw);
    o << (i ? ",\n  " : "\n  ") << buf;
  }
  o << "]";
  return o.str();
}
}  // namespace

std::string now_text()
{
  const std::time_t t = std::time(nullptr);
  std::tm tm{};
  localtime_r(&t, &tm);
  char buf[32];
  std::strftime(buf, sizeof(buf), "%Y-%m-%d %H:%M:%S", &tm);
  return buf;
}

std::string home_dir(const std::string & sub)
{
  const char * h = std::getenv("HOME");
  const fs::path d = fs::path(h ? h : ".") / sub;
  fs::create_directories(d);
  return d.string();
}

void save_text(const std::string & path, const std::string & text)
{
  if (fs::exists(path)) {fs::rename(path, path + ".bak");}
  std::ofstream f(path);
  if (!f) {throw std::runtime_error("쓰기 실패: " + path);}
  f << text;
}

void append_line(const std::string & path, const std::string & line)
{
  fs::create_directories(fs::path(path).parent_path());
  std::ofstream f(path, std::ios::app);
  if (!f) {throw std::runtime_error("쓰기 실패: " + path);}
  f << line << "\n";
}

std::string rec_json(const Rec & r)
{
  std::ostringstream o;
  o << "{\"x\": " << num(r.x) << ", \"y\": " << num(r.y) << ", \"z\": " << num(r.z) << ", \"roll\": " << num(r.roll)
    << ", \"pitch\": " << num(r.pitch) << ", \"yaw\": " << num(r.yaw) << ", \"n\": " << r.n
    << ", \"x_std\": " << num(r.x_std) << ", \"y_std\": " << num(r.y_std) << ", \"z_std\": " << num(r.z_std)
    << ", \"roll_std\": " << num(r.roll_std) << ", \"pitch_std\": " << num(r.pitch_std)
    << ", \"yaw_std\": " << num(r.yaw_std) << "}";
  return o.str();
}

std::string opt_rec_json(const std::optional<Rec> & r) {return r ? rec_json(*r) : "null";}

std::string teach_json(const std::string & t, const std::string & station, const CamInfo & cam, double speed,
  const TeachResult & r, const std::vector<PathPoint> & path)
{
  std::ostringstream o;
  o << "{\n \"t\": " << str(t) << ",\n \"station\": " << str(station)
    << ",\n \"cam\": {\"x\": " << num(cam.x) << ", \"z\": " << num(cam.z) << ", \"pitch_deg\": " << num(cam.pitch_deg)
    << "},\n \"speed\": " << num(speed) << ",\n \"s_lost\": " << num(r.s_lost) << ",\n \"s_mid\": " << num(r.s_mid)
    << ",\n \"s_start\": " << num(r.s_start) << ",\n \"final\": " << rec_json(r.final_rec)
    << ",\n \"final_ceiling\": " << opt_rec_json(r.final_ceiling) << ",\n \"mid\": " << rec_json(r.mid)
    << ",\n \"mid_ceiling\": " << opt_rec_json(r.mid_ceiling) << ",\n \"start_ceiling\": " << rec_json(r.start_ceiling)
    << ",\n \"drift\": {\"mid_lat\": " << num(r.mid_lat) << ", \"mid_dth\": " << num(r.mid_dth)
    << ", \"start_lat\": " << num(r.start_lat) << ", \"start_dth\": " << num(r.start_dth) << "},\n \"lidar_scans\": "
    << r.lidar_scans << ",\n \"lidar_final\": " << pts_array(r.lidar_final) << ",\n \"path\": " << path_array(path) << "\n}\n";
  return o.str();
}

std::string pose_json(const Rec & r, const std::string & t, const std::string & topic)
{
  std::string j = rec_json(r);
  j.pop_back();
  return j + ", \"t\": " + str(t) + ", \"topic\": " + str(topic) + ", \"frame\": \"hand_cam_optical_frame\", \"sec\": 0.0}\n";
}

std::string path_json(const std::string & t, const std::string & result, double last_s, int n_table, double odom_gap,
  int odom_n, const Rec & final_rec, const std::vector<PathPoint> & path)
{
  std::ostringstream o;
  o << "{\n \"t\": " << str(t) << ",\n \"result\": " << str(result) << ",\n \"last_s\": " << num(last_s)
    << ",\n \"n_table\": " << n_table << ",\n \"odom_gap\": " << num(odom_gap) << ",\n \"odom_n\": " << odom_n
    << ",\n \"final\": " << rec_json(final_rec) << ",\n \"path\": " << path_array(path) << "\n}\n";
  return o.str();
}

std::string run_json(const RunResult & r, const std::string & t, const std::string & station, const std::string & teach_t)
{
  std::ostringstream o;
  o << "{\"t\": " << str(t) << ", \"station\": " << str(station) << ", \"ok\": " << (r.ok ? "true" : "false")
    << ", \"teach_t\": " << str(teach_t) << ", \"run\": " << r.run;
  if (r.entries) {o << ", \"entries\": " << r.entries;}
  if (r.has_mid_first) {
    o << ", \"mid_first\": {\"along_mm\": " << num(r.mid_along_mm) << ", \"lat_mm\": " << num(r.mid_lat_mm)
      << ", \"yaw_deg\": " << num(r.mid_yaw_deg) << "}";
  }
  if (r.mid_fixes) {o << ", \"mid_fixes\": " << r.mid_fixes;}
  if (r.has_final) {
    o << ", \"final\": {\"along_mm\": " << num(r.along_mm) << ", \"lat_mm\": " << num(r.lat_mm) << ", \"yaw_deg\": "
      << num(r.yaw_deg) << "}, \"sec\": " << num(r.sec);
  }
  if (r.has_lidar) {
    o << ", \"lidar\": {\"ok\": " << (r.lidar_ok ? "true" : "false") << ", \"along_mm\": " << num(r.lidar_along_mm)
      << ", \"lat_mm\": " << num(r.lidar_lat_mm) << ", \"yaw_deg\": " << num(r.lidar_yaw_deg) << ", \"inlier\": "
      << num(r.lidar_inlier) << ", \"rms_mm\": " << num(r.lidar_rms_mm);
    if (!r.lidar_why.empty()) {o << ", \"why\": " << str(r.lidar_why);}
    o << "}";
  } else if (!r.lidar_why.empty()) {
    o << ", \"lidar\": {\"ok\": false, \"why\": " << str(r.lidar_why) << "}";
  }
  if (!r.why.empty()) {o << ", \"why\": " << str(r.why);}
  o << "}";
  return o.str();
}

std::string yaw_calib_json(const std::string & t, double k, const std::vector<std::array<double, 2>> & pairs_rad)
{
  std::ostringstream o;
  o << "{\"t\": " << str(t) << ", \"yaw_scale\": " << num(k) << ", \"samples\": [";
  for (size_t i = 0; i < pairs_rad.size(); ++i) {
    o << (i ? ", " : "") << "[" << num(pairs_rad[i][0] * 180.0 / 3.14159265358979323846) << ", "
      << num(pairs_rad[i][1] * 180.0 / 3.14159265358979323846) << "]";
  }
  o << "], \"note\": \"real rotation = yaw_scale x odom rotation (dock_assembly calib_turn_deg, D113)\"}\n";
  return o.str();
}

std::optional<double> read_yaw_scale(const std::string & path)
{
  try {
    if (!fs::exists(path)) {return std::nullopt;}
    const YAML::Node n = YAML::LoadFile(path);
    const double k = n["yaw_scale"].as<double>();
    if (!(k > 0.5 && k < 2.0)) {return std::nullopt;}
    return k;
  } catch (const std::exception &) {
    return std::nullopt;
  }
}

TeachFile read_teach(const std::string & path)
{
  try {
    const YAML::Node n = YAML::LoadFile(path);
    TeachFile f;
    f.path = path;
    f.t = n["t"] ? n["t"].as<std::string>() : "";
    if (n["cam"] && n["cam"].IsMap()) {
      f.cam = CamInfo{n["cam"]["x"].as<double>(), n["cam"]["z"].as<double>(), n["cam"]["pitch_deg"].as<double>()};
    }
    f.s_mid = n["s_mid"].as<double>();
    f.s_start = n["s_start"].as<double>();
    f.final_rec = rec_of(n["final"]);
    f.mid = rec_of(n["mid"]);
    if (n["start_ceiling"] && n["start_ceiling"].IsMap()) {f.start_ceiling = rec_of(n["start_ceiling"]);}
    if (n["lidar_final"] && n["lidar_final"].IsSequence()) {
      for (const auto & p : n["lidar_final"]) {f.lidar_final.push_back({p[0].as<double>(), p[1].as<double>()});}
    }
    return f;
  } catch (const std::exception & e) {
    throw std::runtime_error("가르치기 기록을 못 읽음 (" + path + "): " + e.what());
  }
}

std::optional<std::string> find_teach(const std::string & given, const std::string & station,
  const std::string & share_data)
{
  std::vector<std::string> c;
  if (!given.empty()) {
    std::string g = given;
    if (g.rfind("~/", 0) == 0) {
      const char * h = std::getenv("HOME");
      g = std::string(h ? h : ".") + g.substr(1);
    }
    c.push_back(g);
  }
  const char * h = std::getenv("HOME");
  c.push_back(std::string(h ? h : ".") + "/dock_snaps/dock_teach_" + station + ".json");
  if (!share_data.empty()) {c.push_back(share_data + "/dock_teach_" + station + ".json");}
  for (const auto & p : c) {if (fs::exists(p)) {return p;}}
  return std::nullopt;
}

std::optional<CamInfo> read_cam_yaml(const std::string & path)
{
  try {
    const YAML::Node p = YAML::LoadFile(path)["dock_assembly"]["ros__parameters"];
    return CamInfo{p["cam_x"].as<double>(), p["cam_z"].as<double>(), p["cam_pitch_deg"].as<double>()};
  } catch (const std::exception &) {
    return std::nullopt;
  }
}

}  // namespace mobile_robot_docking
