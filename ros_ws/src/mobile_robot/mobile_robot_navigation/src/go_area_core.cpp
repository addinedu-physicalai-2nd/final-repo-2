#include "mobile_robot_navigation/go_area.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <iterator>
#include <cstdio>
#include <limits>
#include <map>
#include <regex>
#include <sstream>
#include <stdexcept>

namespace mobile_robot_navigation::goarea
{

const Area * Areas::find(const std::string & n) const
{
  for (const auto & a : nodes) {
    if (a.name == n) {return &a;}
  }
  return nullptr;
}

bool Areas::is_door(const std::string & a, const std::string & b) const
{
  for (const auto & d : doors) {
    if ((d.first == a && d.second == b) || (d.first == b && d.second == a)) {return true;}
  }
  return false;
}

const Route * Areas::route(const std::string & from, const std::string & to) const
{
  for (const auto & r : routes) {
    if (r.from == from && r.to == to) {return &r;}
  }
  return nullptr;
}

const Dock * Areas::dock(const std::string & n) const
{
  for (const auto & d : docks) {
    if (d.name == n) {return &d;}
  }
  return nullptr;
}

namespace
{
std::vector<std::string> str_list(const YAML::Node & n, const std::string & what)
{
  std::vector<std::string> out;
  if (!n) {return out;}
  if (!n.IsSequence()) {throw std::runtime_error(what + " 는 목록이어야 함");}
  for (const auto & v : n) {out.push_back(v.as<std::string>());}
  return out;
}
}  // namespace

Areas parse_areas(const std::string & areas_yaml, const std::string & docks_yaml)
{
  Areas A;
  const YAML::Node r = YAML::Load(areas_yaml);
  const YAML::Node nodes = r["nodes"];
  if (!nodes || !nodes.IsMap()) {throw std::runtime_error("areas.yaml 에 nodes: 가 없음");}
  for (const auto & kv : nodes) {
    Area a;
    a.name = kv.first.as<std::string>();
    const YAML::Node v = kv.second;
    if (!v.IsMap()) {throw std::runtime_error("자리 " + a.name + " 는 {x, y, yaw, dock} 꼴이어야 함");}
    const bool hx = static_cast<bool>(v["x"]), hy = static_cast<bool>(v["y"]);
    if (hx != hy) {throw std::runtime_error("자리 " + a.name + ": x·y 는 같이 있어야 함");}
    a.ready = hx;
    if (hx) {
      a.x = v["x"].as<double>();
      a.y = v["y"].as<double>();
    }
    if (v["yaw"]) {
      a.yaw = v["yaw"].as<double>();
      a.has_yaw = true;
    }
    if (!hx && !v["yaw"]) {a.has_yaw = true;}            // 좌표 전(새 맵): 목적지로 취급, ready=false
    if (v["dock"]) {a.dock = v["dock"].as<std::string>();}
    if (v["margin"]) {a.margin = v["margin"].as<double>();}
    if (v["radius"]) {a.radius = v["radius"].as<double>();}
    if (v["pre"]) {a.pre = v["pre"].as<std::string>();}
    if (v["goal"] && !v["goal"].as<bool>()) {a.approach_only = true;}   // 목적지로는 안 됨 (예: home = 오픈암 칸, 도킹으로만 들어감)
    A.nodes.push_back(a);
  }
  for (const auto & n : A.nodes) {
    if (n.pre.empty()) {continue;}
    Area * p = nullptr;
    for (auto & m : A.nodes) {if (m.name == n.pre) {p = &m;}}
    if (!p || !p->has_yaw) {throw std::runtime_error(n.name + ": pre '" + n.pre + "' 는 방향(yaw) 있는 자리여야 함");}
    p->approach_only = true;
  }
  if (!docks_yaml.empty()) {
    const YAML::Node d = YAML::Load(docks_yaml)["docks"];
    if (d && d.IsMap()) {
      for (const auto & kv : d) {
        Dock k;
        k.name = kv.first.as<std::string>();
        const YAML::Node v = kv.second;
        if (!v["package"] || !v["exec"]) {throw std::runtime_error("도킹 " + k.name + ": package·exec 필요");}
        k.package = v["package"].as<std::string>();
        k.exec = v["exec"].as<std::string>();
        if (v["params_file"]) {k.params_file = v["params_file"].as<std::string>();}
        if (v["origin"]) {k.origin = v["origin"].as<std::string>();}
        k.args = str_list(v["args"], "도킹 " + k.name + " args");
        k.undock_args = str_list(v["undock_args"], "도킹 " + k.name + " undock_args");
        A.docks.push_back(k);
      }
    }
  }
  if (const YAML::Node rs = r["routes"]) {
    if (!rs.IsMap()) {throw std::runtime_error("routes 는 \"출발>도착\": [경유점…] 꼴이어야 함");}
    for (const auto & kv : rs) {
      const std::string key = kv.first.as<std::string>();
      const auto gt = key.find('>');
      if (gt == std::string::npos) {throw std::runtime_error("길 이름 " + key + " 은 출발>도착 꼴이어야 함");}
      Route rt{key.substr(0, gt), key.substr(gt + 1), str_list(kv.second, "길 " + key)};
      const Area * to = A.find(rt.to);
      if (!to || !to->has_yaw) {throw std::runtime_error("길 " + key + ": 도착 '" + rt.to + "' 이 목적지가 아님");}
      for (const auto & v : rt.via) {
        const Area * p = A.find(v);
        if (!p || p->has_yaw) {throw std::runtime_error("길 " + key + ": '" + v + "' 은 경유점이 아님");}
      }
      A.routes.push_back(rt);
    }
  }
  for (const auto & a : A.nodes) {
    if (!a.dock.empty() && !A.dock(a.dock)) {
      throw std::runtime_error("자리 " + a.name + " 의 dock '" + a.dock + "' 가 docks.yaml 에 없음");
    }
  }
  if (const YAML::Node ds = r["doors"]) {
    if (!ds.IsSequence()) {throw std::runtime_error("doors 는 [[경유점, 경유점], …] 꼴이어야 함");}
    for (const auto & d : ds) {
      if (!d.IsSequence() || d.size() != 2) {throw std::runtime_error("doors 한 줄은 [경유점, 경유점] 둘");}
      const std::string a = d[0].as<std::string>(), b = d[1].as<std::string>();
      for (const auto & n : {a, b}) {
        const Area * v = A.find(n);
        if (!v || v->has_yaw) {throw std::runtime_error("doors: " + n + " 은 경유점({x, y})이어야 함");}
      }
      A.doors.push_back({a, b});
    }
  }
  return A;
}

DockState parse_state(const std::string & text)
{
  std::istringstream in(text);
  std::string k, area;
  in >> k >> area;
  DockState s;
  if (k.empty() || k == "undocked") {return s;}
  if (k == "docked") {
    s.kind = DockState::DOCKED;
    s.area = area;
  } else if (k == "unknown") {
    s.kind = DockState::UNKNOWN;
    s.area = area;
  } else {                                                 // 예전 형식: 파일에 자리 이름만 = 그 자리에 도킹
    s.kind = DockState::DOCKED;
    s.area = k;
  }
  return s;
}

std::string state_text(const DockState & s)
{
  if (s.kind == DockState::DOCKED) {return "docked " + s.area + "\n";}
  if (s.kind == DockState::UNKNOWN) {return "unknown " + s.area + "\n";}
  return "undocked\n";
}

Plan plan(const Areas & a, const DockState & s, const std::string & target, bool use_dock)
{
  Plan p;
  const Area * g = a.find(target);
  if (!g || !g->has_yaw) {
    std::string have;
    for (const auto & n : a.nodes) {
      if (n.has_yaw) {have += (have.empty() ? "" : ", ") + n.name;}
    }
    p.why = "모르는 자리 '" + target + "' (있는 것: " + have + ")";
    return p;
  }
  if (!g->ready) {
    p.why = "자리 " + target + " 좌표가 아직 없음 (새 맵에서 save_area 로 저장)";
    return p;
  }
  if (s.kind == DockState::UNKNOWN) {
    p.why = "도킹 상태를 모름 (" + s.area + " 도킹·언도킹이 중간에 끝남) → 로봇을 칸 밖으로 옮긴 뒤 "
      "rm ~/.ros/mobile_dock_state";
    return p;
  }
  const bool dock_here = use_dock && !g->dock.empty();
  if (s.kind == DockState::DOCKED && s.area == target && dock_here) {
    p.ok = p.already = true;
    return p;
  }
  if (s.kind == DockState::DOCKED) {
    const Area * from = a.find(s.area);
    if (!from || from->dock.empty()) {
      p.why = "도킹해 있는 자리 '" + s.area + "' 의 도킹 정보가 없음 (areas.yaml)";
      return p;
    }
    p.steps.push_back(Step{Step::UNDOCK, s.area, from->dock});
  }
  p.steps.push_back(Step{Step::NAV, target, ""});
  if (dock_here) {p.steps.push_back(Step{Step::DOCK, target, g->dock});}
  p.ok = true;
  return p;
}

std::vector<std::string> dock_argv(const Dock & d, bool undock, const std::string & pkg_prefix,
  const std::string & pkg_share)
{
  std::vector<std::string> v{pkg_prefix + "/lib/" + d.package + "/" + d.exec, "--ros-args"};
  if (!d.params_file.empty()) {
    v.push_back("--params-file");
    v.push_back(pkg_share + "/" + d.params_file);
  }
  for (const auto & s : undock ? d.undock_args : d.args) {
    v.push_back("-p");
    v.push_back(s);
  }
  return v;
}

std::vector<std::string> pick_vias(const std::vector<XY> & path, const Areas & a, XY start,
  double radius, double skip, std::optional<XY> goal)
{
  std::vector<std::pair<size_t, std::string>> hits;
  if (path.empty()) {return {};}
  for (const auto & v : a.nodes) {
    if (v.has_yaw || !v.ready) {continue;}
    size_t bi = 0;
    double bd = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < path.size(); ++i) {
      const double d = std::hypot(path[i].x - v.x, path[i].y - v.y);
      if (d < bd) {
        bd = d;
        bi = i;
      }
    }
    if (bd > (v.radius > 0 ? v.radius : radius)) {continue;}
    if (std::hypot(start.x - v.x, start.y - v.y) < skip) {continue;}
    if (goal && std::hypot(goal->x - v.x, goal->y - v.y) < skip) {continue;}
    hits.emplace_back(bi, v.name);
  }
  std::stable_sort(hits.begin(), hits.end(), [](const auto & l, const auto & r) {return l.first < r.first;});
  std::vector<std::string> out;
  for (const auto & h : hits) {out.push_back(h.second);}
  return out;
}

std::string origin_of(const Areas & a, const std::string & undocked_from, XY now, double max_d)
{
  if (!undocked_from.empty()) {
    const Area * ar = a.find(undocked_from);
    const Dock * d = ar ? a.dock(ar->dock) : nullptr;
    return d && !d->origin.empty() ? d->origin : undocked_from;
  }
  std::string best;
  double bd = max_d;
  for (const auto & n : a.nodes) {
    if (!n.has_yaw || !n.ready || n.approach_only) {continue;}
    const double dd = std::hypot(n.x - now.x, n.y - now.y);
    if (dd <= bd) {
      bd = dd;
      best = n.name;
    }
  }
  return best;
}

std::vector<std::string> choose_vias(const Areas & a, const std::string & origin, const std::string & to,
  const std::vector<XY> & path, double radius, double skip, bool & fixed)
{
  fixed = false;
  if (const Route * r = origin.empty() ? nullptr : a.route(origin, to)) {
    fixed = true;
    return r->via;
  }
  if (path.empty()) {return {};}
  const Area * g = a.find(to);
  return pick_vias(path, a, path.front(), radius, skip, g ? std::optional<XY>(XY{g->x, g->y}) : std::nullopt);
}

std::vector<Pose2> through_poses(const std::vector<std::string> & names, const Areas & a, const Area & goal)
{
  std::vector<XY> pts;
  for (const auto & n : names) {
    const Area * v = a.find(n);
    if (!v) {throw std::runtime_error("경유점 없음: " + n);}
    pts.push_back({v->x, v->y});
  }
  pts.push_back({goal.x, goal.y});
  std::vector<Pose2> out;
  for (size_t k = 0; k + 1 < pts.size(); ++k) {
    out.push_back({pts[k].x, pts[k].y, std::atan2(pts[k + 1].y - pts[k].y, pts[k + 1].x - pts[k].x)});
  }
  out.push_back({goal.x, goal.y, goal.yaw});
  return out;
}

std::string bt_with_pass_radius(const std::string & xml, double radius)
{
  const std::regex pat(R"((<RemovePassedGoals\b[^>]*\bradius=")([^"]*)("))");
  const auto n = std::distance(std::sregex_iterator(xml.begin(), xml.end(), pat), std::sregex_iterator());
  if (n != 1) {
    throw std::runtime_error("RemovePassedGoals radius 를 " + std::to_string(n) + "곳에서 찾음 (1곳이어야 함)");
  }
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%g", radius);
  std::smatch m;
  std::regex_search(xml, m, pat);                          // "$1" + 숫자는 $10 으로 읽혀서 직접 붙임
  return m.prefix().str() + m[1].str() + buf + m[3].str() + m.suffix().str();
}

Pose2 mean_pose(const std::vector<Pose2> & p)
{
  if (p.empty()) {throw std::runtime_error("자세가 하나도 없음");}
  double x = 0, y = 0, s = 0, c = 0;
  for (const auto & q : p) {
    x += q.x;
    y += q.y;
    s += std::sin(q.yaw);
    c += std::cos(q.yaw);
  }
  const double n = static_cast<double>(p.size());
  return {x / n, y / n, std::atan2(s, c)};
}

Pose2 back_off(const Pose2 & p, double back)
{
  return {p.x - back * std::cos(p.yaw), p.y - back * std::sin(p.yaw), p.yaw};
}

double max_spread(const std::vector<Pose2> & p, const Pose2 & mean)
{
  double m = 0;
  for (const auto & q : p) {m = std::max(m, std::hypot(q.x - mean.x, q.y - mean.y));}
  return m;
}

uint8_t Grid::at_xy(double x, double y) const
{
  const int col = static_cast<int>(std::floor((x - ox) / res));
  const int row = h - 1 - static_cast<int>(std::floor((y - oy) / res));
  if (col < 0 || row < 0 || col >= w || row >= h) {return 205;}
  return px[static_cast<size_t>(row) * w + col];
}

Grid load_grid(const std::string & map_yaml_text, const std::string & pgm)
{
  Grid g;
  const YAML::Node m = YAML::Load(map_yaml_text);
  g.res = m["resolution"].as<double>();
  g.ox = m["origin"][0].as<double>();
  g.oy = m["origin"][1].as<double>();
  // P5 머리: P5 w h max (주석 줄 가능) 한 칸 띄고 바이트
  size_t i = 0;
  auto token = [&]() {
      std::string t;
      while (i < pgm.size()) {
        if (pgm[i] == '#') {
          while (i < pgm.size() && pgm[i] != '\n') {++i;}
        } else if (std::isspace(static_cast<unsigned char>(pgm[i]))) {
          if (!t.empty()) {break;}
          ++i;
        } else {
          t += pgm[i++];
        }
      }
      return t;
    };
  if (token() != "P5") {throw std::runtime_error("pgm 이 P5 가 아님");}
  g.w = std::stoi(token());
  g.h = std::stoi(token());
  if (std::stoi(token()) != 255) {throw std::runtime_error("pgm 최대값이 255 가 아님");}
  ++i;                                                     // 머리 끝 한 칸
  if (pgm.size() < i + static_cast<size_t>(g.w) * g.h) {throw std::runtime_error("pgm 크기가 모자람");}
  g.px.assign(pgm.begin() + static_cast<long>(i), pgm.begin() + static_cast<long>(i) + g.w * g.h);
  return g;
}

double body_clearance(const Grid & g, double x, double y, double yaw, double hl, double hw)
{
  const double c = std::cos(yaw), s = std::sin(yaw);
  double best = std::numeric_limits<double>::infinity();
  for (int row = 0; row < g.h; ++row) {
    for (int col = 0; col < g.w; ++col) {
      if (g.px[static_cast<size_t>(row) * g.w + col] != 0) {continue;}
      const double X = g.ox + (col + 0.5) * g.res, Y = g.oy + (g.h - 1 - row + 0.5) * g.res;
      const double dx = X - x, dy = Y - y;
      const double qx = std::fabs(c * dx + s * dy) - hl, qy = std::fabs(-s * dx + c * dy) - hw;
      const double d = std::hypot(std::max(qx, 0.0), std::max(qy, 0.0)) + std::min(std::max(qx, qy), 0.0);
      best = std::min(best, d);
    }
  }
  return best - g.res / 2;
}

double point_clearance(const Grid & g, double x, double y)
{
  double best = std::numeric_limits<double>::infinity();
  for (int row = 0; row < g.h; ++row) {
    for (int col = 0; col < g.w; ++col) {
      if (g.px[static_cast<size_t>(row) * g.w + col] != 0) {continue;}
      best = std::min(best, std::hypot(g.ox + (col + 0.5) * g.res - x, g.oy + (g.h - 1 - row + 0.5) * g.res - y));
    }
  }
  return best - g.res / 2;
}

Spread spread_from_cov(double cxx, double cyy, double cyawyaw)
{
  return {std::sqrt(std::max(cxx, 0.0)) * 100, std::sqrt(std::max(cyy, 0.0)) * 100,
    std::sqrt(std::max(cyawyaw, 0.0)) * 180 / M_PI};
}

bool converged(const Spread & s, double xy_ok_cm, double yaw_ok_deg)
{
  return std::max(s.x_cm, s.y_cm) <= xy_ok_cm && s.yaw_deg <= yaw_ok_deg;
}

namespace
{
std::string trim(const std::string & s)
{
  const auto b = s.find_first_not_of(" \t");
  if (b == std::string::npos) {return "";}
  const auto e = s.find_last_not_of(" \t");
  return s.substr(b, e - b + 1);
}

std::string esc(const std::string & s)
{
  static const std::regex special(R"([.^$|()\[\]{}*+?\\])");
  return std::regex_replace(s, special, R"(\$&)");
}
}  // namespace

std::string set_area(const std::string & text, const std::string & name, const Pose2 & p, const std::string & note,
  bool via)
{
  char vals[96];
  if (via) {
    std::snprintf(vals, sizeof(vals), "x: %.3f, y: %.3f", p.x, p.y);
  } else {
    std::snprintf(vals, sizeof(vals), "x: %.3f, y: %.3f, yaw: %.3f", p.x, p.y, p.yaw);
  }
  const std::regex pat("^(\\s+)" + esc(name) + ":\\s*\\{([^}]*)\\}");
  std::vector<std::string> lines;
  {
    std::istringstream in(text);
    std::string l;
    while (std::getline(in, l)) {lines.push_back(l);}
  }
  const std::string tail = note.empty() ? "" : "   # " + note;
  for (auto & line : lines) {
    std::smatch m;
    if (std::regex_search(line, m, pat)) {
      std::string keep;
      std::istringstream kv(m[2].str());
      std::string item;
      while (std::getline(kv, item, ',')) {
        const std::string t = trim(item);
        if (t.empty()) {continue;}
        const std::string key = trim(t.substr(0, t.find(':')));
        if (key == "x" || key == "y" || key == "yaw") {continue;}
        keep += ", " + t;
      }
      line = m[1].str() + name + ": {" + vals + keep + "}" + tail;
      std::string out;
      for (const auto & l : lines) {out += l + "\n";}
      return out;
    }
  }
  std::string out;
  for (const auto & l : lines) {out += l + "\n";}
  return out + "  " + name + ": {" + vals + "}" + tail + "\n";
}

}  // namespace mobile_robot_navigation::goarea

namespace mobile_robot_navigation::goarea
{

std::vector<Transit> door_legs(const Areas & A, const std::vector<std::string> & names, std::vector<std::string> & rest)
{
  std::vector<Transit> out;
  std::vector<std::string> cur;
  for (size_t i = 0; i < names.size(); ++i) {
    if (i + 1 < names.size() && A.is_door(names[i], names[i + 1])) {
      out.push_back({cur, names[i], names[i + 1]});
      cur.clear();
      ++i;                                                   // b 는 곧게 가서 지남 (다시 들르지 않음)
    } else {
      cur.push_back(names[i]);
    }
  }
  rest = cur;
  return out;
}

double axle_body_clearance(const Grid & g, double x, double y, double yaw, double front, double back, double hw)
{
  const double off = (front - back) / 2;                     // 몸 가운데 = 축에서 off (뒤가 길면 음수)
  return body_clearance(g, x + off * std::cos(yaw), y + off * std::sin(yaw), yaw, (front + back) / 2, hw);
}

double transit_clearance(const Grid & g, const Pose2 & start, XY b, double front, double back, double hw, XY * worst)
{
  const double line = std::atan2(b.y - start.y, b.x - start.x);
  double best = std::numeric_limits<double>::infinity();
  auto look = [&](double x, double y, double yaw) {
      const double c = axle_body_clearance(g, x, y, yaw, front, back, hw);
      if (c < best) {
        best = c;
        if (worst) {*worst = {x, y};}
      }
    };
  const double d = std::atan2(std::sin(line - start.yaw), std::cos(line - start.yaw));
  const int nr = std::max(1, static_cast<int>(std::ceil(std::fabs(d) / (5.0 * M_PI / 180.0))));
  for (int k = 0; k <= nr; ++k) {look(start.x, start.y, start.yaw + d * k / nr);}
  const double L = std::hypot(b.x - start.x, b.y - start.y);
  const int ns = std::max(1, static_cast<int>(std::ceil(L / 0.05)));
  for (int k = 0; k <= ns; ++k) {
    look(start.x + (b.x - start.x) * k / ns, start.y + (b.y - start.y) * k / ns, line);
  }
  return best;
}

DoorGap door_gap(const std::vector<XY> & pts, double x0, double x1, double ymax, double wmin, double wmax)
{
  DoorGap g;
  double l = std::numeric_limits<double>::infinity(), r = -std::numeric_limits<double>::infinity();
  for (const auto & p : pts) {
    if (p.x < x0 || p.x > x1 || std::fabs(p.y) > ymax) {continue;}
    if (p.y > 0) {l = std::min(l, p.y);} else {r = std::max(r, p.y);}
  }
  if (!std::isfinite(l) || !std::isfinite(r)) {return g;}
  g.left = l;
  g.right = r;
  g.width = l - r;
  g.center = (l + r) / 2;
  g.ok = g.width >= wmin && g.width <= wmax;
  return g;
}

std::optional<double> door_center(const std::vector<XY> & pts, double W, double x0, double x1, double ymax, double near)
{
  double l = std::numeric_limits<double>::infinity(), r = -std::numeric_limits<double>::infinity();
  for (const auto & p : pts) {
    if (p.x < x0 || p.x > x1 || std::fabs(p.y) > ymax) {continue;}
    if (p.y > 0) {l = std::min(l, p.y);} else {r = std::max(r, p.y);}
  }
  const bool hl = std::isfinite(l), hr = std::isfinite(r);
  if (hl && hr && l - r > W - 0.12 && l - r < W + 0.15) {return (l + r) / 2;}
  // 한쪽만: 몸에 가까운 쪽 (부딪힐 수 있는 쪽)
  const bool ul = hl && l < near, ur = hr && -r < near;
  if (ul && (!ur || l < -r)) {return l - W / 2;}
  if (ur) {return r + W / 2;}
  return std::nullopt;
}

double map_gap_width(const Grid & g, XY a, XY b, double max_half)
{
  const double L = std::hypot(b.x - a.x, b.y - a.y);
  if (L < 1e-6) {return 0;}
  const double ux = (b.x - a.x) / L, uy = (b.y - a.y) / L, nx = -uy, ny = ux, st = g.res / 2;
  double best = std::numeric_limits<double>::infinity();
  for (double s = 0; s <= L; s += g.res) {
    const double cx = a.x + s * ux, cy = a.y + s * uy;
    if (g.at_xy(cx, cy) == 0) {continue;}
    double w = 0;
    for (int side : {1, -1}) {
      double d = 0;
      while (d < max_half && g.at_xy(cx + side * d * nx, cy + side * d * ny) != 0) {d += st;}
      w += d;
    }
    best = std::min(best, w);
  }
  return best;
}

std::optional<double> face_yaw(const Pose2 & p, XY t, double min_turn, double min_dist)
{
  if (std::hypot(t.x - p.x, t.y - p.y) < min_dist) {return std::nullopt;}
  const double y = std::atan2(t.y - p.y, t.x - p.x);
  if (std::fabs(std::atan2(std::sin(y - p.yaw), std::cos(y - p.yaw))) <= min_turn) {return std::nullopt;}
  return y;
}

double rotate_clearance(const Grid & g, const Pose2 & p, double to_yaw, double front, double back, double hw)
{
  const double d = std::atan2(std::sin(to_yaw - p.yaw), std::cos(to_yaw - p.yaw));
  const int n = std::max(1, static_cast<int>(std::ceil(std::fabs(d) / (5.0 * M_PI / 180.0))));
  double best = std::numeric_limits<double>::infinity();
  for (int k = 0; k <= n; ++k) {best = std::min(best, axle_body_clearance(g, p.x, p.y, p.yaw + d * k / n, front, back, hw));}
  return best;
}

ApproachCmd approach_step(const Pose2 & p, double gx, double gy, double gyaw, double speed, double wmax, bool aligning)
{
  auto wrap = [](double a) {return std::atan2(std::sin(a), std::cos(a));};
  const double ux = std::cos(gyaw), uy = std::sin(gyaw);
  const double dx = gx - p.x, dy = gy - p.y;
  const double along = dx * ux + dy * uy;                    // 목적지까지 직선 방향으로 남은 거리
  ApproachCmd c;
  if (along < 0.015 || aligning) {
    c.aligning = true;
    const double e = wrap(gyaw - p.yaw);
    if (std::fabs(e) < 0.035) {c.done = true; return c;}
    c.w = std::clamp(1.2 * e, -wmax, wmax);
    if (std::fabs(c.w) < 0.12) {c.w = std::copysign(0.12, e);}
    return c;
  }
  // 직선 위 앞 점(0.25 m, 가까우면 짧게)을 보되, 직선과 이루는 각은 ±0.7 rad 까지만 (끝 가까이서 옆으로 벗어나 있으면 직선을 가파르게
  //   가로지르다 넘어가 크게 돎 → 엉덩이가 벽에 닿음. 12-17 밤 오프라인: 오픈암 pre 에서 10 cm 옆이면 -135° 까지 돌던 것)
  const double lat = -dx * uy + dy * ux;                      // 직선이 로봇 왼쪽으로 lat m (+)
  const double L = std::clamp(along, 0.15, 0.25);
  const double want = gyaw + std::clamp(std::atan2(lat, L), -0.7, 0.7);
  const double e = wrap(want - p.yaw);
  c.w = std::clamp(1.5 * e, -wmax, wmax);
  // 20° 넘게 틀어졌으면 제자리에서 먼저 돎 (앞으로 가며 크게 돌면 옆으로 밀려 끝에서 다시 크게 돎)
  c.v = std::fabs(e) > 0.35 ? 0.0 : speed * std::cos(e) * std::min(1.0, along / 0.10 + 0.3);
  if (c.v == 0.0 && std::fabs(c.w) < 0.12) {c.w = std::copysign(0.12, e);}
  return c;
}

double approach_clearance(const Grid & g, const Pose2 & start, double gx, double gy, double gyaw, double speed, double wmax,
  double front, double back, double hw, XY * worst, Pose2 * end)
{
  const double dt = 0.05;
  Pose2 p = start;
  double v0 = 0, w0 = 0, best = std::numeric_limits<double>::infinity();
  bool aligning = false;
  for (int k = 0; k < static_cast<int>(120.0 / dt); ++k) {
    const ApproachCmd c = approach_step(p, gx, gy, gyaw, speed, wmax, aligning);
    if (c.done) {break;}
    aligning = c.aligning;
    v0 += std::clamp(c.v - v0, -1.8 * dt, 1.8 * dt);
    w0 += std::clamp(c.w - w0, -2.0 * dt, 2.0 * dt);
    p.x += v0 * std::cos(p.yaw) * dt;
    p.y += v0 * std::sin(p.yaw) * dt;
    p.yaw += w0 * dt;
    if (k % 2 == 0) {                                          // 0.1 초마다 (5 mm 쯤 움직임)
      const double cl = axle_body_clearance(g, p.x, p.y, p.yaw, front, back, hw);
      if (cl < best) {
        best = cl;
        if (worst) {*worst = {p.x, p.y};}
      }
    }
  }
  if (end) {*end = p;}
  return best;
}

std::string bt_without_motion_recovery(const std::string & xml)
{
  std::string out = xml;
  for (const char * tag : {"Spin", "BackUp"}) {
    const std::regex pat(std::string(R"([ \t]*<)") + tag + R"(\b[^>]*/>[ \t]*\r?\n?)");
    const auto n = std::distance(std::sregex_iterator(out.begin(), out.end(), pat), std::sregex_iterator());
    if (n != 1) {throw std::runtime_error(std::string(tag) + " 복구를 " + std::to_string(n) + "곳에서 찾음 (1곳이어야 함)");}
    out = std::regex_replace(out, pat, "");
  }
  return out;
}

std::optional<Pose2> start_pose(const Areas & A, const DockState & s)
{
  if (s.kind != DockState::DOCKED) {return std::nullopt;}
  const Area * a = A.find(s.area);
  const Dock * d = a ? A.dock(a->dock) : nullptr;
  if (!d || d->origin.empty()) {return std::nullopt;}
  const Area * o = A.find(d->origin);
  if (!o || !o->ready || !o->has_yaw) {return std::nullopt;}
  return Pose2{o->x, o->y, o->yaw};
}

}  // namespace mobile_robot_navigation::goarea
