// mux_core.py 와 한 줄씩 같은 규칙 (주석의 '파이썬' = mobile_robot_safety/mux_core.py)
#include "mobile_robot_safety/mux_core.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <map>
#include <stdexcept>

namespace mobile_robot_safety
{

const std::vector<std::string> kArmMoving = {
  "moving_support", "moving_done", "moving_run", "moving_policy", "tracking"};
const std::vector<std::string> kArmBusy = {
  "moving_support", "moving_done", "moving_run", "moving_policy", "tracking",
  "supporting", "holding", "stopped", "error", "offline"};
const std::vector<std::string> kArmFree = {"idle"};

namespace
{
bool in(const std::vector<std::string> & v, const std::string & s)
{
  return std::find(v.begin(), v.end(), s) != v.end();
}
}  // namespace

std::pair<bool, bool> arm_locks(const std::string & state, bool fresh, bool use_arm)
{
  if (!fresh) {
    return use_arm ? std::make_pair(true, true) : std::make_pair(false, false);
  }
  if (in(kArmFree, state)) {
    return {false, false};
  }
  if (in(kArmBusy, state) && !in(kArmMoving, state)) {
    return {false, true};
  }
  return {true, true};   // 움직임 + 모르는 상태 (안전 쪽)
}

Config load_config(const YAML::Node & root)
{
  if (!root.IsMap() || root.size() == 0) {
    throw std::runtime_error("twist_mux 설정이 비었음");
  }
  const YAML::Node params = root.begin()->second["ros__parameters"];   // 파이썬: next(iter(cfg.values()))
  Config c;
  auto entries = [&](const char * key) {
      std::vector<Entry> out;
      const YAML::Node n = params[key];
      if (n && n.IsMap()) {
        for (auto it = n.begin(); it != n.end(); ++it) {   // yaml 순서 그대로
          Entry e;
          e.name = it->first.as<std::string>();
          e.priority = it->second["priority"].as<int>();
          e.timeout = it->second["timeout"].as<double>();
          e.topic = it->second["topic"].as<std::string>();
          out.push_back(e);
        }
      }
      // 파이썬 sorted(key=-priority) 는 안정 정렬 → 같은 우선순위는 yaml 순서
      std::stable_sort(out.begin(), out.end(),
        [](const Entry & a, const Entry & b) {return a.priority > b.priority;});
      return out;
    };
  c.sources = entries("topics");
  c.locks = entries("locks");
  if (params["use_stamped"]) {
    c.use_stamped = params["use_stamped"].as<bool>();
  }
  return c;
}

Config load_config_file(const std::string & path)
{
  return load_config(YAML::LoadFile(path));
}

Mux::Mux(std::vector<Entry> sources, std::vector<Entry> locks)
: sources_(std::move(sources)), locks_(std::move(locks)) {}

Entry & Mux::find(std::vector<Entry> & v, const std::string & name)
{
  for (auto & e : v) {
    if (e.name == name) {
      return e;
    }
  }
  throw std::out_of_range("모르는 이름: " + name);   // 파이썬 KeyError 와 같음
}

void Mux::feed(const std::string & name, double now)
{
  find(sources_, name).last_t = now;
}

void Mux::set_lock(const std::string & name, bool on, double now)
{
  Entry & lk = find(locks_, name);
  lk.data = on;
  lk.last_t = now;
}

Selection Mux::select(double now) const
{
  // 잠긴 잠금 중 가장 높은 우선순위 (같으면 앞쪽 = 파이썬 max 의 첫 번째)
  const Entry * top = nullptr;
  for (const auto & lk : locks_) {
    if ((lk.data || lk.expired(now)) && (top == nullptr || lk.priority > top->priority)) {
      top = &lk;
    }
  }
  const int lock_p = top ? top->priority : 0;
  Selection s;
  const Entry * best = nullptr;
  for (const auto & src : sources_) {
    if (src.expired(now)) {
      continue;
    }
    if (src.priority < lock_p) {
      s.blocked.push_back(src.name);
    } else if (best == nullptr || src.priority > best->priority) {
      best = &src;
    }
  }
  s.active = best ? best->name : "";
  if (top) {
    s.reason = top->name;
    if (!s.blocked.empty()) {
      s.reason += "(";
      for (size_t i = 0; i < s.blocked.size(); ++i) {
        s.reason += (i ? "," : "") + s.blocked[i];
      }
      s.reason += ")";
    }
  }
  return s;
}

std::string blocked_text(const std::string & reason, const std::set<std::string> * moving)
{
  static const std::map<std::string, std::string> ko = {
    {"stop_lock", "멈춤 잠금"}, {"arm_moving", "팔이 움직이는 중"}, {"arm_lock", "팔 작업 중"}};
  const auto open = reason.find('(');
  if (open == std::string::npos) {
    return "";
  }
  const std::string why = reason.substr(0, open);
  std::string inner = reason.substr(open + 1);
  while (!inner.empty() && inner.back() == ')') {   // 파이썬 rstrip(')')
    inner.pop_back();
  }
  std::string who;
  size_t start = 0;
  while (start <= inner.size()) {
    const size_t comma = inner.find(',', start);
    const std::string w = inner.substr(start, comma == std::string::npos ? std::string::npos : comma - start);
    if (moving == nullptr || moving->count(w)) {
      who += (who.empty() ? "" : ",") + w;
    }
    if (comma == std::string::npos) {
      break;
    }
    start = comma + 1;
  }
  if (moving != nullptr && who.empty()) {
    return "";
  }
  const auto k = ko.find(why);
  return "바퀴 막힘: " + who + " ← " + (k == ko.end() ? why : k->second);
}

Brake::Brake(double dur, std::string name)
: dur_(dur), name_(std::move(name)) {}

bool Brake::step(double now, const std::string & active, const std::vector<std::string> & blocked)
{
  if (!prev_.empty() && prev_ != name_ &&
    std::find(blocked.begin(), blocked.end(), prev_) != blocked.end())
  {
    until_ = now + dur_;
  }
  prev_ = active;
  return now < until_;
}

std::pair<std::string, bool> ArmHold::step(const std::string & state, bool fresh, double now)
{
  if (fresh && state != "offline" && !state.empty()) {
    last_real = state;
    lost_since = -1.0;
    mode = LIVE;
    return {state, true};
  }
  if (last_real.empty()) {   // 켠 뒤 아직 한 번도 안 옴: 예전 규칙
    mode = LIVE;
    return {state, fresh};
  }
  if (lost_since < 0) {lost_since = now;}
  if (now - lost_since < grace) {
    mode = GRACE;
    return {last_real, true};
  }
  if (in(kArmFree, last_real)) {
    mode = HOME_KEEP;
    return {last_real, true};
  }
  mode = LOCKED;
  if (in(kArmMoving, last_real)) {return {"?", true};}   // 모르는 상태 = 전부 잠금
  return {"offline", true};
}

}  // namespace mobile_robot_safety
