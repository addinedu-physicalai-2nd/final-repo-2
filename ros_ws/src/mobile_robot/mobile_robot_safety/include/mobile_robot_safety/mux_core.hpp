// 바퀴 중재 판단 로직 (ROS 없음, 단위 테스트 가능) — mux_core.py 를 C++ 로 그대로 옮김 (12-10, C++ 전환 ①).
// 실제 중재는 표준 twist_mux 가 한다. 여기는 twist_mux 와 같은 규칙으로 '보고·브레이크' 판단만.
// 파이썬과 같은지는 test/mux_golden.json (파이썬이 만든 정답)으로 gtest 가 확인한다.
#pragma once

#include <set>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace YAML { class Node; }

namespace mobile_robot_safety
{

// 팔 상태 (/arm/state) — mux_core.py 와 같은 목록
extern const std::vector<std::string> kArmMoving;   // 팔이 실제로 움직이는 중 → 바퀴 전부 막음
extern const std::vector<std::string> kArmBusy;     // 작업 중 → 다가가기·Nav2 막음 (kArmMoving 포함)
extern const std::vector<std::string> kArmFree;

// (팔 움직임 잠금, 팔 작업 잠금). 끊김(fresh=false)이면 use_arm 일 때 둘 다 잠금, 모르는 상태는 '움직임'(안전 쪽)
std::pair<bool, bool> arm_locks(const std::string & state, bool fresh, bool use_arm = true);

// 12-20: 팔 신호가 잠깐 끊겨도 바로 잠그지 않음.
//   끊긴 지 grace 초 안: 마지막 진짜 상태 그대로.  그 뒤: 마지막이 idle(home) 이면 idle (명령이 안 가니 팔은 못 움직임 → 주행 계속),
//   움직이던 중이면 모르는 상태(전부 잠금), 쥐고·받치던 중이면 offline(Nav2·다가가기만 잠금). 한 번도 안 왔으면 예전 그대로.
struct ArmHold
{
  enum Mode {LIVE, GRACE, HOME_KEEP, LOCKED};
  double grace{2.0};
  std::string last_real;
  double lost_since{-1.0};
  Mode mode{LIVE};
  // 돌려줌: arm_locks 에 넣을 (상태, fresh)
  std::pair<std::string, bool> step(const std::string & state, bool fresh, double now);
};

struct Entry
{
  std::string name;
  int priority{0};
  double timeout{0.0};
  std::string topic;
  double last_t{-1e9};
  bool data{false};   // 잠금만 씀
  bool expired(double now) const { return timeout > 0 && now - last_t > timeout; }
};

struct Config
{
  std::vector<Entry> sources;   // 우선순위 높은 순 (같으면 yaml 순서)
  std::vector<Entry> locks;
  bool use_stamped{true};       // 없으면 twist_mux 기본(true)
};

// twist_mux yaml → 설정. yaml 은 {노드이름: {ros__parameters: {topics:…, locks:…}}}
Config load_config(const YAML::Node & root);
Config load_config_file(const std::string & path);

struct Selection
{
  std::string active;                // 통과 중인 입력 ("" = 없음)
  std::string reason;                // 'arm_moving(mission,follow)' 또는 'stop_lock' 또는 ''
  std::vector<std::string> blocked;  // 막힌 입력 (우선순위 순)
  bool operator==(const Selection & o) const
  {
    return active == o.active && reason == o.reason && blocked == o.blocked;
  }
};

// twist_mux 와 같은 선택 규칙 (Jazzy 4.5 topic_handle.hpp)
class Mux
{
public:
  Mux(std::vector<Entry> sources, std::vector<Entry> locks);
  void feed(const std::string & name, double now);
  void set_lock(const std::string & name, bool on, double now);
  Selection select(double now) const;
  const std::vector<Entry> & sources() const { return sources_; }
  const std::vector<Entry> & locks() const { return locks_; }

private:
  Entry & find(std::vector<Entry> & v, const std::string & name);
  std::vector<Entry> sources_;
  std::vector<Entry> locks_;
};

// 'arm_moving(mission)' → '바퀴 막힘: mission ← 팔이 움직이는 중'. 정지(0)만 보내던 입력이 막힌 건 알리지 않음
std::string blocked_text(const std::string & reason, const std::set<std::string> * moving = nullptr);

// 잠금이 걸려 '방금까지 통과하던 입력'이 막히는 순간에만 0 을 dur 초 동안
class Brake
{
public:
  explicit Brake(double dur = 0.25, std::string name = "brake");
  bool step(double now, const std::string & active, const std::vector<std::string> & blocked);

private:
  double dur_;
  std::string name_;
  std::string prev_;   // "" = 파이썬 None
  double until_{-1e9};
};

}  // namespace mobile_robot_safety
