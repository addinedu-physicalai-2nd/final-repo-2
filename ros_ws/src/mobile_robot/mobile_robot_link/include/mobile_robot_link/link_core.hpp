// 팀 서버 연결 판단 (ROS 없음, 12-14): 팀 공용 메시지(factory_interfaces) ↔ 모바일 안쪽.
//
//   main_service ─ /mobile/task/command (TaskCommand) ─▶ 여기 ─▶ /mission/request · /arm/support·done·stop ·
//                                                              /person/select → /follow/enable · /robot/stop_lock
//   main_service ◀ /mobile/task/event (TaskEvent)   ◀── 여기 ◀ /mission/event (task_id 결과) · /arm/state · /follow/state
//   main_service ◀ /mobile/state (ModuleState)       ◀── 여기 ◀ /mission/state · /arm/state
//
// 하는 일은 음성 명령 해석(command_node)과 같은 길: 같은 type 은 같은 안쪽 동작 (서버로 와도 말로 와도 똑같이 움직임).
// 조립 셀 assembly_robot_link (ServerAgent) 와 같은 규칙: 모르는 type → REJECTED, 같은 task_id 는 한 번만, 다른 모듈 것은 무시.
// 다른 점: 모바일은 한 번에 하나 → 하는 중에 온 작업은 REJECTED (main_service 가 한 번에 하나씩 보냄).
// 판단만 여기 (입력 → 할 일·보낼 이벤트), ROS 는 노드가 (link_node.cpp).
#pragma once

#include <cstdint>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace mobile_robot_link
{

// factory_interfaces 의 값과 같은 숫자
namespace ev
{
constexpr uint8_t ACCEPTED = 0, RUNNING = 1, SUCCEEDED = 2, FAILED = 3, CANCELED = 4, REJECTED = 5;
}
namespace ms
{
constexpr uint8_t IDLE = 0, RUNNING = 1, WAITING = 2, ERROR = 3, PAUSED = 4;
}

struct Command                      // TaskCommand 에서 쓰는 것
{
  std::string task_id, module_id, type, tool, area, target_task_id;
  int slot = -1;
};

struct Event                        // TaskEvent
{
  std::string task_id;
  uint8_t state = ev::ACCEPTED;
  std::string stage;
  float progress = -1.0f;
  std::string message;
};

struct State                        // ModuleState
{
  uint8_t state = ms::IDLE;
  std::string task_id, message;
  uint32_t queue_len = 0;
};

// 노드가 할 일
struct Action
{
  enum Kind { MISSION, ARM, SELECT, FOLLOW, LOCK, GO_AREA, GO_CANCEL } kind;
  std::string text;                 // MISSION: /mission/request JSON, ARM: support / done / stop, GO_AREA: 자리 이름
  bool flag = false;                // FOLLOW·LOCK: true / false
};

struct Out
{
  std::vector<Action> actions;
  std::vector<Event> events;
  std::vector<std::string> logs;
  std::vector<std::string> says;    // 로봇 스피커 (/robot/say). 마이크가 5090 이라 서버 명령의 대답은 모바일이 말함 (12-16)
};

class LinkCore
{
public:
  explicit LinkCore(std::string module_id = "mobile") : module_id_(std::move(module_id)) {}

  Out on_command(const Command & c);
  Out on_mission_state(const std::string & s);
  Out on_mission_event(const std::string & json);         // {"task","event","message"}
  Out on_arm_state(const std::string & s);
  Out on_follow_state(const std::string & s);
  // 노드가 부른 서비스의 답 (support / done / select / follow)
  Out on_service(const std::string & name, bool ok, const std::string & message);
  // go_area (12-16): 노드가 돌린 go_area 프로그램의 단계 (이동·도킹 …) 와 끝 (종료 코드 0 = 도착·도킹 완료)
  Out on_go_area_stage(const std::string & stage, const std::string & message);
  Out on_go_area_exit(int code, const std::string & last_line);
  // 도착·도킹까지 되는 자리 (나머지는 REJECTED). 노드 파라미터 go_areas
  void set_go_areas(const std::set<std::string> & a) {go_areas_ = a;}

  State state() const;
  const std::string & module_id() const {return module_id_;}

  static std::string stage_name(const std::string & mission_state);   // PICK → 집기 …
  // go_area 출력 한 줄 → 단계 (없으면 ""): ↩️ 빠지기 · 🧭 경로 · 🚗 이동 · ✅ …도착 · 🔌 도킹
  static std::string go_area_stage(const std::string & line);
  static std::string area_word(const std::string & area);   // assembly → 조립대 …

private:
  struct Task
  {
    std::string id, type;
    bool finished = false, cancel_requested = false;
  };
  std::string module_id_;
  std::optional<Task> active_;
  std::set<std::string> seen_, go_areas_{"assembly"};
  std::string mission_ = "IDLE", arm_ = "", follow_ = "", last_stage_, go_area_;

  bool mission_busy() const;
  static Event make(const std::string & id, uint8_t st, const std::string & stage, float prog, const std::string & msg);
  void finish(Out & o, uint8_t st, const std::string & msg);
};

}  // namespace mobile_robot_link
