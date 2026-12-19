// 모바일 로봇 현장 화면 판단 (ROS 없음, 12-17 밤). 조립 셀 assembly_robot_link 의 현장 화면·main_service 관제 화면과 같은 틀.
//
//   화면(web/index.html) ── GET /api/state ──▶ HmiCore::state()  ◀── 노드가 넣어 줌: /mobile/state·/mobile/task/event (link),
//                                                                   /mission/state·/arm/state·/follow/state·/robot/event·/robot/say,
//                                                                   지도 위 몸 (TF map→base), 도킹 상태 파일, go_area 서버 켜짐
//   화면 ── POST /api/command {"type":…} ──▶ HmiCore::command() ──▶ 노드가 /mobile/task/command (TaskCommand) 로 보냄
//
// 명령은 팀 서버(main_service)와 **같은 길**(TaskCommand → mobile_robot_link)로만 보냄: 서버로 와도, 말로 와도, 화면으로 와도 똑같이 움직이고
// 같은 규칙(하는 중이면 REJECTED, 팔이 제자리 아니면 go_area REJECTED)을 따름. 화면이 로봇을 따로 움직이는 길은 없음.
#pragma once

#include <cstdint>
#include <deque>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "mobile_robot_mission/json.hpp"

namespace mobile_robot_hmi
{

using Json = mobile_robot_mission::Json;

// TaskCommand 에 넣을 것 (factory_interfaces/msg/TaskCommand 와 같은 이름)
struct Cmd
{
  std::string task_id, type, tool, area, target_task_id;
  int32_t slot = -1;       // -1 = 없음 (TaskCommand 와 같음)
};

struct CmdResult
{
  bool ok = false;
  std::string error;       // ok=false 일 때 사람이 읽는 이유
  Cmd cmd;
};

class HmiCore
{
public:
  static constexpr size_t kLog = 80;

  // ---------- 입력 (노드가 부름). now = 초 (노드 시계) ----------
  void on_module_state(uint8_t state, const std::string & task_id, const std::string & message, uint32_t queue, double now);
  void on_task_event(const std::string & task_id, uint8_t state, const std::string & stage, const std::string & message,
    double now);
  // /mobile/task/command (서버·화면 어디서 왔든): 작업 종류를 알아야 단계 틀(위→아래 흐름)을 그림
  void on_task_command(const std::string & task_id, const std::string & type, const std::string & area,
    const std::string & tool, int32_t slot, const std::string & job_id, double now);
  void on_mission_state(const std::string & s) {mission_ = s;}
  void on_arm_state(const std::string & s) {arm_ = s;}
  void on_follow_state(const std::string & s) {follow_ = s;}
  // /robot/event (JSON {"icon","text","src"}): 경고·오류만 로그에 (나머지 진행은 '지금 하는 일' 단계로 보임, 12-19 로그 간결)
  void on_robot_event(const std::string & s, double now);
  void on_say(const std::string & s, double now) {log(now, "say", s);}
  // 상판: 칸에 실린 공구는 main_service 장부 (GET <main>/api/state 의 slots, 12-19 '원래 로직대로') — ok=false 면 메인 연결 안 됨
  void set_main_slots(bool ok, const std::vector<std::string> & slots, double now);
  void on_pose(double x, double y, double yaw, double now);
  void set_dock_state(const std::string & text) {dock_ = text;}
  void set_go_area_ready(bool r) {go_area_ready_ = r;}
  void set_camera(bool has_frame, double age_s) {cam_ = has_frame; cam_age_ = age_s;}

  // ---------- 출력 ----------
  // 화면이 1초마다 받는 상태 전체
  Json state(double now) const;
  // 화면 명령 → TaskCommand. task_id 는 노드가 만들어 넘김 ("hmi-…"). 모르는 type·빠진 값은 ok=false + 이유 (보내지 않음)
  CmdResult command(const Json & body, const std::string & task_id) const;
  // 화면에서 보낸 명령도 로그에 (누가 무엇을)
  void note_command(const Cmd & c, double now);

  // 말로 보이게
  static std::string module_state_word(uint8_t s);    // IDLE → 대기 …
  static std::string event_state_word(uint8_t s);     // ACCEPTED → 받음 …
  static std::string mission_word(const std::string & s);   // PICK → 집기 … (link_core 와 같은 표)
  static std::string area_word(const std::string & a);      // assembly → 조립대 …
  static std::string arm_word(const std::string & s);       // idle → 제자리 …
  static const std::vector<std::string> & tools();          // main_service 화면과 같은 공구
  // 작업 종류마다 위→아래 단계 틀 (go_area 피드백·link 의 임무 단계 이름과 같은 말). 모르는 단계는 그 뒤에 붙임
  static std::vector<std::string> steps_for(const std::string & type, const std::string & area);
  static std::string job_title(const std::string & type, const std::string & area, const std::string & tool, int32_t slot);

private:
  struct Line {double t; std::string kind, text;};
  void log(double now, const std::string & kind, const std::string & text);

  // link (/mobile/state)
  bool link_seen_ = false;
  double link_t_ = -1e9;
  uint8_t mstate_ = 0;
  std::string mtask_, mmsg_;
  uint32_t mqueue_ = 0;
  // 마지막 작업 (/mobile/task/event)
  std::string ev_task_, ev_stage_, ev_msg_;
  uint8_t ev_state_ = 255;
  std::vector<std::string> stages_;          // 지금 작업에서 지나온 단계 (순서대로, 같은 것 한 번)
  std::vector<double> stage_t_;              // 각 단계를 처음 본 시각
  double ev_t_ = 0;                          // 마지막 이벤트 시각
  struct Job {std::string type, area, tool, job_id; int32_t slot = -1; double t = 0;};
  std::map<std::string, Job> jobs_;          // task_id → 받은 명령 (최근 것만 남김)
  // 안쪽
  std::string mission_ = "IDLE", arm_, follow_, dock_;
  bool go_area_ready_ = false, cam_ = false;
  double cam_age_ = 1e9;
  std::optional<double> px_, py_, pyaw_;
  double pose_t_ = -1e9;
  std::deque<Line> lines_;
  // 상판
  bool main_ok_ = false;
  std::vector<std::string> main_slots_;
  double main_t_ = -1e9;
};

}  // namespace mobile_robot_hmi
