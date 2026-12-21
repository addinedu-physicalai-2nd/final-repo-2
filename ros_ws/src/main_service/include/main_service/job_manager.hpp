// 작업 관리 (ROS 없음 → gtest 로 시험). main_node 가 ROS·HTTP 와 이어 준다.
//
//   VoiceIntent ─submit()─▶ 작업 큐 (모바일이 한 대라 한 번에 하나) ─send()─▶ TaskCommand (모듈)
//   TaskEvent   ─on_event()─▶ 지금 단계가 끝나면 다음 단계
//   MobileSlotState ─on_slots()─▶ 모바일 칸 장부 (공구가 실려 있나)
//
// 작업은 시작할 때 계획(plan)을 세우고 그 순서대로 간다. 계획 한 줄 = 단계 묶음 (명령 1~2개를 동시에, 다 끝나야 다음 줄)
// 같은 계획을 관제 UI 가 그대로 그린다 (to_json 의 plan)
// 모바일 공구 칸: 1 = 주슬롯 (핑키 가운데, OMX 가 넣고 뺌), 2 = 보조슬롯 (바깥, 오픈암 오른팔이 집는 곳). 공구는 한 번에 하나
// 작업 종류
//   product (부품 N개): mobile go_area(assembly) → assembly deliver(N) → mobile go_area(dest) | come_to_person
//   tool    (공구 가져오기 Y): 이미 실려 있으면 mobile go_area(dest)
//      다른 공구 X 가 실려 있으면 먼저 반납: mobile go_area(openarm) → [X 가 주슬롯이면] mobile move_to_aux(X)
//                                         → openarm hang_tool(X, 칸 2)
//      openarm pick_tool(Y) ∥ mobile go_area(openarm)   (왼팔 → 오른팔 트레이 → 트레이를 오른쪽으로 빼고 대기)
//      → mobile take_from_tray(Y, 칸 1)                 (OMX 가 트레이에서 집어 최고점에서 들고 기다림 = WAIT_CLEAR)
//          └ 모바일이 들고 기다리면 openarm tray_home → 끝나면 mobile confirm (트레이 치웠음) → OMX 가 주슬롯에 넣음
//      → mobile come_to_person                          (구역을 말했으면 go_area(그 구역) 으로 끝)
//      → mobile fetch_tool(Y, 칸 1)                     (사람 앞에서 OMX 가 주슬롯 공구를 들어 줌)
//   return  (반납 X):   위 반납 부분만. 끝나면 모바일은 오픈암 앞(홈)에 있음
//   simple  (한 단계): store_tool · support_tray · arm_home · come_to_person · go_area · (조립) assemble
//   바로 보냄 (큐 안 거침): done → mobile confirm (받쳐 주기 같은 하던 일을 끝내는 말이라 기다리면 안 됨)
//   stop: 지금 작업 취소 (그 단계 모듈에 cancel) + 기다리는 작업 모두 취소
#pragma once

#include <deque>
#include <functional>
#include <map>
#include <string>
#include <utility>
#include <vector>

namespace main_service
{

// TaskEvent.state 와 같은 값
enum EventState : int { ACCEPTED = 0, RUNNING = 1, SUCCEEDED = 2, FAILED = 3, CANCELED = 4, REJECTED = 5 };

struct Intent
{
  std::string utterance_id, station_id, module, text, action, tool, area, source;
  int slot = -1;
  int count = 0;
};

struct Cmd
{
  std::string task_id, job_id, module_id, station_id, type, tool, area, target_task_id, utterance_id;
  int slot = -1;
  int count = 0;
};

struct Event
{
  std::string task_id, module_id, stage, message;
  int state = ACCEPTED;
  double progress = -1.0;
};

struct JobConfig
{
  std::string id_prefix = "c";              // task_id 앞부분. main_node 가 켤 때 시각으로 정함 (다시 켜도 task_id 가 안 겹치게)
  std::string assembly_area = "assembly";   // 모바일 go_area 의 area: 조립 셀 앞 도킹
  std::string openarm_area = "openarm";     // 모바일 go_area 의 area: 오픈암 앞 도킹
  std::vector<std::string> go_areas = {"workspace"};   // 사람이 말로 부르는 구역 ("작업장으로 와"). assembly·openarm 은 main 이 작업 순서로만
  double resend_s = 1.0;                    // ACCEPTED 가 안 오면 같은 task_id 로 다시 보내는 간격
  int resend_max = 5;                       // 이만큼 보내도 ACCEPTED 가 없으면 작업 실패 (모듈 꺼짐)
  std::string tool_dest = "";               // 공구 가져오기에서 구역을 안 말했을 때. "" = 사람에게 와서 들어 줌 (fetch_tool)
  int max_count = 10;
  int n_slots = 2;                          // 모바일 공구 칸 수: 1 = 주슬롯, 2 = 보조슬롯 (MobileSlotState 를 받기 전 기본)
  std::vector<std::string> slots_init;      // 켤 때 모바일 칸 (예: {"driver", ""}). 비면 n_slots 개 빈 칸
  // 모바일 주차 시험: 모바일이 오픈암 앞에 세워져 있고 바퀴를 안 씀 (팔만). 켜면 모바일 위치 = openarm,
  // 공구 가져오기는 주슬롯에 넣으면 끝 (사람에게 가기·들어 주기 없음), 모바일을 움직이는 작업은 실패로 받지 않음
  bool mobile_parked = false;
  bool tray_out = false;                    // 공구 집기 (yaml 기본 true): 오픈암 pick_tool 은 right_receive 까지, 모바일 도킹 뒤 tray_out 으로 모바일 쪽 (false = 예전 한 번에)
  // 트레이 받기: 오픈암 tray_home 이 이 stage 를 알리면 모바일에 confirm (트레이가 OMX 길에서 비켜난 때). "" = tray_home 이 끝난 뒤
  std::string take_confirm_stage = "";

  // 단계 시간 제한 (ACCEPTED 뒤). 모듈이 받고 나서 죽거나 끝없이 시도하면 큐 전체가 막히는 걸 막음
  std::map<std::string, double> step_timeout_s = {   // type → 초. 0 = 제한 없음 (사람이 끝내는 일)
    {"go_area", 180.0}, {"come_to_person", 120.0}, {"store_tool", 120.0}, {"arm_home", 60.0},
    {"deliver", 180.0}, {"assemble", 0.0}, {"support_tray", 0.0},
    {"pick_tool", 180.0}, {"tray_out", 90.0}, {"tray_home", 120.0}, {"hang_tool", 180.0}, {"take_from_tray", 300.0}, {"move_to_aux", 90.0},
    {"fetch_tool", 120.0}};
  double default_step_timeout_s = 120.0;    // 표에 없는 type
  double module_silence_s = 5.0;            // 지금 단계 모듈의 ModuleState 가 이만큼 안 오면 실패 (꺼짐·끊김). 0 = 안 봄
};

// 모듈 상태 (ModuleState 요약). JobManager 는 지금 단계 모듈만 본다
struct ModuleView
{
  int state = -1;                           // ModuleState.state (IDLE 0 RUNNING 1 WAITING 2 ERROR 3 PAUSED 4), -1 = 못 받음
  std::string task_id, message;
  double seen = -1.0;                       // 마지막으로 받은 시각
};

enum class JobStatus { Queued, Running, Succeeded, Failed, Canceled };

// 보내는 명령 하나의 진행 (단계 묶음 안에서 명령마다 따로)
struct StepRun
{
  Cmd cmd;
  bool accepted = false;
  bool held = false;                        // 모듈이 PAUSED 라 아직 안 보냄 (풀리면 보냄)
  bool done = false;
  int tries = 0;
  double last_sent = 0.0;
  double started = 0.0;                     // 처음 보낸 시각 (모듈이 PAUSED 인 동안은 뒤로 밀림)
  bool hold = false;                        // 줄의 on_hold 명령 (모바일이 들고 기다릴 때 보낸 것)
  std::string stage;
};

// 계획 한 줄: 같이 보낼 명령들 (template: task_id 없음). key 는 끝났을 때 장부를 고치는 데 씀
struct PlanStep
{
  std::string key;                          // go_assembly deliver go_dest come go_openarm move_aux hang pick take tray_home simple
  std::string label;                        // 화면용 "오픈암: 망치 집어 트레이로"
  std::vector<Cmd> cmds;
  std::vector<Cmd> on_hold;                 // 이 줄의 모바일 명령이 '들고 기다림'(WAIT_CLEAR)을 알리면 보낼 명령. 다 끝나면 모바일에 confirm
  std::string tool;                         // 이 줄이 다루는 공구 (반납 X / 가져오기 Y)
  int status = 0;                           // 0 대기 1 진행 2 끝 3 실패 4 취소
};

struct Job
{
  std::string id, kind, title;              // kind: product / tool / simple
  Intent in;
  JobStatus status = JobStatus::Queued;
  int phase = 0;                            // 지금 계획 줄 번호
  int step_no = 0;
  std::string tool;
  int slot = -1;
  int count = 1;
  int product = 0;                          // 공구와 같이 가져올 완성품 개수 (0 = 공구만). 있으면 조립 셀 → 오픈암 → dest 한 번에
  std::string dest;                         // 가져간 뒤 갈 곳. "" = 말한 사람에게 (come_to_person), "workspace" = 작업장 (go_area)
  std::vector<PlanStep> plan;               // 시작할 때 세움 (장부·모바일 위치 기준)
  std::vector<StepRun> cur;                 // 지금 줄에서 보낸 명령들 (비면 단계 없음)
  bool hold_sent = false;                   // 지금 줄의 on_hold 를 보냄
  bool confirm_sent = false;                // 지금 줄에서 모바일 confirm 을 보냄
  std::string stage, message;
  std::vector<std::string> history;         // "mobile go_area(assembly) ✓" …
  double created = 0.0, finished = 0.0;
};

class JobManager
{
public:
  using Send = std::function<void (const Cmd &)>;
  using Log = std::function<void (const std::string &)>;
  using OnJob = std::function<void (const Job &)>;
  using Say = std::function<void (const std::string &)>;   // 모바일 스피커로 말하기 (/robot/say)   // 작업이 시작·끝날 때 (DBManager 기록용)

  JobManager(JobConfig cfg, Send send, Log log);

  // 음성 의도 → 작업 id ("" = 받지 않음, 이유는 log). now: 초 (단조 시계)
  std::string submit(const Intent & in, double now);
  void on_event(const Event & ev, double now);
  void on_slots(const std::vector<std::string> & slot_tool, bool known, double now);
  void on_module_state(const std::string & module, int state, const std::string & task_id,
    const std::string & message, double now);
  void tick(double now);                    // 다시 보내기·기다림 시간 확인 (주기적으로)

  void set_on_job(OnJob f) {on_job_ = std::move(f);}
  void set_say(Say f) {say_ = std::move(f);}

  std::string to_json() const;              // 관제·디버그용 상태
  // 명령 종류(D, A, TB …)의 마지막 작업 번호를 정함 (나중에 DB 에 남긴 번호에서 이어 매길 때). 다음은 last + 1
  void set_job_seq(const std::string & kind, int last) {job_seq_[kind] = last;}
  const Job * current() const { return cur_.empty() ? nullptr : &jobs_.at(cur_); }
  const Job * job(const std::string & id) const;
  size_t queued() const { return queue_.size(); }
  const std::vector<std::string> & slots() const { return slot_tool_; }
  static constexpr const char * kPerson = "person";
  const std::string & mobile_at() const { return mobile_at_; }   // 모바일이 마지막으로 도착한 구역 ("person" = 사람 앞, "" = 모름)
  void set_mobile_at(const std::string & area) {mobile_at_ = area;}

private:
  void start_next(double now);
  void advance(Job & j, double now);        // 지금 phase 줄의 명령들 보내기 (없으면 끝)
  void send_run(Job & j, StepRun & r, double now);
  void send_hold(Job & j, double now);      // 지금 줄의 on_hold 명령 보내기 (한 번만)
  void send_confirm(Job & j, const std::string & why);   // 모바일 confirm (트레이 치웠음, 한 번만)
  Cmd to_dest(const Job & j) const;
  std::string load_answer() const;
  std::string dest_label(const Job & j) const;
  bool build_plan(Job & j, double now);     // false = 시작 못 함 (이유는 finish 로)
  void add_return(Job & j, const std::string & tool, int slot, bool & docked);
  void step_done(Job & j, PlanStep & p);    // 줄이 끝났을 때 장부·위치 고치기
  Cmd tmpl(const std::string & module, const std::string & type) const;
  void finish(Job & j, JobStatus st, const std::string & msg, double now);
  Cmd make(const Job & j, const std::string & module, const std::string & type);
  void cancel_step(Job & j);                // 지금 줄에서 안 끝난 명령마다 그 모듈에 cancel(target_task_id) (큐 밖 명령)
  double step_limit(const std::string & type) const;
  bool module_paused(const std::string & module) const;
  int slot_of(const std::string & tool) const;
  int empty_slot() const;
  std::string new_task_id();               // 모듈 명령 이름: <id_prefix><번호>. 명령마다 하나 (단계·됐어·취소 모두)
  std::string new_job_id(const std::string & kind);   // 사람 명령 번호: D1, TB3 …

  JobConfig cfg_;
  Send send_;
  Say say_;
  Log log_;
  OnJob on_job_;
  std::map<std::string, Job> jobs_;
  std::vector<std::string> order_;          // 만든 순서 (상태 보여 주기)
  std::deque<std::string> queue_;
  std::string cur_;
  std::map<std::string, std::string> side_; // 큐 밖 명령 task_id → 설명 (confirm, cancel)
  std::vector<std::string> slot_tool_;
  std::string mobile_at_;
  std::map<std::string, ModuleView> modules_;
  double last_tick_ = -1.0;
  bool slots_known_ = false;
  int seq_ = 0;                             // task_id 번호
  std::map<std::string, int> job_seq_;      // 명령 종류별 작업 번호. 켤 때 0부터 (나중에 DB 에서 이어받기: set_job_seq)
};

const char * status_name(JobStatus s);

}  // namespace main_service
