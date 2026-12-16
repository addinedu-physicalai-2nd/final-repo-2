// 서버 연결 (agent): 팀 공용 메시지 factory_interfaces ↔ 셀 안쪽 (mission 의 문자열 명령·JSON 상태)
//
//   main_service ─ /assembly/task/command (TaskCommand) ─▶ 여기 ─ "assemble <id>" ─▶ /mission/command
//   main_service ◀ /assembly/task/event   (TaskEvent)    ── 여기 ◀ /mission/event (작업 시작·끝)
//   main_service ◀ /assembly/state        (ModuleState)  ── 여기 ◀ /mission/state (JSON, 1 s + 바뀔 때)
//   main_service ◀ /assembly/tray         (AssemblyTrayState)
//
// type: assemble (count 개 → 큐 항목 <task_id>/1.. ), deliver (count 개 빅핑키에 싣기 → "deliver <id> <n>", 한 번에 하나),
//       cancel (target_task_id). 모르는 type → REJECTED
// 같은 task_id 가 다시 오면 무시. HMI·robot_cli 로 들어온 작업도 서버에 알림 (작업 생성 보고)
// 호출은 전부 노드 executor 스레드에서 (구독·타이머) → 잠금 없음
#pragma once

#include <factory_interfaces/msg/assembly_tray_state.hpp>
#include <factory_interfaces/msg/module_state.hpp>
#include <factory_interfaces/msg/task_command.hpp>
#include <factory_interfaces/msg/task_event.hpp>
#include <rclcpp/rclcpp.hpp>

#include <algorithm>
#include <chrono>
#include <functional>
#include <map>
#include <set>
#include <string>
#include <vector>

namespace assembly_robot_link
{

// mission JSON 에서 값 하나 꺼내기 (평평한 키만, 중첩은 from 으로 시작 위치)
inline std::string jstr(const std::string & js, const std::string & key, size_t from = 0)
{
  const std::string k = "\"" + key + "\":\"";
  const size_t a = js.find(k, from);
  if (a == std::string::npos) {
    return "";
  }
  std::string out;
  for (size_t i = a + k.size(); i < js.size(); ++i) {
    if (js[i] == '\\' && i + 1 < js.size()) {
      out += js[++i];
    } else if (js[i] == '"') {
      break;
    } else {
      out += js[i];
    }
  }
  return out;
}

inline double jnum(const std::string & js, const std::string & key, double def = 0.0, size_t from = 0)
{
  const std::string k = "\"" + key + "\":";
  const size_t a = js.find(k, from);
  if (a == std::string::npos) {
    return def;
  }
  try {
    return std::stod(js.substr(a + k.size(), 24));
  } catch (...) {
    return def;
  }
}

inline std::vector<bool> jbools(const std::string & js, const std::string & key, size_t from = 0)
{
  std::vector<bool> out;
  const std::string k = "\"" + key + "\":[";
  const size_t a = js.find(k, from);
  if (a == std::string::npos) {
    return out;
  }
  const size_t e = js.find(']', a);
  const std::string body = js.substr(a + k.size(), e - a - k.size());
  for (size_t p = 0; p < body.size(); ) {
    if (body.compare(p, 4, "true") == 0) {
      out.push_back(true);
      p += 4;
    } else if (body.compare(p, 5, "false") == 0) {
      out.push_back(false);
      p += 5;
    } else {
      ++p;
    }
  }
  return out;
}

inline size_t jarr_len(const std::string & js, const std::string & key)
{
  const std::string k = "\"" + key + "\":[";
  const size_t a = js.find(k);
  if (a == std::string::npos) {
    return 0;
  }
  const size_t e = js.find(']', a);
  const std::string body = js.substr(a + k.size(), e - a - k.size());
  return body.empty() ? 0 : static_cast<size_t>(std::count(body.begin(), body.end(), '"') / 2);
}

class ServerAgent
{
public:
  using TaskCommand = factory_interfaces::msg::TaskCommand;
  using TaskEvent = factory_interfaces::msg::TaskEvent;
  using ModuleState = factory_interfaces::msg::ModuleState;
  using Tray = factory_interfaces::msg::AssemblyTrayState;
  using Send = std::function<void (const std::string &)>;   // mission 명령 한 줄 보내기
  using Log = std::function<void (const std::string &)>;

  ServerAgent(rclcpp::Node * node, Send to_mission, Log log)
  : node_(node), to_mission_(std::move(to_mission)), log_(std::move(log))
  {
    module_id_ = node->declare_parameter("module_id", std::string("assembly"));
    station_id_ = node->declare_parameter("station_id", std::string(""));
    max_count_ = node->declare_parameter("max_count", 10);
    deliver_max_ = node->declare_parameter("deliver_max", 5);
    const std::string ns = "/" + module_id_;
    const auto latched = rclcpp::QoS(1).reliable().transient_local();
    ev_pub_ = node->create_publisher<TaskEvent>(ns + "/task/event", rclcpp::QoS(50).reliable());
    st_pub_ = node->create_publisher<ModuleState>(ns + "/state", latched);
    tray_pub_ = node->create_publisher<Tray>(ns + "/tray", latched);
    cmd_sub_ = node->create_subscription<TaskCommand>(ns + "/task/command", rclcpp::QoS(20).reliable(),
        [this](const TaskCommand & c) {on_command(c);});
    mev_sub_ = node->create_subscription<std_msgs::msg::String>("/mission/event", rclcpp::QoS(50).reliable(),
        [this](const std_msgs::msg::String & m) {on_mission_event(m.data);});
    timer_ = node->create_wall_timer(std::chrono::seconds(1), [this] {publish_state(true);});
    RCLCPP_INFO(node->get_logger(), "서버 연결: %s/{task/command → task/event, state, tray}", ns.c_str());
  }

  // 화면용: mission 이 쓰는 id (task_id, task_id/번호) → 작업 번호 (job_id). 안 끝난 서버 작업만. JSON 객체
  // (ROS 콜백 한 스레드에서만 불림: on_state 와 같음)
  std::string jobs_json() const
  {
    std::string o = "{";
    for (const auto & kv : tasks_) {
      const Task & t = kv.second;
      if (t.finished || t.job.empty()) {
        continue;
      }
      std::vector<std::string> ids = t.subs;
      if (std::find(ids.begin(), ids.end(), t.id) == ids.end()) {
        ids.push_back(t.id);
      }
      for (const auto & id : ids) {
        o += (o.size() > 1 ? ",\"" : "\"") + id + "\":\"" + t.job + "\"";
      }
    }
    return o + "}";
  }

  // /mission/state JSON 이 올 때마다 (노드가 불러 줌)
  void on_state(const std::string & js)
  {
    js_ = js;
    publish_state(false);
    publish_tray();
    // 지금 작업의 단계가 바뀌면 RUNNING(stage)
    const int step = static_cast<int>(jnum(js, "step", -1));
    const std::string sub = jstr(js, "task");
    const auto p = parent_.find(sub);
    // 6(준비 자세·다음)은 끝 이벤트로. 8(멈춤, 사람 확인 필요)은 이유를 message 로. 배달은 따로 (아래)
    if (p != parent_.end() && step != last_step_ && ((step >= 1 && step <= 5) || step == 8) &&
      tasks_[p->second].kind != "deliver")
    {
      Task & t = tasks_[p->second];
      if (!t.finished) {
        const double prog = (t.done + t.failed + t.canceled + (step == 8 ? 0.0 : (step - 1) / 5.0)) /
          std::max(1, t.total);
        event(t.id, TaskEvent::RUNNING, step_name(step), static_cast<float>(std::min(prog, 0.99)),
          step == 8 ? jstr(js, "message") : sub_text(t, sub));
      }
    }
    last_step_ = step;
    // 배달: 실은 개수가 바뀔 때마다 RUNNING
    const std::string did = jstr(js, "d_id");
    const int dd = static_cast<int>(jnum(js, "d_done", 0));
    const auto dt = tasks_.find(did);
    if (!did.empty() && dt != tasks_.end() && !dt->second.finished && dd != last_d_done_) {
      const int n = std::max(1, dt->second.count);
      event(did, TaskEvent::RUNNING, "배달", static_cast<float>(std::min(0.99, static_cast<double>(dd) / n)),
        std::to_string(dd) + "/" + std::to_string(n) + "개 실음");
    }
    last_d_done_ = did.empty() ? -1 : dd;
  }

  // HMI·robot_cli 에서 "assemble <id> <n>" (n ≥ 2): 작업 하나로 묶어 서버에 알림 → 큐에 넣을 항목들. 같은 id 면 빈 목록
  std::vector<std::string> add_local_task(const std::string & id, int n)
  {
    if (!seen_.insert(id).second) {
      return {};
    }
    Task t;
    t.id = id;
    t.total = n;
    for (int k = 1; k <= n; ++k) {
      t.subs.push_back(id + "/" + std::to_string(k));
      parent_[t.subs.back()] = id;
    }
    tasks_[id] = t;
    event(id, TaskEvent::ACCEPTED, "", 0.0f, "현장 명령 (HMI) 조립 " + std::to_string(n) + "개");
    return t.subs;
  }

private:
  struct Task
  {
    std::string id;
    std::string kind = "assemble";       // assemble / deliver
    std::string job;                       // 사람 명령 번호 (job_id, 예 D1). 없으면 task_id
    int total = 1, done = 0, failed = 0, canceled = 0;
    int count = 1;                         // 배달 개수
    bool started = false, finished = false;
    std::vector<std::string> subs;
  };

  static std::string step_name(int s)
  {
    static const char * n[] = {"대기", "판정", "집기", "결합", "칸 위로", "놓기", "다음", "부품 대기", "멈춤", "배달"};
    return s >= 0 && s <= 9 ? n[s] : "";
  }

  static std::string sub_text(const Task & t, const std::string & sub)
  {
    if (t.total <= 1) {
      return "";
    }
    const auto it = std::find(t.subs.begin(), t.subs.end(), sub);
    return std::to_string(it - t.subs.begin() + 1) + "/" + std::to_string(t.total) + " 번째";
  }

  void event(const std::string & id, uint8_t state, const std::string & stage, float progress,
    const std::string & msg)
  {
    TaskEvent e;
    e.stamp = node_->now();
    e.task_id = id;
    e.module_id = module_id_;
    e.state = state;
    e.stage = stage;
    e.progress = progress;
    e.message = msg;
    ev_pub_->publish(e);
  }

  void reject(const TaskCommand & c, const std::string & why)
  {
    event(c.task_id, TaskEvent::REJECTED, "", -1.0f, why);
    log_("서버 명령 거절 " + c.task_id + ": " + why);
  }

  void on_command(const TaskCommand & c)
  {
    if (!c.module_id.empty() && c.module_id != module_id_) {
      return;                            // 다른 모듈 것
    }
    if (c.task_id.empty()) {
      reject(c, "task_id 없음");
      return;
    }
    if (!seen_.insert(c.task_id).second) {
      log_("같은 task_id 다시 옴 (무시): " + c.task_id);
      return;
    }
    if (c.type == "assemble") {
      const int n = c.count <= 0 ? 1 : c.count;
      if (n > max_count_) {
        reject(c, "count " + std::to_string(n) + " > 최대 " + std::to_string(max_count_));
        return;
      }
      Task t;
      t.id = c.task_id;
      t.job = c.job_id.empty() ? c.task_id : c.job_id;
      t.total = n;
      for (int k = 1; k <= n; ++k) {
        t.subs.push_back(n == 1 ? c.task_id : c.task_id + "/" + std::to_string(k));
        parent_[t.subs.back()] = t.id;
      }
      tasks_[t.id] = t;
      event(t.id, TaskEvent::ACCEPTED, "", 0.0f, "조립 " + std::to_string(n) + "개");
      for (const auto & s : t.subs) {
        to_mission_("assemble " + s);
      }
      log_("서버 명령 " + t.job + " [" + c.task_id + "]: 조립 " + std::to_string(n) + "개");
    } else if (c.type == "deliver") {
      const int n = c.count <= 0 ? 1 : c.count;
      if (n > deliver_max_) {
        reject(c, "배달 count " + std::to_string(n) + " > 최대 " + std::to_string(deliver_max_) + " (트레이 칸 수)");
        return;
      }
      for (const auto & kv : tasks_) {
        if (kv.second.kind == "deliver" && !kv.second.finished) {
          reject(c, "배달 하는 중: " + kv.first);
          return;
        }
      }
      Task t;
      t.id = c.task_id;
      t.job = c.job_id.empty() ? c.task_id : c.job_id;
      t.kind = "deliver";
      t.count = n;
      t.subs = {c.task_id};
      parent_[c.task_id] = c.task_id;
      tasks_[t.id] = t;
      event(t.id, TaskEvent::ACCEPTED, "", 0.0f, "배달 " + std::to_string(n) + "개");
      to_mission_("deliver " + c.task_id + " " + std::to_string(n));
      log_("서버 명령 " + t.job + " [" + c.task_id + "]: 배달 " + std::to_string(n) + "개");
    } else if (c.type == "cancel") {
      const auto it = tasks_.find(c.target_task_id);
      if (it == tasks_.end()) {
        reject(c, "모르는 작업: " + c.target_task_id);
        return;
      }
      if (it->second.finished) {
        reject(c, "이미 끝난 작업: " + c.target_task_id);
        return;
      }
      to_mission_("cancel " + c.target_task_id);
      event(c.task_id, TaskEvent::SUCCEEDED, "", 1.0f, "취소 요청: " + c.target_task_id + " (하던 조립은 끝까지)");
    } else {
      reject(c, "모르는 type: " + c.type + " (assemble / deliver / cancel)");
    }
  }

  // {"task":"t-17/1","event":"started|done|failed|canceled","message":"..."}
  void on_mission_event(const std::string & js)
  {
    const std::string sub = jstr(js, "task"), ev = jstr(js, "event"), why = jstr(js, "message");
    if (sub.empty()) {
      return;
    }
    auto p = parent_.find(sub);
    if (p == parent_.end()) {            // HMI·robot_cli 로 들어온 작업 → 서버에도 작업으로 알림
      Task t;
      t.id = sub;
      t.subs = {sub};
      tasks_[sub] = t;
      seen_.insert(sub);
      p = parent_.emplace(sub, sub).first;
      event(sub, TaskEvent::ACCEPTED, "", 0.0f, "현장 명령 (HMI)");
    }
    Task & t = tasks_[p->second];
    if (t.finished) {
      return;
    }
    if (t.kind == "deliver") {           // 배달: 끝 이벤트 하나 (message = 실은 개수)
      if (ev == "started") {
        t.started = true;
        event(t.id, TaskEvent::RUNNING, "배달", 0.0f, why);
        return;
      }
      const uint8_t fin = ev == "done" ? TaskEvent::SUCCEEDED : ev == "failed" ? TaskEvent::FAILED :
        ev == "canceled" ? TaskEvent::CANCELED : 255;
      if (fin == 255) {
        return;
      }
      t.finished = true;
      event(t.id, fin, "", 1.0f, why);
      log_("배달 " + t.job + " 끝: " + why);
      return;
    }
    if (ev == "started") {
      t.started = true;
      event(t.id, TaskEvent::RUNNING, "시작", static_cast<float>(t.done + t.failed + t.canceled) / t.total,
        sub_text(t, sub));
      return;
    }
    if (ev == "done") {
      ++t.done;
    } else if (ev == "failed") {
      ++t.failed;
    } else if (ev == "canceled") {
      ++t.canceled;
    } else {
      return;
    }
    const int n = t.done + t.failed + t.canceled;
    const std::string tally = "성공 " + std::to_string(t.done) + " / 실패 " + std::to_string(t.failed) +
      (t.canceled ? " / 취소 " + std::to_string(t.canceled) : "");
    if (n < t.total) {
      event(t.id, TaskEvent::RUNNING, ev == "done" ? "완료" : ev == "failed" ? "실패" : "취소",
        static_cast<float>(n) / t.total,
        tally + (why.empty() ? "" : " (" + why + ")"));
      return;
    }
    t.finished = true;
    const uint8_t fin = t.done == t.total ? TaskEvent::SUCCEEDED :
      (t.failed > 0 ? TaskEvent::FAILED : TaskEvent::CANCELED);   // 일부 성공 + 나머지 취소 = CANCELED
    event(t.id, fin, "", 1.0f, tally + (why.empty() ? "" : " (" + why + ")"));
    log_("작업 " + t.id + " 끝: " + tally);
  }

  void publish_state(bool periodic)
  {
    if (js_.empty()) {
      return;
    }
    ModuleState s;
    s.stamp = node_->now();
    s.module_id = module_id_;
    s.station_id = station_id_;
    const std::string st = jstr(js_, "state");
    s.state = st == "running" ? ModuleState::RUNNING : st == "waiting" ? ModuleState::WAITING :
      st == "paused" ? ModuleState::PAUSED : st == "error" ? ModuleState::ERROR : ModuleState::IDLE;
    const std::string sub = jstr(js_, "task");
    const auto p = parent_.find(sub);
    s.task_id = p != parent_.end() ? p->second : (sub == "auto" ? "auto" : sub);
    s.queue_len = static_cast<uint32_t>(jarr_len(js_, "queue"));
    s.message = jstr(js_, "message");
    const std::string key = std::to_string(s.state) + "|" + s.task_id + "|" + std::to_string(s.queue_len) + "|" +
      s.message;
    if (!periodic && key == last_state_key_) {
      return;
    }
    last_state_key_ = key;
    st_pub_->publish(s);
  }

  void publish_tray()
  {
    Tray t;
    t.stamp = node_->now();
    const size_t occ = js_.find("\"occ\":{");
    if (occ != std::string::npos) {
      t.socket = jbools(js_, "socket", occ);
      t.plug = jbools(js_, "plug", occ);
      t.product = jbools(js_, "product", occ);
    }
    t.known = js_.find("\"occ_known\":true") != std::string::npos;
    t.socket_slot = static_cast<int8_t>(jnum(js_, "socket", -1));
    t.plug_slot = static_cast<int8_t>(jnum(js_, "plug", -1));
    t.product_slot = static_cast<int8_t>(jnum(js_, "product", -1));
    t.next_socket_slot = static_cast<int8_t>(jnum(js_, "pre_socket", -1));
    const int step = static_cast<int>(jnum(js_, "step", 0));
    t.step = static_cast<uint8_t>(std::max(0, step));
    t.step_name = step_name(step);
    t.cycle = static_cast<uint32_t>(jnum(js_, "cycle", 0));
    t.done = static_cast<uint32_t>(jnum(js_, "done", 0));
    t.failed = static_cast<uint32_t>(jnum(js_, "failed", 0));
    t.last_cycle_s = static_cast<float>(jnum(js_, "last_cycle_s", 0));
    // 칸 상태·지금 칸·단계가 바뀔 때만
    std::string key;
    for (const auto * v : {&t.socket, &t.plug, &t.product}) {
      for (bool b : *v) {
        key += b ? '1' : '0';
      }
    }
    key += "|" + std::to_string(t.socket_slot) + std::to_string(t.plug_slot) + std::to_string(t.product_slot) +
      std::to_string(t.next_socket_slot) + "|" + std::to_string(t.step) + "|" + std::to_string(t.cycle) + "|" +
      std::to_string(t.done) + "|" + std::to_string(t.failed) + (t.known ? "k" : "");
    if (key == last_tray_key_) {
      return;
    }
    last_tray_key_ = key;
    tray_pub_->publish(t);
  }

  rclcpp::Node * node_;
  Send to_mission_;
  Log log_;
  std::string module_id_, station_id_;
  int max_count_ = 10, deliver_max_ = 5;
  rclcpp::Publisher<TaskEvent>::SharedPtr ev_pub_;
  rclcpp::Publisher<ModuleState>::SharedPtr st_pub_;
  rclcpp::Publisher<Tray>::SharedPtr tray_pub_;
  rclcpp::Subscription<TaskCommand>::SharedPtr cmd_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mev_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::map<std::string, Task> tasks_;
  std::map<std::string, std::string> parent_;   // 큐 항목 → 서버 task_id
  std::set<std::string> seen_;
  std::string js_, last_state_key_, last_tray_key_;
  int last_step_ = -1, last_d_done_ = -1;
};

}  // namespace assembly_robot_link
