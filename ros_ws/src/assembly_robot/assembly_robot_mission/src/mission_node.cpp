// ② 임무층: 조립 사이클 상태머신 (omx_cell_infer 의 auto-pick 사이클 이식, 겹치기 포함)
//   1 판정(탑캠) → 2 집기(IK) → 3 결합(정책 combine) → 4 칸 위로(IK, 다음 작업 있으면 왼팔은 다음 소켓 미리 집기)
//   → 5 놓기(정책 place) → 6 다음 작업 / 준비 자세 / 7 부품·빈칸 대기 / 8 멈춤(사람 확인 필요) / 0 명령 대기
// 명령: /mission/command (std_msgs/String)
//   assemble [task_id]  조립 1개 요청 (큐에 쌓임)       start  자동 반복 (부품 있는 만큼)
//   stop                지금 단계 끝나면 멈춤 + 큐 비움   resume 멈춤(8) 뒤 다시 진행
//   cancel              큐만 비움 (지금 것은 끝까지)      once   조립 1개 (assemble 과 같음)
//   deliver <id> <n>    완성품 n 개를 빅핑키 트레이에 실음 (서버가 도킹 끝난 뒤 보냄, 한 번에 하나). 9 배달
//     트레이에 n 개 이상 있으면 바로 싣고, 모자라면 조립해서 트레이를 채우다가 마지막 하나(트레이 + 결합 중 = n)를
//     결합 끝나는 대로 바로 싣고 이어서 트레이 것을 실음. n 은 최대 5 (트레이 칸 수)
//     - 판정·집기 전 / 부품 대기 중: 트레이에서 꺼내 실음 (드롭 쪽 칸부터: deliver_order)
//     - 집기 끝(결합 전): 오른팔은 플러그 도로 내려놓고, 왼팔은 소켓 쥔 채 대기 → 실은 뒤 플러그 다시 집어 이어서
//     - 결합 중 ~ 칸 위로(IK): 트레이에 n-1 개 이상이면 결합한 완성품을 꽂지 않고 바로 싣고 트레이 것도
//     - 놓기(정책 place) 중: 꽂은 뒤 트레이에서 다시 집어 실음
//     - 다 실으면 하던 조립 이어서
//     - 실패하면 바로 failed (실은 개수 message). cancel <id> 면 지금 하나 끝나고 canceled
// 상태: /mission/state (std_msgs/String, JSON 한 줄, 바뀔 때 + 1 s 마다)
#include <assembly_robot_interfaces/action/arm_move.hpp>
#include <assembly_robot_interfaces/action/policy_run.hpp>
#include <assembly_robot_interfaces/srv/detect_slots.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_msgs/msg/string.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <deque>
#include <future>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

using ArmMove = assembly_robot_interfaces::action::ArmMove;
using PolicyRun = assembly_robot_interfaces::action::PolicyRun;
using DetectSlots = assembly_robot_interfaces::srv::DetectSlots;
using namespace std::chrono_literals;
using Occ = std::array<bool, 5>;
using Clock = std::chrono::steady_clock;

struct Stop : std::runtime_error
{
  using std::runtime_error::runtime_error;
};

static std::string json_escape(const std::string & s)
{
  std::string o;
  for (char c : s) {
    if (c == '"' || c == '\\') {
      o += '\\';
      o += c;
    } else if (c == '\n') {
      o += "\\n";
    } else {
      o += c;
    }
  }
  return o;
}

struct Slots
{
  Occ socket{}, plug{}, product{};
};

class MissionNode : public rclcpp::Node
{
public:
  MissionNode()
  : Node("mission_node")
  {
    pipeline_ = declare_parameter("pipeline", true);
    pick_order_ = declare_parameter("pick_order", std::vector<int64_t>{1, 2, 3, 4, 5});
    order_ = declare_parameter("order", std::vector<int64_t>{1, 2, 3, 4, 5});
    wait_poll_ = declare_parameter("wait_poll_sec", 2.0);
    check_frames_ = declare_parameter("check_frames", 4);   // 칸 쓰기 직전 확인에 모을 탑캠 장수 (15 Hz)
    pre_poll_ = declare_parameter("pre_poll_sec", 0.5);     // 다음 소켓 감시 주기
    combine_timeout_ = declare_parameter("combine_timeout", 25.0);
    place_timeout_ = declare_parameter("place_timeout", 25.0);
    deliver_order_ = declare_parameter("deliver_order", std::vector<int64_t>{5, 4, 3, 2, 1});   // 드롭 쪽 칸부터
    arm_ = rclcpp_action::create_client<ArmMove>(this, "arm_move");
    pol_ = rclcpp_action::create_client<PolicyRun>(this, "policy_run");
    // 정책 중단: policy_node 는 정책 도는 동안 액션 취소를 못 받아서 명령 토픽으로 abort (← 키와 같음)
    pol_cmd_ = create_publisher<std_msgs::msg::String>("/policy_node/command", 10);
    det_ = create_client<DetectSlots>("detect_slots");
    state_pub_ = create_publisher<std_msgs::msg::String>("/mission/state", rclcpp::QoS(10).transient_local());
    // 작업(큐 항목)마다 시작·끝 이벤트 → link_node 가 서버용 TaskEvent 로 바꿈
    event_pub_ = create_publisher<std_msgs::msg::String>("/mission/event", rclcpp::QoS(50).reliable());
    // 명령을 안 받은 이유·수동 동작 결과 → link_node 가 HMI 로그에 (화면에서 거절 이유가 보이게)
    note_pub_ = create_publisher<std_msgs::msg::String>("/mission/log", rclcpp::QoS(20).reliable());
    cmd_sub_ = create_subscription<std_msgs::msg::String>("/mission/command", 10,
        [this](const std_msgs::msg::String & m) {command(m.data);});
    // 실시간 칸 판정 (perception): 안 가려진 칸 값이 바뀌면 바로 반영 (겹치기 중 사람이 부품 옮겨도 다음 칸 고를 때 씀)
    live_sub_ = create_subscription<std_msgs::msg::String>("/perception/slots", rclcpp::QoS(1).transient_local(),
        [this](const std_msgs::msg::String & m) {on_live(m.data);});
    timer_ = create_wall_timer(1s, [this] {publish();});          // 화면용: 단계 경과 시간 갱신
    worker_ = std::thread([this] {loop();});
    set_state("idle", 0, "명령 대기 (조립 요청 또는 자동 반복)");
  }

  ~MissionNode() override
  {
    quit_ = true;
    stop_ = true;
    cv_.notify_all();
    if (worker_.joinable()) {
      worker_.join();
    }
    pre_armed_ = false;
    if (pre_watch_.joinable()) {
      pre_watch_.join();
    }
  }

private:
  // ---------------------------------------------------------------- 명령·상태
  void command(const std::string & raw)
  {
    std::istringstream is(raw);
    std::string c, arg;
    is >> c >> arg;
    std::lock_guard<std::mutex> lk(m_);
    if (c == "assemble" || c == "once") {
      if (arg.empty()) {
        arg = "T" + std::to_string(++task_seq_);
      }
      queue_.push_back(arg);
      stop_ = false;
      RCLCPP_INFO(get_logger(), "조립 요청 %s (대기 %zu)", arg.c_str(), queue_.size());
    } else if (c == "deliver") {         // deliver <id> <n>
      int n = 1;
      is >> n;
      if (arg.empty()) {
        arg = "D" + std::to_string(++task_seq_);
      }
      if (d_active_) {
        note("배달 " + arg + " 안 받음: 다른 배달(" + d_id_ + ") 하는 중");
        emit_event(arg, "failed", "배달 하는 중 (" + d_id_ + ")");
        return;
      }
      d_id_ = arg;
      d_n_ = std::min(5, std::max(1, n));   // 트레이 칸 수까지
      d_done_ = 0;
      d_cancel_ = false;
      d_active_ = true;
      d_wake_ = true;
      stop_ = false;
      emit_event(arg, "started", "배달 " + std::to_string(d_n_.load()) + "개");
      RCLCPP_INFO(get_logger(), "배달 요청 %s: %d개", arg.c_str(), d_n_.load());
    } else if (c == "start") {
      auto_ = true;
      stop_ = false;
    } else if (c == "auto_off") {         // 자동 반복만 끔 (하던 작업·큐는 그대로)
      auto_ = false;
    } else if (c == "open") {             // open right|left: 그리퍼 열기 (끼인 부품 빼기). 팔이 쉬고 있을 때만
      if (arg != "right" && arg != "left") {
        note("그리퍼 열기: 오른팔 또는 왼팔을 정해야 함");
        return;
      }
      if (!idle_hands_) {
        note("그리퍼 열기 안 함: 팔이 움직이는 중 (먼저 정지하고 멈춘 뒤)");
        return;
      }
      std::thread([this, arg] {           // 명령 콜백을 막지 않게 따로 (팔 동작이 끝날 때까지 기다림)
          try {
            arm(arg, "grip", -1, -1, "open");
            note(std::string(arg == "right" ? "오른팔" : "왼팔") + " 그리퍼 열었음 (수동)", false);
          } catch (const std::exception & e) {
            note(std::string("그리퍼 열기 실패: ") + e.what());
          }
        }).detach();
      return;
    } else if (c == "stop") {
      // 정지: 하던 단계(팔 동작·정책)를 마치고 다음 단계 시작 전에 멈춤 (부품은 쥔 채로) → resume 이어서 / cancel 취소
      auto_ = false;
      if (in_cycle_) {
        pause_req_ = true;
      }
    } else if (c == "cancel") {
      const bool cur = arg.empty() || (!running_.empty() && (running_ == arg || running_.rfind(arg + "/", 0) == 0));
      if (paused_ && cur) {
        abort_ = true;                   // 정지 중인 지금 작업도 취소: 그리퍼 열고 준비 자세로
      }
      if (in_policy_ && !paused_ && cur) {   // 결합·놓기 정책 중 취소: 정책을 바로 멈추고 그리퍼 열고 준비 자세로
        pol_cancel_ = true;
        std_msgs::msg::String a;
        a.data = "abort";
        pol_cmd_->publish(a);
        RCLCPP_INFO(get_logger(), "취소: 정책 중단 → 그리퍼 열고 준비 자세로");
      }
      if (d_active_ && (arg.empty() || arg == d_id_)) {
        d_cancel_ = true;                // 배달: 지금 싣는 것 하나 끝나면 canceled
        d_wake_ = true;
      }
      // cancel: 기다리는 작업 전부 / cancel <id>: 그 작업 (id 또는 id/번호). 지금 하는 작업은 끝까지
      auto_ = arg.empty() ? false : auto_.load();
      for (auto it = queue_.begin(); it != queue_.end(); ) {
        const bool running = !running_.empty() && *it == running_;
        const bool match = arg.empty() || *it == arg || it->rfind(arg + "/", 0) == 0;
        if (match && !running) {
          emit_event(*it, "canceled", "cancel");
          it = queue_.erase(it);
        } else {
          ++it;
        }
      }
    } else if (c == "resume") {
      if (!paused_ && !waiting_resume_) {
        note("재개할 것이 없음 (멈춘 상태가 아님)");
      }
      resume_ = true;
    } else {
      note("모르는 명령: " + raw);
      return;
    }
    cv_.notify_all();
    dirty_ = true;
  }

  void set_state(const std::string & state, int step, const std::string & msg)
  {
    {
      std::lock_guard<std::mutex> lk(s_m_);
      if (step != step_) {
        step_t0_ = Clock::now();
      }
      state_ = state;
      step_ = step;
      msg_ = msg;
      if (step != 3 && step != 5) {
        phase_.clear();
        insert_p_ = -1;
      }
    }
    RCLCPP_INFO(get_logger(), "[%d] %s", step, msg.c_str());
    publish();
  }

  void publish()
  {
    std::ostringstream o;
    auto arr = [&](const Occ & a) {
        o << "[";
        for (int i = 0; i < 5; ++i) {
          o << (i ? "," : "") << (a[i] ? "true" : "false");
        }
        o << "]";
      };
    std::lock_guard<std::mutex> lk(s_m_);
    std::vector<std::string> q;
    std::string did;
    {
      std::lock_guard<std::mutex> lq(m_);
      q.assign(queue_.begin(), queue_.end());
      did = d_active_ ? d_id_ : std::string();
    }
    const double step_s = std::chrono::duration<double>(Clock::now() - step_t0_).count();
    o << "{\"state\":\"" << state_ << "\",\"step\":" << step_ << ",\"step_s\":" << std::round(step_s * 10) / 10
      << ",\"mode\":\"" << (auto_ ? "auto" : "command") << "\",\"task\":\"" << json_escape(task_) << "\""
      << ",\"queue\":[";
    for (size_t i = 0; i < q.size(); ++i) {
      o << (i ? "," : "") << "\"" << json_escape(q[i]) << "\"";
    }
    o << "],\"cycle\":" << cycle_ << ",\"done\":" << done_ << ",\"failed\":" << failed_
      << ",\"socket\":" << si_ << ",\"plug\":" << pi_ << ",\"product\":" << tgt_ << ",\"pre_socket\":" << pre_si_
      << ",\"last_cycle_s\":" << std::round(last_cycle_s_ * 10) / 10
      << ",\"phase\":\"" << json_escape(phase_) << "\",\"insert_p\":" << insert_p_
      << ",\"d_id\":\"" << json_escape(did) << "\",\"d_n\":" << d_n_
      << ",\"d_done\":" << d_done_ << ",\"d_slot\":" << d_slot_
      << ",\"hold_step\":" << hold_step_ << ",\"stopped\":" << (paused_ ? "true" : "false")   // 멈춤(8): 어느 단계, 정지 버튼으로인지
      << ",\"occ\":{\"socket\":";
    arr(occ_.socket);
    o << ",\"plug\":";
    arr(occ_.plug);
    o << ",\"product\":";
    arr(occ_.product);
    o << "},\"occ_known\":" << (occ_known_ ? "true" : "false")
      << ",\"message\":\"" << json_escape(msg_) << "\"}";
    std_msgs::msg::String m;
    m.data = o.str();
    state_pub_->publish(m);
  }

  // "key":[true,false,..] 읽기 (from 위치부터)
  static bool read_arr(const std::string & js, const std::string & key, size_t from, std::array<bool, 5> & out)
  {
    const size_t a = js.find("\"" + key + "\":[", from);
    if (a == std::string::npos) {
      return false;
    }
    const size_t e = js.find(']', a);
    std::string body = js.substr(a, e - a);
    size_t k = 0, p = body.find('[') + 1;
    while (k < 5 && p < body.size()) {
      const size_t t = body.find("true", p), f = body.find("false", p);
      if (t == std::string::npos && f == std::string::npos) {
        break;
      }
      const bool is_t = t != std::string::npos && (f == std::string::npos || t < f);
      out[k++] = is_t;
      p = (is_t ? t + 4 : f + 5);
    }
    return true;
  }

  // 실시간 판정은 팔이 준비 자세일 때(명령 대기 / 부품 대기)만 반영 → 화면이 바로 바뀌고, 대기 중이면 바로 다시 봄
  // 작업 중(팔이 트레이 위)에는 무시하고, 칸을 쓰기 직전에 그 트레이만 판정 서비스로 확인 (check_groups)
  void on_live(const std::string & js)
  {
    const char * keys[3] = {"socket", "plug", "product"};
    bool changed = false;
    {
      std::lock_guard<std::mutex> lk(s_m_);
      if (!((state_ == "idle" && arms_clear_) || state_ == "waiting")) {
        return;
      }
      Occ * cur[3] = {&occ_.socket, &occ_.plug, &occ_.product};
      for (int g = 0; g < 3; ++g) {
        Occ v{};
        if (!read_arr(js, keys[g], 0, v)) {
          continue;
        }
        for (int i = 0; i < 5; ++i) {
          if ((*cur[g])[i] != v[i]) {
            RCLCPP_INFO(get_logger(), "실시간: %s %d → %s", keys[g], i + 1, v[i] ? "있음" : "없음");
            (*cur[g])[i] = v[i];
            changed = true;
          }
        }
      }
      if (changed) {
        occ_known_ = true;
      }
    }
    if (changed) {
      publish();
      live_event_ = true;
      cv_.notify_all();                  // 부품·빈칸 대기 중이면 바로 다시 봄
    }
  }

  // 칸 쓰기 직전 확인: 그 트레이만 탑캠으로 다시 보고 그 그룹만 갱신 (다른 트레이는 팔에 가려 있을 수 있음)
  Slots check_groups(const std::vector<std::string> & gs)
  {
    const Slots s = detect_raw(check_frames_);
    {
      std::lock_guard<std::mutex> lk(s_m_);
      for (const auto & g : gs) {
        Occ & cur = g == "socket" ? occ_.socket : g == "plug" ? occ_.plug : occ_.product;
        const Occ & v = g == "socket" ? s.socket : g == "plug" ? s.plug : s.product;
        for (int i = 0; i < 5; ++i) {
          if (cur[i] != v[i]) {
            RCLCPP_INFO(get_logger(), "확인: %s %d → %s", g.c_str(), i + 1, v[i] ? "있음" : "없음");
          }
        }
        cur = v;
      }
      occ_known_ = true;
    }
    publish();
    return s;
  }

  Slots snap()
  {
    std::lock_guard<std::mutex> lk(s_m_);
    return occ_;
  }

  // 결합 뒤 다음 소켓이 없었으면: 왼팔이 ready_L 에 도착한 뒤부터 소켓 트레이를 계속 확인
  // → 다음 작업이 있고 소켓이 생기면 왼팔만 먼저 출발 (오른팔 놓기·플러그 확인을 기다리지 않음)
  void start_pre_watch()
  {
    stop_pre_watch(false);
    pre_armed_ = true;
    pre_watch_ = std::thread([this] {
        try {
          arm("left", "join_left");      // ready_L 로 가는 중이면 끝날 때까지 (그동안 탑캠이 가려질 수 있음)
          while (pre_armed_ && !stop_ && !quit_) {
            if (has_next_work()) {
              int k = -1;
              try {
                k = first_in(pick_order_, check_groups({"socket"}).socket, true);
              } catch (const std::exception & e) {   // 탑캠 프레임 잠깐 없음 등 → 다음 주기에
                RCLCPP_DEBUG(get_logger(), "소켓 감시: %s", e.what());
              }
              if (k > 0 && pre_armed_) {
                arm("left", "left_prepick", k);
                pre_si_ = k;
                RCLCPP_INFO(get_logger(), "소켓 slot%d 생김 → 왼팔 먼저 집기", k);
                publish();
                break;
              }
            }
            std::unique_lock<std::mutex> lk(m_);
            cv_.wait_for(lk, std::chrono::duration<double>(pre_poll_),
              [this] {return !pre_armed_ || stop_ || quit_;});
          }
        } catch (const std::exception & e) {
          std::lock_guard<std::mutex> lk(pre_m_);
          pre_err_ = e.what();
        }
      });
  }

  // 감시 끝 (다음 사이클 시작 / 정리). rethrow: 왼팔 쪽 오류를 작업 루프로 올림
  void stop_pre_watch(bool rethrow)
  {
    pre_armed_ = false;
    cv_.notify_all();
    if (pre_watch_.joinable()) {
      pre_watch_.join();
    }
    std::string err;
    {
      std::lock_guard<std::mutex> lk(pre_m_);
      err.swap(pre_err_);
    }
    if (rethrow && !err.empty()) {
      throw std::runtime_error(err);
    }
  }

  void check_stop()
  {
    if (stop_ || quit_) {
      throw Stop("stop 명령");
    }
  }

  // 사람 확인이 필요할 때 (중단 뒤 부품을 손으로 받기 등): resume 올 때까지
  void wait_resume(const std::string & why)
  {
    {
      std::lock_guard<std::mutex> ls(s_m_);
      hold_step_ = step_;                // 화면: 멈춘 단계
    }
    set_state("paused", 8, why + " → 확인한 뒤 재개");
    std::unique_lock<std::mutex> lk(m_);
    resume_ = false;
    idle_hands_ = true;
    waiting_resume_ = true;
    cv_.wait(lk, [this] {return resume_ || stop_ || quit_;});
    waiting_resume_ = false;
    idle_hands_ = false;
    hold_step_ = -1;
    lk.unlock();
    check_stop();
  }

  bool has_work()
  {
    std::lock_guard<std::mutex> lk(m_);
    return auto_ || !queue_.empty() || d_active_;
  }

  // 배달에 아직 실어야 할 개수 (취소 요청이면 0)
  int d_need() const
  {
    return d_active_ && !d_cancel_ ? std::max(0, d_n_ - d_done_) : 0;
  }

  // ---------------------------------------------------------------- 배달
  void finish_deliver(const std::string & ev, const std::string & why)
  {
    std::lock_guard<std::mutex> lk(m_);
    if (!d_active_) {
      return;
    }
    const std::string cnt = std::to_string(d_done_.load()) + "/" + std::to_string(d_n_.load()) + "개 실음";
    emit_event(d_id_, ev, why.empty() ? cnt : why + " (" + cnt + ")");
    RCLCPP_INFO(get_logger(), "배달 %s %s: %s", d_id_.c_str(), ev.c_str(), cnt.c_str());
    d_active_ = false;
    d_cancel_ = false;
  }

  // 배달 중에는 화면·서버 진행을 배달 작업으로 (끝나면 하던 작업으로 되돌림)
  struct DeliverTask
  {
    MissionNode * n;
    std::string keep;
    explicit DeliverTask(MissionNode * node) : n(node)
    {
      std::string id;
      {
        std::lock_guard<std::mutex> lk(n->m_);
        id = n->d_id_;
      }
      std::lock_guard<std::mutex> ls(n->s_m_);
      keep = n->task_;
      n->task_ = id;
    }
    ~DeliverTask()
    {
      std::lock_guard<std::mutex> ls(n->s_m_);
      n->task_ = keep;
    }
  };

  static std::vector<bool> vb(const Occ & o) {return std::vector<bool>(o.begin(), o.end());}

  // 완성품 트레이에 있는 개수 (지금 알고 있는 값)
  int tray_count()
  {
    const Occ p = snap().product;
    return static_cast<int>(std::count(p.begin(), p.end(), true));
  }

  // 트레이에서 꺼낼 칸 (드롭 쪽부터, 최대 n 개)
  std::vector<int> plan_take(const Occ & prod, int n) const
  {
    std::vector<int> take;
    for (auto k : deliver_order_) {
      if (k >= 1 && k <= 5 && prod[k - 1] && static_cast<int>(take.size()) < n) {
        take.push_back(static_cast<int>(k));
      }
    }
    return take;
  }

  // 지금 쥔 완성품까지 치면 다 실을 수 있나 (마지막 하나를 바로 실을 때)
  bool direct_ready()
  {
    const int need = d_need();
    return need > 0 && tray_count() + 1 >= need;
  }

  // 오른팔 빈손일 때: 완성품 트레이에서 꺼내 실음 (모자라면 그만큼만, 나머지는 조립해서 serve_direct 로)
  // right_away: 오른팔이 준비 자세가 아님 → 탑캠 시야 확보로 먼저 ready_R. 끝나면 오른팔은 ready_R
  // after_direct: 바로 실은 직후 (오른팔이 이미 첫 칸 위). 준비 자세·탑캠 확인 없이 serve_direct 가 정한 칸 그대로
  void serve_tray(bool & right_away, bool after_direct = false)
  {
    if (!d_active_) {
      return;
    }
    if (d_cancel_) {
      finish_deliver("canceled", "취소");
      return;
    }
    if (tray_count() < d_need()) {       // 모자람: 아직 안 실음 (조립해서 채우다가 마지막 하나 결합 때부터)
      return;
    }
    stop_pre_watch(false);               // 왼팔이 새로 출발하지 않게 (이미 집는 중이면 그대로)
    DeliverTask dt(this);
    try {
      Occ prod;
      std::vector<int> take;
      if (after_direct) {                // 드롭에서 바로 첫 칸 위로 왔음: 알고 있는 칸 상태로
        prod = snap().product;
        take = direct_take_;
        direct_take_.clear();
      } else {
        if (right_away) {
          arm("right", "ready");
          right_away = false;
        }
        set_state("running", 9, "배달: 완성품 트레이 확인");
        prod = check_groups({"product"}).product;
        if (static_cast<int>(std::count(prod.begin(), prod.end(), true)) < d_need()) {
          set_state("running", 9, "배달: 트레이에 모자람 → 조립해서 채움");
          return;
        }
        take = plan_take(prod, d_need());
      }
      for (size_t i = 0; i < take.size(); ++i) {
        if (d_cancel_) {
          break;
        }
        const int k = take[i];
        const std::string cnt = std::to_string(d_n_.load()) + "개 중 " + std::to_string(d_done_ + 1) + "번째";
        d_slot_ = k;
        set_state("running", 9, "배달 " + cnt + ": 완성품 칸 " + std::to_string(k) + " 꺼내기");
        arm("right", "deliver_pick", k, -1, "", vb(prod));
        prod[k - 1] = false;
        {
          std::lock_guard<std::mutex> lk(s_m_);
          occ_.product[k - 1] = false;
        }
        const int next = i + 1 < take.size() && !d_cancel_ ? take[i + 1] : -1;
        set_state("running", 9, "배달 " + cnt + ": 빅핑키 트레이에 놓기");
        arm("right", "deliver_drop", k, next, "", vb(prod));
        d_slot_ = 0;
        ++d_done_;
        publish();
      }
      if (d_cancel_) {
        if (!take.empty() && d_done_ > 0) {
          arm("right", "ready");         // 마지막이 다음 칸 위였을 수 있음
        }
        finish_deliver("canceled", "취소");
      } else if (d_done_ >= d_n_) {
        finish_deliver("done", "");
      } else {
        set_state("running", 9, "배달: 트레이에 " + std::to_string(d_need()) + "개 모자람 → 조립해서 채움");
      }
    } catch (const std::exception & e) {
      d_slot_ = 0;
      finish_deliver("failed", e.what());
      try {
        arm("right", "grip", -1, -1, "open");
        arm("right", "ready");
      } catch (const std::exception & e2) {
        RCLCPP_ERROR(get_logger(), "배달 실패 뒤 준비 자세 실패: %s", e2.what());
      }
    }
  }

  // 완성품을 쥔 오른팔 (결합 끝 / 칸 위): 이것까지 치면 다 실을 수 있으면 트레이에 꽂지 않고 바로 실음.
  // true = 실었음 (오른팔 ready_R). 남은 건 부른 쪽에서 serve_tray
  // 실패하면 배달 failed 뒤 예외를 올림 (완성품을 쥐고 있을 수 있어서 셀 정지)
  bool serve_direct()
  {
    if (!direct_ready()) {               // 트레이 + 이것으로도 모자라면 평소처럼 트레이에 꽂음
      return false;
    }
    DeliverTask dt(this);
    try {
      const std::string cnt = std::to_string(d_n_.load()) + "개 중 " + std::to_string(d_done_ + 1) + "번째";
      set_state("running", 9, "배달 " + cnt + ": 결합한 완성품 바로 빅핑키 트레이에");
      // 남은 건 트레이에서: 놓은 뒤 준비 자세 거치지 않고 첫 칸 위로 바로 (serve_tray(…, true) 가 이어서)
      const Occ prod = snap().product;
      direct_take_ = plan_take(prod, d_need() - 1);
      arm("right", "deliver_drop", -1, direct_take_.empty() ? -1 : direct_take_.front(), "", vb(prod));
      ++d_done_;
      publish();
      if (d_done_ >= d_n_) {
        finish_deliver("done", "");
      }
    } catch (const std::exception & e) {
      finish_deliver("failed", e.what());
      throw;
    }
    return true;
  }

  // 지금 작업 다음에도 할 일이 있나 (겹치기: 왼팔 다음 소켓 미리 집기 여부)
  bool has_next_work()
  {
    const bool more_d = d_active_ && d_need() - tray_count() > 1;   // 배달 채우기: 이것 다음에도 더 조립 (잠금 순서 때문에 m_ 밖에서)
    std::lock_guard<std::mutex> lk(m_);
    return auto_ || queue_.size() > 1 || more_d;
  }

  // ---------------------------------------------------------------- 아래층 호출 (동기)
  ArmMove::Result::SharedPtr arm(const std::string & which, const std::string & pose, int slot = -1, int slot2 = -1,
    const std::string & gripper = "", const std::vector<bool> & filled = {})
  {
    ArmMove::Goal g;
    g.arm = which;
    g.pose = pose;
    g.slot = slot;
    g.slot2 = slot2;
    g.gripper = gripper;
    g.filled = filled;
    if (!arm_->wait_for_action_server(5s)) {
      throw std::runtime_error("arm_node 없음");
    }
    auto gh = arm_->async_send_goal(g).get();
    if (!gh) {
      throw std::runtime_error("arm " + which + " " + pose + " 거부됨 (그 팔이 다른 일 중)");
    }
    auto r = arm_->async_get_result(gh).get();
    if (!r.result->ok) {
      throw std::runtime_error("arm " + which + " " + pose + ": " + r.result->message);
    }
    return r.result;
  }

  PolicyRun::Result::SharedPtr policy(const std::string & name, double timeout, int target = -1)
  {
    PolicyRun::Goal g;
    g.policy_name = name;
    g.timeout_sec = static_cast<float>(timeout);
    g.target_slot = target;
    if (!pol_->wait_for_action_server(5s)) {
      throw std::runtime_error("policy_node 없음");
    }
    rclcpp_action::Client<PolicyRun>::SendGoalOptions opt;
    opt.feedback_callback = [this](auto, const std::shared_ptr<const PolicyRun::Feedback> fb) {
        {
          std::lock_guard<std::mutex> lk(s_m_);
          phase_ = fb->phase;
          insert_p_ = fb->insert_p;
        }
        publish();
      };
    pol_cancel_ = false;
    in_policy_ = true;                   // 이 동안 cancel 이 오면 정책 중단 (command 참고)
    struct Done {std::atomic<bool> & f; ~Done() {f = false;}} done{in_policy_};
    auto gh = pol_->async_send_goal(g, opt).get();
    if (!gh) {
      throw std::runtime_error("policy " + name + " 거부됨");
    }
    return pol_->async_get_result(gh).get().result;
  }

  Slots detect()
  {
    const Slots s = detect_raw(12);
    show_occ(s);
    return s;
  }

  Slots detect_raw(int frames)
  {
    if (!det_->wait_for_service(5s)) {
      throw std::runtime_error("perception_node 없음");
    }
    auto req = std::make_shared<DetectSlots::Request>();
    req->frames = frames;
    auto res = det_->async_send_request(req).get();
    if (!res->ok) {
      throw std::runtime_error("칸 판정: " + res->message);
    }
    Slots s;
    for (size_t i = 0; i < 5; ++i) {
      s.socket[i] = i < res->socket.size() && res->socket[i];
      s.plug[i] = i < res->plug.size() && res->plug[i];
      s.product[i] = i < res->product.size() && res->product[i];
    }
    return s;
  }

  void show_occ(const Slots & s)
  {
    std::lock_guard<std::mutex> lk(s_m_);
    occ_ = s;
    occ_known_ = true;
  }

  static int first_in(const std::vector<int64_t> & order, const Occ & occ, bool want)
  {
    for (auto k : order) {
      if (k >= 1 && k <= 5 && occ[k - 1] == want) {
        return static_cast<int>(k);
      }
    }
    return -1;
  }

  // ---------------------------------------------------------------- 작업 루프
  void loop()
  {
    std::optional<Slots> occ_track;     // 겹치기: 지난 판정 + 쓴 칸 반영 (오른팔이 트레이 위라 탑캠이 가려질 수 있음)
    bool left_job = false, right_away = false, at_ready = false;
    auto reset_pipe = [&]() {
        stop_pre_watch(false);
        if (left_job) {
          try {arm("left", "join_left");} catch (const std::exception &) {}
        }
        left_job = false;
        pre_si_ = -1;
        occ_track.reset();
        right_away = false;
      };
    auto go_home_ready = [&]() {         // 할 일 없을 때: 그리퍼 열고 준비 자세로
        reset_pipe();
        arm("right", "grip", -1, -1, "open");
        set_state("running", 6, "준비 자세로");
        arm("both", "ready");
        at_ready = arms_clear_ = true;
      };
    // 정지 요청이 있으면 다음 단계(next) 시작 전에 멈춤. resume → 그대로 이어서, cancel → Stop("cancel 명령")
    auto pause_point = [&](const std::string & next, int next_step) {
        if (!pause_req_) {
          return;
        }
        stop_pre_watch(false);           // 멈춘 동안 왼팔이 새로 출발하지 않게 (이미 집는 중이면 그 동작은 끝냄)
        paused_ = true;
        hold_step_ = next_step;          // 화면: 이 단계부터 이어서
        set_state("paused", 8, "정지 (" + next + " 전): 재개 = 이어서, 취소 = 그리퍼 열고 작업 취소 (쥔 부품 받을 준비)");
        bool ab = false;
        {
          std::unique_lock<std::mutex> lk(m_);
          resume_ = false;
          abort_ = false;
          idle_hands_ = true;
          cv_.wait(lk, [this] {return resume_ || abort_ || quit_;});
          idle_hands_ = false;
          ab = abort_;
          pause_req_ = false;
          paused_ = false;
          hold_step_ = -1;
        }
        if (quit_) {
          throw Stop("quit");
        }
        if (ab) {
          throw Stop("cancel 명령");
        }
        RCLCPP_INFO(get_logger(), "재개 → %s", next.c_str());   // 바로 다음 set_state 가 그 단계를 띄움
      };

    while (!quit_) {
      // ---- 0 명령 대기
      if (!has_work()) {
        if (!at_ready && (left_job || right_away)) {
          try {
            go_home_ready();
          } catch (const std::exception & e) {
            set_state("error", 8, std::string("준비 자세 실패: ") + e.what());
          }
        }
        {
          std::lock_guard<std::mutex> lk(s_m_);
          task_.clear();
          si_ = pi_ = tgt_ = -1;
        }
        in_cycle_ = false;
        pause_req_ = false;
        set_state("idle", 0, "명령 대기 (조립 요청 또는 자동 반복)");
        std::unique_lock<std::mutex> lk(m_);
        idle_hands_ = true;
        cv_.wait(lk, [this] {return quit_ || auto_ || !queue_.empty() || d_active_;});
        idle_hands_ = false;
        continue;
      }
      try {
        stop_ = false;
        std::string cur;
        {
          std::lock_guard<std::mutex> lk(m_);
          cur = queue_.empty() ? std::string("auto") : queue_.front();
          running_ = queue_.empty() ? std::string() : cur;
          in_cycle_ = true;
          if (!running_.empty()) {
            emit_event(running_, "started", "");
          }
        }
        {
          std::lock_guard<std::mutex> ls(s_m_);   // 잠금 순서: s_m_ → m_ (publish 와 같게), 동시에 둘 다 잡지 않음
          task_ = cur;
        }
        if (!at_ready && !left_job && !right_away) {
          set_state("running", 6, "준비 자세로");
          arm("both", "ready");
          at_ready = arms_clear_ = true;
        }
        const auto t_cycle = Clock::now();
        ++cycle_;
        // ---- 1 판정
        stop_pre_watch(true);            // 소켓 감시 끝: 그 사이 왼팔이 먼저 집기 시작했으면 pre_si_ 에 있음
        if (left_job && pre_si_ < 0) {
          arm("left", "join_left");
          left_job = false;
        }
        Slots occ;
        bool fresh = false;
        while (true) {
          check_stop();
          if (occ_track && !fresh) {     // 겹치기: 오른팔이 다음 플러그 집기 직전 → 플러그 트레이만 확인
            set_state("running", 1, "플러그 확인");
            check_groups({"plug"});
            occ = snap();
          } else {
            if (right_away) {            // 탑캠 시야 확보는 준비 자세에서
              arm("right", "ready");
              right_away = false;
            }
            set_state("running", 1, "탑캠 판정");
            occ = detect();
          }
          if (d_active_) {               // 배달 요청: 집기 전이라 빈손 → 트레이에서 바로 실음
            const bool was_away = right_away;
            serve_tray(right_away);      // 트레이에 모자라면 아무것도 안 함 (팔 안 움직임)
            if (was_away && !right_away) {
              occ_track.reset();         // 오른팔이 준비 자세로 옴 → 다음 판정은 실제로
            }
            occ = snap();
            if (!has_work()) {           // 배달만 하러 깼고 다 실음 → 명령 대기로
              throw Stop("배달 끝");
            }
          }
          si_ = pre_si_ >= 0 ? pre_si_.load() : first_in(pick_order_, occ.socket, true);
          pi_ = first_in(pick_order_, occ.plug, true);
          tgt_ = first_in(order_, occ.product, false);
          if (si_ > 0 && pi_ > 0 && (tgt_ > 0 || direct_ready())) {   // 결합한 걸 바로 실을 거면 빈칸 없어도 됨
            break;
          }
          if (occ_track && !fresh) {     // 추적값으로 부족하면 실제로 다시 봄
            fresh = true;
            continue;
          }
          set_state("waiting", 7, std::string(si_ < 0 ? "소켓 없음 " : "") + (pi_ < 0 ? "플러그 없음 " : "") +
            (tgt_ < 0 ? "완성품 트레이 꽉 참" : "") + " → 대기");
          std::unique_lock<std::mutex> lk(m_);
          live_event_ = false;
          d_wake_ = false;
          cv_.wait_for(lk, std::chrono::duration<double>(wait_poll_),
            [this] {return stop_ || quit_ || live_event_ || pause_req_ || d_wake_;});
          if (!auto_ && queue_.empty() && !d_active_) {
            throw Stop("작업 취소");
          }
          lk.unlock();
          pause_point("부품 대기", 1);
        }
        // ---- 2 집기
        pause_point("집기", 2);
        at_ready = arms_clear_ = false;
        set_state("running", 2, "집기: 소켓 " + std::to_string(si_) + "번 칸, 플러그 " + std::to_string(pi_) + "번 칸");
        if (pre_si_ >= 0) {
          arm("right", "pick", pi_);
          const int got = arm("left", "join_left")->held_slot;
          left_job = false;
          if (got < 0) {                 // 미리 집기 실패 → 다시 판정해서 왼팔만
            arm("left", "ready");
            occ = detect();
            si_ = first_in(pick_order_, occ.socket, true);
            if (si_ < 0) {
              throw std::runtime_error("왼팔 미리 집기 실패 후 소켓 없음");
            }
            arm("left", "pick", si_);
          }
          pre_si_ = -1;
        } else {
          if (right_away) {
            arm("right", "ready");
          }
          arm("both", "pick", si_, pi_);
        }
        right_away = false;
        // 집기 끝, 결합 전에 배달 요청: 트레이에 다 있으면 플러그 도로 내려놓고 (왼팔은 소켓 쥔 채) 실은 뒤 다시 집기
        // (모자라면 끊지 않음: 결합 끝에 이것까지 치면 되는지 다시 봄)
        const Occ prod_now = snap().product;
        if (d_active_ && (d_cancel_ || static_cast<int>(std::count(prod_now.begin(), prod_now.end(), true)) >= d_need())) {
          if (d_cancel_) {
            finish_deliver("canceled", "취소");
          } else {
            {
              DeliverTask dt(this);
              set_state("running", 9, "배달: 플러그를 " + std::to_string(pi_) + "번 칸에 도로 내려놓기 (왼팔은 소켓 쥔 채 대기)");
              arm("right", "place_back", pi_);
            }
            bool away = true;
            serve_tray(away);
            set_state("running", 2, "플러그 다시 집기: " + std::to_string(pi_) + "번 칸");
            arm("right", "pick", pi_);
          }
        }
        // ---- 3 결합
        pause_point("결합", 3);
        set_state("running", 3, "결합 (학습 동작)");
        auto rb = policy("combine", combine_timeout_);
        if (!rb->ok && pol_cancel_.exchange(false)) {
          throw Stop("cancel 명령");     // 결합 중 취소: 아래 Stop 처리에서 그리퍼 열고 준비 자세로
        }
        if (!rb->ok) {
          reset_pipe();
          wait_resume("결합 중단 (" + rb->message + "): 그리퍼에 남은 부품을 손으로 받을 준비");
          arm("both", "grip", -1, -1, "open");
          arm("both", "ready");
          at_ready = arms_clear_ = true;
          finish_task(false);
          continue;
        }
        // 결합 끝에 배달이 남아 있으면: 트레이에 꽂지 않고 바로 실음
        if (serve_direct()) {
          arm("left", "ready");
          bool away = false;
          serve_tray(away, true);        // 남은 건 트레이에서 (오른팔은 이미 첫 칸 위)
          Slots t = snap();
          t.socket[si_ - 1] = false;
          t.plug[pi_ - 1] = false;
          show_occ(t);
          finish_task(true);
          at_ready = arms_clear_ = true;
          continue;
        }
        // ---- 4 완성품 들고 칸 위로 (+ 다음 작업이 있으면 왼팔 다음 소켓 미리 집기)
        // 결합 끝 (양팔 가운데): 완성품 두기 직전 → 완성품 트레이, 왼팔 다음 소켓 집기 직전 → 소켓 트레이 확인
        pause_point("완성품 칸 위로", 4);
        const bool pre = pipeline_ && has_next_work();
        {
          set_state("running", 4, "칸 확인");
          const Occ prod = check_groups(pre ? std::vector<std::string>{"product", "socket"} :
              std::vector<std::string>{"product"}).product;
          if (prod[tgt_ - 1]) {
            const int t2 = first_in(order_, prod, false);
            RCLCPP_WARN(get_logger(), "완성품 칸 %d 이 차 있음 → %d", tgt_.load(), t2);
            if (t2 < 0) {
              wait_resume("완성품 트레이 꽉 참 (완성품 쥔 채로 멈춤): 칸 비우기");
              tgt_ = first_in(order_, check_groups({"product"}).product, false);
              if (tgt_ < 0) {
                throw std::runtime_error("완성품 빈칸 없음");
              }
            } else {
              tgt_ = t2;
            }
          }
        }
        const Slots now_occ = snap();
        Occ filled = now_occ.product;
        filled[tgt_ - 1] = false;
        int next_si = -1;
        if (pre) {
          Occ soc = now_occ.socket;
          soc[si_ - 1] = false;
          next_si = first_in(pick_order_, soc, true);
        }
        pre_si_ = next_si;               // 화면: 왼팔이 지금부터 다음 소켓 집으러 감 (실패하면 reset_pipe 가 지움)
        set_state("running", 4, "완성품 → 칸 " + std::to_string(tgt_) + (next_si > 0 ?
          " (왼팔은 소켓 " + std::to_string(next_si) + "번 칸 미리 집기)" : ""));
        bool place_ok = true;
        try {
          arm("right", "place_near", tgt_, next_si, "", std::vector<bool>(filled.begin(), filled.end()));
          left_job = true;
          if (pipeline_ && next_si < 0) {
            start_pre_watch();
          }
        } catch (const std::exception & e) {
          place_ok = false;
          note(std::string("완성품 칸 위로 못 감: ") + e.what());
          set_state("running", 4, std::string("칸 위로 못 감: ") + e.what());
        }
        // 칸 위로 가는 동안 배달 요청: 꽂지 않고 바로 실음 (왼팔 미리 집기는 그대로)
        if (place_ok && serve_direct()) {
          bool away = false;
          serve_tray(away, true);        // 남은 건 트레이에서 (오른팔은 이미 첫 칸 위)
          Slots t = snap();
          t.socket[si_ - 1] = false;
          t.plug[pi_ - 1] = false;
          show_occ(t);
          finish_task(true);
          right_away = false;
          continue;
        }
        // ---- 5 놓기
        if (place_ok) {
          pause_point("놓기", 5);
          set_state("running", 5, "놓기 (학습 동작) → 완성품 " + std::to_string(tgt_) + "번 칸");
          place_ok = policy("place", place_timeout_, tgt_)->ok;
          if (!place_ok && pol_cancel_.exchange(false)) {
            throw Stop("cancel 명령");   // 놓기 중 취소: 그리퍼 열고 준비 자세로
          }
        }
        if (!place_ok) {
          reset_pipe();
          wait_resume("완성품 놓기 중단 (쥔 채로 멈춤): 완성품을 손으로 받을 준비");
          arm("right", "grip", -1, -1, "open");
          arm("both", "ready");
          at_ready = arms_clear_ = true;
          finish_task(false);
          continue;
        }
        last_cycle_s_ = std::chrono::duration<double>(Clock::now() - t_cycle).count();
        // ---- 6 다음
        Slots t = snap();                // 쓴 칸 반영 (화면·다음 사이클), 실시간으로 바뀐 칸 포함
        t.socket[si_ - 1] = false;
        t.plug[pi_ - 1] = false;
        t.product[tgt_ - 1] = true;
        show_occ(t);
        finish_task(true);
        if (d_active_ && (d_cancel_ || tray_count() >= d_need())) {   // 놓는 동안 배달 요청: 꽂은 것까지 다시 집어 실음
          arm("right", "grip", -1, -1, "open");
          right_away = true;
          serve_tray(right_away);
          t = snap();
        }
        pause_point("다음 작업", 6);
        if (pipeline_ && has_work()) {   // 겹치기: 준비 자세 안 거치고 오른팔은 놓은 자리에서 바로 다음 플러그로
          set_state("running", 6, "다음 작업으로 (겹치기)");
          occ_track = t;
          arm("right", "grip", -1, -1, "open");
          right_away = true;
        } else {
          go_home_ready();
        }
      } catch (const Stop & e) {
        try {reset_pipe();} catch (...) {}
        at_ready = arms_clear_ = false;
        pause_req_ = false;
        if (std::string(e.what()) == "cancel 명령") {   // 정지 중 취소 · 정책(결합·놓기) 중 취소: 그리퍼 열고 준비 자세로
          finish_task(false, false, "canceled", "취소");
          finish_deliver("canceled", "취소");
          try {
            set_state("running", 6, "취소: 그리퍼 열고 준비 자세로");
            arm("both", "grip", -1, -1, "open");
            arm("both", "ready");
            at_ready = arms_clear_ = true;
          } catch (const std::exception & e2) {
            RCLCPP_ERROR(get_logger(), "취소 뒤 준비 자세 실패: %s", e2.what());
          }
          set_state("idle", 0, "취소됨 (명령 대기)");
        } else if (std::string(e.what()) == "stop 명령") {
          finish_task(false, false, "canceled");
          finish_deliver("canceled", "stop");
          {
            std::lock_guard<std::mutex> lk(m_);
            for (const auto & t : queue_) {
              emit_event(t, "canceled", "stop");
            }
            queue_.clear();
          }
          set_state("idle", 0, "멈춤 (명령 대기)");
        } else if (std::string(e.what()) == "배달 끝") {
          try {
            go_home_ready();
          } catch (const std::exception & e2) {
            RCLCPP_ERROR(get_logger(), "배달 뒤 준비 자세 실패: %s", e2.what());
          }
        }
      } catch (const std::exception & e) {
        try {reset_pipe();} catch (...) {}
        at_ready = arms_clear_ = false;
        finish_task(false, false, "failed", e.what());
        finish_deliver("failed", std::string("셀 정지: ") + e.what());   // 안 끝내면 아래 대기가 바로 깨서 계속 다시 돎
        {
          std::lock_guard<std::mutex> lk(m_);
          for (const auto & t : queue_) {
            emit_event(t, "canceled", std::string("셀 정지: ") + e.what());
          }
          queue_.clear();
          auto_ = false;
        }
        {
          std::lock_guard<std::mutex> ls(s_m_);
          const int st = step_;
          hold_step_ = (st >= 1 && st <= 6) || st == 9 ? st : -1;   // 화면: 오류가 난 단계
        }
        set_state("error", 8, std::string("오류: ") + e.what() +
          " → 팔·부품 상태를 확인하고 필요하면 오른팔 놓기, 그다음 새 조립 요청 (재개는 안 됨)");
        std::unique_lock<std::mutex> lk(m_);   // 오류 뒤에는 새 명령이 올 때까지
        idle_hands_ = true;
        cv_.wait(lk, [this] {return quit_ || auto_ || !queue_.empty() || d_active_;});
        idle_hands_ = false;
        hold_step_ = -1;
      }
    }
  }

  // 지금 작업 끝 (성공/실패): 큐에서 빼고 셈. ev 를 주면 그 이벤트로 (stop → canceled, 오류 → failed)
  void finish_task(bool ok, bool count = true, const std::string & ev = "", const std::string & why = "")
  {
    std::lock_guard<std::mutex> lk(m_);
    if (!queue_.empty() && (running_.empty() || queue_.front() == running_)) {
      RCLCPP_INFO(get_logger(), "작업 %s %s", queue_.front().c_str(), ok ? "완료" : "실패");
      emit_event(queue_.front(), ev.empty() ? (ok ? "done" : "failed") : ev, why);
      queue_.pop_front();
    }
    running_.clear();
    if (count) {
      (ok ? done_ : failed_)++;
    }
  }

  // {"task":"t-17/1","event":"started|done|failed|canceled","message":"..."}  (m_ 잡은 채로 불러도 됨)
  void note(const std::string & text, bool warn = true)
  {
    if (warn) {
      RCLCPP_WARN(get_logger(), "%s", text.c_str());
    } else {
      RCLCPP_INFO(get_logger(), "%s", text.c_str());
    }
    std_msgs::msg::String m;
    m.data = (warn ? "!" : "") + text;      // ! = 거절·실패 (화면에서 빨강)
    note_pub_->publish(m);
  }

  void emit_event(const std::string & task, const std::string & ev, const std::string & why)
  {
    std_msgs::msg::String m;
    m.data = "{\"task\":\"" + json_escape(task) + "\",\"event\":\"" + ev + "\",\"message\":\"" + json_escape(why) +
      "\"}";
    event_pub_->publish(m);
  }

  bool pipeline_ = true;
  std::vector<int64_t> pick_order_, order_, deliver_order_;
  double wait_poll_ = 2.0, combine_timeout_ = 25.0, place_timeout_ = 25.0;
  rclcpp_action::Client<ArmMove>::SharedPtr arm_;
  rclcpp_action::Client<PolicyRun>::SharedPtr pol_;
  rclcpp::Client<DetectSlots>::SharedPtr det_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_, event_pub_, pol_cmd_, note_pub_;
  std::atomic<bool> waiting_resume_{false};   // wait_resume 중 (실패로 멈춤, 재개 기다림)
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr cmd_sub_, live_sub_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::thread worker_;
  std::atomic<bool> quit_{false}, stop_{false}, auto_{false}, dirty_{false};
  std::atomic<bool> pause_req_{false}, paused_{false}, abort_{false}, in_cycle_{false};   // 정지(B+): 단계 사이에서 멈춤
  std::atomic<bool> in_policy_{false}, pol_cancel_{false};   // 정책(결합·놓기) 도는 중 / 그 중에 취소가 옴
  std::atomic<int> hold_step_{-1};
  std::atomic<bool> idle_hands_{false};  // 작업 스레드가 사람·명령을 기다리는 중 (팔 안 움직임) → 수동 그리퍼 열기 허용       // 멈춤(8) 동안: 정지면 이어서 할 단계, 실패면 멈춘 단계
  std::mutex m_;                         // 큐·명령
  std::condition_variable cv_;
  std::deque<std::string> queue_;
  std::string running_;                  // 지금 하는 큐 항목 (m_)
  bool resume_ = false;
  int task_seq_ = 0;
  // 배달 (한 번에 하나). d_id_ 는 m_
  std::string d_id_;
  std::atomic<int> d_n_{0}, d_done_{0};
  std::atomic<bool> d_active_{false}, d_cancel_{false}, d_wake_{false};
  std::atomic<int> d_slot_{0};           // 지금 꺼내는 완성품 칸 (HMI), 0 = 없음
  std::vector<int> direct_take_;         // 바로 실은 뒤 이어서 꺼낼 칸 (일하는 스레드만)

  std::mutex s_m_;                       // 화면 상태
  std::string state_ = "idle", msg_, task_, phase_;
  int step_ = -1;
  Clock::time_point step_t0_ = Clock::now();
  float insert_p_ = -1;
  Slots occ_;
  bool occ_known_ = false;
  std::atomic<bool> live_event_{false};
  std::atomic<bool> arms_clear_{true};
  std::thread pre_watch_;                // 다음 소켓 감시 (결합 뒤 소켓 없었을 때)
  std::atomic<bool> pre_armed_{false};
  std::mutex pre_m_;
  std::string pre_err_;
  double pre_poll_ = 0.5;  // 양팔 준비 자세 (탑캠 시야 확보) — 실시간 판정 반영 조건
  int check_frames_ = 4;
  std::atomic<int> cycle_{0}, done_{0}, failed_{0}, si_{-1}, pi_{-1}, tgt_{-1}, pre_si_{-1};
  double last_cycle_s_ = 0;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<MissionNode>();
  rclcpp::executors::MultiThreadedExecutor ex;   // 작업 스레드가 future 를 기다리는 동안 응답 받기
  ex.add_node(node);
  ex.spin();
  rclcpp::shutdown();
  return 0;
}
