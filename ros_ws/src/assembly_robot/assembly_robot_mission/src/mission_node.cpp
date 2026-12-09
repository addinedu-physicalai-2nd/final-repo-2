// ② 임무층: 조립 사이클 상태머신 (omx_cell_infer 의 auto-pick 사이클 이식, 겹치기 포함)
//   1 판정(탑캠) → 2 집기(IK) → 3 결합(정책 combine) → 4 칸 위로(IK, 다음 작업 있으면 왼팔은 다음 소켓 미리 집기)
//   → 5 놓기(정책 place) → 6 다음 작업 / 준비 자세 / 7 부품·빈칸 대기 / 8 멈춤(사람 확인 필요) / 0 명령 대기
// 명령: /mission/command (std_msgs/String)
//   assemble [task_id]  조립 1개 요청 (큐에 쌓임)       start  자동 반복 (부품 있는 만큼)
//   stop                지금 단계 끝나면 멈춤 + 큐 비움   resume 멈춤(8) 뒤 다시 진행
//   cancel              큐만 비움 (지금 것은 끝까지)      once   조립 1개 (assemble 과 같음)
// 상태: /mission/state (std_msgs/String, JSON 한 줄, 바뀔 때 + 1 s 마다)
#include <assembly_robot_interfaces/action/arm_move.hpp>
#include <assembly_robot_interfaces/action/policy_run.hpp>
#include <assembly_robot_interfaces/srv/detect_slots.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_msgs/msg/string.hpp>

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
    combine_timeout_ = declare_parameter("combine_timeout", 25.0);
    place_timeout_ = declare_parameter("place_timeout", 25.0);
    arm_ = rclcpp_action::create_client<ArmMove>(this, "arm_move");
    pol_ = rclcpp_action::create_client<PolicyRun>(this, "policy_run");
    det_ = create_client<DetectSlots>("detect_slots");
    state_pub_ = create_publisher<std_msgs::msg::String>("/mission/state", rclcpp::QoS(10).transient_local());
    cmd_sub_ = create_subscription<std_msgs::msg::String>("/mission/command", 10,
        [this](const std_msgs::msg::String & m) {command(m.data);});
    timer_ = create_wall_timer(1s, [this] {publish();});          // 화면용: 단계 경과 시간 갱신
    worker_ = std::thread([this] {loop();});
    set_state("idle", 0, "명령 대기 (assemble / start)");
  }

  ~MissionNode() override
  {
    quit_ = true;
    stop_ = true;
    cv_.notify_all();
    if (worker_.joinable()) {
      worker_.join();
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
    } else if (c == "start") {
      auto_ = true;
      stop_ = false;
    } else if (c == "stop") {
      stop_ = true;                      // 지금 단계(팔 동작) 끝나면 멈춤
      auto_ = false;
      queue_.clear();
    } else if (c == "cancel") {
      queue_.clear();
      auto_ = false;
    } else if (c == "resume") {
      resume_ = true;
    } else {
      RCLCPP_WARN(get_logger(), "모르는 명령: %s", raw.c_str());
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
    {
      std::lock_guard<std::mutex> lq(m_);
      q.assign(queue_.begin(), queue_.end());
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
      << ",\"phase\":\"" << json_escape(phase_) << "\",\"insert_p\":" << insert_p_ << ",\"occ\":{\"socket\":";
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

  void check_stop()
  {
    if (stop_ || quit_) {
      throw Stop("stop 명령");
    }
  }

  // 사람 확인이 필요할 때 (중단 뒤 부품을 손으로 받기 등): resume 올 때까지
  void wait_resume(const std::string & why)
  {
    set_state("paused", 8, why + " → 확인 뒤 resume");
    std::unique_lock<std::mutex> lk(m_);
    resume_ = false;
    cv_.wait(lk, [this] {return resume_ || stop_ || quit_;});
    lk.unlock();
    check_stop();
  }

  bool has_work()
  {
    std::lock_guard<std::mutex> lk(m_);
    return auto_ || !queue_.empty();
  }

  // 지금 작업 다음에도 할 일이 있나 (겹치기: 왼팔 다음 소켓 미리 집기 여부)
  bool has_next_work()
  {
    std::lock_guard<std::mutex> lk(m_);
    return auto_ || queue_.size() > 1;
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
    auto gh = pol_->async_send_goal(g, opt).get();
    if (!gh) {
      throw std::runtime_error("policy " + name + " 거부됨");
    }
    return pol_->async_get_result(gh).get().result;
  }

  struct Slots
  {
    Occ socket{}, plug{}, product{};
  };

  Slots detect()
  {
    if (!det_->wait_for_service(5s)) {
      throw std::runtime_error("perception_node 없음");
    }
    auto req = std::make_shared<DetectSlots::Request>();
    req->frames = 12;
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
    show_occ(s);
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
        at_ready = true;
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
        set_state("idle", 0, "명령 대기 (assemble / start)");
        std::unique_lock<std::mutex> lk(m_);
        cv_.wait(lk, [this] {return quit_ || auto_ || !queue_.empty();});
        continue;
      }
      try {
        stop_ = false;
        std::string cur;
        {
          std::lock_guard<std::mutex> lk(m_);
          cur = queue_.empty() ? std::string("auto") : queue_.front();
        }
        {
          std::lock_guard<std::mutex> ls(s_m_);   // 잠금 순서: s_m_ → m_ (publish 와 같게), 동시에 둘 다 잡지 않음
          task_ = cur;
        }
        if (!at_ready && !left_job && !right_away) {
          set_state("running", 6, "준비 자세로");
          arm("both", "ready");
          at_ready = true;
        }
        const auto t_cycle = Clock::now();
        ++cycle_;
        // ---- 1 판정
        if (left_job && pre_si_ < 0) {
          arm("left", "join_left");
          left_job = false;
        }
        Slots occ;
        bool fresh = false;
        while (true) {
          check_stop();
          if (occ_track && !fresh) {
            occ = *occ_track;
          } else {
            if (right_away) {            // 탑캠 시야 확보는 준비 자세에서
              arm("right", "ready");
              right_away = false;
            }
            set_state("running", 1, "탑캠 판정");
            occ = detect();
          }
          si_ = pre_si_ >= 0 ? pre_si_.load() : first_in(pick_order_, occ.socket, true);
          pi_ = first_in(pick_order_, occ.plug, true);
          tgt_ = first_in(order_, occ.product, false);
          if (si_ > 0 && pi_ > 0 && tgt_ > 0) {
            break;
          }
          if (occ_track && !fresh) {     // 추적값으로 부족하면 실제로 다시 봄
            fresh = true;
            continue;
          }
          set_state("waiting", 7, std::string(si_ < 0 ? "소켓 없음 " : "") + (pi_ < 0 ? "플러그 없음 " : "") +
            (tgt_ < 0 ? "완성품 트레이 꽉 참" : "") + " → 대기");
          std::unique_lock<std::mutex> lk(m_);
          cv_.wait_for(lk, std::chrono::duration<double>(wait_poll_), [this] {return stop_ || quit_;});
          if (!auto_ && queue_.empty()) {
            throw Stop("작업 취소");
          }
        }
        // ---- 2 집기
        at_ready = false;
        set_state("running", 2, "집기: 소켓 slot" + std::to_string(si_) + " / 플러그 plug" + std::to_string(pi_));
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
        // ---- 3 결합
        set_state("running", 3, "결합 (정책 combine)");
        auto rb = policy("combine", combine_timeout_);
        if (!rb->ok) {
          reset_pipe();
          wait_resume("결합 중단 (" + rb->message + "): 그리퍼에 남은 부품을 손으로 받을 준비");
          arm("both", "grip", -1, -1, "open");
          arm("both", "ready");
          at_ready = true;
          finish_task(false);
          continue;
        }
        // ---- 4 완성품 들고 칸 위로 (+ 다음 작업이 있으면 왼팔 다음 소켓 미리 집기)
        Occ filled = occ.product;
        filled[tgt_ - 1] = false;
        int next_si = -1;
        if (pipeline_ && has_next_work()) {
          Occ soc = occ.socket;
          soc[si_ - 1] = false;
          next_si = first_in(pick_order_, soc, true);
        }
        set_state("running", 4, "완성품 → 칸 " + std::to_string(tgt_) + (next_si > 0 ?
          " (왼팔은 slot" + std::to_string(next_si) + " 미리 집기)" : ""));
        bool place_ok = true;
        try {
          arm("right", "place_near", tgt_, next_si, "", std::vector<bool>(filled.begin(), filled.end()));
          left_job = true;
          pre_si_ = next_si;
        } catch (const std::exception & e) {
          place_ok = false;
          set_state("running", 4, std::string("!! 칸 위로 못 감: ") + e.what());
        }
        // ---- 5 놓기
        if (place_ok) {
          set_state("running", 5, "놓기 (정책 place) → 칸 " + std::to_string(tgt_));
          place_ok = policy("place", place_timeout_, tgt_)->ok;
        }
        if (!place_ok) {
          reset_pipe();
          wait_resume("완성품 놓기 중단 (쥔 채로 멈춤): 완성품을 손으로 받을 준비");
          arm("right", "grip", -1, -1, "open");
          arm("both", "ready");
          at_ready = true;
          finish_task(false);
          continue;
        }
        last_cycle_s_ = std::chrono::duration<double>(Clock::now() - t_cycle).count();
        // ---- 6 다음
        Slots t = occ;                   // 쓴 칸 반영 (화면·다음 사이클)
        t.socket[si_ - 1] = false;
        t.plug[pi_ - 1] = false;
        t.product[tgt_ - 1] = true;
        show_occ(t);
        finish_task(true);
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
        at_ready = false;
        if (std::string(e.what()) == "stop 명령") {
          finish_task(false, false);
          {
            std::lock_guard<std::mutex> lk(m_);
            queue_.clear();
          }
          set_state("idle", 0, "멈춤 (stop)");
        }
      } catch (const std::exception & e) {
        try {reset_pipe();} catch (...) {}
        at_ready = false;
        finish_task(false, false);
        {
          std::lock_guard<std::mutex> lk(m_);
          queue_.clear();
          auto_ = false;
        }
        set_state("error", 8, std::string("정지: ") + e.what());
        std::unique_lock<std::mutex> lk(m_);   // 오류 뒤에는 새 명령이 올 때까지
        cv_.wait(lk, [this] {return quit_ || auto_ || !queue_.empty();});
      }
    }
  }

  // 지금 작업 끝 (성공/실패): 큐에서 빼고 셈
  void finish_task(bool ok, bool count = true)
  {
    std::lock_guard<std::mutex> lk(m_);
    if (!queue_.empty()) {
      RCLCPP_INFO(get_logger(), "작업 %s %s", queue_.front().c_str(), ok ? "완료" : "실패");
      queue_.pop_front();
    }
    if (count) {
      (ok ? done_ : failed_)++;
    }
  }

  bool pipeline_ = true;
  std::vector<int64_t> pick_order_, order_;
  double wait_poll_ = 2.0, combine_timeout_ = 25.0, place_timeout_ = 25.0;
  rclcpp_action::Client<ArmMove>::SharedPtr arm_;
  rclcpp_action::Client<PolicyRun>::SharedPtr pol_;
  rclcpp::Client<DetectSlots>::SharedPtr det_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr cmd_sub_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::thread worker_;
  std::atomic<bool> quit_{false}, stop_{false}, auto_{false}, dirty_{false};
  std::mutex m_;                         // 큐·명령
  std::condition_variable cv_;
  std::deque<std::string> queue_;
  bool resume_ = false;
  int task_seq_ = 0;

  std::mutex s_m_;                       // 화면 상태
  std::string state_ = "idle", msg_, task_, phase_;
  int step_ = -1;
  Clock::time_point step_t0_ = Clock::now();
  float insert_p_ = -1;
  Slots occ_;
  bool occ_known_ = false;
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
