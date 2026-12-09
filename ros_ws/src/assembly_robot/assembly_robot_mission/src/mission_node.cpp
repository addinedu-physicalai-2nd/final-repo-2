// ② 임무층: 조립 사이클 상태머신 (omx_cell_infer 의 auto-pick 사이클 이식, 겹치기 포함)
//   1 판정(탑캠) → 2 집기(IK) → 3 결합(정책 combine) → 4 칸 위로(IK, 왼팔은 다음 소켓 미리 집기)
//   → 5 놓기(정책 place) → 6 다음 사이클 준비(겹치기면 바로, 아니면 준비 자세로) / 7 부품·빈칸 대기 / 8 멈춤(사람 확인 필요)
// 명령: /mission/command (std_msgs/String) start / stop / resume / once
// 상태: /mission/state (std_msgs/String, JSON 한 줄)
#include <assembly_robot_interfaces/action/arm_move.hpp>
#include <assembly_robot_interfaces/action/policy_run.hpp>
#include <assembly_robot_interfaces/srv/detect_slots.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_msgs/msg/string.hpp>

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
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

struct Stop : std::runtime_error
{
  using std::runtime_error::runtime_error;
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
    combine_timeout_ = declare_parameter("combine_timeout", 25.0);
    place_timeout_ = declare_parameter("place_timeout", 25.0);
    arm_ = rclcpp_action::create_client<ArmMove>(this, "arm_move");
    pol_ = rclcpp_action::create_client<PolicyRun>(this, "policy_run");
    det_ = create_client<DetectSlots>("detect_slots");
    state_pub_ = create_publisher<std_msgs::msg::String>("/mission/state", rclcpp::QoS(10).transient_local());
    cmd_sub_ = create_subscription<std_msgs::msg::String>("/mission/command", 10,
        [this](const std_msgs::msg::String & m) {command(m.data);});
    publish_state("idle", 0, "대기 (start 명령으로 시작)");
  }

  ~MissionNode() override
  {
    stop_ = true;
    cv_.notify_all();
    if (worker_.joinable()) {
      worker_.join();
    }
  }

private:
  // ---------------------------------------------------------------- 명령·상태
  void command(const std::string & c)
  {
    if (c == "start" || c == "once") {
      if (running_) {
        return;
      }
      if (worker_.joinable()) {
        worker_.join();
      }
      stop_ = false;
      once_ = c == "once";
      running_ = true;
      worker_ = std::thread([this] {loop();});
    } else if (c == "stop") {
      stop_ = true;                      // 지금 단계가 끝나면 멈춤 (팔 동작 중간에 끊지 않음)
      cv_.notify_all();
    } else if (c == "resume") {
      std::lock_guard<std::mutex> lk(m_);
      resume_ = true;
      cv_.notify_all();
    }
  }

  void publish_state(const std::string & state, int step, const std::string & msg)
  {
    std::ostringstream o;
    o << "{\"state\":\"" << state << "\",\"step\":" << step << ",\"cycle\":" << cycle_ << ",\"done\":" << done_
      << ",\"socket\":" << si_ << ",\"plug\":" << pi_ << ",\"product\":" << tgt_ << ",\"message\":\"" << msg << "\"}";
    std_msgs::msg::String m;
    m.data = o.str();
    state_pub_->publish(m);
    RCLCPP_INFO(get_logger(), "[%d] %s", step, msg.c_str());
  }

  void check_stop()
  {
    if (stop_) {
      throw Stop("stop 명령");
    }
  }

  // 사람 확인이 필요할 때 (중단 뒤 부품을 손으로 받기 등): resume 올 때까지
  void wait_resume(const std::string & why)
  {
    publish_state("paused", 8, why + " → 확인 뒤 resume");
    std::unique_lock<std::mutex> lk(m_);
    resume_ = false;
    cv_.wait(lk, [this] {return resume_ || stop_;});
    check_stop();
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
    auto gh = pol_->async_send_goal(g).get();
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
    return s;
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

  // ---------------------------------------------------------------- 사이클
  void loop()
  {
    std::optional<Slots> occ_track;     // 겹치기: 지난 판정 + 쓴 칸 반영 (오른팔이 트레이 위라 탑캠이 가려질 수 있음)
    int pre_si = -1;                    // 왼팔이 미리 집는 소켓 칸 (-1 없음)
    bool left_job = false, right_away = false;
    auto reset_pipe = [&]() {
        if (left_job) {
          try {arm("left", "join_left");} catch (const std::exception &) {}
        }
        left_job = false;
        pre_si = -1;
        occ_track.reset();
        right_away = false;
      };
    try {
      publish_state("running", 6, "준비 자세로");
      arm("both", "ready");
      while (true) {
        check_stop();
        ++cycle_;
        // ---- 1 판정
        if (left_job) {                  // 왼팔이 다음 소켓 미리 집는 중이면 안 기다리고 오른팔은 바로 플러그로
          if (pre_si < 0) {
            arm("left", "join_left");
            left_job = false;
          }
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
            publish_state("running", 1, "탑캠 판정");
            occ = detect();
          }
          si_ = pre_si >= 0 ? pre_si : first_in(pick_order_, occ.socket, true);
          pi_ = first_in(pick_order_, occ.plug, true);
          tgt_ = first_in(order_, occ.product, false);
          if (si_ > 0 && pi_ > 0 && tgt_ > 0) {
            break;
          }
          if (occ_track && !fresh) {     // 추적값으로 부족하면 실제로 다시 봄
            fresh = true;
            continue;
          }
          publish_state("waiting", 7, std::string(si_ < 0 ? "소켓 없음 " : "") + (pi_ < 0 ? "플러그 없음 " : "") +
            (tgt_ < 0 ? "완성품 트레이 꽉 참" : "") + " → 대기");
          std::unique_lock<std::mutex> lk(m_);
          cv_.wait_for(lk, std::chrono::duration<double>(wait_poll_), [this] {return stop_.load();});
        }
        // ---- 2 집기
        publish_state("running", 2, "집기: 소켓 slot" + std::to_string(si_) + " / 플러그 plug" + std::to_string(pi_));
        if (pre_si >= 0) {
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
          pre_si = -1;
        } else {
          if (right_away) {
            arm("right", "ready");
          }
          arm("both", "pick", si_, pi_);
        }
        right_away = false;
        // ---- 3 결합
        publish_state("running", 3, "결합 (정책 combine)");
        auto rb = policy("combine", combine_timeout_);
        if (!rb->ok) {
          reset_pipe();
          wait_resume("결합 중단 (" + rb->message + "): 그리퍼에 남은 부품을 손으로 받을 준비");
          arm("both", "grip", -1, -1, "open");
          arm("both", "ready");
          continue;
        }
        // ---- 4 완성품 들고 칸 위로 (+ 왼팔 다음 소켓 미리 집기)
        Occ filled = occ.product;
        filled[tgt_ - 1] = false;
        int next_si = -1;
        if (pipeline_) {
          Occ soc = occ.socket;
          soc[si_ - 1] = false;
          next_si = first_in(pick_order_, soc, true);
        }
        publish_state("running", 4, "완성품 → 칸 " + std::to_string(tgt_) + (next_si > 0 ?
          " (왼팔은 slot" + std::to_string(next_si) + " 미리 집기)" : ""));
        bool place_ok = true;
        try {
          arm("right", "place_near", tgt_, next_si, "", std::vector<bool>(filled.begin(), filled.end()));
          left_job = true;
          pre_si = next_si;
        } catch (const std::exception & e) {
          place_ok = false;
          publish_state("running", 4, std::string("!! 칸 위로 못 감: ") + e.what());
        }
        // ---- 5 놓기
        if (place_ok) {
          publish_state("running", 5, "놓기 (정책 place) → 칸 " + std::to_string(tgt_));
          place_ok = policy("place", place_timeout_, tgt_)->ok;
        }
        if (!place_ok) {
          reset_pipe();
          wait_resume("완성품 놓기 중단 (쥔 채로 멈춤): 완성품을 손으로 받을 준비");
          arm("right", "grip", -1, -1, "open");
          arm("both", "ready");
          continue;
        }
        ++done_;
        // ---- 6 다음 사이클
        if (once_) {
          reset_pipe();
          arm("right", "grip", -1, -1, "open");
          arm("both", "ready");
          break;
        }
        if (pipeline_) {                 // 겹치기: 준비 자세 안 거치고 오른팔은 놓은 자리에서 바로 다음 플러그로
          Slots t = occ;
          t.socket[si_ - 1] = false;
          t.plug[pi_ - 1] = false;
          t.product[tgt_ - 1] = true;
          occ_track = t;
          arm("right", "grip", -1, -1, "open");
          right_away = true;
        } else {
          reset_pipe();
          arm("right", "grip", -1, -1, "open");
          publish_state("running", 6, "준비 자세로");
          arm("both", "ready");
        }
      }
      publish_state("idle", 0, "한 사이클 끝");
    } catch (const Stop &) {
      reset_pipe();
      publish_state("idle", 0, "멈춤 (stop)");
    } catch (const std::exception & e) {
      try {reset_pipe();} catch (...) {}
      publish_state("error", 8, std::string("정지: ") + e.what());
    }
    running_ = false;
  }

  bool pipeline_ = true;
  std::vector<int64_t> pick_order_, order_;
  double wait_poll_ = 2.0, combine_timeout_ = 25.0, place_timeout_ = 25.0;
  rclcpp_action::Client<ArmMove>::SharedPtr arm_;
  rclcpp_action::Client<PolicyRun>::SharedPtr pol_;
  rclcpp::Client<DetectSlots>::SharedPtr det_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr cmd_sub_;

  std::thread worker_;
  std::atomic<bool> running_{false}, stop_{false}, once_{false};
  std::mutex m_;
  std::condition_variable cv_;
  bool resume_ = false;
  int cycle_ = 0, done_ = 0, si_ = -1, pi_ = -1, tgt_ = -1;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<MissionNode>();
  rclcpp::executors::MultiThreadedExecutor ex;   // 사이클 스레드가 future 를 기다리는 동안 응답 받기
  ex.add_node(node);
  ex.spin();
  rclcpp::shutdown();
  return 0;
}
