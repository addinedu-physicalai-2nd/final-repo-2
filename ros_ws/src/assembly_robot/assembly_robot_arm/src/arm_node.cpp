// ③ 기술층: IK 집기·준비 자세·완성품 칸 위로·그리퍼 (ArmMove action 서버, 외부 도메인)
// 팔로워 두 대는 도메인 96/97 에 따로 붙음 (ArmIO 가 Context 를 따로 만듦). 계산은 arm_core (ROS 없음, Python 과 숫자 비교됨)
#include "assembly_robot_arm/arm_io.hpp"
#include "assembly_robot_arm/cell.hpp"

#include <assembly_robot_interfaces/action/arm_move.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

using ArmMove = assembly_robot_interfaces::action::ArmMove;
using GoalHandle = rclcpp_action::ServerGoalHandle<ArmMove>;
using namespace arm_core;
using namespace std::chrono_literals;

class ArmNode : public rclcpp::Node
{
public:
  ArmNode()
  : Node("arm_node")
  {
    CellConfig & c = cfg_;
    c.teach_left = declare_parameter("teach_left", c.teach_left);
    c.teach_right = declare_parameter("teach_right", c.teach_right);
    c.ready_dth_l = declare_parameter("ready_dth_l", c.ready_dth_l);
    c.ready_dth_r = declare_parameter("ready_dth_r", c.ready_dth_r);
    c.g_open_l = declare_parameter("g_open_l", c.g_open_l);
    c.g_open_r = declare_parameter("g_open_r", c.g_open_r);
    c.g_close_l = declare_parameter("g_close_l", c.g_close_l);
    c.g_close_r = declare_parameter("g_close_r", c.g_close_r);
    c.squeeze = declare_parameter("squeeze", c.squeeze);
    c.g_miss_l = declare_parameter("g_miss_l", c.g_miss_l);
    c.g_miss_r = declare_parameter("g_miss_r", c.g_miss_r);
    c.socket_z = declare_parameter("socket_z", c.socket_z);
    c.grip_dz_l = declare_parameter("grip_dz_l", c.grip_dz_l);
    vec5_param("socket_slot_dz", c.socket_slot_dz);
    vec5_param("socket_slot_dr", c.socket_slot_dr);
    c.plug_z = declare_parameter("plug_z", c.plug_z);
    c.plug_dz = declare_parameter("plug_dz", c.plug_dz);
    vec5_param("plug_slot_dz", c.plug_slot_dz);
    c.ik_fast = declare_parameter("ik_fast", c.ik_fast);
    c.ik_speed = declare_parameter("ik_speed", c.ik_speed);
    c.merge_ik = declare_parameter("merge_ik", c.merge_ik);
    c.hop = declare_parameter("hop", c.hop);
    c.grip_fast = declare_parameter("grip_fast", c.grip_fast);
    c.left_via_home = declare_parameter("left_via_home", c.left_via_home);
    c.pick_sequential = declare_parameter("pick_sequential", c.pick_sequential);
    c.product_zone = declare_parameter("product_zone", c.product_zone);
    c.plug_slow_zone = declare_parameter("plug_slow_zone", c.plug_slow_zone);
    c.hop_up = declare_parameter("hop_up", c.hop_up);
    c.hop_lift = declare_parameter("hop_lift", c.hop_lift);
    c.min_dist = declare_parameter("min_dist", c.min_dist);
    c.place_transit_z = declare_parameter("place_transit_z", c.place_transit_z);
    c.place_r_in = declare_parameter("place_r_in", c.place_r_in);
    c.near_clear = declare_parameter("near_clear", c.near_clear);
    c.place_zone_margin = declare_parameter("place_zone_margin", c.place_zone_margin);
    c.bi_cut_release = declare_parameter("bi_cut_release", c.bi_cut_release);
    c.bi_lift_wait = declare_parameter("bi_lift_wait", c.bi_lift_wait);
    c.carry_margin = declare_parameter("carry_margin", c.carry_margin);
    c.place_parallel = declare_parameter("place_parallel", c.place_parallel);
    c.sag_comp = declare_parameter("sag_comp", c.sag_comp);
    c.sag_gain = declare_parameter("sag_gain", c.sag_gain);
    c.pull_lift = declare_parameter("pull_lift", c.pull_lift);
    c.j4_offset = declare_parameter("j4_offset", c.j4_offset);
    c.r_transit_z = declare_parameter("r_transit_z", c.r_transit_z);
    c.r_in = declare_parameter("r_in", c.r_in);
    c.left_socket_bottom = declare_parameter("left_socket_bottom", c.left_socket_bottom);
    c.deliver_speed = declare_parameter("deliver_speed", c.deliver_speed);
    const double gml = declare_parameter("g_min_l", -1.0);       // 음수 = 없음
    c.g_min_l = gml < -0.5 ? std::nullopt : std::optional<double>(gml);
    c.g_min_r = declare_parameter("g_min_r", 0.0);
    ins_above_ = declare_parameter("ins_above", 0.008);
    ins_extra_ = declare_parameter("ins_extra", 0.002);
    ins_speed_ = declare_parameter("ins_speed", 0.01);

    say("준비 자세 계산...");
    std::vector<std::string> plan_log;
    plan_ = std::make_unique<CellPlan>(make_plan(cfg_, &plan_log));
    for (const auto & s : plan_log) {
      say("  " + s);
    }
    skills_ = std::make_unique<CellSkills>(*plan_, [this](const std::string & s) {say(s);});

    ArmIOOptions lo, ro;
    lo.name = "왼팔"; lo.key = "left"; lo.domain = declare_parameter("dom_left", 96); lo.g_min = c.g_min_l;
    ro.name = "오른팔"; ro.key = "right"; ro.domain = declare_parameter("dom_right", 97); ro.g_min = c.g_min_r;
    const auto js = declare_parameter("js_topic", std::string("/joint_states"));
    const auto act = declare_parameter("action", std::string("/arm_controller/follow_joint_trajectory"));
    const auto cmd = declare_parameter("cmd_topic", std::string("/leader/joint_trajectory"));
    for (auto * o : {&lo, &ro}) {
      o->js_topic = js; o->action = act; o->cmd_topic = cmd; o->grip_fast = c.grip_fast;
    }
    auto lg = [this](const std::string & s) {say(s);};
    left_ = std::make_unique<ArmIO>(lo, lg);
    right_ = std::make_unique<ArmIO>(ro, lg);
    sag_l_ = std::make_unique<SagArm>(*left_, [](const Vec5 & q) {return fk(q).tip(2);}, cfg_, lg);
    sag_r_ = std::make_unique<SagArm>(*right_, [this](const Vec5 & q) {return fk(plan_->to_model(q)).tip(2);},
      cfg_, lg);

    log_pub_ = create_publisher<std_msgs::msg::String>("~/log", 50);
    // 그리퍼 명령 상태 (정책이 시작 값·하한으로 씀): [왼 명령, 왼 하한, 오른 명령, 오른 하한], 없으면 NaN
    grip_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("arm_grip_state", 10);
    grip_timer_ = create_wall_timer(100ms, [this] {
        const double nan = std::numeric_limits<double>::quiet_NaN();
        std_msgs::msg::Float64MultiArray m;
        m.data = {left_->grip_cmd().value_or(nan), left_->g_floor().value_or(nan),
          right_->grip_cmd().value_or(nan), right_->g_floor().value_or(nan)};
        grip_pub_->publish(m);
      });
    server_ = rclcpp_action::create_server<ArmMove>(this, "arm_move",
        [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const ArmMove::Goal> g) {
          return accept(*g) ? rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE : rclcpp_action::GoalResponse::REJECT;
        },
        [this](std::shared_ptr<GoalHandle>) {
          left_->cancel();
          right_->cancel();
          return rclcpp_action::CancelResponse::ACCEPT;
        },
        [this](std::shared_ptr<GoalHandle> gh) {std::thread([this, gh] {execute(gh);}).detach();});
    say("arm_node 준비 완료 (action /arm_move). 왼팔 도메인 " + std::to_string(lo.domain) +
      ", 오른팔 " + std::to_string(ro.domain));
  }

  ~ArmNode() override
  {
    if (left_job_.joinable()) {
      left_job_.join();
    }
  }

private:
  void vec5_param(const std::string & name, std::array<double, 5> & v)
  {
    const auto p = declare_parameter(name, std::vector<double>(v.begin(), v.end()));
    for (size_t i = 0; i < 5 && i < p.size(); ++i) {
      v[i] = p[i];
    }
  }

  void say(const std::string & s)
  {
    RCLCPP_INFO(get_logger(), "%s", s.c_str());
    if (log_pub_) {
      std_msgs::msg::String m;
      m.data = s;
      log_pub_->publish(m);
    }
  }

  // 팔마다 한 번에 하나만. 왼팔 미리 집기(백그라운드)도 왼팔을 차지함
  bool accept(const ArmMove::Goal & g)
  {
    std::lock_guard<std::mutex> lk(busy_m_);
    const bool l = g.arm == "left" || g.arm == "both";
    const bool r = g.arm == "right" || g.arm == "both";
    if (!l && !r) {
      return false;
    }
    if (g.pose == "join_left") {
      return true;                       // 기다리기만 함
    }
    // 오른팔 집기는 왼팔 미리 집기 중에도 됨 (왼팔 거리 검사는 ready_L 기준)
    if ((l && (busy_l_ || left_job_running_)) || (r && busy_r_)) {
      return false;
    }
    busy_l_ |= l;
    busy_r_ |= r;
    return true;
  }

  void release(const ArmMove::Goal & g)
  {
    std::lock_guard<std::mutex> lk(busy_m_);
    if (g.pose == "join_left") {
      return;
    }
    if (g.arm == "left" || g.arm == "both") {busy_l_ = false;}
    if (g.arm == "right" || g.arm == "both") {busy_r_ = false;}
  }

  static int idx(int slot)               // 1~5 → 0~4
  {
    if (slot < 1 || slot > 5) {
      throw std::runtime_error("칸 번호는 1~5 (받은 값 " + std::to_string(slot) + ")");
    }
    return slot - 1;
  }

  void execute(std::shared_ptr<GoalHandle> gh)
  {
    const auto g = gh->get_goal();
    auto res = std::make_shared<ArmMove::Result>();
    auto fb = std::make_shared<ArmMove::Feedback>();
    fb->state = g->arm + " " + g->pose;
    gh->publish_feedback(fb);
    try {
      run(*g, *res);
      res->ok = true;
      if (res->message.empty()) {
        res->message = "ok";
      }
    } catch (const GripMiss & e) {
      res->ok = false;
      res->message = std::string("grip_miss: ") + e.what();
    } catch (const std::exception & e) {
      res->ok = false;
      res->message = e.what();
    }
    if (!res->ok) {
      say("  !! " + g->arm + " " + g->pose + ": " + res->message);
    }
    release(*g);
    if (gh->is_canceling()) {
      gh->canceled(res);
    } else if (res->ok) {
      gh->succeed(res);
    } else {
      gh->abort(res);
    }
  }

  void run(const ArmMove::Goal & g, ArmMove::Result & res)
  {
    const CellConfig & c = cfg_;
    const bool L = g.arm == "left" || g.arm == "both";
    const bool R = g.arm == "right" || g.arm == "both";
    const double vel = 0.6 * c.ik_fast;
    if (g.pose == "sync") {
      if (L) {left_->sync();}
      if (R) {right_->sync();}
    } else if (g.pose == "home") {
      if (R) {right_->move(c.home_r, c.g_open_r, "홈", vel);}
      if (L) {left_->move(c.home_l, c.g_open_l, "홈", vel);}
    } else if (g.pose == "ready") {
      if (R) {skills_->right_to_ready(*right_);}
      if (L) {skills_->left_to_ready(*left_, R ? plan_->qR_raw : right_->cmd_or_js());}
    } else if (g.pose == "grip") {
      for (ArmIO * a : {R ? right_.get() : nullptr, L ? left_.get() : nullptr}) {
        if (!a) {
          continue;
        }
        const bool right = a == right_.get();
        if (g.gripper == "open") {
          a->grip(right ? c.g_open_r : c.g_open_l, "열기");
        } else if (g.gripper == "close") {
          res.grip_touch = a->grip_hold(right ? c.g_close_r : c.g_close_l, c.squeeze, "쥐기");
        } else {
          a->grip(g.grip_value, "그리퍼");
        }
      }
    } else if (g.pose == "pick") {
      if (L && R) {
        pick_both(idx(g.slot), idx(g.slot2));
      } else if (L) {
        sag_l_->begin();
        skills_->left_pick(idx(g.slot), *sag_l_, right_->cmd_or_js());
      } else {
        sag_r_->begin();
        // 왼팔이 미리 집기 중이면 왼팔은 ready_L 로 온다고 보고 검사
        const Vec5 other = left_job_running_ ? plan_->qL : left_->cmd_or_js();
        skills_->right_pick(idx(g.slot), *sag_r_, other);
      }
    } else if (g.pose == "place_near") {
      if (!R) {
        throw std::runtime_error("place_near 는 오른팔");
      }
      place_near(idx(g.slot) + 1, g.filled, g.slot2 >= 1 ? std::optional<int>(idx(g.slot2)) : std::nullopt);
    } else if (g.pose == "place_back") {      // 쥔 플러그를 그 칸에 도로 내려놓기
      if (!R || L) {
        throw std::runtime_error("place_back 은 오른팔");
      }
      sag_r_->begin();
      skills_->right_place_back(idx(g.slot), *sag_r_, left_->cmd_or_js());
    } else if (g.pose == "deliver_pick" || g.pose == "deliver_drop") {
      if (!R || L) {
        throw std::runtime_error(g.pose + " 는 오른팔");
      }
      std::array<bool, 5> filled{{true, true, true, true, true}};
      for (size_t i = 0; i < 5 && i < g.filled.size(); ++i) {
        filled[i] = g.filled[i];
      }
      sag_r_->begin();
      if (g.pose == "deliver_pick") {
        filled[idx(g.slot)] = true;               // 꺼낼 칸은 차 있음
        skills_->deliver_pick(idx(g.slot), *sag_r_, filled, left_->cmd_or_js());
      } else {
        if (g.slot >= 1) {
          filled[idx(g.slot)] = false;            // 방금 꺼낸 칸
        }
        skills_->deliver_drop(*sag_r_, filled, g.slot2 >= 1 ? idx(g.slot2) : -1, left_->cmd_or_js());
      }
    } else if (g.pose == "join_left") {
      res.held_slot = join_left();
    } else if (g.pose == "left_prepick") {   // 왼팔만 다음 소켓 미리 집기 시작 (백그라운드). 결과는 join_left
      if (!L || R) {
        throw std::runtime_error("left_prepick 은 왼팔만");
      }
      start_left_prepick(idx(g.slot));
    } else if (g.pose == "insert_ik") {
      if (g.values.size() != 3) {
        throw std::runtime_error("insert_ik: values 에 E 3개 (m)");
      }
      const Vec5 q = insert_ik(Vec3(g.values[0], g.values[1], g.values[2]));
      res.q.assign(q.data(), q.data() + 5);
    } else {
      throw std::runtime_error("모르는 기술: " + g.pose);
    }
  }

  // 결합 마지막을 IK 로 (cell_infer.insert_takeover): 목표 = 왼팔 손끝(지금) + E. 꽂을 자리 바로 위 → 수직으로 꽂기
  Vec5 insert_ik(const Vec3 & E)
  {
    const Vec5 qL = left_->wait_js(), qR = right_->wait_js();
    const Vec3 pL = fk(qL).tip;
    const Vec3 tgt = pL + E - kTRight;
    const Vec5 qm = plan_->to_model(qR);
    const Fk f0 = fk(qm);
    const Vec3 above = tgt + Vec3(0, 0, ins_above_), dn = tgt - Vec3(0, 0, ins_extra_);
    char b[160];
    std::snprintf(b, sizeof(b), "  ⇢ 결합 IK 로 넘겨받음: 결합 위치까지 수평 %.1f mm, 높이 %+.1f mm",
      (tgt - f0.tip).head<2>().norm() * 1000, (f0.tip(2) - tgt(2)) * 1000);
    say(b);
    right_->set_arm_cmd(qR);
    const Vec3 start(tgt(0), tgt(1), std::min(f0.tip(2), above(2)));
    auto raw = [this](const Traj & t) {
        Traj o;
        for (const auto & x : t) {o.push_back({plan_->to_raw(x.q), x.dt});}
        return o;
      };
    right_->send_points(raw(line_points(qm, f0.tip, start, f0.x / f0.x.norm(), qm(4), plan_->ra.slow_speed, down())),
      "꽂을 자리 바로 위로");
    const Vec5 q1 = plan_->to_model(*right_->arm_cmd());
    right_->send_points(raw(line_points(q1, start, dn, down(), q1(4), ins_speed_, down())), "수직으로 꽂기");
    std::this_thread::sleep_for(200ms);
    return *right_->arm_cmd();
  }

  // 두 팔 집기: 미리 계산한 두 경로가 min_dist 이상 떨어지면 동시에, 아니면 차례로
  void pick_both(int si, int pi)
  {
    const double dmin = skills_->dry_pick_distance(si, pi, left_->cmd_or_js(), right_->cmd_or_js());
    sag_l_->begin();
    sag_r_->begin();
    char b[120];
    if (cfg_.pick_sequential || dmin < cfg_.min_dist) {
      std::snprintf(b, sizeof(b), "  집기: 차례로 (두 경로 최소 거리 %.0f mm)", dmin * 1000);
      say(b);
      skills_->left_pick(si, *sag_l_, plan_->qR_raw);
      skills_->right_pick(pi, *sag_r_, *sag_l_->arm_cmd());
      return;
    }
    std::snprintf(b, sizeof(b), "  집기: 두 팔 동시에 (두 경로 최소 거리 %.0f mm)", dmin * 1000);
    say(b);
    std::string el, er;
    std::thread tl([&] {
        try {skills_->left_pick(si, *sag_l_);} catch (const std::exception & e) {el = e.what();}
      });
    std::thread tr([&] {
        try {skills_->right_pick(pi, *sag_r_);} catch (const std::exception & e) {er = e.what();}
      });
    tl.join();
    tr.join();
    if (!el.empty() || !er.empty()) {
      throw std::runtime_error((el.empty() ? "" : "왼팔: " + el + " ") + (er.empty() ? "" : "오른팔: " + er));
    }
    say("  두 팔 준비 자세 도착 → 결합");
  }

  // 완성품 든 오른팔을 목표 칸 위로 + 왼팔(다음 소켓 미리 집기 또는 ready_L) 을 백그라운드로 (cell_infer.place_go_near)
  void place_near(int target, const std::vector<bool> & filled_in, std::optional<int> next_si)
  {
    std::array<bool, 5> filled{{true, true, true, true, true}};
    for (size_t i = 0; i < 5 && i < filled_in.size(); ++i) {
      filled[i] = filled_in[i];
    }
    filled[target - 1] = false;
    const PlaceNearPlan pn = skills_->plan_place_near(target, filled, right_->wait_js());
    char lab[160];
    std::snprintf(lab, sizeof(lab), "IK 로 칸 %d 위로 (완성품 바닥 +%.0f mm%s)", target, pn.dz_extra * 1000,
      pn.lowered ? ", 먼저 내림" : "");
    if (left_job_.joinable()) {
      left_job_.join();
    }
    {
      std::lock_guard<std::mutex> lk(job_m_);
      job_si_ = next_si;
      job_err_.clear();
      right_done_ = false;
      left_job_running_ = true;
    }
    left_job_ = std::thread([this, pn] {left_job(pn);});
    try {
      right_->send_points(pn.pts, lab);
    } catch (...) {
      set_right_done();
      right_->sync();
      throw;
    }
    set_right_done();
    right_->sync();                      // 다음은 정책이 이어받음
  }

  // 결합 뒤 다음 소켓이 없어서 ready_L 로 갔다가, 나중에 소켓이 생기면 왼팔만 먼저 출발 (오른팔 일과 상관없이)
  void start_left_prepick(int si)
  {
    if (left_job_.joinable()) {
      left_job_.join();
    }
    {
      std::lock_guard<std::mutex> lk(job_m_);
      job_si_ = si;
      job_err_.clear();
      right_done_ = true;
      left_job_running_ = true;
    }
    const Vec5 other = right_->cmd_or_js();
    left_job_ = std::thread([this, si, other] {
        try {
          say("  (왼팔: 소켓 slot" + std::to_string(si + 1) + " 생겨서 먼저 집기 시작)");
          sag_l_->begin();
          skills_->left_pick(si, *sag_l_, other);
          std::lock_guard<std::mutex> lk(job_m_);
          job_si_ = si;
        } catch (const std::exception & e) {
          std::lock_guard<std::mutex> lk(job_m_);
          job_err_ = e.what();
          job_si_.reset();
        }
        std::lock_guard<std::mutex> lk(job_m_);
        left_job_running_ = false;
        job_cv_.notify_all();
      });
  }

  void set_right_done()
  {
    std::lock_guard<std::mutex> lk(job_m_);
    right_done_ = true;
    job_cv_.notify_all();
  }

  void left_job(const PlaceNearPlan & pn)
  {
    const CellConfig & c = cfg_;
    try {
      if (c.bi_cut_release) {            // 오른팔이 소켓을 뽑아 올린 뒤 왼팔이 1축으로 옆(ready_L)으로 비킴
        if (pn.t_clear > 0) {
          std::this_thread::sleep_for(std::chrono::duration<double>(pn.t_clear));
        }
        left_->move(plan_->qL, std::nullopt, "ready_L 로 옆으로 비키기 (오른팔이 들어 올린 뒤)", 0.6 * c.ik_fast);
      }
      const auto t_start = std::chrono::steady_clock::now();
      std::optional<int> si;
      {
        std::lock_guard<std::mutex> lk(job_m_);
        si = job_si_;
      }
      const Vec5 cur_l = left_->wait_js();
      std::optional<std::vector<Vec5>> Lp;
      if (si) {
        DryArm dl(cur_l);
        try {
          skills_->left_pick(*si, dl);
          std::vector<Vec5> v;
          for (size_t k = 0; k < dl.pts.size(); k += 2) {
            v.push_back(dl.pts[k]);
          }
          v.push_back(dl.pts.back());
          Lp = v;
        } catch (const std::exception & e) {
          say(std::string("  (왼팔 다음 소켓 미리 집기 안 함: ") + e.what() + ")");
          si.reset();
        }
      }
      if (!si && !c.left_via_home && plan_->stand.joint_path_ok(cur_l, plan_->qL, false)) {
        std::vector<Vec5> v;
        for (int k = 0; k <= 10; ++k) {
          v.push_back(cur_l + (plan_->qL - cur_l) * (k == 10 ? 1.0 : k * 0.1));
        }
        Lp = v;
      }
      bool par = false;
      if (c.place_parallel && Lp) {
        const double dmin = skills_->min_distance(*Lp, pn.check);
        par = dmin >= c.min_dist + c.carry_margin;
        if (!par) {
          char b[160];
          std::snprintf(b, sizeof(b), "  (왼팔 동시 이동 안 함: 최소 거리 %.0f mm → 오른팔 도착 뒤)", dmin * 1000);
          say(b);
        }
      }
      if (par) {
        const double waited = std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();
        std::this_thread::sleep_for(std::chrono::duration<double>(std::max(0.0, pn.t_down - waited)));
      } else {
        std::unique_lock<std::mutex> lk(job_m_);
        job_cv_.wait(lk, [this] {return right_done_;});
      }
      say(si ? "  (왼팔: 다음 소켓 slot" + std::to_string(*si + 1) + " 미리 집기 시작)" :
        std::string("  (왼팔: ready_L 로 시작)"));
      if (si) {
        sag_l_->begin();
        skills_->left_pick(*si, *sag_l_);
      } else {
        skills_->left_to_ready(*left_, pn.q_near);
      }
      std::lock_guard<std::mutex> lk(job_m_);
      job_si_ = si;
    } catch (const std::exception & e) {
      std::lock_guard<std::mutex> lk(job_m_);
      job_err_ = e.what();
      job_si_.reset();
    }
    std::lock_guard<std::mutex> lk(job_m_);
    left_job_running_ = false;
    job_cv_.notify_all();
  }

  int join_left()
  {
    if (left_job_.joinable()) {
      left_job_.join();
    }
    std::lock_guard<std::mutex> lk(job_m_);
    if (!job_err_.empty()) {
      const std::string e = job_err_;
      job_err_.clear();
      job_si_.reset();
      throw std::runtime_error("왼팔 미리 집기: " + e);
    }
    const int out = job_si_ ? *job_si_ + 1 : -1;
    job_si_.reset();
    return out;
  }

  CellConfig cfg_;
  std::unique_ptr<CellPlan> plan_;
  std::unique_ptr<CellSkills> skills_;
  std::unique_ptr<ArmIO> left_, right_;
  std::unique_ptr<SagArm> sag_l_, sag_r_;
  rclcpp_action::Server<ArmMove>::SharedPtr server_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr log_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr grip_pub_;
  rclcpp::TimerBase::SharedPtr grip_timer_;
  double ins_above_ = 0.008, ins_extra_ = 0.002, ins_speed_ = 0.01;

  std::mutex busy_m_;
  bool busy_l_ = false, busy_r_ = false;

  std::thread left_job_;
  std::mutex job_m_;
  std::condition_variable job_cv_;
  std::atomic<bool> left_job_running_{false};
  bool right_done_ = false;
  std::optional<int> job_si_;
  std::string job_err_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ArmNode>();
  rclcpp::executors::MultiThreadedExecutor ex;
  ex.add_node(node);
  ex.spin();
  rclcpp::shutdown();
  return 0;
}
