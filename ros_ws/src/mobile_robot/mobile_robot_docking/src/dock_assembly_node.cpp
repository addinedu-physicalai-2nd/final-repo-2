// 조립대 도킹 (C++, 12-15 D107) — 판단은 DockMachine (ROS 없음), 여기선 받기·보내기·도킹 서버(천장 정렬)·결과 파일만.
//   ros2 run mobile_robot_docking dock_assembly                                  # 시작점 근처(천장 마커가 보이는 곳)에서
//   ros2 run mobile_robot_docking dock_assembly --ros-args -p repeat:=10         # 10번 반복 측정
//   속도 (D111·D112): speed_far 0.12 (시작점↔중간점·빠지기) / speed_enter 0.075 (들어가는 줄) / speed 0.03 (마무리),
//   accel 0.15 m/s², turn_max 0.45 rad/s. 카메라가 cam_min_hz(5)장/초보다 느려지면 멈춤
//   ros2 run mobile_robot_docking dock_assembly --ros-args -p need_arm:=false    # 팔 없이 (docking.launch mux:=true)
//   ros2 run mobile_robot_docking dock_assembly --ros-args -p calib_turn_deg:=10.0  # 회전 보정 재기 (D113) → ~/dock_snaps/odom_calib.json
// 되돌리기 (예전 파이썬): ros2 run mobile_robot_docking dock_assembly_py
// 결과: 판마다 ~/dock_logs/dock_assembly.jsonl 한 줄 (파이썬과 같은 모양)
#include <filesystem>
#include <memory>
#include <string>

#include <yaml-cpp/yaml.h>

#include "dock_node_common.hpp"
#include "nav2_msgs/action/dock_robot.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

namespace mobile_robot_docking
{

using DockRobot = nav2_msgs::action::DockRobot;
using DockGH = rclcpp_action::ClientGoalHandle<DockRobot>;

class DockAssemblyNode : public DockNodeBase
{
public:
  DockAssemblyNode()
  : DockNodeBase("dock_assembly")
  {
    DockParams p;
    p.tol_xy = declare_parameter<double>("tol_xy", p.tol_xy);     // 옆 (D121 사용자: ±3 cm 이상 괜찮음)
    p.tol_yaw_deg = declare_parameter<double>("tol_yaw_deg", 1.0);
    p.mid_tol_lat = declare_parameter<double>("mid_tol_lat", 0.005);
    p.side_back = declare_parameter<double>("side_back", 0.20);
    p.entry_steer = declare_parameter<double>("entry_steer_deg", 3.0);
    p.skip_align = declare_parameter<bool>("skip_align", false);
    p.use_dock_server = declare_parameter<bool>("use_dock_server", false);    // D109: 기본은 우리 천장 정렬
    p.align_tol_xy = declare_parameter<double>("align_tol_xy", 0.05);
    p.align_tol_yaw_deg = declare_parameter<double>("align_tol_yaw_deg", 3.0);
    p.repeat = static_cast<int>(declare_parameter<int64_t>("repeat", 1));
    p.keep_going = declare_parameter<bool>("keep_going", true);    // D111: 반복 중 '목표 밖'은 기록하고 다음 판
    p.calib_turn_deg = declare_parameter<double>("calib_turn_deg", 0.0);   // D113: 10 = 첫 중간점에서 회전 보정 재기
    // D117: 옆 고치기 = 이어진 곡선 (뒤로 틀며 빠졌다 줄 따라), 측정 배율 보정, 재기 장수
    p.side_gain = declare_parameter<double>("side_gain", p.side_gain);
    p.side_steer = declare_parameter<double>("side_steer_deg", p.side_steer);
    p.side_k_lat = declare_parameter<double>("side_k_lat", p.side_k_lat);
    p.side_pivot_lat = declare_parameter<double>("side_pivot_lat", p.side_pivot_lat);
    p.table_frames = static_cast<int>(declare_parameter<int64_t>("table_frames", p.table_frames));
    p.heading_hold = declare_parameter<bool>("heading_hold", p.heading_hold);
    p.fin_turn_max_deg = declare_parameter<double>("fin_turn_max_deg", p.fin_turn_max_deg);   // D118
    p.tol_along = declare_parameter<double>("tol_along", p.tol_along);              // D119: 앞뒤는 넉넉히 (2 cm)
    p.mid_tol_along = declare_parameter<double>("mid_tol_along", p.mid_tol_along);
    // D120: 보이면 그대로 들어가기 + 시작점 줄 치우침 학습 (~/dock_snaps/dock_bias_<자리>.json)
    p.live_approach = declare_parameter<bool>("live_approach", p.live_approach);
    p.smooth_approach = declare_parameter<bool>("smooth_approach", p.smooth_approach);   // D121 한 번에 들어가기 (false = D120)
    p.live_max_lat = declare_parameter<double>("live_max_lat", p.live_max_lat);
    // D127 먼저 시작점으로: Nav2 도착 자리가 시작점에서 앞 5 cm·뒤 30 cm·옆 10 cm 넘게 벗어나면 먼저 시작점으로 (1.5 m 넘으면 실패)
    p.stage_ahead = declare_parameter<double>("stage_ahead", p.stage_ahead);
    p.stage_behind = declare_parameter<double>("stage_behind", p.stage_behind);
    p.stage_lat = declare_parameter<double>("stage_lat", p.stage_lat);
    p.stage_back = declare_parameter<double>("stage_back", p.stage_back);
    p.stage_max = declare_parameter<double>("stage_max", p.stage_max);
    p.stage_tries = static_cast<int>(declare_parameter<int64_t>("stage_tries", p.stage_tries));
    p.stop_at_start = declare_parameter<bool>("stop_at_start", p.stop_at_start);   // 시작점까지만 가서 섬 (save_area 용)
    bias_path_ = home_dir("dock_snaps") + "/dock_bias_" + station_ + ".json";
    try {
      if (std::filesystem::exists(bias_path_)) {
        p.approach_bias = YAML::LoadFile(bias_path_)["lat"].as<double>();
        print_line("📐", "시작점 줄 치우침 " + fmt1(p.approach_bias * 1000) + " mm (" + bias_path_ + ")");
      }
    } catch (const std::exception &) {
      p.approach_bias = 0.0;
    }
    if (declare_parameter<bool>("reset_bias", false)) {p.approach_bias = 0.0;}
    p.bias_gain = declare_parameter<double>("bias_gain", p.bias_gain);   // D123 줄 치우침 학습 반영 비율
    std::string log_file = declare_parameter<std::string>("log_file", "~/dock_logs/dock_assembly.jsonl");
    if (log_file.rfind("~/", 0) == 0) {log_file = home_dir("") + log_file.substr(2);}
    log_file_ = log_file;
    const std::string given = declare_parameter<std::string>("teach_file", "");

    const auto path = find_teach(given, station_, share_.empty() ? "" : share_ + "/data");
    if (!path) {
      print_line("⛔", "가르치기 기록 없음 → 먼저 ros2 run mobile_robot_docking dock_teach");
      failed_ = true;
      return;
    }
    try {
      teach_ = read_teach(*path);
    } catch (const std::exception & e) {
      print_line("⛔", e.what());
      failed_ = true;
      return;
    }
    if (teach_.cam) {                        // 가르칠 때와 같은 카메라 값으로 비교 (dock_make_config 가 기울기를 다시 계산해도)
      common_.cam = {teach_.cam->x, 0.0, teach_.cam->z};
      common_.cam_pitch = teach_.cam->pitch_deg;
    }
    p.final_rec = teach_.final_rec;
    p.mid_rec = teach_.mid;
    p.s_mid = teach_.s_mid;
    p.s_start = teach_.s_start;
    if (teach_.start_ceiling) {
      p.start_ceiling = *teach_.start_ceiling;
      p.has_start_ceiling = true;
    }
    p.lidar_ref = teach_.lidar_final;
    p.scan = scan_;
    if (p.lidar_ref.empty()) {print_line("🛰️", "가르치기 기록에 라이다 정답이 없음 → 라이다 비교 없이 (dock_teach 를 다시 하면 생김)");}
    print_line("📂", "가르치기 " + teach_.t + " (" + teach_.path + "): 중간점 " + fmt1(p.s_mid * 100) + " cm·시작점 " +
      fmt1(p.s_start * 100) + " cm");
    m_ = std::make_unique<DockMachine>(common_, p, print_line);
    ac_ = rclcpp_action::create_client<DockRobot>(this, "/dock_robot");
    timer_ = create_wall_timer(std::chrono::milliseconds(20), [this]() {tick();});
  }

  MachineBase * machine() override {return m_.get();}
  bool finished() override {return failed_ || DockNodeBase::finished();}

  void stop_now() override
  {
    cancel_align();
    DockNodeBase::stop_now();
  }

protected:
  void after_step() override
  {
    if (!m_) {return;}
    for (const auto & r : m_->take_results()) {
      try {
        append_line(log_file_, run_json(r, now_text(), station_, teach_.t));
      } catch (const std::exception & e) {
        print_line("⚠️", e.what());
      }
      wrote_ = true;
    }
    if (m_->bias_result() && *m_->bias_result() != bias_saved_) {     // 줄 치우침을 배웠으면 판마다 저장 (D120)
      bias_saved_ = *m_->bias_result();
      try {
        char b[200];
        std::snprintf(b, sizeof(b), "{\"t\": \"%s\", \"lat\": %.6f, \"note\": \"start-line lateral bias (D120)\"}\n",
          now_text().c_str(), bias_saved_);
        save_text(bias_path_, b);
      } catch (const std::exception & e) {
        print_line("⚠️", e.what());
      }
    }
    if (!calib_saved_ && m_->calib_result()) {       // 회전 보정을 쟀으면 바로 파일로 (다음부터 자동으로 씀)
      calib_saved_ = true;
      try {
        save_text(calib_path_, yaw_calib_json(now_text(), *m_->calib_result(), m_->calib_samples()));
        print_line("💾", "회전 보정 저장 " + calib_path_ + " (다음 실행부터 자동으로 씀)");
      } catch (const std::exception & e) {
        print_line("⚠️", e.what());
      }
    }
    if (m_->finished() && wrote_ && !told_) {
      told_ = true;
      print_line("📝", "결과 " + log_file_);
    }
  }

private:
  static std::string fmt1(double v)
  {
    char b[32];
    std::snprintf(b, sizeof(b), "%.1f", v);
    return b;
  }

  void tick()
  {
    if (rejected_) {
      rejected_ = false;
      print_line("⛔", "천장 정렬 요청이 거절됨 (도킹 서버)");
      m_->abort("천장 정렬 요청 거절");
    }
    const Output o = step_machine();
    if (!o.align_request.empty()) {send_align(o.align_request);}
    if (o.cancel_align) {cancel_align();}
    after_step();
  }

  void send_align(const std::string & dock_id)
  {
    if (!ac_->wait_for_action_server(std::chrono::seconds(5))) {
      print_line("⛔", "도킹 서버(/dock_robot)가 없음: docking.launch 를 켰는지");
      m_->abort("도킹 서버 없음");
      return;
    }
    DockRobot::Goal g;
    g.use_dock_id = true;
    g.dock_id = dock_id;
    g.navigate_to_staging_pose = false;
    rclcpp_action::Client<DockRobot>::SendGoalOptions opt;
    opt.goal_response_callback = [this](DockGH::SharedPtr gh) {
        if (!gh) {rejected_ = true;} else {gh_ = gh;}
      };
    opt.result_callback = [this](const DockGH::WrappedResult & r) {
        const bool ok = r.code == rclcpp_action::ResultCode::SUCCEEDED && r.result && r.result->success;
        const int code = r.result ? static_cast<int>(r.result->error_code) : -1;
        in_.align_result = std::make_pair(ok, code);
        gh_.reset();
      };
    ac_->async_send_goal(g, opt);
  }

  void cancel_align()
  {
    if (gh_) {
      ac_->async_cancel_goal(gh_);
      gh_.reset();
    }
  }

  std::unique_ptr<DockMachine> m_;
  TeachFile teach_;
  std::string log_file_;
  rclcpp_action::Client<DockRobot>::SharedPtr ac_;
  DockGH::SharedPtr gh_;
  bool failed_{false}, rejected_{false}, wrote_{false}, told_{false}, calib_saved_{false};
  std::string bias_path_;
  double bias_saved_{1e9};
};

}  // namespace mobile_robot_docking

int main(int argc, char ** argv)
{
  return mobile_robot_docking::run_dock_node<mobile_robot_docking::DockAssemblyNode>(argc, argv);
}
