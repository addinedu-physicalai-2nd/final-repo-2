// 조립대 도킹 가르치기 (C++, 12-15 D107) — 판단은 TeachMachine (ROS 없음), 여기선 받기·보내기·파일만.
//   ros2 run mobile_robot_docking dock_teach                          # 최종 자리에 손으로 반듯하게 두고 (뒤쪽 1.5 m 비우기)
//   ros2 run mobile_robot_docking dock_teach --ros-args -p need_arm:=false     # 팔 없이 (docking.launch mux:=true)
// (예전 파이썬 되돌리기 dock_teach_py 는 12-17 지움)
// 저장 (~/dock_snaps): dock_teach_<station>.json, dock_pose_<station>_start·final.json (dock_make_config 용), _path.json (후진 기록, 실패해도)
#include <memory>
#include <string>

#include "dock_node_common.hpp"

namespace mobile_robot_docking
{

class DockTeachNode : public DockNodeBase
{
public:
  DockTeachNode()
  : DockNodeBase("dock_teach")
  {
    TeachParams p;
    p.max_back = declare_parameter<double>("max_back", 1.2);
    p.mid_margin = declare_parameter<double>("mid_margin", 0.10);
    p.start_extra = declare_parameter<double>("start_extra", 0.20);
    p.min_mid = declare_parameter<double>("min_mid", 0.10);
    p.scan = scan_;
    m_ = std::make_unique<TeachMachine>(common_, p, print_line);
    timer_ = create_wall_timer(std::chrono::milliseconds(20), [this]() {
          step_machine();
          after_step();
        });
  }

  MachineBase * machine() override {return m_.get();}

protected:
  void after_step() override
  {
    const std::string d = home_dir("dock_snaps");
    if (m_->path_ready() && !path_written_) {           // 후진 기록은 성공·실패와 상관없이 남김
      path_written_ = true;
      const std::string f = d + "/dock_teach_" + station_ + "_path.json";
      try {
        save_text(f, path_json(now_text(), m_->path_result(), m_->gate_last_s(), m_->gate_n(), m_->odom_gap(),
          m_->odom_n(), m_->result().final_rec, m_->path()));
        print_line("🗂️", "후진 기록 " + f);
      } catch (const std::exception & e) {
        print_line("⚠️", e.what());
      }
    }
    if (m_->finished() && m_->ok() && !saved_) {
      saved_ = true;
      const std::string t = now_text();
      const auto & r = m_->result();
      try {
        save_text(d + "/dock_teach_" + station_ + ".json",
          teach_json(t, station_, {common_.cam[0], common_.cam[2], common_.cam_pitch}, common_.speed, r, m_->path()));
        save_text(d + "/dock_pose_" + station_ + "_start.json", pose_json(r.start_ceiling, t, "/dock/marker/ceiling"));
        save_text(d + "/dock_pose_" + station_ + "_final.json", pose_json(r.final_rec, t, "/dock/marker/table"));
        print_line("💾", d + "/dock_teach_" + station_ + ".json + dock_pose_" + station_ + "_start·final.json");
        print_line("👉", "다음: dock_make_config 로 설정을 다시 만든 뒤 docking.launch 를 다시 켜고 dock_assembly (로봇은 지금 시작점)");
      } catch (const std::exception & e) {
        print_line("⛔", std::string("저장 실패: ") + e.what());
      }
    }
  }

private:
  std::unique_ptr<TeachMachine> m_;
  bool path_written_{false}, saved_{false};
};

}  // namespace mobile_robot_docking

int main(int argc, char ** argv)
{
  return mobile_robot_docking::run_dock_node<mobile_robot_docking::DockTeachNode>(argc, argv);
}
