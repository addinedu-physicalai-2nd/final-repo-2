// mobile_robot_link (12-14): 팀 서버(main_service) ↔ 모바일 안쪽 통역 노드. 판단은 link_core (ROS 없음, gtest).
// 토픽 이름은 module_id 파라미터로 (/mobile/…) — 노드 코드에 서버 쪽 절대 이름을 박지 않음 (factory_interfaces README).
//   받기  /<module>/task/command (TaskCommand, reliable depth 20)
//   보냄  /<module>/task/event (TaskEvent, reliable depth 50), /<module>/state (ModuleState, transient_local, 1초 + 바뀔 때)
//   안쪽  /mission/request·/mission/event·/mission/state, /arm/state + /arm/support·done·stop, /person/select,
//         /follow/enable·/follow/state, /robot/stop_lock, /robot/event (화면 한 줄)
//   go_area (12-16): mobile_robot_navigation 의 go_area 프로그램을 자식 프로세스로 돌림 (도착 → 도킹 → 종료 코드 0 = SUCCEEDED).
//         출력 줄로 단계(경로·이동·도착·도킹), 취소 = 자식에 Ctrl+C (Nav2 목표 취소·도킹 노드 정지, 바퀴 잠금은 core 가 먼저).
//         되는 자리는 파라미터 go_areas (기본 assembly·workspace, workspace 는 도킹 없이 Nav2 도착). go_area 를 쓰려면 navigation.launch(cmd_vel_out:=/cmd_vel_nav) ·
//         docking.launch(mux:=true) 가 켜져 있어야 함.
#include <fcntl.h>
#include <signal.h>
#include <sys/wait.h>
#include <unistd.h>

#include <chrono>
#include <deque>
#include <mutex>
#include <thread>
#include <vector>
#include <map>
#include <memory>
#include <string>

#include "ament_index_cpp/get_package_prefix.hpp"
#include "factory_interfaces/msg/module_state.hpp"
#include "factory_interfaces/msg/task_command.hpp"
#include "factory_interfaces/msg/task_event.hpp"
#include "mobile_robot_link/link_core.hpp"
#include "mobile_robot_mission/json.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace lk = mobile_robot_link;
using TaskCommand = factory_interfaces::msg::TaskCommand;
using TaskEvent = factory_interfaces::msg::TaskEvent;
using ModuleState = factory_interfaces::msg::ModuleState;
using String = std_msgs::msg::String;
using Trigger = std_srvs::srv::Trigger;
using SetBool = std_srvs::srv::SetBool;

class LinkNode : public rclcpp::Node
{
public:
  LinkNode()
  : Node("mobile_robot_link"),
    core_(declare_parameter<std::string>("module_id", "mobile"))
  {
    station_id_ = declare_parameter<std::string>("station_id", "");
    {
      const auto areas = declare_parameter<std::vector<std::string>>("go_areas", {"assembly", "workspace"});
      core_.set_go_areas(std::set<std::string>(areas.begin(), areas.end()));
      go_exe_ = declare_parameter<std::string>("go_area_exe", "");
      go_args_ = declare_parameter<std::string>("go_area_args", "");   // 예 "-p dock_args:=need_arm:=false"
    }
    const std::string ns = "/" + core_.module_id();
    const auto latched = rclcpp::QoS(1).reliable().transient_local();
    pub_ev_ = create_publisher<TaskEvent>(ns + "/task/event", rclcpp::QoS(50).reliable());
    pub_st_ = create_publisher<ModuleState>(ns + "/state", latched);
    pub_req_ = create_publisher<String>("/mission/request", 10);
    pub_lock_ = create_publisher<std_msgs::msg::Bool>("/robot/stop_lock", latched);
    pub_event_ = create_publisher<String>("/robot/event", 10);
    pub_say_ = create_publisher<String>("/robot/say", 10);
    sub_cmd_ = create_subscription<TaskCommand>(ns + "/task/command", rclcpp::QoS(20).reliable(),
        [this](const TaskCommand & c) {
          lk::Command x;
          x.task_id = c.task_id;
          x.module_id = c.module_id;
          x.type = c.type;
          x.tool = c.tool;
          x.area = c.area;
          x.target_task_id = c.target_task_id;
          x.slot = c.slot;
          apply(core_.on_command(x));
        });
    sub_ms_ = create_subscription<String>("/mission/state", rclcpp::QoS(1).transient_local(),
        [this](const String & m) {apply(core_.on_mission_state(m.data));});
    sub_me_ = create_subscription<String>("/mission/event", rclcpp::QoS(50).reliable(),
        [this](const String & m) {apply(core_.on_mission_event(m.data));});
    sub_arm_ = create_subscription<String>("/arm/state", 10, [this](const String & m) {apply(core_.on_arm_state(m.data));});
    sub_fol_ = create_subscription<String>("/follow/state", 10,
        [this](const String & m) {apply(core_.on_follow_state(m.data));});
    cli_["support"] = create_client<Trigger>("/arm/support");
    cli_["done"] = create_client<Trigger>("/arm/done");
    cli_["stop"] = create_client<Trigger>("/arm/stop");
    cli_["select"] = create_client<Trigger>("/person/select");
    cli_follow_ = create_client<SetBool>("/follow/enable");
    timer_ = create_wall_timer(std::chrono::seconds(1), [this]() {publish_state(true);});
    go_timer_ = create_wall_timer(std::chrono::milliseconds(100), [this]() {poll_go_area();});
    RCLCPP_INFO(get_logger(), "서버 연결: %s/{task/command → task/event, state}", ns.c_str());
  }

  ~LinkNode() override
  {
    if (go_pid_ > 0) {
      kill(go_pid_, SIGINT);
      for (int i = 0; i < 50 && waitpid(go_pid_, nullptr, WNOHANG) == 0; ++i) {usleep(100000);}
    }
    if (go_reader_.joinable()) {go_reader_.join();}
  }

private:
  // ---------- go_area 자식 프로세스 ----------
  void start_go_area(const std::string & area)
  {
    if (go_pid_ > 0) {
      apply(core_.on_go_area_exit(1, "go_area 가 이미 돌고 있음"));
      return;
    }
    std::string exe = go_exe_;
    if (exe.empty()) {
      try {
        exe = ament_index_cpp::get_package_prefix("mobile_robot_navigation") + "/lib/mobile_robot_navigation/go_area";
      } catch (const std::exception & e) {
        apply(core_.on_go_area_exit(1, std::string("mobile_robot_navigation 을 못 찾음: ") + e.what()));
        return;
      }
    }
    std::vector<std::string> args = {exe, "--ros-args", "-p", "area:=" + area};
    {
      std::string w;
      for (char ch : go_args_ + " ") {
        if (ch == ' ') {
          if (!w.empty()) {args.push_back(w);}
          w.clear();
        } else {w += ch;}
      }
    }
    int fd[2];
    if (pipe(fd) != 0) {
      apply(core_.on_go_area_exit(1, "pipe 실패"));
      return;
    }
    const pid_t pid = fork();
    if (pid < 0) {
      close(fd[0]);
      close(fd[1]);
      apply(core_.on_go_area_exit(1, "fork 실패"));
      return;
    }
    if (pid == 0) {                                  // 자식: 출력을 파이프로, go_area 실행
      dup2(fd[1], STDOUT_FILENO);
      dup2(fd[1], STDERR_FILENO);
      close(fd[0]);
      close(fd[1]);
      setenv("PYTHONUNBUFFERED", "1", 1);
      std::vector<char *> av;
      for (auto & a : args) {av.push_back(const_cast<char *>(a.c_str()));}
      av.push_back(nullptr);
      execv(exe.c_str(), av.data());
      _exit(127);
    }
    close(fd[1]);
    go_pid_ = pid;
    go_cancel_t_ = 0.0;
    go_last_err_.clear();
    RCLCPP_INFO(get_logger(), "go_area 시작 (pid %d): %s area:=%s", pid, exe.c_str(), area.c_str());
    if (go_reader_.joinable()) {go_reader_.join();}
    go_reader_ = std::thread([this, rfd = fd[0]]() {
        std::string buf;
        char c[512];
        ssize_t n;
        while ((n = read(rfd, c, sizeof(c))) > 0) {
          buf.append(c, static_cast<size_t>(n));
          size_t k;
          while ((k = buf.find('\n')) != std::string::npos) {
            std::lock_guard<std::mutex> g(go_mu_);
            go_lines_.push_back(buf.substr(0, k));
            buf.erase(0, k + 1);
          }
        }
        close(rfd);
      });
  }

  void cancel_go_area()
  {
    if (go_pid_ <= 0) {return;}
    kill(go_pid_, SIGINT);                          // go_area: Nav2 목표 취소 / 도킹 노드에 Ctrl+C (바퀴 0)
    go_cancel_t_ = now().seconds();
    RCLCPP_WARN(get_logger(), "go_area 취소 (Ctrl+C 보냄)");
  }

  void poll_go_area()
  {
    std::deque<std::string> lines;
    {
      std::lock_guard<std::mutex> g(go_mu_);
      lines.swap(go_lines_);
    }
    for (const auto & l : lines) {
      RCLCPP_INFO(get_logger(), "[go_area] %s", l.c_str());
      if (l.find("⛔") != std::string::npos) {go_last_err_ = l;}
      const std::string st = lk::LinkCore::go_area_stage(l);
      if (!st.empty()) {apply(core_.on_go_area_stage(st, l));}
    }
    if (go_pid_ <= 0) {return;}
    int status = 0;
    const pid_t r = waitpid(go_pid_, &status, WNOHANG);
    if (r == 0) {
      if (go_cancel_t_ > 0 && now().seconds() - go_cancel_t_ > 20.0) {   // Ctrl+C 로 안 끝나면
        kill(go_pid_, SIGTERM);
        go_cancel_t_ = now().seconds();
      }
      return;
    }
    const int code = r < 0 ? 1 : WIFEXITED(status) ? WEXITSTATUS(status) : 128 + WTERMSIG(status);
    go_pid_ = -1;
    if (go_reader_.joinable()) {go_reader_.join();}
    {
      std::lock_guard<std::mutex> g(go_mu_);
      for (const auto & l : go_lines_) {
        RCLCPP_INFO(get_logger(), "[go_area] %s", l.c_str());
        if (l.find("⛔") != std::string::npos) {go_last_err_ = l;}
      }
      go_lines_.clear();
    }
    RCLCPP_INFO(get_logger(), "go_area 끝 (종료 코드 %d)", code);
    apply(core_.on_go_area_exit(code, code == 127 ? "go_area 실행 파일을 못 찾음" : go_last_err_));
  }

  void apply(const lk::Out & o)
  {
    for (const auto & a : o.actions) {act(a);}
    for (const auto & e : o.events) {
      TaskEvent m;
      m.stamp = now();
      m.task_id = e.task_id;
      m.module_id = core_.module_id();
      m.state = e.state;
      m.stage = e.stage;
      m.progress = e.progress;
      m.message = e.message;
      pub_ev_->publish(m);
    }
    for (const auto & l : o.logs) {
      RCLCPP_INFO(get_logger(), "%s", l.c_str());
      mobile_robot_mission::Json j = mobile_robot_mission::Json::object();
      j.set("icon", "🌐");
      j.set("text", l);
      j.set("src", "link");
      String s;
      s.data = j.dump();
      pub_event_->publish(s);
    }
    for (const auto & t : o.says) {
      String s;
      s.data = t;
      pub_say_->publish(s);
    }
    publish_state(false);
  }

  void act(const lk::Action & a)
  {
    switch (a.kind) {
      case lk::Action::MISSION: {
          String m;
          m.data = a.text;
          pub_req_->publish(m);
          break;
        }
      case lk::Action::LOCK: {
          std_msgs::msg::Bool m;
          m.data = a.flag;
          pub_lock_->publish(m);
          break;
        }
      case lk::Action::ARM:
      case lk::Action::SELECT: {
          const std::string name = a.kind == lk::Action::SELECT ? "select" : a.text;
          auto & c = cli_.at(name);
          if (!c->service_is_ready()) {
            apply(core_.on_service(name, false, c->get_service_name() + std::string(" 없음")));
            return;
          }
          c->async_send_request(std::make_shared<Trigger::Request>(),
            [this, name](rclcpp::Client<Trigger>::SharedFuture f) {
              auto r = f.get();
              apply(core_.on_service(name, r->success, r->message));
            });
          break;
        }
      case lk::Action::GO_AREA:
        start_go_area(a.text);
        break;
      case lk::Action::GO_CANCEL:
        cancel_go_area();
        break;
      case lk::Action::FOLLOW: {
          if (!cli_follow_->service_is_ready()) {
            if (a.flag) {apply(core_.on_service("follow", false, "/follow/enable 없음"));}
            return;
          }
          auto req = std::make_shared<SetBool::Request>();
          req->data = a.flag;
          const bool on = a.flag;
          cli_follow_->async_send_request(req, [this, on](rclcpp::Client<SetBool>::SharedFuture f) {
              auto r = f.get();
              if (on) {apply(core_.on_service("follow", r->success, r->message));}
            });
          break;
        }
    }
  }

  void publish_state(bool periodic)
  {
    const lk::State s = core_.state();
    const std::string key = std::to_string(s.state) + "|" + s.task_id + "|" + std::to_string(s.queue_len) + "|" + s.message;
    if (!periodic && key == last_key_) {return;}
    last_key_ = key;
    ModuleState m;
    m.stamp = now();
    m.module_id = core_.module_id();
    m.station_id = station_id_;
    m.state = s.state;
    m.task_id = s.task_id;
    m.queue_len = s.queue_len;
    m.message = s.message;
    pub_st_->publish(m);
  }

  lk::LinkCore core_;
  std::string station_id_, last_key_;
  rclcpp::Publisher<TaskEvent>::SharedPtr pub_ev_;
  rclcpp::Publisher<ModuleState>::SharedPtr pub_st_;
  rclcpp::Publisher<String>::SharedPtr pub_req_, pub_event_, pub_say_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_lock_;
  rclcpp::Subscription<TaskCommand>::SharedPtr sub_cmd_;
  rclcpp::Subscription<String>::SharedPtr sub_ms_, sub_me_, sub_arm_, sub_fol_;
  std::map<std::string, rclcpp::Client<Trigger>::SharedPtr> cli_;
  rclcpp::Client<SetBool>::SharedPtr cli_follow_;
  rclcpp::TimerBase::SharedPtr timer_, go_timer_;
  std::string go_exe_, go_args_, go_last_err_;
  pid_t go_pid_ = -1;
  double go_cancel_t_ = 0.0;
  std::thread go_reader_;
  std::mutex go_mu_;
  std::deque<std::string> go_lines_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LinkNode>());
  rclcpp::shutdown();
  return 0;
}
