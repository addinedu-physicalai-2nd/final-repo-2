// mobile_robot_hmi (12-17 밤): 모바일 로봇 현장 화면. 조립 셀 assembly_robot_link 의 현장 화면과 같은 방식 (C++ httplib, web/index.html).
//   http://<노트북>:8090
//     GET  /             화면 (share/mobile_robot_hmi/web/index.html)
//     GET  /api/state    상태 JSON (HmiCore::state, 화면이 1초마다)
//     GET  /api/map      지도 정보 + 자리·문·정해 둔 길 (mobile_robot_navigation 의 map yaml·areas.yaml)
//     GET  /map.pgm      지도 그림 (화면이 canvas 로 그림)
//     GET  /stream.mjpg  손 카메라 (CompressedImage jpeg 그대로, 없으면 404)
//     POST /api/command  {"type":…} → /mobile/task/command (TaskCommand) — main_service 와 같은 길 (link 가 실행·거절)
//   상판 칸 (12-19): main_service 장부를 1초마다 GET <main_url>/api/state 의 slots (main_url 파라미터, 없으면 환경변수 MAIN_URL)
//   판단은 hmi_core (ROS 없음, gtest). 이 노드는 ROS ↔ HTTP 만.
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <ctime>
#include <fstream>
#include <memory>
#include <mutex>
#include <set>
#include <sstream>
#include <string>
#include <thread>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "factory_interfaces/msg/module_state.hpp"
#include "factory_interfaces/msg/task_command.hpp"
#include "factory_interfaces/msg/task_event.hpp"
#include "mobile_robot_hmi/hmi_core.hpp"
#include "mobile_robot_interfaces/action/go_area.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "third_party/httplib.h"
#include "yaml-cpp/yaml.h"

using mobile_robot_hmi::HmiCore;
using mobile_robot_hmi::Json;
using TaskCommand = factory_interfaces::msg::TaskCommand;
using TaskEvent = factory_interfaces::msg::TaskEvent;
using ModuleState = factory_interfaces::msg::ModuleState;
using String = std_msgs::msg::String;
using GoArea = mobile_robot_interfaces::action::GoArea;
using namespace std::chrono_literals;

namespace
{
std::string slurp(const std::string & p)
{
  std::ifstream f(p, std::ios::binary);
  std::stringstream s;
  s << f.rdbuf();
  return s.str();
}
std::string home(const std::string & p)
{
  const char * h = std::getenv("HOME");
  return p.rfind("~/", 0) == 0 && h ? std::string(h) + p.substr(1) : p;
}
}  // namespace

class HmiNode : public rclcpp::Node
{
public:
  HmiNode()
  : Node("mobile_robot_hmi")
  {
    const std::string nav = ament_index_cpp::get_package_share_directory("mobile_robot_navigation");
    port_ = declare_parameter("port", 8090);
    web_dir_ = declare_parameter<std::string>("web_dir", ament_index_cpp::get_package_share_directory("mobile_robot_hmi") + "/web");
    module_ = declare_parameter<std::string>("module_id", "mobile");
    map_file_ = declare_parameter<std::string>("map_file", nav + "/maps/map_1217_clean.yaml");
    areas_file_ = declare_parameter<std::string>("areas_file", nav + "/config/areas.yaml");
    state_file_ = home(declare_parameter<std::string>("state_file", "~/.ros/mobile_dock_state"));
    base_frame_ = declare_parameter<std::string>("base_frame", "base_footprint");
    const std::string cam = declare_parameter<std::string>("camera_topic", "/camera/image_raw/compressed");

    const std::string ns = "/" + module_;
    pub_cmd_ = create_publisher<TaskCommand>(ns + "/task/command", rclcpp::QoS(20).reliable());
    sub_st_ = create_subscription<ModuleState>(ns + "/state", rclcpp::QoS(1).reliable().transient_local(),
        [this](const ModuleState & m) {
          std::lock_guard<std::mutex> l(mx_);
          core_.on_module_state(m.state, m.task_id, m.message, m.queue_len, t());
        });
    sub_ev_ = create_subscription<TaskEvent>(ns + "/task/event", rclcpp::QoS(50).reliable(),
        [this](const TaskEvent & m) {
          std::lock_guard<std::mutex> l(mx_);
          core_.on_task_event(m.task_id, m.state, m.stage, m.message, t());
        });
    sub_cmd_ = create_subscription<TaskCommand>(ns + "/task/command", rclcpp::QoS(20).reliable(),
        [this](const TaskCommand & m) {     // 서버·화면 어디서 왔든 작업 종류를 앎 (위→아래 단계 틀)
          std::lock_guard<std::mutex> l(mx_);
          core_.on_task_command(m.task_id, m.type, m.area, m.tool, m.slot, m.job_id, t());
        });
    sub_ms_ = create_subscription<String>("/mission/state", rclcpp::QoS(1).transient_local(),
        [this](const String & m) {std::lock_guard<std::mutex> l(mx_); core_.on_mission_state(m.data);});
    sub_arm_ = create_subscription<String>("/arm/state", 10,
        [this](const String & m) {std::lock_guard<std::mutex> l(mx_); core_.on_arm_state(m.data);});
    sub_fol_ = create_subscription<String>("/follow/state", 10,
        [this](const String & m) {std::lock_guard<std::mutex> l(mx_); core_.on_follow_state(m.data);});
    sub_evt_ = create_subscription<String>("/robot/event", 10,
        [this](const String & m) {std::lock_guard<std::mutex> l(mx_); core_.on_robot_event(m.data, t());});
    sub_say_ = create_subscription<String>("/robot/say", 10,
        [this](const String & m) {std::lock_guard<std::mutex> l(mx_); core_.on_say(m.data, t());});
    sub_cam_ = create_subscription<sensor_msgs::msg::CompressedImage>(cam, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::CompressedImage::ConstSharedPtr m) {
          if (m->format.find("jpeg") == std::string::npos && m->format.find("jpg") == std::string::npos) {return;}
          std::lock_guard<std::mutex> l(cam_mx_);
          jpeg_.assign(m->data.begin(), m->data.end());
          cam_t_ = std::chrono::steady_clock::now();
          ++cam_seq_;
        });

    go_ac_ = rclcpp_action::create_client<GoArea>(this, "go_area");
    tf_buf_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_l_ = std::make_shared<tf2_ros::TransformListener>(*tf_buf_, this, false);   // 이 노드 executor 로
    pose_timer_ = create_wall_timer(200ms, [this]() {pose_tick();});
    slow_timer_ = create_wall_timer(1s, [this]() {slow_tick();});

    serve();
    RCLCPP_INFO(get_logger(), "모바일 현장 화면: http://0.0.0.0:%d  (화면 %s, 명령 → %s/task/command)", port_,
      web_dir_.c_str(), ns.c_str());
  }

  ~HmiNode() override
  {
    svr_.stop();
    if (http_.joinable()) {http_.join();}
    run_ = false;
    if (main_th_.joinable()) {main_th_.join();}
  }

private:
  double t() {return now().seconds();}

  void pose_tick()
  {
    try {
      const auto tr = tf_buf_->lookupTransform("map", base_frame_, tf2::TimePointZero);
      const auto & q = tr.transform.rotation;
      const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
      std::lock_guard<std::mutex> l(mx_);
      if (tr.header.stamp != last_tf_) {           // 같은 TF 면 '새로 받음' 으로 치지 않음 (amcl 이 멈추면 오래됨으로 보임)
        last_tf_ = tr.header.stamp;
        core_.on_pose(tr.transform.translation.x, tr.transform.translation.y, yaw, t());
      }
    } catch (const tf2::TransformException &) {}
  }

  // 메인 장부 (칸에 실린 공구): ROS 스레드를 막지 않게 따로. 실패하면 '메인 연결 안 됨' → 화면 칸은 모름
  void main_loop()
  {
    httplib::Client cli(main_url_);
    cli.set_connection_timeout(0, 500000);
    cli.set_read_timeout(1, 0);
    while (run_ && rclcpp::ok()) {
      bool ok = false;
      std::vector<std::string> slots;
      if (auto r = cli.Get("/api/state"); r && r->status == 200) {
        try {
          const Json j = Json::parse(r->body);
          // 12-21: main 이 slots 를 jobs 안으로 옮김 ({"jobs": {"slots": [...]}}) → 둘 다 봄
          const Json & sl = j["slots"].is_arr() ? j["slots"] : j["jobs"]["slots"];
          if (sl.is_arr()) {
            for (size_t i = 0; i < sl.size(); ++i) {slots.push_back(sl[i].is_str() ? sl[i].str() : "");}
            ok = true;
          }
        } catch (const std::exception &) {}
      }
      {
        std::lock_guard<std::mutex> l(mx_);
        core_.set_main_slots(ok, slots, t());
      }
      for (int i = 0; i < 10 && run_; ++i) {std::this_thread::sleep_for(100ms);}
    }
  }

  void slow_tick()
  {
    const std::string dock = slurp(state_file_);
    const bool ready = go_ac_->action_server_is_ready();
    double age = 1e9;
    bool has = false;
    {
      std::lock_guard<std::mutex> l(cam_mx_);
      has = !jpeg_.empty();
      if (has) {age = std::chrono::duration<double>(std::chrono::steady_clock::now() - cam_t_).count();}
    }
    std::lock_guard<std::mutex> l(mx_);
    core_.set_dock_state(dock);
    core_.set_go_area_ready(ready);
    core_.set_camera(has, age);
  }

  std::string map_json()
  {
    // 지도 yaml (map_server 형식) + areas.yaml (자리·문·길) → 화면이 그리는 데 필요한 것만
    Json j = Json::object();
    try {
      const YAML::Node m = YAML::LoadFile(map_file_);
      j.set("resolution", m["resolution"].as<double>());
      Json o = Json::array();
      o.push(m["origin"][0].as<double>());
      o.push(m["origin"][1].as<double>());
      j.set("origin", o);
    } catch (const std::exception & e) {
      j.set("error", std::string("지도 yaml: ") + e.what());
    }
    Json places = Json::array(), routes = Json::array(), doors = Json::array();
    try {
      const YAML::Node a = YAML::LoadFile(areas_file_);
      std::set<std::string> pres;
      for (const auto & kv : a["nodes"]) {
        if (kv.second["pre"]) {pres.insert(kv.second["pre"].as<std::string>());}
      }
      for (const auto & kv : a["nodes"]) {
        const std::string n = kv.first.as<std::string>();
        const YAML::Node v = kv.second;
        if (!v["x"] || !v["y"]) {continue;}
        Json p = Json::object();
        p.set("name", n);
        p.set("word", HmiCore::area_word(n));
        p.set("x", v["x"].as<double>());
        p.set("y", v["y"].as<double>());
        p.set("yaw", v["yaw"] ? Json(v["yaw"].as<double>()) : Json());
        const bool goal_false = v["goal"] && !v["goal"].as<bool>();
        if (v["pre"]) {p.set("pre", v["pre"].as<std::string>());}
        p.set("kind", !v["yaw"] ? "via" : pres.count(n) ? "pre" : goal_false ? "start" : v["dock"] ? "dock" : "goal");
        places.push(p);
      }
      if (a["routes"]) {
        for (const auto & kv : a["routes"]) {
          Json r = Json::object();
          r.set("key", kv.first.as<std::string>());
          Json v = Json::array();
          for (const auto & x : kv.second) {v.push(x.as<std::string>());}
          r.set("via", v);
          routes.push(r);
        }
      }
      if (a["doors"]) {
        for (const auto & d : a["doors"]) {
          Json p = Json::array();
          p.push(d[0].as<std::string>());
          p.push(d[1].as<std::string>());
          doors.push(p);
        }
      }
    } catch (const std::exception & e) {
      j.set("areas_error", std::string("areas.yaml: ") + e.what());
    }
    j.set("places", places);
    j.set("routes", routes);
    j.set("doors", doors);
    return j.dump();
  }

  std::string map_pgm_path() const
  {
    try {
      const YAML::Node m = YAML::LoadFile(map_file_);
      std::string img = m["image"].as<std::string>();
      if (!img.empty() && img[0] != '/') {
        const auto s = map_file_.rfind('/');
        img = (s == std::string::npos ? std::string() : map_file_.substr(0, s + 1)) + img;
      }
      return img;
    } catch (const std::exception &) {return "";}
  }

  std::string new_task_id()
  {
    char b[32];
    const std::time_t now = std::time(nullptr);
    std::tm tm{};
    localtime_r(&now, &tm);                                // httplib 은 여러 스레드 → localtime 대신
    std::strftime(b, sizeof(b), "hmi-%H%M%S", &tm);
    return std::string(b) + "-" + std::to_string(++seq_);
  }

  void serve()
  {
    svr_.Get("/", [this](const httplib::Request &, httplib::Response & res) {
        const std::string html = slurp(web_dir_ + "/index.html");
        if (html.empty()) {res.status = 500; res.set_content("index.html 없음: " + web_dir_, "text/plain; charset=utf-8"); return;}
        res.set_header("Cache-Control", "no-store");
        res.set_content(html, "text/html; charset=utf-8");
      });
    svr_.Get("/api/state", [this](const httplib::Request &, httplib::Response & res) {
        std::string body;
        {
          std::lock_guard<std::mutex> l(mx_);
          body = core_.state(t()).dump();
        }
        res.set_header("Cache-Control", "no-store");
        res.set_content(body, "application/json; charset=utf-8");
      });
    svr_.Get("/api/map", [this](const httplib::Request &, httplib::Response & res) {
        res.set_content(map_json(), "application/json; charset=utf-8");
      });
    svr_.Get("/map.pgm", [this](const httplib::Request &, httplib::Response & res) {
        const std::string p = slurp(map_pgm_path());
        if (p.empty()) {res.status = 404; return;}
        res.set_content(p, "image/x-portable-graymap");
      });
    svr_.Post("/api/command", [this](const httplib::Request & req, httplib::Response & res) {
        Json out = Json::object();
        try {
          const std::string id = new_task_id();
          mobile_robot_hmi::CmdResult r;
          {
            std::lock_guard<std::mutex> l(mx_);
            r = core_.command(Json::parse(req.body), id);
            if (r.ok) {core_.note_command(r.cmd, t());}
          }
          if (r.ok) {
            TaskCommand c;
            c.stamp = now();
            c.task_id = r.cmd.task_id;
            c.job_id = "HMI";                                // 현장 화면에서 온 명령 (main_service 의 D1·T1 … 과 구별)
            c.module_id = module_;
            c.type = r.cmd.type;
            c.tool = r.cmd.tool;
            c.slot = r.cmd.slot;
            c.area = r.cmd.area;
            c.count = 0;
            c.target_task_id = r.cmd.target_task_id;
            pub_cmd_->publish(c);
            RCLCPP_INFO(get_logger(), "화면 명령 %s (%s)", c.type.c_str(), c.task_id.c_str());
            out.set("ok", true);
            out.set("task_id", r.cmd.task_id);
          } else {
            out.set("ok", false);
            out.set("error", r.error);
          }
        } catch (const std::exception & e) {
          out.set("ok", false);
          out.set("error", std::string("명령을 못 읽음: ") + e.what());
        }
        res.set_content(out.dump(), "application/json; charset=utf-8");
      });
    svr_.Get("/stream.mjpg", [this](const httplib::Request &, httplib::Response & res) {
        {
          std::lock_guard<std::mutex> l(cam_mx_);
          if (jpeg_.empty()) {res.status = 404; return;}
        }
        res.set_chunked_content_provider("multipart/x-mixed-replace; boundary=frame",
          [this, last = uint64_t{0}](size_t, httplib::DataSink & sink) mutable {
            for (int i = 0; i < 100 && rclcpp::ok(); ++i) {          // 새 장면이 올 때까지 (최대 1초) 기다림
              std::string jpg;
              {
                std::lock_guard<std::mutex> l(cam_mx_);
                if (cam_seq_ != last) {
                  last = cam_seq_;
                  jpg = jpeg_;
                }
              }
              if (!jpg.empty()) {
                const std::string head = "--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " +
                  std::to_string(jpg.size()) + "\r\n\r\n";
                return sink.write(head.data(), head.size()) && sink.write(jpg.data(), jpg.size()) && sink.write("\r\n", 2);
              }
              std::this_thread::sleep_for(10ms);
            }
            return rclcpp::ok() && sink.is_writable();
          });
      });
    // 포트는 여기(부른 스레드)서 먼저 잡음 → 켜자마자 Ctrl+C 해도 stop() 이 듣고 멈춤
    if (!svr_.bind_to_port("0.0.0.0", port_)) {
      RCLCPP_ERROR(get_logger(), "포트 %d 를 열 수 없음 (이미 쓰는 중?)", port_);
      return;
    }
    http_ = std::thread([this]() {svr_.listen_after_bind();});
  }

  HmiCore core_;
  std::mutex mx_, cam_mx_;
  std::string module_, web_dir_, map_file_, areas_file_, state_file_, base_frame_;
  int port_ = 8090;
  std::atomic<uint64_t> seq_{0};
  builtin_interfaces::msg::Time last_tf_;
  std::string jpeg_;
  std::chrono::steady_clock::time_point cam_t_;
  uint64_t cam_seq_ = 0;
  httplib::Server svr_;
  std::thread http_, main_th_;
  std::string main_url_;
  std::atomic<bool> run_{true};
  rclcpp::Publisher<TaskCommand>::SharedPtr pub_cmd_;
  rclcpp::Subscription<ModuleState>::SharedPtr sub_st_;
  rclcpp::Subscription<TaskEvent>::SharedPtr sub_ev_;
  rclcpp::Subscription<TaskCommand>::SharedPtr sub_cmd_;
  rclcpp::Subscription<String>::SharedPtr sub_ms_, sub_arm_, sub_fol_, sub_evt_, sub_say_;
  rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr sub_cam_;
  rclcpp_action::Client<GoArea>::SharedPtr go_ac_;
  std::shared_ptr<tf2_ros::Buffer> tf_buf_;
  std::shared_ptr<tf2_ros::TransformListener> tf_l_;
  rclcpp::TimerBase::SharedPtr pose_timer_, slow_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<HmiNode>());
  rclcpp::shutdown();
  return 0;
}
