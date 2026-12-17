// ① 입구층: Local HMI (웹) + 명령 중계
//   브라우저 http://<노트북>:8080
//     GET  /             관제 화면 (web/index.html)
//     GET  /stream.mjpg  탑캠 실시간 (policy_node 가 내보내는 JPEG 를 그대로 이어 보냄, 다시 인코딩 안 함)
//     GET  /events       상태·로그 실시간 (Server-Sent Events)
//     GET  /api/state    상태 JSON 한 번
//     POST /api/command  본문 = 명령 한 줄 (assemble [id|-] [개수] / start / stop / resume / cancel / release)
//   토픽: /link/command (std_msgs/String) → /mission/command  (robot_cli 등 현장 입구)
//   서버: factory_interfaces /assembly/task/command → mission, mission → /assembly/{task/event,state,tray}
//         (include/assembly_robot_link/server_agent.hpp)
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <std_msgs/msg/string.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>

#include "assembly_robot_link/server_agent.hpp"
#include "third_party/httplib.h"

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <fstream>
#include <memory>
#include <mutex>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

using namespace std::chrono_literals;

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

class LinkNode : public rclcpp::Node
{
public:
  LinkNode()
  : Node("link_node")
  {
    port_ = declare_parameter("port", 8080);
    std::string web = declare_parameter("web_dir", std::string(""));
    if (web.empty()) {
      web = ament_index_cpp::get_package_share_directory("assembly_robot_link") + "/web";
    }
    web_dir_ = web;
    const auto cam = declare_parameter("cam_topic", std::string("/camera/top/image_raw/compressed"));

    to_mission_ = create_publisher<std_msgs::msg::String>("/mission/command", 10);
    to_policy_ = create_publisher<std_msgs::msg::String>("/policy_node/command", 10);
    agent_ = std::make_unique<assembly_robot_link::ServerAgent>(this,
        [this](const std::string & c) {
          std_msgs::msg::String m;
          m.data = c;
          to_mission_->publish(m);
          push_log("cmd", c + " (server)");
        },
        [this](const std::string & t) {push_log("server", t);});
    self_cmd_ = create_publisher<std_msgs::msg::String>("/link/command", 10);
    link_cmd_ = create_subscription<std_msgs::msg::String>("/link/command", 10,
        [this](const std_msgs::msg::String & m) {command(m.data, "현장");});
    state_sub_ = create_subscription<std_msgs::msg::String>("/mission/state", rclcpp::QoS(10).transient_local(),
        [this](const std_msgs::msg::String & m) {on_state(m.data);});
    layout_sub_ = create_subscription<std_msgs::msg::String>("/perception/slot_layout",
        rclcpp::QoS(1).transient_local(), [this](const std_msgs::msg::String & m) {
          {
            std::lock_guard<std::mutex> lk(ev_m_);
            layout_ = m.data;
            events_.push_back({++ev_seq_, "layout", m.data});
            trim();
          }
          ev_cv_.notify_all();
        });
    log_sub_ = create_subscription<std_msgs::msg::String>("/arm_node/log", 50,
        [this](const std_msgs::msg::String & m) {push_log("arm", m.data);});
    // mission 이 명령을 안 받은 이유·수동 동작 결과 ("!" 로 시작 = 거절·실패)
    note_sub_ = create_subscription<std_msgs::msg::String>("/mission/log", rclcpp::QoS(20).reliable(),
        [this](const std_msgs::msg::String & m) {
          const bool bad = !m.data.empty() && m.data[0] == '!';
          push_log(bad ? "reject" : "mission", bad ? m.data.substr(1) : m.data);
        });
    img_sub_ = create_subscription<sensor_msgs::msg::CompressedImage>(cam, rclcpp::SensorDataQoS().keep_last(1),
        [this](sensor_msgs::msg::CompressedImage::ConstSharedPtr m) {
          std::lock_guard<std::mutex> lk(img_m_);
          jpeg_ = std::make_shared<std::string>(m->data.begin(), m->data.end());
          ++img_seq_;
          img_cv_.notify_all();
        });
    http_ = std::thread([this] {serve();});
    RCLCPP_INFO(get_logger(), "Local HMI: http://0.0.0.0:%d  (화면 %s)", port_, web_dir_.c_str());
  }

  ~LinkNode() override
  {
    quit_ = true;
    img_cv_.notify_all();
    ev_cv_.notify_all();
    svr_.stop();
    if (http_.joinable()) {
      http_.join();
    }
  }

private:
  // ---------------------------------------------------------------- 명령
  static bool known(const std::string & raw)
  {
    std::istringstream is(raw);
    std::string c;
    is >> c;
    static const std::set<std::string> ok = {"assemble", "once", "start", "auto_off", "stop", "resume", "cancel", "release", "open"};
    return ok.count(c) > 0;
  }

  // executor 스레드에서만 (HTTP 는 /link/command 로 넘겨서 여기로 옴: agent_ 를 한 스레드에서만 만지게)
  bool command(const std::string & raw, const std::string & from)
  {
    std::istringstream is(raw);
    std::string c;
    is >> c;
    static const std::set<std::string> mission = {"assemble", "once", "start", "auto_off", "stop", "resume", "cancel", "open"};
    std_msgs::msg::String m;
    m.data = raw;
    if (c == "assemble" || c == "once") {
      // assemble [id|-] [개수]: 2개 이상이면 작업 하나로 묶어 큐에 id/1.. (서버에도 작업 하나로 알림)
      std::string id;
      int n = 1;
      is >> id >> n;
      if (id == "-") {
        id.clear();
      }
      n = std::max(1, std::min(n, 10));
      if (n == 1) {
        m.data = "assemble" + (id.empty() ? std::string() : " " + id);
        to_mission_->publish(m);
      } else {
        if (id.empty()) {
          id = "H" + std::to_string(++local_seq_);
        }
        const auto subs = agent_->add_local_task(id, n);
        if (subs.empty()) {
          push_log("reject", "조립 요청 안 받음: 같은 작업 ID 가 이미 있음 (" + id + ")");
          return false;
        }
        for (const auto & sub : subs) {
          m.data = "assemble " + sub;
          to_mission_->publish(m);
        }
      }
    } else if (c == "open") {
      // 수동 그리퍼 열기 (끼인 부품): 멈춤·대기·오류 상태에서만. 움직이는 중이면 여기서 거절
      const std::string st = assembly_robot_link::jstr(cur_state(), "state");
      if (st != "paused" && st != "idle" && st != "error") {
        push_log("reject", "그리퍼 열기 안 함: 멈춘 상태에서만 됨 (먼저 정지)");
        return false;
      }
      to_mission_->publish(m);
    } else if (mission.count(c)) {
      to_mission_->publish(m);
    } else if (c == "release") {
      to_policy_->publish(m);
    } else {
      RCLCPP_WARN(get_logger(), "모르는 명령 (%s): %s", from.c_str(), raw.c_str());
      push_log("reject", "모르는 명령: " + raw);
      return false;
    }
    push_log("cmd", raw + " (" + from + ")");
    return true;
  }

  std::string cur_state()
  {
    std::lock_guard<std::mutex> lk(ev_m_);
    return state_;
  }

  // ---------------------------------------------------------------- 이벤트 (SSE)
  void on_state(const std::string & js)
  {
    agent_->on_state(js);
    // 단계 메시지가 바뀌면 로그에도
    const auto k = js.find("\"message\":\"");
    std::string msg;
    if (k != std::string::npos) {
      const auto e = js.find("\"}", k);
      msg = js.substr(k + 11, e == std::string::npos ? std::string::npos : e - k - 11);
    }
    // 화면에 작업 번호(D1 …)를 보이게: mission 상태 JSON 끝에 "jobs":{mission id → job_id} 를 붙임
    std::string full = js;
    const auto close = full.rfind('}');
    if (close != std::string::npos) {
      full.insert(close, std::string(full.size() > 2 ? "," : "") + "\"jobs\":" + agent_->jobs_json());
    }
    {
      std::lock_guard<std::mutex> lk(ev_m_);
      state_ = full;
      events_.push_back({++ev_seq_, "state", full});
      trim();
    }
    if (!msg.empty() && msg != last_msg_) {
      last_msg_ = msg;
      push_log("mission", msg, true);
    }
    ev_cv_.notify_all();
  }

  void push_log(const std::string & src, const std::string & text, bool escaped = false)
  {
    const auto now = std::chrono::system_clock::now();
    const auto t = std::chrono::system_clock::to_time_t(now);
    char hms[16];
    std::strftime(hms, sizeof(hms), "%H:%M:%S", std::localtime(&t));
    const std::string js = std::string("{\"t\":\"") + hms + "\",\"src\":\"" + src + "\",\"text\":\"" +
      (escaped ? text : json_escape(text)) + "\"}";
    {
      std::lock_guard<std::mutex> lk(ev_m_);
      events_.push_back({++ev_seq_, "log", js});
      logs_.push_back(js);
      while (logs_.size() > 300) {             // 새로 접속한 화면에 보여 줄 최근 로그
        logs_.pop_front();
      }
      trim();
    }
    ev_cv_.notify_all();
  }

  void trim()
  {
    while (events_.size() > 300) {
      events_.pop_front();
    }
  }

  struct Ev
  {
    uint64_t seq;
    std::string type, data;
  };

  // ---------------------------------------------------------------- HTTP
  void serve()
  {
    svr_.Get("/", [this](const httplib::Request &, httplib::Response & res) {
        std::ifstream f(web_dir_ + "/index.html");
        std::stringstream ss;
        ss << f.rdbuf();
        res.set_content(ss.str(), "text/html; charset=utf-8");
      });
    svr_.Get("/api/state", [this](const httplib::Request &, httplib::Response & res) {
        std::lock_guard<std::mutex> lk(ev_m_);
        res.set_content(state_.empty() ? "{}" : state_, "application/json");
      });
    svr_.Post("/api/command", [this](const httplib::Request & req, httplib::Response & res) {
        const bool ok = known(req.body);
        if (ok) {
          std_msgs::msg::String m;
          m.data = req.body;
          self_cmd_->publish(m);   // → link_cmd_ 구독 (executor) → command()
        }
        res.status = ok ? 200 : 400;
        res.set_content(ok ? "ok" : "unknown command", "text/plain");
      });
    // 탑캠: 새 JPEG 가 올 때마다 multipart 한 조각씩
    svr_.Get("/stream.mjpg", [this](const httplib::Request &, httplib::Response & res) {
        res.set_header("Cache-Control", "no-cache");
        auto last = std::make_shared<uint64_t>(0);
        res.set_chunked_content_provider("multipart/x-mixed-replace; boundary=frame",
        [this, last](size_t, httplib::DataSink & sink) {
          std::shared_ptr<std::string> j;
          {
            std::unique_lock<std::mutex> lk(img_m_);
            img_cv_.wait_for(lk, 1s, [&] {return quit_ || img_seq_ != *last;});
            if (quit_) {
              return false;
            }
            if (img_seq_ == *last || !jpeg_) {
              return sink.is_writable();          // 영상 없음: 연결만 유지
            }
            *last = img_seq_;
            j = jpeg_;
          }
          const std::string head = "--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " +
          std::to_string(j->size()) + "\r\n\r\n";
          return sink.write(head.data(), head.size()) && sink.write(j->data(), j->size()) &&
          sink.write("\r\n", 2);
        });
      });
    // 상태·로그: 접속하면 지금 상태 + 최근 로그 먼저, 그다음 새 것
    svr_.Get("/events", [this](const httplib::Request &, httplib::Response & res) {
        res.set_header("Cache-Control", "no-cache");
        res.set_header("X-Accel-Buffering", "no");
        auto seq = std::make_shared<uint64_t>(0);
        auto first = std::make_shared<bool>(true);
        res.set_chunked_content_provider("text/event-stream",
        [this, seq, first](size_t, httplib::DataSink & sink) {
          std::vector<Ev> out;
          {
            std::unique_lock<std::mutex> lk(ev_m_);
            if (*first) {
              *first = false;
              for (const auto & l : logs_) {
                out.push_back({0, "log", l});
              }
              if (!layout_.empty()) {
                out.push_back({0, "layout", layout_});
              }
              if (!state_.empty()) {
                out.push_back({0, "state", state_});
              }
              *seq = ev_seq_;
            } else {
              ev_cv_.wait_for(lk, 15s, [&] {return quit_ || ev_seq_ != *seq;});
              if (quit_) {
                return false;
              }
              for (const auto & e : events_) {
                if (e.seq > *seq) {
                  out.push_back(e);
                }
              }
              *seq = ev_seq_;
            }
          }
          std::string buf = out.empty() ? std::string(": ping\n\n") : std::string();
          for (const auto & e : out) {
            buf += "event: " + e.type + "\ndata: " + e.data + "\n\n";
          }
          return sink.write(buf.data(), buf.size());
        });
      });
    if (!svr_.listen("0.0.0.0", port_)) {
      RCLCPP_ERROR(get_logger(), "포트 %d 를 열 수 없음 (이미 쓰는 중?)", port_);
    }
  }

  int port_ = 8080;
  std::string web_dir_;
  httplib::Server svr_;
  std::thread http_;
  std::atomic<bool> quit_{false};

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr to_mission_, to_policy_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr link_cmd_, state_sub_, log_sub_, layout_sub_, note_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr self_cmd_;
  int local_seq_ = 0;
  rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr img_sub_;

  std::mutex img_m_;
  std::condition_variable img_cv_;
  std::shared_ptr<std::string> jpeg_;
  uint64_t img_seq_ = 0;

  std::mutex ev_m_;
  std::condition_variable ev_cv_;
  std::deque<Ev> events_;
  std::deque<std::string> logs_;
  uint64_t ev_seq_ = 0;
  std::string state_, last_msg_, layout_;
  std::unique_ptr<assembly_robot_link::ServerAgent> agent_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LinkNode>());
  rclcpp::shutdown();
  return 0;
}
