// ③ 기술층: 카메라 3대 (탑캠·왼손목·오른손목) 영상 발행 + 탑캠 트레이 칸 판정 (omx_slot_cam / cell_infer.detect_slots 이식)
// 꽂힘 분류기는 Python (policy 쪽 omx_policy_server) 에 그대로 둠
#include <assembly_robot_interfaces/srv/detect_slots.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/string.hpp>

#include <sstream>

#include <opencv2/opencv.hpp>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <deque>
#include <atomic>
#include <chrono>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

using DetectSlots = assembly_robot_interfaces::srv::DetectSlots;
using namespace std::chrono_literals;

struct GroupCfg
{
  std::string mode = "dark";       // dark: 밝기 v_max 아래 / blue: 하늘색 / navy: 남색
  int v_max = 100;
  double inner_ratio = 0.0;        // 가운데(구멍) 빼고 링만
  int radius = 20;
  double thresh = 0.4;
  std::vector<cv::Point> centers;
};

// omx_slot_cam.GROUP_DEFAULT
static GroupCfg group_default(const std::string & g)
{
  GroupCfg c;
  if (g == "plug") {
    c.mode = "blue"; c.inner_ratio = 0.0; c.radius = 12; c.thresh = 0.4;
  } else if (g == "product") {
    c.mode = "blue"; c.inner_ratio = 0.0; c.radius = 10; c.thresh = 0.4;
  } else {
    c.mode = "dark"; c.v_max = 140; c.inner_ratio = 0.5; c.radius = 20; c.thresh = 0.4;
  }
  return c;
}

// 칸별 '부품 픽셀' 비율 (omx_slot_cam.scores)
static std::vector<double> scores(const cv::Mat & frame, const GroupCfg & cfg)
{
  cv::Mat blur, hsv, m;
  cv::GaussianBlur(frame, blur, cv::Size(5, 5), 0);
  cv::cvtColor(blur, hsv, cv::COLOR_BGR2HSV);
  if (cfg.mode == "dark") {
    std::vector<cv::Mat> ch;
    cv::split(hsv, ch);
    cv::inRange(ch[2], 0, cfg.v_max, m);
  } else if (cfg.mode == "blue") {
    cv::inRange(hsv, cv::Scalar(92, 40, 80), cv::Scalar(118, 255, 255), m);
  } else {
    cv::inRange(hsv, cv::Scalar(95, 50, 15), cv::Scalar(135, 255, 170), m);
  }
  std::vector<double> out;
  for (const auto & c : cfg.centers) {
    cv::Mat mask = cv::Mat::zeros(m.size(), CV_8U);
    cv::circle(mask, c, cfg.radius, 255, -1);
    const int r_in = static_cast<int>(cfg.radius * cfg.inner_ratio);
    if (r_in > 0) {
      cv::circle(mask, c, r_in, 0, -1);
    }
    const int n = cv::countNonZero(mask);
    cv::Mat both;
    cv::bitwise_and(m, mask, both);
    out.push_back(static_cast<double>(cv::countNonZero(both)) / std::max(n, 1));
  }
  return out;
}

class Cam
{
public:
  Cam(const std::string & name, const std::string & dev, int w, int h, int fps, double exposure, bool fake)
  : name_(name), w_(w), h_(h), fps_(fps), fake_(fake)
  {
    if (!fake_) {
      cap_.open(dev, cv::CAP_V4L2);
      cap_.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
      cap_.set(cv::CAP_PROP_FRAME_WIDTH, w);
      cap_.set(cv::CAP_PROP_FRAME_HEIGHT, h);
      cap_.set(cv::CAP_PROP_FPS, fps);
      if (exposure >= 0) {               // 자동 노출 끄기 (어두우면 fps 떨어지는 것 방지)
        cap_.set(cv::CAP_PROP_AUTO_EXPOSURE, 1);
        cap_.set(cv::CAP_PROP_EXPOSURE, exposure);
      }
      if (!cap_.isOpened()) {
        throw std::runtime_error("카메라 " + name + " (" + dev + ") 를 열 수 없음 (다른 프로그램이 쓰는 중?)");
      }
    }
    th_ = std::thread([this] {loop();});
  }

  ~Cam()
  {
    run_ = false;
    if (th_.joinable()) {
      th_.join();                        // 읽는 중에 release 하면 에러 → 스레드 끝난 뒤 해제
    }
    cap_.release();
  }

  bool frame(cv::Mat & out, uint64_t * seq = nullptr)
  {
    std::lock_guard<std::mutex> lk(m_);
    if (frame_.empty()) {
      return false;
    }
    out = frame_.clone();
    if (seq) {*seq = seq_;}
    return true;
  }

  const std::string & name() const {return name_;}

private:
  void loop()
  {
    while (run_) {
      cv::Mat f;
      if (fake_) {                       // 로봇 없이 시험: 회색 + 이름
        f = cv::Mat(h_, w_, CV_8UC3, cv::Scalar(180, 180, 180));
        cv::putText(f, name_, cv::Point(20, 40), cv::FONT_HERSHEY_SIMPLEX, 1.0, cv::Scalar(0, 0, 0), 2);
        std::this_thread::sleep_for(std::chrono::milliseconds(1000 / std::max(fps_, 1)));
      } else if (!cap_.read(f)) {
        std::this_thread::sleep_for(5ms);
        continue;
      }
      if (f.cols != w_ || f.rows != h_) {
        cv::resize(f, f, cv::Size(w_, h_));
      }
      std::lock_guard<std::mutex> lk(m_);
      frame_ = f;
      ++seq_;
    }
  }

  std::string name_;
  int w_, h_, fps_;
  bool fake_;
  cv::VideoCapture cap_;
  std::thread th_;
  std::atomic<bool> run_{true};
  std::mutex m_;
  cv::Mat frame_;
  uint64_t seq_ = 0;
};

class PerceptionNode : public rclcpp::Node
{
public:
  PerceptionNode()
  : Node("perception_node")
  {
    const int w = declare_parameter("width", 640), h = declare_parameter("height", 480);
    const int fps = declare_parameter("fps", 30);
    const double exposure = declare_parameter("exposure", -1.0);
    const bool fake = declare_parameter("fake", false);
    // topic: 카메라는 policy_node 가 직접 읽고 탑캠만 /camera/top/image_raw 로 넘겨줌 (기본) / device: 이 노드가 3대 직접
    const std::string source = declare_parameter("source", std::string("topic"));
    slots_cfg_ = declare_parameter("slots_cfg", std::string("slots_cam.yaml"));
    fake_ = fake;
    for (const char * g : {"socket", "plug", "product"}) {      // fake: 칸 판정 결과도 가짜로 (시험용)
      fake_occ_[g] = declare_parameter(std::string("fake_") + g, std::vector<bool>(5, std::string(g) != "product"));
    }
    const std::map<std::string, std::string> devs = {
      {"top", declare_parameter("cam_top", std::string("/dev/v4l/by-id/usb-Sonix_Technology_Co.__Ltd._HCAM01Q_SN0001-video-index0"))},
      {"left_wrist", declare_parameter("cam_left_wrist", std::string("/dev/v4l/by-path/pci-0000:05:00.4-usb-0:1.4:1.0-video-index0"))},
      {"right_wrist", declare_parameter("cam_right_wrist", std::string("/dev/v4l/by-path/pci-0000:05:00.4-usb-0:1.1:1.0-video-index0"))},
    };
    layout_pub_ = create_publisher<std_msgs::msg::String>("/perception/slot_layout", rclcpp::QoS(1).transient_local());
    load_cfg();
    auto qos = rclcpp::SensorDataQoS().keep_last(1);
    if (source == "topic" && !fake) {
      top_sub_ = create_subscription<sensor_msgs::msg::Image>("/camera/top/image_raw", qos,
          [this](sensor_msgs::msg::Image::ConstSharedPtr m) {
            if (m->encoding != "bgr8") {
              return;
            }
            cv::Mat f(m->height, m->width, CV_8UC3, const_cast<uint8_t *>(m->data.data()), m->step);
            std::lock_guard<std::mutex> lk(top_m_);
            top_ = f.clone();
            raw_t_ = std::chrono::steady_clock::now();
            cmp_new_ = false;
            ++top_seq_;
          });
      // 정책 실행 중에는 policy_node 가 원본 영상을 안 넘김 → 화면용 JPEG(10 Hz) 로 대신 (원본이 0.3 s 넘게 없을 때만)
      cmp_sub_ = create_subscription<sensor_msgs::msg::CompressedImage>("/camera/top/image_raw/compressed", qos,
          [this](sensor_msgs::msg::CompressedImage::ConstSharedPtr m) {
            std::lock_guard<std::mutex> lk(top_m_);
            if (std::chrono::steady_clock::now() - raw_t_ < 300ms) {
              return;
            }
            cmp_ = m->data;
            cmp_new_ = true;
            ++top_seq_;
          });
      RCLCPP_INFO(get_logger(), "탑캠: /camera/top/image_raw 구독 (카메라는 policy_node 가 읽음)");
    }
    for (const auto & [name, dev] : devs) {
      if (source == "topic" && !fake) {
        break;
      }
      if (dev.empty() || dev == "none") {
        continue;
      }
      cams_[name] = std::make_unique<Cam>(name, dev, w, h, fps, exposure, fake);
      pubs_[name] = create_publisher<sensor_msgs::msg::Image>("/camera/" + name + "/image_raw", qos);
      RCLCPP_INFO(get_logger(), "카메라 %s: %s%s", name.c_str(), dev.c_str(), fake ? " (가짜)" : "");
    }
    timer_ = create_wall_timer(std::chrono::milliseconds(1000 / std::max(fps, 1)), [this] {publish();});
    // 실시간 칸 판정 (화면용): 최근 live_window 장 중앙값 → 바뀌면 바로 /perception/slots (+ 1 s 마다)
    // 팔이 준비 자세일 때(명령 대기·부품 대기)만 mission_node 가 화면에 반영. 작업 중에는 칸별로 쓰기 직전에 판정 서비스로 확인
    live_window_ = std::max<int>(1, declare_parameter("live_window", 4));
    const double live_hz = declare_parameter("live_hz", 5.0);
    slots_pub_ = create_publisher<std_msgs::msg::String>("/perception/slots", rclcpp::QoS(1).transient_local());
    if (live_hz > 0) {
      live_cb_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
      live_timer_ = create_wall_timer(std::chrono::milliseconds(static_cast<int>(1000 / live_hz)), [this] {live();},
          live_cb_);
    }
    srv_ = create_service<DetectSlots>("detect_slots",
        [this](const std::shared_ptr<DetectSlots::Request> req, std::shared_ptr<DetectSlots::Response> res) {
          detect(req->frames > 0 ? req->frames : 12, *res);
        });
    RCLCPP_INFO(get_logger(), "perception_node 준비 완료 (service /detect_slots)");
  }

private:
  void load_cfg()
  {
    std::lock_guard<std::mutex> lk(cfg_m_);
    groups_.clear();
    try {
      const YAML::Node root = YAML::LoadFile(slots_cfg_);
      for (const auto & kv : root["groups"]) {
        const std::string g = kv.first.as<std::string>();
        GroupCfg c = group_default(g);
        const YAML::Node n = kv.second;
        if (n["mode"]) {c.mode = n["mode"].as<std::string>();}
        if (n["v_max"]) {c.v_max = n["v_max"].as<int>();}
        if (n["inner_ratio"]) {c.inner_ratio = n["inner_ratio"].as<double>();}
        if (n["radius"]) {c.radius = n["radius"].as<int>();}
        if (n["thresh"]) {c.thresh = n["thresh"].as<double>();}
        for (const auto & p : n["centers"]) {
          c.centers.emplace_back(p[0].as<int>(), p[1].as<int>());
        }
        groups_[g] = c;
      }
      RCLCPP_INFO(get_logger(), "칸 설정 %s: 그룹 %zu 개", slots_cfg_.c_str(), groups_.size());
      // 화면(HMI)이 트레이를 탑캠과 같은 배치로 그리게: 칸 중심 픽셀 좌표
      std::ostringstream o;
      o << "{\"size\":[" << (root["size"] ? root["size"][0].as<int>() : 640) << ","
        << (root["size"] ? root["size"][1].as<int>() : 480) << "],\"groups\":{";
      bool first = true;
      for (const auto & [g, c] : groups_) {
        o << (first ? "" : ",") << "\"" << g << "\":{\"radius\":" << c.radius << ",\"centers\":[";
        for (size_t k = 0; k < c.centers.size(); ++k) {
          o << (k ? "," : "") << "[" << c.centers[k].x << "," << c.centers[k].y << "]";
        }
        o << "]}";
        first = false;
      }
      o << "}}";
      std_msgs::msg::String m;
      m.data = o.str();
      layout_pub_->publish(m);
    } catch (const std::exception & e) {
      RCLCPP_WARN(get_logger(), "칸 설정 %s 못 읽음 (%s) → 칸 판정 안 됨. omx_slot_cam.py calib 먼저", slots_cfg_.c_str(),
        e.what());
    }
  }

  void publish()
  {
    for (auto & [name, cam] : cams_) {
      cv::Mat f;
      uint64_t seq = 0;
      if (!cam->frame(f, &seq) || seq == last_seq_[name]) {
        continue;
      }
      last_seq_[name] = seq;
      auto msg = std::make_unique<sensor_msgs::msg::Image>();
      msg->header.stamp = now();
      msg->header.frame_id = name;
      msg->height = f.rows;
      msg->width = f.cols;
      msg->encoding = "bgr8";
      msg->step = static_cast<uint32_t>(f.cols * 3);
      msg->data.assign(f.data, f.data + f.total() * 3);
      pubs_[name]->publish(std::move(msg));
    }
  }

  // 칸별 점수 여러 장 → 중앙값 (np.median 과 같게 짝수면 가운데 둘 평균)
  static std::vector<double> median_scores(const std::vector<std::vector<double>> & all, size_t n_slots)
  {
    std::vector<double> out;
    for (size_t k = 0; k < n_slots; ++k) {
      std::vector<double> v;
      for (const auto & s : all) {
        if (k < s.size()) {v.push_back(s[k]);}
      }
      if (v.empty()) {
        out.push_back(0.0);
        continue;
      }
      std::sort(v.begin(), v.end());
      const size_t m = v.size();
      out.push_back(m % 2 ? v[m / 2] : 0.5 * (v[m / 2 - 1] + v[m / 2]));
    }
    return out;
  }

  // 가짜 칸 판정: ros2 param set 으로 바꾸면 바로 반영 (시험용)
  std::map<std::string, std::vector<bool>> refresh_fake()
  {
    std::map<std::string, std::vector<bool>> o;
    for (const char * g : {"socket", "plug", "product"}) {
      o[g] = get_parameter(std::string("fake_") + g).as_bool_array();
    }
    return o;
  }

  std::map<std::string, GroupCfg> groups()
  {
    std::lock_guard<std::mutex> lk(cfg_m_);
    return groups_;
  }

  // 최신 탑캠 프레임 (seq 가 그대로면 false)
  bool latest_top(cv::Mat & f, uint64_t & seq)
  {
    if (top_sub_) {
      std::lock_guard<std::mutex> lk(top_m_);
      if (cmp_new_) {                    // JPEG 이 더 새것 → 풀어서 씀
        top_ = cv::imdecode(cmp_, cv::IMREAD_COLOR);
        cmp_new_ = false;
      }
      if (top_.empty()) {return false;}
      f = top_.clone();
      seq = top_seq_;
      return true;
    }
    const auto it = cams_.find("top");
    return it != cams_.end() && it->second->frame(f, &seq);
  }

  // 실시간 칸 판정 (화면용): 최근 live_window 장 중앙값. 팔이 트레이 위에 있을 때 값은 mission_node 가 안 씀
  void live()
  {
    std::map<std::string, std::vector<bool>> occ;
    if (fake_) {
      occ = refresh_fake();
    } else {
      cv::Mat f;
      uint64_t seq = 0;
      if (!latest_top(f, seq) || seq == live_seq_) {   // 새 프레임 없음 (정책 실행 중 등) → 그대로
        return;
      }
      live_seq_ = seq;
      const auto gs = groups();
      if (gs.empty()) {return;}
      for (const auto & [g, cfg] : gs) {
        auto & win = live_win_[g];
        win.push_back(scores(f, cfg));
        while (static_cast<int>(win.size()) > live_window_) {win.pop_front();}
        if (static_cast<int>(win.size()) < live_window_) {return;}   // 창이 찰 때까지
        for (double m : median_scores({win.begin(), win.end()}, cfg.centers.size())) {occ[g].push_back(m > cfg.thresh);}
      }
    }
    const auto t = std::chrono::steady_clock::now();
    if (occ == live_occ_ && t - live_pub_t_ < 1s) {
      return;
    }
    live_occ_ = occ;
    live_pub_t_ = t;
    // {"socket":[..],"plug":[..],"product":[..]}
    std::ostringstream o;
    o << "{";
    bool first = true;
    for (const auto & [g, v] : occ) {
      o << (first ? "" : ",") << "\"" << g << "\":[";
      for (size_t k = 0; k < v.size(); ++k) {o << (k ? "," : "") << (v[k] ? "true" : "false");}
      o << "]";
      first = false;
    }
    o << "}";
    std_msgs::msg::String m;
    m.data = o.str();
    slots_pub_->publish(m);
  }

  void detect(int n, DetectSlots::Response & res)
  {
    const auto it = cams_.find("top");
    if (it == cams_.end() && !top_sub_) {
      res.ok = false;
      res.message = "탑캠 없음";
      return;
    }
    if (fake_) {
      auto fo = refresh_fake();
      res.ok = true;
      res.socket = fo["socket"];
      res.plug = fo["plug"];
      res.product = fo["product"];
      res.message = "가짜 판정";
      return;
    }
    if (groups().empty()) {
      load_cfg();
    }
    const auto gs = groups();
    std::vector<cv::Mat> frames;
    if (top_sub_) {                      // 토픽(15 Hz): 새 프레임 n 장 모으기 (약 0.8 s)
      uint64_t last = 0;
      const auto t0 = std::chrono::steady_clock::now();
      while (static_cast<int>(frames.size()) < n && std::chrono::steady_clock::now() - t0 < n * 200ms) {
        {
          cv::Mat f;
          uint64_t seq = 0;
          if (latest_top(f, seq) && seq != last) {
            frames.push_back(f);
            last = seq;
          }
        }
        std::this_thread::sleep_for(20ms);
      }
    } else {
      for (int k = 0; k < n; ++k) {
        cv::Mat f;
        if (it->second->frame(f)) {
          frames.push_back(f);
        }
        std::this_thread::sleep_for(40ms);
      }
    }
    if (frames.empty()) {
      res.ok = false;
      res.message = "탑캠 프레임 없음";
      return;
    }
    std::string summary = "탑캠:";
    for (const auto & [g, cfg] : gs) {
      std::vector<std::vector<double>> all;
      for (const auto & f : frames) {
        all.push_back(scores(f, cfg));
      }
      std::vector<bool> occ;
      std::vector<float> sc;
      for (double med : median_scores(all, cfg.centers.size())) {
        sc.push_back(static_cast<float>(med));
        occ.push_back(med > cfg.thresh);
      }
      summary += " " + g + " ";
      for (bool o : occ) {
        summary += o ? "●" : "○";
      }
      if (g == "socket") {res.socket = occ; res.socket_score = sc;}
      if (g == "plug") {res.plug = occ; res.plug_score = sc;}
      if (g == "product") {res.product = occ; res.product_score = sc;}
    }
    res.ok = true;
    res.message = summary;
    RCLCPP_INFO(get_logger(), "%s", summary.c_str());
  }

  std::string slots_cfg_;
  bool fake_ = false;
  std::map<std::string, std::vector<bool>> fake_occ_;
  std::map<std::string, GroupCfg> groups_;
  std::map<std::string, std::unique_ptr<Cam>> cams_;
  std::map<std::string, rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr> pubs_;
  std::map<std::string, uint64_t> last_seq_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Service<DetectSlots>::SharedPtr srv_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr top_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr layout_pub_;
  std::mutex cfg_m_;                     // groups_ (판정 서비스·실시간 타이머가 같이 씀)
  int live_window_ = 5;
  uint64_t live_seq_ = 0;
  std::map<std::string, std::deque<std::vector<double>>> live_win_;
  std::map<std::string, std::vector<bool>> live_occ_;
  std::chrono::steady_clock::time_point live_pub_t_{};
  rclcpp::CallbackGroup::SharedPtr live_cb_;
  rclcpp::TimerBase::SharedPtr live_timer_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr slots_pub_;
  rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr cmp_sub_;
  std::vector<uint8_t> cmp_;
  bool cmp_new_ = false;
  std::chrono::steady_clock::time_point raw_t_{};
  std::mutex top_m_;
  cv::Mat top_;
  uint64_t top_seq_ = 0;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<PerceptionNode>();
  rclcpp::executors::MultiThreadedExecutor ex;   // 판정(0.5 s) 중에도 영상은 계속
  ex.add_node(node);
  ex.spin();
  rclcpp::shutdown();
  return 0;
}
