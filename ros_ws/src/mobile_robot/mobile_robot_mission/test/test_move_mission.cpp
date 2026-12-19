// 칸 → 칸 옮기기 (MoveMission, 12-17) 시험: 실제 mobile_robot_arm/config/tray_seq.json 경로로 가짜 팔을 돌림.
// 확인: 팔에 보내는 순서 (pick_slot1 정방향 → pick_slot2 거꾸로), 끝 자세 검사, 빈손 다시 집기, 멈춤 뒤 정리 칸.
#include <gtest/gtest.h>

#include <fstream>
#include <sstream>

#include "mobile_robot_mission/fetch_mission.hpp"
#include "mobile_robot_mission/mission_logic.hpp"

namespace mm = mobile_robot_mission;
using mm::Json;

namespace
{
Json tray()
{
  std::ifstream f(TRAY_SEQ);
  std::stringstream s;
  s << f.rdbuf();
  return Json::parse(s.str());
}

struct Call { std::string seq, after; bool reverse; std::string extra; };

class FakeIO : public mm::MissionIO
{
public:
  Json seqs = tray();
  std::vector<Call> calls;
  std::vector<std::string> says, states;
  std::vector<double> grips{49.5};          // arm_sense 그리퍼 값 (차례로, 끝 값 유지)
  int cancel_at = -1;                       // 몇 번째 팔 명령 뒤 "멈춰"
  std::string arm = "idle";

  void set_state(const std::string & s) override {states.push_back(s);}
  void say(const std::string & t) override {says.push_back(t);}
  void log(const std::string &) override {}
  void event(const std::string &, const std::string &) override {}
  std::string arm_state() override {return arm;}
  bool has_path(const std::string & n) override {return seqs.get(n).is_arr() && !seqs.get(n).arr().empty();}
  std::pair<bool, std::string> arm_run(const std::string & seq, const std::string & after, bool reverse,
    const Json & extra) override
  {
    calls.push_back({seq, after, reverse, extra.dump()});
    last_after_ = after;
    return {true, ""};
  }
  std::string arm_wait() override
  {
    if (cancel_at >= 0 && static_cast<int>(calls.size()) >= cancel_at) {
      cancelled_ = true;
      return "stopped";
    }
    return last_after_;
  }
  bool cancelled() override {return cancelled_;}
  std::optional<mm::PolicyResult> run_policy(const std::string &, const std::string &, std::optional<int>) override
  {
    return std::nullopt;
  }
  std::string wait_take(double, double, const std::function<void()> &) override {return "timeout";}
  Json path_q(const std::string & n) override
  {
    Json out = Json::array();
    for (const auto & w : seqs.get(n).arr()) {out.push(w.get("q"));}
    return out;
  }
  std::vector<bool> path_slow(const std::string &) override {return {};}
  Json hand_calib() override {return Json();}
  Json arm_pose() override {return Json();}
  Json arm_sense() override
  {
    Json s = Json::object();
    const double g = grips.size() > 1 ? grips.front() : grips.back();
    if (grips.size() > 1) {grips.erase(grips.begin());}
    s.set("grip_pos", g);
    return s;
  }
  Json hand_frame() override {return Json();}
  double now() override {return 0;}
  void sleep(double) override {}
  bool hand_camera_ok() override {return true;}
  bool hand_camera_paused() override {return false;}
  bool front_sees_person() override {return false;}
  std::optional<double> person_dist() override {return std::nullopt;}
  std::pair<bool, std::string> drive_to(double) override {return {true, ""};}
  bool turn(double) override {return true;}
  bool follow_off() override {return true;}
  void record(const std::string &) override {}
  void mission_record(const Json &) override {}
  Json slot_put(int) override {return Json();}
  void set_slot_put(int s, const std::string & how) override {put.push_back(std::to_string(s) + ":" + how);}
  bool use_pull() const override {return false;}
  double dist_tol() const override {return 0.08;}
  double dist_max_move() const override {return 0.4;}
  double last_drive_yaw() const override {return 0;}
  std::string last_said() const override {return says.empty() ? "" : says.back();}
  std::string strftime(const char *) override {return "00:00:00";}
  std::vector<std::string> put;

private:
  std::string last_after_;
  bool cancelled_ = false;
};
}  // namespace

TEST(MoveMission, RealTraySeqEndPosesMatch) {      // pick_slot1·2 의 끝 점이 같은 '나르는 자세' (12-17 확인)
  FakeIO io;
  auto gap = mm::end_pose_gap(io.path_q("pick_slot1"), io.path_q("pick_slot2"));
  ASSERT_TRUE(gap.has_value());
  EXPECT_LE(*gap, mm::MoveMission::SAME_POSE_DEG);
}

TEST(MoveMission, Slot1ToSlot2ByCoords) {
  FakeIO io;
  mm::MoveMission m(io, "axe", 1, 2);
  EXPECT_EQ(m.run(), "DONE");
  ASSERT_EQ(io.calls.size(), 2u);
  EXPECT_EQ(io.calls[0].seq, "pick_slot1");        // 쥐고 끝 자세까지 (힘 유지)
  EXPECT_FALSE(io.calls[0].reverse);
  EXPECT_EQ(io.calls[0].after, "holding");
  EXPECT_EQ(io.calls[1].seq, "pick_slot2");        // 거꾸로 = 칸 위 → 열기 → home
  EXPECT_TRUE(io.calls[1].reverse);
  EXPECT_EQ(io.calls[1].after, "idle");
  EXPECT_EQ(io.put, std::vector<std::string>{"2:coord"});
  EXPECT_EQ(io.states.back(), "DONE");
  EXPECT_EQ(io.says.back(), "도끼를 2번 칸에 옮겼어요.");
}

TEST(MoveMission, EmptyGripRetriesThenFails) {
  FakeIO io;
  io.grips = {47.0, 47.0};                           // 두 번 다 빈손
  mm::MoveMission m(io, "axe", 1, 2);
  EXPECT_EQ(m.run(), "FAILED");
  for (const auto & c : io.calls) {EXPECT_NE(c.seq, "pick_slot2");}   // 빈손이면 2번 칸으로 안 감
}

TEST(MoveMission, RefusesWhenEndPosesDiffer) {
  FakeIO io;
  Json p2 = io.seqs.get("pick_slot2");
  Json last = p2.arr().back();
  Json q = last.get("q");
  q.set("shoulder_pan", q.get("shoulder_pan").num() + 15.0);
  last.set("q", q);
  p2.arr().back() = last;
  io.seqs.set("pick_slot2", p2);
  mm::MoveMission m(io, "axe", 1, 2);
  EXPECT_EQ(m.run(), "FAILED");
  EXPECT_TRUE(io.calls.empty());                     // 팔을 움직이지 않음
}

TEST(MoveMission, RefusesArmBusyAndSameSlot) {
  FakeIO io;
  io.arm = "supporting";
  EXPECT_EQ(mm::MoveMission(io, "axe", 1, 2).run(), "FAILED");
  FakeIO io2;
  EXPECT_EQ(mm::MoveMission(io2, "axe", 2, 2).run(), "FAILED");
  EXPECT_TRUE(io.calls.empty());
  EXPECT_TRUE(io2.calls.empty());
}

TEST(MoveMission, StopWhilePlacingKeepsSlot2ForRecover) {
  FakeIO io;
  io.cancel_at = 2;                                  // 넣는 중 "멈춰"
  mm::MoveMission m(io, "axe", 1, 2);
  EXPECT_EQ(m.run(), "STOPPED");
  EXPECT_TRUE(m.placing);
  EXPECT_EQ(m.pick, "pick_slot2");                   // "됐어" → 2번 칸에 넣기 (recover 가 pick 을 거꾸로)
  EXPECT_EQ(*m.slot, 2);
  FakeIO io2;
  io2.cancel_at = 1;                                 // 집는 중 "멈춰" → 1번 칸으로 되돌림
  mm::MoveMission m2(io2, "axe", 1, 2);
  EXPECT_EQ(m2.run(), "STOPPED");
  EXPECT_FALSE(m2.placing);
  EXPECT_EQ(m2.pick, "pick_slot1");
}

TEST(MoveMission, DecideMoveCommand) {
  auto has = [](const std::string & n) {return n == "pick_slot1" || n == "pick_slot2";};
  auto d = mm::decide(R"({"cmd":"move","tool":"axe","from":1,"to":2,"task_id":"t1"})", "IDLE", false, {"", ""}, {1}, has);
  EXPECT_EQ(d.act, "move");
  EXPECT_EQ(*d.slot, 1);
  EXPECT_EQ(*d.to, 2);
  EXPECT_TRUE(d.policy);                             // 1번 칸 정책이 켜져 있으면 정책으로 쥠
  EXPECT_EQ(mm::decide(R"({"cmd":"move","from":1,"to":3})", "IDLE", false, {}, {}, has).act, "");
  EXPECT_EQ(mm::decide(R"({"cmd":"move"})", "PICK", true, {}, {}, has).act, "");
}
