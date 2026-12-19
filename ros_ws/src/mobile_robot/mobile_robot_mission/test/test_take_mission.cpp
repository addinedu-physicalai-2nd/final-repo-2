// 오픈암 트레이에서 받기 (TakeMission, 12-19) 시험: 실제 tray_seq.json (pick_slot3 3점, pick_slot1 7점) 로 가짜 팔·정책.
// 확인: 팔·정책 순서 (트레이 위 → 정책 grasp → 최고점 → WAIT_CLEAR → confirm → 1번 칸 나르는 자세 → 거꾸로 넣기),
//       confirm 안 오면 트레이에 도로 놓고 FAILED, 정책 실패면 home, 기다리다 멈추면 1번 칸 정리, decide("take").
#include <gtest/gtest.h>

#include <deque>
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

struct Call { std::string seq, after; bool reverse; Json extra; };

class FakeIO : public mm::MissionIO
{
public:
  Json seqs = tray();
  std::vector<Call> calls;
  std::vector<std::string> says, states, policies;
  std::deque<mm::PolicyResult> policy_results;
  std::deque<std::string> waits{"confirm"};
  double t = 0;

  void set_state(const std::string & s) override {states.push_back(s);}
  void say(const std::string & x) override {says.push_back(x);}
  void log(const std::string &) override {}
  void event(const std::string &, const std::string &) override {}
  std::string arm_state() override {return "idle";}
  bool has_path(const std::string & n) override {return seqs.get(n).is_arr() && !seqs.get(n).arr().empty();}
  std::pair<bool, std::string> arm_run(const std::string & seq, const std::string & after, bool reverse,
    const Json & extra) override
  {
    calls.push_back({seq, after, reverse, extra});
    last_after_ = after;
    return {true, ""};
  }
  std::string arm_wait() override {return last_after_;}
  bool cancelled() override {return cancelled_;}
  std::optional<mm::PolicyResult> run_policy(const std::string & name, const std::string & tool, std::optional<int> slot) override
  {
    policies.push_back(name + ":" + tool + ":" + (slot ? std::to_string(*slot) : "-"));
    if (policy_results.empty()) {return mm::PolicyResult{true, "ok", ""};}
    auto r = policy_results.front();
    policy_results.pop_front();
    return r;
  }
  std::string wait_take(double timeout, double, const std::function<void()> &) override
  {
    std::string w = waits.empty() ? "timeout" : waits.front();
    if (!waits.empty()) {waits.pop_front();}
    if (w == "timeout") {t += timeout;}
    if (w == "cancel") {cancelled_ = true;}
    return w;
  }
  Json path_q(const std::string & n) override
  {
    Json out = Json::array();
    for (const auto & w : seqs.get(n).arr()) {out.push(w.get("q"));}
    return out;
  }
  std::vector<bool> path_slow(const std::string &) override {return {};}
  Json hand_calib() override {return Json();}
  Json arm_pose() override {return Json();}
  Json arm_sense() override {Json s = Json::object(); s.set("grip_pos", 49.5); return s;}
  Json hand_frame() override {return Json();}
  double now() override {return t;}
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

bool has_state(const FakeIO & io, const std::string & s)
{
  return std::find(io.states.begin(), io.states.end(), s) != io.states.end();
}
}  // namespace

TEST(TakeMission, RealTraySeqHasSlot3ThreePoints) {     // 12-18 찍은 오픈암 트레이 경로: home·최고점·트레이 위
  FakeIO io;
  ASSERT_TRUE(io.has_path("pick_slot3"));
  EXPECT_EQ(io.path_q("pick_slot3").size(), 3u);
  EXPECT_EQ(io.path_q("pick_slot1").size(), 7u);
}

TEST(TakeMission, GraspHoldConfirmThenSlot1) {
  FakeIO io;
  mm::TakeMission m(io, "hammer", 3, 1, 120.0);
  EXPECT_EQ(m.run(), "DONE");
  ASSERT_EQ(io.policies, std::vector<std::string>{"grasp:hammer:3"});
  ASSERT_GE(io.calls.size(), 4u);
  EXPECT_EQ(io.calls[0].seq, "pick_slot3");                                  // home → 최고점
  const Call & high = io.calls[io.calls.size() - 3];                          // 쥔 채 최고점(2번 점)
  EXPECT_EQ(high.seq, "pick_slot3");
  EXPECT_EQ(high.extra.get("start").num(), mm::TakeMission::HIGH);
  EXPECT_EQ(high.after, "holding");
  const Call & carry = io.calls[io.calls.size() - 2];                         // 1번 칸 나르는 자세(끝 점)로
  EXPECT_EQ(carry.seq, "pick_slot1");
  EXPECT_EQ(carry.extra.get("start").num(), 7);
  EXPECT_FALSE(carry.reverse);
  const Call & put = io.calls.back();                                         // 거꾸로 = 칸 위 → 열기 → home
  EXPECT_EQ(put.seq, "pick_slot1");
  EXPECT_TRUE(put.reverse);
  EXPECT_EQ(put.after, "idle");
  EXPECT_TRUE(has_state(io, "WAIT_CLEAR"));
  EXPECT_EQ(io.states.back(), "DONE");
  EXPECT_EQ(io.put, std::vector<std::string>{"1:coord"});
}

TEST(TakeMission, NoConfirmPutsBackToTrayAndFails) {
  FakeIO io;
  io.waits = {"timeout"};
  mm::TakeMission m(io, "axe", 3, 1, 120.0);
  EXPECT_EQ(m.run(), "FAILED");
  EXPECT_EQ(io.policies, (std::vector<std::string>{"grasp:axe:3", "place:axe:3"}));   // 쥐었던 자리에 도로
  for (const auto & c : io.calls) {EXPECT_NE(c.seq, "pick_slot1");}          // 1번 칸으로 안 감
  EXPECT_TRUE(has_state(io, "PUT_BACK"));
}

TEST(TakeMission, ShakeWhileWaitingKeepsWaiting) {       // 트레이를 빼며 흔들려 pull·slip 이 와도 confirm 까지 기다림
  FakeIO io;
  io.waits = {"pull", "slip", "confirm"};
  mm::TakeMission m(io, "driver", 3, 1, 120.0);
  EXPECT_EQ(m.run(), "DONE");
}

TEST(TakeMission, PolicyFailGoesHome) {
  FakeIO io;
  io.policy_results = {mm::PolicyResult{false, "timeout", "20초"}};
  mm::TakeMission m(io, "hammer", 3, 1, 120.0);
  EXPECT_EQ(m.run(), "FAILED");
  EXPECT_EQ(io.policies.size(), 1u);                                         // 트레이: 다시 잡지 않음
  EXPECT_TRUE(io.calls.back().reverse);                                      // pick_slot3 거꾸로 = home
  EXPECT_EQ(io.calls.back().seq, "pick_slot3");
  EXPECT_FALSE(has_state(io, "WAIT_CLEAR"));
}

TEST(TakeMission, CancelWhileHoldingRecoversToSlot1) {
  FakeIO io;
  io.waits = {"cancel"};
  mm::TakeMission m(io, "hammer", 3, 1, 120.0);
  EXPECT_EQ(m.run(), "STOPPED");
  EXPECT_EQ(m.pick, "pick_slot1");                                           // "됐어" = 1번 칸에 좌표로
  EXPECT_EQ(m.slot, 1);
  EXPECT_FALSE(m.by_policy);
}

TEST(TakeMission, DecideTake) {
  FakeIO io;
  auto hp = [&](const std::string & n) {return io.has_path(n);};
  auto d = mm::decide(R"({"cmd":"take","tool":"hammer","task_id":"t1"})", "IDLE", false, {}, {1, 2, 3}, hp);
  EXPECT_EQ(d.act, "take");
  EXPECT_EQ(*d.slot, 3);
  EXPECT_EQ(*d.to, 1);
  EXPECT_EQ(d.pick, "pick_slot3");
  auto off = mm::decide(R"({"cmd":"take","tool":"hammer"})", "IDLE", false, {}, {1, 2}, hp);   // 3번 칸 정책 꺼짐
  EXPECT_EQ(off.act, "");
  EXPECT_FALSE(off.say.empty());
  auto busy = mm::decide(R"({"cmd":"take","tool":"hammer"})", "PICK", true, {}, {1, 2, 3}, hp);
  EXPECT_EQ(busy.act, "");
  auto cf = mm::decide(R"({"cmd":"confirm"})", "WAIT_CLEAR", true, {}, {1, 2, 3}, hp);   // 들고 기다리는 중 confirm 을 받음 (12-19 실기에서 빠졌던 것)
  EXPECT_EQ(cf.act, "confirm");
}
