// JobManager 시험 (ROS 없음): colcon test --packages-select main_service
#include "main_service/job_manager.hpp"
#include "main_service/json.hpp"

#include <gtest/gtest.h>

#include <string>
#include <vector>

using namespace main_service;

namespace
{
struct Rig
{
  std::vector<Cmd> sent;
  std::vector<std::string> logs;
  JobManager jm;
  explicit Rig(JobConfig cfg = {})
  : jm(cfg, [this](const Cmd & c) {sent.push_back(c);}, [this](const std::string & s) {logs.push_back(s);})
  {
  }
  const Cmd & last() const {return sent.back();}
  void reply(int state, double t = 0.0, const std::string & msg = "")
  {
    Event e;
    e.task_id = last().task_id;
    e.module_id = last().module_id;
    e.state = state;
    e.message = msg;
    jm.on_event(e, t);
  }
  void ok(double t = 0.0)    // 지금 단계: ACCEPTED → SUCCEEDED
  {
    reply(ACCEPTED, t);
    reply(SUCCEEDED, t);
  }
  void ok_cmd(const Cmd c, double t = 0.0)   // 특정 명령 (동시 단계용)
  {
    for (int st : {ACCEPTED, SUCCEEDED}) {
      Event e;
      e.task_id = c.task_id;
      e.module_id = c.module_id;
      e.state = st;
      jm.on_event(e, t);
    }
  }
  void ok_last(size_t n, double t = 0.0)     // 마지막 n 개 명령 (같은 줄)
  {
    const std::vector<Cmd> group(sent.end() - static_cast<long>(n), sent.end());
    for (const auto & c : group) {
      ok_cmd(c, t);
    }
  }
  void ev(const Cmd & c, int state, const std::string & stage = "", const std::string & msg = "", double t = 0.0)
  {
    Event e;
    e.task_id = c.task_id;
    e.module_id = c.module_id;
    e.state = state;
    e.stage = stage;
    e.message = msg;
    jm.on_event(e, t);
  }
  std::string types(size_t n) const          // 마지막 n 개 "module type, ..."
  {
    std::string s;
    for (size_t i = sent.size() - n; i < sent.size(); ++i) {
      s += (s.empty() ? "" : ", ") + sent[i].module_id + " " + sent[i].type;
    }
    return s;
  }
};

Intent say(const std::string & action, const std::string & tool = "", int count = 0)
{
  Intent in;
  in.module = "mobile";
  in.action = action;
  in.tool = tool;
  in.count = count;
  in.text = action;
  in.station_id = "ws1";
  in.utterance_id = "u-1";
  return in;
}
}  // namespace

TEST(JobManager, ProductFlow)
{
  Rig r;
  const std::string id = r.jm.submit(say("fetch_product", "", 2), 0);
  ASSERT_FALSE(id.empty());
  ASSERT_EQ(r.sent.size(), 1u);
  EXPECT_EQ(r.last().module_id, "mobile");
  EXPECT_EQ(r.last().type, "go_area");
  EXPECT_EQ(r.last().area, "assembly");
  EXPECT_EQ(r.last().station_id, "ws1");
  EXPECT_EQ(r.last().utterance_id, "u-1");
  r.ok();                                          // 도킹 완료
  EXPECT_EQ(r.last().module_id, "assembly");
  EXPECT_EQ(r.last().type, "deliver");
  EXPECT_EQ(r.last().count, 2);
  r.ok();                                          // 적재 완료
  EXPECT_EQ(r.last().module_id, "mobile");
  EXPECT_EQ(r.last().type, "come_to_person");
  r.ok();
  EXPECT_EQ(r.jm.job(id)->status, JobStatus::Succeeded);
  EXPECT_EQ(r.jm.current(), nullptr);
  EXPECT_EQ(r.sent.size(), 3u);
}

TEST(JobManager, ProductToWorkspace)
{
  Rig r;
  Intent in = say("fetch_product", "", 3);
  in.area = "workspace";                           // "핑키야, 부품 세 개 작업장으로 갖다줘"
  const std::string id = r.jm.submit(in, 0);
  EXPECT_EQ(r.last().type, "go_area");
  EXPECT_EQ(r.last().area, "assembly");
  r.ok();
  EXPECT_EQ(r.last().type, "deliver");
  EXPECT_EQ(r.last().count, 3);
  r.ok();
  EXPECT_EQ(r.last().module_id, "mobile");         // 사람에게가 아니라 작업장으로
  EXPECT_EQ(r.last().type, "go_area");
  EXPECT_EQ(r.last().area, "workspace");
  r.ok();
  EXPECT_EQ(r.jm.job(id)->status, JobStatus::Succeeded);

  Rig r2;                                          // 갈 수 없는 구역이면 말한 사람에게
  Intent bad = say("fetch_product", "", 1);
  bad.area = "assembly";
  r2.jm.submit(bad, 0);
  r2.ok();
  r2.ok();
  EXPECT_EQ(r2.last().type, "come_to_person");
}

TEST(JobManager, CountDefaultsToOneAndClamps)
{
  Rig r;
  r.jm.submit(say("fetch_product"), 0);
  r.ok();
  EXPECT_EQ(r.last().count, 1);
  Rig r2;
  r2.jm.submit(say("fetch_product", "", 99), 0);
  r2.ok();
  EXPECT_EQ(r2.last().count, 10);
}

TEST(JobManager, QueueRunsOneAtATime)
{
  Rig r;
  const std::string a = r.jm.submit(say("fetch_product", "", 1), 0);
  const std::string b = r.jm.submit(say("come"), 0);
  EXPECT_EQ(r.sent.size(), 1u);
  EXPECT_EQ(r.jm.queued(), 1u);
  r.ok();
  r.ok();
  r.ok();
  EXPECT_EQ(r.jm.job(a)->status, JobStatus::Succeeded);
  EXPECT_EQ(r.jm.job(b)->status, JobStatus::Running);
  EXPECT_EQ(r.last().type, "come_to_person");
}

TEST(JobManager, FailureEndsJobAndStartsNext)
{
  Rig r;
  const std::string a = r.jm.submit(say("fetch_product", "", 2), 0);
  const std::string b = r.jm.submit(say("home"), 0);
  r.ok();
  r.reply(ACCEPTED);
  r.reply(FAILED, 0, "완성품 없음");
  EXPECT_EQ(r.jm.job(a)->status, JobStatus::Failed);
  EXPECT_NE(r.jm.job(a)->message.find("완성품 없음"), std::string::npos);
  EXPECT_EQ(r.jm.job(b)->status, JobStatus::Running);
  EXPECT_EQ(r.last().type, "arm_home");
}

TEST(JobManager, RejectedFails)
{
  Rig r;
  const std::string a = r.jm.submit(say("fetch_product"), 0);
  r.ok();
  r.reply(REJECTED, 0, "모르는 type deliver");
  EXPECT_EQ(r.jm.job(a)->status, JobStatus::Failed);
}

TEST(JobManager, ResendSameTaskIdUntilAccepted)
{
  Rig r;
  const std::string a = r.jm.submit(say("come"), 0);
  const std::string tid = r.last().task_id;
  r.jm.tick(0.5);
  EXPECT_EQ(r.sent.size(), 1u);
  r.jm.tick(1.1);
  ASSERT_EQ(r.sent.size(), 2u);
  EXPECT_EQ(r.last().task_id, tid);
  r.reply(ACCEPTED, 1.2);
  r.jm.tick(5.0);
  EXPECT_EQ(r.sent.size(), 2u);                    // ACCEPTED 뒤로는 안 보냄
  EXPECT_EQ(r.jm.job(a)->status, JobStatus::Running);
}

TEST(JobManager, NoAnswerFails)
{
  Rig r;
  const std::string a = r.jm.submit(say("come"), 0);
  for (int k = 1; k <= 10; ++k) {
    r.jm.tick(1.01 * k);
  }
  EXPECT_EQ(r.sent.size(), 5u);
  EXPECT_EQ(r.jm.job(a)->status, JobStatus::Failed);
}

TEST(JobManager, StopCancelsCurrentAndQueued)
{
  Rig r;
  const std::string a = r.jm.submit(say("fetch_product", "", 1), 0);
  const std::string b = r.jm.submit(say("come"), 0);
  r.ok();                                          // 지금 assembly deliver
  const std::string target = r.last().task_id;
  r.jm.submit(say("stop"), 0);
  EXPECT_EQ(r.last().type, "cancel");
  EXPECT_EQ(r.last().module_id, "assembly");
  EXPECT_EQ(r.last().target_task_id, target);
  EXPECT_EQ(r.jm.job(a)->status, JobStatus::Canceled);
  EXPECT_EQ(r.jm.job(b)->status, JobStatus::Canceled);
  EXPECT_EQ(r.jm.current(), nullptr);
}

TEST(JobManager, DoneSentRightAwayEvenWhileBusy)
{
  Rig r;
  r.jm.submit(say("support"), 0);
  EXPECT_EQ(r.last().type, "support_tray");
  r.jm.submit(say("done"), 0);
  EXPECT_EQ(r.last().type, "confirm");
  EXPECT_EQ(r.sent.size(), 2u);
}

TEST(JobManager, IgnoresUnknownAndIncomplete)
{
  Rig r;
  EXPECT_EQ(r.jm.submit(say("unknown"), 0), "");
  EXPECT_EQ(r.jm.submit(say("fetch"), 0), "");      // 공구 없음
  EXPECT_EQ(r.jm.submit(say("go"), 0), "");         // 장소 없음
  Intent x = say("assemble", "", 2);               // 모바일은 조립 안 함
  EXPECT_EQ(r.jm.submit(x, 0), "");
  EXPECT_TRUE(r.sent.empty());
}

TEST(JobManager, StaleEventsIgnored)
{
  Rig r;
  r.jm.submit(say("come"), 0);
  Event e;
  e.task_id = "other";
  e.state = SUCCEEDED;
  r.jm.on_event(e, 0);
  EXPECT_NE(r.jm.current(), nullptr);
}

TEST(JobManager, TimeoutAfterAccepted)
{
  Rig r;
  const std::string a = r.jm.submit(say("come"), 0);
  const std::string tid = r.last().task_id;
  r.reply(ACCEPTED, 0.1);
  r.jm.tick(60);
  EXPECT_EQ(r.jm.job(a)->status, JobStatus::Running);
  r.jm.tick(121);                                  // come_to_person 제한 120 s
  EXPECT_EQ(r.jm.job(a)->status, JobStatus::Failed);
  EXPECT_NE(r.jm.job(a)->message.find("시간 초과"), std::string::npos);
  EXPECT_EQ(r.last().type, "cancel");              // 모듈에도 그만하라고 보냄
  EXPECT_EQ(r.last().target_task_id, tid);
}

TEST(JobManager, TimeoutFreesQueue)
{
  Rig r;
  r.jm.submit(say("come"), 0);
  const std::string b = r.jm.submit(say("home"), 0);
  r.reply(ACCEPTED, 0);
  r.jm.tick(121);
  EXPECT_EQ(r.jm.job(b)->status, JobStatus::Running);   // 막혀 있던 다음 작업이 시작됨
  EXPECT_EQ(r.last().type, "arm_home");
}

TEST(JobManager, NoTimeoutForHumanEndedSteps)
{
  Rig r;
  const std::string a = r.jm.submit(say("support"), 0);
  r.reply(ACCEPTED, 0);
  r.jm.tick(10000);
  EXPECT_EQ(r.jm.job(a)->status, JobStatus::Running);
}

TEST(JobManager, ModuleSilenceFails)
{
  Rig r;
  r.jm.on_module_state("mobile", 1, "", "", 0);
  const std::string a = r.jm.submit(say("come"), 0);
  r.reply(ACCEPTED, 0);
  r.jm.on_module_state("mobile", 1, r.last().task_id, "", 1);
  r.jm.tick(4);
  EXPECT_EQ(r.jm.job(a)->status, JobStatus::Running);
  r.jm.tick(6.5);                                  // 마지막 상태 1 s → 5 s 넘게 안 옴
  EXPECT_EQ(r.jm.job(a)->status, JobStatus::Failed);
  EXPECT_NE(r.jm.job(a)->message.find("안 옴"), std::string::npos);
}

TEST(JobManager, ModuleNeverSeenUsesTimeoutOnly)
{
  Rig r;                                           // 상태를 아직 안 보내는 모듈 → 끊김 판단 안 함
  const std::string a = r.jm.submit(say("come"), 0);
  r.reply(ACCEPTED, 0);
  r.jm.tick(30);
  EXPECT_EQ(r.jm.job(a)->status, JobStatus::Running);
}

TEST(JobManager, ModuleErrorFails)
{
  Rig r;
  r.jm.on_module_state("assembly", 3, "", "옛날 오류", 0);
  r.jm.submit(say("fetch_product", "", 1), 1);
  r.ok(1);
  const std::string id = r.jm.current()->id;
  r.reply(ACCEPTED, 2);
  r.jm.tick(2.5);                                  // 보내기 전에 받은 오류는 안 봄
  EXPECT_EQ(r.jm.job(id)->status, JobStatus::Running);
  r.jm.on_module_state("assembly", 3, "", "그리퍼 오류", 3);
  r.jm.tick(3.1);
  EXPECT_EQ(r.jm.job(id)->status, JobStatus::Failed);
  EXPECT_NE(r.jm.job(id)->message.find("그리퍼 오류"), std::string::npos);
}

TEST(JobManager, PausedStopsTheClock)
{
  Rig r;
  r.jm.submit(say("fetch_product", "", 1), 0);
  r.ok(0);                                         // assembly deliver (제한 180 s)
  const std::string id = r.jm.current()->id;
  r.reply(ACCEPTED, 0);
  for (int t = 0; t <= 300; ++t) {                 // 300 s 동안 사람 확인 대기 (PAUSED)
    r.jm.on_module_state("assembly", 4, r.last().task_id, "사람 확인", t);
    r.jm.tick(t);
  }
  EXPECT_EQ(r.jm.job(id)->status, JobStatus::Running);
  for (int t = 301; t <= 400; ++t) {
    r.jm.on_module_state("assembly", 1, r.last().task_id, "", t);
    r.jm.tick(t);
  }
  EXPECT_EQ(r.jm.job(id)->status, JobStatus::Running);   // 다시 센 시간 100 s < 180 s
  for (int t = 401; t <= 500; ++t) {
    r.jm.on_module_state("assembly", 1, r.last().task_id, "", t);
    r.jm.tick(t);
  }
  EXPECT_EQ(r.jm.job(id)->status, JobStatus::Failed);
}

TEST(JobManager, StoreUpdatesLedger)             // 2번 칸을 말해도 주슬롯에 (보조슬롯은 반납용)
{
  Rig r;
  Intent in = say("store", "driver");
  in.slot = 2;
  r.jm.submit(in, 0);
  EXPECT_EQ(r.last().type, "store_tool");
  EXPECT_EQ(r.last().slot, 1);
  r.ok();
  EXPECT_EQ(r.jm.slots()[0], "driver");
  EXPECT_EQ(r.jm.slots()[1], "");
  r.jm.submit(say("fetch", "driver"), 1);          // 넣어 둔 걸 다시 달라 → 오픈암 안 거침, 사람에게 와서 들어 줌
  EXPECT_EQ(r.last().type, "come_to_person");
  r.ok();
  EXPECT_EQ(r.last().type, "fetch_tool");
  EXPECT_EQ(r.last().slot, 1);
}

TEST(JobManager, FetchToolEmptyMobile)          // 빈 모바일: 오픈암 집기 ∥ 모바일 도킹 → OMX 가 주슬롯 → 트레이 원위치 ∥ 작업장
{
  Rig r;
  const std::string id = r.jm.submit(say("fetch", "hammer"), 0);
  ASSERT_EQ(r.sent.size(), 2u);                    // 동시에 두 명령
  EXPECT_EQ(r.types(2), "openarm pick_tool, mobile go_area");
  EXPECT_EQ(r.sent[0].tool, "hammer");
  EXPECT_EQ(r.sent[1].area, "openarm");
  r.ok_cmd(r.sent[1]);                             // 모바일 먼저 도착 → 오픈암을 기다림
  EXPECT_EQ(r.sent.size(), 2u);
  r.ok_cmd(r.sent[0]);
  EXPECT_EQ(r.types(1), "mobile take_from_tray");
  EXPECT_EQ(r.last().slot, 1);                     // 주슬롯
  const Cmd take = r.last();
  r.ev(take, ACCEPTED);
  r.ev(take, RUNNING, "집기", "PICK");
  EXPECT_EQ(r.sent.size(), 3u);                    // 아직 트레이 치우기 안 보냄
  r.ev(take, RUNNING, "공구 들고 트레이 치우길 기다림", "WAIT_CLEAR");
  EXPECT_EQ(r.types(1), "openarm tray_home");      // 들고 기다리면 트레이 치우기
  r.ev(take, RUNNING, "공구 들고 트레이 치우길 기다림", "WAIT_CLEAR");
  EXPECT_EQ(r.sent.size(), 4u);                    // 한 번만
  r.ok();
  EXPECT_EQ(r.types(1), "mobile confirm");         // 트레이 치움 끝 → 모바일 confirm
  r.ok();                                          // (confirm 은 큐 밖 명령)
  EXPECT_EQ(r.sent.size(), 5u);                    // 모바일이 넣을 때까지 다음 줄 안 감
  r.ok_cmd(take);
  EXPECT_EQ(r.jm.slots()[0], "hammer");
  EXPECT_EQ(r.types(1), "mobile come_to_person");  // 구역을 안 말하면 사람에게
  r.ok();
  EXPECT_EQ(r.types(1), "mobile fetch_tool");       // 사람 앞에서 주슬롯 공구를 들어 줌
  EXPECT_EQ(r.last().tool, "hammer");
  EXPECT_EQ(r.last().slot, 1);
  r.ok();
  EXPECT_EQ(r.jm.job(id)->status, JobStatus::Succeeded);
  EXPECT_EQ(r.jm.mobile_at(), "person");
  EXPECT_EQ(r.jm.slots()[0], "");                  // 사람이 받아 감
  EXPECT_EQ(r.jm.job(id)->plan.size(), 4u);
}

TEST(JobManager, FetchToolToWorkspace)          // "망치 작업장으로 가져와": 작업장까지만, 들어 주기 없음
{
  Rig r;
  Intent in = say("fetch", "hammer");
  in.area = "workspace";
  const std::string id = r.jm.submit(in, 0);
  r.ok_last(2);
  r.ok();                                          // 기다림 없이 끝남 (WAIT_CLEAR 못 받음) → 트레이는 그래도 치움
  EXPECT_EQ(r.types(1), "openarm tray_home");
  r.ok();
  EXPECT_EQ(r.types(1), "mobile go_area");         // 이미 넣었으니 confirm 은 안 보냄
  EXPECT_EQ(r.last().area, "workspace");
  r.ok();
  EXPECT_EQ(r.jm.job(id)->status, JobStatus::Succeeded);
  EXPECT_EQ(r.jm.slots()[0], "hammer");
  EXPECT_EQ(r.jm.mobile_at(), "workspace");
  r.jm.submit(say("come"), 1);                     // 그 상태에서 이리 와 = 사람에게 오기만
  EXPECT_EQ(r.types(1), "mobile come_to_person");
}

TEST(JobManager, FetchToolLoadedComesAndHands)  // 실려 있고 구역 안 말함: 사람에게 와서 들어 줌, 이미 사람 앞이면 들어 주기만
{
  JobConfig cfg;
  cfg.slots_init = {"hammer", ""};
  Rig r(cfg);
  r.jm.submit(say("fetch", "hammer"), 0);
  EXPECT_EQ(r.types(1), "mobile come_to_person");
  r.ok();
  EXPECT_EQ(r.types(1), "mobile fetch_tool");
  r.ok();
  r.jm.on_slots({"driver", ""}, true, 1);
  r.jm.submit(say("fetch", "driver"), 1);
  EXPECT_EQ(r.types(1), "mobile fetch_tool");      // 이미 사람 앞
}

TEST(JobManager, AskLoadAnswersOnMobileSpeaker) // "지금 모바일에 뭐 실려 있어" → 큐 안 거치고 대답만
{
  JobConfig cfg;
  cfg.slots_init = {"axe", ""};
  Rig r(cfg);
  std::vector<std::string> said;
  r.jm.set_say([&](const std::string & t) {said.push_back(t);});
  EXPECT_EQ(r.jm.submit(say("ask_load"), 0), "");
  EXPECT_TRUE(r.sent.empty());
  ASSERT_EQ(said.size(), 1u);
  EXPECT_EQ(said[0], "가운데 칸에 도끼가 실려 있어요");
  r.jm.on_slots({"", ""}, true, 1);
  r.jm.submit(say("ask_load"), 1);
  EXPECT_EQ(said[1], "지금은 아무 공구도 안 실려 있어요");
  r.jm.on_slots({"hammer", "?"}, true, 2);
  r.jm.submit(say("ask_load"), 2);
  EXPECT_EQ(said[2], "가운데 칸에 망치, 바깥 칸에 무슨 공구인지 모르는 것이 실려 있어요");
}

TEST(JobManager, FetchToolReturnsOtherFirst)    // 도끼가 주슬롯에 있는데 망치: 도킹 → 보조로 옮김 → 오른팔이 걸기 → 망치 가져오기
{
  JobConfig cfg;
  cfg.slots_init = {"axe", ""};
  Rig r(cfg);
  const std::string id = r.jm.submit(say("fetch", "hammer"), 0);
  EXPECT_EQ(r.types(1), "mobile go_area");
  EXPECT_EQ(r.last().area, "openarm");
  r.ok();
  EXPECT_EQ(r.types(1), "mobile move_to_aux");
  EXPECT_EQ(r.last().tool, "axe");
  r.ok();
  EXPECT_EQ(r.jm.slots()[0], "");
  EXPECT_EQ(r.jm.slots()[1], "axe");
  EXPECT_EQ(r.types(1), "openarm hang_tool");
  EXPECT_EQ(r.last().tool, "axe");
  EXPECT_EQ(r.last().slot, 2);
  r.ok();
  EXPECT_EQ(r.jm.slots()[1], "");
  EXPECT_EQ(r.types(1), "openarm pick_tool");      // 이미 도킹돼 있으니 모바일 이동 없음
  r.ok();
  EXPECT_EQ(r.types(1), "mobile take_from_tray");
  r.ok();
  r.ok();                                          // tray_home
  EXPECT_EQ(r.jm.slots()[0], "hammer");
  r.ok();                                          // come_to_person
  EXPECT_EQ(r.types(1), "mobile fetch_tool");
  r.ok();
  EXPECT_EQ(r.jm.job(id)->status, JobStatus::Succeeded);
}

TEST(JobManager, FetchToolAuxNeedsNoMove)       // 보조슬롯에 있는 공구는 옮기지 않고 바로 걸기
{
  JobConfig cfg;
  cfg.slots_init = {"", "driver"};
  Rig r(cfg);
  r.jm.submit(say("fetch", "axe"), 0);
  r.ok();                                          // 도킹
  EXPECT_EQ(r.types(1), "openarm hang_tool");
  EXPECT_EQ(r.last().tool, "driver");
}

TEST(JobManager, FetchToolAlreadyLoaded)        // 실려 있으면 오픈암 안 거치고 말한 구역으로
{
  JobConfig cfg;
  cfg.slots_init = {"hammer", ""};
  Rig r(cfg);
  Intent in = say("fetch", "hammer");
  in.area = "workspace";
  const std::string id = r.jm.submit(in, 0);
  ASSERT_EQ(r.sent.size(), 1u);
  EXPECT_EQ(r.types(1), "mobile go_area");
  EXPECT_EQ(r.last().area, "workspace");
  r.ok();
  EXPECT_EQ(r.jm.job(id)->status, JobStatus::Succeeded);
}

TEST(JobManager, ReturnOnly)                     // 반납만: 끝나면 오픈암 앞(홈)에 있음
{
  JobConfig cfg;
  cfg.slots_init = {"axe", ""};
  Rig r(cfg);
  const std::string id = r.jm.submit(say("return"), 0);
  EXPECT_EQ(id, "TR1");
  r.ok();
  r.ok();
  EXPECT_EQ(r.types(1), "openarm hang_tool");
  r.ok();
  EXPECT_EQ(r.jm.job(id)->status, JobStatus::Succeeded);
  EXPECT_EQ(r.jm.mobile_at(), "openarm");
  EXPECT_EQ(r.jm.slots()[0], "");
  EXPECT_EQ(r.jm.slots()[1], "");
  const std::string again = r.jm.submit(say("return"), 1);   // 실린 게 없음
  EXPECT_EQ(r.jm.job(again)->status, JobStatus::Failed);
}

TEST(JobManager, UnknownToolInSlotFails)        // "?" (무슨 공구인지 모름) 는 걸 수 없음
{
  JobConfig cfg;
  cfg.slots_init = {"?", ""};
  Rig r(cfg);
  const std::string id = r.jm.submit(say("fetch", "hammer"), 0);
  EXPECT_TRUE(r.sent.empty());
  EXPECT_EQ(r.jm.job(id)->status, JobStatus::Failed);
}

TEST(JobManager, ParallelFailureCancelsOther)   // 동시 단계 중 하나 실패 → 다른 하나에 cancel
{
  Rig r;
  const std::string id = r.jm.submit(say("fetch", "hammer"), 0);
  const Cmd pick = r.sent[0];
  const Cmd go = r.sent[1];
  Event e;
  e.task_id = pick.task_id;
  e.module_id = "openarm";
  e.state = FAILED;
  r.jm.on_event(e, 1);
  EXPECT_EQ(r.jm.job(id)->status, JobStatus::Failed);
  EXPECT_EQ(r.last().type, "cancel");
  EXPECT_EQ(r.last().target_task_id, go.task_id);
  EXPECT_EQ(r.jm.job(id)->plan[0].status, 3);
}

TEST(JobManager, ParallelResendOnlyUnanswered)  // ACCEPTED 안 온 쪽만 다시 보냄
{
  Rig r;
  r.jm.submit(say("fetch", "hammer"), 0);
  Event e;
  e.task_id = r.sent[1].task_id;
  e.module_id = "mobile";
  e.state = ACCEPTED;
  r.jm.on_event(e, 0.1);
  r.jm.tick(0.0);
  r.jm.tick(1.5);
  ASSERT_EQ(r.sent.size(), 3u);
  EXPECT_EQ(r.last().type, "pick_tool");
  EXPECT_EQ(r.last().task_id, r.sent[0].task_id);
}

TEST(Json, ParsesPythonDumps)
{
  const std::string js =
    "{\"utterance_id\": \"u-1\", \"text\": \"\\ud551\\ud0a4\\uc57c \\\"\\ubd80\\ud488\\\"\", \"slot\": -1, "
    "\"count\": 2, \"tool\": \"\", \"area\": null}";
  EXPECT_EQ(json_str(js, "utterance_id"), "u-1");
  EXPECT_EQ(json_str(js, "text"), "핑키야 \"부품\"");
  EXPECT_EQ(json_num(js, "slot", 0), -1);
  EXPECT_EQ(json_num(js, "count", 0), 2);
  EXPECT_EQ(json_str(js, "area", "x"), "x");
  EXPECT_EQ(json_str(js, "missing", "d"), "d");
  EXPECT_EQ(json_esc("a\"b\n"), "\"a\\\"b\\n\"");
}

TEST(JobManager, JobIdAndTaskId)                  // job_id: 종류 + 번호 (단계 다 같음), task_id: 명령마다 새 번호
{
  JobConfig cfg;
  cfg.id_prefix = "c-";
  Rig r(cfg);
  EXPECT_EQ(r.jm.submit(say("fetch_product", "", 2), 0), "D1");
  EXPECT_EQ(r.last().job_id, "D1");
  EXPECT_EQ(r.last().task_id, "c-1");
  EXPECT_EQ(r.jm.submit(say("support"), 0), "H1");          // 큐에 쌓임 (아직 안 보냄)
  EXPECT_EQ(r.jm.submit(say("fetch_product", "", 1), 0), "D2");
  r.ok();
  EXPECT_EQ(r.last().type, "deliver");
  EXPECT_EQ(r.last().job_id, "D1");
  EXPECT_EQ(r.last().task_id, "c-2");
  r.ok();
  EXPECT_EQ(r.last().job_id, "D1");
  EXPECT_EQ(r.last().task_id, "c-3");
  r.ok();
  EXPECT_EQ(r.last().job_id, "H1");                       // 다음 작업
  EXPECT_EQ(r.last().task_id, "c-4");
  EXPECT_EQ(r.jm.submit(say("done"), 0), "c-5");          // 됐어: 새 task_id, job_id 는 지금 작업
  EXPECT_EQ(r.last().type, "confirm");
  EXPECT_EQ(r.last().job_id, "H1");
  r.jm.submit(say("stop"), 0);                            // 멈춰: 취소도 새 task_id, 대상은 H1 의 task_id
  EXPECT_EQ(r.last().type, "cancel");
  EXPECT_EQ(r.last().task_id, "c-6");
  EXPECT_EQ(r.last().target_task_id, "c-4");
  EXPECT_EQ(r.last().job_id, "H1");
  Intent a = say("assemble", "", 1);
  a.module = "assembly";
  EXPECT_EQ(r.jm.submit(a, 0), "A1");
  EXPECT_EQ(r.jm.submit(say("fetch", "driver"), 0), "TB1");
  EXPECT_EQ(r.jm.submit(say("store", "driver"), 0), "TS1");
  r.jm.set_job_seq("D", 41);                               // DB 에서 이어받기
  EXPECT_EQ(r.jm.submit(say("fetch_product", "", 1), 0), "D42");
}

TEST(JobManager, StoreToolMainSlotOnly)           // 넣어줘: 언제나 주슬롯. 주슬롯이 차 있으면 보조슬롯에 넣지 않고 실패
{
  JobConfig cfg;
  cfg.slots_init = {"driver", ""};
  Rig r(cfg);
  const size_t n0 = r.sent.size();
  const std::string id = r.jm.submit(say("store", "spanner"), 0);
  EXPECT_EQ(r.sent.size(), n0);                            // 안 보냄
  EXPECT_EQ(r.jm.job(id)->status, JobStatus::Failed);
  EXPECT_EQ(r.jm.slots()[1], "");
}

TEST(JobManager, StoreClearsSameToolElsewhere)    // 공구는 하나뿐: 주슬롯에 넣으면 장부의 다른 칸 같은 공구는 지움 (반납이 두 번 걸기로 꼬이지 않게)
{
  JobConfig cfg;
  cfg.slots_init = {"", "hammer"};
  Rig r(cfg);
  r.jm.submit(say("store", "hammer"), 0);
  EXPECT_EQ(r.last().slot, 1);
  r.ok();
  EXPECT_EQ(r.jm.slots()[0], "hammer");
  EXPECT_EQ(r.jm.slots()[1], "");
  r.jm.submit(say("return", "hammer"), 1);                 // 도킹 → 주슬롯 → 보조슬롯 → 걸기 (걸기 한 번)
  EXPECT_EQ(r.types(1), "mobile go_area");
  r.ok();
  EXPECT_EQ(r.last().type, "move_to_aux");
  r.ok();
  EXPECT_EQ(r.last().type, "hang_tool");
  EXPECT_EQ(r.last().slot, 2);
  r.ok();
  EXPECT_EQ(r.jm.job("TR1")->status, JobStatus::Succeeded);
}

TEST(JobManager, HoldWhileModulePaused)           // 멈춰 뒤 모바일 PAUSED: 새 작업은 보내지 않고 기다림, 제자리로는 바로, 풀리면 보냄
{
  JobConfig cfg;
  cfg.slots_init = {"", "driver"};
  Rig r(cfg);
  r.jm.on_module_state("mobile", 4, "", "멈춘 작업: confirm 또는 arm_home", 0);
  const size_t n0 = r.sent.size();
  const std::string id = r.jm.submit(say("store", "spanner"), 0);
  EXPECT_EQ(r.sent.size(), n0);                            // 안 보냄
  EXPECT_EQ(r.jm.job(id)->status, JobStatus::Running);
  for (double t = 0.5; t < 30.0; t += 0.5) {
    r.jm.on_module_state("mobile", 4, "", "", t);
    r.jm.tick(t);                                          // 기다리는 동안 실패·다시 보내기 없음
  }
  EXPECT_EQ(r.sent.size(), n0);
  EXPECT_EQ(r.jm.job(id)->status, JobStatus::Running);
  r.jm.submit(say("home"), 30.0);                          // 제자리로 = 정리: 큐 안 거치고 바로
  ASSERT_EQ(r.sent.size(), n0 + 1);
  EXPECT_EQ(r.last().type, "arm_home");
  r.jm.on_module_state("mobile", 0, "", "", 31.0);         // 정리 끝 → IDLE
  r.jm.tick(31.0);
  ASSERT_EQ(r.sent.size(), n0 + 2);
  EXPECT_EQ(r.last().type, "store_tool");
  EXPECT_EQ(r.last().slot, 1);
  r.ok(32.0);
  EXPECT_EQ(r.jm.job(id)->status, JobStatus::Succeeded);
}

TEST(JobManager, GoOnlyToWorkspace)               // 말로 부르는 구역은 작업장(workspace) 뿐
{
  Rig r;
  Intent g = say("go");
  g.area = "workspace";
  EXPECT_EQ(r.jm.submit(g, 0), "G1");
  EXPECT_EQ(r.last().type, "go_area");
  EXPECT_EQ(r.last().area, "workspace");
  g.area = "assembly";                                     // 작업 순서용 구역은 말로 못 보냄
  EXPECT_EQ(r.jm.submit(g, 0), "");
  g.area = "";
  EXPECT_EQ(r.jm.submit(g, 0), "");
}

TEST(JobManager, TakeTrayWaitingFromModuleState)  // RUNNING(WAIT_CLEAR) 를 놓쳐도 ModuleState WAITING 으로 트레이 치우기
{
  Rig r;
  r.jm.submit(say("fetch", "hammer"), 0);
  r.ok_last(2);
  const Cmd take = r.last();
  r.ev(take, ACCEPTED);
  r.jm.on_module_state("mobile", 2, "other", "", 1);    // 다른 작업의 WAITING 은 무시
  EXPECT_EQ(r.types(1), "mobile take_from_tray");
  r.jm.on_module_state("mobile", 2, take.task_id, "트레이에서 공구를 받아 들고 기다림", 1);
  EXPECT_EQ(r.types(1), "openarm tray_home");
  r.jm.on_module_state("mobile", 2, take.task_id, "", 2);
  EXPECT_EQ(r.types(1), "openarm tray_home");       // 한 번만
}

TEST(JobManager, TakeConfirmOnStage)            // take_confirm_stage: 트레이가 비켜난 단계에서 바로 confirm
{
  JobConfig cfg;
  cfg.take_confirm_stage = "placing";
  Rig r(cfg);
  r.jm.submit(say("fetch", "hammer"), 0);
  r.ok_last(2);
  const Cmd take = r.last();
  r.ev(take, RUNNING, "", "WAIT_CLEAR");
  const Cmd home = r.last();
  EXPECT_EQ(home.type, "tray_home");
  r.ev(home, RUNNING, "retreat");
  EXPECT_EQ(r.types(1), "openarm tray_home");
  r.ev(home, RUNNING, "placing");
  EXPECT_EQ(r.types(1), "mobile confirm");
  r.ok_cmd(take);                                  // 모바일 먼저 끝나도 트레이 치우기를 기다림
  EXPECT_EQ(r.types(1), "mobile confirm");
  r.ok_cmd(home);
  EXPECT_EQ(r.types(1), "mobile come_to_person");
  EXPECT_EQ(r.sent.size(), 6u);                    // confirm 은 한 번
}

TEST(JobManager, TakeTrayHomeFailStopsMobile)   // 트레이 치우기 실패 → 모바일 받기 취소, 작업 실패
{
  Rig r;
  const std::string id = r.jm.submit(say("fetch", "hammer"), 0);
  r.ok_last(2);
  const Cmd take = r.last();
  r.ev(take, RUNNING, "", "WAIT_CLEAR");
  r.ev(r.last(), ACCEPTED);
  r.ev(r.last(), FAILED, "", "트레이 놓기 실패");
  EXPECT_EQ(r.types(1), "mobile cancel");
  EXPECT_EQ(r.last().target_task_id, take.task_id);
  EXPECT_EQ(r.jm.job(id)->status, JobStatus::Failed);
}

TEST(JobManager, MobileParkedEndsAtSlot)        // 주차 시험: 도킹 안 보냄, 주슬롯에 넣으면 끝, 이동 작업은 안 받음
{
  JobConfig cfg;
  cfg.mobile_parked = true;
  Rig r(cfg);
  EXPECT_EQ(r.jm.mobile_at(), "openarm");
  const std::string id = r.jm.submit(say("fetch", "hammer"), 0);
  EXPECT_EQ(r.types(1), "openarm pick_tool");      // 도킹 없음
  EXPECT_EQ(r.sent.size(), 1u);
  r.ok();
  const Cmd take = r.last();
  EXPECT_EQ(take.type, "take_from_tray");
  r.ev(take, RUNNING, "", "WAIT_CLEAR");
  r.ok();                                          // tray_home
  EXPECT_EQ(r.types(1), "mobile confirm");
  r.ok_cmd(take);
  EXPECT_EQ(r.jm.job(id)->status, JobStatus::Succeeded);
  EXPECT_EQ(r.jm.slots()[0], "hammer");
  const size_t n = r.sent.size();
  const std::string c = r.jm.submit(say("come"), 1);
  EXPECT_EQ(r.jm.job(c)->status, JobStatus::Failed);
  EXPECT_EQ(r.sent.size(), n);
  const std::string rt = r.jm.submit(say("return", "hammer"), 2);   // 반납은 도킹 없이 (주슬롯 → 보조 → 걸기)
  EXPECT_EQ(r.types(1), "mobile move_to_aux");
}

TEST(JobManager, ProductAndToolOneTrip)         // "부품 두 개랑 망치 가져와": 조립 셀 → 오픈암 → 사람, 한 작업
{
  Rig r;
  const std::string id = r.jm.submit(say("fetch_product", "hammer", 2), 0);
  ASSERT_FALSE(id.empty());
  EXPECT_EQ(id.rfind("DT", 0), 0u);
  ASSERT_EQ(r.sent.size(), 1u);                    // 처음엔 모바일만 조립 셀로 (오픈암은 아직 안 집음)
  EXPECT_EQ(r.types(1), "mobile go_area");
  EXPECT_EQ(r.last().area, "assembly");
  r.ok();
  EXPECT_EQ(r.types(1), "assembly deliver");
  EXPECT_EQ(r.last().count, 2);
  r.ok();
  ASSERT_EQ(r.sent.size(), 4u);                    // 모바일이 오픈암으로 출발할 때 오픈암도 공구를 집음
  EXPECT_EQ(r.types(2), "openarm pick_tool, mobile go_area");
  EXPECT_EQ(r.sent[2].tool, "hammer");
  EXPECT_EQ(r.sent[3].area, "openarm");
  r.ok_last(2);
  EXPECT_EQ(r.types(1), "mobile take_from_tray");
  const Cmd take = r.last();
  r.ev(take, ACCEPTED);
  r.ev(take, RUNNING, "", "WAIT_CLEAR");
  EXPECT_EQ(r.types(1), "openarm tray_home");
  r.ok();
  EXPECT_EQ(r.types(1), "mobile confirm");
  r.ok();
  r.ok_cmd(take);
  EXPECT_EQ(r.jm.slots()[0], "hammer");
  EXPECT_EQ(r.types(1), "mobile come_to_person");
  r.ok();
  EXPECT_EQ(r.types(1), "mobile fetch_tool");
  r.ok();
  EXPECT_EQ(r.jm.job(id)->status, JobStatus::Succeeded);
  EXPECT_EQ(r.jm.job(id)->plan.size(), 6u);
  int go_assembly = 0;
  for (const auto & c : r.sent) {
    go_assembly += c.type == "go_area" && c.area == "assembly";
  }
  EXPECT_EQ(go_assembly, 1);
}

TEST(JobManager, ProductAndToolToWorkspace)     // 작업장을 말하면 작업장까지만 (들어 주기 없음)
{
  Rig r;
  Intent in = say("fetch_product", "hammer", 3);
  in.area = "workspace";
  const std::string id = r.jm.submit(in, 0);
  const auto & plan = r.jm.job(id)->plan;
  ASSERT_EQ(plan.size(), 5u);
  EXPECT_EQ(plan[0].key, "go_assembly");
  EXPECT_EQ(plan[1].key, "deliver");
  EXPECT_EQ(plan[2].key, "pick");                    // pick_tool ∥ go_area(openarm)
  EXPECT_EQ(plan[2].cmds.size(), 2u);
  EXPECT_EQ(plan[3].key, "take");
  EXPECT_EQ(plan[4].key, "go_dest");
  EXPECT_EQ(plan[4].cmds[0].area, "workspace");
}

TEST(JobManager, ProductAndToolArmFirstWhenParked)   // 오픈암 칸에 주차돼 있으면 공구 먼저 → 조립 셀 → 사람
{
  Rig r;
  r.jm.set_mobile_at("openarm");
  const std::string id = r.jm.submit(say("fetch_product", "hammer", 2), 0);
  const auto & plan = r.jm.job(id)->plan;
  ASSERT_EQ(plan.size(), 6u);
  EXPECT_EQ(plan[0].key, "pick");
  EXPECT_EQ(plan[0].cmds.size(), 1u);                // 이미 오픈암 앞이라 도킹 없이 집기만
  EXPECT_EQ(plan[1].key, "take");
  EXPECT_EQ(plan[2].key, "go_assembly");
  EXPECT_EQ(plan[3].key, "deliver");
  EXPECT_EQ(plan[3].cmds[0].count, 2);
  EXPECT_EQ(plan[4].key, "come");
  EXPECT_EQ(plan[5].key, "hand");
  EXPECT_EQ(r.types(1), "openarm pick_tool");
  int go_openarm = 0;
  for (const auto & p : plan) {
    for (const auto & c : p.cmds) {
      go_openarm += c.type == "go_area" && c.area == "openarm";
    }
  }
  EXPECT_EQ(go_openarm, 0);
}

TEST(JobManager, ProductAndToolParkedButLoaded)   // 주차돼 있어도 공구가 이미 실려 있으면 조립 셀만 들름
{
  JobConfig cfg;
  cfg.slots_init = {"hammer", ""};
  Rig r(cfg);
  r.jm.set_mobile_at("openarm");
  const std::string id = r.jm.submit(say("fetch_product", "hammer", 1), 0);
  const auto & plan = r.jm.job(id)->plan;
  ASSERT_GE(plan.size(), 3u);
  EXPECT_EQ(plan[0].key, "go_assembly");
  EXPECT_EQ(plan[1].key, "deliver");
}

TEST(JobManager, FetchToolTrayOutAfterDocking)   // 12-21: 집기는 right_receive 까지 ∥ 도킹 → 도킹 끝나면 tray_out → 받기
{
  JobConfig cfg;
  cfg.tray_out = true;
  Rig r(cfg);
  const std::string id = r.jm.submit(say("fetch", "hammer"), 0);
  const auto & plan = r.jm.job(id)->plan;
  ASSERT_GE(plan.size(), 3u);
  EXPECT_EQ(plan[0].key, "pick");
  EXPECT_EQ(plan[0].cmds.size(), 2u);                // pick_tool ∥ go_area(openarm)
  EXPECT_EQ(plan[1].key, "tray_out");
  EXPECT_EQ(plan[1].cmds[0].module_id, "openarm");
  EXPECT_EQ(plan[1].cmds[0].type, "tray_out");
  EXPECT_EQ(plan[1].cmds[0].tool, "hammer");
  EXPECT_EQ(plan[2].key, "take");
  EXPECT_EQ(r.types(2), "openarm pick_tool, mobile go_area");
  r.ok_last(2);                                      // 둘 다 끝나야
  EXPECT_EQ(r.types(1), "openarm tray_out");
  r.ok();
  EXPECT_EQ(r.types(1), "mobile take_from_tray");
}

TEST(JobManager, ProductAndToolTrayOut)   // 부품+공구도 같은 순서 (조립 셀 → 집기 ∥ 도킹 → tray_out → 받기)
{
  JobConfig cfg;
  cfg.tray_out = true;
  Rig r(cfg);
  const std::string id = r.jm.submit(say("fetch_product", "hammer", 2), 0);
  const auto & plan = r.jm.job(id)->plan;
  ASSERT_EQ(plan.size(), 7u);
  EXPECT_EQ(plan[2].key, "pick");
  EXPECT_EQ(plan[3].key, "tray_out");
  EXPECT_EQ(plan[4].key, "take");
}

TEST(JobManager, ProductAndToolAlreadyLoaded)   // 공구가 이미 실려 있으면 오픈암 안 거치고 조립 셀만 들름
{
  Rig r;
  r.jm.on_slots({"hammer", ""}, true, 0);
  const std::string id = r.jm.submit(say("fetch_product", "hammer", 1), 0);
  const auto & plan = r.jm.job(id)->plan;
  ASSERT_EQ(plan.size(), 4u);
  EXPECT_EQ(plan[0].key, "go_assembly");
  EXPECT_EQ(plan[0].cmds.size(), 1u);
  EXPECT_EQ(plan[1].key, "deliver");
  EXPECT_EQ(plan[2].key, "come");                   // 사람에게 (이미 사람 앞이어도 부품 때문에 이동)
  EXPECT_EQ(plan[3].key, "hand");
}
