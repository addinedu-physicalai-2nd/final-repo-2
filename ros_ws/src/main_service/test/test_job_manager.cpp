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

TEST(JobManager, ToolNotLoadedGoesThroughOpenarm)
{
  Rig r;
  const std::string id = r.jm.submit(say("fetch", "driver"), 0);
  EXPECT_EQ(r.last().type, "go_area");
  EXPECT_EQ(r.last().area, "openarm");
  r.ok();
  EXPECT_EQ(r.last().module_id, "openarm");
  EXPECT_EQ(r.last().type, "load_tool");
  EXPECT_EQ(r.last().tool, "driver");
  EXPECT_EQ(r.last().slot, 1);                     // 빈 칸 중 첫 칸
  r.ok();
  EXPECT_EQ(r.last().module_id, "mobile");
  EXPECT_EQ(r.last().type, "fetch_tool");
  EXPECT_EQ(r.last().slot, 1);
  EXPECT_EQ(r.jm.slots()[0], "driver");
  r.ok();
  EXPECT_EQ(r.jm.job(id)->status, JobStatus::Succeeded);
  EXPECT_EQ(r.jm.slots()[0], "");                  // 사람에게 건넴
}

TEST(JobManager, ToolLoadedGoesStraightToPerson)
{
  Rig r;
  r.jm.on_slots({"", "hammer"}, true, 0);
  r.jm.submit(say("fetch", "hammer"), 0);
  ASSERT_EQ(r.sent.size(), 1u);
  EXPECT_EQ(r.last().type, "fetch_tool");
  EXPECT_EQ(r.last().slot, 2);
}

TEST(JobManager, LoadUsesFreeSlot)
{
  Rig r;
  r.jm.on_slots({"hammer", ""}, true, 0);
  r.jm.submit(say("fetch", "driver"), 0);
  r.ok();
  EXPECT_EQ(r.last().type, "load_tool");
  EXPECT_EQ(r.last().slot, 2);
}

TEST(JobManager, WaitsForSlotConfirmWhenConfigured)
{
  JobConfig cfg;
  cfg.slot_confirm_timeout_s = 5.0;
  Rig r(cfg);
  r.jm.submit(say("fetch", "axe"), 0);
  r.ok();
  r.ok(1.0);                                       // 오픈암 적재 완료 → 칸 확인 기다림
  EXPECT_EQ(r.last().type, "load_tool");
  r.jm.tick(2.0);
  r.jm.on_slots({"", "axe"}, true, 3.0);           // 모바일이 2번 칸에서 확인
  EXPECT_EQ(r.last().type, "fetch_tool");
  EXPECT_EQ(r.last().slot, 2);

  Rig r2(cfg);
  const std::string id = r2.jm.submit(say("fetch", "axe"), 0);
  r2.ok();
  r2.ok(1.0);
  r2.jm.tick(7.0);
  EXPECT_EQ(r2.jm.job(id)->status, JobStatus::Failed);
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

TEST(JobManager, StoreUpdatesLedger)
{
  Rig r;
  Intent in = say("store", "driver");
  in.slot = 2;
  r.jm.submit(in, 0);
  EXPECT_EQ(r.last().type, "store_tool");
  r.ok();
  EXPECT_EQ(r.jm.slots()[1], "driver");
  r.jm.submit(say("fetch", "driver"), 1);          // 넣어 둔 걸 다시 달라 → 오픈암 안 거침
  EXPECT_EQ(r.last().type, "fetch_tool");
  EXPECT_EQ(r.last().slot, 2);
}

TEST(JobManager, StoreSlotOnlyMarksOccupied)
{
  Rig r;
  Intent in = say("store");
  in.slot = 1;
  r.jm.submit(in, 0);
  r.ok();
  EXPECT_EQ(r.jm.slots()[0], "?");
  r.jm.submit(say("fetch", "axe"), 1);
  r.ok(1);                                         // go_area(openarm)
  EXPECT_EQ(r.last().type, "load_tool");
  EXPECT_EQ(r.last().slot, 2);                     // "?" 칸은 빈 칸으로 안 씀
}

TEST(JobManager, FullSlotsRejectToolJob)
{
  JobConfig cfg;
  cfg.slots_init = {"hammer", "axe"};
  Rig r(cfg);
  const std::string a = r.jm.submit(say("fetch", "driver"), 0);
  EXPECT_TRUE(r.sent.empty());                     // 오픈암까지 안 감
  EXPECT_EQ(r.jm.job(a)->status, JobStatus::Failed);
  r.jm.submit(say("fetch", "axe"), 0);             // 실린 공구는 그대로 됨
  EXPECT_EQ(r.last().type, "fetch_tool");
  EXPECT_EQ(r.last().slot, 2);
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

TEST(JobManager, StoreToolPicksEmptySlot)         // 칸을 안 말한 넣어줘: 장부의 빈 칸을 정해서 보내고, 끝나면 장부에 적음
{
  JobConfig cfg;
  cfg.slots_init = {"driver", ""};
  Rig r(cfg);
  r.jm.submit(say("store", "spanner"), 0);
  EXPECT_EQ(r.last().type, "store_tool");
  EXPECT_EQ(r.last().slot, 2);
  r.ok();
  r.jm.submit(say("fetch", "spanner"), 0);           // 장부에 있으니 오픈암 안 거치고 바로
  EXPECT_EQ(r.last().type, "fetch_tool");
  EXPECT_EQ(r.last().slot, 2);
}

TEST(JobManager, HoldWhileModulePaused)           // 멈춰 뒤 모바일 PAUSED: 새 작업은 보내지 않고 기다림, 제자리로는 바로, 풀리면 보냄
{
  JobConfig cfg;
  cfg.slots_init = {"driver", ""};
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
  EXPECT_EQ(r.last().slot, 2);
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
