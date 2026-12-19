// 현장 화면 판단 시험 (ROS 없음)
#include <gtest/gtest.h>

#include "mobile_robot_hmi/hmi_core.hpp"

using namespace mobile_robot_hmi;

namespace
{
Json body(const std::string & text) {return Json::parse(text);}
}  // namespace

TEST(Hmi, CommandsMatchLinkTypes) {   // mobile_robot_link 가 아는 type 만, 값이 맞을 때만
  HmiCore h;
  auto r = h.command(body(R"({"type":"go_area","area":"assembly"})"), "hmi-1");
  ASSERT_TRUE(r.ok);
  EXPECT_EQ(r.cmd.type, "go_area");
  EXPECT_EQ(r.cmd.area, "assembly");
  EXPECT_EQ(r.cmd.task_id, "hmi-1");
  EXPECT_EQ(r.cmd.slot, -1);
  EXPECT_FALSE(h.command(body(R"({"type":"go_area","area":"home"})"), "x").ok);     // 칸(home)은 도킹으로만
  EXPECT_FALSE(h.command(body(R"({"type":"go_area"})"), "x").ok);
  r = h.command(body(R"({"type":"fetch_tool","tool":"axe","slot":1})"), "x");
  ASSERT_TRUE(r.ok);
  EXPECT_EQ(r.cmd.tool, "axe");
  EXPECT_EQ(r.cmd.slot, 1);
  EXPECT_FALSE(h.command(body(R"({"type":"fetch_tool","tool":"spoon"})"), "x").ok);
  EXPECT_TRUE(h.command(body(R"({"type":"store_tool","slot":2})"), "x").ok);
  EXPECT_FALSE(h.command(body(R"({"type":"store_tool"})"), "x").ok);
  r = h.command(body(R"({"type":"move_to_aux","tool":"driver"})"), "x");
  ASSERT_TRUE(r.ok);
  EXPECT_EQ(r.cmd.slot, 2);                                  // 반납 = 1 → 2번 칸 (D149)
  EXPECT_FALSE(h.command(body(R"({"type":"move_to_aux","tool":"driver","slot":1})"), "x").ok);
  for (const char * t : {"arm_home", "support_tray", "come_to_person", "confirm"}) {
    EXPECT_TRUE(h.command(body(std::string(R"({"type":")") + t + "\"}"), "x").ok) << t;
  }
  EXPECT_FALSE(h.command(body(R"({"type":"cancel"})"), "x").ok);
  EXPECT_TRUE(h.command(body(R"({"type":"cancel","target_task_id":"hmi-1"})"), "x").ok);
  EXPECT_FALSE(h.command(body(R"({"type":"drive","v":1})"), "x").ok);     // 화면이 바퀴를 따로 움직이는 길은 없음
  EXPECT_FALSE(h.command(body("[1]"), "x").ok);
}

TEST(Hmi, PillsAndAlarms) {
  HmiCore h;
  Json s = h.state(10.0);
  EXPECT_EQ(s["pills"]["link"]["level"].str(), "off");
  EXPECT_EQ(s["can"]["go_area"].b(), false);
  bool link_alarm = false;
  for (const auto & a : s["alarms"].arr()) {link_alarm |= a["text"].str().find("link") != std::string::npos;}
  EXPECT_TRUE(link_alarm);

  h.on_module_state(0, "", "", 0, 10.0);
  h.set_go_area_ready(true);
  h.on_arm_state("idle");
  h.set_dock_state("docked openarm\n");
  s = h.state(11.0);
  EXPECT_EQ(s["pills"]["link"]["level"].str(), "ok");
  EXPECT_EQ(s["pills"]["dock"]["text"].str(), "도킹 오픈암");
  EXPECT_EQ(s["pills"]["arm"]["text"].str(), "팔 제자리");
  EXPECT_TRUE(s["can"]["go_area"].b());
  EXPECT_EQ(s["alarms"].size(), 0u);
  EXPECT_EQ(h.state(14.5)["pills"]["link"]["level"].str(), "off");   // 3초 넘게 /mobile/state 없음

  h.on_arm_state("supporting");                              // 팔이 제자리가 아니면 자리 이동 버튼 끔 (link 도 거절)
  EXPECT_FALSE(h.state(11.0)["can"]["go_area"].b());
  h.set_dock_state("unknown assembly");
  EXPECT_EQ(h.state(11.0)["pills"]["dock"]["level"].str(), "bad");
}

TEST(Hmi, TaskFlowTopDown) {   // main 화면처럼 위→아래: 작업 종류 틀 + 지나온 단계, 하는 중 하나, 걸린 초
  HmiCore h;
  h.on_task_command("hmi-7", "go_area", "openarm", "", -1, "HMI", 0.5);
  h.on_task_event("hmi-7", 0, "", "", 1.0);
  h.on_task_event("hmi-7", 1, "빠지기", "openarm 도킹 자리에서 빠짐", 2.0);
  h.on_task_event("hmi-7", 1, "이동", "지금 → door3 → door4 → workspace", 3.0);
  h.on_task_event("hmi-7", 1, "이동", "", 4.0);
  h.on_module_state(1, "hmi-7", "자리 이동 이동", 1, 6.0);
  Json t = h.state(6.0)["task"];
  EXPECT_EQ(t["title"].str(), "오픈암으로 이동");
  EXPECT_EQ(HmiCore::job_title("go_area", "assembly", "", -1), "조립대로 이동");
  EXPECT_EQ(t["from"].str(), "화면");
  const Json & f = t["flow"];
  ASSERT_EQ(f.size(), 6u);                                   // 받음 빠지기 경로 이동 도착 도킹
  EXPECT_EQ(f[0]["name"].str(), "받음");
  EXPECT_EQ(f[0]["status"].num(), 2);
  EXPECT_EQ(f[2]["name"].str(), "경로");
  EXPECT_EQ(f[2]["status"].num(), 2);                        // 못 봤어도 지나간 단계 = 끝
  EXPECT_FALSE(f[2]["seen"].b());
  EXPECT_EQ(f[3]["status"].num(), 1);                        // 이동 = 하는 중
  EXPECT_DOUBLE_EQ(f[3]["secs"].num(), 3.0);                 // 3초 → 6초
  EXPECT_EQ(f[5]["status"].num(), 0);
  EXPECT_TRUE(h.state(6.0)["can"]["cancel"].b());
  h.on_task_event("hmi-7", 3, "도킹", "도킹 실패", 9.0);
  t = h.state(9.0)["task"];
  EXPECT_EQ(t["flow"][5]["status"].num(), 3);                // 실패한 단계
  h.on_task_event("srv-1", 0, "", "", 10.0);                 // 새 작업 (명령을 못 봄): 틀 없이 받음부터
  t = h.state(10.0)["task"];
  ASSERT_EQ(t["flow"].size(), 1u);
  EXPECT_EQ(t["from"].str(), "");
}

TEST(Hmi, LogNewestFirst) {
  HmiCore h;
  h.on_say("작업장에 도착했어요.", 6.0);
  Json s = h.state(6.0);
  EXPECT_EQ(s["log"][0]["text"].str(), "작업장에 도착했어요.");   // 최신이 위
  for (int i = 0; i < 200; ++i) {h.on_say("e" + std::to_string(i), 7.0);}
  EXPECT_EQ(h.state(7.0)["log"].size(), HmiCore::kLog);
}

TEST(Hmi, Pose) {
  HmiCore h;
  EXPECT_TRUE(h.state(0)["pose"].is_null());
  h.on_pose(1.0, -2.0, 0.5, 10.0);
  Json s = h.state(10.5);
  EXPECT_DOUBLE_EQ(s["pose"]["x"].num(), 1.0);
  EXPECT_EQ(s["pills"]["pose"]["level"].str(), "ok");
  EXPECT_EQ(h.state(13.0)["pills"]["pose"]["level"].str(), "warn");
}

TEST(Hmi, Words) {
  EXPECT_EQ(HmiCore::mission_word("WAIT_TAKE"), "가져가길 기다림");
  EXPECT_EQ(HmiCore::area_word("workspace"), "작업장");
  EXPECT_EQ(HmiCore::module_state_word(4), "멈춤");
  EXPECT_EQ(HmiCore::event_state_word(5), "거절");
}

// ---------- 12-19: 로그 간결 · 끝난 작업 되돌아가지 않음 · 상판 ----------
TEST(Hmi, LogShortHumanWords) {
  HmiCore h;
  h.on_task_command("c-5", "take_from_tray", "", "hammer", 1, "TB1", 1.0);
  h.on_task_event("c-5", 0, "", "", 1.0);
  h.on_task_event("c-5", 1, "공구 들고 트레이 치우길 기다림", "WAIT_CLEAR", 2.0);   // 진행은 로그에 안 씀
  h.on_task_event("c-5", 2, "", "", 3.0);
  h.on_robot_event("{\"icon\": \"🌐\", \"text\": \"작업 c-5 끝\", \"src\": \"link\"}", 3.0);   // 진행 사건은 안 씀
  h.on_robot_event("{\"icon\": \"⚠️\", \"text\": \"팔 USB 확인\", \"src\": \"arm\"}", 4.0);   // 경고는 글자만
  Json lg = h.state(4.0)["log"];
  ASSERT_EQ(lg.size(), 3u);
  EXPECT_EQ(lg[0]["text"].str(), "팔 USB 확인");
  EXPECT_EQ(lg[1]["text"].str(), "망치 트레이에서 받기 성공");
  EXPECT_EQ(lg[2]["text"].str(), "망치 트레이에서 받기 시작");
  EXPECT_EQ(h.state(4.0)["task"]["title"].str(), "망치 트레이에서 받기");
}

TEST(Hmi, FailedStaysFailed) {   // 바로 실패한 뒤 늦게 온 '받음' 에 '하는 중' 으로 돌아가지 않음
  HmiCore h;
  h.on_task_command("c-8", "come_to_person", "", "", -1, "TB1", 1.0);
  h.on_task_event("c-8", 3, "", "/person/select 없음", 1.0);
  h.on_task_event("c-8", 0, "", "", 1.0);
  Json s = h.state(100.0);
  EXPECT_EQ(s["task"]["state"].num(), 3);
  EXPECT_EQ(s["log"][0]["text"].str(), "사람에게 가기 실패: /person/select 없음");
}

TEST(Hmi, DeckFromMainAndArm) {
  HmiCore h;
  Json d = h.state(0)["deck"];
  EXPECT_FALSE(d["known"].b());
  EXPECT_TRUE(d["slots"][0].is_null());
  h.set_main_slots(true, {"hammer", ""}, 10.0);
  h.on_arm_state("supporting");
  d = h.state(11.0)["deck"];
  EXPECT_TRUE(d["known"].b());
  EXPECT_EQ(d["slots"][0].str(), "hammer");
  EXPECT_EQ(d["slots"][1].str(), "");
  EXPECT_EQ(d["tray_word"].str(), "팔이 들고 있음");
  EXPECT_FALSE(h.state(20.0)["deck"]["known"].b());   // 메인 소식이 5초 넘게 없으면 모름
}
