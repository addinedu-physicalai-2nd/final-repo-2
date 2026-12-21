// 팀 서버 연결 판단 (link_core) 시험 (12-14). 새로 만든 것이라 파이썬 정답은 없음 → 팀 규칙(factory_interfaces README)과
// 음성 명령 해석(command_node)이 하는 일을 표로 적어 확인.
#include <gtest/gtest.h>

#include <string>

#include "mobile_robot_link/link_core.hpp"

namespace lk = mobile_robot_link;

namespace
{
lk::Command cmd(const std::string & id, const std::string & type, const std::string & tool = "", int slot = -1,
  const std::string & target = "")
{
  lk::Command c;
  c.task_id = id;
  c.module_id = "mobile";
  c.type = type;
  c.tool = tool;
  c.slot = slot;
  c.target_task_id = target;
  return c;
}
bool has_action(const lk::Out & o, lk::Action::Kind k, const std::string & text = "", int flag = -1)
{
  for (const auto & a : o.actions) {
    if (a.kind == k && (text.empty() || a.text.find(text) != std::string::npos) && (flag < 0 || a.flag == (flag == 1))) {
      return true;
    }
  }
  return false;
}
uint8_t last_state(const lk::Out & o) {return o.events.empty() ? 255 : o.events.back().state;}
}  // namespace

TEST(LinkCore, FetchFlowAcceptedRunningSucceeded)
{
  lk::LinkCore c;
  auto o = c.on_command(cmd("t-1", "fetch_tool", "driver", 1));
  ASSERT_EQ(o.events.size(), 1u);
  EXPECT_EQ(o.events[0].state, lk::ev::ACCEPTED);
  EXPECT_TRUE(has_action(o, lk::Action::LOCK, "", 0));                                  // 멈춤 잠금 풀고
  EXPECT_TRUE(has_action(o, lk::Action::MISSION, "\"cmd\": \"fetch\""));
  EXPECT_TRUE(has_action(o, lk::Action::MISSION, "\"task_id\": \"t-1\""));
  EXPECT_TRUE(has_action(o, lk::Action::MISSION, "\"slot\": 1"));
  EXPECT_EQ(c.state().state, lk::ms::RUNNING);
  EXPECT_EQ(c.state().task_id, "t-1");
  EXPECT_EQ(last_state(c.on_mission_event(R"({"task":"t-1","event":"started","message":""})")), lk::ev::RUNNING);
  auto s = c.on_mission_state("PICK");
  ASSERT_EQ(s.events.size(), 1u);
  EXPECT_EQ(s.events[0].stage, "집기");
  EXPECT_TRUE(c.on_mission_state("PICK").events.empty());                              // 같은 단계는 한 번만
  c.on_mission_state("WAIT_TAKE");
  EXPECT_EQ(c.state().state, lk::ms::WAITING);
  EXPECT_TRUE(c.on_mission_event(R"({"task":"t-9","event":"done"})").events.empty());     // 다른 작업 결과는 무시
  auto d = c.on_mission_event(R"({"task":"t-1","event":"done","message":""})");
  EXPECT_EQ(last_state(d), lk::ev::SUCCEEDED);
  EXPECT_FLOAT_EQ(d.events.back().progress, 1.0f);
  EXPECT_TRUE(c.on_mission_event(R"({"task":"t-1","event":"failed"})").events.empty());   // 끝 상태는 하나
  c.on_mission_state("IDLE");
  EXPECT_EQ(c.state().state, lk::ms::IDLE);
}

TEST(LinkCore, RulesLikeTeam)
{
  lk::LinkCore c;
  EXPECT_TRUE(c.on_command([] {auto x = cmd("t-1", "fetch_tool", "driver"); x.module_id = "assembly"; return x;}()).events.empty());
  EXPECT_EQ(last_state(c.on_command(cmd("", "fetch_tool", "driver"))), lk::ev::REJECTED);       // task_id 없음
  EXPECT_EQ(last_state(c.on_command(cmd("t-2", "dance"))), lk::ev::REJECTED);                  // 모르는 type
  EXPECT_TRUE(c.on_command(cmd("t-2", "fetch_tool", "driver")).events.empty());                // 같은 task_id 는 한 번만
  EXPECT_EQ(last_state(c.on_command(cmd("t-3", "fetch_tool"))), lk::ev::REJECTED);             // tool 없음
  EXPECT_EQ(last_state(c.on_command(cmd("t-4", "store_tool"))), lk::ev::REJECTED);             // 칸·공구 둘 다 없음
  auto g = c.on_command(cmd("t-5", "go_area"));
  EXPECT_EQ(last_state(g), lk::ev::REJECTED);                                                  // area 없음 (12-16 go_area 연결)
  EXPECT_NE(g.events.back().message.find("area"), std::string::npos);
  EXPECT_EQ(last_state(c.on_command(cmd("t-6", "fetch_tool", "hammer"))), lk::ev::ACCEPTED);
  auto busy = c.on_command(cmd("t-7", "store_tool", "driver", 1));                               // 모바일은 한 번에 하나
  EXPECT_EQ(last_state(busy), lk::ev::REJECTED);
  EXPECT_NE(busy.events.back().message.find("t-6"), std::string::npos);
  EXPECT_TRUE(busy.actions.empty());                                                           // 거절하면 아무것도 안 함
}

TEST(LinkCore, MissionRefusalBecomesFailed)
{
  lk::LinkCore c;
  c.on_command(cmd("t-1", "store_tool", "", 3));
  EXPECT_EQ(last_state(c.on_mission_event(R"({"task":"t-1","event":"failed","message":"3번 칸 동작을 배우지 않았어요."})")),
    lk::ev::FAILED);
  EXPECT_EQ(last_state(c.on_command(cmd("t-2", "store_tool", "driver", 1))), lk::ev::ACCEPTED);  // 끝났으니 다음 작업 받음
}

TEST(LinkCore, CancelLikeVoiceStop)
{
  lk::LinkCore c;
  c.on_command(cmd("t-1", "fetch_tool", "driver"));
  c.on_mission_state("PICK");
  auto x = c.on_command(cmd("t-2", "cancel", "", -1, "t-1"));
  EXPECT_EQ(last_state(x), lk::ev::SUCCEEDED);                                                 // 취소 명령 자체는 성공
  EXPECT_TRUE(has_action(x, lk::Action::LOCK, "", 1));
  EXPECT_TRUE(has_action(x, lk::Action::FOLLOW, "", 0));
  EXPECT_TRUE(has_action(x, lk::Action::ARM, "stop"));
  EXPECT_TRUE(has_action(x, lk::Action::MISSION, "\"cmd\": \"cancel\""));
  auto s = c.on_mission_event(R"({"task":"t-1","event":"stopped","message":"멈춤"})");
  EXPECT_EQ(last_state(s), lk::ev::CANCELED);                                                  // 멈춤 = 끝 상태 CANCELED
  c.on_mission_state("STOPPED");
  EXPECT_EQ(c.state().state, lk::ms::PAUSED);                                                  // 공구 정리 기다림
  EXPECT_EQ(last_state(c.on_command(cmd("t-3", "fetch_tool", "hammer"))), lk::ev::REJECTED);  // 정리 먼저
  auto cf = c.on_command(cmd("t-4", "confirm"));
  EXPECT_EQ(last_state(cf), lk::ev::SUCCEEDED);
  EXPECT_TRUE(has_action(cf, lk::Action::LOCK, "", 0));                                        // 멈춘 뒤 정리: 잠금 풀기
  EXPECT_TRUE(has_action(cf, lk::Action::MISSION, "confirm"));
  EXPECT_EQ(last_state(c.on_command(cmd("t-5", "cancel", "", -1, "t-1"))), lk::ev::REJECTED);  // 이미 끝난 작업
  EXPECT_EQ(last_state(c.on_command(cmd("t-6", "cancel", "", -1, "t-99"))), lk::ev::REJECTED); // 모르는 작업
}

TEST(LinkCore, HomeAllowedWhenStopped)
{
  lk::LinkCore c;
  c.on_mission_state("STOPPED");                                                               // 현장(음성)에서 멈춤
  auto h = c.on_command(cmd("t-1", "arm_home"));
  EXPECT_EQ(last_state(h), lk::ev::ACCEPTED);
  EXPECT_TRUE(has_action(h, lk::Action::MISSION, "\"cmd\": \"home\""));
  c.on_mission_state("PUT_BACK");
  EXPECT_EQ(last_state(c.on_mission_event(R"({"task":"t-1","event":"done","message":""})")), lk::ev::SUCCEEDED);
}

TEST(LinkCore, ConfirmIsInstant)
{
  lk::LinkCore c;
  c.on_command(cmd("t-1", "fetch_tool", "driver"));
  c.on_mission_state("WAIT_TAKE");
  auto cf = c.on_command(cmd("t-2", "confirm"));                                               // 하는 중이어도 받음 (큐 안 거침)
  EXPECT_EQ(last_state(cf), lk::ev::SUCCEEDED);
  EXPECT_TRUE(has_action(cf, lk::Action::MISSION, "confirm"));
  c.on_mission_state("PICK");
  EXPECT_EQ(last_state(c.on_command(cmd("t-3", "confirm"))), lk::ev::REJECTED);                // 집는 중엔 됐어 의미 없음
  lk::LinkCore idle;
  auto d = idle.on_command(cmd("t-1", "confirm"));                                             // 임무 없음 = 트레이 정리
  EXPECT_TRUE(has_action(d, lk::Action::ARM, "done"));
  EXPECT_TRUE(d.says.empty());                                                                  // 받친 트레이가 없으면 말 안 함 (팔이 거절 말)
}

TEST(LinkCore, SupportTrayUsesArmState)
{
  lk::LinkCore c;
  auto a = c.on_command(cmd("t-1", "support_tray"));
  EXPECT_TRUE(has_action(a, lk::Action::ARM, "support"));
  ASSERT_EQ(a.says.size(), 1u);
  EXPECT_EQ(a.says[0], "받쳐 드릴게요");                                         // 12-22 대답 (모바일 스피커)
  EXPECT_TRUE(c.on_service("support", true, "moving_support 시작").events.empty());
  EXPECT_EQ(last_state(c.on_arm_state("moving_support")), lk::ev::RUNNING);
  EXPECT_EQ(last_state(c.on_arm_state("supporting")), lk::ev::RUNNING);       // 받치는 동안은 작업 중 (사람이 끝냄)
  EXPECT_EQ(c.state().state, lk::ms::RUNNING);
  EXPECT_EQ(last_state(c.on_command(cmd("t-2", "fetch_tool", "driver", 1))), lk::ev::REJECTED);   // 트레이 든 채 다른 일 안 받음
  auto d = c.on_command(cmd("t-3", "confirm"));                                // 됐어 → 트레이 정리
  EXPECT_TRUE(has_action(d, lk::Action::ARM, "done"));
  ASSERT_EQ(d.says.size(), 1u);
  EXPECT_EQ(d.says[0], "트레이 정리할게요");
  EXPECT_EQ(last_state(d), lk::ev::SUCCEEDED);                                  // confirm 명령 자체는 바로 끝
  EXPECT_EQ(last_state(c.on_arm_state("moving_done")), lk::ev::RUNNING);
  auto f = c.on_arm_state("idle");
  ASSERT_FALSE(f.events.empty());
  EXPECT_EQ(f.events.back().task_id, "t-1");
  EXPECT_EQ(f.events.back().state, lk::ev::SUCCEEDED);                          // 정리 끝 = 받쳐 주기 끝
  EXPECT_EQ(last_state(c.on_command(cmd("t-4", "fetch_tool", "driver", 1))), lk::ev::ACCEPTED);
  lk::LinkCore r;
  r.on_command(cmd("t-1", "support_tray"));
  EXPECT_EQ(last_state(r.on_service("support", false, "holding 지금은 받쳐줘를 할 수 없음")), lk::ev::FAILED);
  lk::LinkCore m;
  m.on_mission_state("PICK");
  EXPECT_EQ(last_state(m.on_command(cmd("t-1", "support_tray"))), lk::ev::REJECTED);           // 임무 중엔 안 받음
}

TEST(LinkCore, ComeToPersonSelectThenFollow)
{
  lk::LinkCore c;
  auto a = c.on_command(cmd("t-1", "come_to_person"));
  EXPECT_TRUE(has_action(a, lk::Action::SELECT));
  ASSERT_EQ(a.says.size(), 1u);
  EXPECT_EQ(a.says[0], "갈게요, 손을 들어주세요");
  auto s = c.on_service("select", true, "");
  EXPECT_TRUE(has_action(s, lk::Action::FOLLOW, "", 1));
  EXPECT_EQ(last_state(c.on_service("follow", true, "")), lk::ev::RUNNING);
  c.on_follow_state("APPROACH 1.40m");
  EXPECT_TRUE(c.on_follow_state("APPROACH 1.20m").events.empty());                             // 숫자만 바뀜
  EXPECT_EQ(last_state(c.on_follow_state("DONE 1.04m")), lk::ev::SUCCEEDED);
  lk::LinkCore n;
  n.on_command(cmd("t-1", "come_to_person"));
  EXPECT_EQ(last_state(n.on_service("select", false, "")), lk::ev::FAILED);                    // 손 든 사람 없음
  lk::LinkCore l;
  l.on_command(cmd("t-1", "come_to_person"));
  l.on_service("select", true, "");
  l.on_service("follow", true, "");
  EXPECT_EQ(last_state(l.on_follow_state("LOST")), lk::ev::FAILED);
  auto x = l.on_command(cmd("t-2", "come_to_person"));
  EXPECT_EQ(last_state(x), lk::ev::ACCEPTED);
  auto cc = l.on_command(cmd("t-3", "cancel", "", -1, "t-2"));                                 // 다가가기 취소 = 바로 CANCELED
  ASSERT_GE(cc.events.size(), 2u);
  EXPECT_EQ(cc.events.back().state, lk::ev::CANCELED);
}

TEST(LinkCore, ModuleStateErrorsAndVoiceWork)
{
  lk::LinkCore c;
  c.on_arm_state("offline");
  EXPECT_EQ(c.state().state, lk::ms::ERROR);
  c.on_arm_state("idle");
  EXPECT_EQ(c.state().state, lk::ms::IDLE);
  c.on_mission_state("GIVE");                                                                  // 음성으로 시작한 일
  EXPECT_EQ(c.state().state, lk::ms::RUNNING);
  EXPECT_EQ(c.state().task_id, "");
  EXPECT_EQ(last_state(c.on_command(cmd("t-1", "fetch_tool", "driver"))), lk::ev::REJECTED);   // 현장 작업 중 → 바로 이유와 함께 거절
  EXPECT_EQ(last_state(c.on_command(cmd("t-2", "arm_home"))), lk::ev::ACCEPTED);               // 제자리로는 받음 (임무가 멈추고 정리)
}

// ---------- go_area (12-17 액션): 도착 → 도킹 → SUCCEEDED, 팀 README "SUCCEEDED = 도킹 완료" ----------
namespace
{
lk::Command go(const std::string & id, const std::string & area)
{
  lk::Command c = cmd(id, "go_area");
  c.area = area;
  return c;
}
}  // namespace

TEST(LinkCore, GoAreaAssemblyRunsAndSucceedsAfterDocking)
{
  lk::LinkCore c;
  auto o = c.on_command(go("g-1", "assembly"));
  EXPECT_TRUE(has_action(o, lk::Action::LOCK, "", 0));
  EXPECT_TRUE(has_action(o, lk::Action::GO_AREA, "assembly"));
  EXPECT_EQ(last_state(o), lk::ev::ACCEPTED);
  ASSERT_EQ(o.says.size(), 1u);
  EXPECT_EQ(o.says[0], "조립대로 갈게요.");                                  // 마이크는 5090, 대답은 모바일 스피커
  EXPECT_EQ(c.state().state, lk::ms::RUNNING);
  o = c.on_go_area_stage("이동", "남은 3.2 m");
  EXPECT_EQ(last_state(o), lk::ev::RUNNING);
  EXPECT_EQ(o.events.back().stage, "이동");
  EXPECT_TRUE(c.on_go_area_stage("이동", "남은 2.9 m").events.empty());        // 같은 단계는 한 번만
  o = c.on_go_area_stage("도킹", "");
  EXPECT_EQ(o.events.back().stage, "도킹");
  o = c.on_go_area_result(0, true, "assembly 도착·도킹 완료 (40초)");
  EXPECT_EQ(last_state(o), lk::ev::SUCCEEDED);
  EXPECT_EQ(o.says.at(0), "조립대에 도킹했어요.");
  EXPECT_EQ(c.state().state, lk::ms::IDLE);
}

TEST(LinkCore, GoAreaFailureCarriesLastLine)
{
  lk::LinkCore c;
  c.on_command(go("g-2", "assembly"));
  auto o = c.on_go_area_result(1, false, "경로를 못 찾음 (assembly)");
  EXPECT_EQ(last_state(o), lk::ev::FAILED);
  EXPECT_NE(o.events.back().message.find("경로를 못 찾음"), std::string::npos);
  EXPECT_EQ(o.says.at(0), "조립대로 못 갔어요.");
}

TEST(LinkCore, GoAreaCancelStopsWheelsAndEndsCanceled)
{
  lk::LinkCore c;
  c.on_command(go("g-3", "assembly"));
  auto o = c.on_command(cmd("x-1", "cancel", "", -1, "g-3"));
  EXPECT_TRUE(has_action(o, lk::Action::LOCK, "", 1));
  EXPECT_TRUE(has_action(o, lk::Action::GO_CANCEL));
  EXPECT_EQ(last_state(o), lk::ev::SUCCEEDED);                              // 취소 요청 자체
  o = c.on_go_area_result(2, false, "취소됨 (Nav2 멈춤)");
  EXPECT_EQ(last_state(o), lk::ev::CANCELED);
}

TEST(LinkCore, GoAreaRejectsBusyMissionAndArmOut)
{
  lk::LinkCore c;
  EXPECT_EQ(last_state(c.on_command(go("g-5", ""))), lk::ev::REJECTED);
  c.on_arm_state("supporting");
  EXPECT_EQ(last_state(c.on_command(go("g-6", "assembly"))), lk::ev::REJECTED);
  c.on_arm_state("idle");
  c.on_mission_state("PICK");
  EXPECT_EQ(last_state(c.on_command(go("g-7", "assembly"))), lk::ev::REJECTED);
  c.on_mission_state("IDLE");
  EXPECT_EQ(last_state(c.on_command(go("g-8", "openarm"))), lk::ev::ACCEPTED);   // 자리 이름은 서버가 판단 (12-17)
}

TEST(LinkCore, GoAreaUnknownAreaRejectedByServer)
{
  lk::LinkCore c;
  c.on_command(go("g-9", "nowhere"));
  auto o = c.on_go_area_result(3, false, "모르는 자리 'nowhere' (있는 것: assembly, openarm, workspace)");
  EXPECT_EQ(last_state(o), lk::ev::REJECTED);
  EXPECT_NE(o.events.back().message.find("모르는 자리"), std::string::npos);
  EXPECT_EQ(c.state().state, lk::ms::IDLE);
}

TEST(LinkCore, GoAreaArrivedWithoutDock)
{
  lk::LinkCore c;
  c.on_command(go("g-10", "workspace"));
  auto o = c.on_go_area_result(0, false, "workspace 도착 (20초)");
  EXPECT_EQ(last_state(o), lk::ev::SUCCEEDED);
  EXPECT_EQ(o.events.back().message, "도착");
  EXPECT_EQ(o.says.at(0), "작업장에 도착했어요.");
}

// ---------- move_to_aux (12-17 반납): 주슬롯 1 → 보조슬롯 2, 끝(SUCCEEDED) 뒤 서버가 오픈암 hang_tool(slot=2) ----------
TEST(LinkCore, MoveToAuxSendsMoveMission)
{
  lk::LinkCore c;
  auto o = c.on_command(cmd("m-1", "move_to_aux", "axe", 2));
  EXPECT_EQ(last_state(o), lk::ev::ACCEPTED);
  EXPECT_TRUE(has_action(o, lk::Action::MISSION, "\"cmd\": \"move\""));
  EXPECT_TRUE(has_action(o, lk::Action::MISSION, "\"from\": 1"));
  EXPECT_TRUE(has_action(o, lk::Action::MISSION, "\"to\": 2"));
  EXPECT_TRUE(has_action(o, lk::Action::MISSION, "\"tool\": \"axe\""));
  o = c.on_mission_state("PICK");
  EXPECT_EQ(o.events.back().stage, "집기");
  o = c.on_mission_state("PUT");
  EXPECT_EQ(o.events.back().stage, "칸에 넣기");
  o = c.on_mission_event(R"({"task": "m-1", "event": "done", "message": ""})");
  EXPECT_EQ(last_state(o), lk::ev::SUCCEEDED);
  c.on_mission_state("IDLE");
  EXPECT_EQ(c.state().state, lk::ms::IDLE);
}

TEST(LinkCore, MoveToAuxRejectedWhenBusyOrStopped)
{
  lk::LinkCore c;
  c.on_mission_state("STOPPED");
  EXPECT_EQ(last_state(c.on_command(cmd("m-2", "move_to_aux", "axe", 2))), lk::ev::REJECTED);
  c.on_mission_state("PICK");
  EXPECT_EQ(last_state(c.on_command(cmd("m-3", "move_to_aux", "axe", 2))), lk::ev::REJECTED);
}

// ---------- take_from_tray (12-19): 오픈암 트레이(3번 칸)에서 정책으로 쥠 → 들고 WAITING → confirm(트레이 치움) → 1번 칸 ----------
TEST(LinkCore, TakeFromTrayWaitsForConfirm)
{
  lk::LinkCore c;
  auto o = c.on_command(cmd("t-1", "take_from_tray", "hammer", 0));
  EXPECT_EQ(last_state(o), lk::ev::ACCEPTED);
  EXPECT_TRUE(has_action(o, lk::Action::MISSION, "\"cmd\": \"take\""));
  EXPECT_TRUE(has_action(o, lk::Action::MISSION, "\"from\": 3"));
  EXPECT_TRUE(has_action(o, lk::Action::MISSION, "\"to\": 1"));
  EXPECT_TRUE(has_action(o, lk::Action::MISSION, "\"tool\": \"hammer\""));
  c.on_mission_state("PICK");
  o = c.on_mission_state("WAIT_CLEAR");                            // 쥐고 최고점에서 들고 있음
  EXPECT_EQ(o.events.back().stage, "공구 들고 트레이 치우길 기다림");
  EXPECT_EQ(c.state().state, lk::ms::WAITING);
  o = c.on_command(cmd("c-1", "confirm", "", 0));                   // 메인: 트레이 치웠음
  EXPECT_EQ(last_state(o), lk::ev::SUCCEEDED);
  EXPECT_TRUE(has_action(o, lk::Action::MISSION, "\"cmd\": \"confirm\""));
  c.on_mission_state("PUT");
  o = c.on_mission_event(R"({"task": "t-1", "event": "done", "message": ""})");
  EXPECT_EQ(last_state(o), lk::ev::SUCCEEDED);
}

TEST(LinkCore, TakeFromTrayNeedsToolAndIdle)
{
  lk::LinkCore c;
  EXPECT_EQ(last_state(c.on_command(cmd("t-2", "take_from_tray", "", 0))), lk::ev::REJECTED);
  c.on_mission_state("PICK");
  EXPECT_EQ(last_state(c.on_command(cmd("t-3", "take_from_tray", "axe", 0))), lk::ev::REJECTED);
}
