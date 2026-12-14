// 파이썬 fetch_mission ↔ C++ 임무 비교 (12-14, C++ 전환 ⑤).
// 정답 = tests/mission_golden.py 가 만든 test/mission_golden.json: 파이썬 임무가 io 를 부른 순서·인자·받은 답.
// 여기 가짜 io 는 그 기록을 차례로 되돌려 주며, C++ 임무가 같은 것을 같은 순서로 부르는지(말·사건·로그·팔 명령·기록 모두) 본다.
#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <sstream>
#include <string>

#include "mobile_robot_mission/fetch_mission.hpp"
#include "mobile_robot_mission/handover.hpp"
#include "mobile_robot_mission/json.hpp"

namespace mm = mobile_robot_mission;
using mm::Json;

#ifndef GOLDEN_PATH
#define GOLDEN_PATH "test/mission_golden.json"
#endif

namespace
{
const Json & golden()
{
  static const Json g = [] {
      std::ifstream f(GOLDEN_PATH);
      std::stringstream ss;
      ss << f.rdbuf();
      return Json::parse(ss.str());
    }();
  return g;
}

bool close(const Json & a, const Json & b, std::string & why, const std::string & path = "")
{
  if (a.is_num() && b.is_num()) {
    double x = a.num(), y = b.num();
    if (std::abs(x - y) <= 1e-9 * std::max(1.0, std::abs(y))) {return true;}
    why = path + ": " + a.dump() + " != " + b.dump();
    return false;
  }
  if (a.type() != b.type()) {
    why = path + ": " + a.dump() + " != " + b.dump();
    return false;
  }
  if (a.is_arr()) {
    if (a.size() != b.size()) {
      why = path + ": 길이 " + a.dump() + " != " + b.dump();
      return false;
    }
    for (size_t i = 0; i < a.size(); ++i) {
      if (!close(a[i], b[i], why, path + "[" + std::to_string(i) + "]")) {return false;}
    }
    return true;
  }
  if (a.is_obj()) {
    if (a.size() != b.size()) {
      why = path + ": 키 " + a.dump() + " != " + b.dump();
      return false;
    }
    for (const auto & kv : a.items()) {
      if (!b.has(kv.first)) {
        why = path + ": 키 없음 " + kv.first;
        return false;
      }
      if (!close(kv.second, b.get(kv.first), why, path + "." + kv.first)) {return false;}
    }
    return true;
  }
  if (!(a == b)) {
    why = path + ": " + a.dump() + " != " + b.dump();
    return false;
  }
  return true;
}

struct Mismatch : std::exception
{
  std::string what_;
  explicit Mismatch(std::string w) : what_(std::move(w)) {}
  const char * what() const noexcept override {return what_.c_str();}
};

Json arr(std::initializer_list<Json> l)
{
  Json a = Json::array();
  for (const auto & x : l) {a.push(x);}
  return a;
}

class ReplayIO : public mm::MissionIO
{
public:
  ReplayIO(const Json & trace, const Json & cfg) : trace_(trace)
  {
    if (!cfg.get("cancel_at").is_null()) {cancel_at_ = static_cast<int>(cfg.get("cancel_at").num());}
    use_pull_ = cfg.get("use_pull").b();
  }
  size_t idx = 0;
  std::string first_error;                               // 처음 다른 곳 (그 뒤 정리 호출은 연쇄로 다름)

  const Json & next(const std::string & fn, const Json & args)
  {
    try {
      return next_(fn, args);
    } catch (const Mismatch & e) {
      if (first_error.empty()) {first_error = e.what();}
      throw;
    }
  }
  const Json & next_(const std::string & fn, const Json & args)
  {
    if (idx >= trace_.size()) {throw Mismatch("파이썬보다 더 부름: " + fn + " " + args.dump());}
    const Json & e = trace_[idx];
    std::string why;
    if (e.get("fn").str() != fn) {
      throw Mismatch("#" + std::to_string(idx) + " 파이썬 " + e.get("fn").str() + " " + e.get("args").dump() +
              " / C++ " + fn + " " + args.dump());
    }
    if (!close(args, e.get("args"), why)) {
      throw Mismatch("#" + std::to_string(idx) + " " + fn + " 인자 다름 " + why);
    }
    if (cancel_at_ >= 0 && static_cast<int>(idx) == cancel_at_) {cancel_ = true;}
    ++idx;
    return e;
  }
  static std::optional<int> oslot(const Json & j) {
    if (j.is_null()) {return std::nullopt;}
    return static_cast<int>(j.num());
  }

  void set_state(const std::string & s) override {next("set_state", arr({s}));}
  void say(const std::string & t) override
  {
    last_said_ = t;
    next("say", arr({t}));
  }
  void log(const std::string & t) override {next("log", arr({t}));}
  void event(const std::string & i, const std::string & t) override {next("event", arr({i, t}));}
  std::string arm_state() override {return next("arm_state", Json::array()).get("ret").str();}
  bool has_path(const std::string & n) override {return next("has_path", arr({n})).get("ret").b();}
  std::pair<bool, std::string> arm_run(const std::string & seq, const std::string & after, bool reverse,
    const Json & extra) override
  {
    Json a = Json::object();
    a.set("seq", seq);
    a.set("after", after);
    a.set("reverse", reverse);
    for (const auto & kv : extra.items()) {a.set(kv.first, kv.second);}
    const Json & r = next("arm_run", a).get("ret");
    return {r[0].b(), r[1].str()};
  }
  std::string arm_wait() override {return next("arm_wait", Json::array()).get("ret").str();}
  bool cancelled() override {return cancel_;}
  std::optional<mm::PolicyResult> run_policy(const std::string & n, const std::string & tool,
    std::optional<int> slot) override
  {
    const Json & r = next("run_policy", arr({n, tool, slot ? Json(*slot) : Json()})).get("ret");
    if (r.is_null()) {return std::nullopt;}
    return mm::PolicyResult{r.get("success").b(), r.get("reason").str(), r.get("message").str()};
  }
  std::string wait_take(double timeout, double remind_at, const std::function<void()> & remind) override
  {
    const Json & e = next("wait_take", arr({timeout, remind_at}));
    if (e.get("remind").b()) {remind();}
    return e.get("ret").str();
  }
  Json path_q(const std::string & n) override {return next("path_q", arr({n})).get("ret");}
  std::vector<bool> path_slow(const std::string & n) override
  {
    std::vector<bool> v;
    for (const auto & b : next("path_slow", arr({n})).get("ret").arr()) {v.push_back(b.b());}
    return v;
  }
  Json hand_calib() override {return next("hand_calib", Json::array()).get("ret");}
  Json arm_pose() override {return next("arm_pose", Json::array()).get("ret");}
  Json arm_sense() override {return next("arm_sense", Json::array()).get("ret");}
  Json hand_frame() override {return next("hand_frame", Json::array()).get("ret");}
  double now() override {return t_;}
  void sleep(double s) override
  {
    t_ += s;
    next("sleep", arr({s}));
  }
  bool hand_camera_ok() override {return next("hand_camera_ok", Json::array()).get("ret").b();}
  bool hand_camera_paused() override {return next("hand_camera_paused", Json::array()).get("ret").b();}
  bool front_sees_person() override {return next("front_sees_person", Json::array()).get("ret").b();}
  std::optional<double> person_dist() override
  {
    const Json & r = next("person_dist", Json::array()).get("ret");
    if (r.is_null()) {return std::nullopt;}
    return r.num();
  }
  std::pair<bool, std::string> drive_to(double target) override
  {
    const Json & e = next("drive_to", arr({target}));
    yaw_ = e.get("yaw").num();
    return {e.get("ret")[0].b(), e.get("ret")[1].str()};
  }
  bool turn(double deg) override {return next("turn", arr({deg})).get("ret").b();}
  bool follow_off() override {return next("follow_off", Json::array()).get("ret").b();}
  void record(const std::string & c) override {next("record", arr({c}));}
  void mission_record(const Json & r) override {next("mission_record", arr({r}));}
  Json slot_put(int slot) override {return next("slot_put", arr({slot})).get("ret");}
  void set_slot_put(int slot, const std::string & how) override {next("set_slot_put", arr({slot, how}));}
  bool use_pull() const override {return use_pull_;}
  double dist_tol() const override {return 0.08;}
  double dist_max_move() const override {return 0.40;}
  double last_drive_yaw() const override {return yaw_;}
  std::string last_said() const override {return last_said_;}
  std::string strftime(const char *) override {return "T";}

private:
  const Json & trace_;
  int cancel_at_ = -1;
  bool cancel_ = false, use_pull_ = true;
  double t_ = 1000.0, yaw_ = 0.0;
  std::string last_said_;
};

std::optional<mm::HandCfg> hand_cfg(const Json & h)
{
  if (h.is_null()) {return std::nullopt;}
  mm::HandCfg c;
  c.hfov = h.get("hfov").num();
  c.deadband = h.get("deadband").num();
  c.max_turn = h.get("max_turn").num();
  c.turn_sign = h.get("turn_sign").num();
  c.look_sec = h.get("look_sec").num();
  c.grace_sec = h.get("grace_sec").num();
  c.dir_tol = h.get("dir_tol").num();
  c.settle_sec = h.get("settle_sec").num();
  c.peek_sec = h.get("peek_sec").num();
  c.react_sec = h.get("react_sec").num();
  c.min_give_dist = h.get("min_give_dist").num();
  c.search_offsets.clear();
  for (const auto & o : h.get("search_offsets").arr()) {c.search_offsets.push_back(o.num());}
  return c;
}
}  // namespace

TEST(MissionCore, ScenariosMatchPythonCallByCall)
{
  int n = 0, calls = 0;
  for (const auto & sc : golden().get("scenarios").arr()) {
    const Json & cfg = sc.get("cfg");
    ReplayIO io(sc.get("trace"), cfg);
    std::string kind = cfg.get("kind").str(), result, where = kind + " #" + std::to_string(n);
    try {
      if (kind == "fetch") {
        const Json & o = cfg.get("opts");
        mm::MissionOptions mo;
        mo.take_timeout = o.get("take_timeout").num();
        mo.grasp_min = o.get("grasp_min").num();
        mo.hand = hand_cfg(cfg.get("hand"));
        mo.pick = o.get("pick").str();
        if (!o.get("slot").is_null()) {mo.slot = static_cast<int>(o.get("slot").num());}
        mo.policy = o.get("policy").b();
        mo.approach_up = o.get("approach_up").num();
        mo.start_up = o.get("start_up").num();
        mm::FetchMission m(io, cfg.get("tool").str(), mo);
        result = m.run();
        const Json & a = sc.get("after");
        EXPECT_EQ(m.gave, a.get("gave").str()) << where;
        EXPECT_NEAR(m.hand_yaw, a.get("hand_yaw").num(), 1e-9) << where;
        EXPECT_EQ(m.by_policy, a.get("by_policy").b()) << where;
        EXPECT_EQ(m.policy_mid, a.get("policy_mid").b()) << where;
        EXPECT_EQ(m.near_slot, a.get("near_slot").b()) << where;
      } else if (kind == "store") {
        mm::MissionOptions mo;
        mo.take_timeout = 30.0;
        mo.grasp_min = 48.2;
        mo.hand = hand_cfg(cfg.get("hand"));
        mm::StoreMission m(io, cfg.get("tool").str(), static_cast<int>(cfg.get("slot").num()), cfg.get("pick").str(), mo);
        result = m.run();
        const Json & a = sc.get("after");
        EXPECT_EQ(m.gave, a.get("gave").str()) << where;
        EXPECT_NEAR(m.hand_yaw, a.get("hand_yaw").num(), 1e-9) << where;
      } else {
        const Json & r = cfg.get("recover");
        std::string gave = r.get("gave").is_str() ? r.get("gave").str() : "";
        std::optional<int> slot;
        if (!r.get("slot").is_null()) {slot = static_cast<int>(r.get("slot").num());}
        result = mm::recover(io, cfg.get("tool").str(), gave, r.get("yaw").num(),
            r.get("pick").is_null() ? "" : r.get("pick").str(), slot, r.get("by_policy").b(),
            r.get("policy_mid").b(), r.get("near_slot").b());
      }
    } catch (const Mismatch & e) {
      ADD_FAILURE() << where << ": " << io.first_error;
      ++n;
      continue;
    }
    EXPECT_EQ(result, sc.get("result").str()) << where;
    EXPECT_EQ(io.idx, sc.get("trace").size()) << where << ": 파이썬이 더 부름";
    calls += static_cast<int>(io.idx);
    ++n;
  }
  EXPECT_EQ(n, 500);
  EXPECT_GT(calls, 14000);
}

TEST(MissionCore, HandoverMatchesPython)
{
  const Json & h = golden().get("handover");
  for (const auto & c : h.get("cases").arr()) {
    const Json & p = c.get("p");
    auto chk = [](std::optional<double> a, const Json & b) {
        if (b.is_null()) {
          EXPECT_FALSE(a.has_value());
        } else {
          ASSERT_TRUE(a.has_value());
          EXPECT_NEAR(*a, b.num(), 1e-12);
        }
      };
    chk(mm::ho::reach_score(p, "l"), c.get("reach")[0]);
    chk(mm::ho::reach_score(p, "r"), c.get("reach")[1]);
    chk(mm::ho::forearm_score(p, "l"), c.get("fore")[0]);
    chk(mm::ho::forearm_score(p, "r"), c.get("fore")[1]);
    EXPECT_NEAR(mm::ho::torso_u(p), c.get("torso_u").num(), 1e-12);
    auto rs = mm::ho::reaching_side(p);
    if (c.get("reaching").is_null()) {
      EXPECT_FALSE(rs.has_value());
    } else {
      ASSERT_TRUE(rs.has_value());
      EXPECT_EQ(*rs, c.get("reaching").str());
    }
    Json msg = Json::object();
    msg.set("w", 640);
    Json people = Json::array();
    people.push(p);
    msg.set("people", people);
    std::optional<std::string> side;
    if (!c.get("side").is_null()) {side = c.get("side").str();}
    auto o = mm::ho::offered_hand(msg, {c.get("ref")[0].num(), c.get("ref")[1].num()}, mm::ho::MIN_CONF, side);
    const Json & e = c.get("offered");
    if (e.is_null()) {
      EXPECT_FALSE(o.has_value());
      continue;
    }
    ASSERT_TRUE(o.has_value());
    EXPECT_NEAR(o->u, e.get("u").num(), 1e-12);
    EXPECT_NEAR(o->v, e.get("v").num(), 1e-12);
    EXPECT_NEAR(o->v_raw, e.get("v_raw").num(), 1e-12);
    chk(o->r, e.get("r"));
    chk(o->sh_w, e.get("sh_w"));
    EXPECT_EQ(o->side, e.get("side").str());
  }
  for (const auto & seq : h.get("filter").arr()) {
    mm::ho::HandFilter f;
    for (const auto & s : seq.arr()) {
      f.add(s[0].num(), s[1].num(), s[2].num());
      auto st = f.stable();
      if (s[3].is_null()) {
        EXPECT_FALSE(st.has_value());
      } else {
        ASSERT_TRUE(st.has_value());
        EXPECT_NEAR(st->first, s[3][0].num(), 1e-12);
        EXPECT_NEAR(st->second, s[3][1].num(), 1e-12);
      }
    }
  }
  for (const auto & b : h.get("blend").arr()) {
    auto pairs = mm::ho::grid_by_v(b.get("calib"), b.get("grid"));
    ASSERT_EQ(pairs.size(), b.get("pairs").size());
    Json out = mm::ho::blend_height(b.get("v").num(), pairs);
    std::string why;
    EXPECT_TRUE(close(out, b.get("out"), why)) << why;
  }
}

TEST(MissionCore, JsonRoundTripLikePython)
{
  EXPECT_EQ(mm::py_float(48.2), "48.2");
  EXPECT_EQ(mm::py_float(0.6), "0.6");
  EXPECT_EQ(mm::py_float(1e-5), "1e-05");
  EXPECT_EQ(mm::py_float(30.0), "30.0");
  EXPECT_EQ(mm::py_float(1e16), "1e+16");
  EXPECT_EQ(mm::py_float(123456789.125), "123456789.125");
  Json j = Json::parse("{\"a\": [1, 2.5, \"한글\\n\"], \"b\": null, \"c\": true}");
  EXPECT_EQ(j.dump(), "{\"a\": [1, 2.5, \"한글\\n\"], \"b\": null, \"c\": true}");
}

// ---------- 노드 쪽 판단: steer·Stall·wait_take(당김)·on_request ----------
#include "mobile_robot_mission/mission_logic.hpp"

TEST(MissionLogic, SteerAndStallMatchPython)
{
  const Json & n = golden().get("node");
  for (const auto & c : n.get("steer").arr()) {
    auto r = mm::steer({c[0][0].num(), c[0][1].num()}, c[1].num());
    EXPECT_NEAR(r.first, c[2][0].num(), 1e-12);
    EXPECT_NEAR(r.second, c[2][1].num(), 1e-12);
  }
  for (const auto & s : n.get("stall").arr()) {
    mm::Stall st(1.5, s.get("min_move").num());
    for (const auto & e : s.get("seq").arr()) {
      if (e[2].is_null()) {
        st.pause();
        continue;
      }
      EXPECT_EQ(st.stuck(e[0].num(), e[1].num()), e[2].b());
    }
  }
}

TEST(MissionLogic, WaitTakeMatchesPython)
{
  int n = 0;
  for (const auto & c : golden().get("node").get("wait_take").arr()) {
    double t = 5000.0;
    int it = 0;
    size_t si = 0;
    int conf_at = static_cast<int>(c.get("confirm_at").num()), cancel_at = static_cast<int>(c.get("cancel_at").num());
    Json logs = Json::array(), reminded = Json::array();
    mm::PullParams p;
    p.use_pull = c.get("use_pull").b();
    mm::TakeHooks h;
    h.now = [&]() {return t;};
    h.cancelled = [&]() {return it == cancel_at;};
    h.confirm_wait = [&](double s) {
        t += s;
        bool hit = it == conf_at;
        ++it;
        return hit;
      };
    h.sense = [&]() {
        EXPECT_LT(si, c.get("sense").size()) << "파이썬보다 더 읽음";
        return si < c.get("sense").size() ? c.get("sense")[si++] : Json::object();
      };
    auto add = [&](const char * k) {
        return [&logs, k](const std::string & s) {logs.push(arr({k, s}));};
      };
    h.log = add("log");
    h.info = add("info");
    h.diag = add("diag");
    double timeout = c.get("timeout").num();
    std::string got = mm::wait_take(p, h, timeout, timeout / 2, [&]() {reminded.push(it);});
    std::string where = c.get("kind").str() + " #" + std::to_string(n);
    EXPECT_EQ(got, c.get("got").str()) << where;
    EXPECT_EQ(si, c.get("sense").size()) << where;
    std::string why;
    EXPECT_TRUE(close(logs, c.get("logs"), why)) << where << " " << why;
    EXPECT_TRUE(close(reminded, c.get("reminded"), why)) << where << " " << why;
    ++n;
  }
  EXPECT_EQ(n, 200);
}

TEST(MissionLogic, DecideMatchesOnRequest)
{
  int n = 0;
  for (const auto & c : golden().get("node").get("decide").arr()) {
    std::vector<std::string> slots;
    for (const auto & s : c.get("slots").arr()) {slots.push_back(s.str());}
    std::set<std::string> paths;
    for (const auto & s : c.get("paths").arr()) {paths.insert(s.str());}
    std::set<int> ps;
    for (const auto & s : c.get("pslots").arr()) {ps.insert(static_cast<int>(s.num()));}
    auto d = mm::decide(c.get("data").str(), c.get("cur").str(), c.get("busy").b(), slots, ps,
        [&](const std::string & p) {return paths.count(p) > 0;});
    // 파이썬 on_request 가 한 일 (가짜 self 기록) 과 같은 모양으로
    Json rec = Json::array();
    if (!d.say.empty()) {rec.push(arr({"say", d.say}));}
    if (!d.log.empty()) {rec.push(arr({"log", d.log}));}
    if (d.act == "cancel") {
      rec.push(arr({"cancel"}));
      rec.push(arr({"arm_stop"}));
    } else if (d.act == "confirm") {
      rec.push(arr({"confirm"}));
    } else if (d.act == "recover") {
      rec.push(arr({"start"}));
    } else if (d.act == "fetch") {
      rec.push(arr({"fetch", d.tool, d.slot ? Json(*d.slot) : Json(), d.pick, d.policy}));
      rec.push(arr({"start"}));
    } else if (d.act == "store") {
      rec.push(arr({"store", d.tool, Json(*d.slot), d.pick}));
      rec.push(arr({"start"}));
    } else if (d.act == "home") {
      rec.push(arr({"home"}));
    }
    std::string why;
    EXPECT_TRUE(close(rec, c.get("rec"), why)) << c.get("data").str() << " [" << c.get("cur").str() << "] " << why
                                               << " C++ " << rec.dump() << " 파이썬 " << c.get("rec").dump();
    ++n;
  }
  EXPECT_EQ(n, 600);
  EXPECT_EQ(mm::parse_policy_slots("1,2"), (std::set<int>{1, 2}));
  EXPECT_EQ(mm::parse_policy_slots("[1, 2]"), (std::set<int>{1, 2}));
  EXPECT_EQ(mm::parse_policy_slots(""), (std::set<int>{}));
  EXPECT_EQ(mm::parse_policy_slots("2"), (std::set<int>{2}));
}
