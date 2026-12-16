// ① 입구층: main_service ↔ 오픈암 모듈 (도메인 51, 밖으로는 factory_interfaces 만)
//
//  /openarm/task/command (TaskCommand) → type load_tool 이면 mission_node 의 LoadTool action 으로
//  /openarm/task/event   (TaskEvent)   ← ACCEPTED → RUNNING(stage 바뀔 때) → SUCCEEDED/FAILED/CANCELED
//  /openarm/state        (ModuleState) ← state_period_s 마다 + 바뀔 때
// 규칙 (factory_interfaces/README.md): 모르는 type → REJECTED, 같은 task_id 는 한 번만,
// cancel → 큐에 있으면 빼고 CANCELED, 하던 작업이면 action cancel (안전한 데까지 마치고 끝)
#include <deque>
#include <map>
#include <memory>
#include <set>
#include <string>

#include "factory_interfaces/msg/module_state.hpp"
#include "factory_interfaces/msg/task_command.hpp"
#include "factory_interfaces/msg/task_event.hpp"
#include "openarm_robot_interfaces/action/load_tool.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

using namespace std::chrono_literals;
using factory_interfaces::msg::ModuleState;
using factory_interfaces::msg::TaskCommand;
using factory_interfaces::msg::TaskEvent;
using LoadTool = openarm_robot_interfaces::action::LoadTool;
using LoadH = rclcpp_action::ClientGoalHandle<LoadTool>;

class LinkNode : public rclcpp::Node
{
public:
  LinkNode()
  : Node("link_node")
  {
    module_ = declare_parameter("module_id", std::string("openarm"));
    station_ = declare_parameter("station_id", std::string(""));
    double period = declare_parameter("state_period_s", 1.0);

    const std::string ns = "/" + module_;
    sub_ = create_subscription<TaskCommand>(
      ns + "/task/command", rclcpp::QoS(20).reliable(),
      [this](TaskCommand::ConstSharedPtr c) {on_cmd(*c);});
    ev_pub_ = create_publisher<TaskEvent>(ns + "/task/event", rclcpp::QoS(50).reliable());
    st_pub_ = create_publisher<ModuleState>(ns + "/state", rclcpp::QoS(1).reliable().transient_local());
    ac_ = rclcpp_action::create_client<LoadTool>(this, "mission_node/load_tool");

    state_timer_ = create_wall_timer(std::chrono::duration<double>(period), [this] {pub_state();});
    next_timer_ = create_wall_timer(1s, [this] {next();});  // mission_node 가 늦게 뜬 경우 다시 시도
    RCLCPP_INFO(get_logger(), "%s/task/command 대기", ns.c_str());
  }

private:
  // ---------------------------------------------------------------- 보내기
  TaskEvent event(const std::string & task_id, uint8_t state, const std::string & stage = "",
    float progress = -1.0f, const std::string & message = "")
  {
    TaskEvent e;
    e.stamp = now();
    e.task_id = task_id;
    e.module_id = module_;
    e.state = state;
    e.stage = stage;
    e.progress = progress;
    e.message = message;
    ev_pub_->publish(e);
    if (state >= TaskEvent::SUCCEEDED) {done_[task_id] = e;}
    return e;
  }

  void pub_state()
  {
    ModuleState s;
    s.stamp = now();
    s.module_id = module_;
    s.station_id = station_;
    s.state = state_;
    s.task_id = cur_ ? cur_->task_id : "";
    s.queue_len = static_cast<uint32_t>(queue_.size() + (cur_ ? 1 : 0));
    s.message = msg_;
    st_pub_->publish(s);
  }

  void set_state(uint8_t st, const std::string & m = "")
  {
    state_ = st;
    msg_ = m;
    pub_state();
  }

  // ---------------------------------------------------------------- 받기
  void on_cmd(const TaskCommand & c)
  {
    if (!c.module_id.empty() && c.module_id != module_) {return;}
    auto d = done_.find(c.task_id);
    if (d != done_.end()) {ev_pub_->publish(d->second); return;}  // 재전송: 끝 상태만 다시
    if (seen_.count(c.task_id)) {return;}
    seen_.insert(c.task_id);
    if (c.type == "cancel") {cancel(c); return;}
    if (c.type != "load_tool") {
      event(c.task_id, TaskEvent::REJECTED, "", -1.0f, "모르는 type: " + c.type);
      return;
    }
    if (c.tool.empty()) {
      event(c.task_id, TaskEvent::REJECTED, "", -1.0f, "tool 이 비었음");
      return;
    }
    event(c.task_id, TaskEvent::ACCEPTED, "queued", 0.0f);
    queue_.push_back(std::make_shared<TaskCommand>(c));
    next();
  }

  void cancel(const TaskCommand & c)
  {
    const auto & t = c.target_task_id;
    for (auto it = queue_.begin(); it != queue_.end(); ++it) {
      if ((*it)->task_id == t) {
        queue_.erase(it);
        event(t, TaskEvent::CANCELED, "", -1.0f, "시작 전 취소");
        event(c.task_id, TaskEvent::SUCCEEDED, "cancel");
        pub_state();
        return;
      }
    }
    if (cur_ && cur_->task_id == t && goal_) {
      RCLCPP_INFO(get_logger(), "취소 요청 %s (하던 동작은 안전한 데까지)", t.c_str());
      ac_->async_cancel_goal(goal_);
    }
    event(c.task_id, TaskEvent::SUCCEEDED, "cancel");
    pub_state();
  }

  // ---------------------------------------------------------------- 실행
  void next()
  {
    if (cur_ || queue_.empty()) {return;}
    if (!ac_->action_server_is_ready()) {
      set_state(ModuleState::WAITING, "mission_node 없음");
      return;
    }
    cur_ = queue_.front();
    queue_.pop_front();
    last_stage_.clear();
    LoadTool::Goal g;
    g.task_id = cur_->task_id;
    g.tool = cur_->tool;
    g.slot = cur_->slot;
    set_state(ModuleState::RUNNING, cur_->tool + " 적재");

    rclcpp_action::Client<LoadTool>::SendGoalOptions o;
    o.goal_response_callback = [this](LoadH::SharedPtr h) {
        if (!h) {finish(TaskEvent::FAILED, "mission_node 거절"); return;}
        goal_ = h;
      };
    o.feedback_callback = [this](LoadH::SharedPtr, const std::shared_ptr<const LoadTool::Feedback> fb) {
        if (cur_ && fb->stage != last_stage_) {
          last_stage_ = fb->stage;
          event(cur_->task_id, TaskEvent::RUNNING, fb->stage, fb->progress);
        }
      };
    o.result_callback = [this](const LoadH::WrappedResult & r) {
        uint8_t st = TaskEvent::FAILED;
        if (r.code == rclcpp_action::ResultCode::SUCCEEDED && r.result && r.result->ok) {
          st = TaskEvent::SUCCEEDED;
        } else if (r.code == rclcpp_action::ResultCode::CANCELED) {
          st = TaskEvent::CANCELED;
        }
        finish(st, r.result ? r.result->message : "");
      };
    ac_->async_send_goal(g, o);
  }

  void finish(uint8_t st, const std::string & message)
  {
    if (!cur_) {return;}
    event(cur_->task_id, st, last_stage_, st == TaskEvent::SUCCEEDED ? 1.0f : -1.0f, message);
    cur_.reset();
    goal_.reset();
    set_state(ModuleState::IDLE, message);
    next();
  }

  std::string module_, station_, msg_, last_stage_;
  uint8_t state_ = ModuleState::IDLE;
  std::deque<std::shared_ptr<TaskCommand>> queue_;
  std::shared_ptr<TaskCommand> cur_;
  LoadH::SharedPtr goal_;
  std::map<std::string, TaskEvent> done_;
  std::set<std::string> seen_;

  rclcpp::Subscription<TaskCommand>::SharedPtr sub_;
  rclcpp::Publisher<TaskEvent>::SharedPtr ev_pub_;
  rclcpp::Publisher<ModuleState>::SharedPtr st_pub_;
  rclcpp_action::Client<LoadTool>::SharedPtr ac_;
  rclcpp::TimerBase::SharedPtr state_timer_, next_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LinkNode>());
  rclcpp::shutdown();
  return 0;
}
