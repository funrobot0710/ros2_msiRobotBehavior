// algorithm_task: task dispatcher (C++)
//
// Receives commands from msi_robot_gui through the action "/msi_algorithm/task"
// (msi_robot_behavior_interfaces/action/Task) and decides which behavior runs it:
//
//   task "move_to"     -> behavior_move_to_target (action /msi_behavior/move_to)
//   task "path_follow" -> behavior_path_follow    (action /msi_behavior/path_follow)
//   task "stop"        -> cancel the running behavior, succeed immediately
//   anything else      -> goal rejected
//
// Only one task runs at a time. A new task replaces the running one (the old
// task goal is aborted with "preempted"). Canceling the task goal cancels the
// behavior; the task reports CANCELED once the behavior confirms (or after
// cancel_timeout).
//
// Adding a behavior: write a class derived from ActionAdapter<YourAction> (see
// MoveToAdapter / PathFollowAdapter) that converts the Task goal and the
// behavior feedback, then register it in AlgorithmTask's constructor with
// add_behavior().
//
// All callbacks run in one single-threaded executor, so no locking is needed.

#include <chrono>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "msi_robot_behavior_interfaces/action/move_to.hpp"
#include "msi_robot_behavior_interfaces/action/path_follow.hpp"
#include "msi_robot_behavior_interfaces/action/task.hpp"

namespace msi_behavior
{

using Task = msi_robot_behavior_interfaces::action::Task;
using TaskGoalHandle = rclcpp_action::ServerGoalHandle<Task>;
using rclcpp_action::ResultCode;

static constexpr char kStopTask[] = "stop";

// ============================================================================
// Behavior adapter interface
// ============================================================================
class BehaviorAdapter
{
public:
  using FeedbackFn = std::function<void (std::shared_ptr<Task::Feedback>)>;
  using DoneFn = std::function<void (ResultCode, std::shared_ptr<Task::Result>)>;

  virtual ~BehaviorAdapter() = default;

  // Task name handled by this behavior (Task.goal.task).
  virtual std::string name() const = 0;
  // Human readable name of the behavior node, used in error messages.
  virtual std::string server_name() const = 0;
  // True when the behavior node is reachable.
  virtual bool ready() const = 0;
  // Empty string if the goal is acceptable, otherwise the reason to reject it.
  virtual std::string validate(const Task::Goal & goal) const = 0;
  // Start the behavior. A running behavior of this adapter is replaced.
  // done() must be called exactly once per start(), feedback() any number of times.
  virtual void start(const Task::Goal & goal, FeedbackFn feedback, DoneFn done) = 0;
  // Ask the running behavior (if any) to stop; its done() follows.
  virtual void cancel() = 0;
};

// ============================================================================
// Generic adapter for a behavior node that is an action server.
// ActionT::Result must have: bool success, uint32 reached, string message.
// Derived classes convert the Task goal / behavior feedback.
// ============================================================================
template<class ActionT>
class ActionAdapter : public BehaviorAdapter
{
public:
  using Client = rclcpp_action::Client<ActionT>;
  using GoalHandle = rclcpp_action::ClientGoalHandle<ActionT>;

  ActionAdapter(
    rclcpp::Node * node, const std::string & task_name, const std::string & node_name,
    const std::string & action_name)
  : task_name_(task_name), node_name_(node_name), action_name_(action_name),
    client_(rclcpp_action::create_client<ActionT>(node, action_name))
  {
  }

  std::string name() const override {return task_name_;}
  std::string server_name() const override {return node_name_ + " (" + action_name_ + ")";}
  bool ready() const override {return client_->action_server_is_ready();}

  std::string validate(const Task::Goal & goal) const override
  {
    return goal.targets.empty() ? task_name_ + " needs at least one target" : "";
  }

  void start(const Task::Goal & task, FeedbackFn feedback, DoneFn done) override
  {
    // the behavior node itself preempts its previous goal
    auto run = std::make_shared<Run>();
    run_ = run;

    typename Client::SendGoalOptions opts;
    opts.goal_response_callback = [this, run, done](typename GoalHandle::SharedPtr gh) {
        if (!gh) {
          if (run_ == run) {run_.reset();}
          done(ResultCode::ABORTED, make_result(false, 0, "goal rejected by " + server_name()));
          return;
        }
        run->handle = gh;
        if (run->cancel_requested) {cancel_handle(gh);}
      };
    opts.feedback_callback = [this, feedback](
      typename GoalHandle::SharedPtr, const std::shared_ptr<const typename ActionT::Feedback> fb) {
        auto out = std::make_shared<Task::Feedback>();
        out->task = task_name_;
        convert_feedback(*fb, *out);
        feedback(out);
      };
    opts.result_callback = [this, run, done](const typename GoalHandle::WrappedResult & wr) {
        if (run_ == run) {run_.reset();}
        if (wr.result) {
          done(wr.code, make_result(wr.result->success, wr.result->reached, wr.result->message));
        } else {
          done(wr.code, make_result(false, 0, task_name_ + " finished without result"));
        }
      };
    client_->async_send_goal(make_goal(task), opts);
  }

  void cancel() override
  {
    if (!run_) {return;}
    auto run = run_;
    run_.reset();
    run->cancel_requested = true;           // goal response not received yet -> cancel on arrival
    if (run->handle) {cancel_handle(run->handle);}
  }

protected:
  virtual typename ActionT::Goal make_goal(const Task::Goal & task) const = 0;
  virtual void convert_feedback(const typename ActionT::Feedback & in, Task::Feedback & out) const = 0;

private:
  struct Run
  {
    typename GoalHandle::SharedPtr handle;
    bool cancel_requested{false};
  };

  void cancel_handle(const typename GoalHandle::SharedPtr & gh)
  {
    try {
      client_->async_cancel_goal(gh);
    } catch (const rclcpp_action::exceptions::UnknownGoalHandleError &) {
      // already finished
    }
  }

  std::shared_ptr<Task::Result> make_result(bool ok, uint32_t reached, const std::string & msg) const
  {
    auto r = std::make_shared<Task::Result>();
    r->success = ok;
    r->task = task_name_;
    r->reached = reached;
    r->message = msg;
    return r;
  }

  std::string task_name_, node_name_, action_name_;
  typename Client::SharedPtr client_;
  std::shared_ptr<Run> run_;
};

// ============================================================================
// move_to -> behavior_move_to_target
// ============================================================================
class MoveToAdapter : public ActionAdapter<msi_robot_behavior_interfaces::action::MoveTo>
{
public:
  using MoveTo = msi_robot_behavior_interfaces::action::MoveTo;

  MoveToAdapter(rclcpp::Node * node, const std::string & action_name)
  : ActionAdapter(node, "move_to", "behavior_move_to_target", action_name) {}

protected:
  MoveTo::Goal make_goal(const Task::Goal & task) const override
  {
    MoveTo::Goal goal;
    goal.targets = task.targets;
    goal.drive_mode = task.drive_mode;
    goal.max_linear = task.max_linear;
    goal.max_angular = task.max_angular;
    goal.min_linear = task.min_linear;
    goal.kp_steering = task.kp_steering;
    goal.tolerance = task.tolerance;
    goal.acceleration = task.acceleration;
    return goal;
  }

  void convert_feedback(const MoveTo::Feedback & in, Task::Feedback & out) const override
  {
    out.current_index = in.current_index;
    out.current_target = in.current_target;
    out.distance = in.distance;
    out.linear = in.linear;
    out.angular = in.angular;
  }
};

// ============================================================================
// path_follow -> behavior_path_follow
// ============================================================================
class PathFollowAdapter : public ActionAdapter<msi_robot_behavior_interfaces::action::PathFollow>
{
public:
  using PathFollow = msi_robot_behavior_interfaces::action::PathFollow;

  PathFollowAdapter(rclcpp::Node * node, const std::string & action_name)
  : ActionAdapter(node, "path_follow", "behavior_path_follow", action_name) {}

protected:
  PathFollow::Goal make_goal(const Task::Goal & task) const override
  {
    PathFollow::Goal goal;
    goal.path = task.targets;
    goal.drive_mode = task.drive_mode;
    goal.max_linear = task.max_linear;
    goal.max_angular = task.max_angular;
    goal.min_linear = task.min_linear;
    goal.kp_steering = task.kp_steering;
    goal.tolerance = task.tolerance;
    goal.acceleration = task.acceleration;
    goal.lookahead = task.lookahead;
    return goal;
  }

  void convert_feedback(const PathFollow::Feedback & in, Task::Feedback & out) const override
  {
    out.current_index = in.current_index;
    out.current_target = in.current_target;
    out.distance = in.distance;
    out.remaining = in.remaining;
    out.linear = in.linear;
    out.angular = in.angular;
  }
};

// ============================================================================
// Dispatcher node
// ============================================================================
class AlgorithmTask : public rclcpp::Node
{
public:
  explicit AlgorithmTask(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("msi_algorithm_task", options)
  {
    const auto task_action = declare_parameter<std::string>("task_action_name", "/msi_algorithm/task");
    const auto move_to_action = declare_parameter<std::string>("move_to_action_name", "/msi_behavior/move_to");
    const auto path_follow_action =
      declare_parameter<std::string>("path_follow_action_name", "/msi_behavior/path_follow");
    cancel_timeout_ = declare_parameter<double>("cancel_timeout", 2.0);   // s

    // ---- registered behaviors ----
    add_behavior(std::make_shared<MoveToAdapter>(this, move_to_action));
    add_behavior(std::make_shared<PathFollowAdapter>(this, path_follow_action));

    server_ = rclcpp_action::create_server<Task>(
      this, task_action,
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const Task::Goal> goal) {
        return handle_goal(goal);
      },
      [this](const std::shared_ptr<TaskGoalHandle> gh) {return handle_cancel(gh);},
      [this](const std::shared_ptr<TaskGoalHandle> gh) {handle_accepted(gh);});

    watchdog_ = create_wall_timer(std::chrono::milliseconds(100), [this]() {check_cancel_timeout();});

    std::string names = kStopTask;
    for (const auto & kv : behaviors_) {names += ", " + kv.first;}
    RCLCPP_INFO(get_logger(), "algorithm_task ready: action=%s, tasks: %s",
      task_action.c_str(), names.c_str());
  }

private:
  struct Active
  {
    std::shared_ptr<TaskGoalHandle> gh;
    std::shared_ptr<BehaviorAdapter> behavior;
    uint64_t seq{0};
    std::optional<rclcpp::Time> cancel_since;
  };

  void add_behavior(const std::shared_ptr<BehaviorAdapter> & b) {behaviors_[b->name()] = b;}

  // ---------------------------------------------------------------- action server
  rclcpp_action::GoalResponse handle_goal(const std::shared_ptr<const Task::Goal> & goal)
  {
    if (goal->task == kStopTask) {return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;}

    const auto it = behaviors_.find(goal->task);
    if (it == behaviors_.end()) {
      RCLCPP_WARN(get_logger(), "Rejected task '%s': unknown task", goal->task.c_str());
      return rclcpp_action::GoalResponse::REJECT;
    }
    const auto error = it->second->validate(*goal);
    if (!error.empty()) {
      RCLCPP_WARN(get_logger(), "Rejected task '%s': %s", goal->task.c_str(), error.c_str());
      return rclcpp_action::GoalResponse::REJECT;
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handle_cancel(const std::shared_ptr<TaskGoalHandle> & gh)
  {
    if (active_ && active_->gh == gh) {
      RCLCPP_INFO(get_logger(), "Cancel task '%s'", active_->behavior->name().c_str());
      active_->cancel_since = now();
      active_->behavior->cancel();      // its done() reports CANCELED to the GUI
    }
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void handle_accepted(const std::shared_ptr<TaskGoalHandle> & gh)
  {
    const auto goal = gh->get_goal();
    const std::string & name = goal->task;
    ++seq_;

    // ---- replace the running task ----
    if (active_) {
      auto prev = active_;
      active_.reset();
      // same behavior: the new goal preempts it inside the behavior node; otherwise stop it
      if (prev->behavior->name() != name) {prev->behavior->cancel();}
      finish(prev, ResultCode::ABORTED, make_result(false, prev->behavior->name(),
        "preempted by task '" + name + "'"));
    }

    // ---- stop ----
    if (name == kStopTask) {
      RCLCPP_INFO(get_logger(), "Task 'stop'");
      gh->succeed(make_result(true, name, "stopped"));
      return;
    }

    // ---- behavior ----
    auto behavior = behaviors_.at(name);
    if (!behavior->ready()) {
      const auto msg = behavior->server_name() + " is not running";
      RCLCPP_ERROR(get_logger(), "Task '%s' aborted: %s", name.c_str(), msg.c_str());
      gh->abort(make_result(false, name, msg));
      return;
    }

    active_ = std::make_shared<Active>();
    active_->gh = gh;
    active_->behavior = behavior;
    active_->seq = seq_;
    const uint64_t seq = seq_;

    RCLCPP_INFO(get_logger(), "Task '%s' -> %s (%zu target(s))",
      name.c_str(), behavior->server_name().c_str(), goal->targets.size());

    behavior->start(*goal,
      [this, seq](std::shared_ptr<Task::Feedback> fb) {
        if (active_ && active_->seq == seq) {active_->gh->publish_feedback(fb);}
      },
      [this, seq](ResultCode code, std::shared_ptr<Task::Result> result) {
        if (!active_ || active_->seq != seq) {return;}   // stale (task already replaced)
        auto a = active_;
        active_.reset();
        finish(a, code, result);
      });
  }

  // ---------------------------------------------------------------- helpers
  void finish(const std::shared_ptr<Active> & a, ResultCode code, std::shared_ptr<Task::Result> result)
  {
    if (!a->gh->is_active()) {return;}
    const auto & name = a->behavior->name();
    if (a->gh->is_canceling()) {
      result->success = false;
      a->gh->canceled(result);
      RCLCPP_INFO(get_logger(), "Task '%s' canceled", name.c_str());
    } else if (code == ResultCode::SUCCEEDED) {
      a->gh->succeed(result);
      RCLCPP_INFO(get_logger(), "Task '%s' succeeded: %s", name.c_str(), result->message.c_str());
    } else {
      result->success = false;
      a->gh->abort(result);
      RCLCPP_WARN(get_logger(), "Task '%s' aborted: %s", name.c_str(), result->message.c_str());
    }
  }

  void check_cancel_timeout()
  {
    if (!active_ || !active_->cancel_since) {return;}
    if ((now() - *active_->cancel_since).seconds() < cancel_timeout_) {return;}
    auto a = active_;
    active_.reset();
    RCLCPP_WARN(get_logger(), "%s did not confirm cancel within %.1f s",
      a->behavior->server_name().c_str(), cancel_timeout_);
    finish(a, ResultCode::CANCELED, make_result(false, a->behavior->name(), "cancel not confirmed by behavior"));
  }

  static std::shared_ptr<Task::Result> make_result(bool ok, const std::string & task, const std::string & msg)
  {
    auto r = std::make_shared<Task::Result>();
    r->success = ok;
    r->task = task;
    r->message = msg;
    return r;
  }

  // ---------------------------------------------------------------- members
  std::map<std::string, std::shared_ptr<BehaviorAdapter>> behaviors_;
  rclcpp_action::Server<Task>::SharedPtr server_;
  rclcpp::TimerBase::SharedPtr watchdog_;
  std::shared_ptr<Active> active_;
  uint64_t seq_{0};
  double cancel_timeout_{2.0};
};

}  // namespace msi_behavior

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<msi_behavior::AlgorithmTask>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
