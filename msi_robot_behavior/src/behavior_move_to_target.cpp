// MoveTo behavior server (C++)
//
// Separated from msi_robot_gui/robot_ui.py (UIController.move_to_target).
// The GUI sends a list of targets through the action "/msi_behavior/move_to";
// this node follows them using /odom and publishes cmd_vel (Twist) or
// ackermann_cmd (AckermannDriveStamped), exactly like the former GUI logic:
//
//   heading_error = atan2(dy, dx) - yaw            (wrapped to [-pi, pi])
//   angular       = clamp(kp_steering * heading_error, +-max_angular)
//   linear        = max_linear
//                   * slow_angle_ratio    if |heading_error| > slow_angle
//                   * slow_distance_ratio if distance < slow_distance
//                   >= min_linear
//   target reached when distance < tolerance -> next target, stop after last.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>

#include "ackermann_msgs/msg/ackermann_drive_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "msi_robot_behavior_interfaces/action/move_to.hpp"

namespace msi_behavior
{

class MoveToServer : public rclcpp::Node
{
public:
  using MoveTo = msi_robot_behavior_interfaces::action::MoveTo;
  using GoalHandle = rclcpp_action::ServerGoalHandle<MoveTo>;

  explicit MoveToServer(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("msi_behavior_move_to", options)
  {
    // Topics / names
    const auto action_name     = declare_parameter<std::string>("action_name", "/msi_behavior/move_to");
    const auto odom_topic      = declare_parameter<std::string>("odom_topic", "/odom");
    const auto cmd_vel_topic   = declare_parameter<std::string>("cmd_vel_topic", "cmd_vel");
    const auto ackermann_topic = declare_parameter<std::string>("ackermann_topic", "ackermann_cmd");

    // Loop
    const double rate = declare_parameter<double>("control_rate", 20.0);   // Hz
    odom_timeout_     = declare_parameter<double>("odom_timeout", 1.0);    // s

    // Defaults (used when a goal field is <= 0); same values as the old GUI
    def_max_linear_   = declare_parameter<double>("max_linear", 5.0);
    def_max_angular_  = declare_parameter<double>("max_angular", 75.0 * M_PI / 180.0);
    def_min_linear_   = declare_parameter<double>("min_linear", 0.2);
    def_kp_steering_  = declare_parameter<double>("kp_steering", 2.0);
    def_tolerance_    = declare_parameter<double>("tolerance", 0.2);
    slow_angle_          = declare_parameter<double>("slow_angle", 0.5);          // rad
    slow_angle_ratio_    = declare_parameter<double>("slow_angle_ratio", 0.5);
    slow_distance_       = declare_parameter<double>("slow_distance", 1.0);       // m
    slow_distance_ratio_ = declare_parameter<double>("slow_distance_ratio", 0.4);

    twist_pub_ = create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic, 10);
    ackermann_pub_ = create_publisher<ackermann_msgs::msg::AckermannDriveStamped>(ackermann_topic, 10);

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic, 10, [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {on_odom(msg);});

    action_server_ = rclcpp_action::create_server<MoveTo>(
      this, action_name,
      [this](const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const MoveTo::Goal> goal) {
        return handle_goal(uuid, goal);
      },
      [this](const std::shared_ptr<GoalHandle> gh) {return handle_cancel(gh);},
      [this](const std::shared_ptr<GoalHandle> gh) {handle_accepted(gh);});

    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / std::max(rate, 1.0)), [this]() {control_step();});

    RCLCPP_INFO(get_logger(), "MoveTo server ready: action=%s odom=%s cmd_vel=%s ackermann=%s",
      action_name.c_str(), odom_topic.c_str(), cmd_vel_topic.c_str(), ackermann_topic.c_str());
  }

private:
  // ---------------------------------------------------------------- action
  rclcpp_action::GoalResponse handle_goal(
    const rclcpp_action::GoalUUID &, std::shared_ptr<const MoveTo::Goal> goal)
  {
    if (goal->targets.empty()) {
      RCLCPP_WARN(get_logger(), "Rejected MoveTo goal: no targets");
      return rclcpp_action::GoalResponse::REJECT;
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handle_cancel(const std::shared_ptr<GoalHandle>)
  {
    RCLCPP_INFO(get_logger(), "MoveTo cancel requested");
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void handle_accepted(const std::shared_ptr<GoalHandle> gh)
  {
    std::lock_guard<std::mutex> lock(mutex_);

    // A new goal replaces the running one (GUI re-sends the whole remaining route
    // when targets are added while moving).
    if (active_ && active_ != gh) {
      auto result = std::make_shared<MoveTo::Result>();
      result->success = false;
      result->reached = index_;
      if (active_->is_canceling()) {
        result->message = "canceled";
        active_->canceled(result);
      } else {
        result->message = "preempted by a new goal";
        active_->abort(result);
      }
    }

    const auto goal = gh->get_goal();
    max_linear_  = pick(goal->max_linear, def_max_linear_);
    max_angular_ = pick(goal->max_angular, def_max_angular_);
    min_linear_  = pick(goal->min_linear, def_min_linear_);
    kp_steering_ = pick(goal->kp_steering, def_kp_steering_);
    tolerance_   = pick(goal->tolerance, def_tolerance_);
    acceleration_ = std::max(0.0, static_cast<double>(goal->acceleration));
    use_ackermann_ = (goal->drive_mode == "Ackermann");

    active_ = gh;
    index_ = 0;

    RCLCPP_INFO(get_logger(), "MoveTo goal accepted: %zu target(s), mode=%s, first=(%.2f, %.2f)",
      goal->targets.size(), use_ackermann_ ? "Ackermann" : "Twist",
      goal->targets[0].x, goal->targets[0].y);
  }

  // ---------------------------------------------------------------- odom
  void on_odom(const nav_msgs::msg::Odometry::ConstSharedPtr & msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto & q = msg->pose.pose.orientation;
    odom_x_ = msg->pose.pose.position.x;
    odom_y_ = msg->pose.pose.position.y;
    odom_yaw_ = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    last_odom_ = now();
    odom_received_ = true;
  }

  // ---------------------------------------------------------------- control
  void control_step()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!active_) {return;}

    auto result = std::make_shared<MoveTo::Result>();
    const auto goal = active_->get_goal();

    if (active_->is_canceling()) {
      publish_cmd(0.0, 0.0);
      result->success = false;
      result->reached = index_;
      result->message = "canceled";
      active_->canceled(result);
      active_.reset();
      RCLCPP_INFO(get_logger(), "MoveTo canceled");
      return;
    }

    if (!odom_received_ || (now() - last_odom_).seconds() > odom_timeout_) {
      publish_cmd(0.0, 0.0);
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "MoveTo waiting for odometry...");
      return;
    }

    const auto & target = goal->targets[index_];
    const double dx = target.x - odom_x_;
    const double dy = target.y - odom_y_;
    const double distance = std::hypot(dx, dy);

    auto feedback = std::make_shared<MoveTo::Feedback>();

    if (distance < tolerance_) {
      RCLCPP_INFO(get_logger(), "Reached target %u/%zu (%.2f, %.2f)",
        index_ + 1, goal->targets.size(), target.x, target.y);
      ++index_;
      if (index_ >= goal->targets.size()) {
        publish_cmd(0.0, 0.0);
        result->success = true;
        result->reached = index_;
        result->message = "all targets reached";
        active_->succeed(result);
        active_.reset();
        RCLCPP_INFO(get_logger(), "MoveTo finished");
        return;
      }
      // keep driving (no stop) -> next cycle steers toward the next target
      const auto & next = goal->targets[index_];
      feedback->current_index = index_;
      feedback->current_target = next;
      feedback->distance = static_cast<float>(std::hypot(next.x - odom_x_, next.y - odom_y_));
      feedback->linear = static_cast<float>(last_linear_);
      feedback->angular = static_cast<float>(last_angular_);
      active_->publish_feedback(feedback);
      return;
    }

    // heading error
    double angle_error = std::atan2(dy, dx) - odom_yaw_;
    angle_error = std::atan2(std::sin(angle_error), std::cos(angle_error));

    double angular = std::clamp(angle_error * kp_steering_, -max_angular_, max_angular_);
    double linear = max_linear_;
    if (std::fabs(angle_error) > slow_angle_) {linear *= slow_angle_ratio_;}
    if (distance < slow_distance_) {linear *= slow_distance_ratio_;}
    if (linear < min_linear_) {linear = min_linear_;}

    publish_cmd(linear, angular);

    feedback->current_index = index_;
    feedback->current_target = target;
    feedback->distance = static_cast<float>(distance);
    feedback->linear = static_cast<float>(last_linear_);
    feedback->angular = static_cast<float>(last_angular_);
    active_->publish_feedback(feedback);
  }

  void publish_cmd(double linear, double angular)
  {
    // same 2-decimal rounding as the GUI did
    last_linear_ = std::round(linear * 100.0) / 100.0;
    last_angular_ = std::round(angular * 100.0) / 100.0;

    if (use_ackermann_) {
      ackermann_msgs::msg::AckermannDriveStamped msg;
      msg.header.frame_id = "ackermann";
      msg.header.stamp = now();
      msg.drive.speed = static_cast<float>(last_linear_);
      msg.drive.acceleration = static_cast<float>(acceleration_);
      msg.drive.steering_angle = static_cast<float>(last_angular_);
      ackermann_pub_->publish(msg);
    } else {
      geometry_msgs::msg::Twist msg;
      msg.linear.x = last_linear_;
      msg.angular.z = last_angular_;
      twist_pub_->publish(msg);
    }
  }

  static double pick(float value, double fallback)
  {
    return value > 0.0f ? static_cast<double>(value) : fallback;
  }

  // ---------------------------------------------------------------- members
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr twist_pub_;
  rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr ackermann_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp_action::Server<MoveTo>::SharedPtr action_server_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::mutex mutex_;
  std::shared_ptr<GoalHandle> active_;
  uint32_t index_{0};

  double odom_x_{0.0}, odom_y_{0.0}, odom_yaw_{0.0};
  rclcpp::Time last_odom_;
  bool odom_received_{false};
  double odom_timeout_{1.0};

  double def_max_linear_, def_max_angular_, def_min_linear_, def_kp_steering_, def_tolerance_;
  double slow_angle_, slow_angle_ratio_, slow_distance_, slow_distance_ratio_;

  double max_linear_{0.0}, max_angular_{0.0}, min_linear_{0.0}, kp_steering_{0.0}, tolerance_{0.2};
  double acceleration_{0.0};
  bool use_ackermann_{false};
  double last_linear_{0.0}, last_angular_{0.0};
};

}  // namespace msi_behavior

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<msi_behavior::MoveToServer>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
