// PathFollow behavior server (C++)
//
// Receives a path (list of points, odom/world frame) through the action
// "/msi_behavior/path_follow" (normally from algorithm_task, task "path_follow",
// sent by the GUI "Assign path" button) and drives through all points without
// stopping at the intermediate ones:
//
//   path      = [robot position when the goal starts] + goal.path
//   progress  = closest point of the path to the robot (searched forward only,
//               so the robot never jumps back on crossing paths)
//   lookahead = point `lookahead` metres further along the path
//   heading_error = atan2(lookahead - robot) - yaw  (wrapped to [-pi, pi])
//   angular   = clamp(kp_steering * heading_error, +-max_angular)
//   linear    = max_linear
//               * slow_angle_ratio    if |heading_error| > slow_angle
//               * slow_distance_ratio if remaining path length < slow_distance
//               >= min_linear
//   finished when the last point is the next one and distance < tolerance.
//
// Output: cmd_vel (Twist) or ackermann_cmd (AckermannDriveStamped, drive_mode
// "Ackermann"), same as behavior_move_to_target.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "ackermann_msgs/msg/ackermann_drive_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "msi_robot_behavior_interfaces/action/path_follow.hpp"

namespace msi_behavior
{

class PathFollowServer : public rclcpp::Node
{
public:
  using PathFollow = msi_robot_behavior_interfaces::action::PathFollow;
  using GoalHandle = rclcpp_action::ServerGoalHandle<PathFollow>;

  explicit PathFollowServer(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("msi_behavior_path_follow", options)
  {
    const auto action_name     = declare_parameter<std::string>("action_name", "/msi_behavior/path_follow");
    const auto odom_topic      = declare_parameter<std::string>("odom_topic", "/odom");
    const auto cmd_vel_topic   = declare_parameter<std::string>("cmd_vel_topic", "cmd_vel");
    const auto ackermann_topic = declare_parameter<std::string>("ackermann_topic", "ackermann_cmd");

    const double rate = declare_parameter<double>("control_rate", 20.0);   // Hz
    odom_timeout_     = declare_parameter<double>("odom_timeout", 1.0);    // s

    // Defaults (used when a goal field is <= 0)
    def_max_linear_   = declare_parameter<double>("max_linear", 5.0);
    def_max_angular_  = declare_parameter<double>("max_angular", 75.0 * M_PI / 180.0);
    def_min_linear_   = declare_parameter<double>("min_linear", 0.2);
    def_kp_steering_  = declare_parameter<double>("kp_steering", 2.0);
    def_tolerance_    = declare_parameter<double>("tolerance", 0.2);
    def_lookahead_    = declare_parameter<double>("lookahead", 1.0);
    slow_angle_          = declare_parameter<double>("slow_angle", 0.5);          // rad
    slow_angle_ratio_    = declare_parameter<double>("slow_angle_ratio", 0.5);
    slow_distance_       = declare_parameter<double>("slow_distance", 1.0);       // m, remaining path
    slow_distance_ratio_ = declare_parameter<double>("slow_distance_ratio", 0.4);

    twist_pub_ = create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic, 10);
    ackermann_pub_ = create_publisher<ackermann_msgs::msg::AckermannDriveStamped>(ackermann_topic, 10);

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic, 10, [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {on_odom(msg);});

    action_server_ = rclcpp_action::create_server<PathFollow>(
      this, action_name,
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const PathFollow::Goal> goal) {
        return handle_goal(goal);
      },
      [this](const std::shared_ptr<GoalHandle>) {
        RCLCPP_INFO(get_logger(), "PathFollow cancel requested");
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](const std::shared_ptr<GoalHandle> gh) {handle_accepted(gh);});

    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / std::max(rate, 1.0)), [this]() {control_step();});

    RCLCPP_INFO(get_logger(), "PathFollow server ready: action=%s odom=%s cmd_vel=%s ackermann=%s",
      action_name.c_str(), odom_topic.c_str(), cmd_vel_topic.c_str(), ackermann_topic.c_str());
  }

private:
  struct Pt
  {
    double x, y;
  };

  // ---------------------------------------------------------------- action
  rclcpp_action::GoalResponse handle_goal(const std::shared_ptr<const PathFollow::Goal> & goal)
  {
    if (goal->path.empty()) {
      RCLCPP_WARN(get_logger(), "Rejected PathFollow goal: empty path");
      return rclcpp_action::GoalResponse::REJECT;
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  void handle_accepted(const std::shared_ptr<GoalHandle> gh)
  {
    std::lock_guard<std::mutex> lock(mutex_);

    if (active_ && active_ != gh) {     // a new path replaces the running one
      auto result = std::make_shared<PathFollow::Result>();
      result->success = false;
      result->reached = passed();
      if (active_->is_canceling()) {
        result->message = "canceled";
        active_->canceled(result);
      } else {
        result->message = "preempted by a new goal";
        active_->abort(result);
      }
    }

    const auto goal = gh->get_goal();
    max_linear_   = pick(goal->max_linear, def_max_linear_);
    max_angular_  = pick(goal->max_angular, def_max_angular_);
    min_linear_   = pick(goal->min_linear, def_min_linear_);
    kp_steering_  = pick(goal->kp_steering, def_kp_steering_);
    tolerance_    = pick(goal->tolerance, def_tolerance_);
    lookahead_    = pick(goal->lookahead, def_lookahead_);
    acceleration_ = std::max(0.0, static_cast<double>(goal->acceleration));
    use_ackermann_ = (goal->drive_mode == "Ackermann");

    active_ = gh;
    path_.clear();          // built on the first control step (needs the robot position)
    seg_ = 0;

    double length = 0.0;
    for (size_t i = 1; i < goal->path.size(); ++i) {
      length += std::hypot(goal->path[i].x - goal->path[i - 1].x, goal->path[i].y - goal->path[i - 1].y);
    }
    RCLCPP_INFO(get_logger(),
      "PathFollow goal accepted: %zu point(s), %.2f m between points, mode=%s, lookahead=%.2f m",
      goal->path.size(), length, use_ackermann_ ? "Ackermann" : "Twist", lookahead_);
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

    auto result = std::make_shared<PathFollow::Result>();

    if (active_->is_canceling()) {
      publish_cmd(0.0, 0.0);
      result->success = false;
      result->reached = passed();
      result->message = "canceled";
      active_->canceled(result);
      active_.reset();
      RCLCPP_INFO(get_logger(), "PathFollow canceled");
      return;
    }

    if (!odom_received_ || (now() - last_odom_).seconds() > odom_timeout_) {
      publish_cmd(0.0, 0.0);
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "PathFollow waiting for odometry...");
      return;
    }

    const Pt robot{odom_x_, odom_y_};
    if (path_.empty()) {
      // internal path: [start position] + goal points  ->  goal index i == path_ index i + 1
      path_.push_back(robot);
      for (const auto & p : active_->get_goal()->path) {path_.push_back({p.x, p.y});}
      seg_ = 0;
    }
    const size_t last = path_.size() - 1;

    // ---- progress: closest point on the path, searched forward from seg_ ----
    double t = 0.0;
    update_progress(robot, t);

    // passing an intermediate point within tolerance also counts
    while (seg_ + 1 < last && dist(robot, path_[seg_ + 1]) < tolerance_) {
      ++seg_;
      t = 0.0;
    }

    const Pt & next = path_[seg_ + 1];
    const double to_next = dist(robot, next);

    // ---- finished? ----
    if (seg_ + 1 == last && to_next < tolerance_) {
      publish_cmd(0.0, 0.0);
      result->success = true;
      result->reached = static_cast<uint32_t>(last);
      result->message = "path finished";
      active_->succeed(result);
      active_.reset();
      RCLCPP_INFO(get_logger(), "PathFollow finished (%zu point(s))", last);
      return;
    }

    // ---- lookahead point and remaining length ----
    const Pt proj = lerp(path_[seg_], next, t);
    const Pt goal_pt = lookahead_point(proj, lookahead_);
    double remaining = dist(proj, next);
    for (size_t k = seg_ + 1; k < last; ++k) {remaining += dist(path_[k], path_[k + 1]);}

    // ---- control law ----
    double angle_error = std::atan2(goal_pt.y - robot.y, goal_pt.x - robot.x) - odom_yaw_;
    angle_error = std::atan2(std::sin(angle_error), std::cos(angle_error));

    const double angular = std::clamp(angle_error * kp_steering_, -max_angular_, max_angular_);
    double linear = max_linear_;
    if (std::fabs(angle_error) > slow_angle_) {linear *= slow_angle_ratio_;}
    if (remaining < slow_distance_) {linear *= slow_distance_ratio_;}
    if (linear < min_linear_) {linear = min_linear_;}

    publish_cmd(linear, angular);

    auto feedback = std::make_shared<PathFollow::Feedback>();
    feedback->current_index = static_cast<uint32_t>(seg_);   // goal.path index of `next`
    feedback->current_target.x = next.x;
    feedback->current_target.y = next.y;
    feedback->distance = static_cast<float>(to_next);
    feedback->remaining = static_cast<float>(remaining);
    feedback->linear = static_cast<float>(last_linear_);
    feedback->angular = static_cast<float>(last_angular_);
    active_->publish_feedback(feedback);
  }

  // Closest point to the robot on segments seg_ .. (window ahead); updates seg_, returns t on it.
  void update_progress(const Pt & robot, double & t_out)
  {
    const size_t last = path_.size() - 1;
    const double window = std::max(3.0 * lookahead_, 2.0);   // m of path searched ahead

    double best_d = std::numeric_limits<double>::max();
    size_t best_k = seg_;
    double best_t = 0.0;
    double ahead = 0.0;
    for (size_t k = seg_; k < last; ++k) {
      const Pt & a = path_[k];
      const Pt & b = path_[k + 1];
      const double vx = b.x - a.x, vy = b.y - a.y;
      const double len2 = vx * vx + vy * vy;
      const double t = len2 < 1e-12 ? 1.0 :
        std::clamp(((robot.x - a.x) * vx + (robot.y - a.y) * vy) / len2, 0.0, 1.0);
      const double d = dist(robot, lerp(a, b, t));
      if (d < best_d - 1e-6) {
        best_d = d;
        best_k = k;
        best_t = t;
      }
      ahead += std::sqrt(len2);
      if (ahead > window) {break;}
    }
    // reaching the end of an intermediate segment == standing on the next one
    if (best_t >= 1.0 && best_k + 1 < last) {
      ++best_k;
      best_t = 0.0;
    }
    seg_ = best_k;
    t_out = best_t;
  }

  Pt lookahead_point(Pt from, double length) const
  {
    for (size_t k = seg_ + 1; k < path_.size(); ++k) {
      const double d = dist(from, path_[k]);
      if (d >= length) {return lerp(from, path_[k], d > 1e-9 ? length / d : 1.0);}
      length -= d;
      from = path_[k];
    }
    return path_.back();
  }

  uint32_t passed() const {return path_.empty() ? 0u : static_cast<uint32_t>(seg_);}

  static double dist(const Pt & a, const Pt & b) {return std::hypot(b.x - a.x, b.y - a.y);}
  static Pt lerp(const Pt & a, const Pt & b, double t) {return {a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t};}

  void publish_cmd(double linear, double angular)
  {
    // same 2-decimal rounding as the GUI / behavior_move_to_target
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
  rclcpp_action::Server<PathFollow>::SharedPtr action_server_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::mutex mutex_;
  std::shared_ptr<GoalHandle> active_;
  std::vector<Pt> path_;
  size_t seg_{0};               // robot is on segment path_[seg_] -> path_[seg_+1]

  double odom_x_{0.0}, odom_y_{0.0}, odom_yaw_{0.0};
  rclcpp::Time last_odom_;
  bool odom_received_{false};
  double odom_timeout_{1.0};

  double def_max_linear_, def_max_angular_, def_min_linear_, def_kp_steering_, def_tolerance_, def_lookahead_;
  double slow_angle_, slow_angle_ratio_, slow_distance_, slow_distance_ratio_;

  double max_linear_{0.0}, max_angular_{0.0}, min_linear_{0.0}, kp_steering_{0.0}, tolerance_{0.2};
  double lookahead_{1.0}, acceleration_{0.0};
  bool use_ackermann_{false};
  double last_linear_{0.0}, last_angular_{0.0};
};

}  // namespace msi_behavior

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<msi_behavior::PathFollowServer>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
