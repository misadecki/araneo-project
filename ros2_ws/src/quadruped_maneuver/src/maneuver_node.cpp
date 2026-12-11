#include "quadruped_maneuver/maneuver_node.hh"
#include "geometry_msgs/msg/twist.hpp"
#include <rclcpp/utilities.hpp>

using namespace std::chrono_literals;

static const std::vector<Segment> PLAN = {
  {0.00, 0.00, 3.0, "stand"},
  {0.05, 0.00, 8.0, "forward"},
  {0.05, 0.40, 8.0, "forward arc left"},
  {0.00, 0.00, 3.0, "stop"},
  {-0.05, 0.00, 8.0, "backward"},
  {-0.05, 0.40, 8.0, "backward arc"},
  {0.00, 0.00, 3.0, "stand"},
};

ManeuverNode::ManeuverNode() : rclcpp::Node("maneuver_node") {
  scale = declare_parameter("scale", 1.0);
  const double rate = declare_parameter("rate_hz", 10.0);

  pub = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);

  start = now() + rclcpp::Duration(1s);
  seg_start = start;
  tim = create_wall_timer(std::chrono::duration<double>(1.0 / rate), [this]
                          {tick();});
}

void ManeuverNode::tick() {
  const auto t = now();
  if (t < start) return;

  if (!started) {
    started = true;
    seg_start = t;
  }

  while (idx < PLAN.size() && (t - seg_start).seconds() >= PLAN[idx].duration_s) {
    ++idx;
    seg_start = t;
    announced = false;
  }

  if (!started) {
    started = true;
    seg_start = t;
  }

  if (idx >= PLAN.size()) {
    finish();
    return;
  }

  const auto& s = PLAN[idx];
  if (!announced) {
    RCLCPP_INFO(get_logger(), "%s: vx=%+.3f m/s, wz=%+.2f rad/s, %.1f s",
                s.label.c_str(), s.vx * scale, s.wz * scale, s.duration_s);
    announced = true;
  }

  geometry_msgs::msg::Twist msg;
  msg.linear.x = s.vx * scale;
  msg.angular.z = s.wz * scale;
  pub->publish(msg);
}

void ManeuverNode::finish() {
  //a few zeros commands
  for (int i = 0; i < 5; ++i) {
    pub->publish(geometry_msgs::msg::Twist());
    rclcpp::sleep_for(100ms);
  }
  RCLCPP_INFO(get_logger(), "Done.");
  tim->cancel();
  rclcpp::shutdown();
}
