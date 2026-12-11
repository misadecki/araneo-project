#include <string>

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>

struct Segment {
  double vx; //linear.x
  double wz; //angular.z
  double duration_s;
  std::string label;
};

class ManeuverNode : public rclcpp::Node {
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub;
  rclcpp::TimerBase::SharedPtr tim;
  rclcpp::Time start, seg_start;
  std::size_t idx = 0;
  double scale = 1.0;
  bool started = false, announced = false;
  void tick();
  void finish();
public:
  ManeuverNode();
};
