
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include <cmath>

class ArmMover : public rclcpp::Node
{
public:
  ArmMover() : Node("arm_mover"), t_(0.0)
  {
    publisher_ = this->create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);
    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(50),
      std::bind(&ArmMover::timer_callback, this));
  }

private:
  void timer_callback()
  {
    auto msg = sensor_msgs::msg::JointState();
    msg.header.stamp = this->get_clock()->now();

    msg.name = {
      "shoulder_yaw", "shoulder_pitch", "elbow_pitch",
      "elbow_roll", "wrist_pitch", "wrist_roll_link"
    };

    double shoulder_pitch_val = std::sin(t_) * 1.0;
    double elbow_pitch_val = std::cos(t_) * 0.8;

    msg.position = {
      0.0, shoulder_pitch_val, elbow_pitch_val, 0.0, 0.0, 0.0
    };

    publisher_->publish(msg);
    t_ += 0.05;
  }

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
  double t_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ArmMover>());
  rclcpp::shutdown();
  return 0;
}
