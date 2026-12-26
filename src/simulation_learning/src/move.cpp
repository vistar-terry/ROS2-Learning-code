/**
 * @file move.cpp
 * @brief 差速机器人运动控制示例：循环向 /cmd_vel 发布速度指令，控制机器人
 *        前进 3 s（v=0.5 m/s, w=-0.3 rad/s）与后退 3 s（v=-0.5 m/s, w=-0.3 rad/s）。
 *
 * 运行方式：
 *   ros2 run simulation_learning move_robot_node
 * 验证方式：
 *   先启动 Gazebo 仿真（ros2 launch simulation_learning gazebo.launch.py），
 *   观察机器人往复运动；或运行 robot_odom_node 查看位姿变化：
 *   ros2 run simulation_learning robot_odom_node
 */
#include <chrono>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;

class MoveRobot : public rclcpp::Node
{
public:
  MoveRobot()
  : Node("move_robot"), phase_start_(std::chrono::steady_clock::now())
  {
    publisher_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
    timer_ = this->create_wall_timer(100ms, [this]() {this->step();});
  }

private:
  geometry_msgs::msg::Twist moveRobot(double linear, double angular) const
  {
    geometry_msgs::msg::Twist msg;
    msg.linear.x = linear;
    msg.linear.y = 0.0;
    msg.linear.z = 0.0;
    msg.angular.x = 0.0;
    msg.angular.y = 0.0;
    msg.angular.z = angular;
    RCLCPP_INFO(get_logger(), "moveRobot, linear: %.3lf, angular: %.1lf deg/s",
      linear, angular * 180 / M_PI);
    return msg;
  }

  void step()
  {
    const auto now = std::chrono::steady_clock::now();
    // 周期 6 s：前 3 s 前进，后 3 s 后退，角速度恒为 -0.3 rad/s（向右转弧线）
    if (now - phase_start_ >= 6s) {
      phase_start_ = now;
    }
    const bool forward = std::chrono::duration_cast<std::chrono::seconds>(
      now - phase_start_).count() < 3;
    publisher_->publish(forward ? moveRobot(0.5, -0.3) : moveRobot(-0.5, -0.3));
  }

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::chrono::steady_clock::time_point phase_start_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MoveRobot>());
  rclcpp::shutdown();
  return 0;
}
