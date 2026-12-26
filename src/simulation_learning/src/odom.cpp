/**
 * @file odom.cpp
 * @brief 订阅 /odom 话题，打印机器人的位姿 (x, y, yaw) 与速度 (线速度, 角速度)。
 *
 * 运行方式：
 *   ros2 run simulation_learning robot_odom_node
 * 验证方式：
 *   先启动 Gazebo 仿真（ros2 launch simulation_learning gazebo.launch.py），
 *   再运行 move_robot_node 控制机器人移动，观察本节点输出的变化。
 */
#include <cmath>

#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"

class RobotOdom : public rclcpp::Node
{
public:
  RobotOdom()
  : Node("robot_odom")
  {
    subscription_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/odom", 10, [this](const nav_msgs::msg::Odometry::SharedPtr msg) {odomCallback(msg);});
  }

private:
  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) const
  {
    const auto & q = msg->pose.pose.orientation;
    // 四元数转偏航角 yaw
    const double yaw = std::atan2(
      2.0 * (q.w * q.z + q.x * q.y),
      1.0 - 2.0 * (q.y * q.y + q.z * q.z)) * 180 / M_PI;
    RCLCPP_INFO(get_logger(),
      "pose: [%.2lf, %.2lf, %.1lf], linear: %.2lf, angular: %.2lf deg/s",
      msg->pose.pose.position.x, msg->pose.pose.position.y, yaw,
      msg->twist.twist.linear.x, msg->twist.twist.angular.z * 180 / M_PI);
  }

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr subscription_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RobotOdom>());
  rclcpp::shutdown();
  return 0;
}
