#include "nav2_custom_controller/custom_controller.hpp"

// ROS 2 Jazzy (Nav2 2.x) 将旧版 nav2_core/exceptions.hpp 按模块拆分，
// 控制器异常改用 controller_exceptions.hpp（Humble 及更早版本用 exceptions.hpp）
#include "nav2_core/controller_exceptions.hpp"
#include "nav2_util/node_utils.hpp"

#include <cmath>
#include <chrono>
#include <memory>
#include <string>
#include <thread>

#include <tf2/utils.h>

namespace nav2_custom_controller
{

void CustomController::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  node_ = parent.lock();
  costmap_ros_ = costmap_ros;
  tf_ = tf;
  plugin_name_ = name;

  // 声明并获取参数，设置最大线速度和最大角速度
  nav2_util::declare_parameter_if_not_declared(
    node_, plugin_name_ + ".max_linear_speed", rclcpp::ParameterValue(0.1));
  node_->get_parameter(plugin_name_ + ".max_linear_speed",
    max_linear_speed_);
  nav2_util::declare_parameter_if_not_declared(
    node_, plugin_name_ + ".max_angular_speed", rclcpp::ParameterValue(1.0));
  node_->get_parameter(plugin_name_ + ".max_angular_speed",
    max_angular_speed_);
}

void CustomController::cleanup()
{
  RCLCPP_INFO(
    node_->get_logger(),
    "清理控制器: %s 类型为 nav2_custom_controller::CustomController",
    plugin_name_.c_str());
}

void CustomController::activate()
{
  RCLCPP_INFO(
    node_->get_logger(),
    "激活控制器: %s 类型为 nav2_custom_controller::CustomController",
    plugin_name_.c_str());
}

void CustomController::deactivate()
{
  RCLCPP_INFO(
    node_->get_logger(),
    "停用控制器: %s 类型为 nav2_custom_controller::CustomController",
    plugin_name_.c_str());
}

geometry_msgs::msg::TwistStamped CustomController::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose,
  const geometry_msgs::msg::Twist &,
  nav2_core::GoalChecker *)
{
  // 1. 检查路径是否为空
  //    注：Jazzy 中控制器异常为 ControllerException（旧版教材使用 PlannerException）
  if (global_plan_.poses.empty()) {
    throw nav2_core::ControllerException("收到长度为零的路径");
  }

  // 2. 将机器人当前姿态转换到全局计划坐标系中
  //    （pose 默认的坐标系是里程计，需要先转换到全局计划的坐标系）
  geometry_msgs::msg::PoseStamped pose_in_globalframe;
  if (!nav2_util::transformPoseInTargetFrame(
      pose, pose_in_globalframe, *tf_, global_plan_.header.frame_id, 0.1))
  {
    throw nav2_core::ControllerException("无法将机器人姿态转换到全局计划的坐标系");
  }

  // 3. 获取最近的目标点和计算角度差
  auto target_pose = getNearestTargetPose(pose_in_globalframe);
  auto angle_diff = calculateAngleDifference(pose_in_globalframe, target_pose);

  // 4. 根据角度差计算线速度和角速度
  geometry_msgs::msg::TwistStamped cmd_vel;
  cmd_vel.header.frame_id = pose_in_globalframe.header.frame_id;
  cmd_vel.header.stamp = node_->get_clock()->now();
  // 根据角度差计算速度，角度差大于 π/10（约18度）则原地旋转，否则直行
  if (fabs(angle_diff) > M_PI / 10.0) {
    cmd_vel.twist.linear.x = 0.0;
    cmd_vel.twist.angular.z =
      fabs(angle_diff) / angle_diff * max_angular_speed_;
  } else {
    cmd_vel.twist.linear.x = max_linear_speed_;
    cmd_vel.twist.angular.z = 0.0;
  }
  RCLCPP_INFO(node_->get_logger(), "控制器: %s 发送速度 (%f,%f)",
    plugin_name_.c_str(), cmd_vel.twist.linear.x,
    cmd_vel.twist.angular.z);

  return cmd_vel;
}

void CustomController::setSpeedLimit(const double &,
  const bool &)
{
  // 本控制器不使用速度限制，空实现即可（该方法即使不调用也不会影响路径跟踪）
}

void CustomController::setPlan(const nav_msgs::msg::Path & path)
{
  global_plan_ = path;
}

geometry_msgs::msg::PoseStamped CustomController::getNearestTargetPose(
  const geometry_msgs::msg::PoseStamped & current_pose)
{
  // 1. 遍历获取路径中距离当前点最近的点的索引，存储到 nearest_pose_index
  //    （使用欧氏距离）
  int nearest_pose_index = 0;
  double min_dist = std::hypot(
    current_pose.pose.position.x - global_plan_.poses.at(0).pose.position.x,
    current_pose.pose.position.y - global_plan_.poses.at(0).pose.position.y);
  for (unsigned int i = 1; i < global_plan_.poses.size(); i++) {
    double dist = std::hypot(
      current_pose.pose.position.x - global_plan_.poses.at(i).pose.position.x,
      current_pose.pose.position.y - global_plan_.poses.at(i).pose.position.y);
    if (dist < min_dist) {
      nearest_pose_index = i;
      min_dist = dist;
    }
  }

  // 2. 从路径中擦除头部到最近点的路径，这样最近点就变成了索引为 0 的点
  global_plan_.poses.erase(std::begin(global_plan_.poses),
    std::begin(global_plan_.poses) + nearest_pose_index);

  // 3. 如果只有一个点则直接返回最近点，否则返回最近点的下一个点
  //    （因为要跟随路径，所以目标点不能直接选择路径终点）
  if (global_plan_.poses.size() == 1) {
    return global_plan_.poses.at(0);
  }
  return global_plan_.poses.at(1);
}

double CustomController::calculateAngleDifference(
  const geometry_msgs::msg::PoseStamped & current_pose,
  const geometry_msgs::msg::PoseStamped & target_pose)
{
  // 计算当前姿态与目标姿态之间的角度差
  // 1. 获取当前角度
  float current_robot_yaw = tf2::getYaw(current_pose.pose.orientation);
  // 2. 获取目标点朝向
  float target_angle =
    std::atan2(target_pose.pose.position.y - current_pose.pose.position.y,
    target_pose.pose.position.x - current_pose.pose.position.x);
  // 3. 计算角度差，并转换到 -M_PI 到 M_PI 之间
  double angle_diff = target_angle - current_robot_yaw;
  if (angle_diff < -M_PI) {
    angle_diff += 2.0 * M_PI;
  } else if (angle_diff > M_PI) {
    angle_diff -= 2.0 * M_PI;
  }
  return angle_diff;
}

}  // namespace nav2_custom_controller

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(nav2_custom_controller::CustomController, nav2_core::Controller)
