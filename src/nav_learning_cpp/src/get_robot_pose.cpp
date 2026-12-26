/**
 * @file get_robot_pose.cpp
 * @brief 使用 TF 获取机器人在地图中的实时位姿（书第7章 7.4.2 节 C++ 版）
 *
 * amcl 节点正常工作后会发布 map 到机器人基础坐标系之间的 TF 变换，
 * 监听该变换即可实时获取机器人在地图中的位置。
 *
 * 运行方式（先启动仿真与导航，初始化位姿后运行）：
 *   ros2 run nav_learning_cpp get_robot_pose
 */

#include <memory>
#include <string>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

class TfListener : public rclcpp::Node
{
public:
  TfListener() : Node("tf_listener_cpp")
  {
    // 声明机器人基础坐标系（mbot 仿真机器人带 mbot/ 前缀，见第五章）
    base_frame_ = declare_parameter<std::string>("base_frame", "mbot/base_footprint");

    // 创建 TF 缓冲区与监听器
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // 1Hz 查询一次
    timer_ = create_wall_timer(
      std::chrono::seconds(1),
      std::bind(&TfListener::get_transform, this));

    RCLCPP_INFO(get_logger(), "TF监听器(C++)已启动，正在查询 map -> %s ...",
      base_frame_.c_str());
  }

private:
  void get_transform()
  {
    try {
      // 查询 map -> base_frame 的最新变换，最多等待 1 秒
      geometry_msgs::msg::TransformStamped t =
        tf_buffer_->lookupTransform(
        "map", base_frame_, tf2::TimePointZero, tf2::durationFromSec(1.0));

      // 平移
      const auto & t_msg = t.transform.translation;
      // 旋转四元数 -> 欧拉角（tf2::Matrix3x3 转换）
      tf2::Quaternion q(
        t.transform.rotation.x,
        t.transform.rotation.y,
        t.transform.rotation.z,
        t.transform.rotation.w);
      tf2::Matrix3x3 m(q);
      double roll = 0.0, pitch = 0.0, yaw = 0.0;
      m.getRPY(roll, pitch, yaw);

      RCLCPP_INFO(
        get_logger(),
        "平移: x=%.3f, y=%.3f, z=%.3f | 旋转欧拉角: (%.3f, %.3f, %.3f)",
        t_msg.x, t_msg.y, t_msg.z, roll, pitch, yaw);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN(get_logger(), "不能够获取坐标变换, 原因: %s", ex.what());
    }
  }

  std::string base_frame_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TfListener>());
  rclcpp::shutdown();
  return 0;
}

