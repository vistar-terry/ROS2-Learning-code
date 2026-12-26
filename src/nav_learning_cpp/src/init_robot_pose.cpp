/**
 * @file init_robot_pose.cpp
 * @brief 使用话题初始化机器人位姿（书第7章 7.4.1 节 C++ 版）
 *
 * Navigation 2 中机器人位置由 amcl 节点实时计算，启动后需要先告知 amcl
 * 机器人的大致位置，amcl 才会开始定位计算。本节点通过 /initialpose 话题
 * 发布初始化位姿（等价于 RViz 的 2D Pose Estimate），等待 Nav2 激活通过
 * 查询 lifecycle_manager 的 get_state 服务实现（等价 waitUntilNav2Active）。
 *
 * 运行方式（先启动仿真与导航）：
 *   ros2 run nav_learning_cpp init_robot_pose
 */

#include <chrono>
#include <memory>

#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "lifecycle_msgs/srv/get_state.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/LinearMath/Quaternion.h"

using namespace std::chrono_literals;

class InitRobotPose : public rclcpp::Node
{
public:
  InitRobotPose() : Node("init_robot_pose")
  {
    // 初始位姿参数 [x, y, yaw]
    declare_parameter<std::vector<double>>("initial_point", {0.0, 0.0, 0.0});

    // 创建初始化位姿发布者（amcl 订阅 /initialpose）
    initial_pose_pub_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/initialpose", 1);
  }

  // 通过 x, y, yaw 构造初始位姿消息
  geometry_msgs::msg::PoseWithCovarianceStamped get_initial_pose()
  {
    auto point = get_parameter("initial_point").as_double_array();

    geometry_msgs::msg::PoseWithCovarianceStamped pose;
    pose.header.frame_id = "map";
    pose.header.stamp = now();
    pose.pose.pose.position.x = point[0];
    pose.pose.pose.position.y = point[1];
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, point[2]);
    pose.pose.pose.orientation.x = q.x();
    pose.pose.pose.orientation.y = q.y();
    pose.pose.pose.orientation.z = q.z();
    pose.pose.pose.orientation.w = q.w();
    return pose;
  }

  // 发布初始化位姿（等价于 BasicNavigator.setInitialPose）
  void set_initial_pose()
  {
    auto point = get_parameter("initial_point").as_double_array();
    auto pose = get_initial_pose();
    initial_pose_pub_->publish(pose);
    RCLCPP_INFO(get_logger(), "已发布初始化位姿: [%.2f, %.2f, %.2f]",
      pose.pose.pose.position.x, pose.pose.pose.position.y, point[2]);
  }

  // 等待某个 lifecycle_manager 管理的节点组激活
  bool wait_manager_active(const std::string & manager_name)
  {
    auto client = create_client<lifecycle_msgs::srv::GetState>(manager_name + "/get_state");

    while (rclcpp::ok()) {
      if (!client->wait_for_service(1s)) {
        RCLCPP_INFO(get_logger(), "等待服务 %s/get_state 上线...", manager_name.c_str());
        continue;
      }

      auto request = std::make_shared<lifecycle_msgs::srv::GetState::Request>();
      auto future = client->async_send_request(request);
      // 阻塞等待服务响应（期间 executor 会处理其他回调）
      auto result = rclcpp::spin_until_future_complete(shared_from_this(), future);
      if (result == rclcpp::FutureReturnCode::SUCCESS) {
        if (future.get()->current_state.id ==
          lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE)
        {
          RCLCPP_INFO(get_logger(), "%s 已激活", manager_name.c_str());
          return true;
        }
      }
      RCLCPP_INFO(get_logger(), "等待 %s 激活...", manager_name.c_str());
      rclcpp::sleep_for(1s);
    }
    return false;
  }

  // 等待 Nav2 完全激活（等价于 waitUntilNav2Active）
  bool wait_until_nav2_active()
  {
    // 定位（map_server + amcl）与导航（planner/controller/bt 等）两个管理器
    if (!wait_manager_active("lifecycle_manager_localization")) {
      return false;
    }
    if (!wait_manager_active("lifecycle_manager_navigation")) {
      return false;
    }
    RCLCPP_INFO(get_logger(), "Nav2 已激活（waitUntilNav2Active 等价实现）");
    return true;
  }

private:
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_pub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<InitRobotPose>();

  // 初始化位姿并等待 Nav2 激活
  node->set_initial_pose();
  node->wait_until_nav2_active();

  // 保持节点运行
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}

