/**
 * @file nav_to_pose.cpp
 * @brief 调用接口进行单点导航（书第7章 7.4.3 节 C++ 版）
 *
 * Navigation 2 对外提供 /navigate_to_pose 动作服务用于导航到点请求。
 * C++ 中没有 nav2_simple_commander 这样的封装库，直接使用
 * rclcpp_action 动作客户端调用（用法与 3.5.4 节自定义 Action 客户端一致）。
 *
 * 运行方式（先启动仿真与导航，初始化位姿后运行）：
 *   ros2 run nav_learning_cpp nav_to_pose
 *   # 指定目标点：
 *   ros2 run nav_learning_cpp nav_to_pose --ros-args -p goal_x:=2.0 -p goal_y:=2.0
 */

#include <memory>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

using NavigationAction = nav2_msgs::action::NavigateToPose;
using NavigationActionClient = rclcpp_action::Client<NavigationAction>;
// 定义导航动作目标句柄类型
using NavigationActionGoalHandle = rclcpp_action::ClientGoalHandle<NavigationAction>;

class NavToPoseClient : public rclcpp::Node
{
public:
  NavToPoseClient() : Node("nav_to_pose_client")
  {
    // 目标点参数（map 坐标系，默认 x=1.0, y=1.0）
    goal_x_ = declare_parameter<double>("goal_x", 1.0);
    goal_y_ = declare_parameter<double>("goal_y", 1.0);

    // 创建导航动作客户端
    action_client_ =
      rclcpp_action::create_client<NavigationAction>(this, "navigate_to_pose");
  }

  void send_goal()
  {
    // 等待导航动作服务器上线，等待时间为 5s
    while (!action_client_->wait_for_action_server(std::chrono::seconds(5))) {
      RCLCPP_INFO(get_logger(), "等待 Action 服务器上线。");
    }

    // 设置导航目标点
    auto goal_msg = NavigationAction::Goal();
    goal_msg.pose.header.frame_id = "map";    // 设置目标点的坐标系为地图坐标系
    goal_msg.pose.header.stamp = now();
    goal_msg.pose.pose.position.x = goal_x_;  // 设置目标点的 x 坐标
    goal_msg.pose.pose.position.y = goal_y_;  // 设置目标点的 y 坐标
    goal_msg.pose.pose.orientation.w = 1.0;   // 目标朝向与地图坐标系一致

    RCLCPP_INFO(get_logger(), "Navigating to goal: %.2f %.2f...", goal_x_, goal_y_);

    auto send_goal_options =
      rclcpp_action::Client<NavigationAction>::SendGoalOptions();
    // 设置请求目标结果回调函数
    send_goal_options.goal_response_callback =
      [this](NavigationActionGoalHandle::SharedPtr goal_handle) {
        if (goal_handle) {
          RCLCPP_INFO(get_logger(), "目标点已被服务器接收");
        } else {
          RCLCPP_WARN(get_logger(), "目标点已被服务器拒绝");
        }
      };
    // 设置移动过程反馈回调函数
    send_goal_options.feedback_callback =
      [this](NavigationActionGoalHandle::SharedPtr goal_handle,
      const std::shared_ptr<const NavigationAction::Feedback> feedback) {
        RCLCPP_INFO(this->get_logger(), "反馈剩余距离: %f, 预计剩余时间: %.1f s",
          feedback->distance_remaining,
          feedback->estimated_time_remaining.sec +
          feedback->estimated_time_remaining.nanosec / 1e9);

        // 超时自动取消（导航时间超过 600 秒）
        if (feedback->navigation_time.sec > 600.0) {
          RCLCPP_WARN(get_logger(), "导航超时，自动取消任务");
          action_client_->async_cancel_goal(goal_handle);
        }
      };
    // 设置执行结果回调函数
    send_goal_options.result_callback =
      [this](const NavigationActionGoalHandle::WrappedResult & result) {
        switch (result.code) {
          case rclcpp_action::ResultCode::SUCCEEDED:
            RCLCPP_INFO(get_logger(), "导航结果: 成功");
            break;
          case rclcpp_action::ResultCode::CANCELED:
            RCLCPP_WARN(get_logger(), "导航结果: 被取消");
            break;
          // ROS 2 Jazzy 将 ResultCode::FAILED 更名为 ABORTED（对应 GoalStatus::STATUS_ABORTED）
          case rclcpp_action::ResultCode::ABORTED:
            RCLCPP_ERROR(get_logger(), "导航结果: 失败");
            break;
          default:
            RCLCPP_ERROR(get_logger(), "导航结果: 返回状态无效");
            break;
        }
        rclcpp::shutdown();  // 导航结束后退出
      };

    // 发送导航目标点
    action_client_->async_send_goal(goal_msg, send_goal_options);
  }

private:
  NavigationActionClient::SharedPtr action_client_;
  double goal_x_, goal_y_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<NavToPoseClient>();
  node->send_goal();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}

