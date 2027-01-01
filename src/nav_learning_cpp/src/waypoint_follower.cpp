/**
 * @file waypoint_follower.cpp
 * @brief 使用接口完成路点导航（书第7章 7.4.4 节 C++ 版）
 *
 * 路点导航通过 /follow_waypoints 动作服务完成，目标部分是目标点数组
 * （geometry_msgs/PoseStamped[]），结果是没有导航到的点编号（int32[]），
 * 实时反馈是当前的目标路点编号（uint32 current_waypoint）。
 *
 * 运行方式（先启动仿真与导航，初始化位姿后运行）：
 *   ros2 run nav_learning_cpp waypoint_follower
 *   # 通过参数指定路点集（每三个一组 x,y,yaw）：
 *   ros2 run nav_learning_cpp waypoint_follower --ros-args \
 *       -p waypoints:="[0.0,0.0,0.0, 2.0,0.0,0.0, 2.0,2.0,0.0]"
 */

#include <memory>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/follow_waypoints.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "tf2/LinearMath/Quaternion.h"

using WaypointAction = nav2_msgs::action::FollowWaypoints;
using WaypointActionClient = rclcpp_action::Client<WaypointAction>;
using WaypointActionGoalHandle = rclcpp_action::ClientGoalHandle<WaypointAction>;

class WaypointFollower : public rclcpp::Node
{
public:
  WaypointFollower() : Node("waypoint_follower")
  {
    // 路点集参数（每三个一组 x, y, yaw）
    declare_parameter<std::vector<double>>(
      "waypoints", {0.0, 0.0, 0.0, 2.0, 0.0, 0.0, 2.0, 2.0, 0.0});

    // 创建路点导航动作客户端
    action_client_ =
      rclcpp_action::create_client<WaypointAction>(this, "follow_waypoints");
  }

  void send_goal()
  {
    // 等待动作服务器上线
    while (!action_client_->wait_for_action_server(std::chrono::seconds(5))) {
      RCLCPP_INFO(get_logger(), "等待 Action 服务器上线。");
    }

    // 通过参数构造目标点数组
    auto waypoints = get_parameter("waypoints").as_double_array();
    auto goal_msg = WaypointAction::Goal();
    for (size_t i = 0; i + 2 < waypoints.size(); i += 3) {
      geometry_msgs::msg::PoseStamped pose;
      pose.header.frame_id = "map";
      pose.header.stamp = now();
      pose.pose.position.x = waypoints[i];
      pose.pose.position.y = waypoints[i + 1];
      tf2::Quaternion q;
      q.setRPY(0.0, 0.0, waypoints[i + 2]);
      pose.pose.orientation.x = q.x();
      pose.pose.orientation.y = q.y();
      pose.pose.orientation.z = q.z();
      pose.pose.orientation.w = q.w();
      goal_msg.poses.push_back(pose);
    }

    RCLCPP_INFO(get_logger(), "Following %zu goals...",
      goal_msg.poses.size());

    auto send_goal_options =
      rclcpp_action::Client<WaypointAction>::SendGoalOptions();
    // 设置移动过程反馈回调函数（当前目标路点编号）
    send_goal_options.feedback_callback =
      [this](WaypointActionGoalHandle::SharedPtr,
      const std::shared_ptr<const WaypointAction::Feedback> feedback) {
        RCLCPP_INFO(get_logger(), "当前目标编号: %u", feedback->current_waypoint);
      };
    // 设置执行结果回调函数（没有导航到的点编号）
    send_goal_options.result_callback =
      [this](const WaypointActionGoalHandle::WrappedResult & result) {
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
        if (!result.result->missed_waypoints.empty()) {
          RCLCPP_WARN(get_logger(), "未导航到的点编号: %zu 个",
            result.result->missed_waypoints.size());
        }
        rclcpp::shutdown();  // 导航结束后退出
      };

    // 发送路点导航目标
    action_client_->async_send_goal(goal_msg, send_goal_options);
  }

private:
  WaypointActionClient::SharedPtr action_client_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<WaypointFollower>();
  node->send_goal();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}

