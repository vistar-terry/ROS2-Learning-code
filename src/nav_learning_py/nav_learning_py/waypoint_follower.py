#!/usr/bin/env python3
"""
waypoint_follower.py
使用接口完成路点导航（书第7章 7.4.4 节）

路点导航通过 /follow_waypoints 动作服务完成，目标部分是目标点数组
（geometry_msgs/PoseStamped[]），结果是没有导航到的点编号（int32[]），
实时反馈是当前的目标路点编号（uint32 current_waypoint）。
BasicNavigator 中的 followWaypoints() 方法对其进行了封装。

运行方式（先启动仿真与导航，初始化位姿后运行）：
    ros2 run nav_learning_py waypoint_follower
"""

from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

import rclpy


def main():
    rclpy.init()
    navigator = BasicNavigator()
    navigator.waitUntilNav2Active()

    # 创建路点集
    goal_poses = []
    goal_pose1 = PoseStamped()
    goal_pose1.header.frame_id = 'map'
    goal_pose1.header.stamp = navigator.get_clock().now().to_msg()
    goal_pose1.pose.position.x = 0.0
    goal_pose1.pose.position.y = 0.0
    goal_pose1.pose.orientation.w = 1.0
    goal_poses.append(goal_pose1)

    goal_pose2 = PoseStamped()
    goal_pose2.header.frame_id = 'map'
    goal_pose2.header.stamp = navigator.get_clock().now().to_msg()
    goal_pose2.pose.position.x = 2.0
    goal_pose2.pose.position.y = 0.0
    goal_pose2.pose.orientation.w = 1.0
    goal_poses.append(goal_pose2)

    goal_pose3 = PoseStamped()
    goal_pose3.header.frame_id = 'map'
    goal_pose3.header.stamp = navigator.get_clock().now().to_msg()
    goal_pose3.pose.position.x = 2.0
    goal_pose3.pose.position.y = 2.0
    goal_pose3.pose.orientation.w = 1.0
    goal_poses.append(goal_pose3)

    # 调用路点导航服务
    navigator.followWaypoints(goal_poses)

    # 判断结果并获取反馈
    while not navigator.isTaskComplete():
        feedback = navigator.getFeedback()
        if feedback:
            navigator.get_logger().info(
                f'当前目标编号: {feedback.current_waypoint}')

    # 最终结果判断
    result = navigator.getResult()
    if result == TaskResult.SUCCEEDED:
        navigator.get_logger().info('导航结果: 成功')
    elif result == TaskResult.CANCELED:
        navigator.get_logger().warn('导航结果: 被取消')
    elif result == TaskResult.FAILED:
        navigator.get_logger().error('导航结果: 失败')
    else:
        navigator.get_logger().error('导航结果: 返回状态无效')


if __name__ == '__main__':
    main()
