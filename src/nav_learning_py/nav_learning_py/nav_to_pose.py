#!/usr/bin/env python3
"""
nav_to_pose.py
调用接口进行单点导航（书第7章 7.4.3 节）

Navigation 2 对外提供 /navigate_to_pose 动作服务用于导航到点请求。
nav2_simple_commander 库已经将动作客户端代码封装到 BasicNavigator
节点中，使用该节点的对应函数就可以实现导航操作。

运行方式（先启动仿真与导航，初始化位姿后运行）：
    ros2 run nav_learning_py nav_to_pose
"""

from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

import rclpy
from rclpy.duration import Duration


def main():
    rclpy.init()
    navigator = BasicNavigator()
    # 等待导航启动完成
    navigator.waitUntilNav2Active()

    # 设置目标点坐标（map 坐标系下的 x=1.0, y=1.0）
    goal_pose = PoseStamped()
    goal_pose.header.frame_id = 'map'
    goal_pose.header.stamp = navigator.get_clock().now().to_msg()
    goal_pose.pose.position.x = 1.0
    goal_pose.pose.position.y = 1.0
    goal_pose.pose.orientation.w = 1.0

    # 发送目标接收反馈结果
    navigator.goToPose(goal_pose)

    # 循环获取反馈，直到任务完成
    while not navigator.isTaskComplete():
        feedback = navigator.getFeedback()
        if feedback:
            navigator.get_logger().info(
                f'预计: {Duration.from_msg(feedback.estimated_time_remaining).nanoseconds / 1e9} s 后到达')

            # 超时自动取消（导航时间超过 600 秒）
            if Duration.from_msg(feedback.navigation_time) > Duration(seconds=600.0):
                navigator.cancelTask()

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
