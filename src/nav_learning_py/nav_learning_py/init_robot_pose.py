#!/usr/bin/env python3
"""
init_robot_pose.py
使用 nav2_simple_commander 初始化机器人位姿（书第7章 7.4.1 节）

Navigation 2 中机器人位置由 amcl 节点实时计算，启动后需要先告知 amcl
机器人的大致位置，amcl 才会开始定位计算。本节点通过 nav2_simple_commander
提供的 BasicNavigator 类发布初始化位姿（等价于 RViz 的 2D Pose Estimate）。

运行方式（先启动仿真与导航）：
    ros2 run nav_learning_py init_robot_pose
"""

from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator

import rclpy


def main():
    rclpy.init()
    # BasicNavigator 是 nav2_simple_commander 封装的导航节点类
    navigator = BasicNavigator()

    # 构造初始位姿消息（map 坐标系原点，朝向与地图坐标系一致）
    initial_pose = PoseStamped()
    initial_pose.header.frame_id = 'map'
    initial_pose.header.stamp = navigator.get_clock().now().to_msg()
    initial_pose.pose.position.x = 0.0
    initial_pose.pose.position.y = 0.0
    initial_pose.pose.orientation.w = 1.0

    # 发布初始化位姿并等待 Nav2 激活
    navigator.setInitialPose(initial_pose)
    navigator.waitUntilNav2Active()  # 等待导航变为可用状态

    navigator.get_logger().info('机器人位姿初始化完成，Nav2 已就绪')

    rclpy.spin(navigator)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
