"""⑦ 机器人导航实战

演示：
  Navigate Action 完整使用
  2D 平面导航模拟、距离与进度反馈
  障碍物检测模拟、路径点巡逻
  自包含：Server + Client 在同一进程

用法：
  ros2 launch action_learning_py 07_robot_nav.launch.py
"""
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='action_learning_py',
            executable='09_robot_nav_demo',
            name='robot_nav_demo',
            output='screen',
            emulate_tty=True,
        ),
    ])
