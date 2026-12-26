"""⑥ 机器人手臂控制实战

演示：
  MoveArm Action 完整使用
  关节平滑插值运动、20Hz 进度反馈
  速度因子控制、连续运动序列
  自包含：Server + Client 在同一进程

用法：
  ros2 launch action_learning_py 06_robot_arm.launch.py
"""
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='action_learning_py',
            executable='08_robot_arm_demo',
            name='robot_arm_demo',
            output='screen',
            emulate_tty=True,
        ),
    ])
