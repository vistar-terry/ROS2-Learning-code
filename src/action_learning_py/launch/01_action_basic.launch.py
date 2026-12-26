"""① Action 基础：Server + Client

演示最基本的 Action 通信：
  Server 接受目标 → 执行 → 返回结果
  Client 发送目标 → 等待结果

用法：
  ros2 launch action_learning_py 01_action_basic.launch.py
"""
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # Action Server
        Node(
            package='action_learning_py',
            executable='action_server_basic',
            name='fibonacci_server',
            output='screen',
            emulate_tty=True,
        ),
        # Action Client（等 Server 就绪后自动发送目标）
        Node(
            package='action_learning_py',
            executable='action_client_basic',
            name='fibonacci_client',
            output='screen',
            emulate_tty=True,
        ),
    ])
