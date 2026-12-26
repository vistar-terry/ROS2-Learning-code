"""⑤ Action 生命周期：LifecycleNode 按状态启停 Action 服务

演示：
  LifecycleNode 按状态启停 Action 服务
  未激活时目标被拒绝，activate 后正常执行
  deactivate 时正在执行的目标被中止

用法：
  ros2 launch action_learning_py 05_action_lifecycle.launch.py
  # 启动后客户端自动发送的目标会被拒绝（未激活），依次执行：
  ros2 lifecycle set /lifecycle_action_server configure
  ros2 lifecycle set /lifecycle_action_server activate
  # 再次发送目标：
  ros2 topic pub --once /client_cmd std_msgs/msg/String "{data: 'send'}"
  # 停止接受新目标（执行中的目标会被中止）：
  ros2 lifecycle set /lifecycle_action_server deactivate
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'target', default_value='5',
            description='计数目标值'),
        # Lifecycle Action Server
        Node(
            package='action_learning_py',
            executable='07_action_lifecycle_server',
            name='lifecycle_action_server',
            output='screen',
            emulate_tty=True,
        ),
        # Feedback Client（先自动发送一次，验证未激活时被拒绝）
        Node(
            package='action_learning_py',
            executable='04_action_client_feedback',
            name='feedback_client',
            output='screen',
            emulate_tty=True,
            parameters=[{
                'target': LaunchConfiguration('target'),
            }],
        ),
    ])
