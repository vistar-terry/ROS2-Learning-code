"""④ Action 目标策略：REJECT / PREEMPT

演示：
  Server: 忙碌时拒绝或抢占旧目标（通过 policy 参数配置）
  Client: 进度条客户端，先自动发送一个目标；
          再次触发时使用：
          ros2 topic pub --once /client_cmd std_msgs/msg/String "{data: 'send'}"
          （REJECT 策略下新目标被拒绝；PREEMPT 策略下旧目标被抢占取消）

用法：
  ros2 launch action_learning_py 04_action_goal_policy.launch.py
  ros2 launch action_learning_py 04_action_goal_policy.launch.py policy:=reject
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'policy', default_value='preempt',
            description='目标策略: preempt / reject'),
        DeclareLaunchArgument(
            'target', default_value='5',
            description='计数目标值'),
        # Policy Server
        Node(
            package='action_learning_py',
            executable='06_action_server_policy',
            name='policy_server',
            output='screen',
            emulate_tty=True,
            parameters=[{
                'policy': LaunchConfiguration('policy'),
            }],
        ),
        # Feedback Client（与 policy server 同用 count_up action）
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
