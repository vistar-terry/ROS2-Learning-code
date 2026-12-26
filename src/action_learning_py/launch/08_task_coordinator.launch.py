"""⑧ 多 Action 协调

演示：
  协调机械臂和导航两个 Action Server 执行复合任务
  Phase 1 (并行): 导航到目标 + 机械臂准备
  Phase 2 (顺序): 机械臂抓取
  Phase 3 (并行): 导航返回 + 机械臂收回

用法：
  ros2 launch action_learning_py 08_task_coordinator.launch.py
"""
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # 机械臂 Server（关闭内置客户端，仅提供服务）
        Node(
            package='action_learning_py',
            executable='08_robot_arm_demo',
            name='robot_arm_server',
            output='screen',
            emulate_tty=True,
            parameters=[{
                'run_client': False,
            }],
        ),
        # 导航 Server（关闭内置客户端，仅提供服务）
        Node(
            package='action_learning_py',
            executable='09_robot_nav_demo',
            name='nav_server',
            output='screen',
            emulate_tty=True,
            parameters=[{
                'run_client': False,
            }],
        ),
        # 任务协调器
        Node(
            package='action_learning_py',
            executable='10_task_coordinator',
            name='task_coordinator',
            output='screen',
            emulate_tty=True,
        ),
    ])
