"""
launch/patrol.launch.py
自动巡检机器人一键启动（C++ 版，与 nav_learning_py 的 patrol.launch.py 等价）

同时启动巡检控制节点（加载参数文件）与语音播报服务节点。

运行方式（先启动仿真与导航）：
    ros2 launch nav_learning_cpp patrol.launch.py
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
import launch_ros.actions


def generate_launch_description():
    # 获取与拼接默认路径
    pkg_share = get_package_share_directory('nav_learning_cpp')
    patrol_config_path = os.path.join(
        pkg_share, 'config', 'patrol_config.yaml')

    # 巡检控制节点（加载参数文件）
    action_node_patrol = launch_ros.actions.Node(
        package='nav_learning_cpp',
        executable='patrol_node',
        output='screen',
        parameters=[patrol_config_path],
    )

    # 语音播报服务节点
    action_node_speaker = launch_ros.actions.Node(
        package='nav_learning_cpp',
        executable='speaker',
        output='screen',
    )

    return LaunchDescription([
        action_node_patrol,
        action_node_speaker,
    ])
