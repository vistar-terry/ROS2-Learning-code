"""
launch/hello_world_urdf.launch.py
URDF 建模 Hello World：在 RViz2 中显示单个圆柱体模型

功能：
- 加载 models/urdf/hello_world.urdf 到 robot_state_publisher
- 启动 RViz2，加载 hello_world.rviz 配置（Grid + RobotModel）

运行方式：
    ros2 launch simulation_learning hello_world_urdf.launch.py
"""

import os

from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # 获取功能包 share 路径
    pkg_share = FindPackageShare('simulation_learning').find('simulation_learning')

    # URDF 与 RViz 配置的默认路径
    default_model_path = os.path.join(pkg_share, 'models', 'urdf', 'hello_world.urdf')
    default_rviz_config = os.path.join(pkg_share, 'config', 'hello_world.rviz')

    # 直接读取 URDF 文件内容作为 robot_description 参数（等价于 ROS1 的 textfile=）
    with open(default_model_path, 'r', encoding='utf-8') as f:
        robot_description_content = f.read()

    # ============================================================
    # robot_state_publisher 节点：把 URDF 发布到 /robot_description 话题，
    # RViz2 的 RobotModel 显示项从该话题获取模型描述
    # ============================================================
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description_content}],
    )

    # ============================================================
    # RViz2 可视化节点
    # ============================================================
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', default_rviz_config],
        output='screen',
    )

    return LaunchDescription([
        robot_state_publisher,
        rviz_node,
    ])
