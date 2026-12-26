"""
launch/navigation2.launch.py
Navigation 2 导航启动文件（书第7章 7.3.3 节，适配 mbot 仿真机器人）

功能：
    1. 包含 nav2_bringup 的 bringup_launch.py（启动 map_server、amcl、
       bt_navigator、planner_server、controller_server 等全部导航节点）
    2. 传入地图文件与参数文件
    3. 启动 RViz2（使用 nav2_bringup 提供的默认视图，含导航工具栏）

运行方式（先启动第五章仿真，再启动本文件）：
    ros2 launch nav_learning_bringup navigation2.launch.py
    # 指定地图与参数：
    ros2 launch nav_learning_bringup navigation2.launch.py \
        map:=<地图yaml绝对路径> params_file:=<参数yaml绝对路径>
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # 获取与拼接默认路径
    bringup_dir = get_package_share_directory('nav_learning_bringup')
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')
    rviz_config_dir = os.path.join(
        nav2_bringup_dir, 'rviz', 'nav2_default_view.rviz')

    # 创建 launch 配置
    use_sim_time = LaunchConfiguration('use_sim_time')
    map_yaml_path = LaunchConfiguration(
        'map', default=os.path.join(bringup_dir, 'maps', 'room.yaml'))
    nav2_param_path = LaunchConfiguration(
        'params_file', default=os.path.join(
            bringup_dir, 'config', 'nav2_params.yaml'))

    return LaunchDescription([
        # 声明新的 launch 参数
        DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description='Use simulation (Gazebo) clock if true'),
        DeclareLaunchArgument(
            'map', default_value=map_yaml_path,
            description='Full path to map file to load'),
        DeclareLaunchArgument(
            'params_file', default_value=nav2_param_path,
            description='Full path to param file to load'),

        # 包含 nav2_bringup 官方启动文件，并传参
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [nav2_bringup_dir, '/launch', '/bringup_launch.py']),
            # 使用 launch 参数替换原有参数
            launch_arguments={
                'map': map_yaml_path,
                'use_sim_time': use_sim_time,
                'params_file': nav2_param_path}.items(),
        ),

        # RViz2 可视化（nav2 默认视图带 2D Pose Estimate / Nav2 Goal 工具）
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config_dir],
            parameters=[{'use_sim_time': use_sim_time}],
            output='screen',
        ),
    ])
