"""
launch/robot_control.launch.py
在 Gazebo Harmonic 仿真中控制机器人移动。

功能：
- 复用 gazebo.launch.py 启动仿真与话题桥接
- 启动 move_robot_node 循环发布 /cmd_vel（前进 3 s / 后退 3 s）
- 启动 robot_odom_node 打印 /odom 位姿与速度
- 键盘控制请在另一终端运行：
    ros2 run teleop_twist_keyboard teleop_twist_keyboard
  （注意：move_robot_node 与键盘控制同时发布会叠加速度指令，二选一）

运行方式：
    ros2 launch simulation_learning robot_control.launch.py
    ros2 launch simulation_learning robot_control.launch.py use_rviz:=false
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = FindPackageShare('simulation_learning').find('simulation_learning')

    default_world = os.path.join(pkg_share, 'worlds', 'hello.world')

    # ============================================================
    # launch 参数（透传给 gazebo.launch.py）
    # ============================================================
    world_arg = DeclareLaunchArgument(
        'world', default_value=default_world, description='Gazebo 世界文件绝对路径')
    model_arg = DeclareLaunchArgument(
        'model', default_value='mbot_with_laser_camera_gazebo.xacro',
        description='models/xacro/gazebo/ 目录下的 Xacro 模型文件名')
    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz', default_value='true', description='是否启动 RViz2')
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time', default_value='true', description='是否使用仿真时间')

    # ============================================================
    # 1. 包含 gazebo.launch.py：仿真环境 + 机器人 + 话题桥接
    # ============================================================
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, 'launch', 'gazebo.launch.py')),
        launch_arguments={
            'world': LaunchConfiguration('world'),
            'model': LaunchConfiguration('model'),
            'use_rviz': LaunchConfiguration('use_rviz'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }.items(),
    )

    # ============================================================
    # 2. move_robot_node：循环发布 /cmd_vel 控制机器人移动
    # ============================================================
    move_robot = Node(
        package='simulation_learning',
        executable='move_robot_node',
        name='move_robot',
        output='screen',
        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
    )

    # ============================================================
    # 3. robot_odom_node：订阅 /odom 打印位姿与速度
    # ============================================================
    robot_odom = Node(
        package='simulation_learning',
        executable='robot_odom_node',
        name='robot_odom',
        output='screen',
        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
    )

    return LaunchDescription([
        world_arg,
        model_arg,
        use_rviz_arg,
        use_sim_time_arg,
        gazebo,
        move_robot,
        robot_odom,
    ])
