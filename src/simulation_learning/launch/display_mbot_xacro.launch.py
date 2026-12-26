"""
launch/display_mbot_xacro.launch.py
在 RViz2 中显示 mbot 系列 Xacro 模型（对应 ROS1 版 xacro display launch 的合并版）

功能：
- 通过 model 参数选择 models/xacro/ 下的任意 Xacro 文件，运行时调用 xacro 展开
- 启动 joint_state_publisher 发布关节状态
- 启动 robot_state_publisher 发布 TF
- 启动 RViz2，加载 mbot.rviz 配置

运行方式：
    ros2 launch simulation_learning display_mbot_xacro.launch.py
    ros2 launch simulation_learning display_mbot_xacro.launch.py model:=mbot_base.xacro
    ros2 launch simulation_learning display_mbot_xacro.launch.py \
        model:=mbot_with_laser_camera.xacro
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = FindPackageShare('simulation_learning').find('simulation_learning')

    default_rviz_config = os.path.join(pkg_share, 'config', 'mbot.rviz')

    # ============================================================
    # launch 参数：模型文件（models/xacro/ 下的文件名）
    # ============================================================
    model_arg = DeclareLaunchArgument(
        'model',
        default_value='mbot_with_laser_camera.xacro',
        description='models/xacro/ 目录下的 Xacro 文件名',
    )
    rviz_config_arg = DeclareLaunchArgument(
        'rvizconfig',
        default_value=default_rviz_config,
        description='RViz 配置文件的绝对路径',
    )

    # 模型文件的完整路径 = <pkg_share>/models/xacro/<model>
    model_path = PathJoinSubstitution(
        [pkg_share, 'models', 'xacro', LaunchConfiguration('model')])

    # 运行期执行 `xacro <model_path>` 展开模型，结果作为 robot_description 参数
    # （等价于 ROS1 的 <param name="robot_description" command="$(find xacro)/xacro ..." />）
    robot_description_content = ParameterValue(
        Command(['xacro ', model_path]), value_type=str)

    # ============================================================
    # robot_state_publisher 节点：根据 URDF 与 /joint_states 发布 TF
    # ============================================================
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description_content}],
    )

    # ============================================================
    # joint_state_publisher 节点：为 URDF 中未指定的关节发布默认值
    # ============================================================
    joint_state_publisher = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        output='screen',
    )

    # ============================================================
    # RViz2 可视化节点
    # ============================================================
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', LaunchConfiguration('rvizconfig')],
        output='screen',
    )

    return LaunchDescription([
        model_arg,
        rviz_config_arg,
        robot_state_publisher,
        joint_state_publisher,
        rviz_node,
    ])
