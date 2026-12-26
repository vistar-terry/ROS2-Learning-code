"""
launch/display_mbot_urdf.launch.py
在 RViz2 中显示 mbot 系列 URDF 模型（对应 ROS1 版 7 个 urdf launch 的合并版）

功能：
- 通过 model 参数选择 models/urdf/ 下的任意 URDF 文件
- 启动 joint_state_publisher 发布关节状态（轮子/脚轮的 continuous 关节）
- 启动 robot_state_publisher 发布 TF
- 启动 RViz2，加载 mbot.rviz 配置

运行方式：
    ros2 launch simulation_learning display_mbot_urdf.launch.py
    ros2 launch simulation_learning display_mbot_urdf.launch.py model:=mbot_base.urdf
    ros2 launch simulation_learning display_mbot_urdf.launch.py \
        model:=mbot_with_laser_camera_base_link.urdf
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def launch_setup(context, *args, **kwargs):
    pkg_share = FindPackageShare('simulation_learning').find('simulation_learning')

    # 在运行期解析 model 参数并读取 URDF 文件内容
    model_name = LaunchConfiguration('model').perform(context)
    model_file = os.path.join(pkg_share, 'models', 'urdf', model_name)
    with open(model_file, 'r', encoding='utf-8') as f:
        robot_description_content = f.read()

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
        arguments=['-d', LaunchConfiguration('rvizconfig').perform(context)],
        output='screen',
    )

    return [robot_state_publisher, joint_state_publisher, rviz_node]


def generate_launch_description():
    default_rviz_config = os.path.join(
        FindPackageShare('simulation_learning').find('simulation_learning'),
        'config', 'mbot.rviz')

    # ============================================================
    # launch 参数：模型文件（models/urdf/ 下的文件名）与 RViz 配置
    # ============================================================
    model_arg = DeclareLaunchArgument(
        'model',
        default_value='mbot_with_laser_camera_floor_link.urdf',
        description='models/urdf/ 目录下的 URDF 文件名',
    )
    rviz_config_arg = DeclareLaunchArgument(
        'rvizconfig',
        default_value=default_rviz_config,
        description='RViz 配置文件的绝对路径',
    )

    return LaunchDescription([
        model_arg,
        rviz_config_arg,
        OpaqueFunction(function=launch_setup),
    ])
