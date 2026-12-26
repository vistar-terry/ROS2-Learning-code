"""
launch/gazebo.launch.py
Gazebo Harmonic（gz sim）仿真启动文件。

运行方式：
    ros2 launch simulation_learning gazebo.launch.py
    ros2 launch simulation_learning gazebo.launch.py use_rviz:=false
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, SetParameter
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = FindPackageShare('simulation_learning').find('simulation_learning')
    gz_sim_share = get_package_share_directory('ros_gz_sim')

    default_world = os.path.join(pkg_share, 'worlds', 'hello.world')
    default_rviz = os.path.join(pkg_share, 'config', 'mbot_gazebo.rviz')

    # ============================================================
    # launch 参数
    # ============================================================
    world_arg = DeclareLaunchArgument(
        'world', default_value=default_world, description='Gazebo 世界文件（SDF）绝对路径')
    # model 只需给 models/xacro/gazebo/ 下的文件名：
    #   mbot_gazebo / mbot_with_laser_gazebo / mbot_with_camera_gazebo /
    #   mbot_with_laser_camera_gazebo（默认，激光+相机）/ mbot_with_kinect_gazebo
    model_arg = DeclareLaunchArgument(
        'model', default_value='mbot_with_laser_camera_gazebo.xacro',
        description='models/xacro/gazebo/ 目录下的 Xacro 模型文件名')
    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz', default_value='true', description='是否启动 RViz2')
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time', default_value='true', description='是否使用仿真时间')

    # ============================================================
    # 1. 启动 Gazebo Harmonic（-r 表示加载世界后立即开始仿真）
    # ============================================================
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gz_sim_share, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': ['-r ', LaunchConfiguration('world')]}.items(),
    )

    # 运行期用 xacro 展开模型作为 robot_description
    model_path = PathJoinSubstitution(
        [pkg_share, 'models', 'xacro', 'gazebo', LaunchConfiguration('model')])
    robot_description_content = ParameterValue(
        Command(['xacro ', model_path]), value_type=str)

    # ============================================================
    # 2. robot_state_publisher：发布 TF（结合桥接的 /joint_states）
    #    frame_prefix：gz-sim 会给 TF frame 加模型名前缀（mycar/odom、
    #    mycar/base_footprint、mycar/base_footprint/laser），RSP 侧同样加
    #    mycar/ 前缀，保证两棵 TF 树拼接一致
    # ============================================================
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description_content,
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'frame_prefix': 'mycar/',
        }],
    )

    # ============================================================
    # 3. 在 Gazebo 中生成机器人模型（-topic 从话题读取 URDF 文本）
    # ============================================================
    spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_entity',
        output='screen',
        arguments=['-topic', 'robot_description', '-name', 'mycar'],
    )

    # ============================================================
    # 4. ros_gz_bridge 话题桥接
    #    格式：<话题>@<ROS2 类型><方向符号><Gazebo 类型>
    #    '@' 双向、'[' Gazebo→ROS2、']' ROS2→Gazebo
    # ============================================================
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='parameter_bridge',
        output='screen',
        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
        arguments=[
            # Gazebo → ROS2：仿真时钟（use_sim_time=true 的节点依赖它，缺失则
            # robot_state_publisher 等节点时钟不走、不发布 TF）
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            # ROS2 → Gazebo：速度指令
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            # Gazebo → ROS2：里程计、关节状态、激光扫描
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            # 相机图像与相机参数（渲染型传感器，由 world 的 sensors-system 驱动）
            '/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
            '/camera/image_raw_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            # TF：gz-sim 8 把差速插件的 TF 发布在 /model/mycar/tf（模型命名空间），
            # remap 成 /tf 后与 robot_state_publisher 的 TF 合成一棵树
            '/model/mycar/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
        ],
        remappings=[
            ('/model/mycar/tf', '/tf'),
        ],
    )

    # ============================================================
    # 5. 传感器 frame 衔接：gz 发布的 /scan 头部 frame 是 scoped 名
    #    mycar/base_footprint/laser，与 URDF 的 laser_link 不同名；
    #    用一条静态 TF（即 laser_joint 的原点 0,0,0.105）把两棵树拼起来
    # ============================================================
    laser_frame_fix = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='laser_frame_fix',
        output='screen',
        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
        arguments=[
            '--x', '0', '--y', '0', '--z', '0.105',
            '--frame-id', 'mycar/base_link',
            '--child-frame-id', 'mycar/base_footprint/laser',
        ],
    )

    # 相机传感器 frame 同理（与 ROS1 教程一致：camera_joint 原点 0.18,0,0.055）
    camera_frame_fix = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='camera_frame_fix',
        output='screen',
        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
        arguments=[
            '--x', '0.18', '--y', '0', '--z', '0.055',
            '--frame-id', 'mycar/base_link',
            '--child-frame-id', 'mycar/base_footprint/camera',
        ],
    )

    # ============================================================
    # 5. RViz2 可视化（Fixed Frame=odom，含 Odometry 显示）
    # ============================================================
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', default_rviz],
        output='screen',
        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
        condition=IfCondition(LaunchConfiguration('use_rviz')),
    )

    return LaunchDescription([
        world_arg,
        model_arg,
        use_rviz_arg,
        use_sim_time_arg,
        # 进程级全局参数：除各节点主节点外，RViz 内部自建的 TF listener 节点
        # （transform_listener_impl_*）也会使用仿真时间；否则该节点按 wall time
        # 清理 tf2 缓存，sim-time 的 TF 会被当成过期数据丢弃，RViz 报 No transform
        SetParameter(name='use_sim_time', value=LaunchConfiguration('use_sim_time')),
        gz_sim,
        robot_state_publisher,
        spawn_entity,
        bridge,
        laser_frame_fix,
        camera_frame_fix,
        rviz_node,
    ])
