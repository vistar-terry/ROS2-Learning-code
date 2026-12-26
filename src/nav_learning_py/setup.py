from setuptools import find_packages, setup

package_name = 'nav_learning_py'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # 安装配置文件
        ('share/' + package_name + '/config', ['config/patrol_config.yaml']),
        # 安装 launch 文件
        ('share/' + package_name + '/launch',
            ['launch/patrol.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='xu_weihao',
    maintainer_email='user@example.com',
    description='机器人导航应用学习包（Python版）：位姿初始化、TF定位、单点/路点导航、自动巡检',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            # 使用 nav2_simple_commander 初始化机器人位姿（书7.4.1节）
            'init_robot_pose = nav_learning_py.init_robot_pose:main',
            # 使用TF获取机器人实时位置（书7.4.2节）
            'get_robot_pose = nav_learning_py.get_robot_pose:main',
            # 调用接口进行单点导航（书7.4.3节）
            'nav_to_pose = nav_learning_py.nav_to_pose:main',
            # 使用接口完成路点导航（书7.4.4节）
            'waypoint_follower = nav_learning_py.waypoint_follower:main',
            # 自动巡检机器人控制节点（书7.5节）
            'patrol_node = nav_learning_py.patrol_node:main',
            # 语音播报服务节点（书7.5.3节）
            'speaker = nav_learning_py.speaker:main',
        ],
    },
)
