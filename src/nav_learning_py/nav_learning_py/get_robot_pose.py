#!/usr/bin/env python3
"""
get_robot_pose.py
使用 TF 获取机器人在地图中的实时位姿（书第7章 7.4.2 节）

amcl 节点正常工作后会发布 map 到机器人基础坐标系之间的 TF 变换，
监听该变换即可实时获取机器人在地图中的位置。

运行方式（先启动仿真与导航，初始化位姿后运行）：
    ros2 run nav_learning_py get_robot_pose
"""

import rclpy
from rclpy.node import Node
from tf2_ros import TransformListener, Buffer
from tf_transformations import euler_from_quaternion


class TFListener(Node):

    def __init__(self):
        super().__init__('tf2_listener')
        # 声明机器人基础坐标系（mbot 仿真机器人带 mbot/ 前缀，见第五章）
        self.declare_parameter('base_frame', 'mbot/base_footprint')

        # TF 缓冲区与监听器
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)

        # 1Hz 查询一次
        self.timer = self.create_timer(1.0, self.get_transform)

    def get_transform(self):
        base_frame = self.get_parameter('base_frame').value
        try:
            # 查询 map -> base_frame 的最新变换，最多等待 1 秒
            tf = self.buffer.lookup_transform(
                'map', base_frame, rclpy.time.Time(seconds=0),
                rclpy.time.Duration(seconds=1))
            transform = tf.transform
            rotation_euler = euler_from_quaternion([
                transform.rotation.x,
                transform.rotation.y,
                transform.rotation.z,
                transform.rotation.w])
            self.get_logger().info(
                f'平移:{transform.translation}, '
                f'旋转四元数:{transform.rotation}, '
                f'旋转欧拉角:{rotation_euler}')
        except Exception as e:
            self.get_logger().warn(f'不能够获取坐标变换, 原因: {str(e)}')


def main():
    rclpy.init()
    node = TFListener()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
