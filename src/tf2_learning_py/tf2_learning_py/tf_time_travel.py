#!/usr/bin/env python3
"""
tf_time_travel.py
ROS2 TF时间旅行示例（Python版）

功能：演示如何查询特定时间点的TF变换
场景：回放bag数据时查询历史变换、多传感器时间同步等

运行方式：
    # 终端1：运行动态广播器
    ros2 run tf2_learning_py dynamic_tf_broadcaster_py
    # 终端2：运行时间旅行示例
    ros2 run tf2_learning_py tf_time_travel_py
"""

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
from tf2_ros import TransformException
from tf2_ros import ExtrapolationException


class TfTimeTravel(Node):
    """TF时间旅行节点"""

    def __init__(self):
        super().__init__('tf_time_travel_py')
        self.count = 0

        # 创建TF缓冲区，缓存时间30秒
        self.tf_buffer = Buffer(cache_time=Duration(seconds=30))
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # 每3秒执行一次查询演示
        self.timer = self.create_timer(3.0, self.demo_time_travel)

        self.get_logger().info('TF时间旅行(Python)示例已启动')

    def demo_time_travel(self):
        """演示不同时间点的TF查询"""

        self.count += 1
        self.get_logger().info(f'\n========== 第{self.count}次查询 ==========')

        # ============================================================
        # 1. 查询最新变换
        # ============================================================
        try:
            latest_tf = self.tf_buffer.lookup_transform(
                'base_link', 'rotating_sensor', rclpy.time.Time())
            self.get_logger().info(
                f'[最新变换] x={latest_tf.transform.translation.x:.3f}, '
                f'y={latest_tf.transform.translation.y:.3f}'
            )
        except TransformException as ex:
            self.get_logger().warn(f'查询最新变换失败: {ex}')
            return

        # ============================================================
        # 2. 查询2秒前的变换
        # ============================================================
        try:
            now = self.get_clock().now()
            two_sec_ago = now - Duration(seconds=2)

            past_tf = self.tf_buffer.lookup_transform(
                'base_link', 'rotating_sensor', two_sec_ago)
            self.get_logger().info(
                f'[2秒前的变换] x={past_tf.transform.translation.x:.3f}, '
                f'y={past_tf.transform.translation.y:.3f}'
            )
        except ExtrapolationException as ex:
            self.get_logger().warn(f'2秒前的变换超出缓存范围: {ex}')
        except TransformException as ex:
            self.get_logger().warn(f'查询历史变换失败: {ex}')

        # ============================================================
        # 3. 高级API：指定源时间和目标时间的变换
        #    这在多传感器融合中非常有用
        #    例如：获取"在时间t1时，从frame_A到frame_B的变换，
        #          但使用时间t2时的frame_A作为参考"
        #
        #    API: lookup_transform_full(target_frame, target_time,
        #                              source_frame, source_time,
        #                              fixed_frame, timeout)
        # ============================================================
        try:
            now = self.get_clock().now()
            # ⚠️ 目标时间取 100ms 前，而不是当前时刻：
            #    TF 数据的传输和接收有延迟，查询"当前时刻"时最新数据
            #    往往略早于当前时间，会触发"外推到未来"（extrapolation
            #    into the future）异常，这是 TF 使用中的经典坑。
            #    实践中通常查询 100ms 前的时刻以容忍传输延迟。
            target_time = now - Duration(seconds=0.1)
            one_sec_ago = now - Duration(seconds=1)

            advanced_tf = self.tf_buffer.lookup_transform_full(
                'base_link',             # 目标坐标系
                target_time,             # 目标时间（100ms前）
                'rotating_sensor',       # 源坐标系
                one_sec_ago,             # 源时间（1秒前）
                'odom',                  # 固定参考坐标系
                Duration(seconds=0.1))   # 超时

            self.get_logger().info(
                f'[高级API变换] 在odom参考系下，将1秒前rotating_sensor中的点'
                f'变换到当前base_link中: '
                f'x={advanced_tf.transform.translation.x:.3f}, '
                f'y={advanced_tf.transform.translation.y:.3f}'
            )
        except TransformException as ex:
            self.get_logger().warn(f'高级API查询失败: {ex}')

        # ============================================================
        # 4. canTransform 带时间检查
        # ============================================================
        five_sec_ago = self.get_clock().now() - Duration(seconds=5)
        # return_debug_tuple=True 时返回 (是否可用, 错误信息) 元组
        can_transform, error_msg = self.tf_buffer.can_transform(
            'base_link', 'rotating_sensor', five_sec_ago,
            return_debug_tuple=True)
        if can_transform:
            self.get_logger().info('5秒前的变换可用')
        else:
            self.get_logger().info(f'5秒前的变换不可用: {error_msg}')


def main(args=None):
    rclpy.init(args=args)
    node = TfTimeTravel()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
