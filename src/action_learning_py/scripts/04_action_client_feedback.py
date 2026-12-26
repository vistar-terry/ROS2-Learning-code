#!/usr/bin/env python3
"""
@file 04_action_client_feedback.py
@brief Action Client 进阶 —— 反馈处理与进度条显示

知识点：
- 反馈数据的实际处理（进度条、ETA 估算）
- 动态目标值（通过 ROS2 参数）
- 交互式命令发送（通过话题触发）
- 多次发送目标
"""

import rclpy
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

from action_learning_py.action import CountUp


class FeedbackClient(Node):

    def __init__(self):
        super().__init__('feedback_client')

        self.client = ActionClient(self, CountUp, 'count_up')

        # 记录目标开始时间，用于 ETA 估算
        self.start_time = None

        # 声明参数：目标值可配置
        self.declare_parameter('target', 5)

        # 订阅命令话题：可随时发送新目标
        self.create_subscription(String, '/client_cmd', self.cmd_callback, 10)

        self.get_logger().info('=== Feedback Client created ===')
        self.get_logger().info('Waiting for Action Server...')

        if not self.client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error('Action Server not available')
            return

        self.get_logger().info('Action Server is available')

        # 自动发送一次目标
        self.send_goal(self.get_parameter('target').value)

    def cmd_callback(self, msg):
        """话题命令触发发送：ros2 topic pub --once /client_cmd std_msgs/msg/String "{data: 'send'}\""""
        if msg.data == 'send':
            self.send_goal(self.get_parameter('target').value)

    def send_goal(self, target):
        goal_msg = CountUp.Goal()
        goal_msg.target = target

        self.get_logger().info(f'>>> Sending goal: target = {target}')
        send_goal_future = self.client.send_goal_async(
            goal_msg, feedback_callback=self.feedback_callback)
        # 通过 lambda 默认参数把 target 传递给回调
        send_goal_future.add_done_callback(
            lambda future, t=target: self.goal_response_callback(future, t))

    def goal_response_callback(self, future, target):
        """目标响应回调"""
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error(f'Goal rejected (target={target})')
            return

        self.get_logger().info(f'Goal accepted (target={target}), executing...')
        self.start_time = self.get_clock().now()

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.result_callback)

    def feedback_callback(self, feedback_msg):
        """反馈回调 —— 进度条 + ETA"""
        fb = feedback_msg.feedback

        # ── 绘制进度条 ──
        #  [########------------] 40.0% | current=4, ETA=6.0s
        bar_width = 20
        progress = fb.progress_percent / 100.0
        filled = int(bar_width * progress)
        bar = '#' * filled + '-' * (bar_width - filled)

        # ── 估算剩余时间 (ETA) ──
        eta_str = 'calculating...'
        if self.start_time is not None and progress > 0.01:
            elapsed = (self.get_clock().now() - self.start_time).nanoseconds / 1e9
            eta = elapsed / progress * (1.0 - progress)
            eta_str = f'{eta:.1f}s'

        self.get_logger().info(
            f'[{bar}] {fb.progress_percent:.1f}% | current={fb.current_count}, ETA={eta_str}')

    def result_callback(self, future):
        """结果回调"""
        result_response = future.result()
        elapsed = 0.0
        if self.start_time is not None:
            elapsed = (self.get_clock().now() - self.start_time).nanoseconds / 1e9

        if result_response.status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info(
                f'Succeeded! final={result_response.result.final_count}, '
                f'elapsed={elapsed:.1f}s, seq_len={len(result_response.result.sequence)}')
        elif result_response.status == GoalStatus.STATUS_ABORTED:
            self.get_logger().error(f'Aborted, elapsed={elapsed:.1f}s')
        elif result_response.status == GoalStatus.STATUS_CANCELED:
            self.get_logger().warn(f'Canceled, elapsed={elapsed:.1f}s')
        else:
            self.get_logger().error('Unknown result')


def main(args=None):
    rclpy.init(args=args)

    node = FeedbackClient()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
