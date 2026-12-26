#!/usr/bin/env python3
"""
@file action_client_basic.py
@brief Action Client 基础 —— 斐波那契数列客户端

知识点：
- ActionClient 创建 Action Client
- wait_for_server() 等待服务端上线
- send_goal_async() 异步发送目标
- 目标响应 / 反馈 / 结果三个回调的处理
- 通过 Future 链式注册回调（对应 C++ 的 SendGoalOptions）

运行（先启动 action_server_basic）：
  ros2 run action_learning_py action_client_basic
"""

import rclpy
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from action_learning_py.action import Fibonacci


class FibonacciClient(Node):

    def __init__(self):
        super().__init__('fibonacci_client')

        # 创建 Action Client，入参为节点、Action类型、Action名称
        self.client = ActionClient(self, Fibonacci, 'fibonacci')

        self.get_logger().info('=== Fibonacci Action Client created ===')

        # 等待服务端上线
        if not self.client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error('Action Server /fibonacci not available, exiting')
            return

        self.get_logger().info('Action Server is available, sending goal...')

        # 发送目标：计算前 10 项斐波那契数列
        self.send_goal(10)

    def format_sequence(self, seq):
        """将数列格式化为字符串，方便日志输出"""
        return '[' + ', '.join(str(v) for v in seq) + ']'

    def send_goal(self, order):
        """发送目标：创建目标对象、异步发送、注册回调"""
        # 1.创建目标消息
        goal_msg = Fibonacci.Goal()
        goal_msg.order = order

        # 2.异步发送目标，并注册反馈回调
        self.get_logger().info(f'Sending goal, order: {order}')
        self.send_goal_future = self.client.send_goal_async(
            goal_msg, feedback_callback=self.feedback_callback)

        # 3.注册目标响应回调（服务端接受/拒绝目标时触发）
        self.send_goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        """目标响应回调：服务端接受或拒绝目标时触发"""
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Goal rejected!')
            return

        self.get_logger().info('Goal accepted, waiting for execution...')

        # 注册结果回调（目标执行完成时触发）
        self.result_future = goal_handle.get_result_async()
        self.result_future.add_done_callback(self.result_callback)

    def feedback_callback(self, feedback_msg):
        """反馈回调：服务端发布反馈时触发

        注意：入参是完整的反馈消息（包含 goal_id 与 feedback 两个字段），
        实际反馈内容通过 feedback_msg.feedback 获取。
        """
        self.get_logger().info(
            'Feedback received: '
            f'{self.format_sequence(feedback_msg.feedback.current_sequence)}')

    def result_callback(self, future):
        """结果回调：目标执行完成时触发（成功/失败/取消）"""
        result_response = future.result()

        if result_response.status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info(
                'Goal succeeded! Fibonacci sequence: '
                f'{self.format_sequence(result_response.result.sequence)}')
        elif result_response.status == GoalStatus.STATUS_ABORTED:
            self.get_logger().error('Goal aborted!')
        elif result_response.status == GoalStatus.STATUS_CANCELED:
            self.get_logger().warn(
                'Goal canceled, partial sequence: '
                f'{self.format_sequence(result_response.result.sequence)}')
        else:
            self.get_logger().error('Unknown result code')


def main(args=None):
    rclpy.init(args=args)

    node = FibonacciClient()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
