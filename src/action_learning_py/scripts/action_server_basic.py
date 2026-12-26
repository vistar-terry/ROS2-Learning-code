#!/usr/bin/env python3
"""
@file action_server_basic.py
@brief Action Server 基础 —— 斐波那契数列服务端

知识点：
- ActionServer 创建 Action Server
- goal_callback：决定接受/拒绝目标
- cancel_callback：决定允许/拒绝取消
- execute_callback：执行逻辑 + 发布 Feedback + 返回 Result
- MultiThreadedExecutor：execute 回调由 executor 调度执行，
  多线程执行器保证执行期间仍能并发处理取消请求等事件

功能：
  客户端指定 order（项数），服务端逐步计算斐波那契数列，
  每计算出一项就通过 Feedback 发布当前已生成的部分数列，
  最终通过 Result 返回完整的斐波那契数列。

运行：
  ros2 run action_learning_py action_server_basic
  ros2 action send_goal /fibonacci action_learning_py/action/Fibonacci "{order: 10}" --feedback
"""

import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node

from action_learning_py.action import Fibonacci


class FibonacciServer(Node):

    def __init__(self):
        super().__init__('fibonacci_server')

        # 创建 Action Server，并绑定回调：
        #   goal_callback     处理客户端的 send_goal 请求
        #   cancel_callback   处理客户端的取消请求
        #   execute_callback  目标被接受后由 executor 调度执行
        self.action_server = ActionServer(
            self,
            Fibonacci,
            'fibonacci',
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback)

        self.get_logger().info('=== Fibonacci Action Server started ===')
        self.get_logger().info('Action name: /fibonacci')
        self.get_logger().info('Waiting for client to send goal...')

    def goal_callback(self, goal_request):
        """目标合法性校验，决定接受或拒绝"""
        order = goal_request.order
        self.get_logger().info(f'Received goal request with order: {order}')

        # 斐波那契数列至少需要 1 项
        if order <= 0:
            self.get_logger().warn('Goal rejected: order must be > 0')
            return GoalResponse.REJECT

        self.get_logger().info(f'Goal accepted with order: {order}')
        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle):
        """决定允许或拒绝取消请求"""
        self.get_logger().info('Cancel request received, cancel accepted')
        return CancelResponse.ACCEPT

    def execute_callback(self, goal_handle):
        """执行逻辑：计算斐波那契数列，发布 Feedback，返回 Result"""
        order = goal_handle.request.order
        result = Fibonacci.Result()
        feedback = Fibonacci.Feedback()

        # 初始化斐波那契数列的前两项
        a, b = 0, 1

        for i in range(order):
            # ── 检查是否被取消 ──
            if goal_handle.is_cancel_requested:
                # 返回已计算出的部分数列
                result.sequence = list(feedback.current_sequence)
                goal_handle.canceled()
                self.get_logger().info(f'Goal canceled, computed {i}/{order} terms')
                return result

            # ── 计算当前项 ──
            if i == 0:
                current_value = 0
            elif i == 1:
                current_value = 1
            else:
                current_value = a + b
                a, b = b, current_value

            # ── 更新并发布 Feedback（当前已生成的部分数列）──
            feedback.current_sequence.append(current_value)
            goal_handle.publish_feedback(feedback)

            self.get_logger().info(f'Progress: {i + 1}/{order}, current term: {current_value}')

            # 保存到结果序列
            result.sequence.append(current_value)

            # 1Hz —— 每秒计算一项
            time.sleep(1.0)

        # ── 执行成功 ──
        goal_handle.succeed()
        self.get_logger().info(
            f'Goal completed! Fibonacci sequence has {len(result.sequence)} terms')
        return result


def main(args=None):
    rclpy.init(args=args)

    node = FibonacciServer()

    # execute 回调由 executor 调度执行，执行期间还需要并发处理其他事件
    # （如取消请求），因此使用 MultiThreadedExecutor
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
