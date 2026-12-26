#!/usr/bin/env python3
"""
@file 05_action_cancel_demo.py
@brief Action 取消演示 —— 服务端 + 客户端（同一进程）

知识点：
- goal_handle.cancel_goal_async() 主动取消目标
- 服务端 is_cancel_requested 检测取消
- 服务端 goal_handle.canceled() 优雅终止
- 取消后的资源清理
- 定时器触发取消（提前创建并暂停，目标被接受后再 reset）

运行：
  ros2 run action_learning_py 05_action_cancel_demo
  （自包含：服务端+客户端在同一进程中）
"""

import time

import rclpy
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node

from action_learning_py.action import CountUp


class CancelableServer(Node):
    """服务端：支持优雅取消"""

    def __init__(self):
        super().__init__('cancelable_server')

        self.action_server = ActionServer(
            self,
            CountUp,
            'count_up',
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback)

        self.get_logger().info('[Server] Cancelable Action Server started')

    def goal_callback(self, goal_request):
        self.get_logger().info(f'[Server] Goal accepted: target = {goal_request.target}')
        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle):
        self.get_logger().info('[Server] Cancel request received -> accepted')
        return CancelResponse.ACCEPT

    def execute_callback(self, goal_handle):
        goal = goal_handle.request
        result = CountUp.Result()
        feedback = CountUp.Feedback()

        self.get_logger().info(f'[Server] Executing (target={goal.target})...')

        for i in range(goal.target + 1):
            # ── 关键：每一步都检查是否被取消 ──
            if goal_handle.is_cancel_requested:
                # ── 优雅停止：清理资源、保存中间结果 ──
                self.get_logger().info('[Server] Execution canceled, cleaning up resources...')

                # 模拟资源清理（关闭文件、停止硬件等）
                time.sleep(0.2)

                result.final_count = i
                result.sequence.append(i)
                goal_handle.canceled()

                self.get_logger().info(f'[Server] Canceled, final value: {i}')
                return result

            feedback.current_count = i
            feedback.progress_percent = i / goal.target * 100.0
            goal_handle.publish_feedback(feedback)

            self.get_logger().info(f'[Server] Progress: {i}/{goal.target}')

            result.sequence.append(i)
            time.sleep(1.0)

        result.final_count = goal.target
        goal_handle.succeed()
        self.get_logger().info(f'[Server] Completed! final = {result.final_count}')
        return result


class CancelClient(Node):
    """客户端：发送目标后定时取消"""

    def __init__(self):
        super().__init__('cancel_client')

        self.client = ActionClient(self, CountUp, 'count_up')
        self.current_goal_handle = None

        self.get_logger().info('[Client] Waiting for Action Server...')

        if not self.client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error('[Client] Server not available')
            return

        # 提前创建定时器并暂停（避免在回调中创建实体），目标被接受后再启动
        self.cancel_timer = self.create_timer(3.0, self.cancel_timer_callback)
        self.cancel_timer.cancel()

        # ── 发送一个长时间目标 ──
        goal_msg = CountUp.Goal()
        goal_msg.target = 20  # 20秒才能完成

        self.get_logger().info('[Client] Sending goal: target = 20 (will cancel in 3s)')
        send_goal_future = self.client.send_goal_async(
            goal_msg, feedback_callback=self.feedback_callback)
        send_goal_future.add_done_callback(self.goal_response_callback)

    def cancel_timer_callback(self):
        self.get_logger().info('[Client] >>> Sending cancel request!')
        self.current_goal_handle.cancel_goal_async()
        self.cancel_timer.cancel()  # 只触发一次

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if goal_handle.accepted:
            self.get_logger().info('[Client] Goal accepted, will cancel in 3s...')
            # 保存 goal_handle 用于后续取消
            self.current_goal_handle = goal_handle

            # ── 3秒后自动取消 ──
            self.cancel_timer.reset()

            # 注册结果回调
            result_future = goal_handle.get_result_async()
            result_future.add_done_callback(self.result_callback)
        else:
            self.get_logger().error('[Client] Goal rejected')

    def feedback_callback(self, feedback_msg):
        fb = feedback_msg.feedback
        self.get_logger().info(
            f'[Client] Feedback: {fb.current_count} ({fb.progress_percent:.1f}%)')

    def result_callback(self, future):
        result_response = future.result()
        if result_response.status == GoalStatus.STATUS_CANCELED:
            self.get_logger().warn(
                f'[Client] Goal canceled! final = {result_response.result.final_count}')
        elif result_response.status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info(
                f'[Client] Goal succeeded! final = {result_response.result.final_count}')


def main(args=None):
    rclpy.init(args=args)

    # 使用 MultiThreadedExecutor 让 Server 和 Client 并发运行
    executor = MultiThreadedExecutor(num_threads=4)

    server = CancelableServer()
    client = CancelClient()

    executor.add_node(server)
    executor.add_node(client)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        server.destroy_node()
        client.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
