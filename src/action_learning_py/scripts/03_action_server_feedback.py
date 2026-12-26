#!/usr/bin/env python3
"""
@file 03_action_server_feedback.py
@brief Action Server 进阶 —— 丰富的反馈与执行控制

知识点：
- 高频 Feedback 发布（10Hz）
- 执行进度精确计算
- 取消时的优雅停止与资源清理
- 多目标互斥（同一时刻只执行一个目标）
- GoalHandle 状态查询（is_active / is_cancel_requested）

与 01 的区别：
- 01 是最简版，1Hz 低频反馈
- 本版更接近生产代码：高频反馈、互斥执行、优雅取消
"""

import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node

from action_learning_py.action import CountUp


class FeedbackServer(Node):

    def __init__(self):
        super().__init__('feedback_server')

        # 当前执行中的目标句柄（用于互斥判断）
        self.current_goal_handle = None
        self.goal_lock = threading.Lock()

        self.action_server = ActionServer(
            self,
            CountUp,
            'count_up',
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            handle_accepted_callback=self.handle_accepted_callback,
            cancel_callback=self.cancel_callback)

        self.get_logger().info('=== Feedback Server started ===')
        self.get_logger().info('Features: 10Hz feedback, mutual exclusion, graceful cancel')

    def goal_callback(self, goal_request):
        self.get_logger().info(f'Received goal: target = {goal_request.target}')

        if goal_request.target <= 0:
            self.get_logger().warn('Rejected: target <= 0')
            return GoalResponse.REJECT

        # ── 互斥检查：如果正在执行，拒绝新目标 ──
        #    生产环境中可选择：抢占当前目标 / 排队 / 拒绝
        with self.goal_lock:
            if self.current_goal_handle is not None and self.current_goal_handle.is_active:
                self.get_logger().warn('Rejected: another goal is executing')
                return GoalResponse.REJECT

        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle):
        self.get_logger().info('Cancel request accepted')
        return CancelResponse.ACCEPT

    def handle_accepted_callback(self, goal_handle):
        """目标被接受后记录句柄，并调度执行任务"""
        with self.goal_lock:
            self.current_goal_handle = goal_handle
        # goal_handle.execute() 只是调度执行任务，不会阻塞 executor
        goal_handle.execute()

    def execute_callback(self, goal_handle):
        goal = goal_handle.request
        result = CountUp.Result()
        feedback = CountUp.Feedback()

        self.get_logger().info(f'Executing: target = {goal.target}')

        steps = goal.target
        sub_steps_per_sec = 10  # 10Hz → 每秒10个子步骤

        # ── 高频反馈：10Hz ──
        #    实际机器人控制中通常需要 10~100Hz 的反馈频率
        for step in range(steps + 1):
            for sub in range(sub_steps_per_sec):
                # ── 检查取消 ──
                if goal_handle.is_cancel_requested:
                    result.final_count = step
                    goal_handle.canceled()
                    self.get_logger().info(f'Goal canceled, current value: {step}')
                    self.cleanup_goal()
                    return result

                # ── 计算当前插值 ──
                fraction = sub / sub_steps_per_sec

                # ── 发布 Feedback ──
                feedback.current_count = step
                feedback.progress_percent = (step + fraction) / steps * 100.0
                goal_handle.publish_feedback(feedback)

                # 100ms 一个子步骤（10Hz）
                time.sleep(0.1)

            # 保存到结果序列
            result.sequence.append(step)

        # ── 成功完成 ──
        result.final_count = goal.target
        goal_handle.succeed()
        self.get_logger().info(f'Completed! final_count = {result.final_count}')
        self.cleanup_goal()
        return result

    def cleanup_goal(self):
        with self.goal_lock:
            self.current_goal_handle = None


def main(args=None):
    rclpy.init(args=args)

    node = FeedbackServer()

    # execute 回调运行在 executor 线程中，需要 MultiThreadedExecutor
    # 才能在执行期间并发处理取消请求等事件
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
