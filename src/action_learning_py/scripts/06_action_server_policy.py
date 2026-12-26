#!/usr/bin/env python3
"""
@file 06_action_server_policy.py
@brief Action Server 目标策略 —— 接受/拒绝/抢占

知识点：
- 目标验证与拒绝策略
- 抢占（Preempt）：新目标替换正在执行的目标
- 两种策略模式：REJECT（拒绝新目标）/ PREEMPT（抢占旧目标）
- handle_accepted_callback 中的并发控制

⚠️ 抢占的正确实现：
  不能在 goal_callback 中直接终止旧目标，
  正确做法：execute 回调中检测自己是否仍是当前目标，
  如果不是则自行取消（被新目标抢占）
"""

import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node

from action_learning_py.action import CountUp


class PolicyServer(Node):

    def __init__(self):
        super().__init__('policy_server')

        self.goal_lock = threading.Lock()
        self.current_goal_handle = None

        # 通过参数配置策略：preempt / reject
        self.declare_parameter('policy', 'preempt')
        policy_str = self.get_parameter('policy').value
        if policy_str == 'reject':
            self.policy = 'REJECT'
            self.get_logger().info('Policy: REJECT (reject new goal when busy)')
        else:
            self.policy = 'PREEMPT'
            self.get_logger().info('Policy: PREEMPT (preempt old goal when busy)')

        self.action_server = ActionServer(
            self,
            CountUp,
            'count_up',
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            handle_accepted_callback=self.handle_accepted_callback,
            cancel_callback=self.cancel_callback)

        self.get_logger().info('=== Policy Server started ===')

    def goal_callback(self, goal_request):
        self.get_logger().info(f'Received goal: target = {goal_request.target}')

        if goal_request.target <= 0:
            self.get_logger().warn('Rejected: target <= 0')
            return GoalResponse.REJECT

        with self.goal_lock:
            if self.current_goal_handle is not None and self.current_goal_handle.is_active:
                # ── 策略1: REJECT ──
                if self.policy == 'REJECT':
                    self.get_logger().warn(
                        'REJECT: goal in progress, rejecting new goal')
                    return GoalResponse.REJECT

                # ── 策略2: PREEMPT ──
                #    接受新目标，旧目标会在 execute 中检测到被抢占并自行取消
                self.get_logger().info(
                    'PREEMPT: preempting current goal, accepting new goal')

        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle):
        self.get_logger().info('Cancel accepted')
        return CancelResponse.ACCEPT

    def handle_accepted_callback(self, goal_handle):
        with self.goal_lock:
            # 替换当前目标 → 旧目标的 execute 回调会检测到
            # current_goal_handle 已不再指向自己，从而自行取消
            self.current_goal_handle = goal_handle
        # 调度执行任务
        goal_handle.execute()

    def execute_callback(self, goal_handle):
        goal = goal_handle.request
        result = CountUp.Result()
        feedback = CountUp.Feedback()

        self.get_logger().info(f'Executing goal: target = {goal.target}')

        for i in range(goal.target + 1):
            # ── 检查是否被抢占（PREEMPT 策略）──
            #    如果 current_goal_handle 不再指向自己，
            #    说明有新目标已经取代了当前目标
            with self.goal_lock:
                if self.current_goal_handle is not goal_handle:
                    result.final_count = i
                    result.sequence.append(i)
                    # 被新目标抢占：注意 rclpy 中 EXECUTING 状态下只能合法迁移到
                    # ABORTED（不能直接 canceled()，那是 CANCELING 状态专属），
                    # 客户端将收到 STATUS_ABORTED，语义上等价于"被抢占"
                    goal_handle.abort()
                    self.get_logger().warn(
                        f'Goal preempted (target={goal.target}), current: {i}')
                    return result

            # ── 检查是否被客户端取消 ──
            if goal_handle.is_cancel_requested:
                result.final_count = i
                goal_handle.canceled()
                self.get_logger().warn(
                    f'Goal canceled by client (target={goal.target}), current: {i}')
                return result

            feedback.current_count = i
            feedback.progress_percent = i / goal.target * 100.0
            goal_handle.publish_feedback(feedback)

            self.get_logger().info(
                f'In progress: {i}/{goal.target} ({feedback.progress_percent:.1f}%)')

            result.sequence.append(i)
            time.sleep(1.0)

        result.final_count = goal.target
        goal_handle.succeed()
        self.get_logger().info(f'Completed! final = {result.final_count}')

        # 清理
        with self.goal_lock:
            if self.current_goal_handle is goal_handle:
                self.current_goal_handle = None
        return result


def main(args=None):
    rclpy.init(args=args)

    node = PolicyServer()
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
