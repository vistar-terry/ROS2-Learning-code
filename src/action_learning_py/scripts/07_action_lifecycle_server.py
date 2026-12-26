#!/usr/bin/env python3
"""
@file 07_action_lifecycle_server.py
@brief LifecycleNode 作为 Action Server —— 按状态启停 Action 服务

知识点：
- rclpy.lifecycle.LifecycleNode 与 ActionServer 的配合
- on_configure 中创建 Action Server
- on_activate / on_deactivate 控制是否接受新目标
- on_cleanup / on_shutdown 销毁 Action Server
- 生命周期状态对 Action 行为的影响

生命周期与 Action 的关系：
  Unconfigured → 不提供服务
  Inactive     → 服务存在但拒绝所有新目标（可查询、可取消旧目标）
  Active       → 正常接受和执行目标
  Finalized    → 服务已销毁

用法：
  ros2 run action_learning_py 07_action_lifecycle_server
  ros2 lifecycle set /lifecycle_action_server configure
  ros2 lifecycle set /lifecycle_action_server activate
"""

import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.lifecycle import LifecycleNode, TransitionCallbackReturn

from action_learning_py.action import CountUp


class LifecycleActionServer(LifecycleNode):

    def __init__(self):
        super().__init__('lifecycle_action_server')

        self.action_server = None
        self.accepting_goals = False

        self.get_logger().info('=== Lifecycle Action Server created ===')

    # ── on_configure：创建 Action Server ──
    def on_configure(self, state):
        self.get_logger().info('[on_configure] Creating Action Server...')

        # 在 configure 阶段创建 Action Server
        # 此时服务端点已注册，但不接受目标
        self.action_server = ActionServer(
            self,
            CountUp,
            'count_up',
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback)

        self.get_logger().info('[on_configure] Action Server created (not accepting goals yet)')
        return TransitionCallbackReturn.SUCCESS

    # ── on_activate：开始接受目标 ──
    def on_activate(self, state):
        self.get_logger().info('[on_activate] Start accepting goals')
        self.accepting_goals = True
        return TransitionCallbackReturn.SUCCESS

    # ── on_deactivate：停止接受新目标 ──
    def on_deactivate(self, state):
        self.get_logger().info('[on_deactivate] Stop accepting new goals')
        self.accepting_goals = False
        return TransitionCallbackReturn.SUCCESS

    # ── on_cleanup：销毁 Action Server ──
    def on_cleanup(self, state):
        self.get_logger().info('[on_cleanup] Destroying Action Server')
        self.destroy_action_server()
        return TransitionCallbackReturn.SUCCESS

    # ── on_shutdown：最终清理 ──
    def on_shutdown(self, state):
        self.get_logger().info('[on_shutdown] Shutting down')
        self.accepting_goals = False
        self.destroy_action_server()
        return TransitionCallbackReturn.SUCCESS

    def destroy_action_server(self):
        if self.action_server is not None:
            self.action_server.destroy()
            self.action_server = None

    def goal_callback(self, goal_request):
        # ── 根据生命周期状态决定是否接受目标 ──
        if not self.accepting_goals:
            self.get_logger().warn('Goal rejected: node not active')
            return GoalResponse.REJECT

        if goal_request.target <= 0:
            self.get_logger().warn('Rejected: target <= 0')
            return GoalResponse.REJECT

        self.get_logger().info(f'Goal accepted: target = {goal_request.target}')
        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle):
        self.get_logger().info('Cancel accepted')
        return CancelResponse.ACCEPT

    def execute_callback(self, goal_handle):
        goal = goal_handle.request
        result = CountUp.Result()
        feedback = CountUp.Feedback()

        self.get_logger().info(f'Executing: target = {goal.target}')

        for i in range(goal.target + 1):
            if goal_handle.is_cancel_requested:
                result.final_count = i
                goal_handle.canceled()
                self.get_logger().info(f'Canceled, current: {i}')
                return result

            # 检查节点是否仍在 Active 状态
            if not self.accepting_goals:
                # 节点被 deactivate，中止当前目标
                self.get_logger().warn('Node deactivated, aborting current goal')
                result.final_count = i
                goal_handle.abort()
                return result

            feedback.current_count = i
            feedback.progress_percent = i / goal.target * 100.0
            goal_handle.publish_feedback(feedback)

            result.sequence.append(i)
            time.sleep(1.0)

        result.final_count = goal.target
        goal_handle.succeed()
        self.get_logger().info(f'Completed! final = {result.final_count}')
        return result


def main(args=None):
    rclpy.init(args=args)

    node = LifecycleActionServer()

    # LifecycleNode 同样通过 executor 驱动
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
