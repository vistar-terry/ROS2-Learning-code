#!/usr/bin/env python3
"""
@file 10_task_coordinator.py
@brief 多 Action 协调器 —— 同时管理机械臂和导航

知识点：
- 同时向多个 Action Server 发送目标
- 并行 Action 执行与结果汇聚
- 任务编排：顺序 vs 并行 vs 混合模式
- 超时处理
- 任一失败时的处理策略
- 流水线运行在独立线程中，通过 Future 桥接结果，不阻塞 executor

场景描述：
  机器人执行一个复合任务：
  1. 并行启动：导航到目标位置 + 机械臂准备
  2. 导航完成后：机械臂执行抓取
  3. 抓取完成后：导航返回 + 机械臂收回

  这模拟了真实机器人工作流："导航到货架 → 抓取物品 → 返回起点"
"""

import threading
from concurrent.futures import Future

import rclpy
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node

from action_learning_py.action import MoveArm, Navigate

RESULT_TIMEOUT = 30.0  # 单个目标的结果等待超时（秒）


class TaskCoordinator(Node):

    def __init__(self):
        super().__init__('task_coordinator')

        self.arm_client = ActionClient(self, MoveArm, 'move_arm')
        self.nav_client = ActionClient(self, Navigate, 'navigate')

        self.get_logger().info('=== Task Coordinator created ===')

        # 等待两个 Action Server 上线
        self.get_logger().info('Waiting for Action Server...')
        arm_ok = self.arm_client.wait_for_server(timeout_sec=5.0)
        nav_ok = self.nav_client.wait_for_server(timeout_sec=5.0)

        if not arm_ok or not nav_ok:
            self.get_logger().error(
                f'Not all Action Servers available (arm={arm_ok}, nav={nav_ok})')
            return

        self.get_logger().info('All Action Servers are available')

        # 延迟 2 秒后启动任务流程（流水线在独立线程中运行）
        self.start_timer = self.create_timer(2.0, self.start_task_pipeline)

    def start_task_pipeline(self):
        self.start_timer.cancel()
        threading.Thread(target=self.run_task_pipeline, daemon=True).start()

    def run_task_pipeline(self):
        """
        任务流水线

          Phase 1 (并行):  导航到目标 ─┐
                           机械臂准备 ─┤ → 等待全部完成
          Phase 2 (顺序):  机械臂抓取 ─┘

          Phase 3 (并行):  导航返回 ─┐
                           机械臂收回 ─┤ → 等待全部完成
        """
        self.get_logger().info('====== Robot compound task pipeline started ======')

        # ── Phase 1: 并行启动 ──
        self.get_logger().info('--- Phase 1: Parallel start ---')

        # 同时发送导航和机械臂准备目标
        nav_future = self.send_nav_goal(3.0, 4.0, 1.0, 'Navigate to target position')
        arm_future = self.send_arm_goal(1.57, 1.0, 'Arm ready pose (90 deg)')

        # 等待两个并行任务都完成
        self.get_logger().info('Waiting for Phase 1 parallel tasks to complete...')
        nav_ok = self.wait_for_result(nav_future, 'Navigation')
        arm_ok = self.wait_for_result(arm_future, 'Arm')

        if not nav_ok or not arm_ok:
            self.get_logger().error(
                f'Phase 1 failed (nav={nav_ok}, arm={arm_ok}), aborting pipeline')
            return

        self.get_logger().info('Phase 1 completed!')

        # ── Phase 2: 顺序执行抓取 ──
        self.get_logger().info('--- Phase 2: Arm grasping ---')

        grasp_future = self.send_arm_goal(0.5, 0.5, 'Grasp object (28.6 deg)')
        if not self.wait_for_result(grasp_future, 'Grasp'):
            self.get_logger().error('Phase 2 failed, aborting pipeline')
            return

        self.get_logger().info('Phase 2 completed!')

        # ── Phase 3: 并行返回 ──
        self.get_logger().info('--- Phase 3: Parallel return ---')

        return_nav_future = self.send_nav_goal(0.0, 0.0, 1.5, 'Navigate back to start')
        return_arm_future = self.send_arm_goal(0.0, 1.0, 'Arm return to home pose')

        return_nav_ok = self.wait_for_result(return_nav_future, 'Return nav')
        return_arm_ok = self.wait_for_result(return_arm_future, 'Return arm')

        if return_nav_ok and return_arm_ok:
            self.get_logger().info('====== All task pipeline completed! ======')
        else:
            self.get_logger().info('====== Pipeline partially failed ======')

    def send_goal(self, client, goal_msg, desc, tag):
        """发送目标，并把最终结果桥接到 concurrent.futures.Future"""
        pipeline_future = Future()

        def goal_response(f):
            goal_handle = f.result()
            if not goal_handle.accepted:
                self.get_logger().error(f'  [{tag}] X {desc} — rejected')
                pipeline_future.set_result(None)
                return
            self.get_logger().info(f'  [{tag}] > {desc} — accepted')
            result_future = goal_handle.get_result_async()
            result_future.add_done_callback(result_response)

        def result_response(f):
            response = f.result()
            if response.status == GoalStatus.STATUS_SUCCEEDED:
                self.get_logger().info(f'  [{tag}] ✓ {desc} — succeeded')
            else:
                self.get_logger().warn(f'  [{tag}] ! {desc} — failed')
            pipeline_future.set_result(response)

        send_goal_future = client.send_goal_async(
            goal_msg,
            feedback_callback=lambda msg, t=tag: self.get_logger().debug(
                f'  [{t}] feedback: {msg.feedback}'))
        send_goal_future.add_done_callback(goal_response)
        return pipeline_future

    def send_nav_goal(self, x, y, speed, desc):
        goal_msg = Navigate.Goal()
        goal_msg.target_x = x
        goal_msg.target_y = y
        goal_msg.speed = speed

        self.get_logger().info(f'  [Nav] >>> Sending: {desc}')
        return self.send_goal(self.nav_client, goal_msg, desc, 'Nav')

    def send_arm_goal(self, angle, speed, desc):
        goal_msg = MoveArm.Goal()
        goal_msg.target_angle = angle
        goal_msg.speed = speed

        self.get_logger().info(f'  [Arm] >>> Sending: {desc}')
        return self.send_goal(self.arm_client, goal_msg, desc, 'Arm')

    def wait_for_result(self, pipeline_future, name):
        """等待结果（带超时。本函数运行在流水线线程中，不阻塞 executor）"""
        try:
            response = pipeline_future.result(timeout=RESULT_TIMEOUT)
        except TimeoutError:
            self.get_logger().error(f'{name} timed out ({RESULT_TIMEOUT:.0f}s)')
            return False

        if response is None:
            return False
        return response.status == GoalStatus.STATUS_SUCCEEDED


def main(args=None):
    rclpy.init(args=args)

    # 协调器使用 MultiThreadedExecutor：
    # 流水线线程阻塞等待结果时，executor 线程仍能处理回调
    executor = MultiThreadedExecutor(num_threads=4)
    node = TaskCoordinator()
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
