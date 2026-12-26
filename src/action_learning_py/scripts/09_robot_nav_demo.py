#!/usr/bin/env python3
"""
@file 09_robot_nav_demo.py
@brief 机器人导航 —— Action 实战案例

知识点：
- 自定义 Action 消息 (Navigate) 的完整使用
- 2D 平面导航模拟（起点→终点）
- 路径跟踪与距离反馈
- 模拟障碍物检测与避障
- 速度因子影响导航速度
- 参数 run_client：协调器演示时可关闭内置客户端

场景描述：
  模拟机器人在 2D 平面上导航到目标位置，
  服务端模拟机器人沿直线运动到目标点，
  实时反馈当前位置、剩余距离和进度。
  支持障碍物检测（模拟）和取消。

运行：
  ros2 run action_learning_py 09_robot_nav_demo
"""

import math
import random
import threading
import time

import rclpy
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node

from action_learning_py.action import Navigate


class Point2D:
    """2D 点"""

    def __init__(self, x=0.0, y=0.0):
        self.x = x
        self.y = y

    def distance_to(self, other):
        return math.hypot(other.x - self.x, other.y - self.y)

    def move_toward(self, target, step):
        d = self.distance_to(target)
        if d < step:
            return Point2D(target.x, target.y)
        ratio = step / d
        return Point2D(self.x + (target.x - self.x) * ratio,
                       self.y + (target.y - self.y) * ratio)


class NavServer(Node):
    """导航 Action Server"""

    def __init__(self):
        super().__init__('nav_server')

        # 是否启动内置客户端（协调器演示时由 launch 传入 run_client:=false 关闭）
        self.declare_parameter('run_client', True)

        # 模拟当前位置
        self.sim_position = Point2D(0.0, 0.0)
        self.state_lock = threading.Lock()

        self.action_server = ActionServer(
            self,
            Navigate,
            'navigate',
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback)

        self.get_logger().info('=== Navigation Action Server started ===')
        self.get_logger().info('Action: /navigate')

    def goal_callback(self, goal_request):
        self.get_logger().info(
            f'Received nav request: ({goal_request.target_x:.2f}, {goal_request.target_y:.2f}), '
            f'speed={goal_request.speed:.1f}x')

        # 目标位置不能离原点太远
        dist = math.hypot(goal_request.target_x, goal_request.target_y)
        if dist > 100.0:
            self.get_logger().warn(
                f'Rejected: target distance {dist:.2f} exceeds max range 100')
            return GoalResponse.REJECT

        if not 0.1 <= goal_request.speed <= 2.0:
            self.get_logger().warn('Rejected: speed factor out of range')
            return GoalResponse.REJECT

        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle):
        self.get_logger().info('Cancel accepted')
        return CancelResponse.ACCEPT

    def execute_callback(self, goal_handle):
        goal = goal_handle.request
        result = Navigate.Result()
        feedback = Navigate.Feedback()

        with self.state_lock:
            current = Point2D(self.sim_position.x, self.sim_position.y)

        target = Point2D(goal.target_x, goal.target_y)
        total_distance = current.distance_to(target)
        base_speed = 1.0                     # m/s
        speed = base_speed * goal.speed
        step = speed * 0.05                  # 50ms 步长

        self.get_logger().info(
            f'Navigating: ({current.x:.2f},{current.y:.2f}) -> '
            f'({target.x:.2f},{target.y:.2f}), distance={total_distance:.2f}m')

        start_time = time.monotonic()

        # 模拟随机障碍物检测（2%概率触发避障），固定种子便于复现
        rng = random.Random(42)

        while current.distance_to(target) > 0.05:
            if goal_handle.is_cancel_requested:
                result.success = False
                result.final_x = current.x
                result.final_y = current.y
                result.message = 'Navigation canceled'
                result.elapsed_time = time.monotonic() - start_time
                goal_handle.canceled()

                with self.state_lock:
                    self.sim_position = current

                self.get_logger().info(
                    f'Navigation canceled, position: ({current.x:.2f}, {current.y:.2f})')
                return result

            # ── 模拟障碍物检测 ──
            if rng.random() < 0.02:
                self.get_logger().warn('Obstacle detected! Pausing 0.5s for avoidance...')
                feedback.status = 'obstacle_avoidance'
                goal_handle.publish_feedback(feedback)
                time.sleep(0.5)
                # 模拟微小偏移避障
                current.x += (rng.random() - 0.5) * 0.1
                current.y += (rng.random() - 0.5) * 0.1
                feedback.status = 'navigating'

            # ── 执行一步运动 ──
            current = current.move_toward(target, step)
            remaining = current.distance_to(target)

            # ── 发布 Feedback ──
            progress = 0.0
            if total_distance > 0.01:
                progress = (1.0 - remaining / total_distance) * 100.0
            feedback.current_x = current.x
            feedback.current_y = current.y
            feedback.progress_percent = progress
            feedback.distance_remaining = remaining
            feedback.status = 'navigating'
            goal_handle.publish_feedback(feedback)

            time.sleep(0.05)  # 20Hz

        # ── 导航完成 ──
        elapsed = time.monotonic() - start_time
        result.success = True
        result.final_x = current.x
        result.final_y = current.y
        result.elapsed_time = elapsed
        result.message = 'Navigation completed'
        goal_handle.succeed()

        with self.state_lock:
            self.sim_position = current

        self.get_logger().info(
            f'Navigation completed! ({result.final_x:.2f}, {result.final_y:.2f}), '
            f'elapsed={elapsed:.2f}s')
        return result


class NavClient(Node):
    """导航 Action Client —— 发送多个路径点"""

    def __init__(self):
        super().__init__('nav_client')

        self.client = ActionClient(self, Navigate, 'navigate')
        self.waypoint_index = 0

        # 预定义路径点：模拟巡逻任务
        self.waypoints = [
            (3.0, 0.0, 1.0, 'Forward to (3,0)'),
            (3.0, 4.0, 1.0, 'Turn right to (3,4)'),
            (0.0, 4.0, 1.0, 'Back to (0,4)'),
            (0.0, 0.0, 1.5, 'Return to origin (0,0) - fast'),
        ]

        if not self.client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('Server not available')
            return

        # 延迟1秒后开始导航
        self.start_timer = self.create_timer(1.0, self.start_timer_callback)

    def start_timer_callback(self):
        self.start_timer.cancel()
        self.navigate_next()

    def navigate_next(self):
        if self.waypoint_index >= len(self.waypoints):
            self.get_logger().info('[Client] ====== Patrol mission completed ======')
            return

        x, y, speed, desc = self.waypoints[self.waypoint_index]

        goal_msg = Navigate.Goal()
        goal_msg.target_x = x
        goal_msg.target_y = y
        goal_msg.speed = speed

        self.get_logger().info(f'[Client] >>> Navigating: {desc}')
        send_goal_future = self.client.send_goal_async(
            goal_msg, feedback_callback=lambda msg, d=desc: self.feedback_callback(msg, d))
        send_goal_future.add_done_callback(
            lambda future, d=desc: self.goal_response_callback(future, d))

    def goal_response_callback(self, future, desc):
        goal_handle = future.result()
        if goal_handle.accepted:
            self.get_logger().info(f'[Client] > {desc} — accepted')
            result_future = goal_handle.get_result_async()
            result_future.add_done_callback(
                lambda f, d=desc: self.result_callback(f, d))

    def feedback_callback(self, feedback_msg, desc):
        fb = feedback_msg.feedback
        self.get_logger().info(
            f'[Client] {desc} | ({fb.current_x:.2f},{fb.current_y:.2f}) '
            f'dist={fb.distance_remaining:.2f} {fb.progress_percent:.1f}% {fb.status}')

    def result_callback(self, future, desc):
        result_response = future.result()
        if result_response.status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info(
                f'[Client] ✓ {desc} | ({result_response.result.final_x:.2f},'
                f'{result_response.result.final_y:.2f}) '
                f'{result_response.result.elapsed_time:.2f}s')
        else:
            self.get_logger().warn(f'[Client] ! {desc} failed')
        self.waypoint_index += 1
        self.navigate_next()


def main(args=None):
    rclpy.init(args=args)

    # Server + Client 在同一进程，MultiThreadedExecutor 并发运行
    executor = MultiThreadedExecutor(num_threads=4)

    server = NavServer()
    executor.add_node(server)

    client = None
    if server.get_parameter('run_client').value:
        client = NavClient()
        executor.add_node(client)

    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        server.destroy_node()
        if client is not None:
            client.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
