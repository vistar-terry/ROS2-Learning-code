#!/usr/bin/env python3
"""
@file 08_robot_arm_demo.py
@brief 机器人手臂控制 —— Action 实战案例

知识点：
- 自定义 Action 消息 (MoveArm) 的完整使用
- 模拟关节运动的平滑插值
- 基于时间的进度反馈（角度、百分比、状态）
- 速度因子控制
- 运动异常处理（越界、速度过快）
- 参数 run_client：协调器演示时可关闭内置客户端

场景描述：
  一个单关节机械臂，客户端发送目标角度和速度，
  服务端模拟关节从当前角度平滑运动到目标角度，
  实时反馈当前角度和进度。

运行：
  ros2 run action_learning_py 08_robot_arm_demo
"""

import math
import threading
import time

import rclpy
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node

from action_learning_py.action import MoveArm

MAX_ANGULAR_VELOCITY = 1.0  # 最大角速度 rad/s


class JointSimulator:
    """机械臂关节模拟器"""

    def __init__(self, current_angle=0.0):
        self.current_angle = current_angle

    def step_toward(self, target_angle, speed_factor, dt):
        """向目标角度移动一步，返回移动后的角度"""
        diff = target_angle - self.current_angle
        max_step = speed_factor * MAX_ANGULAR_VELOCITY * dt

        if abs(diff) < max_step:
            self.current_angle = target_angle
        else:
            self.current_angle += max_step if diff > 0 else -max_step
        return self.current_angle

    def reached(self, target):
        return abs(self.current_angle - target) < 0.001


class RobotArmServer(Node):
    """机械臂 Action Server"""

    def __init__(self):
        super().__init__('robot_arm_server')

        # 是否启动内置客户端（协调器演示时由 launch 传入 run_client:=false 关闭）
        self.declare_parameter('run_client', True)

        # 模拟的当前关节角度
        self.sim_current_angle = 0.0
        self.state_lock = threading.Lock()

        self.action_server = ActionServer(
            self,
            MoveArm,
            'move_arm',
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback)

        self.get_logger().info('=== Robot Arm Action Server started ===')
        self.get_logger().info('Action: /move_arm')
        self.get_logger().info('Joint range: [-3.14, 3.14] rad')
        self.get_logger().info('Initial angle: 0.0 rad')

    def goal_callback(self, goal_request):
        self.get_logger().info(
            f'Received move request: target={goal_request.target_angle:.2f} rad, '
            f'speed={goal_request.speed:.1f}x')

        # ── 目标验证 ──
        # 关节角度范围 [-pi, pi]
        if abs(goal_request.target_angle) > math.pi:
            self.get_logger().warn(
                f'Rejected: target angle {goal_request.target_angle:.2f} out of range [-pi, pi]')
            return GoalResponse.REJECT

        # 速度因子范围 [0.1, 2.0]
        if not 0.1 <= goal_request.speed <= 2.0:
            self.get_logger().warn(
                f'Rejected: speed factor {goal_request.speed:.1f} out of range [0.1, 2.0]')
            return GoalResponse.REJECT

        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle):
        self.get_logger().info('Cancel accepted')
        return CancelResponse.ACCEPT

    def execute_callback(self, goal_handle):
        goal = goal_handle.request
        result = MoveArm.Result()
        feedback = MoveArm.Feedback()

        with self.state_lock:
            joint = JointSimulator(self.sim_current_angle)

        target = goal.target_angle
        speed = goal.speed
        start_angle = joint.current_angle
        total_distance = abs(target - start_angle)

        self.get_logger().info(
            f'Moving: {start_angle:.2f} -> {target:.2f} rad '
            f'(distance={total_distance:.2f}, speed={speed:.1f}x)')

        start_time = time.monotonic()

        # 20Hz 控制频率（50ms 步长）
        while not joint.reached(target):
            # ── 检查取消 ──
            if goal_handle.is_cancel_requested:
                result.success = False
                result.final_angle = joint.current_angle
                result.message = 'Motion canceled'
                result.elapsed_time = time.monotonic() - start_time
                goal_handle.canceled()

                with self.state_lock:
                    self.sim_current_angle = joint.current_angle
                self.get_logger().info(
                    f'Motion canceled, current angle: {result.final_angle:.2f} rad')
                return result

            # ── 执行一步运动 ──
            joint.step_toward(target, speed, 0.05)

            # ── 发布 Feedback ──
            current = joint.current_angle
            remaining = abs(target - current)
            progress = 0.0
            if total_distance > 0.001:
                progress = (1.0 - remaining / total_distance) * 100.0

            feedback.current_angle = current
            feedback.progress_percent = progress
            feedback.status = 'moving'
            goal_handle.publish_feedback(feedback)

            time.sleep(0.05)

        # ── 运动完成 ──
        elapsed = time.monotonic() - start_time
        result.success = True
        result.final_angle = joint.current_angle
        result.elapsed_time = elapsed
        result.message = 'Motion completed'
        goal_handle.succeed()

        with self.state_lock:
            self.sim_current_angle = joint.current_angle
        self.get_logger().info(
            f'Motion completed! angle={result.final_angle:.2f} rad, elapsed={elapsed:.2f}s')
        return result


class RobotArmClient(Node):
    """机械臂 Action Client —— 发送多组运动指令"""

    def __init__(self):
        super().__init__('robot_arm_client')

        self.client = ActionClient(self, MoveArm, 'move_arm')
        self.goal_index = 0

        # 预定义的运动序列：模拟机器人抓取任务
        # 1. 旋转到物体上方
        # 2. 下降到物体
        # 3. 返回初始位置
        self.goals = [
            (1.57, 1.0, 'Rotate above object (90 deg)'),
            (0.79, 0.5, 'Descend to object (45 deg)'),
            (0.0, 1.5, 'Return to home (0 deg)'),
        ]

        self.get_logger().info('[Client] Waiting for Action Server...')

        if not self.client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('Server not available')
            return

        # 延迟1秒后发送第一个目标
        self.start_timer = self.create_timer(1.0, self.start_timer_callback)

    def start_timer_callback(self):
        self.start_timer.cancel()
        self.send_next_goal()

    def send_next_goal(self):
        if self.goal_index >= len(self.goals):
            self.get_logger().info('[Client] ====== All motion commands completed ======')
            return

        angle, speed, desc = self.goals[self.goal_index]

        goal_msg = MoveArm.Goal()
        goal_msg.target_angle = angle
        goal_msg.speed = speed

        self.get_logger().info(f'[Client] >>> Sending: {desc}')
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
        else:
            self.get_logger().error(f'[Client] X {desc} — rejected')

    def feedback_callback(self, feedback_msg, desc):
        fb = feedback_msg.feedback
        self.get_logger().info(
            f'[Client] {desc} | {fb.current_angle:.2f} rad '
            f'({fb.progress_percent:.1f}%) {fb.status}')

    def result_callback(self, future, desc):
        result_response = future.result()
        if result_response.status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info(
                f'[Client] ✓ {desc} done | final={result_response.result.final_angle:.2f} rad, '
                f'time={result_response.result.elapsed_time:.2f}s')
        else:
            self.get_logger().warn(f'[Client] ! {desc} failed')
        # 发送下一个目标
        self.goal_index += 1
        self.send_next_goal()


def main(args=None):
    rclpy.init(args=args)

    # Server + Client 在同一进程，MultiThreadedExecutor 并发运行
    executor = MultiThreadedExecutor(num_threads=4)

    server = RobotArmServer()
    executor.add_node(server)

    client = None
    if server.get_parameter('run_client').value:
        client = RobotArmClient()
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
