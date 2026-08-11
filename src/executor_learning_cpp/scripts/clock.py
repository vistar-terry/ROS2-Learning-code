import rclpy
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
import time

rclpy.init()
node = Node('clock_publisher')
pub = node.create_publisher(Clock, '/clock', 10)

sim_time = 0.0
while rclpy.ok():
    msg = Clock()
    msg.clock.sec = int(sim_time)
    msg.clock.nanosec = int((sim_time % 1) * 1e9)
    pub.publish(msg)
    print(f'Published sim_time: {sim_time:.1f}')
    sim_time += 0.5   # 仿真时间每次跳跃 0.5s
    time.sleep(2.0)   # 但真实时间每 2s 才发一次
