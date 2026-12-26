#!/usr/bin/env python3
"""
patrol_node.py
自动巡检机器人控制节点（书第7章 7.5 节）

功能：
    1. 从参数读取初始位姿和目标点集（每三个一组 x,y,yaw）
    2. 初始化机器人位姿后，循环导航到各个目标点
    3. 到点后通过语音服务播报（可选，需启动 speaker 节点）
    4. 通过相机话题记录图像（可选，需 cv_bridge 与相机话题）

系统架构（书图7-26）：
    相机节点 --Topic:/camera_sensor/image_raw--> 巡检控制节点 --Topic/Action--> 导航系统
    导航点配置文件 --Param--> 巡检控制节点 --Service:/speech_text--> 语音播报服务节点
"""

import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav_learning_interfaces.srv import SpeechText
from rclpy.duration import Duration
from tf2_ros import TransformListener, Buffer
from tf_transformations import euler_from_quaternion, quaternion_from_euler

# 可选功能：图像记录（需要 cv_bridge 与相机话题，缺失时自动跳过）
try:
    from sensor_msgs.msg import Image
    from cv_bridge import CvBridge
    import cv2
    IMAGE_SUPPORT = True
except ImportError:
    IMAGE_SUPPORT = False


class PatrolNode(BasicNavigator):
    """巡检控制节点：继承 BasicNavigator，可直接使用导航相关接口"""

    def __init__(self, node_name='patrol_node'):
        super().__init__(node_name)
        # 导航相关参数定义
        # initial_point: [x, y, yaw]，机器人初始位姿
        self.declare_parameter('initial_point', [0.0, 0.0, 0.0])
        # target_points: [x0,y0,yaw0, x1,y1,yaw1, ...]，目标点集
        self.declare_parameter(
            'target_points', [0.0, 0.0, 0.0, 1.0, 1.0, 1.57])
        # 机器人基础坐标系（mbot 仿真机器人带 mbot/ 前缀，见第五章）
        self.declare_parameter('base_frame', 'mbot/base_footprint')

        # 语音合成客户端
        self.speech_client_ = self.create_client(SpeechText, 'speech_text')

        # 实时位置获取 TF 相关定义
        self.buffer_ = Buffer()
        self.listener_ = TransformListener(self.buffer_, self)

        # 订阅与保存图像相关定义
        self.declare_parameter('image_save_path', '')
        self.image_save_path = self.get_parameter('image_save_path').value
        self.latest_image = None
        if IMAGE_SUPPORT:
            self.bridge = CvBridge()
            self.subscription_image = self.create_subscription(
                Image, '/camera/image_raw', self.image_callback, 10)
        else:
            self.get_logger().warn(
                '未安装 cv_bridge / cv2，图像记录功能不可用')

    def get_pose_by_xyyaw(self, x, y, yaw):
        """通过 x, y, yaw 合成 PoseStamped"""
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.pose.position.x = x
        pose.pose.position.y = y
        rotation_quat = quaternion_from_euler(0, 0, yaw)
        pose.pose.orientation.x = rotation_quat[0]
        pose.pose.orientation.y = rotation_quat[1]
        pose.pose.orientation.z = rotation_quat[2]
        pose.pose.orientation.w = rotation_quat[3]
        return pose

    def init_robot_pose(self):
        """初始化机器人位姿"""
        # 从参数获取初始点，合成位姿并进行初始化
        self.initial_point_ = self.get_parameter('initial_point').value
        self.setInitialPose(self.get_pose_by_xyyaw(
            self.initial_point_[0], self.initial_point_[1],
            self.initial_point_[2]))
        # 等待直到导航激活
        self.waitUntilNav2Active()

    def speech_text(self, text):
        """调用服务播放语音"""
        while not self.speech_client_.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('语音合成服务未上线, 等待中...')

        request = SpeechText.Request()
        request.text = text
        future = self.speech_client_.call_async(request)
        # 等待服务响应（巡检节奏不需要并发）
        rclpy.spin_until_future_complete(self, future)
        if future.result() is not None:
            result = future.result().result
            if result:
                self.get_logger().info(f'语音合成成功: {text}')
            else:
                self.get_logger().warn(f'语音合成失败: {text}')
        else:
            self.get_logger().warn('语音合成服务请求失败')

    def get_target_points(self):
        """通过参数值获取目标点集合（每三个一组 x,y,yaw）"""
        points = []
        self.target_points_ = self.get_parameter('target_points').value
        for index in range(int(len(self.target_points_) / 3)):
            x = self.target_points_[index * 3]
            y = self.target_points_[index * 3 + 1]
            yaw = self.target_points_[index * 3 + 2]
            points.append([x, y, yaw])
            self.get_logger().info(f'获取到目标点: {index}->({x}, {y}, {yaw})')
        return points

    def nav_to_pose(self, target_pose):
        """导航到指定位姿"""
        self.goToPose(target_pose)
        # 循环获取反馈，直到任务完成
        while not self.isTaskComplete():
            feedback = self.getFeedback()
            if feedback:
                self.get_logger().info(
                    f'预计: {Duration.from_msg(feedback.estimated_time_remaining).nanoseconds / 1e9} s 后到达')

        # 最终结果判断
        result = self.getResult()
        if result == TaskResult.SUCCEEDED:
            self.get_logger().info('导航结果: 成功')
        elif result == TaskResult.CANCELED:
            self.get_logger().warn('导航结果: 被取消')
        elif result == TaskResult.FAILED:
            self.get_logger().error('导航结果: 失败')
        else:
            self.get_logger().error('导航结果: 返回状态无效')

    def get_current_pose(self):
        """通过 TF 获取当前位姿（成功后才会返回）"""
        base_frame = self.get_parameter('base_frame').value
        while rclpy.ok():
            try:
                tf = self.buffer_.lookup_transform(
                    'map', base_frame, rclpy.time.Time(seconds=0),
                    rclpy.time.Duration(seconds=1))
                transform = tf.transform
                rotation_euler = euler_from_quaternion([
                    transform.rotation.x,
                    transform.rotation.y,
                    transform.rotation.z,
                    transform.rotation.w])
                self.get_logger().info(
                    f'平移:{transform.translation}, 旋转欧拉角:{rotation_euler}')
                return tf
            except Exception as e:
                self.get_logger().warn(f'不能够获取坐标变换, 原因: {str(e)}')

    def image_callback(self, msg):
        """将最新的消息放到 latest_image 中"""
        self.latest_image = msg

    def record_image(self):
        """记录图像到本地（以位姿命名，保存为 jpg）"""
        if not IMAGE_SUPPORT or self.latest_image is None:
            return
        if not self.image_save_path:
            return
        pose = self.get_current_pose()
        translation = pose.transform.translation
        rotation_euler = euler_from_quaternion([
            pose.transform.rotation.x,
            pose.transform.rotation.y,
            pose.transform.rotation.z,
            pose.transform.rotation.w])
        cv_image = self.bridge.imgmsg_to_cv2(self.latest_image, 'bgr8')
        filename = (
            f"{self.image_save_path}/"
            f"pose_{translation.x:.2f}_{translation.y:.2f}_"
            f"{math.degrees(rotation_euler[2]):.1f}.jpg")
        cv2.imwrite(filename, cv_image)
        self.get_logger().info(f'图像已保存: {filename}')


def main():
    rclpy.init()
    patrol = PatrolNode()
    patrol.speech_text(text='正在初始化位置')
    patrol.init_robot_pose()
    patrol.speech_text(text='位置初始化完成')

    while rclpy.ok():
        # 获取目标点集
        points = patrol.get_target_points()
        for point in points:
            x, y, yaw = point[0], point[1], point[2]
            # 导航到目标点
            target_pose = patrol.get_pose_by_xyyaw(x, y, yaw)
            patrol.speech_text(text=f'准备前往目标点 {x}, {y}')
            patrol.nav_to_pose(target_pose)
            # 到达后记录图像
            patrol.record_image()
            # 让 rclpy 处理一会儿回调（语音/TF/图像订阅）
            rclpy.spin_once(patrol, timeout_sec=1.0)


if __name__ == '__main__':
    main()
