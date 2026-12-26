#!/usr/bin/env python3
"""
speaker.py
语音播报服务节点（书第7章 7.5.3 节）

提供 /speech_text 服务（nav_learning_interfaces/srv/SpeechText），
收到请求后调用 espeakng 库合成并播放语音。

依赖安装：
    pip3 install espeakng          # Python 绑定
    sudo apt install espeak-ng     # 语音合成引擎
未安装时会降级为仅打印文本，不影响其他功能。

运行方式：
    ros2 run nav_learning_py speaker
"""

import rclpy
from rclpy.node import Node
from nav_learning_interfaces.srv import SpeechText

# espeakng 为可选依赖，缺失时降级为打印文本
try:
    import espeakng
    SPEAK_SUPPORT = True
except ImportError:
    SPEAK_SUPPORT = False


class Speaker(Node):

    def __init__(self, node_name):
        super().__init__(node_name)
        # 创建语音合成服务
        self.speech_service = self.create_service(
            SpeechText, 'speech_text', self.speech_text_callback)
        if SPEAK_SUPPORT:
            self.speaker = espeakng.Speaker()
            self.speaker.voice = 'zh'
        else:
            self.speaker = None
            self.get_logger().warn(
                '未安装 espeakng，语音播报将降级为日志输出')

    def speech_text_callback(self, request, response):
        self.get_logger().info('正在朗读 %s' % request.text)
        if self.speaker is not None:
            self.speaker.say(request.text)
            self.speaker.wait()
        else:
            # 降级：模拟合成耗时
            import time
            time.sleep(1.0)
        response.result = True
        return response


def main(args=None):
    rclpy.init(args=args)
    node = Speaker('speaker')
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
