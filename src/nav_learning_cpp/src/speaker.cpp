/**
 * @file speaker.cpp
 * @brief 语音播报服务节点（书第7章 7.5.3 节 C++ 版）
 *
 * 提供 /speech_text 服务（nav_learning_interfaces/srv/SpeechText）。
 * 系统安装 espeak-ng 后通过命令行调用合成语音：
 *   sudo apt install espeak-ng
 * 未安装时降级为仅打印文本（模拟 1 秒合成耗时），不影响其他功能。
 *
 * 运行方式：
 *   ros2 run nav_learning_cpp speaker
 * 测试方式：
 *   ros2 service call /speech_text nav_learning_interfaces/srv/SpeechText "{text: 你好}"
 */

#include <chrono>
#include <cstdlib>
#include <memory>
#include <string>
#include <thread>

#include "nav_learning_interfaces/srv/speech_text.hpp"
#include "rclcpp/rclcpp.hpp"

class Speaker : public rclcpp::Node
{
public:
  explicit Speaker(const std::string & node_name)
  : Node(node_name)
  {
    // 创建语音合成服务
    speech_service_ = create_service<nav_learning_interfaces::srv::SpeechText>(
      "speech_text",
      std::bind(
        &Speaker::speech_text_callback, this,
        std::placeholders::_1, std::placeholders::_2));

    // 检测 espeak-ng 是否可用（不可用时降级为日志输出）
    has_espeak_ = (std::system("which espeak-ng > /dev/null 2>&1") == 0);
    if (!has_espeak_) {
      RCLCPP_WARN(get_logger(), "未安装 espeak-ng，语音播报将降级为日志输出");
    }
  }

private:
  // 转义文本中的特殊字符，防止拼接到 shell 命令时出错
  static std::string escape_for_shell(const std::string & text)
  {
    std::string escaped;
    for (char c : text) {
      if (c == '"' || c == '\\' || c == '`' || c == '$') {
        escaped += '\\';
      }
      escaped += c;
    }
    return escaped;
  }

  void speech_text_callback(
    const std::shared_ptr<nav_learning_interfaces::srv::SpeechText::Request> request,
    std::shared_ptr<nav_learning_interfaces::srv::SpeechText::Response> response)
  {
    RCLCPP_INFO(get_logger(), "正在朗读 %s", request->text.c_str());

    if (has_espeak_) {
      // 调用 espeak-ng 合成中文语音
      std::string cmd =
        "espeak-ng -v zh -s 150 \"" + escape_for_shell(request->text) + "\"";
      std::system(cmd.c_str());
    } else {
      // 降级：模拟合成耗时
      std::this_thread::sleep_for(std::chrono::seconds(1));
    }
    response->result = true;
  }

  rclcpp::Service<nav_learning_interfaces::srv::SpeechText>::SharedPtr speech_service_;
  bool has_espeak_ = false;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Speaker>("speaker"));
  rclcpp::shutdown();
  return 0;
}

