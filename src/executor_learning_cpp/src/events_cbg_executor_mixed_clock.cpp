/**
 * ROS 2 Jazzy EventsCBGExecutor 示例
 *
 * 特性：
 *   - 支持 ROS_TIME / SYSTEM_TIME / STEADY_TIME 混合使用
 *   - API 与 MultiThreadedExecutor 基本一致
 *   - 比 SingleThreadedExecutor / MultiThreadedExecutor 节省 10~15% CPU
 *
 * 安装：sudo apt install ros-jazzy-cm-executors
 */

#include <rclcpp/rclcpp.hpp>
#if (RCLCPP_VERSION_MAJOR*10000 + RCLCPP_VERSION_MINOR*100 + RCLCPP_VERSION_PATCH) < 280120
#include <cm_executors/events_cbg_executor.hpp>
#endif
#include <std_msgs/msg/string.hpp>

using namespace std::chrono_literals;
using std::placeholders::_1;

class MixedClockNode : public rclcpp::Node
{
public:
    MixedClockNode()
        : Node("mixed_clock_node")
    {
        // 1. ROS_TIME 定时器 —— 受 use_sim_time 和 /clock 话题控制
        ros_timer_ = this->create_timer(
            1s, std::bind(&MixedClockNode::ros_timer_callback, this));

        // 2. STEADY_TIME 定时器 (wall timer) —— 单调时钟，不受仿真暂停影响
        steady_timer_ = this->create_wall_timer(
            2s, std::bind(&MixedClockNode::steady_timer_callback, this));

        // 3. SYSTEM_TIME 定时器 —— 通过自定义时钟创建
        auto system_clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);
        system_timer_ = rclcpp::create_timer(
            this, system_clock, 3s,
            std::bind(&MixedClockNode::system_timer_callback, this));

        subscription_ = this->create_subscription<std_msgs::msg::String>(
            "chatter", 10,
            std::bind(&MixedClockNode::topic_callback, this, _1));

        publisher_ = this->create_publisher<std_msgs::msg::String>("chatter", 10);

        RCLCPP_INFO(this->get_logger(),
                    "Node started with 3 timers using different clock sources");
    }

private:
    void ros_timer_callback()
    {
        auto now = this->now();
        auto msg = std_msgs::msg::String();
        msg.data = "Hello from ROS_TIME, time: " + std::to_string(now.seconds());
        publisher_->publish(msg);
    }

    void steady_timer_callback()
    {
        auto t = rclcpp::Clock(RCL_STEADY_TIME).now();
        auto msg = std_msgs::msg::String();
        msg.data = "Hello from STEADY_TIME, time: " + std::to_string(t.seconds());
        publisher_->publish(msg);
    }

    void system_timer_callback()
    {
        auto t = rclcpp::Clock(RCL_SYSTEM_TIME).now();
        auto msg = std_msgs::msg::String();
        msg.data = "Hello from SYSTEM_TIME, time: " + std::to_string(t.seconds());
        publisher_->publish(msg);
    }

    void topic_callback(const std_msgs::msg::String::SharedPtr msg)
    {
        RCLCPP_INFO(this->get_logger(),
                    "[Sub] Received: %s", msg->data.c_str());
    }

    rclcpp::TimerBase::SharedPtr ros_timer_;
    rclcpp::TimerBase::SharedPtr steady_timer_;
    rclcpp::TimerBase::SharedPtr system_timer_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subscription_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<MixedClockNode>();

    // 使用方式与 MultiThreadedExecutor 基本一致
    rclcpp::executors::EventsCBGExecutor executor(rclcpp::ExecutorOptions(), 4);

    executor.add_node(node);
    executor.spin();
    rclcpp::shutdown();
    return 0;
}