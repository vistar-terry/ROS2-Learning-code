/**
 * @file static_executor.cpp
 * @brief ③ 静态单线程执行器 —— 零分配优化策略
 *
 * 本示例演示 StaticSingleThreadedExecutor 的核心特性：
 *
 *  ┌───────────────────────────────────────────────────────────────┐
 *  │ 1) 零分配优化（zero allocation optimization）                   │
 *  │    - 内部采用预分配的 wait set，避免每轮动态分配                    │
 *  │    - 相比 SingleThreadedExecutor 每轮重新收集实体，节约开销        │
 *  │    - 对长期稳定运行的实时系统更高效                                │
 *  │                                                               │
 *  │ 2) 仍支持运行时动态增删节点                                       │
 *  │    - add_node / remove_node 在 spin 前后均可调用                │
 *  │    - 新增节点会在下一轮 wait set 更新时纳入调度                    │
 *  │    - 体现：演示在 spin 启动 3 秒后添加新节点，观察其回调仍被调度      │
 *  └──────────────────────────────────────────────────────────────┘
 *
 * 运行：
 *   ros2 run executor_learning_cpp static_executor
 * 或用 launch：
 *   ros2 launch executor_learning_cpp 03_static_executor.launch.py
 */

#include <rclcpp/rclcpp.hpp>
#include <atomic>
#include <chrono>
#include <thread>

using namespace std::chrono_literals;

// ================================================================
// 主控制节点 —— 体现 零分配
// ================================================================
class RealtimeControlNode : public rclcpp::Node
{
public:
    RealtimeControlNode()
        : Node("realtime_control")
    {
        // 100Hz 控制定时器 —— 演示静态执行器中的固定实体集合
        control_timer_ = this->create_wall_timer(
            10ms,
            [this]()
            {
                loop_count_++;
                if (loop_count_ % 100 == 0)
                {
                    RCLCPP_INFO(this->get_logger(),
                                "[Control 100Hz] #%d running in StaticSingleThreadedExecutor",
                                loop_count_);
                }
            });

        RCLCPP_INFO(this->get_logger(),
                    "=== RealtimeControlNode ready (StaticSingleThreadedExecutor) ===");
    }

private:
    int loop_count_{0};
    rclcpp::TimerBase::SharedPtr control_timer_;
};

// ================================================================
// 动态节点 —— 体现 运行时动态增删节点仍被正常调度
// ================================================================
class DynamicNode : public rclcpp::Node
{
public:
    DynamicNode()
        : Node("dynamic_node")
    {
        dynamic_timer_ = this->create_wall_timer(
            200ms,
            [this]()
            {
                dynamic_fires_++;
                RCLCPP_INFO(this->get_logger(),
                            "[DynamicNode] timer fired #%d (added at runtime)",
                            dynamic_fires_.load());
            });
    }

    int fires() const { return dynamic_fires_.load(); }

private:
    std::atomic<int> dynamic_fires_{0};
    rclcpp::TimerBase::SharedPtr dynamic_timer_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv); // 初始化 ROS2

    auto node = std::make_shared<RealtimeControlNode>();

    rclcpp::executors::StaticSingleThreadedExecutor executor; // 零分配静态执行器
    executor.add_node(node);                                  // spin 之前注册所有节点

    RCLCPP_INFO(node->get_logger(), "=== Using StaticSingleThreadedExecutor ===");
    RCLCPP_INFO(node->get_logger(), "Features: zero allocation optimization");
    RCLCPP_INFO(node->get_logger(), "Capability: support dynamic add/remove nodes at runtime");

    // 在独立线程中驱动执行器
    std::thread spin_thread([&executor]() { executor.spin(); });

    // 先让执行器跑一段时间
    std::this_thread::sleep_for(3s);

    // 运行时动态增加节点 —— 体现"静态"不限制动态增删，只是优化策略
    auto dynamic = std::make_shared<DynamicNode>();
    executor.add_node(dynamic);
    RCLCPP_INFO(node->get_logger(), "add_node(dynamic_node at runtime) completed.\n");

    // 观察dynamic有没有add成功
    std::this_thread::sleep_for(3s);
    RCLCPP_INFO(node->get_logger(),
                "Dynamic node timer fire count: %d "
                "(>0: confirms runtime add_node is scheduled)",
                dynamic->fires());

    executor.cancel(); // 优雅取消 spin
    spin_thread.join();
    rclcpp::shutdown(); // 清理 ROS2 资源

    return 0;
}
