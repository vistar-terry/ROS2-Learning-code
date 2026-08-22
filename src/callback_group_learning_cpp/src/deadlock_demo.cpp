/**
 * ===========================================================================
 *  ⑧ 死锁演示与解决 (C++版)
 * ===========================================================================
 *
 * 死锁场景1（经典）：
 *   - 节点有一个服务端和一个定时器
 *   - 定时器回调中调用节点自己的服务
 *   - 如果服务端和定时器在同一个 MutuallyExclusive 回调组中
 *   - 定时器回调持有组锁，等待服务响应
 *   - 服务回调需要获取组锁才能执行
 *   - 结果：死锁！
 *
 * C++ 死锁相关 API：
 *   - 创建服务端: node->create_service<SrvType>(name, callback, group)
 *   - 创建客户端: node->create_client<SrvType>(name, group)
 *   - 异步调用: client->async_send_request(request)
 *   - C++ 中不存在 Python 那样的 rclpy.spin_until_future_complete
 *     但可以用 executor.spin_until_future_complete(future)
 * ===========================================================================
 */

#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <std_msgs/msg/string.hpp>
#include <chrono>
#include <thread>
#include <sstream>

using namespace std::chrono_literals;

std::size_t get_thread_id()
{
    std::ostringstream oss;
    oss << std::this_thread::get_id();
    return std::hash<std::string>{}(oss.str()) % 10000;
}

// ================================================================
// 死锁版本 —— 演示问题
// ================================================================

class DeadlockNode : public rclcpp::Node
{
public:
    DeadlockNode() : Node("deadlock_node")
    {
        client_ = this->create_client<std_srvs::srv::Trigger>(
            "/cbg_deadlock_demo",
            rclcpp::ServicesQoS());

        timer_ = this->create_wall_timer(
            5s,
            std::bind(&DeadlockNode::timer_callback, this));

        RCLCPP_WARN(this->get_logger(), "================================================================");
        RCLCPP_WARN(this->get_logger(), "Deadlock Node Started");
        RCLCPP_WARN(this->get_logger(), "  Client and Timer in Same Callback Group (MutuallyExclusive)");
        RCLCPP_WARN(this->get_logger(), "  Timer callback calls Service → Deadlock occurs!");
        RCLCPP_WARN(this->get_logger(), "  To Fix: Use Separate Callback Groups for Client and Timer");
        RCLCPP_WARN(this->get_logger(), "================================================================");
    }

private:
    /**
     * 定时器回调
     */
    void timer_callback()
    {
        RCLCPP_INFO(this->get_logger(), "[Timer][thread %zu] Call Service...", get_thread_id());

        // ============================================================
        // 死锁发生点！
        // 1. timer_callback 获取了回调组的互斥锁
        // 2. 服务端返回后需要执行客户端 Future 对象的 done 回调
        // 3. 客户端 Future 对象的 done 回调需要获取回调组的互斥锁
        // 4. 但互斥锁已被 timer_callback 持有
        // 5. 死锁！
        // ============================================================
        auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
        auto result_future = client_->async_send_request(request);
        RCLCPP_INFO(this->get_logger(), "[Timer][thread %zu] Service call sent, waiting for response...", get_thread_id());
        
        std::future_status status = result_future.wait_for(10s);
        if (status == std::future_status::ready)
        {
            auto response = result_future.get();
            RCLCPP_INFO(this->get_logger(), "[Timer][thread %zu] Service responded: %s, message: %s", 
                get_thread_id(), response->success ? "Success" : "Failure", response->message.c_str());
        }
        else if (status == std::future_status::timeout)
        {
            RCLCPP_WARN(this->get_logger(), "[Timer][thread %zu] Waiting for service response timed out.", get_thread_id());
        }
        else if (status == std::future_status::deferred)
        {
            RCLCPP_WARN(this->get_logger(), "[Timer][thread %zu] Future is deferred.", get_thread_id());
        }
        else
        {
            RCLCPP_ERROR(this->get_logger(), "[Timer][thread %zu] Unknown future status: %d", get_thread_id(), static_cast<int>(status));
        }
    }

    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr client_;
    rclcpp::TimerBase::SharedPtr timer_;
};

// ================================================================
// 正确版本 —— 解决死锁
// ================================================================

class FixedNode : public rclcpp::Node
{
public:
    FixedNode() : Node("fixed_node"), call_count_(0)
    {
        // ================================================================
        // 正确设计：客户端和定时器使用不同的回调组
        // ================================================================
        timer_group_ = this->create_callback_group(
            rclcpp::CallbackGroupType::MutuallyExclusive);
        client_group_ = this->create_callback_group(
            rclcpp::CallbackGroupType::MutuallyExclusive);
        sub_group_ = this->create_callback_group(
            rclcpp::CallbackGroupType::MutuallyExclusive);

        // 客户端 —— Call Service
        client_ = this->create_client<std_srvs::srv::Trigger>(
            "/cbg_deadlock_demo",
            rclcpp::ServicesQoS(), client_group_);

        // Timer —— 在 timer_group_ 中
        timer_ = this->create_wall_timer(
            2s,
            std::bind(&FixedNode::timer_callback, this),
            timer_group_);

        // 订阅 —— 在 sub_group_ 中
        rclcpp::SubscriptionOptions sub_opts;
        sub_opts.callback_group = sub_group_;
        sub_ = this->create_subscription<std_msgs::msg::String>(
            "/status", 10,
            std::bind(&FixedNode::status_callback, this, std::placeholders::_1),
            sub_opts);

        RCLCPP_INFO(this->get_logger(), "================================================================");
        RCLCPP_INFO(this->get_logger(), "Fixed Node Started");
        RCLCPP_INFO(this->get_logger(), "  Client → client_group (Separated)");
        RCLCPP_INFO(this->get_logger(), "  Timer → timer_group (Separated)");
        RCLCPP_INFO(this->get_logger(), "  Subscription → sub_group (Separated)");
        RCLCPP_INFO(this->get_logger(), "  Using MultiThreadedExecutor → No Deadlock");
        RCLCPP_INFO(this->get_logger(), "================================================================");
    }

private:
    void service_callback(
        const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
        const std::shared_ptr<std_srvs::srv::Trigger::Response> response)
    {
        (void)request;
        RCLCPP_INFO(this->get_logger(), "[Service][thread %zu] Received request, processing...", get_thread_id());
        std::this_thread::sleep_for(500ms);
        call_count_++;
        response->success = true;
        response->message = "Service processed successfully, call #" + std::to_string(call_count_);
    }

    void timer_callback()
    {
        call_count_++;
        RCLCPP_INFO(this->get_logger(),
                    "[Timer][thread %zu] Call Service #%d...", get_thread_id(), call_count_);

        // 使用 async_send_request 异步调用
        // 服务端在不同的回调组中，可以并发执行
        auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
        auto future = client_->async_send_request(request);

        // 注意：不要在这里同步等待 future 的结果！
        // 如果需要结果，使用 spin_until_future_complete 或回调
        RCLCPP_INFO(this->get_logger(), "[Timer][thread %zu] Service call sent", get_thread_id());
    }

    void status_callback(const std_msgs::msg::String::SharedPtr msg)
    {
        RCLCPP_INFO(this->get_logger(), "[Subscription][thread %zu] Status: %s", get_thread_id(), msg->data.c_str());
    }

    rclcpp::CallbackGroup::SharedPtr timer_group_;
    rclcpp::CallbackGroup::SharedPtr client_group_;
    rclcpp::CallbackGroup::SharedPtr sub_group_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr client_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_;
    int call_count_;
};

// ================================================================
// 最佳实践版本 —— 避免回调中调用自己的服务
// ================================================================
//
// 关键点：executor.spin_until_future_complete(future) 必须在「执行器 spin 线程
// 之外」的线程调用。如果在一个正跑在执行器上的回调里调用它，会递归 spin 同一个
// 执行器，导致未定义行为 / 死锁。
//
// 因此这里用一个独立的 worker 线程发请求并等待结果；主线程不对该执行器并发 spin，
// 只负责保活。服务回调由 worker 线程在 spin_until_future_complete 内部被驱动执行。

class BestPracticeNode : public rclcpp::Node
{
public:
    explicit BestPracticeNode(rclcpp::Executor & executor)
        : Node("spin_future_node"), executor_(executor), keep_running_(true)
    {
        client_group_ = this->create_callback_group(
            rclcpp::CallbackGroupType::MutuallyExclusive);

        // 客户端 —— 调用本节点的服务
        client_ = this->create_client<std_srvs::srv::Trigger>(
            "/cbg_deadlock_demo", rclcpp::ServicesQoS(), client_group_);

        RCLCPP_INFO(get_logger(), "================================================================");
        RCLCPP_INFO(get_logger(), "Best Practice Node Started");
        RCLCPP_INFO(get_logger(), "  ");
        RCLCPP_INFO(get_logger(), "  通过 spin_until_future_complete 驱动并等待结果");
        RCLCPP_INFO(get_logger(), "  关键点：不能在回调内递归 spin 同一执行器！");
        RCLCPP_INFO(get_logger(), "================================================================");

        worker_ = std::thread(&BestPracticeNode::worker_loop, this);
    }

    ~BestPracticeNode()
    {
        keep_running_ = false;
        if (worker_.joinable())
        {
            worker_.join();
        }
    }

private:
    void worker_loop()
    {
        // 等待服务可用（同进程内通常立即可用，这里加个超时保险）
        if (!client_->wait_for_service(std::chrono::seconds(5)))
        {
            RCLCPP_ERROR(get_logger(), "[Worker] service not available, exit worker");
            return;
        }

        while (keep_running_ && rclcpp::ok())
        {
            auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
            auto future = client_->async_send_request(request);
            RCLCPP_INFO(get_logger(), "[Worker][thread %zu] request sent, spin_until_future_complete ...",
                        get_thread_id());

            // 在 worker 线程上调用 spin_until_future_complete：
            // 它会在「调用线程」上驱动执行器，进而执行服务回调、把 future 置为就绪后返回。
            // worker 线程本身不是执行器的持续 spin 线程，因此不会递归 spin / 死锁。
            auto code = executor_.spin_until_future_complete(future);
            if (code == rclcpp::FutureReturnCode::SUCCESS)
            {
                auto response = future.get();
                RCLCPP_INFO(get_logger(), "[Worker][thread %zu] got response: success=%s, msg=\"%s\"",
                            get_thread_id(), response->success ? "true" : "false",
                            response->message.c_str());
            }
            else
            {
                RCLCPP_WARN(get_logger(), "[Worker] spin_until_future_complete returned: %d",
                            static_cast<int>(code));
            }

            std::this_thread::sleep_for(2s);
        }
    }

    rclcpp::Executor & executor_;
    std::atomic<bool> keep_running_;
    std::thread worker_;
    rclcpp::CallbackGroup::SharedPtr client_group_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr client_;
};

// ================================================================
// 主函数 —— 根据命令行参数选择模式
// ================================================================

void print_usage()
{
    std::cout << "  1 - 死锁演示（MultiThreadedExecutor + 同组服务调用）\n"
              << "  2 - 正确版本（MultiThreadedExecutor + 独立回调组）\n"
              << "  3 - 最佳实践（spin_until_future_complete 独立线程驱动并等待结果）\n"
              << std::endl;
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    // std::cout << "请输入模式 (1/2/3): " << std::endl;
    // print_usage();
    int mode = 1;
    // std::cin >> mode;

    switch (mode)
    {
    case 1:
    {
        // 死锁演示
        auto node = std::make_shared<DeadlockNode>();
        rclcpp::executors::MultiThreadedExecutor executor(
            rclcpp::ExecutorOptions(), 4);
        executor.add_node(node);
        try
        {
            executor.spin();
        }
        catch (...)
        {
        }
        break;
    }
    case 2:
    {
        // 正确版本
        auto node = std::make_shared<FixedNode>();
        rclcpp::executors::MultiThreadedExecutor executor(
            rclcpp::ExecutorOptions(), 4);
        executor.add_node(node);
        try
        {
            executor.spin();
        }
        catch (...)
        {
        }
        break;
    }
    case 3:
    {
        // spin_until_future_complete 演示
        rclcpp::executors::MultiThreadedExecutor executor(
            rclcpp::ExecutorOptions(), 4);
        auto node = std::make_shared<BestPracticeNode>(executor);
        executor.add_node(node);
        RCLCPP_INFO(node->get_logger(),
                    "模式3：worker 线程用 spin_until_future_complete 驱动并等待服务结果，Ctrl+C 退出");

        // 注意：这里千万不能再 executor.spin()，否则会与 worker 线程里的
        // spin_until_future_complete 并发 spin 同一个执行器（未定义行为）。
        // 主线程只负责保活即可。
        while (rclcpp::ok())
        {
            std::this_thread::sleep_for(500ms);
        }
        // node 离开作用域时析构，worker 线程被 join，executor 随后析构
        break;
    }
    default:
    {
        break;
    }
    }

    rclcpp::shutdown();
    return 0;
}
