/**
 * ===========================================================================
 *  ⑧ 死锁演示与解决 (C++版)
 * ===========================================================================
 * 模拟其他节点的服务端
 * ===========================================================================
 */

#include <memory>
#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/trigger.hpp"

using namespace std::placeholders;

class ServiceNode : public rclcpp::Node
{
public:
    ServiceNode() : Node("service_node")
    {
        auto service_callback = [this](
            const std::shared_ptr<rmw_request_id_t> request_header,
            const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
            const std::shared_ptr<std_srvs::srv::Trigger::Response> response)
        {
            (void)request_header;
            (void)request;
            static std::size_t call_count = 0;
            call_count++;
            response.get()->success = true;
            response.get()->message = "Service response #" + std::to_string(call_count);
            RCLCPP_INFO(this->get_logger(), "Received request, responding with: %zu", call_count);

        };
        service_ptr_ = this->create_service<std_srvs::srv::Trigger>(
            "/cbg_deadlock_demo",
            service_callback);
    }

private:
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr service_ptr_;

};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto service_node = std::make_shared<ServiceNode>();

    RCLCPP_INFO(service_node->get_logger(), "Starting server node, shut down with CTRL-C");
    rclcpp::spin(service_node);
    RCLCPP_INFO(service_node->get_logger(), "Keyboard interrupt, shutting down.\n");

    rclcpp::shutdown();
    return 0;
}