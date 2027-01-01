/**
 * @file patrol_node.cpp
 * @brief 自动巡检机器人控制节点（书第7章 7.5 节 C++ 版）
 *
 * 功能：
 *   1. 从参数读取初始位姿和目标点集（每三个一组 x,y,yaw）
 *   2. 初始化机器人位姿后，循环导航到各个目标点
 *   3. 到点后通过语音服务播报（需启动 speaker 节点）
 *   4. 通过相机话题记录图像（可选，需 cv_bridge，见 CMakeLists 条件编译）
 *
 * 运行方式（先启动仿真与导航）：
 *   ros2 run nav_learning_cpp patrol_node --ros-args \
 *       --params-file <install>/share/nav_learning_cpp/config/patrol_config.yaml
 *   # 或使用 launch 一键启动（含语音节点与参数文件）：
 *   ros2 launch nav_learning_cpp patrol.launch.py
 */

#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "lifecycle_msgs/srv/get_state.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav_learning_interfaces/srv/speech_text.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

#ifdef USE_CV_BRIDGE
// ROS 2 Jazzy 起 cv_bridge 头文件扩展名由 .h 改为 .hpp（旧版用 cv_bridge/cv_bridge.h）
#include "cv_bridge/cv_bridge.hpp"
#include "sensor_msgs/msg/image.hpp"
#include <opencv2/opencv.hpp>
#endif

using namespace std::chrono_literals;
using NavigationAction = nav2_msgs::action::NavigateToPose;
using NavigationActionClient = rclcpp_action::Client<NavigationAction>;
using NavigationActionGoalHandle = rclcpp_action::ClientGoalHandle<NavigationAction>;

class PatrolNode : public rclcpp::Node
{
public:
  explicit PatrolNode(const std::string & node_name = "patrol_node")
  : Node(node_name)
  {
    // 导航相关参数定义
    // initial_point: [x, y, yaw]，机器人初始位姿
    declare_parameter<std::vector<double>>("initial_point", {0.0, 0.0, 0.0});
    // target_points: [x0,y0,yaw0, x1,y1,yaw1, ...]，目标点集
    declare_parameter<std::vector<double>>(
      "target_points", {0.0, 0.0, 0.0, 1.0, 1.0, 1.57});
    // 机器人基础坐标系（mbot 仿真机器人带 mbot/ 前缀，见第五章）
    base_frame_ = declare_parameter<std::string>("base_frame", "mbot/base_footprint");
    // 图像保存目录（为空则不保存图像）
    image_save_path_ = declare_parameter<std::string>("image_save_path", "");
#ifdef USE_CV_BRIDGE
    image_topic_ = declare_parameter<std::string>("image_topic", "/camera/image_raw");
#endif

    // 导航动作客户端
    action_client_ =
      rclcpp_action::create_client<NavigationAction>(this, "navigate_to_pose");

    // 语音合成客户端
    speech_client_ = create_client<nav_learning_interfaces::srv::SpeechText>("speech_text");

    // 实时位置获取 TF 相关定义
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // 初始化位姿发布者
    initial_pose_pub_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/initialpose", 1);

#ifdef USE_CV_BRIDGE
    // 订阅相机图像（保存最新一帧）
    image_sub_ = create_subscription<sensor_msgs::msg::Image>(
      image_topic_, 10,
      std::bind(&PatrolNode::image_callback, this, std::placeholders::_1));
#else
    RCLCPP_WARN(get_logger(), "未启用 cv_bridge，图像记录功能不可用");
#endif
  }

  // 通过 x, y, yaw 合成 PoseStamped
  geometry_msgs::msg::PoseStamped get_pose_by_xyyaw(double x, double y, double yaw)
  {
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "map";
    pose.header.stamp = now();
    pose.pose.position.x = x;
    pose.pose.position.y = y;
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, yaw);
    pose.pose.orientation.x = q.x();
    pose.pose.orientation.y = q.y();
    pose.pose.orientation.z = q.z();
    pose.pose.orientation.w = q.w();
    return pose;
  }

  // 初始化机器人位姿
  void init_robot_pose()
  {
    // 从参数获取初始点，合成位姿并进行初始化
    auto initial_point = get_parameter("initial_point").as_double_array();
    auto initial_pose = get_pose_by_xyyaw(initial_point[0], initial_point[1], initial_point[2]);

    geometry_msgs::msg::PoseWithCovarianceStamped pose;
    pose.header = initial_pose.header;
    pose.pose.pose = initial_pose.pose;
    initial_pose_pub_->publish(pose);
    RCLCPP_INFO(get_logger(), "已发布初始化位姿: [%.2f, %.2f, %.2f]",
      initial_point[0], initial_point[1], initial_point[2]);

    // 等待直到导航激活（等价于 waitUntilNav2Active）
    wait_until_nav2_active();
  }

  // 调用服务播放语音
  void speech_text(const std::string & text)
  {
    while (!speech_client_->wait_for_service(1s)) {
      RCLCPP_INFO(get_logger(), "语音合成服务未上线, 等待中...");
    }

    auto request = std::make_shared<nav_learning_interfaces::srv::SpeechText::Request>();
    request->text = text;
    auto future = speech_client_->async_send_request(request);
    // 等待服务响应（巡检节奏不需要并发）
    auto result = rclcpp::spin_until_future_complete(shared_from_this(), future);
    if (result == rclcpp::FutureReturnCode::SUCCESS) {
      if (future.get()->result) {
        RCLCPP_INFO(get_logger(), "语音合成成功: %s", text.c_str());
      } else {
        RCLCPP_WARN(get_logger(), "语音合成失败: %s", text.c_str());
      }
    } else {
      RCLCPP_WARN(get_logger(), "语音合成服务请求失败");
    }
  }

  // 通过参数值获取目标点集合（每三个一组 x,y,yaw）
  std::vector<std::vector<double>> get_target_points()
  {
    std::vector<std::vector<double>> points;
    auto target_points = get_parameter("target_points").as_double_array();
    for (size_t index = 0; index + 2 < target_points.size(); index += 3) {
      std::vector<double> point{target_points[index], target_points[index + 1],
        target_points[index + 2]};
      points.push_back(point);
      RCLCPP_INFO(get_logger(), "获取到目标点: %zu->(%.2f, %.2f, %.2f)",
        points.size() - 1, point[0], point[1], point[2]);
    }
    return points;
  }

  // 导航到指定位姿（阻塞直到导航结束，等价于 BasicNavigator.nav_to_pose）
  bool nav_to_pose(const geometry_msgs::msg::PoseStamped & target_pose)
  {
    // 1. 发送目标（异步），阻塞等待目标响应
    auto goal_msg = NavigationAction::Goal();
    goal_msg.pose = target_pose;

    auto goal_future = action_client_->async_send_goal(goal_msg);
    auto goal_result = rclcpp::spin_until_future_complete(shared_from_this(), goal_future);
    if (goal_result != rclcpp::FutureReturnCode::SUCCESS) {
      RCLCPP_WARN(get_logger(), "发送导航目标失败");
      return false;
    }
    auto goal_handle = goal_future.get();
    if (!goal_handle) {
      RCLCPP_WARN(get_logger(), "导航目标被拒绝");
      return false;
    }

    // 2. 阻塞等待执行结果（期间反馈回调由 executor 处理）
    auto result_future = action_client_->async_get_result(goal_handle);
    auto result_status =
      rclcpp::spin_until_future_complete(shared_from_this(), result_future);
    if (result_status != rclcpp::FutureReturnCode::SUCCESS) {
      RCLCPP_WARN(get_logger(), "等待导航结果失败");
      return false;
    }

    // 3. 最终结果判断
    const auto & wrapped = result_future.get();
    bool succeeded = (wrapped.code == rclcpp_action::ResultCode::SUCCEEDED);
    switch (wrapped.code) {
      case rclcpp_action::ResultCode::SUCCEEDED:
        RCLCPP_INFO(get_logger(), "导航结果: 成功");
        break;
      case rclcpp_action::ResultCode::CANCELED:
        RCLCPP_WARN(get_logger(), "导航结果: 被取消");
        break;
      // ROS 2 Jazzy 将 ResultCode::FAILED 更名为 ABORTED（对应 GoalStatus::STATUS_ABORTED）
      case rclcpp_action::ResultCode::ABORTED:
        RCLCPP_ERROR(get_logger(), "导航结果: 失败");
        break;
      default:
        RCLCPP_ERROR(get_logger(), "导航结果: 返回状态无效");
        break;
    }
    return succeeded;
  }

  // 等待 Nav2 完全激活（等价于 waitUntilNav2Active）
  void wait_until_nav2_active()
  {
    wait_manager_active("lifecycle_manager_localization");
    wait_manager_active("lifecycle_manager_navigation");
    RCLCPP_INFO(get_logger(), "Nav2 已激活");
  }

#ifdef USE_CV_BRIDGE
  // 记录图像到本地（以位姿命名，保存为 jpg）；main 巡检循环到达目标点后调用，故设为 public
  void record_image()
  {
    if (!latest_image_ || image_save_path_.empty()) {
      return;
    }
    try {
      // 获取当前位姿用于命名图像文件
      auto tf = get_current_pose();
      const auto & translation = tf.transform.translation;
      double x = translation.x;
      double y = translation.y;

      // 将图像消息转换为 OpenCV 格式并保存
      auto cv_image = cv_bridge::toCvShare(latest_image_, "bgr8")->image;
      char filename[256];
      snprintf(filename, sizeof(filename), "%s/pose_%.2f_%.2f.jpg",
        image_save_path_.c_str(), x, y);
      cv::imwrite(filename, cv_image);
      RCLCPP_INFO(get_logger(), "图像已保存: %s", filename);
    } catch (const cv_bridge::Exception & ex) {
      RCLCPP_WARN(get_logger(), "图像格式转换失败: %s", ex.what());
    }
  }
#endif

private:
  // 等待某个 lifecycle_manager 管理的节点组激活
  void wait_manager_active(const std::string & manager_name)
  {
    auto client = create_client<lifecycle_msgs::srv::GetState>(manager_name + "/get_state");

    while (rclcpp::ok()) {
      if (!client->wait_for_service(1s)) {
        RCLCPP_INFO(get_logger(), "等待服务 %s/get_state 上线...", manager_name.c_str());
        continue;
      }

      auto request = std::make_shared<lifecycle_msgs::srv::GetState::Request>();
      auto future = client->async_send_request(request);
      auto result = rclcpp::spin_until_future_complete(shared_from_this(), future);
      if (result == rclcpp::FutureReturnCode::SUCCESS) {
        if (future.get()->current_state.id ==
          lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE)
        {
          RCLCPP_INFO(get_logger(), "%s 已激活", manager_name.c_str());
          return;
        }
      }
      RCLCPP_INFO(get_logger(), "等待 %s 激活...", manager_name.c_str());
      rclcpp::sleep_for(1s);
    }
  }

  // 通过 TF 获取当前位姿（成功后才会返回）
  geometry_msgs::msg::TransformStamped get_current_pose()
  {
    while (rclcpp::ok()) {
      // 让 executor 处理 TF 数据后再查询，避免阻塞导致数据无法到达
      rclcpp::spin_some(shared_from_this());
      try {
        auto tf = tf_buffer_->lookupTransform(
          "map", base_frame_, tf2::TimePointZero, tf2::durationFromSec(0.2));
        RCLCPP_INFO(get_logger(), "获取到机器人当前位姿");
        return tf;
      } catch (const tf2::TransformException & ex) {
        RCLCPP_WARN(get_logger(), "不能够获取坐标变换, 原因: %s", ex.what());
        rclcpp::sleep_for(100ms);
      }
    }
    throw std::runtime_error("获取坐标变换失败");
  }

#ifdef USE_CV_BRIDGE
  // 将最新的消息放到 latest_image 中
  void image_callback(const sensor_msgs::msg::Image::SharedPtr msg)
  {
    latest_image_ = msg;
  }
#endif

  // 成员变量
  NavigationActionClient::SharedPtr action_client_;
  rclcpp::Client<nav_learning_interfaces::srv::SpeechText>::SharedPtr speech_client_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_pub_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::string base_frame_;
  std::string image_save_path_;
#ifdef USE_CV_BRIDGE
  std::string image_topic_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  sensor_msgs::msg::Image::SharedPtr latest_image_;
#endif
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto patrol = std::make_shared<PatrolNode>();

  // 初始化位姿
  patrol->speech_text("正在初始化位置");
  patrol->init_robot_pose();
  patrol->speech_text("位置初始化完成");

  // 巡检主循环：依次前往每个目标点并记录图像
  while (rclcpp::ok()) {
    auto points = patrol->get_target_points();
    for (const auto & point : points) {
      double x = point[0], y = point[1], yaw = point[2];
      // 导航到目标点
      patrol->speech_text("准备前往目标点 " + std::to_string(x) + ", " +
        std::to_string(y));
      auto target_pose = patrol->get_pose_by_xyyaw(x, y, yaw);
      patrol->nav_to_pose(target_pose);
      // 到达后记录图像
#ifdef USE_CV_BRIDGE
      patrol->record_image();
#endif
      // 让 executor 处理一会儿回调（语音/TF/图像订阅）
      rclcpp::sleep_for(1s);
    }
  }

  rclcpp::shutdown();
  return 0;
}




