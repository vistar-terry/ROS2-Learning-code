cmake_minimum_required(VERSION 3.8)
project(nav_learning_cpp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ================= 查找依赖 =================
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(nav_learning_interfaces REQUIRED)
find_package(rclcpp_action REQUIRED)

# ================= 基础节点 =================
# 以下三个节点不依赖 nav2_msgs，未安装 Navigation 2 时也可以编译运行
# （初始化位姿通过 /initialpose 话题实现，等待激活通过
#   lifecycle_manager 的 get_state 服务实现，与 nav2_simple_commander
#   的 waitUntilNav2Active 机制相同）

# 位姿初始化（书7.4.1节 C++ 版）
add_executable(init_robot_pose src/init_robot_pose.cpp)
ament_target_dependencies(init_robot_pose
  rclcpp geometry_msgs lifecycle_msgs tf2)

# TF 获取实时位姿（书7.4.2节 C++ 版）
add_executable(get_robot_pose src/get_robot_pose.cpp)
ament_target_dependencies(get_robot_pose
  rclcpp tf2 tf2_ros geometry_msgs)

# 语音播报服务（书7.5.3节 C++ 版）
add_executable(speaker src/speaker.cpp)
ament_target_dependencies(speaker
  rclcpp nav_learning_interfaces)

install(TARGETS init_robot_pose get_robot_pose speaker
  DESTINATION lib/${PROJECT_NAME}
)

# ================= 导航节点 =================
# 以下节点依赖 nav2_msgs（即需要安装 Navigation 2）：
#   sudo apt install ros-$ROS_DISTRO-navigation2 ros-$ROS_DISTRO-nav2-bringup
# 安装后重新 colcon build，这三个节点会自动参与编译；未安装时仅跳过。

find_package(nav2_msgs QUIET)
if(nav2_msgs_FOUND)
  message(STATUS "nav2_msgs found: building navigation nodes")

  # 单点导航（书7.4.3节 C++ 版）
  add_executable(nav_to_pose src/nav_to_pose.cpp)
  ament_target_dependencies(nav_to_pose
    rclcpp rclcpp_action nav2_msgs geometry_msgs)

  # 路点导航（书7.4.4节 C++ 版）
  add_executable(waypoint_follower src/waypoint_follower.cpp)
  ament_target_dependencies(waypoint_follower
    rclcpp rclcpp_action nav2_msgs geometry_msgs tf2)

  # 自动巡检机器人（书7.5节 C++ 版）
  set(PATROL_DEPS
    rclcpp rclcpp_action nav2_msgs geometry_msgs
    tf2 tf2_ros lifecycle_msgs nav_learning_interfaces)

  # 图像记录功能可选：安装了 cv_bridge 时启用（传感器图像 -> OpenCV 保存）
  find_package(cv_bridge QUIET)
  find_package(sensor_msgs QUIET)
  if(cv_bridge_FOUND AND sensor_msgs_FOUND)
    list(APPEND PATROL_DEPS sensor_msgs cv_bridge)
  endif()

  add_executable(patrol_node src/patrol_node.cpp)
  ament_target_dependencies(patrol_node ${PATROL_DEPS})
  if(TARGET patrol_node AND cv_bridge_FOUND AND sensor_msgs_FOUND)
    target_compile_definitions(patrol_node PRIVATE USE_CV_BRIDGE)
  endif()

  install(TARGETS nav_to_pose waypoint_follower patrol_node
    DESTINATION lib/${PROJECT_NAME}
  )
else()
  message(STATUS "nav2_msgs NOT found: skip nav_to_pose / waypoint_follower / "
    "patrol_node (install ros-$ROS_DISTRO-navigation2 to build them)")
endif()

# ================= 安装 launch 与参数 =================
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
