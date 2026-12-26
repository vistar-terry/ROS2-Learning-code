cmake_minimum_required(VERSION 3.12)
project(simulation_learning)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 查找依赖
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

# ============================================================
# 示例节点：发布 /cmd_vel 控制机器人移动
# ============================================================
add_executable(move_robot_node src/move.cpp)
ament_target_dependencies(move_robot_node
  rclcpp geometry_msgs
)

# ============================================================
# 示例节点：订阅 /odom 打印机器人位姿与速度
# ============================================================
add_executable(robot_odom_node src/odom.cpp)
ament_target_dependencies(robot_odom_node
  rclcpp nav_msgs
)

# 安装可执行文件
install(TARGETS move_robot_node robot_odom_node
  DESTINATION lib/${PROJECT_NAME}
)

# 安装模型、世界、launch、rviz 配置与网格资源
install(DIRECTORY
  models
  worlds
  meshes
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
