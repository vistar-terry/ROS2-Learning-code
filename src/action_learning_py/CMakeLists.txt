cmake_minimum_required(VERSION 3.8)
project(action_learning_py)

# ── 查找依赖 ──
# 注意：自定义 Action 需要使用 rosidl 生成接口，而接口生成只支持 ament_cmake，
#       因此本包使用 ament_cmake 构建，节点以 Python 脚本编写并通过 CMake 安装
find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)

# ── 生成自定义 Action 消息 ──
find_package(rosidl_default_generators REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "action/CountUp.action"
  "action/Fibonacci.action"
  "action/MoveArm.action"
  "action/Navigate.action"
)

# ── 安装 Python 节点脚本 ──
# RENAME 去掉 .py 后缀，使 ros2 run 命令与 C++ 版保持一致：
#   ros2 run action_learning_py action_server_basic
foreach(script
    action_server_basic
    action_client_basic
    03_action_server_feedback
    04_action_client_feedback
    05_action_cancel_demo
    06_action_server_policy
    07_action_lifecycle_server
    08_robot_arm_demo
    09_robot_nav_demo
    10_task_coordinator)
  install(PROGRAMS scripts/${script}.py
          DESTINATION lib/${PROJECT_NAME}
          RENAME ${script})
endforeach()

# ── 安装 launch 文件和文档 ──
install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

install(DIRECTORY doc/
  DESTINATION share/${PROJECT_NAME}/doc
)

ament_package()
