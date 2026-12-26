cmake_minimum_required(VERSION 3.8)
project(nav_learning_bringup)

find_package(ament_cmake REQUIRED)

# 安装 launch、config、maps 目录
install(DIRECTORY
  launch
  config
  maps
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
