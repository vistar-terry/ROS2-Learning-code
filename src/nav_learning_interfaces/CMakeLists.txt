cmake_minimum_required(VERSION 3.8)
project(nav_learning_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 查找依赖
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# 生成接口
rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/SpeechText.srv"
)

# 安装接口文件
install(
  DIRECTORY srv
  DESTINATION share/${PROJECT_NAME}
)

# 导出依赖
ament_export_dependencies(rosidl_default_runtime)

ament_package()
