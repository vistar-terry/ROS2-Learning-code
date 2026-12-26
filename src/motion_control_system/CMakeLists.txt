cmake_minimum_required(VERSION 3.8)
project(motion_control_system)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ============== 查找依赖 ==============
find_package(ament_cmake REQUIRED)
find_package(pluginlib REQUIRED)

include_directories(include)

# ============== 插件动态库 ==============
add_library(spin_motion_controller SHARED src/spin_motion_controller.cpp)
ament_target_dependencies(spin_motion_controller pluginlib)
install(TARGETS spin_motion_controller
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include/
)

# ============== 插件测试程序 ==============
add_executable(test_plugin src/test_plugin.cpp)
ament_target_dependencies(test_plugin pluginlib)
install(TARGETS test_plugin
  DESTINATION lib/${PROJECT_NAME}
)

# 导出插件描述文件（第一个参数是功能包名，第二个参数是描述文件名）
pluginlib_export_plugin_description_file(motion_control_system spin_motion_plugins.xml)

ament_package()
