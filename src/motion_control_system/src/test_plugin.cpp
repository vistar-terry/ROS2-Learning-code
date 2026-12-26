/**
 * @file test_plugin.cpp
 * @brief pluginlib 插件加载测试程序
 *
 * 通过命令行参数选择要加载的插件并调用：
 *   ros2 run motion_control_system test_plugin motion_control_system/SpinMotionController
 */

#include "motion_control_system/motion_control_interface.hpp"
#include "pluginlib/class_loader.hpp"

int main(int argc, char ** argv)
{
  // 判断参数数量是否合法
  if (argc != 2) {
    return 0;
  }

  // 通过命令行参数，选择要加载的插件
  // argv[0] 是可执行文件名，argv[1] 表示插件名
  std::string controller_name = argv[1];

  // 1. 通过功能包名称和基类名称创建插件加载器
  pluginlib::ClassLoader<motion_control_system::MotionController> controller_loader(
    "motion_control_system",
    "motion_control_system::MotionController");

  // 2. 使用加载器加载指定名称的插件，返回指向指定插件类的对象的指针
  auto controller = controller_loader.createSharedInstance(controller_name);

  // 3. 调用插件的方法
  controller->start();
  controller->stop();

  return 0;
}
