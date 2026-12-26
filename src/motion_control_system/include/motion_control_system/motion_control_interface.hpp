#ifndef MOTION_CONTROL_INTERFACE_HPP_
#define MOTION_CONTROL_INTERFACE_HPP_

namespace motion_control_system {

// 运动控制插件抽象类（基类）
// 抽象类只能被继承，不能被实例化
class MotionController
{
public:
  virtual void start() = 0;
  virtual void stop() = 0;
  virtual ~MotionController() {}
};

}  // namespace motion_control_system

#endif  // MOTION_CONTROL_INTERFACE_HPP_
