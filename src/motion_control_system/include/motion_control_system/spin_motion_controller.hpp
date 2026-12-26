#ifndef SPIN_MOTION_CONTROLLER_HPP_
#define SPIN_MOTION_CONTROLLER_HPP_

#include "motion_control_system/motion_control_interface.hpp"

namespace motion_control_system
{

// 旋转运动控制器插件：继承抽象类 MotionController
class SpinMotionController : public MotionController
{
public:
  void start() override;
  void stop() override;
};

}  // namespace motion_control_system

#endif  // SPIN_MOTION_CONTROLLER_HPP_
