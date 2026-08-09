#ifndef HYBRID_GUIDANCE_CONTROLLER__STATE_TYPES_HPP_
#define HYBRID_GUIDANCE_CONTROLLER__STATE_TYPES_HPP_

#include <string>

namespace hybrid_guidance_controller
{

struct HumanState
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};

  // 当前估计的人行走速度
  double measured_speed{0.0};

  std::string frame_id{"odom"};

  bool valid{false};
};


struct DogState
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};

  double vx{0.0};
  double vy{0.0};
  double wz{0.0};
};

}  // namespace hybrid_guidance_controller

#endif
