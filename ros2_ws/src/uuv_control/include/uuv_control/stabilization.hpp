#ifndef UUV_CONTROL__STABILIZATION_HPP_
#define UUV_CONTROL__STABILIZATION_HPP_

#include "uuv_control/allocation.hpp"

namespace uuv_control
{

struct MotionState
{
  double depth;  // NED down, m.
  Eigen::Vector3d angles;  // ZYX roll, pitch, yaw, rad.
  Eigen::Vector3d linear_velocity;  // BODY-FRD, m/s.
  Eigen::Vector3d angular_velocity;  // BODY-FRD, rad/s.
};

struct MotionReference
{
  double depth;
  Eigen::Vector3d angles;
  Eigen::Vector2d planar_velocity;  // BODY surge and sway, m/s.
};

struct StabilizationGains
{
  double depth_kp;
  double depth_ki;
  double depth_kd;
  double restoring_down;  // Buoyancy minus weight, N.
  Eigen::Vector3d attitude_kp;
  Eigen::Vector3d attitude_kd;
  Eigen::Vector2d velocity_kp;
  Eigen::Vector2d linear_drag;
  Eigen::Vector2d quadratic_drag;
};

class StabilizationController
{
public:
  explicit StabilizationController(StabilizationGains gains);
  Allocation step(const MotionState & state, const MotionReference & reference,
    const ThrusterAllocator & allocator, const ThrusterForces & lower,
    const ThrusterForces & upper, double dt);
  void reset();

private:
  StabilizationGains gains_;
  double integral_force_{0};
};

}  // namespace uuv_control

#endif  // UUV_CONTROL__STABILIZATION_HPP_
