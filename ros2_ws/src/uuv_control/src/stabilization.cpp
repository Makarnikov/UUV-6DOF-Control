#include "uuv_control/stabilization.hpp"

#include <cmath>
#include <stdexcept>

namespace uuv_control
{

StabilizationController::StabilizationController(StabilizationGains gains)
: gains_(gains)
{
  const auto nonnegative = [](double value) {return std::isfinite(value) && value >= 0;};
  if (!nonnegative(gains_.depth_kp) || !nonnegative(gains_.depth_ki) ||
    !nonnegative(gains_.depth_kd) || !std::isfinite(gains_.restoring_down) ||
    !gains_.attitude_kp.allFinite() || !gains_.attitude_kd.allFinite() ||
    !gains_.velocity_kp.allFinite() || !gains_.linear_drag.allFinite() ||
    (gains_.attitude_kp.array() < 0).any() || (gains_.attitude_kd.array() < 0).any() ||
    (gains_.velocity_kp.array() < 0).any() || (gains_.linear_drag.array() < 0).any() ||
    !gains_.quadratic_drag.allFinite() || (gains_.quadratic_drag.array() < 0).any())
  {
    throw std::invalid_argument("Invalid stabilization gains");
  }
}

Allocation StabilizationController::step(
  const MotionState & state, const MotionReference & reference,
  const ThrusterAllocator & allocator, const ThrusterForces & lower,
  const ThrusterForces & upper, double dt)
{
  if (!std::isfinite(dt) || dt <= 0 || !std::isfinite(state.depth) ||
    !std::isfinite(reference.depth) || !state.angles.allFinite() ||
    !reference.angles.allFinite() || !reference.planar_velocity.allFinite() ||
    !state.linear_velocity.allFinite() || !state.angular_velocity.allFinite())
  {
    throw std::invalid_argument("Expected finite motion inputs and a positive time step");
  }
  const double s_roll = std::sin(state.angles.x());
  const double c_roll = std::cos(state.angles.x());
  const double s_pitch = std::sin(state.angles.y());
  const double c_pitch = std::cos(state.angles.y());
  if (std::abs(c_pitch) < 1e-6) {
    throw std::invalid_argument("ZYX Euler rates are singular near pitch +/-90 degrees");
  }

  const Eigen::Vector3d down(-s_pitch, c_pitch * s_roll, c_pitch * c_roll);
  const double depth_error = reference.depth - state.depth;
  const double down_force = gains_.depth_kp * depth_error -
    gains_.depth_kd * down.dot(state.linear_velocity) + gains_.restoring_down + integral_force_;

  Eigen::Vector3d planar = Eigen::Vector3d::Zero();
  planar.head<2>() = gains_.velocity_kp.cwiseProduct(
    reference.planar_velocity - state.linear_velocity.head<2>()) +
    (gains_.linear_drag + gains_.quadratic_drag.cwiseProduct(
      reference.planar_velocity.cwiseAbs())).cwiseProduct(reference.planar_velocity);

  const double tan_pitch = s_pitch / c_pitch;
  Eigen::Matrix3d rates;
  rates << 1, s_roll * tan_pitch, c_roll * tan_pitch,
    0, c_roll, -s_roll,
    0, s_roll / c_pitch, c_roll / c_pitch;
  Eigen::Vector3d error = reference.angles - state.angles;
  const double pi = std::acos(-1.0);
  error.z() = std::remainder(error.z(), 2 * pi);
  if (error.z() == pi) {
    error.z() = -pi;
  }
  const Eigen::Vector3d euler_effort = gains_.attitude_kp.cwiseProduct(error) -
    gains_.attitude_kd.cwiseProduct(rates * state.angular_velocity);

  Wrench requested;
  requested.head<3>() = (down_force - down.dot(planar)) * down + planar;
  requested.tail<3>() = rates.transpose() * euler_effort;
  const auto result = allocator.allocate(requested, lower, upper);

  const double increment = dt * gains_.depth_ki * depth_error;
  const double mismatch = down_force - down.dot(result.achieved.head<3>());
  if (std::abs(mismatch) <= 1e-9 || mismatch * increment <= 0) {
    integral_force_ += increment;
  }
  return result;
}

void StabilizationController::reset()
{
  integral_force_ = 0;
}

}  // namespace uuv_control
