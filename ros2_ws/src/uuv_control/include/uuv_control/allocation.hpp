#ifndef UUV_CONTROL__ALLOCATION_HPP_
#define UUV_CONTROL__ALLOCATION_HPP_

#include <array>
#include <Eigen/Core>

namespace uuv_control
{

using Wrench = Eigen::Matrix<double, 6, 1>;
using ThrusterForces = Eigen::Matrix<double, 8, 1>;
using Configuration = Eigen::Matrix<double, 6, 8>;
using Availability = std::array<bool, 8>;

struct Allocation
{
  ThrusterForces forces;
  Wrench achieved;
  double scale;
};

/// FRD point-force geometry from the pinned PX4 Classic simulation model.
Configuration reference_configuration();

/// Cache the active-channel pseudoinverse. Rebuild when availability changes.
class ThrusterAllocator
{
public:
  ThrusterAllocator(Configuration configuration, Availability available);

  /// Map desired FRD wrench (N, N m) to signed thrust (N).
  Allocation allocate(const Wrench & desired, const ThrusterForces & lower,
    const ThrusterForces & upper) const;

private:
  Configuration configuration_;
  Eigen::Matrix<double, 8, 6> inverse_;
};

}  // namespace uuv_control

#endif  // UUV_CONTROL__ALLOCATION_HPP_
