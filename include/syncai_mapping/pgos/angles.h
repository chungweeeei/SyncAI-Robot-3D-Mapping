#pragma once
#include <Eigen/Core>
#include <cmath>

namespace syncai_mapping
{

// The two angle helpers everything planar here shares: the loop factors (GTSAM only), the
// registration and the session alignment (PCL, small_gicp). Eigen and nothing else, so the
// factor headers can include it without the point cloud libraries.

// Into [-pi, pi].
inline double wrapAngle(double a)
{
  while (a > M_PI) a -= 2.0 * M_PI;
  while (a < -M_PI) a += 2.0 * M_PI;
  return a;
}

// The rotation about world z of `r`: atan2(R10, R00).
inline double yawOf(const Eigen::Matrix3d & r)
{
  return std::atan2(r(1, 0), r(0, 0));
}

}  // namespace syncai_mapping
