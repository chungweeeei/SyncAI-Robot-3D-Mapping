#pragma once
#include <cmath>
#include <random>
#include <vector>

#include "syncai_mapping/pgos/pose_graph_optimizer.h"

// `n` keyframes of min_points..max_points random points each, at random slightly tilted poses.
inline std::vector<syncai_mapping::KeyPoseWithCloud> randomKeyPoses(
  size_t n, int min_points, int max_points, std::mt19937 & rng)
{
  using syncai_mapping::V3D;
  std::uniform_real_distribution<float> coord(-20.0f, 20.0f), inten(0.0f, 255.0f);
  std::uniform_real_distribution<double> angle(-M_PI, M_PI), tilt(-0.1, 0.1), pos(-50.0, 50.0);
  std::uniform_int_distribution<int> count(min_points, max_points);
  std::vector<syncai_mapping::KeyPoseWithCloud> ret(n);
  for (syncai_mapping::KeyPoseWithCloud & kp : ret) {
    kp.body_cloud.reset(new syncai_mapping::CloudType);
    const int m = count(rng);
    for (int i = 0; i < m; i++) {
      syncai_mapping::PointType p;
      p.x = coord(rng);
      p.y = coord(rng);
      p.z = coord(rng);
      p.intensity = inten(rng);
      kp.body_cloud->push_back(p);
    }
    kp.r_global =
      (Eigen::AngleAxisd(angle(rng), V3D::UnitZ()) * Eigen::AngleAxisd(tilt(rng), V3D::UnitY()) *
       Eigen::AngleAxisd(tilt(rng), V3D::UnitX()))
        .toRotationMatrix();
    kp.t_global = V3D(pos(rng), pos(rng), tilt(rng));
  }
  return ret;
}
