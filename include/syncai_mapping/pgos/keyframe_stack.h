#pragma once
#include <pcl/common/transforms.h>

#include <cstddef>

#include "syncai_mapping/pgos/pose_graph_optimizer.h"
#include "syncai_mapping/pgos/registration.h"

namespace syncai_mapping
{

/**
 * Keyframes stacked into one map-frame cloud at `resolution` (<= 0 = not voxelised), from their
 * preview clouds where they have one. Re-voxelised every kVoxelEvery points, so it stays the size
 * of the place, not of the run. A voxel of voxels is not bit-identical to one pass over the dense
 * clouds (the centroids shift by a fraction of a voxel): for previews and coarse scores, not for
 * registration.
 */
class KeyframeStack
{
public:
  explicit KeyframeStack(double resolution) : m_resolution(resolution) {}

  void add(const KeyPoseWithCloud & kp)
  {
    const CloudType::Ptr & src = kp.preview_cloud ? kp.preview_cloud : kp.body_cloud;
    pcl::transformPointCloud(*src, m_world, kp.t_global, Eigen::Quaterniond(kp.r_global));
    *m_stack += m_world;
    m_since_voxel += m_world.size();
    if (m_since_voxel >= kVoxelEvery) voxelize();
  }

  // The stack as it stands; the object is spent afterwards.
  CloudType::Ptr take()
  {
    voxelize();
    return m_stack;
  }

private:
  static constexpr size_t kVoxelEvery = 2'000'000;

  void voxelize()
  {
    if (m_resolution > 0 && m_since_voxel > 0) m_stack = voxelized(m_stack, m_resolution);
    m_since_voxel = 0;
  }

  double m_resolution;
  CloudType::Ptr m_stack{new CloudType};
  CloudType m_world;
  size_t m_since_voxel = 0;
};

}  // namespace syncai_mapping
