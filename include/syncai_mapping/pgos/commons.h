#pragma once
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <Eigen/Eigen>
#include <optional>

namespace syncai_mapping
{

using PointType = pcl::PointXYZI;
using CloudType = pcl::PointCloud<PointType>;

using M3D = Eigen::Matrix3d;
using V3D = Eigen::Vector3d;
using M4F = Eigen::Matrix4f;
using M4D = Eigen::Matrix4d;

struct PoseWithTime
{
  V3D t;
  M3D r;
  int32_t sec;
  uint32_t nsec;
  double second;
  void setTime(int32_t sec, uint32_t nsec);
};

struct CloudWithPose
{
  CloudType::Ptr cloud;
  PoseWithTime pose;
  // Experiment: world up in the body frame from an external attitude (the vendor's AHRS).
  std::optional<V3D> up_ext;
};

}  // namespace syncai_mapping
