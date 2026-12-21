#ifndef SYNCAI_MAPPING__DYNAMIC_REMOVAL__COLORIZE_HPP_
#define SYNCAI_MAPPING__DYNAMIC_REMOVAL__COLORIZE_HPP_

// The colour of a keyframe's points, from the camera frame saved with it
// (images/<i>.jpg + images.json, pgos/keyframe_images.h). A keyframe's cloud
// and its frame are of one moment, so a point needs only the camera's mount
// and model, no pose: clean_map's map pass asks this per kept point.

#include <opencv2/core.hpp>

#include <Eigen/Geometry>
#include <array>
#include <cstdint>
#include <filesystem>
#include <utility>
#include <vector>

#include "syncai_mapping/pgos/keyframe_images.h"

namespace syncai_mapping::dynamic_removal
{

// The angle off the optical axis (rad, at most 90 deg) up to which the
// camera's model maps one way: past it a fisheye's polynomial folds back, and
// a point outside the picture would be given a pixel inside it. Throws
// std::runtime_error for a distortion model this cannot project.
double foldAngle(const CameraRecord & camera);

// The pixel of a camera-frame point; false when it is nearer than 0.1 m in
// front of the camera (or behind it), or beyond max_angle off its axis.
bool projectPoint(
  const CameraRecord & camera, double max_angle, const Eigen::Vector3d & p, double & u, double & v);

// How much a pixel says of its surface's colour, in (0, 1]: most at mid
// brightness, little where it is burnt out or black (the well-exposedness of
// Mertens' exposure fusion).
float exposureWeight(const std::array<uint8_t, 3> & rgb);

// One frame's pixels of one voxel, summed under their weights.
struct ColourObs
{
  uint32_t frame, voxel;
  float w;       // the weights
  float sum[3];  // weight x (r, g, b)
};

// A gain per frame and channel under which the frames agree on the voxels
// more than one of them saw: the camera's exposure and white balance change
// along a run, and one wall is then two colours. Least squares on the log
// colours, each gain held to 1 by a share of its frame's evidence, so a run
// from a dark hall into daylight is levelled where frames overlap, not made
// one exposure. A frame that shares no voxel keeps 1.
std::vector<std::array<float, 3>> solveGains(
  const std::vector<ColourObs> & obs, size_t frames, size_t voxels);

class Colorizer
{
public:
  // Throws std::runtime_error for a camera foldAngle() refuses.
  explicit Colorizer(const CameraRecord & camera);

  // The pixels that do not show the scene: a fisheye's barrel round its image
  // circle, the robot's own body in view. Both move with the camera, so they
  // are what hardly changes from one keyframe's frame to the next one's (each
  // pair is two such frames; a spread of the map's is enough); sample() then
  // refuses them. Returns the share of the frame masked; 0 when nothing is,
  // the pairs are too few to tell, or the robot hardly moved in them.
  double findStillMask(
    const std::vector<std::pair<std::filesystem::path, std::filesystem::path>> & pairs);

  // The frame the next sample() calls read. False, and none loaded, when the
  // file is missing, is not an image, or is not the camera's size.
  bool load(const std::filesystem::path & image);

  // The colour (r, g, b) of a point in the keyframe's body frame; false when
  // the loaded frame does not show it.
  bool sample(const Eigen::Vector3d & body, std::array<uint8_t, 3> & rgb) const;

private:
  CameraRecord camera_;
  double max_angle_;
  cv::Mat still_;  // CV_8U, nonzero = not the scene; empty = the whole frame
  Eigen::Isometry3d camera_from_body_;
  cv::Mat image_;  // BGR
};

}  // namespace syncai_mapping::dynamic_removal

#endif  // SYNCAI_MAPPING__DYNAMIC_REMOVAL__COLORIZE_HPP_
