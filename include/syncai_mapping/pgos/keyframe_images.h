#pragma once
#include <array>
#include <cstddef>
#include <filesystem>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace syncai_mapping
{

/**
 * images/ + images.json: the camera frame taken with each keyframe and the camera it came from,
 * beside poses.txt. writeKeyframes (map_writer.h) writes them, resume_mapping reads them back,
 * and clean_map colours map_rgb.pcd from them. In the `map_sessions` library for the reason
 * sessions.h gives: both sides of a save read it.
 *
 *   {"version": 1,
 *    "camera": {"model": "equidistant", "width": 1280, "height": 720, "k": [9 numbers],
 *               "d": [...], "t_body_camera": {"xyz": [3], "quat_xyzw": [4]}},
 *    "latency": 0.0,
 *    "frames": {"0": {"dt": -0.004}, "3": {"dt": 0.011}}}
 *
 * A keyframe without a frame has no entry and no file. No name and no path in it, like everything
 * else in a map directory.
 */
inline constexpr char kImagesFile[] = "images.json";
inline constexpr char kImagesDir[] = "images";

struct CameraRecord
{
  // sensor_msgs/CameraInfo's distortion_model, k (row-major 3x3) and d, of the raw image.
  std::string model;
  int width = 0;
  int height = 0;
  std::array<double, 9> k{};
  std::vector<double> d;
  // The camera's optical frame in the keyframes' body frame, as TF had it at the save.
  std::array<double, 3> xyz{};
  std::array<double, 4> quat_xyzw{0.0, 0.0, 0.0, 1.0};
  // Seconds taken off a frame's stamp to get its exposure time; already in every dt.
  double latency = 0.0;
};

// What keeps frames taken with `a` out of a map of `b`'s frames (the lens or the mount differs),
// in a few words; nullptr when nothing does. The latency is not compared, since each frame's dt
// already carries its own.
const char * cameraDifference(const CameraRecord & a, const CameraRecord & b);

// "<i>.jpg": keyframe i's frame under images/.
std::string imageName(size_t i);

/**
 * Writes `dir`/images.json through a .tmp + rename. `frame_dt`: keyframe index -> the frame's
 * exposure time minus the keyframe's time (s). Throws std::runtime_error when the write fails.
 */
void writeImagesJson(
  const std::filesystem::path & dir, const CameraRecord & camera,
  const std::map<size_t, double> & frame_dt);

/**
 * images.json at `path` for a poses.txt of `total` rows. False, with `why` and the outputs
 * untouched, for a document that is not one of ours or names a keyframe poses.txt does not have:
 * every reader then takes the map as one without colour.
 */
bool readImagesJson(
  const std::filesystem::path & path, size_t total, CameraRecord & camera,
  std::map<size_t, double> & frame_dt, std::string & why);

// The index of the stamp nearest `want` in `stamps` (ascending), when it is within max_dt of it.
std::optional<size_t> pickFrame(const std::vector<double> & stamps, double want, double max_dt);

}  // namespace syncai_mapping
