// images.json beside poses.txt (the camera frames kept with the keyframes), and the choice of
// the frame a keyframe takes.
#include <gtest/gtest.h>
#include <unistd.h>

#include <filesystem>
#include <fstream>
#include <map>
#include <string>

#include "syncai_mapping/pgos/keyframe_images.h"

using namespace syncai_mapping;  // the pgos types, unqualified as the tests write them

namespace
{
namespace fs = std::filesystem;

CameraRecord fisheye()
{
  CameraRecord c;
  c.model = "equidistant";
  c.width = 1280;
  c.height = 720;
  c.k = {500.0, 0.0, 640.0, 0.0, 501.0, 360.0, 0.0, 0.0, 1.0};
  c.d = {-0.01, 0.002, -0.0003, 0.00004};
  c.xyz = {0.073, -0.023, -0.002};
  c.quat_xyzw = {-0.5, 0.5, -0.5, 0.5};
  c.latency = 0.03;
  return c;
}

TEST(KeyframeImages, AKeyframeTakesTheNearestFrameWithinTheLimit)
{
  const std::vector<double> stamps = {10.00, 10.033, 10.066, 10.10};
  EXPECT_EQ(pickFrame(stamps, 10.04, 0.05), 1u);
  EXPECT_EQ(pickFrame(stamps, 10.06, 0.05), 2u);
  // Before the first and after the last, within the limit and beyond it.
  EXPECT_EQ(pickFrame(stamps, 9.97, 0.05), 0u);
  EXPECT_EQ(pickFrame(stamps, 10.14, 0.05), 3u);
  EXPECT_FALSE(pickFrame(stamps, 9.90, 0.05));
  EXPECT_FALSE(pickFrame(stamps, 10.20, 0.05));
  // A gap in the stream: the keyframe in it has no frame.
  EXPECT_FALSE(pickFrame({10.0, 11.0}, 10.5, 0.05));
  EXPECT_FALSE(pickFrame({}, 10.0, 0.05));
}

TEST(KeyframeImages, TheDocumentReadsBackAsWritten)
{
  const fs::path dir = fs::temp_directory_path() / ("test_images_" + std::to_string(getpid()));
  fs::remove_all(dir);
  fs::create_directories(dir);

  const CameraRecord written = fisheye();
  writeImagesJson(dir, written, {{0, -0.004}, {3, 0.011}});
  CameraRecord camera;
  std::map<size_t, double> frames;
  std::string why;
  ASSERT_TRUE(readImagesJson(dir / kImagesFile, 4, camera, frames, why)) << why;
  EXPECT_EQ(cameraDifference(camera, written), nullptr);
  EXPECT_DOUBLE_EQ(camera.latency, 0.03);
  EXPECT_EQ(frames, (std::map<size_t, double>{{0, -0.004}, {3, 0.011}}));

  // A frame of a keyframe poses.txt does not have: the file is of another save.
  EXPECT_FALSE(readImagesJson(dir / kImagesFile, 3, camera, frames, why));
  EXPECT_NE(why.find("'3'"), std::string::npos) << why;
  EXPECT_EQ(frames.size(), 2u);  // untouched

  std::ofstream(dir / kImagesFile) << "{\"version\": 1, \"frames\": {}}";
  EXPECT_FALSE(readImagesJson(dir / kImagesFile, 4, camera, frames, why));
  std::ofstream(dir / kImagesFile) << "not json";
  EXPECT_FALSE(readImagesJson(dir / kImagesFile, 4, camera, frames, why));
  EXPECT_FALSE(readImagesJson(dir / "missing.json", 4, camera, frames, why));
  fs::remove_all(dir);
}

TEST(KeyframeImages, AnotherLensOrMountIsAnotherCamera)
{
  const CameraRecord a = fisheye();
  CameraRecord b = a;
  b.latency = 0.09;  // each frame's dt carries it already
  EXPECT_EQ(cameraDifference(a, b), nullptr);
  b.k[0] += 1.0;
  EXPECT_NE(cameraDifference(a, b), nullptr);
  b = a;
  b.xyz[2] += 0.01;
  EXPECT_NE(cameraDifference(a, b), nullptr);
  b = a;
  b.model = "plumb_bob";
  EXPECT_NE(cameraDifference(a, b), nullptr);
}

}  // namespace
