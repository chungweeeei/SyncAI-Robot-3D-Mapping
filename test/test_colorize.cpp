// The camera models clean_map colours a map through: where a point lands in the picture, and
// the angle past which a fisheye's polynomial would put a point from outside the picture in it.
#include <gtest/gtest.h>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <unistd.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "syncai_mapping/dynamic_removal/colorize.hpp"

using namespace syncai_mapping;  // the pgos types, unqualified as the tests write them
namespace dr = syncai_mapping::dynamic_removal;
namespace fs = std::filesystem;

namespace
{

CameraRecord camera(const std::string & model, std::vector<double> d)
{
  CameraRecord c;
  c.model = model;
  c.width = 1280;
  c.height = 720;
  c.k = {500.0, 0.0, 640.0, 0.0, 400.0, 360.0, 0.0, 0.0, 1.0};
  c.d = std::move(d);
  return c;
}

TEST(Colorize, AFisheyeMapsTheAngleAndAPinholeItsTangent)
{
  const double theta = 0.5;
  const Eigen::Vector3d right(std::sin(theta), 0.0, std::cos(theta));
  const Eigen::Vector3d down(0.0, std::sin(theta), std::cos(theta));
  double u, v;

  const CameraRecord fisheye = camera("equidistant", {0.0, 0.0, 0.0, 0.0});
  ASSERT_TRUE(dr::projectPoint(fisheye, M_PI / 2, 3.0 * right, u, v));
  EXPECT_NEAR(u, 640.0 + 500.0 * theta, 1e-9);
  EXPECT_NEAR(v, 360.0, 1e-9);
  ASSERT_TRUE(dr::projectPoint(fisheye, M_PI / 2, 3.0 * down, u, v));
  EXPECT_NEAR(v, 360.0 + 400.0 * theta, 1e-9);
  // OpenCV's polynomial: theta (1 + k1 theta^2 + k2 theta^4 + ...).
  const CameraRecord bent = camera("equidistant", {0.1, -0.02, 0.0, 0.0});
  ASSERT_TRUE(dr::projectPoint(bent, M_PI / 2, right, u, v));
  EXPECT_NEAR(u, 640.0 + 500.0 * theta * (1.0 + 0.1 * 0.25 - 0.02 * 0.0625), 1e-9);

  const CameraRecord pinhole = camera("plumb_bob", {0.0, 0.0, 0.0, 0.0, 0.0});
  ASSERT_TRUE(dr::projectPoint(pinhole, M_PI / 2, right, u, v));
  EXPECT_NEAR(u, 640.0 + 500.0 * std::tan(theta), 1e-9);

  // On the axis, behind the camera, and nearer than the 0.1 m in front of it.
  ASSERT_TRUE(dr::projectPoint(fisheye, M_PI / 2, Eigen::Vector3d(0, 0, 2), u, v));
  EXPECT_NEAR(u, 640.0, 1e-9);
  EXPECT_FALSE(dr::projectPoint(fisheye, M_PI / 2, Eigen::Vector3d(0.1, 0, -2), u, v));
  EXPECT_FALSE(dr::projectPoint(fisheye, M_PI / 2, Eigen::Vector3d(0.1, 0, 0.05), u, v));
}

TEST(Colorize, PastTheFoldAPointIsNotInThePicture)
{
  // theta - 0.5 theta^3 turns back at theta = sqrt(2 / 3): a ray at 1.2 rad would land where one
  // at ~0.34 rad does, well inside the picture.
  const CameraRecord folding = camera("equidistant", {-0.5, 0.0, 0.0, 0.0});
  const double fold = dr::foldAngle(folding);
  EXPECT_NEAR(fold, std::sqrt(2.0 / 3.0), 0.004);
  double u, v;
  EXPECT_TRUE(dr::projectPoint(folding, fold, Eigen::Vector3d(std::tan(0.7), 0, 1), u, v));
  EXPECT_FALSE(dr::projectPoint(folding, fold, Eigen::Vector3d(std::tan(1.2), 0, 1), u, v));

  // A model that never folds is good to the side of the camera, and no further.
  EXPECT_NEAR(dr::foldAngle(camera("equidistant", {0.0, 0.0, 0.0, 0.0})), M_PI / 2, 0.004);
  EXPECT_NEAR(dr::foldAngle(camera("plumb_bob", {})), M_PI / 2, 0.004);
  // Barrel distortion strong enough to fold a pinhole: r (1 - 0.3 r^2) peaks at r = 1.054.
  EXPECT_NEAR(dr::foldAngle(camera("plumb_bob", {-0.3})), std::atan(std::sqrt(1.0 / 0.9)), 0.004);

  EXPECT_THROW(dr::foldAngle(camera("unified", {})), std::runtime_error);
  EXPECT_THROW(dr::Colorizer(camera("unified", {})), std::runtime_error);
}

// What moves with the camera colours nothing: a fisheye's black corners, and the robot's own body
// in view -- grey, brighter than the barrel, at the bottom of every frame (the M20's front camera).
TEST(Colorize, WhatMovesWithTheCameraColoursNothing)
{
  const fs::path dir = fs::temp_directory_path() / ("test_colorize_" + std::to_string(getpid()));
  fs::remove_all(dir);
  fs::create_directories(dir);
  CameraRecord c = camera("equidistant", {0.0, 0.0, 0.0, 0.0});
  c.quat_xyzw = {-0.5, 0.5, -0.5, 0.5};  // optical frame on a body looking along x
  std::vector<fs::path> frames;
  for (int i = 0; i < 10; ++i) {
    // The scene changes from frame to frame, and is dark in places; barrel and body do not.
    cv::Mat picture(c.height, c.width, CV_8UC3, cv::Scalar(0, 0, 0));
    cv::circle(picture, cv::Point(640, 360), 600, cv::Scalar::all(120 + 12 * i), cv::FILLED);
    cv::rectangle(picture, cv::Rect(100 * i, 200, 150, 300), cv::Scalar(5, 5, 5), cv::FILLED);
    // The body is lit as the scene is: over the run its brightness spreads, frame to frame not.
    const cv::Scalar body = cv::Scalar::all(60 + 20 * (i / 5));
    cv::rectangle(picture, cv::Rect(500, 640, 300, 80), body, cv::FILLED);
    std::vector<uint8_t> jpeg;
    ASSERT_TRUE(cv::imencode(".jpg", picture, jpeg));
    frames.push_back(dir / (std::to_string(i) + ".jpg"));
    std::ofstream(frames.back(), std::ios::binary)
      .write(reinterpret_cast<const char *>(jpeg.data()), static_cast<std::streamsize>(jpeg.size()));
  }

  dr::Colorizer colour(c);
  ASSERT_TRUE(colour.load(frames[9]));
  // The body-frame point (x forward, y left, z up) 3 m out that the camera puts at a pixel.
  auto at = [&c](double u, double v) {
    const double x = (u - c.k[2]) / c.k[0], y = (v - c.k[5]) / c.k[4], theta = std::hypot(x, y);
    const Eigen::Vector3d ray(std::sin(theta) * x / theta, std::sin(theta) * y / theta, std::cos(theta));
    return Eigen::Vector3d(3.0 * ray.z(), -3.0 * ray.x(), -3.0 * ray.y());
  };
  const Eigen::Vector3d centre = at(650, 365), corner = at(40, 30), inside = at(300, 200),
                        body = at(650, 690), above_body = at(650, 580);
  std::array<uint8_t, 3> rgb;
  EXPECT_TRUE(colour.sample(corner, rgb));  // before the mask is known: the barrel's black
  EXPECT_LT(rgb[0], 30);

  // Too few pairs to tell.
  EXPECT_EQ(colour.findStillMask({{frames[0], frames[1]}}), 0.0);
  // The same frame over and over: a robot that never moved, not a barrel.
  EXPECT_EQ(colour.findStillMask({10, {frames[0], frames[0]}}), 0.0);
  std::vector<std::pair<fs::path, fs::path>> pairs;
  for (size_t i = 0; i + 1 < frames.size(); ++i) pairs.emplace_back(frames[i], frames[i + 1]);
  const double masked = colour.findStillMask(pairs);
  EXPECT_GT(masked, 0.1);
  EXPECT_LT(masked, 0.4);
  EXPECT_FALSE(colour.sample(corner, rgb));
  EXPECT_FALSE(colour.sample(body, rgb));
  EXPECT_TRUE(colour.sample(above_body, rgb));
  EXPECT_TRUE(colour.sample(inside, rgb));
  EXPECT_GT(rgb[0], 100);
  EXPECT_TRUE(colour.sample(centre, rgb));
  fs::remove_all(dir);
}

}  // namespace
