#include "syncai_mapping/dynamic_removal/colorize.hpp"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iterator>
#include <stdexcept>
#include <vector>

namespace syncai_mapping::dynamic_removal
{

namespace
{

constexpr double kMinDepth = 0.1;  // m in front of the camera

bool isFisheye(const CameraRecord & c)
{
  return c.model == "equidistant";
}

bool isPinhole(const CameraRecord & c)
{
  return c.model == "plumb_bob" || c.model == "rational_polynomial";
}

double coeff(const CameraRecord & c, size_t i)
{
  return i < c.d.size() ? c.d[i] : 0.0;
}

// The radial scale of the pinhole models at r2 = x'^2 + y'^2 (OpenCV's order:
// k1 k2 p1 p2 k3 k4 k5 k6).
double pinholeRadial(const CameraRecord & c, double r2)
{
  return (1.0 + r2 * (coeff(c, 0) + r2 * (coeff(c, 1) + r2 * coeff(c, 4)))) /
         (1.0 + r2 * (coeff(c, 5) + r2 * (coeff(c, 6) + r2 * coeff(c, 7))));
}

// The distorted angle of the fisheye model (OpenCV's, Kannala-Brandt).
double fisheyeAngle(const CameraRecord & c, double theta)
{
  const double t2 = theta * theta;
  return theta *
         (1.0 + t2 * (coeff(c, 0) + t2 * (coeff(c, 1) + t2 * (coeff(c, 2) + t2 * coeff(c, 3)))));
}

// How far from the principal point (in focal lengths) a ray `theta` off the
// axis lands.
double imageRadius(const CameraRecord & c, double theta)
{
  if (isFisheye(c)) return fisheyeAngle(c, theta);
  const double r = std::tan(theta);
  return r * pinholeRadial(c, r * r);
}

}  // namespace

double foldAngle(const CameraRecord & camera)
{
  if (!isFisheye(camera) && !isPinhole(camera)) {
    throw std::runtime_error(
      "camera model '" + camera.model +
      "' cannot be projected (equidistant, plumb_bob and rational_polynomial can)");
  }
  // Where the image radius stops growing with the angle, in 0.1 deg steps.
  // Short of 90 deg: a pinhole's tangent ends there, and so does kMinDepth.
  const double step = M_PI / 1800.0;
  double angle = 0.0, radius = 0.0;
  while (angle + step < M_PI / 2.0) {
    const double next = imageRadius(camera, angle + step);
    if (!(next > radius)) break;
    angle += step;
    radius = next;
  }
  return angle;
}

bool projectPoint(
  const CameraRecord & camera, double max_angle, const Eigen::Vector3d & p, double & u, double & v)
{
  if (!(p.z() > kMinDepth)) return false;
  const double a = p.x() / p.z(), b = p.y() / p.z();
  const double r = std::hypot(a, b);
  if (std::atan(r) > max_angle) return false;
  double x, y;
  if (isFisheye(camera)) {
    const double scale = r > 1e-9 ? fisheyeAngle(camera, std::atan(r)) / r : 1.0;
    x = a * scale;
    y = b * scale;
  } else {
    const double r2 = r * r, radial = pinholeRadial(camera, r2);
    const double p1 = coeff(camera, 2), p2 = coeff(camera, 3);
    x = a * radial + 2.0 * p1 * a * b + p2 * (r2 + 2.0 * a * a);
    y = b * radial + p1 * (r2 + 2.0 * b * b) + 2.0 * p2 * a * b;
  }
  u = camera.k[0] * x + camera.k[2];
  v = camera.k[4] * y + camera.k[5];
  return true;
}

Colorizer::Colorizer(const CameraRecord & camera) : camera_(camera), max_angle_(foldAngle(camera))
{
  const auto & q = camera.quat_xyzw;
  const Eigen::Quaterniond rotation(q[3], q[0], q[1], q[2]);
  if (!(rotation.norm() > 1e-6)) throw std::runtime_error("the camera's mount has no rotation");
  Eigen::Isometry3d body_from_camera = Eigen::Isometry3d::Identity();
  body_from_camera.linear() = rotation.normalized().toRotationMatrix();
  body_from_camera.translation() = Eigen::Vector3d(camera.xyz[0], camera.xyz[1], camera.xyz[2]);
  camera_from_body_ = body_from_camera.inverse();
}

namespace
{

// A frame file decoded; empty when it is missing or not an image.
cv::Mat decode(const std::filesystem::path & path, int flags)
{
  std::ifstream in(path, std::ios::binary);
  const std::vector<uint8_t> bytes{std::istreambuf_iterator<char>(in), {}};
  if (bytes.empty()) return {};
  try {
    return cv::imdecode(bytes, flags);
  } catch (const cv::Exception &) {
    return {};
  }
}

// What moves with the camera, over the frames: a pixel whose brightness
// spreads less than kStill (standard deviation, of 255) -- the robot's own body
// (1-6 on m20_103; the shiny floor before it 18-24, which a looser bound took)
// -- or one darker than kDark in most frames -- the lens barrel, whose edge
// flares too much for the spread. The mask grows kEdge px over its soft edge.
constexpr double kStill = 12.0;
constexpr int kDark = 40;  // of 255
constexpr int kEdge = 20;  // px
// Fewer frames than this say too little: one wall in all of them would be masked.
constexpr size_t kMinMaskFrames = 8;
// More of the frame than this still means a robot that hardly moved, not a
// barrel: no mask then.
constexpr double kMaxMasked = 0.5;

}  // namespace

double Colorizer::findStillMask(const std::vector<std::filesystem::path> & frames)
{
  still_.release();
  cv::Mat sum, squares, dark;
  size_t read = 0;
  for (const auto & path : frames) {
    const cv::Mat grey = decode(path, cv::IMREAD_GRAYSCALE);
    if (grey.cols != camera_.width || grey.rows != camera_.height) continue;
    if (sum.empty()) {
      sum = cv::Mat::zeros(grey.size(), CV_64F);
      squares = cv::Mat::zeros(grey.size(), CV_64F);
      dark = cv::Mat::zeros(grey.size(), CV_64F);
    }
    cv::accumulate(grey, sum);
    cv::accumulateSquare(grey, squares);
    cv::accumulate(grey < kDark, dark);  // 255 a frame
    ++read;
  }
  if (read < kMinMaskFrames) return 0.0;

  const double n = static_cast<double>(read);
  const cv::Mat mean = sum / n;
  const cv::Mat variance = squares / n - mean.mul(mean);
  cv::Mat still = (variance < kStill * kStill) | (dark > 255.0 * n / 2.0);  // 255 = masked
  cv::dilate(
    still, still,
    cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(2 * kEdge + 1, 2 * kEdge + 1)));
  const double masked = static_cast<double>(cv::countNonZero(still)) / still.total();
  if (masked > kMaxMasked) return 0.0;
  still_ = still;
  return masked;
}

bool Colorizer::load(const std::filesystem::path & image)
{
  image_ = decode(image, cv::IMREAD_COLOR);
  // Another size is another camera than images.json's: its pixels mean nothing here.
  if (image_.cols != camera_.width || image_.rows != camera_.height) image_.release();
  return !image_.empty();
}

bool Colorizer::sample(const Eigen::Vector3d & body, std::array<uint8_t, 3> & rgb) const
{
  if (image_.empty()) return false;
  double u, v;
  if (!projectPoint(camera_, max_angle_, camera_from_body_ * body, u, v)) return false;
  const int col = static_cast<int>(std::lround(u)), row = static_cast<int>(std::lround(v));
  if (col < 0 || row < 0 || col >= image_.cols || row >= image_.rows) return false;
  if (!still_.empty() && still_.at<uint8_t>(row, col)) return false;
  const cv::Vec3b & bgr = image_.at<cv::Vec3b>(row, col);
  rgb = {bgr[2], bgr[1], bgr[0]};
  return true;
}

}  // namespace syncai_mapping::dynamic_removal
