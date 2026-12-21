#include "syncai_mapping/pgos/keyframe_images.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <stdexcept>
#include <system_error>

#include "nlohmann/json.hpp"

namespace syncai_mapping
{

namespace
{

template <typename A, typename B>
bool near(const A & a, const B & b)
{
  if (a.size() != b.size()) return false;
  for (size_t i = 0; i < a.size(); i++) {
    if (std::abs(a[i] - b[i]) > 1e-9) return false;
  }
  return true;
}

// A JSON array of exactly `n` numbers (any length for n == 0) into `out`.
template <typename Out>
bool numbers(const nlohmann::json & doc, const char * key, size_t n, Out & out)
{
  if (!doc.contains(key) || !doc[key].is_array()) return false;
  const nlohmann::json & a = doc[key];
  if (n != 0 && a.size() != n) return false;
  std::vector<double> values;
  for (const nlohmann::json & v : a) {
    if (!v.is_number()) return false;
    values.push_back(v.get<double>());
  }
  if constexpr (std::is_same_v<Out, std::vector<double>>) {
    out = std::move(values);
  } else {
    std::copy(values.begin(), values.end(), out.begin());
  }
  return true;
}

}  // namespace

const char * cameraDifference(const CameraRecord & a, const CameraRecord & b)
{
  if (a.model != b.model) return "another distortion model";
  if (a.width != b.width || a.height != b.height) return "another image size";
  if (!near(a.k, b.k) || !near(a.d, b.d)) return "another calibration (k / d)";
  if (!near(a.xyz, b.xyz) || !near(a.quat_xyzw, b.quat_xyzw)) return "another camera mount";
  return nullptr;
}

std::string imageName(size_t i)
{
  return std::to_string(i) + ".jpg";
}

void writeImagesJson(
  const std::filesystem::path & dir, const CameraRecord & camera,
  const std::map<size_t, double> & frame_dt)
{
  nlohmann::ordered_json cam;
  cam["model"] = camera.model;
  cam["width"] = camera.width;
  cam["height"] = camera.height;
  cam["k"] = camera.k;
  cam["d"] = camera.d;
  cam["t_body_camera"]["xyz"] = camera.xyz;
  cam["t_body_camera"]["quat_xyzw"] = camera.quat_xyzw;

  nlohmann::ordered_json frames = nlohmann::ordered_json::object();
  for (const auto & [i, dt] : frame_dt) frames[std::to_string(i)]["dt"] = dt;

  nlohmann::ordered_json doc;
  doc["version"] = 1;
  doc["camera"] = cam;
  doc["latency"] = camera.latency;
  doc["frames"] = frames;

  const std::filesystem::path path = dir / kImagesFile;
  const std::filesystem::path tmp = path.string() + ".tmp";
  std::error_code ec;
  {
    std::ofstream out(tmp, std::ios::trunc);
    out << doc.dump(1) << "\n";
    out.close();
    if (!out) {
      std::filesystem::remove(tmp, ec);
      throw std::runtime_error("write failed: " + tmp.string());
    }
  }
  std::filesystem::rename(tmp, path, ec);
  if (ec) {
    const std::string why = ec.message();
    std::filesystem::remove(tmp, ec);
    throw std::runtime_error("cannot rename " + tmp.string() + ": " + why);
  }
}

bool readImagesJson(
  const std::filesystem::path & path, size_t total, CameraRecord & camera,
  std::map<size_t, double> & frame_dt, std::string & why)
{
  std::ifstream in(path);
  if (!in) {
    why = "cannot open it";
    return false;
  }
  const nlohmann::json doc = nlohmann::json::parse(in, nullptr, false);
  if (doc.is_discarded() || !doc.is_object()) {
    why = "not a JSON object";
    return false;
  }
  if (!doc.contains("version") || !doc["version"].is_number_integer() || doc["version"] != 1) {
    why = "not version 1";
    return false;
  }
  if (!doc.contains("camera") || !doc["camera"].is_object()) {
    why = "no camera";
    return false;
  }
  const nlohmann::json & cam = doc["camera"];
  CameraRecord c;
  if (
    !cam.contains("model") || !cam["model"].is_string() || !cam.contains("width") ||
    !cam["width"].is_number_integer() || !cam.contains("height") ||
    !cam["height"].is_number_integer() || !numbers(cam, "k", 9, c.k) ||
    !numbers(cam, "d", 0, c.d) || !cam.contains("t_body_camera") ||
    !cam["t_body_camera"].is_object() || !numbers(cam["t_body_camera"], "xyz", 3, c.xyz) ||
    !numbers(cam["t_body_camera"], "quat_xyzw", 4, c.quat_xyzw)) {
    why = "a camera without model / width / height / k / d / t_body_camera";
    return false;
  }
  c.model = cam["model"].get<std::string>();
  c.width = cam["width"].get<int>();
  c.height = cam["height"].get<int>();
  if (c.width <= 0 || c.height <= 0) {
    why = "a camera of no size";
    return false;
  }
  if (doc.contains("latency") && doc["latency"].is_number()) c.latency = doc["latency"];

  if (!doc.contains("frames") || !doc["frames"].is_object()) {
    why = "no frames";
    return false;
  }
  std::map<size_t, double> frames;
  for (const auto & [key, value] : doc["frames"].items()) {
    size_t used = 0;
    unsigned long long index = 0;
    try {
      index = std::stoull(key, &used);
    } catch (const std::exception &) {
      used = 0;
    }
    if (used == 0 || used != key.size() || index >= total) {
      why = "frame '" + key + "' is not one of the " + std::to_string(total) + " keyframes";
      return false;
    }
    if (!value.is_object() || !value.contains("dt") || !value["dt"].is_number()) {
      why = "frame '" + key + "' has no dt";
      return false;
    }
    frames[static_cast<size_t>(index)] = value["dt"].get<double>();
  }
  camera = std::move(c);
  frame_dt = std::move(frames);
  return true;
}

std::optional<size_t> pickFrame(const std::vector<double> & stamps, double want, double max_dt)
{
  if (stamps.empty()) return std::nullopt;
  const auto after = std::lower_bound(stamps.begin(), stamps.end(), want);
  size_t best = static_cast<size_t>(after - stamps.begin());
  if (after == stamps.end() || (after != stamps.begin() && want - *(after - 1) <= *after - want)) {
    --best;
  }
  if (std::abs(stamps[best] - want) > max_dt) return std::nullopt;
  return best;
}

}  // namespace syncai_mapping
