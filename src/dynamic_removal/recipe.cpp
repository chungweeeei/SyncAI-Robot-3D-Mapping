#include "syncai_mapping/dynamic_removal/recipe.hpp"

#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <ctime>
#include <fstream>
#include <stdexcept>
#include <system_error>
#include <type_traits>
#include <variant>

#include "nlohmann/json.hpp"

namespace syncai_mapping::dynamic_removal::recipe
{

namespace
{

// ordered_json: fields come out in the order the header documents.
using Json = nlohmann::ordered_json;

Json head(const char * status, const std::string & started_at)
{
  Json j;
  j["status"] = status;
  j["started_at"] = started_at;
  return j;
}

Json paramsJson(const Params & p)
{
  Json j;
  for (const ParamField & f : kParamFields) {
    std::visit([&](auto member) { j[f.key] = p.*member; }, f.member);
  }
  return j;
}

// One line. `replace`, not `strict`: OS / library error text may not be valid
// UTF-8, and a status write must not throw over it.
std::string dump(const Json & j)
{
  return j.dump(-1, ' ', false, Json::error_handler_t::replace);
}

}  // namespace

std::string isoUtcNow()
{
  const std::time_t now = std::time(nullptr);
  std::tm tm{};
  gmtime_r(&now, &tm);
  char buf[32];
  std::strftime(buf, sizeof(buf), "%Y-%m-%dT%H:%M:%SZ", &tm);
  return buf;
}

double overallFraction(const std::string & stage, size_t done, size_t total)
{
  // Each stage's share of the clean's time, in the order clean() runs them.
  // Timed on one site (3026 keyframes, with the tree, 308 s on a dev
  // machine: hits 3 s, misses 220 s, tree 11 s, map 74 s, write 1 s). The
  // misses pass ray-casts every scan and feeds the tree, which is why it is
  // most of it; without the tree it is a smaller share and the bar only
  // runs unevenly, never back.
  struct Share
  {
    const char * stage;
    double weight;
  };
  static constexpr Share kShares[] = {
    {"hits", 0.01}, {"misses", 0.71}, {"tree", 0.04}, {"map", 0.23}, {"write", 0.01}};
  double before = 0.0;
  for (const Share & s : kShares) {
    if (stage == s.stage) {
      // A stage with nothing to count (total 0) stands at its start.
      const double within =
        total == 0 ? 0.0 : static_cast<double>(std::min(done, total)) / static_cast<double>(total);
      return before + s.weight * within;
    }
    before += s.weight;
  }
  return -1.0;
}

std::string converting(const Params & params, const std::string & started_at)
{
  Json j = head("converting", started_at);
  j["params"] = paramsJson(params);
  return dump(j);
}

std::string converting(
  const Params & params, const std::string & started_at, const std::string & stage, double fraction)
{
  Json j = head("converting", started_at);
  Json & pj = j["progress"];
  pj["stage"] = stage;
  // Three places: a percent is all that is read of it.
  pj["fraction"] = std::round(std::clamp(fraction, 0.0, 1.0) * 1000.0) / 1000.0;
  j["params"] = paramsJson(params);
  return dump(j);
}

std::string ok(
  const Params & params, const std::string & started_at, const std::string & finished_at,
  const Measurements & m)
{
  Json j = head("ok", started_at);
  j["finished_at"] = finished_at;
  j["params"] = paramsJson(params);
  Json & mj = j["measurements"];
  mj["keyframes"] = m.keyframes;
  mj["skipped_patches"] = m.skipped_patches;
  mj["points"] = m.points;
  mj["clipped_rays"] = m.clipped_rays;
  mj["sessions"] = m.sessions;
  if (!m.sessions_warning.empty()) mj["sessions_warning"] = m.sessions_warning;
  mj["dynamic_voxels"] = m.dynamic_voxels;
  mj["session_kept_voxels"] = m.session_kept_voxels;
  mj["track_cleared_voxels"] = m.track_cleared_voxels;
  mj["sparse_voxels"] = m.sparse_voxels;
  mj["map_points_removed"] = m.map_points_removed;
  mj["map_points_kept"] = m.map_points_kept;
  mj["octomap_written"] = m.octomap_written;
  mj["octomap_leaves"] = m.octomap_leaves;
  mj["octomap_occupied_leaves"] = m.octomap_occupied_leaves;
  mj["octomap_free_leaves"] = m.octomap_free_leaves;
  mj["octomap_unknown_voxels"] = m.octomap_unknown_voxels;
  mj["octomap_floor_restored"] = m.octomap_floor_restored;
  mj["octomap_floor_filled"] = m.octomap_floor_filled;
  if (!m.octomap_error.empty()) mj["octomap_error"] = m.octomap_error;
  mj["elapsed_s"] = m.elapsed_s;
  return dump(j);
}

std::string failed(
  const Params & params, const std::string & started_at, const std::string & finished_at,
  const std::string & error)
{
  std::string line = error;
  for (char & c : line) {
    if (c == '\n' || c == '\r') c = ' ';
  }
  Json j = head("failed", started_at);
  j["finished_at"] = finished_at;
  j["params"] = paramsJson(params);
  j["error"] = line;
  return dump(j);
}

bool readParams(const std::filesystem::path & dir, Params & params, std::string & why)
{
  std::ifstream in(dir / kSidecarFile);
  if (!in) {
    why = std::string("no ") + kSidecarFile;
    return false;
  }
  const nlohmann::json doc = nlohmann::json::parse(in, nullptr, false);
  if (doc.is_discarded() || !doc.is_object()) {
    why = std::string(kSidecarFile) + " is not a JSON object";
    return false;
  }
  const auto it = doc.find("params");
  if (it == doc.end() || !it->is_object()) {
    why = std::string(kSidecarFile) + " has no params";
    return false;
  }
  // Into a copy, so a document that turns out wrong half way changes nothing.
  Params read = params;
  for (const ParamField & f : kParamFields) {
    const auto v = it->find(f.key);
    if (v == it->end()) continue;
    const bool ok = std::visit(
      [&](auto member) {
        using T = std::decay_t<decltype(read.*member)>;
        if constexpr (std::is_same_v<T, bool>) {
          if (!v->is_boolean()) return false;
        } else if constexpr (std::is_same_v<T, int>) {
          if (!v->is_number_integer()) return false;
        } else {
          // null is how a NaN was written: a field unset when the document was.
          if (v->is_null()) return true;
          if (!v->is_number()) return false;
        }
        read.*member = v->template get<T>();
        return true;
      },
      f.member);
    if (!ok) {
      why = std::string(kSidecarFile) + ": params." + f.key + " has the wrong type";
      return false;
    }
  }
  params = read;
  return true;
}

void writeAtomic(const std::filesystem::path & dir, const std::string & json)
{
  const std::filesystem::path final_path = dir / kSidecarFile;
  // Per-process .tmp: pgo_node and its clean both write this file, and a
  // shared .tmp would be renamed away under the other writer (ENOENT).
  const std::filesystem::path tmp_path =
    dir / (std::string(kSidecarFile) + "." + std::to_string(getpid()) + ".tmp");
  {
    std::ofstream f(tmp_path, std::ios::trunc);
    f << json << "\n";
    f.close();
    if (!f) {
      std::error_code ec;
      std::filesystem::remove(tmp_path, ec);
      throw std::runtime_error(std::string("cannot write ") + kSidecarFile);
    }
  }
  std::error_code ec;
  std::filesystem::rename(tmp_path, final_path, ec);
  if (ec) {
    std::error_code rm_ec;
    std::filesystem::remove(tmp_path, rm_ec);
    throw std::runtime_error(std::string("cannot rename ") + kSidecarFile + ": " + ec.message());
  }
}

}  // namespace syncai_mapping::dynamic_removal::recipe
