#include "syncai_mapping/map_cloud_handoff.hpp"

#include <pcl/exceptions.h>
#include <pcl/io/pcd_io.h>

#include <algorithm>
#include <stdexcept>
#include <system_error>
#include <utility>

#include "nlohmann/json.hpp"

namespace syncai_mapping
{

namespace
{
constexpr char kCloudPrefix[] = "map_cloud_";
constexpr char kPriorPrefix[] = "map_cloud_prior_";
}  // namespace

bool MapCloudHandoff::setup(const std::string & dir, std::string & error)
{
  m_dir = dir;
  std::error_code ec;
  std::filesystem::create_directories(m_dir, ec);
  m_ok = !ec;
  if (ec) error = ec.message();
  return m_ok;
}

std::filesystem::path MapCloudHandoff::cloudPath(uint64_t seq) const
{
  return std::filesystem::path(m_dir) / (kCloudPrefix + std::to_string(seq) + ".pcd");
}

std::filesystem::path MapCloudHandoff::priorPath(uint64_t seq) const
{
  return std::filesystem::path(m_dir) / (kPriorPrefix + std::to_string(seq) + ".pcd");
}

bool MapCloudHandoff::isMapCloudFile(const std::filesystem::directory_entry & entry)
{
  // error_code overload: a throw from a destructor is fatal.
  std::error_code ec;
  if (!entry.is_regular_file(ec) || ec) return false;
  const std::string name = entry.path().filename().string();
  if (name.rfind(kCloudPrefix, 0) != 0) return false;
  const std::string ext = entry.path().extension().string();
  return ext == ".pcd" || ext == ".tmp";
}

std::vector<std::string> MapCloudHandoff::clear() const
{
  std::vector<std::string> failures;
  if (!m_ok) return failures;
  std::error_code ec;
  for (const auto & entry : std::filesystem::directory_iterator(m_dir, ec)) {
    if (!isMapCloudFile(entry)) continue;
    std::error_code rm_ec;
    std::filesystem::remove(entry.path(), rm_ec);
    if (rm_ec) failures.push_back(entry.path().string() + ": " + rm_ec.message());
  }
  return failures;
}

void MapCloudHandoff::prune() const
{
  if (!m_ok) return;
  std::vector<std::pair<uint64_t, std::filesystem::path>> pcds;
  std::error_code ec;
  for (const auto & entry : std::filesystem::directory_iterator(m_dir, ec)) {
    if (!isMapCloudFile(entry)) continue;
    if (entry.path().extension() == ".tmp") {
      std::error_code rm_ec;
      std::filesystem::remove(entry.path(), rm_ec);
      continue;
    }
    const std::string stem = entry.path().stem().string();  // map_cloud_<seq>
    if (stem.rfind(kPriorPrefix, 0) == 0) continue;
    try {
      pcds.emplace_back(std::stoull(stem.substr(std::string(kCloudPrefix).size())), entry.path());
    } catch (const std::exception &) {
      // Not ours after all (or hand-made); leave it alone.
    }
  }
  std::sort(
    pcds.begin(), pcds.end(), [](const auto & a, const auto & b) { return a.first > b.first; });
  for (size_t i = 2; i < pcds.size(); ++i) {
    std::error_code rm_ec;
    std::filesystem::remove(pcds[i].second, rm_ec);
  }
}

bool MapCloudHandoff::write(
  const CloudType & cloud, const std::filesystem::path & final_path, std::string & error)
{
  const std::filesystem::path tmp_path = final_path.string() + ".tmp";
  bool ok = false;
  // savePCDFileBinary throws on an empty cloud and on a failed write (ENOSPC included).
  try {
    if (pcl::io::savePCDFileBinary(tmp_path.string(), cloud) != 0) {
      throw std::runtime_error("savePCDFileBinary returned non-zero");
    }
    std::filesystem::rename(tmp_path, final_path);  // throws filesystem_error
    ok = true;
  } catch (const pcl::IOException & e) {
    error = " writing " + tmp_path.string() + ": " + e.what();
  } catch (const std::filesystem::filesystem_error & e) {
    error = " on " + tmp_path.string() + ": " + e.what();
  } catch (const std::exception & e) {
    error = std::string(": ") + e.what();
  }
  std::error_code ec;
  std::filesystem::remove(tmp_path, ec);
  return ok;
}

std::string MapCloudHandoff::noticeJson(
  uint64_t seq, const std::string & path, size_t points, const std::string & prior_path,
  size_t prior_points, const std::string & frame_id, int32_t sec, uint32_t nanosec)
{
  // ordered_json: the fields in the order the header documents.
  nlohmann::ordered_json j;
  j["seq"] = seq;
  j["path"] = path;
  j["points"] = points;
  j["prior_path"] = prior_path;
  j["prior_points"] = prior_points;
  j["frame_id"] = frame_id;
  j["stamp"]["sec"] = sec;
  j["stamp"]["nanosec"] = nanosec;
  // `replace`: the directory need not be valid UTF-8, and the notice must not throw.
  return j.dump(-1, ' ', false, nlohmann::ordered_json::error_handler_t::replace);
}

}  // namespace syncai_mapping
