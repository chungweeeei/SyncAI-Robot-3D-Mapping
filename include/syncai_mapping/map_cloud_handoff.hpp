#ifndef SYNCAI_MAPPING__MAP_CLOUD_HANDOFF_HPP_
#define SYNCAI_MAPPING__MAP_CLOUD_HANDOFF_HPP_

// The "map so far" hand-off's files: the directory pgo_node writes its merged
// clouds into (a tmpfs the backend's container shares), the names in it, which
// of them are kept, and the notice that announces one. pgo_node has the
// publishers, the sequence number and the merge; what is here needs no ROS, so
// the unit tests link it (test_map_cloud_handoff).
//
// A large site's merge is tens of MB, which CycloneDDS over UDP on `lo` does
// not deliver through the kernel's default receive buffer: hence a file and a
// ~200 B notice naming it, rather than the cloud as a message.

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

#include "syncai_mapping/pgos/commons.h"

namespace syncai_mapping
{

class MapCloudHandoff
{
public:
  // Creates `dir`. False, with `error`, when it cannot be: the hand-off is
  // then off (ok() false) and clear() / prune() do nothing. Not fatal to the
  // caller on purpose: a preview must never take down the TF broadcast.
  bool setup(const std::string & dir, std::string & error);
  bool ok() const { return m_ok; }
  const std::string & dir() const { return m_dir; }

  // <dir>/map_cloud_<seq>.pcd: one merge of the run.
  std::filesystem::path cloudPath(uint64_t seq) const;
  // <dir>/map_cloud_prior_<seq>.pcd: a resumed run's saved map, written once.
  // Named by the seq of the merge that wrote it, so a second resume in one
  // process is a new path and a reader that skips a path it has read never
  // keeps the first one's map.
  std::filesystem::path priorPath(uint64_t seq) const;

  // Whether `entry` is a file this node wrote here (map_cloud_*.pcd / .tmp).
  // Never throws: it also runs from a destructor.
  static bool isMapCloudFile(const std::filesystem::directory_entry & entry);

  // Remove every file this node wrote, never the directory or anything else
  // in it. Returns "<path>: <reason>" for each that could not be removed.
  std::vector<std::string> clear() const;

  // Keep the newest two merges by seq and delete the rest and any stray .tmp.
  // Two: the backend may be acting on the notice one behind the latest. Sorted
  // by seq, not "seq - 2", because the empty notice also consumes a seq. The
  // saved map's file is not among them: every notice of the run names it, and
  // only the end of the run (clear()) removes it.
  void prune() const;

  // `cloud` as a binary PCD at `final_path`, through <final_path>.tmp and a
  // rename, so a reader never opens half a file. False, with `error` (it
  // completes "the hand-off failed ..."), on any failure, never a throw: it
  // runs on the merge worker, where an escaping exception is std::terminate.
  // An empty cloud is a failure (PCL cannot write one); callers handle that
  // case before.
  static bool write(
    const CloudType & cloud, const std::filesystem::path & final_path, std::string & error);

  // The notice the backend parses, one line of JSON, fields in this order:
  //   seq           monotonic within this process, informational (restarts at 1)
  //   path          absolute path of the PCD, "" when the map is empty
  //   points        point count after the voxel filter, 0 when empty
  //   prior_path    a resumed run's saved map, as its own PCD; "" for a run
  //                 begun empty. The same file on every notice of the run, so
  //                 a reader can skip it once read. `path` then holds only
  //                 what this run added.
  //   prior_points  its point count, 0 with no prior_path
  //   frame_id      the map frame: the points are already global
  //   stamp         the keyframe's time, as in the PointCloud2 header
  static std::string noticeJson(
    uint64_t seq, const std::string & path, size_t points, const std::string & prior_path,
    size_t prior_points, const std::string & frame_id, int32_t sec, uint32_t nanosec);

private:
  std::string m_dir;
  bool m_ok = false;
};

}  // namespace syncai_mapping

#endif  // SYNCAI_MAPPING__MAP_CLOUD_HANDOFF_HPP_
