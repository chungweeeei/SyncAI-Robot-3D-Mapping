#include "syncai_mapping/dynamic_removal/remover.hpp"

#include <octomap/octomap.h>
#include <pcl/common/transforms.h>
#include <pcl/exceptions.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <sys/stat.h>

#include <Eigen/Geometry>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <limits>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <system_error>
#include <unordered_map>
#include <vector>

#include "syncai_mapping/dynamic_removal/colorize.hpp"
#include "syncai_mapping/dynamic_removal/edits.hpp"
#include "syncai_mapping/pgos/keyframe_images.h"
#include "syncai_mapping/pgos/sessions.h"

namespace syncai_mapping::dynamic_removal
{

namespace
{

namespace fs = std::filesystem;

struct PoseLine
{
  std::string name;
  double tx, ty, tz, qw, qx, qy, qz;
};

// The 1 m cell of (x, y), as a key: what the per-cell caches of nearby
// keyframes are looked up by (the local floor, the floor fill's path test).
long long cellKey(double x, double y)
{
  return ((long long)std::floor(x) << 32) ^ (long long)(std::floor(y) + 1e6);
}

// A keyframe's xy and the floor height under it (z - lidar_height).
struct FloorRef
{
  double x, y, f;
};

void readPoses(
  const fs::path & poses_path, double lidar_height, std::vector<PoseLine> & poses,
  std::vector<FloorRef> & floors)
{
  std::ifstream in(poses_path);
  if (!in) throw InputError("cannot open poses.txt (saved without patches?)");
  std::string line;
  while (std::getline(in, line)) {
    std::istringstream ss(line);
    PoseLine p;
    if (ss >> p.name >> p.tx >> p.ty >> p.tz >> p.qw >> p.qx >> p.qy >> p.qz) {
      poses.push_back(p);
      floors.push_back({p.tx, p.ty, p.tz - lidar_height});
    }
  }
  if (poses.empty()) throw InputError("poses.txt lists no keyframe");
}

// "The save this clean started from": a new save rewrites poses.txt. Size and
// mtime too, because a truncating rewrite may keep the inode.
struct Fingerprint
{
  dev_t dev = 0;
  ino_t ino = 0;
  off_t size = 0;
  timespec mtime = {};
  bool operator==(const Fingerprint & o) const
  {
    return dev == o.dev && ino == o.ino && size == o.size && mtime.tv_sec == o.mtime.tv_sec &&
           mtime.tv_nsec == o.mtime.tv_nsec;
  }
};

Fingerprint fingerprint(const fs::path & poses_path)
{
  struct stat st = {};
  if (stat(poses_path.c_str(), &st) != 0) return {};
  Fingerprint f;
  f.dev = st.st_dev;
  f.ino = st.st_ino;
  f.size = st.st_size;
  f.mtime = st.st_mtim;
  return f;
}

// The raw body-frame patch and its pose; false when unreadable.
bool loadPatch(
  const fs::path & dir, const PoseLine & p, pcl::PointCloud<pcl::PointXYZI> & cloud,
  Eigen::Quaterniond & q, Eigen::Vector3d & t)
{
  try {
    if (pcl::io::loadPCDFile((dir / "patches" / p.name).string(), cloud) < 0) return false;
  } catch (const pcl::PCLException &) {
    return false;
  }
  q = Eigen::Quaterniond(p.qw, p.qx, p.qy, p.qz);
  q.normalize();
  t = Eigen::Vector3d(p.tx, p.ty, p.tz);
  return true;
}

// One keyframe's world returns beyond min_range, split into normal ones and
// those below the floor (clip_below_floor), whose ray stops at the clip
// height. Both counting passes build it the same way, or a voxel's hits and
// misses would come from different scans.
struct Scan
{
  octomap::Pointcloud endpoints;
  std::vector<octomap::point3d> clipped_ends;  // where a clipped ray stops
  std::vector<octomap::point3d> clipped_hits;  // the clipped returns themselves
};

Scan worldScan(
  const pcl::PointCloud<pcl::PointXYZI> & cloud, const Eigen::Quaterniond & q,
  const Eigen::Vector3d & t, const Params & params)
{
  Scan s;
  s.endpoints.reserve(cloud.size());
  // One voxel inside the floor band, not at its edge: grazing rays carve all
  // the way down to the clip.
  const double clip_z =
    t.z() - params.lidar_height - std::max(0.0, params.floor_band - params.voxel_size);
  for (const auto & pt : cloud) {
    const Eigen::Vector3d b(pt.x, pt.y, pt.z);
    const double r = b.norm();
    if (!std::isfinite(r) || r < params.min_range) continue;
    const Eigen::Vector3d w = q * b + t;
    if (params.clip_below_floor && w.z() < clip_z) {
      const double f = (t.z() - clip_z) / (t.z() - w.z());
      const Eigen::Vector3d c = t + f * (w - t);
      s.clipped_ends.emplace_back(c.x(), c.y(), c.z());
      s.clipped_hits.emplace_back(w.x(), w.y(), w.z());
      continue;
    }
    s.endpoints.push_back(w.x(), w.y(), w.z());
  }
  return s;
}

// The voxels of one scan, each once: a flat set that keeps its memory from
// scan to scan and lists its keys in the order they came, which is along the
// rays, so the tree is then updated branch by branch. A scan crosses some
// 300 000 voxels, and octomap::KeySet (a node per key, listed in hash order)
// made that two thirds of the clean's time.
class KeyBag
{
public:
  void clear()
  {
    keys_.clear();
    if (++stamp_ == 0) {  // wrapped onto the mark of a free slot
      std::fill(stamps_.begin(), stamps_.end(), 0);
      stamp_ = 1;
    }
  }
  // False when the key is already in.
  bool insert(const octomap::OcTreeKey & k)
  {
    if ((keys_.size() + 1) * 2 > slots_.size()) grow();
    size_t i = slotOf(k);
    for (; stamps_[i] == stamp_; i = (i + 1) & (slots_.size() - 1)) {
      if (slots_[i] == k) return false;
    }
    stamps_[i] = stamp_;
    slots_[i] = k;
    keys_.push_back(k);
    return true;
  }
  bool contains(const octomap::OcTreeKey & k) const
  {
    if (slots_.empty()) return false;
    for (size_t i = slotOf(k); stamps_[i] == stamp_; i = (i + 1) & (slots_.size() - 1)) {
      if (slots_[i] == k) return true;
    }
    return false;
  }
  const std::vector<octomap::OcTreeKey> & keys() const { return keys_; }

private:
  size_t slotOf(const octomap::OcTreeKey & k) const
  {
    const uint64_t packed = uint64_t(k[0]) | uint64_t(k[1]) << 16 | uint64_t(k[2]) << 32;
    return (packed * 0x9E3779B97F4A7C15ull) >> shift_;  // the product's top bits
  }
  void grow()
  {
    --shift_;
    slots_.assign(size_t(1) << (64 - shift_), octomap::OcTreeKey());
    stamps_.assign(slots_.size(), 0);
    stamp_ = 1;
    std::vector<octomap::OcTreeKey> keys;
    keys.swap(keys_);
    for (const auto & k : keys) insert(k);
  }

  std::vector<octomap::OcTreeKey> keys_, slots_;
  std::vector<uint32_t> stamps_;  // a slot is taken when it holds stamp_
  uint32_t stamp_ = 1;
  int shift_ = 64 - 9;  // 64 - log2(slots); small, so that a test's scan grows it too
};

// The voxels one scan crosses (free_cells) and ends in (occupied):
// OcTree::computeDiscreteUpdate's own steps, one ray per endpoint voxel to its
// centre, truncated at max_range (so occupied matches pass 1's hit keys
// exactly), plus the clipped rays up to their clip point. Occupied wins within
// a scan, as in OctoMap.
struct ScanCells
{
  KeyBag ends, crossed, occupied;
  std::vector<octomap::OcTreeKey> free_cells;
};

void castScan(
  const octomap::OcTree & tree, const Scan & s, const octomap::point3d & origin, double max_range,
  ScanCells & cells)
{
  cells.ends.clear();
  cells.crossed.clear();
  cells.occupied.clear();
  octomap::KeyRay ray;
  auto cross = [&](const octomap::point3d & end) {
    if (!tree.computeRayKeys(origin, end, ray)) return;
    for (const auto & k : ray) cells.crossed.insert(k);
  };
  for (const auto & e : s.endpoints) {
    const octomap::OcTreeKey end_key = tree.coordToKey(e);
    if (!cells.ends.insert(end_key)) continue;
    const octomap::point3d p = tree.keyToCoord(end_key);
    if (max_range < 0.0 || (p - origin).norm() <= max_range) {
      cross(p);
      octomap::OcTreeKey k;
      if (tree.coordToKeyChecked(p, k)) cells.occupied.insert(k);
    } else {
      cross(origin + (p - origin).normalized() * static_cast<float>(max_range));
    }
  }
  for (octomap::point3d c : s.clipped_ends) {
    const octomap::point3d d = c - origin;
    if (max_range > 0.0 && d.norm() > max_range) c = origin + d.normalized() * max_range;
    cross(c);
  }
  cells.free_cells.clear();
  for (const auto & k : cells.crossed.keys()) {
    if (!cells.occupied.contains(k)) cells.free_cells.push_back(k);
  }
}

// Per-scan counts and the verdict, keyed on HIT voxels only: keying every
// crossed voxel would hold the site's free space (GBs).
struct Counts
{
  uint32_t hits = 0;
  uint32_t clipped = 0;
  uint32_t misses = 0;
  // Where this voxel's per-run counts are (RunCounts); unused for one run.
  uint32_t slot = 0;
  bool removed = false;
  bool on_floor = false;  // within floor_band of its local floor
  // Seen through over all runs, kept because a later run saw it standing.
  bool session_kept = false;
};
using CountMap = std::unordered_map<octomap::OcTreeKey, Counts, octomap::OcTreeKey::KeyHash>;

// A resumed map's hits and misses per mapping run (sessions.json), beside the
// totals in Counts: voxel `slot`, run `r` at slot * runs + r. The totals alone
// cannot tell a person from a shelf that arrived between two runs: both are
// hit by a few scans and seen through by many, and only the order differs --
// the shelf's misses all come from before its first hit. Nothing is allocated
// for a map of one run.
struct RunCounts
{
  size_t runs = 1;
  std::vector<uint32_t> hits, misses;
  uint32_t slots = 0;

  bool split() const { return runs > 1; }
  uint32_t addSlot()
  {
    hits.resize((size_t(slots) + 1) * runs, 0);
    return slots++;
  }
};

void savePcd(const fs::path & tmp, const pcl::PointCloud<pcl::PointXYZI> & cloud)
{
  // pcl's what() holds the absolute path, and this text lands in the sidecar.
  try {
    if (pcl::io::savePCDFileBinary(tmp.string(), cloud) != 0) {
      throw std::runtime_error(std::string("cannot write ") + kMapFile);
    }
  } catch (const pcl::IOException &) {
    throw std::runtime_error(std::string("cannot write ") + kMapFile);
  }
}

// A pixel with every channel at or above this is burnt out: white whatever it showed.
constexpr uint32_t kBurnt = 250;
constexpr uint32_t kNoObs = std::numeric_limits<uint32_t>::max();

uint32_t packRgb(uint32_t r, uint32_t g, uint32_t b)
{
  return r << 16 | g << 8 | b;  // pcl::PointXYZRGB's
}

// map.pcd's points with a colour each, as PCL writes a pcl::PointXYZRGB
// cloud. Streamed: that cloud would be a second copy of the map in memory.
void saveRgbPcd(
  const fs::path & tmp, const pcl::PointCloud<pcl::PointXYZI> & map,
  const std::vector<uint32_t> & rgb)
{
  pcl::PointCloud<pcl::PointXYZRGB> shape;
  shape.width = static_cast<uint32_t>(map.size());
  shape.height = 1;
  const std::string header =
    pcl::PCDWriter::generateHeader<pcl::PointXYZRGB>(shape, static_cast<int>(map.size())) +
    "DATA binary\n";
  std::ofstream out(tmp, std::ios::binary | std::ios::trunc);
  out.write(header.data(), static_cast<std::streamsize>(header.size()));
  // The fields packed, no padding, as a binary PCD holds them.
  struct Packed
  {
    float x, y, z;
    uint32_t rgb;
  };
  std::vector<Packed> chunk;
  chunk.reserve(1 << 16);
  for (size_t i = 0; i < map.size(); ++i) {
    chunk.push_back({map[i].x, map[i].y, map[i].z, rgb[i]});
    if (chunk.size() == chunk.capacity() || i + 1 == map.size()) {
      out.write(
        reinterpret_cast<const char *>(chunk.data()),
        static_cast<std::streamsize>(chunk.size() * sizeof(Packed)));
      chunk.clear();
    }
  }
  out.close();
  if (!out) throw std::runtime_error(std::string("cannot write ") + kMapRgbFile);
}

// Floor inferred where the lidar sampled it too thinly (floor_fill_radius):
// gaps in the hit floor closed, per column, at the height of the floor next
// to them. A column takes a floor voxel only if
//  - it has none within a level of that height already,
//  - that height is within floor_band of its local floor, with a keyframe on
//    that level within floor_fill_radius,
//  - it is enclosed: along x, y or a diagonal, hit floor or an obstacle lies
//    within kFillGap on BOTH sides (a shadow behind a shelf or along a wall).
//    Grown outward instead, the fill ran out through every door and glass
//    front. kFillGap closes gaps up to 2 * kFillGap wide; larger, it filled a
//    pool (water returns nothing) from one rim,
//  - some voxel up to kFillClearance above is observed free (in view, not
//    behind a wall or under a shelf) and none from two voxels up is occupied
//    (a floor surface often spans two); its seed must be open the same way,
//    so the fill never grows from a wall's foot,
//  - nothing kept was hit from floor_band to kFillDropDepth below (a stair
//    down, a dock edge). A hole no ray looked into is not caught: hence the
//    radius.
// It grows from hit floor only, so it never makes an island.
constexpr double kFillClearance = 0.5;  // m
constexpr double kFillDropDepth = 1.0;  // m
constexpr double kFillGap = 0.6;        // m

size_t fillFloor(
  octomap::OcTree & tree, const CountMap & counts, const std::vector<FloorRef> & floors,
  const Params & params, const std::function<double(double, double, double)> & localFloor)
{
  const double res = params.voxel_size, band = params.floor_band, r = params.floor_fill_radius;
  const int level = static_cast<int>(std::ceil(2.0 * band / res));
  const int clearance = static_cast<int>(std::ceil(kFillClearance / res));
  const int drop_top = static_cast<int>(std::ceil(band / res)) + 1;
  const int drop_bottom = static_cast<int>(std::ceil(kFillDropDepth / res));
  const float occupied_log = tree.getClampingThresMaxLog();
  auto shifted = [](const octomap::OcTreeKey & k, int dx, int dy, int dz) {
    return octomap::OcTreeKey(k[0] + dx, k[1] + dy, k[2] + dz);
  };

  // Seeds: per column and level, the kept floor voxel nearest the local
  // floor; growing from a wall's foot would raise the floor by up to
  // floor_band.
  octomap::KeySet ground, filled_keys, tried;
  std::unordered_map<uint64_t, std::pair<octomap::OcTreeKey, double>> seeds;
  for (const auto & [key, c] : counts) {
    if (c.removed || !c.on_floor || c.hits == 0) continue;
    ground.insert(key);
    const octomap::point3d v = tree.keyToCoord(key);
    const double fz = localFloor(v.x(), v.y(), v.z());
    const uint64_t id =
      (uint64_t(key[0]) << 32) | (uint64_t(key[1]) << 16) | uint64_t(uint16_t(std::lround(fz)));
    const double off = std::fabs(v.z() - fz);
    auto [it, fresh] = seeds.emplace(id, std::make_pair(key, off));
    if (!fresh && off < it->second.second) it->second = {key, off};
  }
  std::vector<octomap::OcTreeKey> queue;
  queue.reserve(seeds.size());

  // Keyframes within r of a 1 m cell, cached per cell.
  std::unordered_map<long long, std::vector<FloorRef>> near;
  auto nearPath = [&](double x, double y, double fz) {
    const long long k = cellKey(x, y);
    auto it = near.find(k);
    if (it == near.end()) {
      const double cx = std::floor(x) + .5, cy = std::floor(y) + .5, reach = r + 0.75;
      std::vector<FloorRef> v;
      for (const auto & p : floors) {
        if ((p.x - cx) * (p.x - cx) + (p.y - cy) * (p.y - cy) < reach * reach) v.push_back(p);
      }
      it = near.emplace(k, std::move(v)).first;
    }
    for (const auto & p : it->second) {
      if (std::fabs(p.f - fz) <= band && (p.x - x) * (p.x - x) + (p.y - y) * (p.y - y) <= r * r) {
        return true;
      }
    }
    return false;
  };
  auto inBand = [&](const octomap::KeySet & set, const octomap::OcTreeKey & k) {
    for (int dz = -level; dz <= level; ++dz) {
      if (set.count(shifted(k, 0, 0, dz))) return true;
    }
    return false;
  };
  // Something kept was hit from two voxels to kFillClearance above.
  auto obstacle = [&](const octomap::OcTreeKey & k) {
    for (int dz = 2; dz <= clearance; ++dz) {
      const auto it = counts.find(shifted(k, 0, 0, dz));
      if (it != counts.end() && !it->second.removed && it->second.hits > 0) return true;
    }
    return false;
  };
  auto solid = [&](const octomap::OcTreeKey & k) { return inBand(ground, k) || obstacle(k); };
  auto enclosed = [&](const octomap::OcTreeKey & k) {
    constexpr int kAxis[4][2] = {{1, 0}, {0, 1}, {1, 1}, {1, -1}};
    for (const auto & a : kAxis) {
      const int steps =
        static_cast<int>(kFillGap / (res * std::sqrt(double(a[0] * a[0] + a[1] * a[1]))));
      bool both = true;
      for (int side : {1, -1}) {
        bool found = false;
        for (int i = 1; i <= steps && !found; ++i) {
          found = solid(shifted(k, side * i * a[0], side * i * a[1], 0));
        }
        both = both && found;
      }
      if (both) return true;
    }
    return false;
  };
  auto openAbove = [&](const octomap::OcTreeKey & k) {
    bool seen_free = false;
    for (int dz = 1; dz <= clearance; ++dz) {
      const auto * node = tree.search(shifted(k, 0, 0, dz));
      if (!node) continue;
      if (!tree.isNodeOccupied(node)) {
        seen_free = true;
      } else if (dz > 1) {
        return false;
      }
    }
    return seen_free;
  };
  auto dropBelow = [&](const octomap::OcTreeKey & k) {
    for (int dz = drop_top; dz <= drop_bottom; ++dz) {
      const auto it = counts.find(shifted(k, 0, 0, -dz));
      if (it != counts.end() && !it->second.removed && it->second.hits + it->second.clipped > 0) {
        return true;
      }
    }
    return false;
  };

  for (const auto & [id, s] : seeds) {
    if (openAbove(s.first)) queue.push_back(s.first);
  }
  seeds.clear();

  size_t filled = 0;
  constexpr int kStep[4][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
  for (size_t head = 0; head < queue.size(); ++head) {
    const octomap::OcTreeKey from = queue[head];
    for (const auto & s : kStep) {
      const octomap::OcTreeKey k = shifted(from, s[0], s[1], 0);
      // The tests depend on the scans alone, so a column is judged once.
      if (!tried.insert(k).second || inBand(ground, k) || inBand(filled_keys, k)) continue;
      const octomap::point3d v = tree.keyToCoord(k);
      const double fz = localFloor(v.x(), v.y(), v.z());
      if (std::isnan(fz) || std::fabs(v.z() - fz) > band || !nearPath(v.x(), v.y(), fz)) continue;
      if (!openAbove(k) || dropBelow(k) || !enclosed(k)) continue;
      tree.setNodeValue(k, occupied_log, true);
      filled_keys.insert(k);
      queue.push_back(k);
      ++filled;
    }
  }
  return filled;
}

// The local floor (Clean::localFloor): a nearby keyframe's floor, per 1 m cell
// within floor_radius; one global level fails on sites whose floor changes
// height. Only keyframes whose floor is at or below the voxel (within
// floor_band) qualify; of those the highest level (within kStoreyTol), and of
// that level the nearest in xy. The xy-nearest alone is often upstairs when
// the voxel is under 2F.
//
// Up to dynamic_max_height above the nearest qualifying keyframe's floor, a
// level competes only with a keyframe within kLevelReach of that distance:
// "highest" is meant for a storey overhead, whose path runs nearby, not a
// stair landing metres away, which would put a corridor's people inside its
// floor band.
constexpr double kStoreyTol = 1.0;   // m; well under any storey height
constexpr double kLevelReach = 3.0;  // m

// The robot's own path (Clean::sweptByTrack): the voxels its body swept
// (Params::track_clear_radius). Per pair of consecutive keyframes of one run,
// the columns within the radius of the segment between them, from the
// interpolated floor + floor_band up to floor + track_clear_height. A segment
// longer than kTrackMaxSegment is a jump (a relocalised or resumed start), not
// a walk; one on a stretch whose height varies by more than kTrackLevelTol
// within kTrackLevelWindow keyframes either side is on stairs or a landing,
// where the keyframe's floor (z - lidar_height) is not the tread under the
// body, and a tread would fall inside the band.
constexpr double kTrackMaxSegment = 1.0;  // m; keyframes are ~0.5 m apart
constexpr double kTrackLevelTol = 0.1;    // m
constexpr size_t kTrackLevelWindow = 8;   // keyframes either side

// One clean of one save directory: the state its passes share, and the passes
// in the order run() makes them. A pass that returns bool returns false when
// the Progress callback stopped the clean.
struct Clean
{
  Clean(const fs::path & dir, const Params & params, Measurements & out, const Progress & progress)
  : dir(dir), params(params), out(out), progress(progress), tree(params.voxel_size)
  {
  }

  const fs::path & dir;
  const Params & params;
  Measurements & out;
  const Progress & progress;

  const std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
  const fs::path poses_path = dir / "poses.txt";
  // "The save this clean started from", taken before anything is read.
  const Fingerprint started_from = fingerprint(poses_path);
  std::vector<PoseLine> poses;
  std::vector<FloorRef> floors;
  // First keyframe of each mapping run: {0}, or a resumed map's sessions.json.
  std::vector<size_t> run_starts = {0};
  RunCounts runs;
  // Key arithmetic and ray traversal, and with params.octomap the tree itself.
  octomap::OcTree tree;
  const double band = params.floor_band, dyn_band = params.floor_band_dynamic,
               maxh = params.dynamic_max_height, rad = params.floor_radius;
  CountMap counts;
  // Every point of every patch read (pass 1): the size pass 3's map can reach.
  size_t patch_points = 0;
  // The tree is (still) being built: Params::octomap, until dropTree().
  bool building = params.octomap;
  // localFloor's cache: the floors of the keyframes near a 1 m cell.
  struct CellFloor
  {
    double f, d2;
  };
  std::unordered_map<long long, std::vector<CellFloor>> cell_floors;  // ascending f

  size_t runOf(size_t pose_index) const
  {
    return static_cast<size_t>(
             std::upper_bound(run_starts.begin(), run_starts.end(), pose_index) -
             run_starts.begin()) -
           1;
  }

  Counts & countsOf(const octomap::OcTreeKey & k)
  {
    const auto [it, fresh] = counts.try_emplace(k);
    if (fresh && runs.split()) it->second.slot = runs.addSlot();
    return it->second;
  }

  // The tree is given up, never the clean: out.octomap_error says why.
  void dropTree(const std::string & why)
  {
    building = false;
    tree.clear();
    std::error_code ec;
    fs::remove(tmpPath(dir, kOctomapFile), ec);
    out.octomap_error = why;
  }

  // ---- Colour: map_rgb.pcd, for a save with camera frames (images.json) ----
  //
  // A colour per point map.pcd keeps, made in the map pass from the frame
  // saved with the point's own keyframe. Given up like the tree, never the
  // clean: out.rgb_error says why.
  std::unique_ptr<Colorizer> colour;
  std::map<size_t, double> frames;  // the keyframes saved with a frame
  std::vector<uint32_t> rgb;        // per kept point, packRgb()
  std::vector<bool> seen;           // whether its own keyframe's frame shows it
  // What the frames' gains are solved from and the voxels' colours made of.
  std::vector<ColourObs> obs;
  std::unordered_map<octomap::OcTreeKey, uint32_t, octomap::OcTreeKey::KeyHash> voxel_ids;
  std::vector<uint32_t> voxel_obs;  // per voxel id: its newest ColourObs
  std::vector<size_t> frame_first;  // per frame read: where its keyframe's points begin in rgb
  bool rgb_ready = false;  // map_rgb.pcd.tmp is written

  void dropColour(const std::string & why)
  {
    colour.reset();
    std::vector<uint32_t>().swap(rgb);
    std::vector<bool>().swap(seen);
    std::vector<ColourObs>().swap(obs);
    voxel_ids.clear();
    rgb_ready = false;
    std::error_code ec;
    fs::remove(tmpPath(dir, kMapRgbFile), ec);
    out.rgb_error = why;
  }

  void openColour()
  {
    std::error_code ec;
    if (!fs::exists(dir / kImagesFile, ec)) return;  // saved without a camera
    try {
      CameraRecord camera;
      std::string why;
      if (!readImagesJson(dir / kImagesFile, poses.size(), camera, frames, why)) {
        throw std::runtime_error(std::string(kImagesFile) + " cannot be used (" + why + ")");
      }
      colour = std::make_unique<Colorizer>(camera);
      // Some 50 keyframes from all along the run, each with the next one,
      // say what moves with the camera.
      std::vector<std::pair<fs::path, fs::path>> spread;
      const size_t every = std::max<size_t>(1, frames.size() / 50);
      size_t n = 0;
      for (const auto & [index, dt] : frames) {
        if (n++ % every != 0 || !frames.count(index + 1)) continue;
        spread.emplace_back(
          dir / kImagesDir / imageName(index), dir / kImagesDir / imageName(index + 1));
      }
      out.rgb_image_masked = colour->findStillMask(spread);
      // Once, as the map: push_back below then never allocates.
      rgb.reserve(patch_points);
      seen.reserve(patch_points);
    } catch (const std::bad_alloc &) {
      dropColour("out of memory colouring the map");
    } catch (const std::exception & e) {
      dropColour(e.what());
    }
  }

  // Keyframe p's frame, when it was saved with one: patch "<i>.pcd", frame
  // "<i>.jpg". By the name, not the row: readPoses skips a row it cannot parse.
  bool loadFrame(const PoseLine & p)
  {
    try {
      const size_t index = std::stoull(fs::path(p.name).stem().string());
      if (!frames.count(index) || !colour->load(dir / kImagesDir / imageName(index))) return false;
    } catch (const std::exception &) {
      return false;
    }
    frame_first.push_back(rgb.size());
    ++out.rgb_keyframes;
    return true;
  }

  // The colour of one kept point, in the order map.pcd holds them: its own
  // frame's pixel as the camera gave it, until finishColour().
  void colourPoint(
    bool frame, const Eigen::Vector3d & body, float intensity, const octomap::OcTreeKey * key)
  {
    std::array<uint8_t, 3> c;
    const bool shown = frame && colour->sample(body, c);
    if (!shown) {
      // The lidar's intensity as grey.
      c.fill(static_cast<uint8_t>(std::clamp(intensity, 0.0f, 255.0f)));
    } else if (key) {
      try {
        const auto [voxel, fresh] = voxel_ids.try_emplace(*key, voxel_obs.size());
        if (fresh) voxel_obs.push_back(kNoObs);
        uint32_t & newest = voxel_obs[voxel->second];
        const uint32_t now = static_cast<uint32_t>(frame_first.size() - 1);
        if (newest == kNoObs || obs[newest].frame != now) {
          newest = static_cast<uint32_t>(obs.size());
          obs.push_back({now, voxel->second, 0.0f, {0.0f, 0.0f, 0.0f}});
        }
        // A well exposed pixel from near says most of the voxel's colour.
        const float w = exposureWeight(c) / static_cast<float>(std::max(1.0, body.norm()));
        ColourObs & o = obs[newest];
        o.w += w;
        for (int k = 0; k < 3; ++k) o.sum[k] += w * c[k];
      } catch (const std::bad_alloc &) {
        dropColour("out of memory colouring the map");
        return;
      }
    }
    rgb.push_back(packRgb(c[0], c[1], c[2]));
    seen.push_back(shown);
  }

  // The frames levelled against each other (solveGains), then a point no
  // frame shows, or shows burnt out, takes its voxel's colour, when a frame
  // gave that voxel one; then the file.
  void finishColour(const pcl::PointCloud<pcl::PointXYZI> & map)
  {
    if (!colour) return;
    try {
      if (out.rgb_keyframes == 0) throw std::runtime_error("no keyframe's camera frame was read");
      const auto gains = solveGains(obs, frame_first.size(), voxel_obs.size());
      out.rgb_gain_min = out.rgb_gain_max = 1.0;
      for (const auto & g : gains) {
        const double brightness = 0.299 * g[0] + 0.587 * g[1] + 0.114 * g[2];
        out.rgb_gain_min = std::min(out.rgb_gain_min, brightness);
        out.rgb_gain_max = std::max(out.rgb_gain_max, brightness);
      }

      struct VoxelColour
      {
        float sum[3] = {0.0f, 0.0f, 0.0f}, w = 0.0f;  // of every frame's pixels, levelled
        uint32_t n = 0;
        double lum = 0.0, lum2 = 0.0;  // brightness of its points and its square, summed
      };
      std::vector<VoxelColour> voxels(voxel_obs.size());
      for (const auto & o : obs) {
        VoxelColour & v = voxels[o.voxel];
        v.w += o.w;
        for (int k = 0; k < 3; ++k) v.sum[k] += gains[o.frame][k] * o.sum[k];
      }
      std::vector<ColourObs>().swap(obs);

      size_t f = 0;
      for (size_t i = 0; i < map.size(); ++i) {
        while (f + 1 < frame_first.size() && i >= frame_first[f + 1]) ++f;
        VoxelColour * v = nullptr;
        octomap::OcTreeKey key;
        if (tree.coordToKeyChecked(map[i].x, map[i].y, map[i].z, key)) {
          const auto it = voxel_ids.find(key);
          if (it != voxel_ids.end()) v = &voxels[it->second];
        }
        if (seen[i]) {
          const uint32_t raw[3] = {rgb[i] >> 16 & 255, rgb[i] >> 8 & 255, rgb[i] & 255};
          double c[3];
          for (int k = 0; k < 3; ++k) c[k] = std::min(255.0, double{gains[f][k]} * raw[k]);
          rgb[i] = packRgb(std::lround(c[0]), std::lround(c[1]), std::lround(c[2]));
          if (v) {
            const double lum = 0.299 * c[0] + 0.587 * c[1] + 0.114 * c[2];
            ++v->n;
            v->lum += lum;
            v->lum2 += lum * lum;
          }
          if (std::min({raw[0], raw[1], raw[2]}) < kBurnt) {
            ++out.rgb_points_seen;
            continue;
          }
        }
        if (!v || !(v->w > 0.0f)) continue;
        rgb[i] = packRgb(
          std::lround(std::min(255.0f, v->sum[0] / v->w)),
          std::lround(std::min(255.0f, v->sum[1] / v->w)),
          std::lround(std::min(255.0f, v->sum[2] / v->w)));
        ++out.rgb_points_filled;
      }
      double spread = 0.0;
      size_t spread_voxels = 0;
      for (const auto & v : voxels) {
        if (v.n < 2) continue;
        const double mean = v.lum / v.n;
        spread += std::sqrt(std::max(0.0, v.lum2 / v.n - mean * mean));
        ++spread_voxels;
      }
      out.rgb_color_std = spread_voxels > 0 ? spread / static_cast<double>(spread_voxels) : 0.0;
      voxel_ids.clear();
      saveRgbPcd(tmpPath(dir, kMapRgbFile), map, rgb);
      rgb_ready = true;
    } catch (const std::bad_alloc &) {
      dropColour("out of memory colouring the map");
    } catch (const std::exception & e) {
      dropColour(e.what());
    }
  }

  void readInput()
  {
    readPoses(poses_path, params.lidar_height, poses, floors);

    // The mapping runs behind poses.txt: one, or a resumed map's sessions.json.
    // A file that does not fit this poses.txt (readPoses skips a row it cannot
    // parse, which shifts every index after it) is not used at all.
    {
      std::error_code ec;
      std::string why;
      if (
        fs::exists(dir / kSessionsFile, ec) &&
        !readSessions(dir / kSessionsFile, poses.size(), run_starts, why)) {
        out.sessions_warning =
          std::string(kSessionsFile) + " ignored (" + why + "); cleaned as one run";
      }
    }
    runs.runs = run_starts.size();
    out.sessions = runs.runs;
  }

  // ---- Pass 1: hits ----
  //
  // The ray origin is the keyframe (IMU) pose, ~5 cm from the lidar's: under
  // one voxel, so the extrinsic is not applied.
  bool countHits()
  {
    for (size_t i = 0; i < poses.size(); ++i) {
      const PoseLine & p = poses[i];
      const size_t run = runOf(i);
      pcl::PointCloud<pcl::PointXYZI> cloud;
      Eigen::Quaterniond q;
      Eigen::Vector3d t;
      if (!loadPatch(dir, p, cloud, q, t)) {
        ++out.skipped_patches;
        continue;
      }
      const Scan scan = worldScan(cloud, q, t, params);
      const octomap::point3d origin(p.tx, p.ty, p.tz);
      octomap::KeySet hit_keys, clipped_keys;  // once per scan
      for (const auto & w : scan.endpoints) {
        if (params.max_range > 0.0 && (w - origin).norm() > params.max_range) continue;
        octomap::OcTreeKey k;
        if (tree.coordToKeyChecked(w, k)) hit_keys.insert(k);
      }
      for (const auto & w : scan.clipped_hits) {
        octomap::OcTreeKey k;
        if (tree.coordToKeyChecked(w, k)) clipped_keys.insert(k);
      }
      for (const auto & k : hit_keys) {
        Counts & c = countsOf(k);
        ++c.hits;
        if (runs.split()) ++runs.hits[size_t(c.slot) * runs.runs + run];
      }
      for (const auto & k : clipped_keys) ++countsOf(k).clipped;
      out.clipped_rays += scan.clipped_ends.size();
      out.points += scan.endpoints.size() + scan.clipped_ends.size();
      patch_points += cloud.size();
      ++out.keyframes;
      if (progress && !progress("hits", out.keyframes + out.skipped_patches, poses.size())) {
        return false;
      }
    }
    if (out.keyframes == 0) throw InputError("no patch under patches/ could be read");
    return true;
  }

  // ---- Pass 2: misses, and the tree ----
  //
  // After pass 1, not inside it, so a voxel first hit late still gets the
  // misses of earlier scans.
  //
  // With params.octomap each scan also goes into the tree as a discretized
  // insertPointCloud would, reusing this pass's rays. Lazy (inner nodes
  // updated once, before the write) and not pruned along the way, which
  // roughly doubled the time for a modest peak saving. Out of memory drops
  // the tree, never the clean: the 2D map is made from map.pcd.
  bool countMisses()
  {
    size_t done = 0;
    runs.misses.assign(runs.hits.size(), 0);
    ScanCells cells;
    for (size_t i = 0; i < poses.size(); ++i) {
      const PoseLine & p = poses[i];
      const size_t run = runOf(i);
      pcl::PointCloud<pcl::PointXYZI> cloud;
      Eigen::Quaterniond q;
      Eigen::Vector3d t;
      if (loadPatch(dir, p, cloud, q, t)) {
        castScan(
          tree, worldScan(cloud, q, t, params), octomap::point3d(p.tx, p.ty, p.tz),
          params.max_range, cells);
        for (const auto & k : cells.free_cells) {
          auto it = counts.find(k);
          if (it == counts.end()) continue;
          ++it->second.misses;
          if (runs.split()) ++runs.misses[size_t(it->second.slot) * runs.runs + run];
        }
        if (building) {
          try {
            for (const auto & k : cells.free_cells) tree.updateNode(k, false, true);
            for (const auto & k : cells.occupied.keys()) tree.updateNode(k, true, true);
          } catch (const std::bad_alloc &) {
            dropTree("out of memory building the tree; try a coarser voxel_size");
          }
        }
      }
      if (progress && !progress("misses", ++done, poses.size())) return false;
    }
    return true;
  }

  // NaN where no keyframe's floor qualifies (see kStoreyTol above).
  double localFloor(double x, double y, double z)
  {
    const long long k = cellKey(x, y);
    auto it = cell_floors.find(k);
    if (it == cell_floors.end()) {
      const double cx = std::floor(x) + .5, cy = std::floor(y) + .5;
      std::vector<CellFloor> v;
      for (const auto & p : floors) {
        const double d2 = (p.x - cx) * (p.x - cx) + (p.y - cy) * (p.y - cy);
        if (d2 < rad * rad) v.push_back({p.f, d2});
      }
      std::sort(
        v.begin(), v.end(), [](const CellFloor & a, const CellFloor & b) { return a.f < b.f; });
      it = cell_floors.emplace(k, std::move(v)).first;
    }
    const auto & v = it->second;
    auto hi = std::upper_bound(
      v.begin(), v.end(), z + band, [](double val, const CellFloor & c) { return val < c.f; });
    if (hi == v.begin()) return (double)NAN;
    double dmin2 = std::numeric_limits<double>::max(), fnear = NAN;
    for (auto c = v.begin(); c != hi; ++c) {
      if (c->d2 < dmin2) {
        dmin2 = c->d2;
        fnear = c->f;
      }
    }
    // Only where the voxel could be a person on the nearest keyframe's level;
    // higher up, a storey's floor far from its own path must stay floor.
    double reach2 = std::numeric_limits<double>::max();
    if (z <= fnear + maxh) {
      const double reach = std::sqrt(dmin2) + kLevelReach;
      reach2 = reach * reach;
    }
    // The highest level within reach, then its nearest keyframe (the nearest
    // qualifying keyframe is within reach, so there always is one).
    double top = NAN;
    for (auto c = hi; c != v.begin();) {
      --c;
      if (c->d2 <= reach2) {
        top = c->f;
        break;
      }
    }
    double best = std::numeric_limits<double>::max(), fz = NAN;
    for (auto c = hi; c != v.begin();) {
      --c;
      if (c->f < top - kStoreyTol) break;
      if (c->d2 <= reach2 && c->d2 < best) {
        best = c->d2;
        fz = c->f;
      }
    }
    return fz;
  }

  // See kTrackMaxSegment above. Empty with the rule off.
  octomap::KeySet sweptByTrack() const
  {
    octomap::KeySet swept;
    if (params.track_clear_radius > 0.0 && params.track_clear_height > band) {
      const double r = params.track_clear_radius, res = params.voxel_size;
      for (size_t i = 0; i + 1 < poses.size(); ++i) {
        if (runOf(i) != runOf(i + 1)) continue;
        const PoseLine & a = poses[i];
        const PoseLine & b = poses[i + 1];
        const double dx = b.tx - a.tx, dy = b.ty - a.ty, len2 = dx * dx + dy * dy;
        if (len2 > kTrackMaxSegment * kTrackMaxSegment) continue;
        double zlo = a.tz, zhi = a.tz;
        const size_t w0 = i >= kTrackLevelWindow ? i - kTrackLevelWindow : 0;
        const size_t w1 = std::min(poses.size() - 1, i + 1 + kTrackLevelWindow);
        for (size_t j = w0; j <= w1; ++j) {
          zlo = std::min(zlo, poses[j].tz);
          zhi = std::max(zhi, poses[j].tz);
        }
        if (zhi - zlo > kTrackLevelTol) continue;
        const double x0 = std::min(a.tx, b.tx) - r, x1 = std::max(a.tx, b.tx) + r;
        const double y0 = std::min(a.ty, b.ty) - r, y1 = std::max(a.ty, b.ty) + r;
        for (double x = (std::floor(x0 / res) + 0.5) * res; x <= x1; x += res) {
          for (double y = (std::floor(y0 / res) + 0.5) * res; y <= y1; y += res) {
            const double t =
              len2 > 0.0 ? std::clamp(((x - a.tx) * dx + (y - a.ty) * dy) / len2, 0.0, 1.0) : 0.0;
            const double ex = x - (a.tx + t * dx), ey = y - (a.ty + t * dy);
            if (ex * ex + ey * ey > r * r) continue;
            const double floor = a.tz + t * (b.tz - a.tz) - params.lidar_height;
            const double zb = floor + band, zt = floor + params.track_clear_height;
            for (double z = (std::floor(zb / res) + 0.5) * res; z <= zt; z += res) {
              if (z < zb) continue;
              octomap::OcTreeKey k;
              if (tree.coordToKeyChecked(x, y, z, k)) swept.insert(k);
            }
          }
        }
      }
    }
    return swept;
  }

  void classify(const octomap::KeySet & swept)
  {
    const uint32_t track_min_miss = static_cast<uint32_t>(std::max(1, params.dynamic_min_miss));

    auto seenThrough = [&](uint32_t hits, uint32_t misses) {
      return params.dynamic_min_miss > 0 && hits > 0 &&
             misses >= (uint32_t)params.dynamic_min_miss &&
             misses >= params.dynamic_miss_ratio * hits;
    };
    // A resumed map: whether the voxel, seen through over all its runs, stands
    // from some later run on -- hit there by enough scans not to be a one-off
    // (the sparse rule's count) and not seen through by that run or any after
    // it. Something that arrived between two runs does; a person does not, in
    // whichever run they walked; something that left has no hit in a later run
    // to stand on. Counting back from the last run, each step adds one more
    // run's scans to both sides.
    //
    // What it cannot tell apart, like the rule within one run: a person who
    // stood still for every scan a later run took of that place is a thing
    // that arrived.
    auto standsSinceALaterRun = [&](const Counts & c) {
      const uint32_t enough = static_cast<uint32_t>(std::max(1, params.sparse_min_hits));
      uint32_t hits = 0, misses = 0;
      for (size_t r = runs.runs; r-- > 1;) {
        hits += runs.hits[size_t(c.slot) * runs.runs + r];
        misses += runs.misses[size_t(c.slot) * runs.runs + r];
        if (hits >= enough && !seenThrough(hits, misses)) return true;
      }
      return false;
    };
    for (auto & [key, c] : counts) {
      const octomap::point3d v = tree.keyToCoord(key);
      const double fz = localFloor(v.x(), v.y(), v.z());
      bool dynamic = false;
      if (seenThrough(c.hits, c.misses)) {
        dynamic = !std::isnan(fz) && v.z() >= fz + dyn_band && v.z() <= fz + maxh;
        if (dynamic && runs.split() && standsSinceALaterRun(c)) {
          dynamic = false;
          c.session_kept = true;
          ++out.session_kept_voxels;
        }
      }
      const bool on_floor = !std::isnan(fz) && std::fabs(v.z() - fz) <= band;
      c.on_floor = on_floor;
      // On the robot's own path, seen through at least once: removed, and free
      // in the tree (misses > 0), however often it was hit.
      if (
        !dynamic && !c.session_kept && c.misses >= track_min_miss && swept.count(key) &&
        !(runs.split() && standsSinceALaterRun(c))) {
        c.removed = true;
        ++out.track_cleared_voxels;
        continue;
      }
      const bool sparse = !dynamic && !on_floor && params.sparse_min_hits > 1 &&
                          c.hits + c.clipped < (uint32_t)params.sparse_min_hits;
      if (!dynamic && !sparse) continue;
      c.removed = true;
      (dynamic ? out.dynamic_voxels : out.sparse_voxels)++;
    }
  }

  // ---- The tree: cleaned, written, freed ----
  //
  // A removed voxel becomes what it would be without its hits, so the tree
  // never claims more than was seen: free if some ray passed through it
  // (where a person stood), else UNKNOWN (node deleted) -- most sparse voxels
  // are reflections and stray returns, and free would make islands where
  // nothing was observed. Clipped-only voxels were never inserted.
  //
  // A hit floor voxel is set occupied whatever its misses: grazing rays to
  // far floor points count misses along the floor for metres, and the
  // planner would find holes everywhere.
  //
  // So is a voxel a later run put back (session_kept): the earlier runs'
  // misses hold its log-odds at the clamp, which two hits do not lift over
  // the threshold, and the planner would walk through what map.pcd shows.
  //
  // Freed before pass 3 so the tree and the map cloud never coexist.
  bool finishTree()
  {
    if (building && progress && !progress("tree", 0, 0)) return false;
    if (building) {
      try {
        const float free_log = tree.getClampingThresMinLog();
        const float occupied_log = tree.getClampingThresMaxLog();
        for (const auto & [key, c] : counts) {
          if (c.hits == 0) continue;
          if (!c.removed) {
            if (!c.on_floor && !c.session_kept) continue;
            if (c.on_floor) {
              const auto * node = tree.search(key);
              if (node && !tree.isNodeOccupied(node)) ++out.octomap_floor_restored;
            }
            tree.setNodeValue(key, occupied_log, true);
          } else if (c.misses > 0) {
            tree.setNodeValue(key, free_log, true);
          } else {
            tree.deleteNode(key);
            ++out.octomap_unknown_voxels;
          }
        }
        if (params.floor_fill_radius > 0.0) {
          out.octomap_floor_filled = fillFloor(
            tree, counts, floors, params,
            [this](double x, double y, double z) { return localFloor(x, y, z); });
        }
        tree.updateInnerOccupancy();
        // writeBinary converts to max-likelihood and prunes in place, so the
        // counts below are of what was written.
        if (tree.writeBinary(tmpPath(dir, kOctomapFile).string())) {
          for (auto it = tree.begin_leafs(); it != tree.end_leafs(); ++it) {
            ++out.octomap_leaves;
            (tree.isNodeOccupied(*it) ? out.octomap_occupied_leaves : out.octomap_free_leaves)++;
          }
          tree.clear();
        } else {
          dropTree(std::string("cannot write ") + kOctomapFile);
        }
      } catch (const std::bad_alloc &) {
        dropTree("out of memory finishing the tree; try a coarser voxel_size");
      }
    }
    return true;
  }

  // ---- Pass 3: map.pcd without the removed voxels ----
  //
  // The same concatenation pgo's saveMapsCB writes (every patch, poses.txt
  // order, no min_range cut or voxel filter) minus the removed voxels' points.
  // poses.txt's 6 significant digits are sub-millimetre at site scale.
  bool writeMap()
  {
    // Once: grown a keyframe at a time, the map was copied whole for each.
    pcl::PointCloud<pcl::PointXYZI> map;
    map.reserve(patch_points);
    openColour();
    size_t done = 0;
    for (const auto & p : poses) {
      pcl::PointCloud<pcl::PointXYZI> cloud, world;
      Eigen::Quaterniond q;
      Eigen::Vector3d t;
      if (loadPatch(dir, p, cloud, q, t)) {
        const bool frame = colour && loadFrame(p);
        pcl::transformPointCloud(cloud, world, t, q);
        for (size_t i = 0; i < cloud.size(); ++i) {
          // Pass 1's double arithmetic, so a point lands in its counted voxel.
          const auto & b = cloud[i];
          const Eigen::Vector3d body(b.x, b.y, b.z);
          const Eigen::Vector3d w = q * body + t;
          octomap::OcTreeKey key;
          const bool keyed = tree.coordToKeyChecked(w.x(), w.y(), w.z(), key);
          if (keyed) {
            auto it = counts.find(key);
            if (it != counts.end() && it->second.removed) {
              ++out.map_points_removed;
              continue;
            }
          }
          map.push_back(world[i]);
          if (colour) colourPoint(frame, body, b.intensity, keyed ? &key : nullptr);
        }
      }
      if (progress && !progress("map", ++done, poses.size())) return false;
    }
    out.map_points_kept = map.size();
    if (map.empty()) throw std::runtime_error("cleaned map.pcd would be empty");
    if (progress && !progress("write", 0, 0)) return false;
    savePcd(tmpPath(dir, kMapFile), map);
    finishColour(map);
    return true;
  }

  // The renames, last: a clean that was stopped or failed has changed nothing.
  void commit()
  {
    // A newer save replaced poses.txt: don't rename the OLD save's outputs over it.
    if (!(fingerprint(poses_path) == started_from)) {
      throw std::runtime_error("superseded: poses.txt changed during the clean (a newer save)");
    }
    std::error_code ec;
    fs::rename(tmpPath(dir, kMapFile), dir / kMapFile, ec);
    if (ec)
      throw std::runtime_error(std::string("cannot rename ") + kMapFile + ": " + ec.message());
    // The coloured copy goes with the map it was made of, or not at all: one
    // left by an earlier clean holds other points than this map.pcd.
    if (rgb_ready) {
      fs::rename(tmpPath(dir, kMapRgbFile), dir / kMapRgbFile, ec);
      if (ec) {
        dropColour(std::string("cannot rename ") + kMapRgbFile + ": " + ec.message());
      } else {
        out.rgb_written = true;
      }
    }
    if (!out.rgb_written) fs::remove(dir / kMapRgbFile, ec);
    if (building) {
      fs::rename(tmpPath(dir, kOctomapFile), dir / kOctomapFile, ec);
      if (ec) {
        dropTree(std::string("cannot rename ") + kOctomapFile + ": " + ec.message());
      } else {
        out.octomap_written = true;
        // The new tree is the one apply_octomap_edits starts from; the copy it
        // set aside of the old one would have it patch a stale tree.
        fs::remove(dir / edits::kRawOctomapFile, ec);
      }
    }
    out.elapsed_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  }

  bool run()
  {
    readInput();
    if (!countHits() || !countMisses()) return false;
    classify(sweptByTrack());
    if (!finishTree() || !writeMap()) return false;
    commit();
    return true;
  }
};

bool cleanImpl(
  const fs::path & dir, const Params & params, Measurements & out, const Progress & progress)
{
  return Clean(dir, params, out, progress).run();
}

}  // namespace

bool clean(
  const std::filesystem::path & dir, const Params & params, Measurements & out,
  const Progress & progress)
{
  out = Measurements{};
  // NaN compares false with everything: an unset min_range would cut nothing, an unset
  // lidar_height leave every voxel without a floor, and the clean would still "succeed".
  if (const char * key = missingBodyParam(params)) {
    throw std::invalid_argument(
      std::string(key) + " is not set: it is the robot's body and has no default");
  }
  auto removeTmp = [&]() {
    for (const char * name : {kMapFile, kOctomapFile, kMapRgbFile}) {
      std::error_code ec;
      std::filesystem::remove(tmpPath(dir, name), ec);
    }
  };
  try {
    const bool done = cleanImpl(dir, params, out, progress);
    if (!done) removeTmp();
    return done;
  } catch (...) {
    removeTmp();
    throw;
  }
}

}  // namespace syncai_mapping::dynamic_removal
