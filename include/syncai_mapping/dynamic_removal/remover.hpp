#ifndef SYNCAI_MAPPING__DYNAMIC_REMOVAL__REMOVER_HPP_
#define SYNCAI_MAPPING__DYNAMIC_REMOVAL__REMOVER_HPP_

// The post-save map cleaning: ray-cast a pgo save directory (patches/ +
// poses.txt) keyframe by keyframe and rewrite map.pcd without people and
// one-off returns. Run by clean_map (src/apps/clean_map.cpp); the README's "Cleaning
// map.pcd" has the rules and the process model.
//
// Offline on purpose: a voxel is a person only once a LATER scan sees through
// it, and judging needs the final loop-closed poses (before closure a
// revisited wall is offset and would be deleted). Both exist only after the
// save.
//
// With Params::octomap it also writes octomap.bt for syncai_global_planner's
// Octo3D; the misses pass already ray-casts every scan, so the tree costs
// memory, not a second ray-cast.
//
// A resumed map (sessions.json beside poses.txt, more than one mapping run)
// is judged run by run where the runs disagree: see dynamic_miss_ratio.
//
// No OctoMap or PCL header here: pgo_node includes this for Params and the
// file names and links neither library.

#include <array>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <functional>
#include <limits>
#include <stdexcept>
#include <string>
#include <variant>

namespace syncai_mapping::dynamic_removal
{

// Replaced by the clean via .tmp + rename (an open reader keeps the old file).
// patches/ stay raw: they are the input, so a rerun is idempotent.
inline constexpr const char * kMapFile = "map.pcd";
// With Params::octomap, beside map.pcd (.tmp + rename). Holds free as well as
// occupied, since a planner must tell observed-free from never-seen (unknown,
// no node). A voxel removed from map.pcd is free if a ray passed through it,
// else unknown.
inline constexpr const char * kOctomapFile = "octomap.bt";
// For a map saved with camera frames (images.json): map.pcd's points, in its
// order, with a colour each (x y z rgb). Never read by navigation, and never a
// reason for the clean to fail.
inline constexpr const char * kMapRgbFile = "map_rgb.pcd";

// <dir>/<name>.tmp: what a file here is written as before it is renamed over
// <name>, and what a new save removes of a clean it stopped.
inline std::filesystem::path tmpPath(const std::filesystem::path & dir, const char * name)
{
  return dir / (std::string(name) + ".tmp");
}

// One field per CLI flag, per pgo_node ROS parameter (map_clean_<name>) and
// per key of the sidecar's "params" (kParamFields below). Defaults are
// mapping_params.yaml's, except the three that are the robot's body
// (min_range, lidar_height, track_clear_height): those have none. They differ
// per robot model (params/models/<robot_model>.yaml), and a default here was
// the G23's, which a clean of another robot's map ran on without a word: its
// floor 12 cm off on an M20. Unset is NaN; see missingBodyParam().
struct Params
{
  // Voxel edge (m): the unit a point is judged in.
  double voxel_size = 0.1;
  // Judging range (m), not the lidar's. A point beyond it counts no hit and
  // its ray counts misses only up to here; it is KEPT unless a closer scan
  // classified its voxel. Below the sensor's reach because far returns are
  // too sparse for the sparse rule and long rays turn angular error into
  // misses through real structure.
  double max_range = 20.0;
  // Returns closer than this (m) are the robot's body: ignored, and kept.
  // The robot's body: no default.
  double min_range = std::numeric_limits<double>::quiet_NaN();
  // Lidar origin above the floor (m); a keyframe's z minus this is its floor.
  // The robot's body: no default.
  double lidar_height = std::numeric_limits<double>::quiet_NaN();
  // +- m around the local floor where the sparse rule does not apply: the
  // floor is sampled thinly, so a single hit is the norm there, and grazing
  // rays carve real floor voxels "free".
  double floor_band = 0.25;
  // The dynamic rule's narrower exemption (m above the local floor): feet and
  // ankles sit inside floor_band, and left in map.pcd they become blocked
  // discs on the robot's own track. The floor itself lies within a voxel of
  // the local floor, so it stays exempt against grazing rays.
  double floor_band_dynamic = 0.10;
  // People are looked for up to floor + dynamic_max_height (m).
  double dynamic_max_height = 2.0;
  // The local floor comes from keyframes within this radius (m) of a 1 m cell.
  double floor_radius = 10.0;

  // Counts are per scan (a keyframe hits or crosses a voxel at most once),
  // never per ray, which would scale with 1/range^2.
  //
  // A voxel hit by fewer than sparse_min_hits keyframes is "sparse": smear, an
  // edge return, a reflection (real wall voxels are hit by several). <= 1
  // turns this off.
  int sparse_min_hits = 2;
  // A voxel hit H >= 1 times and passed through M times is "dynamic" when
  // M >= dynamic_min_miss and M >= dynamic_miss_ratio * H, and it lies between
  // floor + floor_band_dynamic and floor + dynamic_max_height: a person, hit
  // by a scan or two and seen through by the rest. 2.0 is about OctoMap's own
  // hit / miss log-odds ratio. Thin static structure (a handrail, a chair leg)
  // has the same signature; measure dynamic_voxels before tightening this.
  // dynamic_min_miss <= 0 turns this off.
  //
  // Across the runs of a resumed map that count alone is wrong one way round:
  // a shelf put there between two runs is hit by the new run's few keyframes
  // and "seen through" by every old one that looked at the empty spot, and
  // went from map.pcd and, free, from the tree the planner walks on. So a
  // dynamic voxel is kept when it STANDS FROM SOME LATER RUN ON: counting only
  // that run and the ones after it, at least sparse_min_hits hits and not
  // dynamic by the rule above. What left between two runs is still removed
  // (no later hit to stand on), and so is a person, in whichever run. One run
  // (no sessions.json) is judged exactly as before.
  double dynamic_miss_ratio = 2.0;
  int dynamic_min_miss = 3;
  // The mapping robot's own path. Where the robot walked, its body was: within
  // track_clear_radius (m) of the track, between floor + floor_band and floor
  // + track_clear_height (m), nothing stood for good. A voxel hit there that
  // at least dynamic_min_miss scans (and at least one) also saw through is
  // removed however often it was hit: someone who stood on the path after the
  // robot had passed, a door shut on another pass. The dynamic rule cannot
  // take those: they were seen standing about as often as seen through
  // (README, "Cleaning map.pcd", has the case this was written for).
  //
  // The radius is under the body's half-width, so a wall beside the track
  // stays with the passes some 0.1 m apart; the band starts above the floor
  // band, so a kerb or a tread the track's height wobbles over stays; and
  // only level stretches of track count (within 0.1 m over 8 keyframes either
  // side), so stairs and their landings, where a keyframe's floor is not the
  // floor under it, are left to the other rules. track_clear_height is the
  // planner's body_clearance: what the robot passed under is cleared up to
  // there, since the robot did pass. A resumed map's voxel that stands from a
  // later run on (see above) is not cleared: a run's path says nothing about
  // what arrived after it. track_clear_radius <= 0 turns this off.
  double track_clear_radius = 0.2;
  // The robot's body: no default.
  double track_clear_height = std::numeric_limits<double>::quiet_NaN();
  // Rays that would pass more than (floor_band - voxel_size) below their own
  // keyframe's floor stop there, and their returns count as "clipped" rather
  // than hits: specular reflections off a glossy floor, whose rays would
  // otherwise count misses under the floor. A clipped return still counts
  // toward sparse_min_hits, so a one-off reflection goes while a lower level
  // seen from many keyframes (stairs down) stays.
  bool clip_below_floor = true;
  // Also write kOctomapFile at voxel_size; a hit floor voxel stays occupied,
  // since grazing rays would otherwise carve the floor away. The tree is most
  // of the clean's memory; out of memory drops it (octomap_error says so) and
  // map.pcd is still cleaned.
  bool octomap = false;
  // Floor inferred in the tree (not in map.pcd) up to this far (m) from a
  // keyframe on the same level; <= 0 turns it off. The lidar barely samples
  // the floor in the shadows of shelves and walls, and a legged robot's
  // planner needs ground under every step. remover.cpp's fillFloor has the
  // rules.
  double floor_fill_radius = 3.0;
};

// Every field of Params by its key, in the order the sidecar's "params" lists
// them. The one list of them: the sidecar's writer and reader, clean_map's
// options (--<key>, dashes for underscores), pgo_node's ROS parameters
// (map_clean_<key>) and the command line it spawns clean_map with all go
// through it (recipe.cpp, param_text.hpp), so a field added to Params and
// here is in every one of them.
struct ParamField
{
  const char * key;
  std::variant<double Params::*, int Params::*, bool Params::*> member;
};
inline const std::array<ParamField, 16> kParamFields = {{
  {"voxel_size", &Params::voxel_size},
  {"max_range", &Params::max_range},
  {"min_range", &Params::min_range},
  {"lidar_height", &Params::lidar_height},
  {"floor_band", &Params::floor_band},
  {"floor_band_dynamic", &Params::floor_band_dynamic},
  {"dynamic_max_height", &Params::dynamic_max_height},
  {"floor_radius", &Params::floor_radius},
  {"sparse_min_hits", &Params::sparse_min_hits},
  {"dynamic_miss_ratio", &Params::dynamic_miss_ratio},
  {"dynamic_min_miss", &Params::dynamic_min_miss},
  {"track_clear_radius", &Params::track_clear_radius},
  {"track_clear_height", &Params::track_clear_height},
  {"clip_below_floor", &Params::clip_below_floor},
  {"octomap", &Params::octomap},
  {"floor_fill_radius", &Params::floor_fill_radius},
}};

// The first of the robot's body parameters that is still unset, by its key
// ("min_range", "lidar_height", "track_clear_height"); nullptr when all three
// are set. Whoever fills a Params asks before using it, and clean() refuses
// one that fails this.
inline const char * missingBodyParam(const Params & p)
{
  if (std::isnan(p.min_range)) return "min_range";
  if (std::isnan(p.lidar_height)) return "lidar_height";
  if (std::isnan(p.track_clear_height)) return "track_clear_height";
  return nullptr;
}

struct Measurements
{
  size_t keyframes = 0;        // patches read
  size_t skipped_patches = 0;  // poses.txt lines whose patch could not be read
  size_t points = 0;           // points judged (after the min_range cut)
  size_t clipped_rays = 0;     // rays stopped at the floor
  // Mapping runs the clean told apart: sessions.json's, or 1 without the file
  // or with one that does not fit poses.txt (sessions_warning says why).
  size_t sessions = 1;
  std::string sessions_warning;
  size_t dynamic_voxels = 0;
  // Voxels dynamic over all runs and kept because they stand from a later
  // run on (not counted in dynamic_voxels). 0 for one run.
  size_t session_kept_voxels = 0;
  // Voxels removed for standing on the robot's own path (track_clear_radius),
  // not counted in dynamic_voxels.
  size_t track_cleared_voxels = 0;
  size_t sparse_voxels = 0;
  size_t map_points_removed = 0;
  size_t map_points_kept = 0;
  // The tree as written (after pruning); zero without Params::octomap.
  bool octomap_written = false;
  size_t octomap_leaves = 0;
  size_t octomap_occupied_leaves = 0;
  size_t octomap_free_leaves = 0;
  size_t octomap_unknown_voxels = 0;  // removed voxels no ray passed through: deleted
  size_t octomap_floor_restored = 0;  // hit floor voxels the misses had made free
  size_t octomap_floor_filled = 0;    // floor voxels inferred (floor_fill_radius)
  std::string octomap_error;          // why a requested tree was not written; "" otherwise
  // map_rgb.pcd; all zero for a map saved without camera frames.
  bool rgb_written = false;
  size_t rgb_keyframes = 0;  // keyframes whose camera frame was read
  // Share of the frame that colours nothing: what moves with the camera (lens
  // barrel, the robot's own body), found in the frames. 0 = none.
  double rgb_image_masked = 0.0;
  size_t rgb_points_seen = 0;    // kept points coloured by their own keyframe's frame
  size_t rgb_points_filled = 0;  // the others that took their voxel's colour (the rest: grey)
  // The least and the most a frame was brightened to agree with the frames
  // that saw the same places (1 = as the camera exposed it).
  double rgb_gain_min = 0.0, rgb_gain_max = 0.0;
  // Mean over the voxels of the spread (standard deviation, 0-255) of the
  // brightness their points were given: lowest when the frames are taken at
  // their keyframes' own moment, so image_latency_sec is tuned by it.
  double rgb_color_std = 0.0;
  std::string rgb_error;  // why a map with camera frames got no map_rgb.pcd; "" otherwise
  double elapsed_s = 0.0;
};

// Every field of Measurements by its key in the sidecar's "measurements", in
// that document's order: what recipe::ok() writes and clean_map's DONE line
// prints. The two sentences are written only when there is one.
struct MeasurementField
{
  const char * key;
  std::variant<
    size_t Measurements::*, bool Measurements::*, double Measurements::*,
    std::string Measurements::*>
    member;
};
inline const std::array<MeasurementField, 30> kMeasurementFields = {{
  {"keyframes", &Measurements::keyframes},
  {"skipped_patches", &Measurements::skipped_patches},
  {"points", &Measurements::points},
  {"clipped_rays", &Measurements::clipped_rays},
  {"sessions", &Measurements::sessions},
  {"sessions_warning", &Measurements::sessions_warning},
  {"dynamic_voxels", &Measurements::dynamic_voxels},
  {"session_kept_voxels", &Measurements::session_kept_voxels},
  {"track_cleared_voxels", &Measurements::track_cleared_voxels},
  {"sparse_voxels", &Measurements::sparse_voxels},
  {"map_points_removed", &Measurements::map_points_removed},
  {"map_points_kept", &Measurements::map_points_kept},
  {"octomap_written", &Measurements::octomap_written},
  {"octomap_leaves", &Measurements::octomap_leaves},
  {"octomap_occupied_leaves", &Measurements::octomap_occupied_leaves},
  {"octomap_free_leaves", &Measurements::octomap_free_leaves},
  {"octomap_unknown_voxels", &Measurements::octomap_unknown_voxels},
  {"octomap_floor_restored", &Measurements::octomap_floor_restored},
  {"octomap_floor_filled", &Measurements::octomap_floor_filled},
  {"octomap_error", &Measurements::octomap_error},
  {"rgb_written", &Measurements::rgb_written},
  {"rgb_keyframes", &Measurements::rgb_keyframes},
  {"rgb_image_masked", &Measurements::rgb_image_masked},
  {"rgb_points_seen", &Measurements::rgb_points_seen},
  {"rgb_points_filled", &Measurements::rgb_points_filled},
  {"rgb_gain_min", &Measurements::rgb_gain_min},
  {"rgb_gain_max", &Measurements::rgb_gain_max},
  {"rgb_color_std", &Measurements::rgb_color_std},
  {"rgb_error", &Measurements::rgb_error},
  {"elapsed_s", &Measurements::elapsed_s},
}};

// (stage, keyframes done in it, keyframes in poses.txt) -> keep going? Stages
// "hits", "misses", "map", called per keyframe; false stops the clean with
// map.pcd untouched and clean() returns false. "tree" (with Params::octomap,
// between "misses" and "map") and "write" (last) are called once as they
// start, with 0 of 0: they have no keyframes to count. recipe.hpp's
// overallFraction holds each stage's share of the whole, so a stage added
// here is added there.
using Progress = std::function<bool(const char *, size_t, size_t)>;

// No poses.txt or no readable patch; its own type so the CLI exits 2, not 3.
class InputError : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};

// Replace <dir>/map.pcd (and with Params::octomap write octomap.bt; for a map
// with images.json, map_rgb.pcd) from poses.txt + patches/, via .tmp + rename;
// .tmp files are removed on failure.
// A save into dir mid-clean changes poses.txt's fingerprint and fails this
// one ("superseded") rather than rename the OLD save's outputs over it.
// Throws InputError or std::runtime_error naming files relative to dir only:
// what() lands in the sidecar, which must hold no absolute path. Throws
// std::invalid_argument, before anything is read, for params whose
// missingBodyParam() is not nullptr.
bool clean(
  const std::filesystem::path & dir, const Params & params, Measurements & out,
  const Progress & progress = {});

}  // namespace syncai_mapping::dynamic_removal

#endif  // SYNCAI_MAPPING__DYNAMIC_REMOVAL__REMOVER_HPP_
