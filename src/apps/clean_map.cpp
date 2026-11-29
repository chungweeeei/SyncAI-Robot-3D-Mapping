// clean_map <map_dir> [options, see usage()]: the post-save map cleaning for
// one pgo save directory.
//
// pgo_node spawns it after a successful save_maps with save_patches
// (detached, nice 10); by hand, `ros2 run syncai_mapping clean_map
// map/<name>` re-cleans a saved map from its patches. It writes
// map_clean.recipe.json itself, so its outcome survives the node that
// started it.
//
// The parameters are the ones that map's map_clean.recipe.json records (what
// it was last cleaned with: pgo_node's, the robot model's body among them),
// then the options given here. Without a sidecar the robot's body (min range,
// lidar height, track clear height) must be given: it has no default, since
// any default is one robot's and cleans another's map around the wrong floor.
//
// Exit codes: 0 ok, 1 usage, 2 no usable input (poses.txt / patches/),
// 3 clean or write failed, 4 interrupted (SIGTERM / SIGINT).
//
// Not a ROS node: a batch job needs no DDS participant, and it then runs
// anywhere with PCL and OctoMap.

#include <fcntl.h>
#include <sys/file.h>
#include <sys/resource.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <utility>
#include <vector>

#include "syncai_mapping/dynamic_removal/recipe.hpp"
#include "syncai_mapping/dynamic_removal/remover.hpp"

namespace
{

namespace fs = std::filesystem;
namespace dr = syncai_mapping::dynamic_removal;
namespace recipe = syncai_mapping::dynamic_removal::recipe;

volatile std::sig_atomic_t g_stop_signal = 0;

void onStopSignal(int sig)
{
  g_stop_signal = sig;
}

void usage()
{
  std::cerr << "usage: clean_map <map_dir> [--voxel-size 0.1] [--max-range 20] "
               "[--min-range <m>]\n"
               "         [--lidar-height <m>] [--floor-band 0.25] [--floor-band-dynamic 0.1] "
               "[--dynamic-max-height 2.0] "
               "[--floor-radius 10]\n"
               "         [--sparse-min-hits 2] [--dynamic-miss-ratio 2.0] [--dynamic-min-miss 3]\n"
               "         [--track-clear-radius 0.2] [--track-clear-height <m>]\n"
               "         [--clip-below-floor 1] [--octomap 0] [--floor-fill-radius 3]\n"
               "         [--nice 0] [--lock /dev/shm/syncai_pgo/clean_map.lock|none] "
               "[--started-at <ISO-8601 UTC>]\n"
               "Every value not given is the one <map_dir>/map_clean.recipe.json records, "
               "else the one shown.\n"
               "--min-range, --lidar-height and --track-clear-height are the robot's body and "
               "have no default.\n";
}

bool parseDouble(const std::string & s, double & out)
{
  try {
    size_t used = 0;
    out = std::stod(s, &used);
    return used == s.size();
  } catch (const std::exception &) {
    return false;
  }
}

// Best effort: failing either only costs politeness.
void lowerPriority(int nice_value)
{
  if (nice_value != 0 && setpriority(PRIO_PROCESS, 0, nice_value) != 0) {
    std::cerr << "[clean_map] setpriority(" << nice_value << "): " << std::strerror(errno) << "\n";
  }
  // Be the OOM killer's first choice: otherwise it picks the largest RSS,
  // which can be pgo_node holding an unsaved map. Needs no privilege.
  std::ofstream("/proc/self/oom_score_adj") << 500;
}

// Serialise cleans per host: two at once would double the peak memory.
// /dev/shm is shared by every container (`ipc: host`), so this is one lock
// per host. Returns the held fd, -1 when running unlocked (an uncreatable
// lock is a warning, not a failure), -2 when stopped while waiting.
int takeLock(const std::string & lock_path)
{
  if (lock_path == "none") return -1;
  std::error_code ec;
  fs::create_directories(fs::path(lock_path).parent_path(), ec);
  const int fd = open(lock_path.c_str(), O_RDWR | O_CREAT | O_CLOEXEC, 0666);
  if (fd < 0) {
    std::cerr << "[clean_map] cannot open lock " << lock_path << " (" << std::strerror(errno)
              << "); running unlocked\n";
    return -1;
  }
  if (flock(fd, LOCK_EX | LOCK_NB) == 0) return fd;
  std::cout << "[clean_map] another clean_map holds " << lock_path << "; waiting" << std::endl;
  // The stop handlers have no SA_RESTART, so a SIGTERM here is an EINTR.
  while (flock(fd, LOCK_EX) != 0) {
    if (errno != EINTR || g_stop_signal != 0) {
      close(fd);
      return g_stop_signal != 0 ? -2 : -1;
    }
  }
  return fd;
}

// What the command line gives besides the map directory and the parameters.
struct RunOptions
{
  int nice_value = 0;
  std::string lock_path = "/dev/shm/syncai_pgo/clean_map.lock";
  std::string started_at;
};

// One "--option value" laid over `params` / `run`; false for an option this
// build does not know or a value it cannot take.
bool applyOption(
  const std::string & a, const std::string & v, dr::Params & params, RunOptions & run)
{
  double d = 0.0;
  bool good = true;
  if (a == "--voxel-size") {
    good = parseDouble(v, params.voxel_size) && params.voxel_size > 0.0;
  } else if (a == "--max-range") {
    good = parseDouble(v, params.max_range);
  } else if (a == "--min-range") {
    good = parseDouble(v, params.min_range);
  } else if (a == "--lidar-height") {
    good = parseDouble(v, params.lidar_height);
  } else if (a == "--floor-band") {
    good = parseDouble(v, params.floor_band);
  } else if (a == "--floor-band-dynamic") {
    good = parseDouble(v, params.floor_band_dynamic);
  } else if (a == "--dynamic-max-height") {
    good = parseDouble(v, params.dynamic_max_height);
  } else if (a == "--floor-radius") {
    good = parseDouble(v, params.floor_radius);
  } else if (a == "--sparse-min-hits") {
    good = parseDouble(v, d) && d == static_cast<int>(d);
    params.sparse_min_hits = static_cast<int>(d);
  } else if (a == "--dynamic-miss-ratio") {
    good = parseDouble(v, params.dynamic_miss_ratio) && params.dynamic_miss_ratio > 0.0;
  } else if (a == "--dynamic-min-miss") {
    good = parseDouble(v, d) && d == static_cast<int>(d);
    params.dynamic_min_miss = static_cast<int>(d);
  } else if (a == "--track-clear-radius") {
    good = parseDouble(v, params.track_clear_radius);
  } else if (a == "--track-clear-height") {
    good = parseDouble(v, params.track_clear_height);
  } else if (a == "--clip-below-floor") {
    good = (v == "0" || v == "1");
    params.clip_below_floor = (v == "1");
  } else if (a == "--octomap") {
    good = (v == "0" || v == "1");
    params.octomap = (v == "1");
  } else if (a == "--floor-fill-radius") {
    good = parseDouble(v, params.floor_fill_radius);
  } else if (a == "--nice") {
    good = parseDouble(v, d) && d == static_cast<int>(d);
    run.nice_value = static_cast<int>(d);
  } else if (a == "--lock") {
    run.lock_path = v;
  } else if (a == "--started-at") {
    run.started_at = v;
  } else {
    good = false;
  }
  return good;
}

// "lidar_height" -> "--lidar-height".
std::string optionOf(const char * key)
{
  std::string option = std::string("--") + key;
  for (char & c : option) {
    if (c == '_') c = '-';
  }
  return option;
}

}  // namespace

int main(int argc, char ** argv)
{
  std::string dir_arg;
  std::vector<std::pair<std::string, std::string>> options;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "-h" || a == "--help") {
      usage();
      return 0;
    }
    if (a.rfind("--", 0) != 0) {
      if (!dir_arg.empty()) {
        usage();
        return 1;
      }
      dir_arg = a;
      continue;
    }
    if (i + 1 >= argc) {
      usage();
      return 1;
    }
    options.emplace_back(a, argv[++i]);
  }
  // Judged once on their own, so a bad option is a usage error whatever the
  // directory turns out to be; laid over the map's own parameters below.
  {
    dr::Params probe;
    RunOptions probe_run;
    for (const auto & [a, v] : options) {
      if (!applyOption(a, v, probe, probe_run)) {
        std::cerr << "[clean_map] bad option " << a << " " << v << "\n";
        usage();
        return 1;
      }
    }
  }
  if (dir_arg.empty()) {
    usage();
    return 1;
  }
  const fs::path dir(dir_arg);
  if (!fs::is_directory(dir)) {
    std::cerr << "[clean_map] " << dir << " is not a directory\n";
    return 2;
  }

  // The map's own parameters first, then what was asked for here. Read before
  // anything below writes the sidecar: the first "converting" replaces it.
  dr::Params params;
  RunOptions run;
  std::string no_sidecar;
  const bool from_sidecar = recipe::readParams(dir, params, no_sidecar);
  for (const auto & [a, v] : options) applyOption(a, v, params, run);
  if (const char * key = dr::missingBodyParam(params)) {
    std::cerr << "[clean_map] " << optionOf(key) << " is not set"
              << (from_sidecar ? std::string(", and ") + recipe::kSidecarFile + " records none"
                               : " (" + no_sidecar + " to take it from)")
              << ". It is the robot's body and has no default: give --min-range, --lidar-height "
                 "and --track-clear-height (params/models/<robot_model>.yaml has the robot's).\n";
    return 1;
  }
  std::cout << "[clean_map] parameters: "
            << (from_sidecar ? std::string(recipe::kSidecarFile) + "'s" : "the defaults") << ", "
            << options.size() << " option(s) on top" << std::endl;
  const int nice_value = run.nice_value;
  const std::string lock_path = run.lock_path;
  std::string started_at = run.started_at;

  // The pane stdout/stderr came from may be gone (a mode switch kills the
  // session): a write to a dead pty must be an ignorable EIO, not a SIGPIPE.
  std::signal(SIGPIPE, SIG_IGN);
  struct sigaction sa
  {
  };
  sa.sa_handler = onStopSignal;
  sigemptyset(&sa.sa_mask);
  sa.sa_flags = 0;  // no SA_RESTART: see takeLock
  sigaction(SIGTERM, &sa, nullptr);
  sigaction(SIGINT, &sa, nullptr);
  lowerPriority(nice_value);

  if (started_at.empty()) started_at = recipe::isoUtcNow();
  auto writeFailed = [&](const std::string & error) {
    try {
      recipe::writeAtomic(dir, recipe::failed(params, started_at, recipe::isoUtcNow(), error));
    } catch (const std::exception & e) {
      std::cerr << "[clean_map] " << e.what() << "\n";
    }
    std::cerr << "[clean_map] FAILED: " << error << std::endl;
  };
  try {
    // Even when pgo_node already wrote it: a hand run has nobody else to, and
    // these are the params in force.
    recipe::writeAtomic(dir, recipe::converting(params, started_at));
  } catch (const std::exception & e) {
    std::cerr << "[clean_map] " << e.what() << "; nothing to report into, giving up\n";
    return 3;
  }

  const int lock_fd = takeLock(lock_path);
  if (lock_fd == -2) {
    writeFailed("interrupted while waiting for another clean");
    return 4;
  }
  // Again after the lock: the previous holder may have been a stopped clean of
  // this directory whose "failed: interrupted" landed after ours.
  try {
    recipe::writeAtomic(dir, recipe::converting(params, started_at));
  } catch (const std::exception & e) {
    std::cerr << "[clean_map] " << e.what() << "\n";
  }

  std::cout << "[clean_map] cleaning " << dir.string() << " at " << params.voxel_size
            << " m (max range " << params.max_range << " m)" << std::endl;
  dr::Measurements m;
  int rc = 0;
  // The sidecar is all a console can read of a detached clean, so how far it
  // is goes there. On a new stage at once (the two with nothing to count are
  // one call each), else once a second: every mark is a file and a rename.
  std::string marked_stage;
  auto marked_at = std::chrono::steady_clock::time_point{};
  auto markProgress = [&](const char * stage, size_t done, size_t total) {
    const auto now = std::chrono::steady_clock::now();
    if (stage == marked_stage && now - marked_at < std::chrono::seconds(1)) return;
    const double fraction = recipe::overallFraction(stage, done, total);
    if (fraction < 0.0) return;
    marked_stage = stage;
    marked_at = now;
    try {
      recipe::writeAtomic(dir, recipe::converting(params, started_at, stage, fraction));
    } catch (const std::exception & e) {
      // A mark that did not land costs the bar a step, never the clean.
      std::cerr << "[clean_map] " << e.what() << "\n";
    }
  };
  try {
    const bool done = dr::clean(dir, params, m, [&](const char * stage, size_t done, size_t total) {
      if (total == 0) {
        std::cout << "[clean_map] " << stage << std::endl;
      } else if (done % 100 == 0) {
        std::cout << "[clean_map] " << stage << " " << done << "/" << total << " keyframes"
                  << std::endl;
      }
      // Not once stopped: a save into this directory stops this clean and
      // writes its own "converting", which a late mark would put ours over.
      if (g_stop_signal != 0) return false;
      markProgress(stage, done, total);
      return true;
    });
    if (!done) {
      writeFailed(
        std::string("interrupted (") + (g_stop_signal == SIGINT ? "SIGINT" : "SIGTERM") + ")");
      rc = 4;
    } else {
      try {
        recipe::writeAtomic(dir, recipe::ok(params, started_at, recipe::isoUtcNow(), m));
      } catch (const std::exception & e) {
        std::cerr << "[clean_map] map.pcd written but " << e.what() << "\n";
        rc = 3;
      }
      std::cout << "[clean_map] DONE keyframes=" << m.keyframes << " skipped=" << m.skipped_patches
                << " points=" << m.points << " sessions=" << m.sessions
                << " dynamic_voxels=" << m.dynamic_voxels
                << " session_kept_voxels=" << m.session_kept_voxels
                << " track_cleared_voxels=" << m.track_cleared_voxels
                << " sparse_voxels=" << m.sparse_voxels
                << " map_points_removed=" << m.map_points_removed
                << " map_points_kept=" << m.map_points_kept << " clipped_rays=" << m.clipped_rays
                << " octomap_leaves=" << m.octomap_leaves
                << " (occupied=" << m.octomap_occupied_leaves << " free=" << m.octomap_free_leaves
                << ") octomap_unknown_voxels=" << m.octomap_unknown_voxels
                << " octomap_floor_restored=" << m.octomap_floor_restored
                << " octomap_floor_filled=" << m.octomap_floor_filled << " in " << m.elapsed_s
                << " s" << std::endl;
      if (!m.sessions_warning.empty()) {
        std::cerr << "[clean_map] " << m.sessions_warning << std::endl;
      }
      if (params.octomap && !m.octomap_written) {
        std::cerr << "[clean_map] map.pcd cleaned but no " << dr::kOctomapFile << ": "
                  << m.octomap_error << std::endl;
      }
    }
  } catch (const dr::InputError & e) {
    writeFailed(e.what());
    rc = 2;
  } catch (const std::bad_alloc &) {
    writeFailed("out of memory; try a coarser resolution or a shorter max range");
    rc = 3;
  } catch (const std::exception & e) {
    writeFailed(e.what());
    rc = 3;
  }
  if (lock_fd >= 0) close(lock_fd);
  return rc;
}
