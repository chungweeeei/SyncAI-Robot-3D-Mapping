#ifndef SYNCAI_MAPPING__MAP_CLEAN_LAUNCHER_HPP_
#define SYNCAI_MAPPING__MAP_CLEAN_LAUNCHER_HPP_

// The clean_map processes pgo_node starts after a save: spawned detached,
// reaped when they end, stopped when a new save replaces their input. What
// they are started with and what is logged of them is pgo_node's; what is
// here needs no ROS, so the unit tests link it (test_map_clean_launcher).
//
// A child process, not a thread:
//   - Memory: its voxel hash map (hundreds of MB) goes back to the OS at exit,
//     and its oom_score_adj 500 makes it, not the node, the OOM victim.
//   - Lifetime: a mode switch SIGHUPs the node's pane right after a save; a
//     session of its own lets the clean survive that.
//   - One entry point: the same executable is the by-hand re-clean.

#include <sys/types.h>

#include <chrono>
#include <filesystem>
#include <string>
#include <vector>

namespace syncai_mapping
{

class MapCleanLauncher
{
public:
  // A clean spawned and not yet reaped.
  struct Child
  {
    pid_t pid;
    std::filesystem::path dir;
    std::chrono::steady_clock::time_point started;
  };

  // How a child ended, as reap() found it.
  struct Outcome
  {
    enum class Kind {
      kFinished,   // exit 0
      kExited,     // exit `code` != 0: the sidecar has the reason
      kSignalled,  // killed by signal `code` (0 if not known): the sidecar is left at converting
      kLost,       // waitpid failed with errno `code` (ECHILD: SIGCHLD is ignored here)
    };
    Child child;
    Kind kind;
    int code;
    double seconds;  // since it was spawned
  };

  // Start args[0] with `args` as its argv, detached: its own session
  // (POSIX_SPAWN_SETSID), the signals a shell may have left ignored back at
  // their defaults and none blocked, stdout / stderr inherited. posix_spawn,
  // not fork(): a fork()ed multithreaded process may only call
  // async-signal-safe functions before exec. Returns 0 and records the child
  // under `dir`, or the errno of the failure.
  int spawn(const std::vector<std::string> & args, const std::filesystem::path & dir, pid_t & pid);

  // waitpid(WNOHANG) every child; those that ended, which are no longer
  // children() afterwards.
  std::vector<Outcome> reap();

  // SIGTERM every child still running on `dir`; the pids it was sent to. Not
  // waited for: clean_map's poses.txt fingerprint keeps a stopped clean from
  // renaming over a newer save. A child not yet reaped cannot have had its
  // pid recycled.
  std::vector<pid_t> stopFor(const std::filesystem::path & dir) const;

  const std::vector<Child> & children() const { return m_children; }

  // Remove an earlier save's sidecar, octomap.bt (and the copy
  // apply_octomap_edits set aside of it) and a stopped clean's .tmp files
  // from `dir`: their input (patches/, poses.txt) is about to be replaced.
  // map.pcd is the save's own to rewrite, and octomap_edits.json stays, like
  // keepout.json: hand-marked, and the operator's to redraw.
  static void removeOutputs(const std::filesystem::path & dir);

private:
  std::vector<Child> m_children;
};

}  // namespace syncai_mapping

#endif  // SYNCAI_MAPPING__MAP_CLEAN_LAUNCHER_HPP_
