#include "syncai_mapping/map_clean_launcher.hpp"

#include <signal.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

#include <cerrno>
#include <system_error>

#include "syncai_mapping/dynamic_removal/edits.hpp"
#include "syncai_mapping/dynamic_removal/recipe.hpp"
#include "syncai_mapping/dynamic_removal/remover.hpp"

extern char ** environ;

namespace syncai_mapping
{

int MapCleanLauncher::spawn(
  const std::vector<std::string> & args, const std::filesystem::path & dir, pid_t & pid)
{
  std::vector<std::string> owned = args;
  std::vector<char *> argv;
  for (auto & a : owned) argv.push_back(a.data());
  argv.push_back(nullptr);

  // SETSIGDEF also resets signals IGNORED here (exec keeps those); SETSIGMASK clears this
  // thread's blocked set.
  posix_spawnattr_t attr;
  posix_spawnattr_init(&attr);
  sigset_t defaults, none;
  sigemptyset(&defaults);
  for (const int sig : {SIGINT, SIGTERM, SIGHUP, SIGQUIT, SIGPIPE, SIGCHLD}) {
    sigaddset(&defaults, sig);
  }
  sigemptyset(&none);
  posix_spawnattr_setsigdefault(&attr, &defaults);
  posix_spawnattr_setsigmask(&attr, &none);
  posix_spawnattr_setflags(
    &attr, POSIX_SPAWN_SETSID | POSIX_SPAWN_SETSIGDEF | POSIX_SPAWN_SETSIGMASK);
  pid = 0;
  const int rc = posix_spawn(&pid, owned[0].c_str(), nullptr, &attr, argv.data(), environ);
  posix_spawnattr_destroy(&attr);
  if (rc == 0) m_children.push_back({pid, dir, std::chrono::steady_clock::now()});
  return rc;
}

std::vector<MapCleanLauncher::Outcome> MapCleanLauncher::reap()
{
  std::vector<Outcome> ended;
  for (auto it = m_children.begin(); it != m_children.end();) {
    int st = 0;
    const pid_t r = waitpid(it->pid, &st, WNOHANG);
    if (r == 0) {
      ++it;
      continue;
    }
    Outcome outcome{*it, Outcome::Kind::kFinished, 0, 0.0};
    outcome.seconds =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - it->started).count();
    if (r < 0) {
      outcome.kind = Outcome::Kind::kLost;
      outcome.code = errno;
    } else if (WIFEXITED(st) && WEXITSTATUS(st) == 0) {
      outcome.kind = Outcome::Kind::kFinished;
    } else if (WIFEXITED(st)) {
      outcome.kind = Outcome::Kind::kExited;
      outcome.code = WEXITSTATUS(st);
    } else {
      outcome.kind = Outcome::Kind::kSignalled;
      outcome.code = WIFSIGNALED(st) ? WTERMSIG(st) : 0;
    }
    ended.push_back(outcome);
    it = m_children.erase(it);
  }
  return ended;
}

std::vector<pid_t> MapCleanLauncher::stopFor(const std::filesystem::path & dir) const
{
  std::vector<pid_t> stopped;
  std::error_code ec;
  const auto target = std::filesystem::weakly_canonical(dir, ec);
  for (const Child & child : m_children) {
    std::error_code cec;
    if (std::filesystem::weakly_canonical(child.dir, cec) != target) continue;
    if (kill(child.pid, SIGTERM) == 0) stopped.push_back(child.pid);
  }
  return stopped;
}

void MapCleanLauncher::removeOutputs(const std::filesystem::path & dir)
{
  namespace dr = dynamic_removal;
  std::error_code ec;
  std::filesystem::remove(dir / dr::recipe::kSidecarFile, ec);
  // A killed clean's half-written map.pcd (map.pcd itself is rewritten by the save, through its
  // own map.pcd.save.tmp).
  std::filesystem::remove(dr::tmpPath(dir, dr::kMapFile), ec);
  // An old octomap.bt would describe the previous run, and so would the copy
  // apply_octomap_edits set aside before patching it.
  std::filesystem::remove(dir / dr::kOctomapFile, ec);
  std::filesystem::remove(dr::tmpPath(dir, dr::kOctomapFile), ec);
  std::filesystem::remove(dir / dr::edits::kRawOctomapFile, ec);
  // And the coloured copy of the previous run's map.pcd.
  std::filesystem::remove(dir / dr::kMapRgbFile, ec);
  std::filesystem::remove(dr::tmpPath(dir, dr::kMapRgbFile), ec);
  // The sidecar's per-process `map_clean.recipe.json.<pid>.tmp`.
  const std::string prefix = std::string(dr::recipe::kSidecarFile) + ".";
  for (const auto & entry : std::filesystem::directory_iterator(dir, ec)) {
    const std::string name = entry.path().filename().string();
    if (name.rfind(prefix, 0) == 0 && entry.path().extension() == ".tmp") {
      std::error_code rm_ec;
      std::filesystem::remove(entry.path(), rm_ec);
    }
  }
}

}  // namespace syncai_mapping
