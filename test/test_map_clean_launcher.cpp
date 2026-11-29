// The clean_map processes pgo_node starts: spawned in a session of their own, reaped with how
// they ended, stopped by directory, and what a new save removes of an older clean. /bin/sh stands
// in for clean_map.
#include <gtest/gtest.h>
#include <signal.h>
#include <unistd.h>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include "syncai_mapping/dynamic_removal/edits.hpp"
#include "syncai_mapping/dynamic_removal/recipe.hpp"
#include "syncai_mapping/dynamic_removal/remover.hpp"
#include "syncai_mapping/map_clean_launcher.hpp"

namespace
{
namespace fs = std::filesystem;
namespace dr = syncai_mapping::dynamic_removal;
using syncai_mapping::MapCleanLauncher;
using Kind = MapCleanLauncher::Outcome::Kind;

std::vector<std::string> sh(const std::string & script)
{
  return {"/bin/sh", "-c", script};
}

// reap() until `n` children have ended, or 10 s.
std::vector<MapCleanLauncher::Outcome> reapAll(MapCleanLauncher & launcher, size_t n)
{
  std::vector<MapCleanLauncher::Outcome> ended;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while (ended.size() < n && std::chrono::steady_clock::now() < deadline) {
    for (const auto & o : launcher.reap()) ended.push_back(o);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  return ended;
}

TEST(MapCleanLauncher, AChildIsReapedWithHowItEnded)
{
  MapCleanLauncher launcher;
  pid_t ok_pid = 0, bad_pid = 0;
  ASSERT_EQ(launcher.spawn(sh("exit 0"), "/maps/a", ok_pid), 0);
  ASSERT_EQ(launcher.spawn(sh("exit 3"), "/maps/b", bad_pid), 0);
  EXPECT_EQ(launcher.children().size(), 2u);

  const auto ended = reapAll(launcher, 2);
  ASSERT_EQ(ended.size(), 2u);
  EXPECT_TRUE(launcher.children().empty());
  for (const auto & o : ended) {
    if (o.child.pid == ok_pid) {
      EXPECT_EQ(o.kind, Kind::kFinished);
      EXPECT_EQ(o.child.dir, fs::path("/maps/a"));
    } else {
      EXPECT_EQ(o.child.pid, bad_pid);
      EXPECT_EQ(o.kind, Kind::kExited);
      EXPECT_EQ(o.code, 3);
    }
    EXPECT_GE(o.seconds, 0.0);
  }
  EXPECT_TRUE(launcher.reap().empty());
}

TEST(MapCleanLauncher, AnExecutableThatIsNotThereIsAnErrorAndNoChild)
{
  MapCleanLauncher launcher;
  pid_t pid = 0;
  EXPECT_NE(launcher.spawn({"/nonexistent/clean_map", "/maps/a"}, "/maps/a", pid), 0);
  EXPECT_TRUE(launcher.children().empty());
}

// The clean must outlive the pane the node runs in: a session of its own.
TEST(MapCleanLauncher, AChildHasItsOwnSession)
{
  MapCleanLauncher launcher;
  pid_t pid = 0;
  ASSERT_EQ(launcher.spawn(sh("sleep 30"), "/maps/a", pid), 0);
  EXPECT_EQ(getsid(pid), pid);
  EXPECT_NE(getsid(pid), getsid(0));
  EXPECT_EQ(launcher.stopFor("/maps/a").size(), 1u);
  reapAll(launcher, 1);
}

// A new save stops the clean of the directory it writes into, and no other.
TEST(MapCleanLauncher, StopForStopsOnlyTheCleansOfThatDirectory)
{
  MapCleanLauncher launcher;
  pid_t a = 0, b = 0;
  ASSERT_EQ(launcher.spawn(sh("sleep 30"), "/maps/a", a), 0);
  ASSERT_EQ(launcher.spawn(sh("sleep 30"), "/maps/b", b), 0);

  // The same directory spelt another way is the same directory. (Not with a trailing slash:
  // weakly_canonical keeps it, so "/maps/a/" is not "/maps/a" here, as it never was.)
  EXPECT_EQ(launcher.stopFor("/maps/./a"), std::vector<pid_t>{a});
  const auto ended = reapAll(launcher, 1);
  ASSERT_EQ(ended.size(), 1u);
  EXPECT_EQ(ended[0].child.pid, a);
  EXPECT_EQ(ended[0].kind, Kind::kSignalled);
  EXPECT_EQ(ended[0].code, SIGTERM);
  ASSERT_EQ(launcher.children().size(), 1u);
  EXPECT_EQ(launcher.children()[0].pid, b);

  EXPECT_TRUE(launcher.stopFor("/maps/a").empty());
  EXPECT_EQ(launcher.stopFor("/maps/b"), std::vector<pid_t>{b});
  reapAll(launcher, 1);
  EXPECT_TRUE(launcher.children().empty());
}

// What a new save removes of an earlier one's clean, and what it leaves: the operator's records
// and the save's own files.
TEST(MapCleanLauncher, RemoveOutputsTakesTheCleansFilesAndLeavesTheRest)
{
  const fs::path dir =
    fs::temp_directory_path() / ("syncai_clean_outputs_" + std::to_string(::getpid()));
  fs::remove_all(dir);
  fs::create_directories(dir / "patches");
  const std::string sidecar = dr::recipe::kSidecarFile;
  const std::vector<std::string> removed = {
    sidecar,
    sidecar + ".1234.tmp",
    std::string(dr::kMapFile) + ".tmp",
    dr::kOctomapFile,
    std::string(dr::kOctomapFile) + ".tmp",
    dr::edits::kRawOctomapFile};
  const std::set<std::string> kept = {dr::kMapFile,   "poses.txt",     dr::edits::kEditsFile,
                                      "keepout.json", "sessions.json", "map.pcd.save.tmp",
                                      "patches"};
  for (const std::string & name : removed) std::ofstream(dir / name) << "x";
  for (const std::string & name : kept) {
    if (name != "patches") std::ofstream(dir / name) << "x";
  }

  MapCleanLauncher::removeOutputs(dir);
  std::set<std::string> left;
  for (const auto & entry : fs::directory_iterator(dir)) left.insert(entry.path().filename());
  EXPECT_EQ(left, kept);
  fs::remove_all(dir);
}

}  // namespace
