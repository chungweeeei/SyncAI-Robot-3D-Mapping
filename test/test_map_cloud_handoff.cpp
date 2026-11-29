// The "map so far" hand-off's files: what pgo_node writes into the directory it shares with the
// backend, which of them it keeps, and the notice that names one. The backend reads the notice
// field by field and opens the path it gives, so the names, the pruning and the fields are what
// is pinned here.
#include <gtest/gtest.h>
#include <pcl/io/pcd_io.h>
#include <unistd.h>

#include <filesystem>
#include <fstream>
#include <set>
#include <string>
#include <vector>

#include "nlohmann/json.hpp"
#include "syncai_mapping/map_cloud_handoff.hpp"

using namespace syncai_mapping;  // the pgos types, unqualified as the tests write them

namespace
{
namespace fs = std::filesystem;

class MapCloudHandoffTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    const auto * info = ::testing::UnitTest::GetInstance()->current_test_info();
    m_dir = fs::temp_directory_path() /
            ("syncai_handoff_" + std::to_string(::getpid()) + "_" + info->name());
    fs::remove_all(m_dir);
  }

  void TearDown() override { fs::remove_all(m_dir); }

  void touch(const std::string & name) const { std::ofstream(m_dir / name) << "x"; }

  std::set<std::string> names() const
  {
    std::set<std::string> ret;
    for (const auto & entry : fs::directory_iterator(m_dir)) {
      ret.insert(entry.path().filename().string());
    }
    return ret;
  }

  fs::path m_dir;
};

CloudType cloudOf(size_t n)
{
  CloudType cloud;
  for (size_t i = 0; i < n; i++) {
    PointType p;
    p.x = static_cast<float>(i);
    p.y = 1.0f;
    p.z = 2.0f;
    p.intensity = 3.0f;
    cloud.push_back(p);
  }
  return cloud;
}

TEST_F(MapCloudHandoffTest, SetupMakesTheDirectoryAndNamesItsFiles)
{
  MapCloudHandoff handoff;
  EXPECT_FALSE(handoff.ok());
  std::string error;
  ASSERT_TRUE(handoff.setup((m_dir / "robot01").string(), error)) << error;
  EXPECT_TRUE(handoff.ok());
  EXPECT_TRUE(fs::is_directory(m_dir / "robot01"));
  EXPECT_EQ(handoff.cloudPath(7), m_dir / "robot01" / "map_cloud_7.pcd");
  EXPECT_EQ(handoff.priorPath(7), m_dir / "robot01" / "map_cloud_prior_7.pcd");
}

// A directory that cannot be made turns the hand-off off; nothing after it throws or removes.
TEST_F(MapCloudHandoffTest, ADirectoryThatCannotBeMadeTurnsItOff)
{
  fs::create_directories(m_dir);
  touch("a_file");
  MapCloudHandoff handoff;
  std::string error;
  EXPECT_FALSE(handoff.setup((m_dir / "a_file" / "under_it").string(), error));
  EXPECT_FALSE(error.empty());
  EXPECT_FALSE(handoff.ok());
  EXPECT_TRUE(handoff.clear().empty());
  handoff.prune();
  EXPECT_EQ(names(), std::set<std::string>{"a_file"});
}

TEST_F(MapCloudHandoffTest, WriteLeavesAWholeFileAndNoTmp)
{
  MapCloudHandoff handoff;
  std::string error;
  ASSERT_TRUE(handoff.setup(m_dir.string(), error));
  ASSERT_TRUE(MapCloudHandoff::write(cloudOf(25), handoff.cloudPath(1), error)) << error;
  EXPECT_EQ(names(), std::set<std::string>{"map_cloud_1.pcd"});
  CloudType read;
  ASSERT_EQ(pcl::io::loadPCDFile(handoff.cloudPath(1).string(), read), 0);
  EXPECT_EQ(read.size(), 25u);

  // An empty cloud is not written (PCL refuses it), is reported, and leaves nothing behind.
  EXPECT_FALSE(MapCloudHandoff::write(CloudType{}, handoff.cloudPath(2), error));
  EXPECT_FALSE(error.empty());
  EXPECT_EQ(names(), std::set<std::string>{"map_cloud_1.pcd"});
}

// The newest two merges stay (the backend may be one notice behind), with the saved map's file
// and whatever is not this node's.
TEST_F(MapCloudHandoffTest, PruneKeepsTheNewestTwoThePriorAndWhatIsNotOurs)
{
  MapCloudHandoff handoff;
  std::string error;
  ASSERT_TRUE(handoff.setup(m_dir.string(), error));
  for (const char * name :
       {"map_cloud_1.pcd", "map_cloud_2.pcd", "map_cloud_10.pcd", "map_cloud_9.pcd",
        "map_cloud_prior_3.pcd", "map_cloud_11.pcd.tmp", "map_cloud_abc.pcd", "notes.txt"}) {
    touch(name);
  }
  handoff.prune();
  EXPECT_EQ(
    names(), (std::set<std::string>{
               "map_cloud_10.pcd", "map_cloud_9.pcd", "map_cloud_prior_3.pcd", "map_cloud_abc.pcd",
               "notes.txt"}));
}

TEST_F(MapCloudHandoffTest, ClearRemovesEveryFileOfOursAndNothingElse)
{
  MapCloudHandoff handoff;
  std::string error;
  ASSERT_TRUE(handoff.setup(m_dir.string(), error));
  for (const char * name :
       {"map_cloud_1.pcd", "map_cloud_prior_3.pcd", "map_cloud_4.pcd.tmp", "notes.txt",
        "clean_map.lock"}) {
    touch(name);
  }
  fs::create_directories(m_dir / "map_cloud_dir.pcd");  // a directory is not a file of ours
  EXPECT_TRUE(handoff.clear().empty());
  EXPECT_EQ(names(), (std::set<std::string>{"clean_map.lock", "map_cloud_dir.pcd", "notes.txt"}));
}

TEST(MapCloudNotice, FieldsAndTheirOrder)
{
  const auto doc = nlohmann::ordered_json::parse(MapCloudHandoff::noticeJson(
    12, "/dev/shm/syncai_pgo/r/map_cloud_12.pcd", 3456,
    "/dev/shm/syncai_pgo/r/map_cloud_prior_3.pcd", 789, "map", 1700000000, 250000000));
  std::vector<std::string> keys;
  for (const auto & item : doc.items()) keys.push_back(item.key());
  EXPECT_EQ(
    keys, (std::vector<std::string>{
            "seq", "path", "points", "prior_path", "prior_points", "frame_id", "stamp"}));
  EXPECT_EQ(doc.at("seq"), 12);
  EXPECT_EQ(doc.at("path"), "/dev/shm/syncai_pgo/r/map_cloud_12.pcd");
  EXPECT_EQ(doc.at("points"), 3456);
  EXPECT_EQ(doc.at("prior_path"), "/dev/shm/syncai_pgo/r/map_cloud_prior_3.pcd");
  EXPECT_EQ(doc.at("prior_points"), 789);
  EXPECT_EQ(doc.at("frame_id"), "map");
  EXPECT_EQ(doc.at("stamp").at("sec"), 1700000000);
  EXPECT_EQ(doc.at("stamp").at("nanosec"), 250000000);

  // The empty map: still a message, with no path and no points.
  const auto empty =
    nlohmann::json::parse(MapCloudHandoff::noticeJson(13, "", 0, "", 0, "map", 1, 2));
  EXPECT_EQ(empty.at("path"), "");
  EXPECT_EQ(empty.at("points"), 0);
  EXPECT_EQ(empty.at("prior_path"), "");
}

}  // namespace
