// writeMergedMapPcd against what saveMapsCB used to do: merge every keyframe in memory, then
// pcl::io::savePCDFileBinary. map.pcd is read by clean_map and the backend's gridmap recipes, so
// the streamed file must be the same bytes, not just the same points.
#include <gtest/gtest.h>
#include <pcl/common/transforms.h>
#include <pcl/io/pcd_io.h>
#include <unistd.h>

#include <filesystem>
#include <fstream>
#include <iterator>
#include <random>
#include <string>
#include <vector>

#include "random_key_poses.h"
#include "syncai_mapping/pgos/map_writer.h"

using namespace syncai_mapping;  // the pgos types, unqualified as the tests write them

namespace
{
namespace fs = std::filesystem;

// The reference: every keyframe merged in memory, then saved.
void writeInMemory(const fs::path & path, const std::vector<KeyPoseWithCloud> & key_poses)
{
  CloudType::Ptr ret(new CloudType);
  for (const KeyPoseWithCloud & kp : key_poses) {
    CloudType::Ptr world_cloud(new CloudType);
    pcl::transformPointCloud(
      *kp.body_cloud, *world_cloud, kp.t_global, Eigen::Quaterniond(kp.r_global));
    *ret += *world_cloud;
  }
  pcl::io::savePCDFileBinary(path.string(), *ret);
}

std::string readAll(const fs::path & path)
{
  std::ifstream in(path, std::ios::binary);
  return std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
}

class MapWriterTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    m_dir = fs::temp_directory_path() / ("test_map_writer_" + std::to_string(getpid()));
    fs::create_directories(m_dir);
  }
  void TearDown() override { fs::remove_all(m_dir); }
  fs::path m_dir;
};
}  // namespace

TEST_F(MapWriterTest, SameBytesAsInMemoryMerge)
{
  std::mt19937 rng(3);
  const std::vector<KeyPoseWithCloud> key_poses = randomKeyPoses(40, 0, 3000, rng);
  writeInMemory(m_dir / "expected.pcd", key_poses);
  writeMergedMapPcd(m_dir / "map.pcd", key_poses);

  const std::string expected = readAll(m_dir / "expected.pcd");
  const std::string actual = readAll(m_dir / "map.pcd");
  ASSERT_FALSE(expected.empty());
  EXPECT_EQ(actual.size(), expected.size());
  EXPECT_TRUE(actual == expected) << "streamed map.pcd differs from the in-memory merge";
  EXPECT_FALSE(fs::exists(m_dir / "map.pcd.save.tmp"));

  CloudType loaded;
  ASSERT_EQ(pcl::io::loadPCDFile((m_dir / "map.pcd").string(), loaded), 0);
  size_t total = 0;
  for (const KeyPoseWithCloud & kp : key_poses) total += kp.body_cloud->size();
  EXPECT_EQ(loaded.size(), total);
}

// A rewrite replaces the previous file whole, and a failure leaves it alone.
TEST_F(MapWriterTest, ReplacesAtomically)
{
  std::mt19937 rng(5);
  const fs::path map = m_dir / "map.pcd";
  writeMergedMapPcd(map, randomKeyPoses(5, 0, 3000, rng));
  const std::vector<KeyPoseWithCloud> second = randomKeyPoses(3, 0, 3000, rng);
  writeMergedMapPcd(map, second);
  writeInMemory(m_dir / "expected.pcd", second);
  EXPECT_TRUE(readAll(map) == readAll(m_dir / "expected.pcd"));

  const std::string before = readAll(map);
  EXPECT_THROW(writeMergedMapPcd(m_dir / "missing_dir" / "map.pcd", second), std::runtime_error);
  EXPECT_TRUE(readAll(map) == before);
}
