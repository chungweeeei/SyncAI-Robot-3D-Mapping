// map_clean.recipe.json's "progress": the one number a console draws a
// running clean's bar from. The backend reads "fraction" and nothing else of
// it, so what is pinned here is what that number may do, not the shares.
#include <gtest/gtest.h>
#include <unistd.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include "nlohmann/json.hpp"
#include "syncai_mapping/dynamic_removal/recipe.hpp"

namespace
{
namespace dr = syncai_mapping::dynamic_removal;
namespace recipe = syncai_mapping::dynamic_removal::recipe;

// Every Progress call of a clean of `n` keyframes, in the order clean() makes
// them (remover.cpp's cleanImpl).
std::vector<double> fractionsOfAClean(size_t n, bool octomap)
{
  std::vector<double> ret;
  for (size_t i = 1; i <= n; ++i) ret.push_back(recipe::overallFraction("hits", i, n));
  for (size_t i = 1; i <= n; ++i) ret.push_back(recipe::overallFraction("misses", i, n));
  if (octomap) ret.push_back(recipe::overallFraction("tree", 0, 0));
  for (size_t i = 1; i <= n; ++i) ret.push_back(recipe::overallFraction("map", i, n));
  ret.push_back(recipe::overallFraction("write", 0, 0));
  return ret;
}

TEST(RecipeProgress, NeverGoesBackOverAClean)
{
  for (const bool octomap : {true, false}) {
    double last = 0.0;
    for (const double f : fractionsOfAClean(250, octomap)) {
      EXPECT_GE(f, last);
      last = f;
    }
  }
}

// "ok" is what says a clean is done: a bar at 100 % over a clean still
// writing map.pcd would be a lie for as long as the write takes.
TEST(RecipeProgress, StaysUnderOneUntilTheCleanIsOver)
{
  for (const double f : fractionsOfAClean(250, true)) {
    EXPECT_GE(f, 0.0);
    EXPECT_LT(f, 1.0);
  }
}

TEST(RecipeProgress, StartsAtZero)
{
  EXPECT_DOUBLE_EQ(recipe::overallFraction("hits", 0, 250), 0.0);
}

// A skipped patch counts in "hits" (keyframes + skipped), so done can only
// reach total; past it must not carry the bar into the next stage's share.
TEST(RecipeProgress, AStageNeverRunsPastItsShare)
{
  EXPECT_DOUBLE_EQ(
    recipe::overallFraction("hits", 300, 250), recipe::overallFraction("hits", 250, 250));
  EXPECT_LE(recipe::overallFraction("hits", 300, 250), recipe::overallFraction("misses", 0, 250));
}

// The caller writes no mark for a stage it gets no fraction for.
TEST(RecipeProgress, AnUnknownStageHasNoFraction)
{
  EXPECT_LT(recipe::overallFraction("polish", 1, 2), 0.0);
}

TEST(RecipeDocument, ConvertingCarriesProgressOnlyWhenGiven)
{
  const dr::Params params;
  const std::string started_at = "2026-11-19T03:12:45Z";

  const auto bare = nlohmann::json::parse(recipe::converting(params, started_at));
  EXPECT_EQ(bare.at("status"), "converting");
  EXPECT_EQ(bare.at("started_at"), started_at);
  EXPECT_FALSE(bare.contains("progress"));

  const auto marked =
    nlohmann::json::parse(recipe::converting(params, started_at, "misses", 0.4237));
  EXPECT_EQ(marked.at("status"), "converting");
  EXPECT_EQ(marked.at("started_at"), started_at);
  EXPECT_EQ(marked.at("progress").at("stage"), "misses");
  EXPECT_DOUBLE_EQ(marked.at("progress").at("fraction").get<double>(), 0.424);
  // What a reader ages a hard-killed clean out by, and what it tells an
  // octomap clean by: both must outlive a mark.
  EXPECT_EQ(marked.at("params"), bare.at("params"));
}

TEST(RecipeDocument, AFractionOutOfRangeIsWrittenInRange)
{
  const dr::Params params;
  for (const auto & [given, written] :
       std::vector<std::pair<double, double>>{{-0.2, 0.0}, {1.7, 1.0}}) {
    const auto j = nlohmann::json::parse(recipe::converting(params, "t", "map", given));
    EXPECT_DOUBLE_EQ(j.at("progress").at("fraction").get<double>(), written);
  }
}

// readParams: what a clean run by hand starts from, and where apply_octomap_edits takes its
// clearance. A directory per test, removed afterwards.
class RecipeParamsTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    const auto * info = ::testing::UnitTest::GetInstance()->current_test_info();
    dir_ = std::filesystem::temp_directory_path() /
           ("syncai_recipe_" + std::to_string(::getpid()) + "_" + info->name());
    std::filesystem::remove_all(dir_);
    std::filesystem::create_directories(dir_);
  }

  void TearDown() override { std::filesystem::remove_all(dir_); }

  void writeSidecar(const std::string & text) const
  {
    std::ofstream(dir_ / recipe::kSidecarFile) << text;
  }

  std::filesystem::path dir_;
};

// An M20's parameters, every field off its default so a field that was not read shows.
dr::Params m20Params()
{
  dr::Params p;
  p.voxel_size = 0.05;
  p.max_range = 15.0;
  p.min_range = 0.4;
  p.lidar_height = 0.60;
  p.floor_band = 0.2;
  p.floor_band_dynamic = 0.05;
  p.dynamic_max_height = 1.8;
  p.floor_radius = 8.0;
  p.sparse_min_hits = 3;
  p.dynamic_miss_ratio = 1.5;
  p.dynamic_min_miss = 4;
  p.track_clear_radius = 0.25;
  p.track_clear_height = 0.8;
  p.clip_below_floor = false;
  p.octomap = true;
  p.floor_fill_radius = 2.0;
  return p;
}

void expectSame(const dr::Params & a, const dr::Params & b)
{
  for (const dr::ParamField & f : dr::kParamFields) {
    std::visit([&](auto member) { EXPECT_EQ(a.*member, b.*member) << f.key; }, f.member);
  }
}

TEST_F(RecipeParamsTest, EveryFieldComesBackFromEveryDocument)
{
  const dr::Params written = m20Params();
  dr::Measurements m;
  for (const std::string & doc :
       {recipe::converting(written, "t"), recipe::converting(written, "t", "misses", 0.5),
        recipe::ok(written, "t", "u", m), recipe::failed(written, "t", "u", "interrupted")}) {
    recipe::writeAtomic(dir_, doc);
    dr::Params read;
    std::string why;
    ASSERT_TRUE(recipe::readParams(dir_, read, why)) << why;
    expectSame(read, written);
    EXPECT_EQ(dr::missingBodyParam(read), nullptr);
  }
}

// A sidecar written before a parameter existed: what it has is read, the rest is left as the
// caller had it, and a body parameter it lacks is still unset for the caller to refuse.
TEST_F(RecipeParamsTest, AKeyTheDocumentLacksLeavesItsField)
{
  writeSidecar(R"({"status":"ok","params":{"lidar_height":0.6,"min_range":0.4,"octomap":true}})");
  dr::Params read;
  std::string why;
  ASSERT_TRUE(recipe::readParams(dir_, read, why)) << why;
  EXPECT_DOUBLE_EQ(read.lidar_height, 0.6);
  EXPECT_DOUBLE_EQ(read.min_range, 0.4);
  EXPECT_TRUE(read.octomap);
  EXPECT_DOUBLE_EQ(read.voxel_size, dr::Params{}.voxel_size);
  EXPECT_STREQ(dr::missingBodyParam(read), "track_clear_height");
}

// Unset is NaN, which JSON writes as null: read back, it is still unset, never 0.
TEST_F(RecipeParamsTest, AnUnsetBodyParameterStaysUnset)
{
  recipe::writeAtomic(dir_, recipe::converting(dr::Params{}, "t"));
  dr::Params read = m20Params();
  read.lidar_height = std::nan("");
  std::string why;
  ASSERT_TRUE(recipe::readParams(dir_, read, why)) << why;
  EXPECT_TRUE(std::isnan(read.lidar_height));
  EXPECT_STREQ(dr::missingBodyParam(read), "lidar_height");
}

TEST_F(RecipeParamsTest, AnUnusableSidecarChangesNothing)
{
  const dr::Params before = m20Params();
  dr::Params read = before;
  std::string why;
  EXPECT_FALSE(recipe::readParams(dir_, read, why));  // no file
  EXPECT_FALSE(why.empty());
  expectSame(read, before);

  // The wrong type half way down the list: the fields before it are not taken either.
  for (const char * text :
       {"not json", "[]", R"({"status":"ok"})", R"({"params":[]})",
        R"({"params":{"voxel_size":0.2,"lidar_height":"0.6"}})",
        R"({"params":{"voxel_size":0.2,"sparse_min_hits":2.5}})",
        R"({"params":{"voxel_size":0.2,"octomap":1}})"}) {
    writeSidecar(text);
    why.clear();
    EXPECT_FALSE(recipe::readParams(dir_, read, why)) << text;
    EXPECT_FALSE(why.empty()) << text;
    expectSame(read, before);
  }
}

}  // namespace
