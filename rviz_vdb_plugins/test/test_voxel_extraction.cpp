// Copyright 2026 SocialMinds Lab, IIIA-CSIC. Apache-2.0.

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <openvdb/openvdb.h>
#include <openvdb/tools/Prune.h>
#include <tbb/global_control.h>

#include <vdb_ros/conversions.hpp>

#include "rviz_vdb_plugins/voxel_extraction.hpp"

using rviz_vdb_plugins::ColorMode;
using rviz_vdb_plugins::ExtractSettings;
using rviz_vdb_plugins::RenderMode;
using rviz_vdb_plugins::StyleSettings;
using rviz_vdb_plugins::StyleTable;
using Legend = std::map<int64_t, std::vector<std::string>>;

namespace
{
openvdb::Int32Grid::Ptr solidBox(const openvdb::Coord & lo, const openvdb::Coord & hi, int v)
{
  auto g = openvdb::Int32Grid::create(0);
  g->tree().fill(openvdb::CoordBBox(lo, hi), v, true);
  return g;
}

size_t count(const openvdb::GridBase & g, RenderMode mode, const StyleTable & st,
  bool boundaries = true)
{
  ExtractSettings s;
  s.mode = mode;
  s.value_boundaries = boundaries;
  return rviz_vdb_plugins::extract(g, st, s).boxes.size();
}

size_t shell(int n) {return n * n * n - (n - 2) * (n - 2) * (n - 2);}
}  // namespace

class Extraction : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {openvdb::initialize();}
};

TEST_F(Extraction, SurfaceOfUnalignedCube)
{
  // 10^3, straddling leaves: dense leaves only
  auto g = solidBox(openvdb::Coord(3), openvdb::Coord(12), 1);
  g->tree().voxelizeActiveTiles();
  StyleTable st({}, StyleSettings{});
  EXPECT_EQ(count(*g, RenderMode::All, st), 1000u);
  EXPECT_EQ(count(*g, RenderMode::Surface, st), shell(10));
}

TEST_F(Extraction, SurfaceOfPrunedCube)
{
  // 32^3 aligned: 8^3 tiles (and maybe a 128^3-level tile... not here), pruned
  auto g = solidBox(openvdb::Coord(0), openvdb::Coord(31), 1);
  openvdb::tools::prune(g->tree());
  ASSERT_EQ(g->tree().leafCount(), 0u);
  StyleTable st({}, StyleSettings{});
  EXPECT_EQ(count(*g, RenderMode::All, st), 32u * 32 * 32);
  EXPECT_EQ(count(*g, RenderMode::Surface, st), shell(32));
  EXPECT_EQ(count(*g, RenderMode::Leaves, st), 64u);
}

TEST_F(Extraction, SurfaceOfLargeTile)
{
  // one 128^3 tile at the second internal level + a leaf-sized neighbour
  auto g = solidBox(openvdb::Coord(0), openvdb::Coord(127), 1);
  openvdb::tools::prune(g->tree());
  ASSERT_EQ(g->tree().activeTileCount(), 1u);
  StyleTable st({}, StyleSettings{});
  EXPECT_EQ(count(*g, RenderMode::Surface, st), shell(128));
}

TEST_F(Extraction, MixedTilesAndLeaves)
{
  // pruned cube 0..23 with one voxel of a different value: still the same
  // outer shell without region boundaries; + the 6 neighbours and itself with
  auto g = solidBox(openvdb::Coord(0), openvdb::Coord(23), 1);
  g->tree().setValue(openvdb::Coord(10, 10, 10), 2);
  openvdb::tools::prune(g->tree());
  StyleTable st({}, StyleSettings{});
  EXPECT_EQ(count(*g, RenderMode::Surface, st, false), shell(24));
  EXPECT_EQ(count(*g, RenderMode::Surface, st, true), shell(24) + 7);
}

TEST_F(Extraction, FilterSemantics)
{
  Legend legend{
    {1, {"apple_1", "gaze_alice"}},
    {2, {"gaze_alice"}},
    {3, {"cereal_box_1"}},
    {4, {}},
  };
  StyleSettings s;
  s.exclude = rviz_vdb_plugins::parsePatterns(" gaze_* , face_*");
  {
    StyleTable st(legend, s);
    EXPECT_TRUE(st.lookup(1).visible);
    EXPECT_EQ(st.labels()[st.lookup(1).label], "apple_1");
    EXPECT_FALSE(st.lookup(2).visible);
    EXPECT_TRUE(st.lookup(3).visible);
    EXPECT_TRUE(st.lookup(4).visible);    // empty labels: unlabelled
    EXPECT_TRUE(st.lookup(77).visible);   // not in the legend
  }
  s.include = rviz_vdb_plugins::parsePatterns("cereal_*");
  s.show_unlabelled = false;
  {
    StyleTable st(legend, s);
    EXPECT_FALSE(st.lookup(1).visible);
    EXPECT_FALSE(st.lookup(2).visible);
    EXPECT_TRUE(st.lookup(3).visible);
    EXPECT_FALSE(st.lookup(77).visible);
  }
  // colour priority
  StyleSettings p;
  p.color_priority = {"gaze_*"};
  StyleTable st(legend, p);
  EXPECT_EQ(st.labels()[st.lookup(1).label], "gaze_alice");
  EXPECT_EQ(st.lookup(1).label, st.lookup(2).label);
}

TEST_F(Extraction, FilteredNeighboursExposeSurface)
{
  // a cube of value 2 inside a cube of value 1: hiding 1 reveals the shell of 2
  auto g = solidBox(openvdb::Coord(0), openvdb::Coord(19), 1);
  g->tree().fill(openvdb::CoordBBox(openvdb::Coord(5), openvdb::Coord(14)), 2, true);
  Legend legend{{1, {"gaze_alice"}}, {2, {"apple_1", "gaze_alice"}}};
  StyleSettings s;
  s.exclude = {"gaze_*"};
  StyleTable st(legend, s);
  EXPECT_EQ(count(*g, RenderMode::Surface, st, false), shell(10));
  EXPECT_EQ(count(*g, RenderMode::All, st), 1000u);
}

TEST_F(Extraction, MaxBoxes)
{
  auto g = solidBox(openvdb::Coord(0), openvdb::Coord(63), 1);
  StyleTable st({}, StyleSettings{});
  ExtractSettings s;
  s.mode = RenderMode::All;
  s.max_boxes = 1000;
  const auto r = rviz_vdb_plugins::extract(*g, st, s);
  EXPECT_TRUE(r.truncated);
  EXPECT_EQ(r.boxes.size(), 1000u);
}

// Benchmark: a reMap-like grid of ~1 M active voxels at 2 cm (a big solid
// cone, pruned, plus small objects), serialised, then decoded and extracted.
TEST_F(Extraction, Benchmark1M)
{
  using Clock = std::chrono::steady_clock;
  const double vs = 0.02;
  auto g = openvdb::Int32Grid::create(0);
  g->setTransform(openvdb::math::Transform::createLinearTransform(vs));
  auto acc = g->getAccessor();
  // cone along +x: length 3 m, half-angle 27 deg; region 1
  const double L = 3.0, ta = std::tan(27.0 * M_PI / 180.0);
  const int n = static_cast<int>(L / vs), rmax = static_cast<int>(L * ta / vs) + 1;
  for (int x = 0; x <= n; ++x) {
    const double r = x * ta;
    for (int y = -rmax; y <= rmax; ++y) {
      for (int z = -rmax; z <= rmax; ++z) {
        if (y * y + z * z <= r * r) {
          acc.setValue(openvdb::Coord(x, y, z), 1);
        }
      }
    }
  }
  // objects in the cone (regions 2 = {apple_k, gaze}), and a floor (3)
  for (int k = 0; k < 20; ++k) {
    const openvdb::Coord c(30 + 6 * k, (k % 5) * 6 - 12, (k % 3) * 6 - 6);
    for (int x = -3; x <= 3; ++x) {
      for (int y = -3; y <= 3; ++y) {
        for (int z = -3; z <= 3; ++z) {
          if (x * x + y * y + z * z <= 9) {
            acc.setValue(c.offsetBy(x, y, z), 10 + k);
          }
        }
      }
    }
  }
  g->tree().fill(
    openvdb::CoordBBox(openvdb::Coord(-50, -100, -80), openvdb::Coord(150, 100, -79)), 3, true);
  openvdb::tools::prune(g->tree());
  Legend legend{{1, {"gaze_alice"}}, {3, {"floor"}}};
  for (int k = 0; k < 20; ++k) {
    legend[10 + k] = {"apple_" + std::to_string(k), "gaze_alice"};
  }

  vdb_msgs::msg::VdbGrid msg;
  vdb_ros::toMsg(g, msg, "blosc");
  std::printf(
    "[bench] grid: %lu active voxels, %lu leaves, %lu tiles, %zu kB (%s)\n",
    static_cast<unsigned long>(g->activeVoxelCount()),
    static_cast<unsigned long>(g->tree().leafCount()),
    static_cast<unsigned long>(g->tree().activeTileCount()), msg.data.size() / 1024,
    msg.compression.c_str());
  EXPECT_GT(g->activeVoxelCount(), 900000u);

  auto t0 = Clock::now();
  auto decoded = vdb_ros::fromMsg(msg);
  const double decode_ms =
    std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
  std::printf("[bench] decode: %.1f ms\n", decode_ms);

  struct Case {const char * name; RenderMode mode; std::vector<std::string> exclude;};
  const std::vector<Case> cases = {
    {"surface", RenderMode::Surface, {}},
    {"surface, exclude gaze_*", RenderMode::Surface, {"gaze_*"}},
    {"all", RenderMode::All, {}},
    {"leaves", RenderMode::Leaves, {}},
  };
  for (int threads : {0, 1}) {
  std::unique_ptr<tbb::global_control> gc;
  if (threads) {
    gc = std::make_unique<tbb::global_control>(
      tbb::global_control::max_allowed_parallelism, threads);
  }
  std::printf("[bench] %s\n", threads ? "1 thread:" : "all threads:");
  for (const auto & c : cases) {
    StyleSettings ss;
    ss.exclude = c.exclude;
    for (int rep = 0; rep < 3; ++rep) {
      t0 = Clock::now();
      StyleTable st(legend, ss);
      ExtractSettings es;
      es.mode = c.mode;
      const auto r = rviz_vdb_plugins::extract(*decoded, st, es);
      const double ms = std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
      if (rep == 2) {
        std::printf("[bench] %-24s %8zu boxes in %6.1f ms\n", c.name, r.boxes.size(), ms);
      }
    }
  }
  }
}
