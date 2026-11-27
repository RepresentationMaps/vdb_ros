// Copyright 2026 SocialMinds Lab, IIIA-CSIC. Apache-2.0.

#include <gtest/gtest.h>

#include <openvdb/tools/Prune.h>

#include "vdb_ros/conversions.hpp"

namespace
{
openvdb::Int32Grid::Ptr makeGrid()
{
  openvdb::initialize();
  auto grid = openvdb::Int32Grid::create(0);
  grid->setName("world");
  grid->setTransform(openvdb::math::Transform::createLinearTransform(0.02));
  auto acc = grid->getAccessor();
  // a solid 40^3 block (prunes to tiles) and a few scattered voxels
  for (int i = 0; i < 40; ++i) {
    for (int j = 0; j < 40; ++j) {
      for (int k = 0; k < 40; ++k) {
        acc.setValue(openvdb::Coord(i, j, k), 7);
      }
    }
  }
  acc.setValue(openvdb::Coord(-100, 3, 50), 42);
  acc.setValue(openvdb::Coord(200, -7, 1), 43);
  openvdb::tools::prune(grid->tree());
  return grid;
}
}  // namespace

TEST(VdbRos, RoundTripAllCompressions) {
  auto grid = makeGrid();
  for (const std::string c : {"blosc", "zip", "none"}) {
    vdb_msgs::msg::VdbGrid msg;
    vdb_ros::toMsg(grid, msg, c);
    EXPECT_EQ(msg.name, "world");
    EXPECT_EQ(msg.value_type, "int32");
    EXPECT_NEAR(msg.voxel_size, 0.02, 1e-9);
    auto back = vdb_ros::fromMsgAs<openvdb::Int32Grid>(msg);
    ASSERT_TRUE(back) << c;
    EXPECT_EQ(back->activeVoxelCount(), grid->activeVoxelCount()) << c;
    auto acc = back->getConstAccessor();
    EXPECT_EQ(acc.getValue(openvdb::Coord(10, 10, 10)), 7);
    EXPECT_EQ(acc.getValue(openvdb::Coord(-100, 3, 50)), 42);
    EXPECT_EQ(acc.getValue(openvdb::Coord(200, -7, 1)), 43);
    EXPECT_NEAR(back->voxelSize()[0], 0.02, 1e-9);
    std::cout << c << ": " << grid->activeVoxelCount() << " voxels -> "
              << msg.data.size() << " bytes (" << msg.compression << ")" << std::endl;
  }
}

TEST(VdbRos, Labels) {
  vdb_msgs::msg::VdbGrid msg;
  vdb_ros::setLabels(msg, {{7, {"cone"}}, {42, {"apple_1", "gaze_alice"}}});
  auto m = vdb_ros::labelMap(msg);
  ASSERT_EQ(m.size(), 2u);
  EXPECT_EQ(m[42][1], "gaze_alice");
}

TEST(VdbRos, WrongTypeAndEmpty) {
  vdb_msgs::msg::VdbGrid msg;
  vdb_ros::toMsg(makeGrid(), msg);
  EXPECT_FALSE(vdb_ros::fromMsgAs<openvdb::FloatGrid>(msg));
  vdb_msgs::msg::VdbGrid empty;
  EXPECT_THROW(vdb_ros::fromMsg(empty), std::runtime_error);
}
