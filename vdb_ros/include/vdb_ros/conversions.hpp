// Copyright 2026 SocialMinds Lab, IIIA-CSIC. Apache-2.0.
//
// OpenVDB grids <-> vdb_msgs/VdbGrid.

#ifndef VDB_ROS__CONVERSIONS_HPP_
#define VDB_ROS__CONVERSIONS_HPP_

#include <map>
#include <string>
#include <vector>

#include <openvdb/openvdb.h>

#include <vdb_msgs/msg/vdb_grid.hpp>

namespace vdb_ros
{

/// Serialises `grid` into `msg` (data, name, value_type, voxel_size,
/// compression). `compression`: "blosc" (falls back to "zip" if this OpenVDB
/// lacks Blosc), "zip" or "none". The header, sequence and labels are left to
/// the caller. Initialises OpenVDB if needed.
void toMsg(
  const openvdb::GridBase::ConstPtr & grid, vdb_msgs::msg::VdbGrid & msg,
  const std::string & compression = "blosc");

/// Deserialises the grid of `msg`. Throws std::runtime_error if `data` holds
/// no grid. Initialises OpenVDB if needed.
openvdb::GridBase::Ptr fromMsg(const vdb_msgs::msg::VdbGrid & msg);

/// fromMsg(), cast to a grid type; nullptr if the grid is of another type.
template<typename GridT>
typename GridT::Ptr fromMsgAs(const vdb_msgs::msg::VdbGrid & msg)
{
  return openvdb::gridPtrCast<GridT>(fromMsg(msg));
}

/// The legend as a map (value -> labels).
std::map<int64_t, std::vector<std::string>> labelMap(const vdb_msgs::msg::VdbGrid & msg);

/// Sets the legend from a map (value -> labels).
void setLabels(
  vdb_msgs::msg::VdbGrid & msg,
  const std::map<int64_t, std::vector<std::string>> & labels);

}  // namespace vdb_ros

#endif  // VDB_ROS__CONVERSIONS_HPP_
