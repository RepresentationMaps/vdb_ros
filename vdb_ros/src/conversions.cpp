// Copyright 2026 SocialMinds Lab, IIIA-CSIC. Apache-2.0.

#include "vdb_ros/conversions.hpp"

#include <mutex>
#include <sstream>
#include <stdexcept>

#include <openvdb/io/Stream.h>

namespace vdb_ros
{

namespace
{
void ensureInitialized()
{
  static std::once_flag once;
  std::call_once(once, [] {openvdb::initialize();});
}
}  // namespace

void toMsg(
  const openvdb::GridBase::ConstPtr & grid, vdb_msgs::msg::VdbGrid & msg,
  const std::string & compression)
{
  ensureInitialized();
  uint32_t flags = openvdb::io::COMPRESS_ACTIVE_MASK;
  std::string used = compression;
  if (compression == "blosc") {
    if (openvdb::io::Archive::hasBloscCompression()) {
      flags |= openvdb::io::COMPRESS_BLOSC;
    } else {
      flags |= openvdb::io::COMPRESS_ZIP;
      used = "zip";
    }
  } else if (compression == "zip") {
    flags |= openvdb::io::COMPRESS_ZIP;
  } else if (compression == "none") {
    flags = openvdb::io::COMPRESS_NONE;
  } else {
    throw std::invalid_argument("vdb_ros::toMsg: unknown compression '" + compression + "'");
  }

  std::ostringstream os(std::ios_base::binary);
  {
    openvdb::io::Stream stream(os);
    stream.setCompression(flags);
    openvdb::GridCPtrVec grids{grid};
    stream.write(grids);
  }
  const std::string bytes = os.str();
  msg.data.assign(bytes.begin(), bytes.end());
  msg.name = grid->getName();
  msg.value_type = grid->valueType();
  msg.voxel_size = grid->voxelSize()[0];
  msg.compression = used;
}

openvdb::GridBase::Ptr fromMsg(const vdb_msgs::msg::VdbGrid & msg)
{
  ensureInitialized();
  if (msg.data.empty()) {
    throw std::runtime_error("vdb_ros::fromMsg: empty data");
  }
  std::istringstream is(
    std::string(msg.data.begin(), msg.data.end()), std::ios_base::binary);
  openvdb::io::Stream stream(is);
  openvdb::GridPtrVecPtr grids = stream.getGrids();
  if (!grids || grids->empty()) {
    throw std::runtime_error("vdb_ros::fromMsg: no grid in data");
  }
  return grids->front();
}

std::map<int64_t, std::vector<std::string>> labelMap(const vdb_msgs::msg::VdbGrid & msg)
{
  std::map<int64_t, std::vector<std::string>> out;
  for (const auto & l : msg.labels) {
    out[l.value] = l.labels;
  }
  return out;
}

void setLabels(
  vdb_msgs::msg::VdbGrid & msg,
  const std::map<int64_t, std::vector<std::string>> & labels)
{
  msg.labels.clear();
  msg.labels.reserve(labels.size());
  for (const auto & [value, names] : labels) {
    vdb_msgs::msg::ValueLabels l;
    l.value = value;
    l.labels = names;
    msg.labels.push_back(l);
  }
}

}  // namespace vdb_ros
