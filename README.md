# vdb_ros: OpenVDB grids over ROS 2, and in rviz2

Three packages to transmit and visualise [OpenVDB](https://www.openvdb.org)
grids, much more efficiently than as `sensor_msgs/PointCloud2`:

| Package | What |
|---|---|
| `vdb_msgs` | `VdbGrid`: one grid, serialised with OpenVDB's stream format and compressed (Blosc / zip), plus an optional legend (`ValueLabels`: grid value -> labels, e.g. a region index -> the names of the entities it contains) |
| `vdb_ros` | C++: `vdb_ros::toMsg(grid, msg, "blosc")`, `vdb_ros::fromMsg(msg)` / `fromMsgAs<GridT>(msg)`, `labelMap()` / `setLabels()` |
| `rviz_vdb_plugins` | an rviz2 display for `VdbGrid` topics: voxels (surface only by default) as GPU boxes, coloured and filtered by label |

Why: a PointCloud2 spends 16 bytes per active voxel and can't say what a
voxel means. On a semantic map at 2 cm voxels (reMap, 316k voxels), a
`VdbGrid` was **12x smaller per message** (406 kB vs 5 MB), and the legend lets
the display colour and filter by entity without any other service.

Publishing, in C++:

```cpp
#include <vdb_ros/conversions.hpp>

vdb_msgs::msg::VdbGrid msg;
openvdb::tools::prune(grid->tree());          // uniform regions -> tiles: much smaller
vdb_ros::toMsg(grid, msg, "blosc");
vdb_ros::setLabels(msg, {{42, {"apple_1", "gaze_alice"}}});
msg.header.frame_id = "map";
msg.header.stamp = node->now();
pub->publish(msg);                            // QoS: reliable, transient_local for latched maps
```

Precedents: octomap_msgs and octomap_rviz_plugins (a binary octree and its
display), and FZI's vdb_mapping_ros (OpenVDB grids serialised over ROS). As
far as we know, this is the first rviz display for VDB grids.

Build needs `libopenvdb-dev` (OpenVDB 10, Ubuntu) and TBB; OpenVDB is found
through its Find module (`cmake/vdb_ros-extras.cmake`).
