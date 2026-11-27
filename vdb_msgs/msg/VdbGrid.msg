# An OpenVDB grid (https://www.openvdb.org), serialised and compressed.
#
# `data` is the output of openvdb::io::Stream for exactly one grid, written
# with the compression named in `compression`: decode it with
# vdb_ros::fromMsg() (C++), or by feeding the bytes to openvdb::io::Stream.
# A sparse grid of a million active voxels whose uniform regions are pruned
# to tiles typically serialises to a few hundred kB, against ~16 MB as a
# PointCloud2 (one 16-byte point per voxel).

std_msgs/Header header        # frame of the grid's world (index -> world) transform

string name                   # the grid's name (also stored in `data`)
string value_type             # informative: "int32", "float", "bool", "vec3s", ...
float64 voxel_size            # metres (uniform voxels; also stored in `data`)

string compression            # "blosc", "zip" or "none"

# Reserved for incremental updates. Today every message is a complete grid:
# is_delta = false, sequence counts the published grids.
bool is_delta
uint32 sequence

uint8[] data

# Optional legend: what grid values mean (e.g. a region index -> the names of
# the entities it contains). Displays use it to colour and filter by label.
ValueLabels[] labels
