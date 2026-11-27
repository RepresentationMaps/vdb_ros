// Copyright 2026 SocialMinds Lab, IIIA-CSIC. Apache-2.0.
//
// Turns an OpenVDB grid into a list of coloured boxes (one per drawn voxel or
// leaf block), with label filtering and colouring. Independent of rviz and Qt
// so that it can run in a worker thread and be unit-tested and benchmarked.

#ifndef RVIZ_VDB_PLUGINS__VOXEL_EXTRACTION_HPP_
#define RVIZ_VDB_PLUGINS__VOXEL_EXTRACTION_HPP_

#include <cstddef>
#include <cstdint>
#include <map>
#include <string>
#include <unordered_map>
#include <vector>

#include <openvdb/openvdb.h>

namespace rviz_vdb_plugins
{

enum class RenderMode
{
  Surface,  ///< active voxels with at least one face-neighbour that is not drawn
  All,      ///< every active voxel (tiles expanded)
  Leaves,   ///< one box per 8^3 block that holds a drawn voxel (tiles expanded to blocks)
};

enum class ColorMode
{
  Label,   ///< stable colour of the region's colour label
  Value,   ///< grid value hashed
  Height,  ///< z in the fixed frame, rainbow
  Flat,    ///< one colour
};

struct Rgb
{
  float r = 1.f, g = 1.f, b = 1.f;
};

/// Comma-separated glob list ("apple_*, cereal_*") -> trimmed patterns.
std::vector<std::string> parsePatterns(const std::string & list);

/// True if `label` matches one of `patterns` (fnmatch globs).
bool matchesAny(const std::vector<std::string> & patterns, const std::string & label);

/// Stable, well-spread colour of a string / an integer.
Rgb hashColor(const std::string & s);
Rgb hashColor(int64_t v);

/// Rainbow (blue -> red) for t in [0, 1].
Rgb rainbow(float t);

struct StyleSettings
{
  ColorMode color_mode = ColorMode::Label;
  Rgb flat_color{0.8f, 0.8f, 0.8f};
  Rgb unlabelled_color{0.6f, 0.6f, 0.6f};
  std::vector<std::string> include;         ///< empty: everything
  std::vector<std::string> exclude;
  std::vector<std::string> color_priority;  ///< which label of a region gives its colour
  bool show_unlabelled = true;
};

/// How one grid value is drawn.
struct ValueStyle
{
  bool visible = true;
  Rgb color;
  int label = -1;  ///< index into StyleTable::labels() of the colour label; -1: unlabelled
};

/// Per-value styles, from the message legend and the filter settings.
///
/// Filter semantics, for a value with labels L:
///   1. drop the labels of L that match an exclude pattern;
///   2. if nothing is left, the value is hidden (all its labels were excluded);
///   3. otherwise it is shown if the include list is empty or one of the
///      remaining labels matches an include pattern.
/// So with exclude "gaze_*", region {apple_1, gaze_alice} is shown (as
/// apple_1) and region {gaze_alice} is hidden. Values without a legend entry
/// (or with an empty label list) are shown iff show_unlabelled, whatever the
/// include / exclude lists.
///
/// Colour label of a shown value: the first remaining label matching the
/// first color_priority pattern that matches any, else the first remaining
/// label matching an include pattern, else the first remaining label.
class StyleTable
{
public:
  StyleTable(
    const std::map<int64_t, std::vector<std::string>> & legend,
    const StyleSettings & settings);

  ValueStyle lookup(int64_t key) const
  {
    auto it = styles_.find(key);
    if (it != styles_.end()) {
      return it->second;
    }
    return unlabelledStyle(key);
  }

  /// Distinct colour labels (indexed by ValueStyle::label).
  const std::vector<std::string> & labels() const {return labels_;}
  const std::vector<Rgb> & labelColors() const {return label_colors_;}

private:
  ValueStyle unlabelledStyle(int64_t key) const;

  StyleSettings settings_;
  std::unordered_map<int64_t, ValueStyle> styles_;
  std::vector<std::string> labels_;
  std::vector<Rgb> label_colors_;
};

struct ExtractSettings
{
  RenderMode mode = RenderMode::Surface;
  /// Surface mode: a voxel next to a drawn voxel of a different value is a
  /// surface voxel too (so that regions nested in others, e.g. an object in a
  /// gaze cone, are drawn).
  bool value_boundaries = true;
  size_t max_boxes = 2000000;
};

struct Box
{
  float x, y, z;  ///< centre, in the grid's frame (metres)
  Rgb color;
};

struct ExtractResult
{
  std::vector<Box> boxes;
  double box_size = 0.0;      ///< edge length (voxel or leaf block), metres
  bool truncated = false;     ///< max_boxes was hit
  uint64_t active_voxels = 0; ///< in the grid (tiles counted)
  size_t leaf_count = 0;
  size_t tile_count = 0;
  std::vector<uint64_t> label_counts;  ///< boxes per StyleTable label
  uint64_t unlabelled_count = 0;       ///< boxes of unlabelled values
  std::string error;          ///< non-empty: unsupported grid
};

/// Extracts the boxes of `grid` (Int32, Int64, Float, Double or Bool grid;
/// float values are rounded to look up the legend). Parallel (TBB).
ExtractResult extract(
  const openvdb::GridBase & grid, const StyleTable & styles,
  const ExtractSettings & settings);

/// Colours `boxes` by height: z' = zrow . (x, y, z) + tz is the z in the
/// fixed frame; the colour range is [min z', max z'] of the boxes.
void colorByHeight(std::vector<Box> & boxes, const double zrow[3], double tz);

}  // namespace rviz_vdb_plugins

#endif  // RVIZ_VDB_PLUGINS__VOXEL_EXTRACTION_HPP_
