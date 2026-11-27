// Copyright 2026 SocialMinds Lab, IIIA-CSIC. Apache-2.0.

#include "rviz_vdb_plugins/voxel_extraction.hpp"

#include <fnmatch.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <limits>
#include <type_traits>
#include <utility>

#include <tbb/blocked_range.h>
#include <tbb/enumerable_thread_specific.h>
#include <tbb/parallel_for.h>
#include <tbb/parallel_reduce.h>

namespace rviz_vdb_plugins
{

// ---------------------------------------------------------------- helpers

std::vector<std::string> parsePatterns(const std::string & list)
{
  std::vector<std::string> out;
  size_t start = 0;
  while (start <= list.size()) {
    size_t end = list.find(',', start);
    if (end == std::string::npos) {
      end = list.size();
    }
    std::string p = list.substr(start, end - start);
    const auto first = p.find_first_not_of(" \t\n");
    const auto last = p.find_last_not_of(" \t\n");
    if (first != std::string::npos) {
      out.push_back(p.substr(first, last - first + 1));
    }
    start = end + 1;
  }
  return out;
}

bool matchesAny(const std::vector<std::string> & patterns, const std::string & label)
{
  for (const auto & p : patterns) {
    if (fnmatch(p.c_str(), label.c_str(), 0) == 0) {
      return true;
    }
  }
  return false;
}

namespace
{
Rgb hsv(float h, float s, float v)
{
  h = h - std::floor(h);
  const float hh = h * 6.f;
  const int i = static_cast<int>(hh) % 6;
  const float f = hh - std::floor(hh);
  const float p = v * (1.f - s), q = v * (1.f - s * f), t = v * (1.f - s * (1.f - f));
  switch (i) {
    case 0: return {v, t, p};
    case 1: return {q, v, p};
    case 2: return {p, v, t};
    case 3: return {p, q, v};
    case 4: return {t, p, v};
    default: return {v, p, q};
  }
}

Rgb colorFromHash(uint64_t h)
{
  const float hue = static_cast<float>(h & 0xffffff) / 16777216.f;
  const float sat = 0.55f + 0.4f * static_cast<float>((h >> 24) & 0xff) / 255.f;
  const float val = 0.75f + 0.25f * static_cast<float>((h >> 32) & 0xff) / 255.f;
  return hsv(hue, sat, val);
}

uint64_t splitmix64(uint64_t x)
{
  x += 0x9e3779b97f4a7c15ULL;
  x = (x ^ (x >> 30)) * 0xbf58476d1ce4e5b9ULL;
  x = (x ^ (x >> 27)) * 0x94d049bb133111ebULL;
  return x ^ (x >> 31);
}
}  // namespace

Rgb hashColor(const std::string & s)
{
  uint64_t h = 1469598103934665603ULL;  // FNV-1a
  for (unsigned char c : s) {
    h = (h ^ c) * 1099511628211ULL;
  }
  return colorFromHash(splitmix64(h));
}

Rgb hashColor(int64_t v)
{
  return colorFromHash(splitmix64(static_cast<uint64_t>(v)));
}

Rgb rainbow(float t)
{
  t = std::clamp(t, 0.f, 1.f);
  return hsv((1.f - t) * (2.f / 3.f), 1.f, 1.f);  // blue (low) -> red (high)
}

// ------------------------------------------------------------- StyleTable

StyleTable::StyleTable(
  const std::map<int64_t, std::vector<std::string>> & legend,
  const StyleSettings & settings)
: settings_(settings)
{
  std::unordered_map<std::string, int> label_index;
  for (const auto & [key, labels] : legend) {
    if (labels.empty()) {
      continue;  // treated as unlabelled
    }
    std::vector<const std::string *> kept;
    for (const auto & l : labels) {
      if (!matchesAny(settings.exclude, l)) {
        kept.push_back(&l);
      }
    }
    ValueStyle style;
    style.visible = !kept.empty();
    const std::string * include_match = nullptr;
    if (style.visible && !settings.include.empty()) {
      for (const auto * l : kept) {
        if (matchesAny(settings.include, *l)) {
          include_match = l;
          break;
        }
      }
      style.visible = include_match != nullptr;
    }
    if (!style.visible) {
      styles_[key] = style;
      continue;
    }
    // colour label
    const std::string * color_label = nullptr;
    for (const auto & p : settings.color_priority) {
      for (const auto * l : kept) {
        if (fnmatch(p.c_str(), l->c_str(), 0) == 0) {
          color_label = l;
          break;
        }
      }
      if (color_label) {
        break;
      }
    }
    if (!color_label) {
      color_label = include_match ? include_match : kept.front();
    }
    auto [it, inserted] = label_index.try_emplace(*color_label, static_cast<int>(labels_.size()));
    if (inserted) {
      labels_.push_back(*color_label);
      label_colors_.push_back(hashColor(*color_label));
    }
    style.label = it->second;
    switch (settings.color_mode) {
      case ColorMode::Label: style.color = label_colors_[style.label]; break;
      case ColorMode::Value: style.color = hashColor(key); break;
      default: style.color = settings.flat_color; break;
    }
    styles_[key] = style;
  }
}

ValueStyle StyleTable::unlabelledStyle(int64_t key) const
{
  ValueStyle style;
  style.visible = settings_.show_unlabelled;
  switch (settings_.color_mode) {
    case ColorMode::Label: style.color = settings_.unlabelled_color; break;
    case ColorMode::Value: style.color = hashColor(key); break;
    default: style.color = settings_.flat_color; break;
  }
  return style;
}

// ------------------------------------------------------------- extraction

namespace
{

template<typename T>
inline int64_t toKey(const T & v)
{
  if constexpr (std::is_floating_point_v<T>) {
    return static_cast<int64_t>(std::llround(v));
  } else {
    return static_cast<int64_t>(v);
  }
}

template<typename GridT>
class Extractor
{
  using TreeT = typename GridT::TreeType;
  using LeafT = typename TreeT::LeafNodeType;
  using ValueT = typename GridT::ValueType;
  using AccessorT = typename GridT::ConstUnsafeAccessor;
  static constexpr int D = static_cast<int>(LeafT::DIM);
  static constexpr int L2 = static_cast<int>(LeafT::LOG2DIM);

  struct Tile
  {
    openvdb::CoordBBox bbox;
    ValueT value;
  };

  struct Local
  {
    Local(const TreeT & tree, size_t nlabels)
    : acc(tree), label_counts(nlabels, 0) {}
    AccessorT acc;
    std::vector<Box> boxes;
    std::vector<uint64_t> label_counts;
    uint64_t unlabelled = 0;
    // one-entry style cache: neighbouring voxels mostly share a value
    int64_t cached_key = std::numeric_limits<int64_t>::min();
    ValueStyle cached;
  };

public:
  Extractor(const GridT & grid, const StyleTable & styles, const ExtractSettings & settings)
  : grid_(grid), tree_(grid.tree()), styles_(styles), settings_(settings)
  {
    const auto & xform = grid.transform();
    linear_ = xform.isLinear();
    if (linear_) {
      mat_ = xform.baseMap()->getAffineMap()->getMat4();
    }
  }

  ExtractResult run()
  {
    ExtractResult result;
    result.active_voxels = tree_.activeVoxelCount();
    const double vs = grid_.voxelSize()[0];
    result.box_size = settings_.mode == RenderMode::Leaves ? vs * D : vs;

    std::vector<const LeafT *> leaves;
    leaves.reserve(tree_.leafCount());
    for (auto it = tree_.cbeginLeaf(); it; ++it) {
      leaves.push_back(it.getLeaf());
    }
    std::vector<Tile> tiles;
    {
      auto it = tree_.cbeginValueOn();
      it.setMaxDepth(decltype(it)::LEAF_DEPTH - 1);  // tiles only
      for (; it; ++it) {
        if (it.isTileValue()) {
          openvdb::CoordBBox bbox;
          it.getBoundingBox(bbox);
          tiles.push_back({bbox, it.getValue()});
        }
      }
    }
    result.leaf_count = leaves.size();
    result.tile_count = tiles.size();

    const size_t nlabels = styles_.labels().size();
    tbb::enumerable_thread_specific<Local> locals([&] {return Local(tree_, nlabels);});

    tbb::parallel_for(
      tbb::blocked_range<size_t>(0, leaves.size(), 16),
      [&](const tbb::blocked_range<size_t> & r) {
        Local & local = locals.local();
        for (size_t i = r.begin(); i != r.end(); ++i) {
          if (full()) {
            return;
          }
          const size_t before = local.boxes.size();
          processLeaf(*leaves[i], local);
          count_ += local.boxes.size() - before;
        }
      });
    tbb::parallel_for(
      tbb::blocked_range<size_t>(0, tiles.size(), 1),
      [&](const tbb::blocked_range<size_t> & r) {
        Local & local = locals.local();
        for (size_t i = r.begin(); i != r.end(); ++i) {
          if (full()) {
            return;
          }
          processTile(tiles[i], local);
        }
      });

    size_t total = 0;
    for (auto & l : locals) {
      total += l.boxes.size();
    }
    result.boxes.reserve(std::min(total, settings_.max_boxes));
    result.label_counts.assign(nlabels, 0);
    for (auto & l : locals) {
      for (size_t i = 0; i < nlabels; ++i) {
        result.label_counts[i] += l.label_counts[i];
      }
      result.unlabelled_count += l.unlabelled;
      const size_t room = settings_.max_boxes - result.boxes.size();
      if (l.boxes.size() > room) {
        result.boxes.insert(result.boxes.end(), l.boxes.begin(), l.boxes.begin() + room);
      } else {
        result.boxes.insert(result.boxes.end(), l.boxes.begin(), l.boxes.end());
      }
    }
    result.truncated = truncated_ || total > settings_.max_boxes;
    return result;
  }

private:
  bool full()
  {
    if (count_.load(std::memory_order_relaxed) >= settings_.max_boxes) {
      truncated_ = true;
      return true;
    }
    return false;
  }

  const ValueStyle & style(Local & local, int64_t key) const
  {
    if (key != local.cached_key) {
      local.cached = styles_.lookup(key);
      local.cached_key = key;
    }
    return local.cached;
  }

  void emit(Local & local, const openvdb::Vec3d & index_pos, const ValueStyle & s) const
  {
    const openvdb::Vec3d w = linear_ ? mat_.transform(index_pos) :
      grid_.transform().indexToWorld(index_pos);
    local.boxes.push_back(
      Box{static_cast<float>(w.x()), static_cast<float>(w.y()), static_cast<float>(w.z()),
        s.color});
    if (s.label >= 0) {
      ++local.label_counts[s.label];
    } else {
      ++local.unlabelled;
    }
  }

  /// True if the face-neighbour (active, nv) of a drawn voxel of value `key`
  /// is not drawn (or, with value_boundaries, is drawn with another value).
  bool exposes(int64_t key, bool active, const ValueT & nv) const
  {
    if (!active) {
      return true;
    }
    const int64_t nkey = toKey(nv);
    if (nkey == key) {
      return false;
    }
    if (settings_.value_boundaries) {
      return true;
    }
    // look up without disturbing the centre voxel's cache entry
    return !styles_.lookup(nkey).visible;
  }

  bool probeExposes(Local & local, int64_t key, const openvdb::Coord & c) const
  {
    ValueT nv;
    const bool active = local.acc.probeValue(c, nv);
    return exposes(key, active, nv);
  }

  void processLeaf(const LeafT & leaf, Local & local)
  {
    const openvdb::Coord origin = leaf.origin();
    if (settings_.mode == RenderMode::Leaves) {
      for (auto it = leaf.cbeginValueOn(); it; ++it) {
        const ValueStyle s = style(local, toKey(*it));
        if (s.visible) {
          emit(local, origin.asVec3d() + openvdb::Vec3d(0.5 * (D - 1)), s);
          return;
        }
      }
      return;
    }
    const bool all = settings_.mode == RenderMode::All;
    for (auto it = leaf.cbeginValueOn(); it; ++it) {
      const int64_t key = toKey(*it);
      const ValueStyle s = style(local, key);
      if (!s.visible) {
        continue;
      }
      const openvdb::Index off = it.pos();
      const openvdb::Coord ijk = origin + openvdb::Coord(
        static_cast<int>(off >> (2 * L2)), static_cast<int>((off >> L2) & (D - 1)),
        static_cast<int>(off & (D - 1)));
      bool draw = all;
      if (!draw) {
        const int lx = ijk.x() - origin.x(), ly = ijk.y() - origin.y(), lz = ijk.z() - origin.z();
        constexpr openvdb::Index SX = D * D, SY = D, SZ = 1;
        auto inside = [&](openvdb::Index noff) {
            return exposes(key, leaf.isValueOn(noff), leaf.getValue(noff));
          };
        draw =
          (lx > 0 ? inside(off - SX) : probeExposes(local, key, ijk.offsetBy(-1, 0, 0))) ||
          (lx < D - 1 ? inside(off + SX) : probeExposes(local, key, ijk.offsetBy(1, 0, 0))) ||
          (ly > 0 ? inside(off - SY) : probeExposes(local, key, ijk.offsetBy(0, -1, 0))) ||
          (ly < D - 1 ? inside(off + SY) : probeExposes(local, key, ijk.offsetBy(0, 1, 0))) ||
          (lz > 0 ? inside(off - SZ) : probeExposes(local, key, ijk.offsetBy(0, 0, -1))) ||
          (lz < D - 1 ? inside(off + SZ) : probeExposes(local, key, ijk.offsetBy(0, 0, 1)));
      }
      if (draw) {
        emit(local, ijk.asVec3d(), s);
      }
    }
  }

  void processTile(const Tile & tile, Local & local)
  {
    const int64_t key = toKey(tile.value);
    const ValueStyle s = styles_.lookup(key);
    if (!s.visible) {
      return;
    }
    const openvdb::Coord lo = tile.bbox.min(), hi = tile.bbox.max();
    size_t added = 0;
    auto flush = [&]() {count_ += added; added = 0;};

    if (settings_.mode == RenderMode::Leaves) {
      for (int x = lo.x(); x <= hi.x(); x += D) {
        if (full()) {break;}
        for (int y = lo.y(); y <= hi.y(); y += D) {
          for (int z = lo.z(); z <= hi.z(); z += D) {
            emit(local, openvdb::Vec3d(x, y, z) + openvdb::Vec3d(0.5 * (D - 1)), s);
            ++added;
          }
        }
        flush();
      }
      return;
    }
    const bool all = settings_.mode == RenderMode::All;
    for (int x = lo.x(); x <= hi.x(); ++x) {
      if (full()) {break;}
      const bool xface = x == lo.x() || x == hi.x();
      for (int y = lo.y(); y <= hi.y(); ++y) {
        const bool yface = y == lo.y() || y == hi.y();
        // interior voxels of a tile have only same-valued active neighbours
        const int zstep = (all || xface || yface) ? 1 : std::max(1, hi.z() - lo.z());
        for (int z = lo.z(); z <= hi.z(); z += zstep) {
          const openvdb::Coord c(x, y, z);
          bool draw = all;
          if (!draw) {
            draw =
              (x == lo.x() && probeExposes(local, key, c.offsetBy(-1, 0, 0))) ||
              (x == hi.x() && probeExposes(local, key, c.offsetBy(1, 0, 0))) ||
              (y == lo.y() && probeExposes(local, key, c.offsetBy(0, -1, 0))) ||
              (y == hi.y() && probeExposes(local, key, c.offsetBy(0, 1, 0))) ||
              (z == lo.z() && probeExposes(local, key, c.offsetBy(0, 0, -1))) ||
              (z == hi.z() && probeExposes(local, key, c.offsetBy(0, 0, 1)));
          }
          if (draw) {
            emit(local, c.asVec3d(), s);
            ++added;
          }
        }
      }
      flush();
    }
  }

  const GridT & grid_;
  const TreeT & tree_;
  const StyleTable & styles_;
  ExtractSettings settings_;
  bool linear_ = true;
  openvdb::math::Mat4d mat_;
  std::atomic<size_t> count_{0};
  std::atomic<bool> truncated_{false};
};

template<typename GridT>
bool tryExtract(
  const openvdb::GridBase & grid, const StyleTable & styles,
  const ExtractSettings & settings, ExtractResult & result)
{
  if (!grid.isType<GridT>()) {
    return false;
  }
  Extractor<GridT> e(static_cast<const GridT &>(grid), styles, settings);
  result = e.run();
  return true;
}

}  // namespace

ExtractResult extract(
  const openvdb::GridBase & grid, const StyleTable & styles,
  const ExtractSettings & settings)
{
  ExtractResult result;
  if (tryExtract<openvdb::Int32Grid>(grid, styles, settings, result) ||
    tryExtract<openvdb::Int64Grid>(grid, styles, settings, result) ||
    tryExtract<openvdb::FloatGrid>(grid, styles, settings, result) ||
    tryExtract<openvdb::DoubleGrid>(grid, styles, settings, result) ||
    tryExtract<openvdb::BoolGrid>(grid, styles, settings, result))
  {
    return result;
  }
  result.error = "unsupported grid type '" + grid.valueType() +
    "' (supported: int32, int64, float, double, bool)";
  return result;
}

void colorByHeight(std::vector<Box> & boxes, const double zrow[3], double tz)
{
  if (boxes.empty()) {
    return;
  }
  auto zof = [&](const Box & b) {
      return static_cast<float>(zrow[0] * b.x + zrow[1] * b.y + zrow[2] * b.z + tz);
    };
  using MinMax = std::pair<float, float>;
  const MinMax mm = tbb::parallel_reduce(
    tbb::blocked_range<size_t>(0, boxes.size(), 4096),
    MinMax{std::numeric_limits<float>::max(), std::numeric_limits<float>::lowest()},
    [&](const tbb::blocked_range<size_t> & r, MinMax m) {
      for (size_t i = r.begin(); i != r.end(); ++i) {
        const float z = zof(boxes[i]);
        m.first = std::min(m.first, z);
        m.second = std::max(m.second, z);
      }
      return m;
    },
    [](MinMax a, MinMax b) {
      return MinMax{std::min(a.first, b.first), std::max(a.second, b.second)};
    });
  const float range = std::max(mm.second - mm.first, 1e-6f);
  tbb::parallel_for(
    tbb::blocked_range<size_t>(0, boxes.size(), 4096),
    [&](const tbb::blocked_range<size_t> & r) {
      for (size_t i = r.begin(); i != r.end(); ++i) {
        boxes[i].color = rainbow((zof(boxes[i]) - mm.first) / range);
      }
    });
}

}  // namespace rviz_vdb_plugins
