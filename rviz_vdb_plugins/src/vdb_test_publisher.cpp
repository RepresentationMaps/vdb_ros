// Copyright 2026 SocialMinds Lab, IIIA-CSIC. Apache-2.0.
//
// Publishes a synthetic, reMap-like region grid (openvdb::Int32Grid whose
// values are region indices, with a legend region -> labels) as a
// vdb_msgs/VdbGrid, to test the VdbGrid rviz display without reMap.
//
// Scene (frame "map"): a floor slab, a few small objects, two people's heads
// and their gaze cones (solid; alice's sways), plus an unlabelled blob that is
// missing from the legend. Overlaps become their own regions, as in reMap:
// e.g. the apple inside alice's cone is region {apple_1, gaze_alice}.
//
// Parameters: topic (/vdb_test), frame_id (map), rate (2.0 Hz),
// voxel_size (0.02), cone_length (2.0 m), cone_angle (15 deg),
// compression (blosc), animate (true).
// For a ~1 M voxel grid: -p cone_length:=3.0 -p cone_angle:=25.0

#include <chrono>
#include <cmath>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <openvdb/openvdb.h>
#include <openvdb/tools/Prune.h>

#include <rclcpp/rclcpp.hpp>
#include <vdb_msgs/msg/vdb_grid.hpp>
#include <vdb_ros/conversions.hpp>

namespace
{
using Vec3 = openvdb::Vec3d;

struct Entity
{
  std::string name;
  Vec3 lo, hi;                                  // world bounding box
  std::function<bool(const Vec3 &)> inside;     // world point -> inside?
};

Entity box(const std::string & name, Vec3 lo, Vec3 hi)
{
  return {name, lo, hi, [](const Vec3 &) {return true;}};
}

Entity sphere(const std::string & name, Vec3 c, double r)
{
  return {name, c - Vec3(r), c + Vec3(r), [c, r](const Vec3 & p) {
        return (p - c).lengthSqr() <= r * r;
      }};
}

Entity cylinder(const std::string & name, Vec3 base, double r, double h)
{
  return {name, base - Vec3(r, r, 0), base + Vec3(r, r, h), [base, r](const Vec3 & p) {
        const double dx = p.x() - base.x(), dy = p.y() - base.y();
        return dx * dx + dy * dy <= r * r;
      }};
}

Entity cone(const std::string & name, Vec3 apex, Vec3 target, double length, double half_angle)
{
  Vec3 d = target - apex;
  d.normalize();
  const double tan_a = std::tan(half_angle);
  const Vec3 base = apex + d * length;
  const double r = length * tan_a;
  Vec3 lo = apex, hi = apex;
  for (int i = 0; i < 3; ++i) {
    // the base disk's extent along axis i is r * sqrt(1 - d_i^2)
    const double e = r * std::sqrt(std::max(0.0, 1.0 - d[i] * d[i]));
    lo[i] = std::min(lo[i], base[i] - e);
    hi[i] = std::max(hi[i], base[i] + e);
  }
  return {name, lo, hi, [apex, d, length, tan_a](const Vec3 & p) {
        if (p.z() < 0.0) {
          return false;  // cut by the floor
        }
        const Vec3 v = p - apex;
        const double t = v.dot(d);
        if (t < 0.0 || t > length) {
          return false;
        }
        const double rr = t * tan_a;
        return (v - d * t).lengthSqr() <= rr * rr;
      }};
}
}  // namespace

class VdbTestPublisher : public rclcpp::Node
{
public:
  VdbTestPublisher()
  : Node("vdb_test_publisher")
  {
    openvdb::initialize();
    topic_ = declare_parameter<std::string>("topic", "/vdb_test");
    frame_id_ = declare_parameter<std::string>("frame_id", "map");
    const double rate = declare_parameter<double>("rate", 2.0);
    voxel_size_ = declare_parameter<double>("voxel_size", 0.02);
    cone_length_ = declare_parameter<double>("cone_length", 2.0);
    cone_angle_ = declare_parameter<double>("cone_angle", 15.0) * M_PI / 180.0;
    compression_ = declare_parameter<std::string>("compression", "blosc");
    animate_ = declare_parameter<bool>("animate", true);

    pub_ = create_publisher<vdb_msgs::msg::VdbGrid>(
      topic_, rclcpp::QoS(1).reliable().transient_local());
    start_ = now();
    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / rate), [this] {publish();});
    RCLCPP_INFO(get_logger(), "publishing a synthetic region grid on %s", topic_.c_str());
  }

private:
  void publish()
  {
    const auto t0 = std::chrono::steady_clock::now();
    const double t = animate_ ? (now() - start_).seconds() : 0.0;

    const Vec3 table_target(0.5, 0.1 + 0.25 * std::sin(0.6 * t), 0.1);
    const Vec3 alice_head(-0.8, 0.0, 1.2), bob_head(1.4, 0.9, 1.25);
    std::vector<Entity> entities = {
      box("floor", Vec3(-1.0, -1.0, 0.0), Vec3(1.5, 1.0, 0.039)),
      sphere("apple_1", Vec3(0.5, 0.1, 0.1), 0.05),
      sphere("apple_2", Vec3(0.2, -0.2, 0.09), 0.045),
      box("cereal_box_1", Vec3(0.3, -0.45, 0.04), Vec3(0.5, -0.38, 0.34)),
      cylinder("cup_1", Vec3(0.75, 0.4, 0.04), 0.04, 0.1),
      sphere("face_alice", alice_head, 0.09),
      sphere("face_bob", bob_head, 0.09),
      cone("gaze_alice", alice_head, table_target, cone_length_, cone_angle_),
      cone("gaze_bob", bob_head, Vec3(0.5, 0.0, 0.1), cone_length_ * 0.8, cone_angle_),
    };

    // 1. bit mask of the entities containing each voxel
    auto grid = openvdb::Int32Grid::create(0);
    grid->setTransform(openvdb::math::Transform::createLinearTransform(voxel_size_));
    grid->setName("regions");
    auto acc = grid->getAccessor();
    const auto & xf = grid->transform();
    for (size_t e = 0; e < entities.size(); ++e) {
      const auto & ent = entities[e];
      const openvdb::Coord lo = xf.worldToIndexCellCentered(ent.lo);
      const openvdb::Coord hi = xf.worldToIndexCellCentered(ent.hi);
      for (int x = lo.x(); x <= hi.x(); ++x) {
        for (int y = lo.y(); y <= hi.y(); ++y) {
          for (int z = lo.z(); z <= hi.z(); ++z) {
            const openvdb::Coord c(x, y, z);
            if (ent.inside(xf.indexToWorld(c))) {
              acc.setValue(c, acc.getValue(c) | (1 << e));
            }
          }
        }
      }
    }
    // an unlabelled blob (value not in the legend)
    constexpr int kUnlabelled = 999;
    {
      const auto blob = sphere("", Vec3(-0.3, 0.7, 0.25), 0.07);
      const openvdb::Coord lo = xf.worldToIndexCellCentered(blob.lo);
      const openvdb::Coord hi = xf.worldToIndexCellCentered(blob.hi);
      for (int x = lo.x(); x <= hi.x(); ++x) {
        for (int y = lo.y(); y <= hi.y(); ++y) {
          for (int z = lo.z(); z <= hi.z(); ++z) {
            const openvdb::Coord c(x, y, z);
            if (blob.inside(xf.indexToWorld(c))) {
              acc.setValue(c, -1);  // marker, remapped below
            }
          }
        }
      }
    }

    // 2. masks -> region indices (1, 2, ...), as reMap's RegionsRegister does
    std::map<int, int> region_of_mask;
    std::map<int64_t, std::vector<std::string>> legend;
    for (auto it = grid->beginValueOn(); it; ++it) {
      const int mask = *it;
      if (mask == -1) {
        it.setValue(kUnlabelled);
        continue;
      }
      auto [r, inserted] = region_of_mask.try_emplace(
        mask, static_cast<int>(region_of_mask.size()) + 1);
      if (inserted) {
        std::vector<std::string> names;
        for (size_t e = 0; e < entities.size(); ++e) {
          if (mask & (1 << e)) {
            names.push_back(entities[e].name);
          }
        }
        legend[r->second] = names;
      }
      it.setValue(r->second);
    }
    openvdb::tools::prune(grid->tree());  // uniform leaves -> tiles

    vdb_msgs::msg::VdbGrid msg;
    msg.header.stamp = now();
    msg.header.frame_id = frame_id_;
    vdb_ros::toMsg(grid, msg, compression_);
    vdb_ros::setLabels(msg, legend);
    msg.is_delta = false;
    msg.sequence = seq_++;
    pub_->publish(msg);

    const double ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - t0).count();
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "grid: %lu active voxels, %lu leaves, %lu tiles, %zu regions, %zu kB, built in %.0f ms",
      static_cast<unsigned long>(grid->activeVoxelCount()),
      static_cast<unsigned long>(grid->tree().leafCount()),
      static_cast<unsigned long>(grid->tree().activeTileCount()),
      legend.size(), msg.data.size() / 1024, ms);
  }

  std::string topic_, frame_id_, compression_;
  double voxel_size_, cone_length_, cone_angle_;
  bool animate_;
  uint32_t seq_ = 0;
  rclcpp::Time start_;
  rclcpp::Publisher<vdb_msgs::msg::VdbGrid>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<VdbTestPublisher>());
  rclcpp::shutdown();
  return 0;
}
