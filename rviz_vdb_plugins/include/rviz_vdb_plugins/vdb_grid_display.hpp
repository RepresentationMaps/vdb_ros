// Copyright 2026 SocialMinds Lab, IIIA-CSIC. Apache-2.0.
//
// rviz2 display of vdb_msgs/VdbGrid: decodes the OpenVDB grid and extracts
// the voxels to draw in a worker thread, draws them as instanced boxes.

#ifndef RVIZ_VDB_PLUGINS__VDB_GRID_DISPLAY_HPP_
#define RVIZ_VDB_PLUGINS__VDB_GRID_DISPLAY_HPP_

#include <chrono>
#include <condition_variable>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <OgreQuaternion.h>
#include <OgreVector.h>

#include <rviz_common/message_filter_display.hpp>
#include <rviz_common/properties/status_property.hpp>
#include <rviz_rendering/objects/point_cloud.hpp>
#include <vdb_msgs/msg/vdb_grid.hpp>

#include "rviz_vdb_plugins/voxel_extraction.hpp"

namespace rviz_common::properties
{
class BoolProperty;
class ColorProperty;
class EnumProperty;
class FloatProperty;
class IntProperty;
class Property;
class StringProperty;
}  // namespace rviz_common::properties

namespace rviz_vdb_plugins
{

class VdbGridDisplay : public rviz_common::MessageFilterDisplay<vdb_msgs::msg::VdbGrid>
{
  Q_OBJECT

public:
  VdbGridDisplay();
  ~VdbGridDisplay() override;

  void reset() override;
  void update(float wall_dt, float ros_dt) override;

protected:
  void onInitialize() override;
  void processMessage(vdb_msgs::msg::VdbGrid::ConstSharedPtr msg) override;

private Q_SLOTS:
  void updateExtraction();   // a property that needs a new extraction changed
  void updateAppearance();   // alpha / box scale: no new extraction
  void updateColorModeVisibility();

private:
  struct Job
  {
    vdb_msgs::msg::VdbGrid::ConstSharedPtr msg;
    StyleSettings style;
    ExtractSettings extract;
    Ogre::Vector3 position;
    Ogre::Quaternion orientation;
    uint64_t generation = 0;
  };

  struct Result
  {
    std::vector<rviz_rendering::PointCloud::Point> points;
    double box_size = 0.0;
    Ogre::Vector3 position;
    Ogre::Quaternion orientation;
    uint64_t generation = 0;
    ExtractResult stats;  // boxes moved out
    std::vector<std::string> labels;
    std::vector<Rgb> label_colors;
    double decode_ms = 0.0, extract_ms = 0.0;
    bool decoded = false;  // a new message was decoded (vs. re-extraction)
    std::string value_type;
  };

  void submit(vdb_msgs::msg::VdbGrid::ConstSharedPtr msg);
  void workerLoop();
  void startUpload(std::unique_ptr<Result> result);
  void continueUpload();
  std::shared_ptr<rviz_rendering::PointCloud> makeCloud(double box_size);
  void updateLegend(const Result & r);
  void clearCloud();
  /// setStatus(), also logged if the environment variable RVIZ_VDB_VERBOSE is set
  void report(
    rviz_common::properties::StatusProperty::Level level, const QString & name,
    const QString & text);

  // properties
  rviz_common::properties::EnumProperty * render_mode_property_;
  rviz_common::properties::BoolProperty * value_boundaries_property_;
  rviz_common::properties::IntProperty * max_boxes_property_;
  rviz_common::properties::FloatProperty * box_scale_property_;
  rviz_common::properties::EnumProperty * color_mode_property_;
  rviz_common::properties::ColorProperty * flat_color_property_;
  rviz_common::properties::StringProperty * color_priority_property_;
  rviz_common::properties::FloatProperty * alpha_property_;
  rviz_common::properties::StringProperty * include_property_;
  rviz_common::properties::StringProperty * exclude_property_;
  rviz_common::properties::BoolProperty * show_unlabelled_property_;
  rviz_common::properties::Property * legend_property_;
  std::map<std::string, rviz_common::properties::ColorProperty *> legend_entries_;

  // rendering (render thread only)
  std::vector<std::shared_ptr<rviz_rendering::PointCloud>> clouds_;  // drawn
  double box_size_ = 0.0;
  // a result being uploaded over several frames (render thread only)
  std::unique_ptr<Result> staging_;
  std::vector<std::shared_ptr<rviz_rendering::PointCloud>> staging_clouds_;
  size_t staged_points_ = 0;
  double staging_ms_ = 0.0;
  int staging_frames_ = 0;
  uint64_t reported_dropped_ = 0;

  // last message, for re-extraction on property changes (render thread only)
  vdb_msgs::msg::VdbGrid::ConstSharedPtr last_msg_;
  Ogre::Vector3 last_position_;
  Ogre::Quaternion last_orientation_;
  std::chrono::steady_clock::time_point last_msg_time_;
  double msg_rate_ = 0.0;
  bool verbose_ = false;

  // worker
  std::thread worker_;
  std::mutex mutex_;
  std::condition_variable cv_;
  bool stop_ = false;
  std::unique_ptr<Job> pending_;           // latest job only: older ones are dropped
  std::unique_ptr<Result> result_;         // latest result only
  uint64_t generation_ = 0;                // bumped by reset(): drops in-flight results
  uint64_t dropped_ = 0;                   // messages replaced before being processed
  // worker-thread state
  vdb_msgs::msg::VdbGrid::ConstSharedPtr decoded_msg_;
  openvdb::GridBase::Ptr decoded_grid_;
  std::map<int64_t, std::vector<std::string>> decoded_legend_;
};

}  // namespace rviz_vdb_plugins

#endif  // RVIZ_VDB_PLUGINS__VDB_GRID_DISPLAY_HPP_
