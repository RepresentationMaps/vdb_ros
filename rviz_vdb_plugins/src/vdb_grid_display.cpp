// Copyright 2026 SocialMinds Lab, IIIA-CSIC. Apache-2.0.

#include "rviz_vdb_plugins/vdb_grid_display.hpp"

#include <algorithm>
#include <atomic>
#include <cstdlib>
#include <exception>
#include <utility>

#include <OgreSceneNode.h>

#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>

#include <rviz_common/display_context.hpp>
#include <rviz_common/frame_manager_iface.hpp>
#include <rviz_common/logging.hpp>
#include <rviz_common/properties/bool_property.hpp>
#include <rviz_common/properties/color_property.hpp>
#include <rviz_common/properties/enum_property.hpp>
#include <rviz_common/properties/float_property.hpp>
#include <rviz_common/properties/int_property.hpp>
#include <rviz_common/properties/property.hpp>
#include <rviz_common/properties/status_property.hpp>
#include <rviz_common/properties/string_property.hpp>

#include <vdb_ros/conversions.hpp>

namespace rviz_vdb_plugins
{

using rviz_common::properties::BoolProperty;
using rviz_common::properties::ColorProperty;
using rviz_common::properties::EnumProperty;
using rviz_common::properties::FloatProperty;
using rviz_common::properties::IntProperty;
using rviz_common::properties::Property;
using rviz_common::properties::StatusProperty;
using rviz_common::properties::StringProperty;

namespace
{
using Clock = std::chrono::steady_clock;

double msSince(Clock::time_point t0)
{
  return std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
}

constexpr size_t kMaxLegendEntries = 200;
constexpr size_t kUploadPointsPerFrame = 200000;
}  // namespace

VdbGridDisplay::VdbGridDisplay()
{
  render_mode_property_ = new EnumProperty(
    "Render mode", "Surface voxels",
    "Surface voxels: the drawn voxels that have a face-neighbour which is not drawn "
    "(inactive, filtered out, or of another value: see 'Region boundaries'): the shell of "
    "solid volumes, typically 5-20x fewer boxes than all voxels.\n"
    "All voxels: every active voxel (tiles expanded).\n"
    "Leaf blocks: one box per 8x8x8 block holding a drawn voxel (tiles expanded to blocks), "
    "for an overview of large grids.",
    this, SLOT(updateExtraction()));
  render_mode_property_->addOption("Surface voxels", static_cast<int>(RenderMode::Surface));
  render_mode_property_->addOption("All voxels", static_cast<int>(RenderMode::All));
  render_mode_property_->addOption("Leaf blocks", static_cast<int>(RenderMode::Leaves));

  value_boundaries_property_ = new BoolProperty(
    "Region boundaries", true,
    "Surface mode: a voxel next to a voxel of another value is a surface voxel too, so that "
    "regions nested in others (an object inside a gaze cone) get their own shell. Off: only "
    "the outer shell of the drawn voxels.",
    render_mode_property_, SLOT(updateExtraction()), this);

  max_boxes_property_ = new IntProperty(
    "Max boxes", 2000000,
    "Safety cap on the number of drawn boxes; extraction stops (with a warning) beyond it.",
    this, SLOT(updateExtraction()), this, 1000, 50000000);

  box_scale_property_ = new FloatProperty(
    "Box scale", 1.0f,
    "Box edge as a fraction of the voxel (or leaf block) size; < 1 leaves gaps between boxes.",
    this, SLOT(updateAppearance()), this);
  box_scale_property_->setMin(0.05f);
  box_scale_property_->setMax(1.0f);

  alpha_property_ = new FloatProperty(
    "Alpha", 1.0f, "Opacity of the boxes (0: transparent, 1: opaque).",
    this, SLOT(updateAppearance()), this);
  alpha_property_->setMin(0.0f);
  alpha_property_->setMax(1.0f);

  color_mode_property_ = new EnumProperty(
    "Color mode", "Label",
    "Label: a stable colour per label (a voxel's value may carry several labels: see "
    "'Color priority').\nValue: the grid value (region index) hashed.\n"
    "Height: z in the fixed frame, blue (low) to red (high).\nFlat color: one colour.",
    this, SLOT(updateExtraction()));
  color_mode_property_->addOption("Label", static_cast<int>(ColorMode::Label));
  color_mode_property_->addOption("Value", static_cast<int>(ColorMode::Value));
  color_mode_property_->addOption("Height", static_cast<int>(ColorMode::Height));
  color_mode_property_->addOption("Flat color", static_cast<int>(ColorMode::Flat));
  connect(
    color_mode_property_, SIGNAL(changed()), this, SLOT(updateColorModeVisibility()));

  flat_color_property_ = new ColorProperty(
    "Color", QColor(200, 200, 200), "Colour of all boxes in 'Flat color' mode.",
    color_mode_property_, SLOT(updateExtraction()), this);

  color_priority_property_ = new StringProperty(
    "Color priority", "",
    "Label mode, comma-separated globs: a value with several (non-excluded) labels takes the "
    "colour of its label matching the first pattern here that matches one of them (e.g. "
    "'apple_*,*_box_*'). Default: its first label matching an include pattern, else its "
    "first label.",
    color_mode_property_, SLOT(updateExtraction()), this);

  include_property_ = new StringProperty(
    "Include labels", "",
    "Comma-separated globs (e.g. 'apple_*,cereal_*'); empty: all labels. For a voxel whose "
    "value has labels L: the labels matching an exclude pattern are dropped first; the voxel "
    "is shown if some remaining label matches an include pattern (or the include list is "
    "empty). E.g. exclude 'gaze_*': region {apple_1, gaze_alice} is still shown, as apple_1; "
    "region {gaze_alice} is hidden.",
    this, SLOT(updateExtraction()), this);

  exclude_property_ = new StringProperty(
    "Exclude labels", "",
    "Comma-separated globs (e.g. 'gaze_*,face_*'). A label matching one of them is ignored; "
    "a voxel all of whose labels are excluded is hidden (see 'Include labels').",
    this, SLOT(updateExtraction()), this);

  show_unlabelled_property_ = new BoolProperty(
    "Show unlabelled", true,
    "Show voxels whose value has no labels in the message legend (independent of the "
    "include / exclude lists, which only apply to labels).",
    this, SLOT(updateExtraction()), this);

  legend_property_ = new Property(
    "Legend", QVariant(),
    "The colour labels of the drawn voxels, with their number of boxes (read-only).", this);
  legend_property_->setReadOnly(true);
}

VdbGridDisplay::~VdbGridDisplay()
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stop_ = true;
  }
  cv_.notify_all();
  if (worker_.joinable()) {
    worker_.join();
  }
  if (initialized()) {
    clearCloud();
  }
}

void VdbGridDisplay::onInitialize()
{
  verbose_ = std::getenv("RVIZ_VDB_VERBOSE") != nullptr;
  MFDClass::onInitialize();
  updateColorModeVisibility();
  worker_ = std::thread(&VdbGridDisplay::workerLoop, this);
}

void VdbGridDisplay::reset()
{
  MFDClass::reset();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    pending_.reset();
    result_.reset();
    ++generation_;
  }
  clearCloud();
  last_msg_.reset();
  msg_rate_ = 0.0;
}

void VdbGridDisplay::clearCloud()
{
  staging_.reset();
  staging_clouds_.clear();
  for (auto & c : clouds_) {
    scene_node_->detachObject(c.get());
  }
  clouds_.clear();
}

void VdbGridDisplay::updateColorModeVisibility()
{
  const auto mode = static_cast<ColorMode>(color_mode_property_->getOptionInt());
  flat_color_property_->setHidden(mode != ColorMode::Flat);
  color_priority_property_->setHidden(mode != ColorMode::Label);
}

void VdbGridDisplay::processMessage(vdb_msgs::msg::VdbGrid::ConstSharedPtr msg)
{
  if (msg->is_delta) {
    setStatus(
      StatusProperty::Warn, "Delta",
      "incremental (is_delta) messages are not supported yet: ignored");
    return;
  }
  Ogre::Vector3 position;
  Ogre::Quaternion orientation;
  if (!context_->getFrameManager()->getTransform(msg->header, position, orientation)) {
    setStatus(
      StatusProperty::Error, "Transform",
      QString("No transform from [%1] to [%2]").arg(
        QString::fromStdString(msg->header.frame_id), fixed_frame_));
    return;
  }
  deleteStatus("Transform");

  const auto now = Clock::now();
  if (last_msg_) {
    const double dt = std::chrono::duration<double>(now - last_msg_time_).count();
    if (dt > 0.0) {
      msg_rate_ = msg_rate_ > 0.0 ? 0.7 * msg_rate_ + 0.3 / dt : 1.0 / dt;
    }
  }
  last_msg_time_ = now;
  last_msg_ = msg;
  last_position_ = position;
  last_orientation_ = orientation;

  report(
    StatusProperty::Ok, "Message",
    QString("%1 kB (%2), %3 Hz, %4 grid '%5', voxel %6 m, %7 legend entries")
    .arg(msg->data.size() / 1024.0, 0, 'f', 1)
    .arg(QString::fromStdString(msg->compression))
    .arg(msg_rate_, 0, 'f', 1)
    .arg(QString::fromStdString(msg->value_type))
    .arg(QString::fromStdString(msg->name))
    .arg(msg->voxel_size)
    .arg(msg->labels.size()));

  submit(msg);
}

void VdbGridDisplay::updateExtraction()
{
  if (last_msg_) {
    submit(last_msg_);
  }
}

void VdbGridDisplay::submit(vdb_msgs::msg::VdbGrid::ConstSharedPtr msg)
{
  auto job = std::make_unique<Job>();
  job->msg = std::move(msg);
  job->position = last_position_;
  job->orientation = last_orientation_;

  StyleSettings & st = job->style;
  st.color_mode = static_cast<ColorMode>(color_mode_property_->getOptionInt());
  const QColor c = flat_color_property_->getColor();
  st.flat_color = Rgb{
    static_cast<float>(c.redF()), static_cast<float>(c.greenF()),
    static_cast<float>(c.blueF())};
  st.include = parsePatterns(include_property_->getStdString());
  st.exclude = parsePatterns(exclude_property_->getStdString());
  st.color_priority = parsePatterns(color_priority_property_->getStdString());
  st.show_unlabelled = show_unlabelled_property_->getBool();

  ExtractSettings & ex = job->extract;
  ex.mode = static_cast<RenderMode>(render_mode_property_->getOptionInt());
  ex.value_boundaries = value_boundaries_property_->getBool();
  ex.max_boxes = static_cast<size_t>(max_boxes_property_->getInt());

  {
    std::lock_guard<std::mutex> lock(mutex_);
    job->generation = generation_;
    if (pending_ && pending_->msg != job->msg) {
      ++dropped_;  // a message that was never processed: only the last one matters
    }
    pending_ = std::move(job);
  }
  cv_.notify_one();
}

void VdbGridDisplay::workerLoop()
{
  for (;;) {
    std::unique_ptr<Job> job;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      cv_.wait(lock, [this] {return stop_ || pending_;});
      if (stop_) {
        return;
      }
      job = std::move(pending_);
    }

    auto result = std::make_unique<Result>();
    result->generation = job->generation;
    result->position = job->position;
    result->orientation = job->orientation;

    try {
      if (job->msg != decoded_msg_) {
        const auto t0 = Clock::now();
        decoded_grid_.reset();
        decoded_msg_.reset();
        decoded_grid_ = vdb_ros::fromMsg(*job->msg);
        decoded_legend_ = vdb_ros::labelMap(*job->msg);
        decoded_msg_ = job->msg;
        result->decode_ms = msSince(t0);
        result->decoded = true;
      }
      result->value_type = decoded_grid_->valueType();

      const auto t1 = Clock::now();
      StyleTable styles(decoded_legend_, job->style);
      result->stats = extract(*decoded_grid_, styles, job->extract);
      if (result->stats.error.empty()) {
        auto & boxes = result->stats.boxes;
        if (job->style.color_mode == ColorMode::Height) {
          // z in the fixed frame = row 2 of the grid frame's rotation . p + t.z
          Ogre::Matrix3 rot;
          job->orientation.ToRotationMatrix(rot);
          const double zrow[3] = {rot[2][0], rot[2][1], rot[2][2]};
          colorByHeight(boxes, zrow, job->position.z);
        }
        result->points.resize(boxes.size());
        tbb::parallel_for(
          tbb::blocked_range<size_t>(0, boxes.size(), 8192),
          [&](const tbb::blocked_range<size_t> & rg) {
            for (size_t i = rg.begin(); i != rg.end(); ++i) {
              const Box & b = boxes[i];
              auto & p = result->points[i];
              p.position = Ogre::Vector3(b.x, b.y, b.z);
              p.color = Ogre::ColourValue(b.color.r, b.color.g, b.color.b, 1.0f);
            }
          });
        result->box_size = result->stats.box_size;
        std::vector<Box>().swap(boxes);
        result->labels = styles.labels();
        result->label_colors = styles.labelColors();
      }
      result->extract_ms = msSince(t1);
    } catch (const std::exception & e) {
      decoded_grid_.reset();
      decoded_msg_.reset();
      result->stats.error = std::string("cannot decode the grid: ") + e.what();
    }

    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (stop_) {
        return;
      }
      result_ = std::move(result);
    }
  }
}

void VdbGridDisplay::update(float /*wall_dt*/, float /*ros_dt*/)
{
  std::unique_ptr<Result> result;
  uint64_t dropped = 0;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (result_ && result_->generation != generation_) {
      result_.reset();
    }
    // An unfinished upload is completed first (else a large grid published
    // faster than it uploads would never show); the newest result waits.
    if (result_ && !staging_) {
      result = std::move(result_);
    }
    dropped = dropped_;
  }
  if (result) {
    startUpload(std::move(result));
  }
  if (staging_) {
    continueUpload();
  }
  if (dropped != reported_dropped_) {
    reported_dropped_ = dropped;
    setStatus(
      StatusProperty::Ok, "Dropped",
      QString("%1 messages skipped (arrived while the previous one was being processed)")
      .arg(dropped));
  }
}

void VdbGridDisplay::report(
  StatusProperty::Level level, const QString & name, const QString & text)
{
  setStatus(level, name, text);
  if (verbose_) {
    RVIZ_COMMON_LOG_INFO_STREAM(
      "[" << getName().toStdString() << "] " << name.toStdString() << ": " <<
        text.toStdString());
  }
}

void VdbGridDisplay::startUpload(std::unique_ptr<Result> r)
{
  if (!r->stats.error.empty()) {
    report(StatusProperty::Error, "Grid", QString::fromStdString(r->stats.error));
    clearCloud();
    return;
  }
  deleteStatus("Grid");
  staging_ = std::move(r);
  staged_points_ = 0;
  staging_ms_ = 0.0;
  staging_frames_ = 0;
  staging_clouds_.clear();
}

std::shared_ptr<rviz_rendering::PointCloud> VdbGridDisplay::makeCloud(double box_size)
{
  auto cloud = std::make_shared<rviz_rendering::PointCloud>();
  static std::atomic<uint64_t> counter{0};  // Ogre needs unique names per scene node
  cloud->setName(getName().toStdString() + "_cloud_" + std::to_string(counter++));
  cloud->setRenderMode(rviz_rendering::PointCloud::RM_BOXES);
  const float s = static_cast<float>(box_size * box_scale_property_->getFloat());
  cloud->setDimensions(s, s, s);
  cloud->setAlpha(alpha_property_->getFloat());
  return cloud;
}

void VdbGridDisplay::continueUpload()
{
  // Copying the points into GPU buffers costs ~0.15 us per box on the render
  // thread. Large results are uploaded over several frames, a chunk (a
  // PointCloud) per frame, off-screen while the previous clouds stay
  // visible, then swapped in.
  const auto t0 = Clock::now();
  Result & r = *staging_;
  const size_t n = std::min(kUploadPointsPerFrame, r.points.size() - staged_points_);
  if (n > 0) {
    auto cloud = makeCloud(r.box_size);
    auto begin = r.points.begin() + static_cast<std::ptrdiff_t>(staged_points_);
    cloud->addPoints(begin, begin + static_cast<std::ptrdiff_t>(n));
    staging_clouds_.push_back(std::move(cloud));
    staged_points_ += n;
  }
  staging_ms_ += msSince(t0);
  ++staging_frames_;
  if (staged_points_ < r.points.size()) {
    return;
  }

  for (auto & c : clouds_) {
    scene_node_->detachObject(c.get());
  }
  clouds_ = std::move(staging_clouds_);
  staging_clouds_.clear();
  for (auto & c : clouds_) {
    scene_node_->attachObject(c.get());
  }
  box_size_ = r.box_size;
  scene_node_->setPosition(r.position);
  scene_node_->setOrientation(r.orientation);

  const ExtractResult & st = r.stats;
  report(
    StatusProperty::Ok, "Grid",
    QString("%1 active voxels (%2 leaves, %3 tiles), %4 colour labels")
    .arg(st.active_voxels).arg(st.leaf_count).arg(st.tile_count).arg(r.labels.size()));
  const QString mode = render_mode_property_->getString();
  if (st.truncated) {
    report(
      StatusProperty::Warn, "Boxes",
      QString("%1 boxes drawn (%2): 'Max boxes' reached, the grid is only partly drawn")
      .arg(r.points.size()).arg(mode));
  } else {
    report(
      StatusProperty::Ok, "Boxes",
      QString("%1 boxes drawn (%2, %3 m)").arg(r.points.size()).arg(mode).arg(box_size_));
  }
  report(
    StatusProperty::Ok, "Timing",
    QString("%1extraction %2 ms (worker thread); upload %3 ms in %4 frame(s)")
    .arg(r.decoded ? QString("decode %1 ms, ").arg(r.decode_ms, 0, 'f', 1) : QString())
    .arg(r.extract_ms, 0, 'f', 1).arg(staging_ms_, 0, 'f', 1).arg(staging_frames_));

  updateLegend(r);
  staging_.reset();
  context_->queueRender();
}

void VdbGridDisplay::updateLegend(const Result & r)
{
  // entries sorted by box count, most frequent first
  std::vector<size_t> order;
  for (size_t i = 0; i < r.labels.size(); ++i) {
    if (r.stats.label_counts[i] > 0) {
      order.push_back(i);
    }
  }
  std::sort(
    order.begin(), order.end(), [&](size_t a, size_t b) {
      return r.stats.label_counts[a] > r.stats.label_counts[b];
    });
  if (order.size() > kMaxLegendEntries) {
    order.resize(kMaxLegendEntries);
  }

  std::map<std::string, std::pair<QColor, uint64_t>> wanted;
  for (size_t i : order) {
    const Rgb & c = r.label_colors[i];
    wanted[r.labels[i]] = {
      QColor::fromRgbF(c.r, c.g, c.b), r.stats.label_counts[i]};
  }
  if (r.stats.unlabelled_count > 0) {
    wanted["(unlabelled)"] = {QColor(153, 153, 153), r.stats.unlabelled_count};
  }

  // rebuild only when the set of labels changed, else update in place
  bool same = wanted.size() == legend_entries_.size();
  if (same) {
    for (const auto & [name, _] : wanted) {
      if (!legend_entries_.count(name)) {
        same = false;
        break;
      }
    }
  }
  if (!same) {
    legend_property_->removeChildren();
    legend_entries_.clear();
    for (const auto & [name, cc] : wanted) {
      auto * p = new ColorProperty(
        QString::fromStdString(name), cc.first, "", legend_property_);
      p->setReadOnly(true);
      legend_entries_[name] = p;
    }
  }
  for (const auto & [name, cc] : wanted) {
    auto * p = legend_entries_[name];
    p->setColor(cc.first);
    p->setDescription(
      QString("%1: %2 boxes").arg(QString::fromStdString(name)).arg(cc.second));
  }
  legend_property_->setValue(QString("%1 labels").arg(wanted.size()));
}

void VdbGridDisplay::updateAppearance()
{
  const float scale = box_scale_property_->getFloat(), alpha = alpha_property_->getFloat();
  for (auto & c : clouds_) {
    const float s = static_cast<float>(box_size_ * scale);
    c->setDimensions(s, s, s);
    c->setAlpha(alpha);
  }
  for (auto & c : staging_clouds_) {
    const float s = static_cast<float>(staging_->box_size * scale);
    c->setDimensions(s, s, s);
    c->setAlpha(alpha);
  }
  context_->queueRender();
}

}  // namespace rviz_vdb_plugins

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(rviz_vdb_plugins::VdbGridDisplay, rviz_common::Display)
