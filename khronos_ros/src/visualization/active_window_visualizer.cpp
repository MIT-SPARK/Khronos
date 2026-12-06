/** -----------------------------------------------------------------------------
 * Copyright (c) 2024 Massachusetts Institute of Technology.
 * All Rights Reserved.
 *
 * AUTHORS:      Lukas Schmid <lschmid@mit.edu>, Marcus Abate <mabate@mit.edu>,
 *               Yun Chang <yunchang@mit.edu>, Luca Carlone <lcarlone@mit.edu>
 * AFFILIATION:  MIT SPARK Lab, Massachusetts Institute of Technology
 * YEAR:         2024
 * SOURCE:       https://github.com/MIT-SPARK/Khronos
 * LICENSE:      BSD 3-Clause
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright notice, this
 * list of conditions and the following disclaimer.
 *
 * 2. Redistributions in binary form must reproduce the above copyright notice,
 * this list of conditions and the following disclaimer in the documentation
 * and/or other materials provided with the distribution.
 *
 * 3. Neither the name of the copyright holder nor the names of its
 * contributors may be used to endorse or promote products derived from
 * this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 * -------------------------------------------------------------------------- */

#include "khronos_ros/visualization/active_window_visualizer.h"

#include <iomanip>
#include <sstream>

#include <config_utilities/config.h>
#include <config_utilities/factory.h>
#include <config_utilities/validation.h>
#include <cv_bridge/cv_bridge.hpp>
#include <ianvs/node_handle.h>
#include <khronos/utils/geometry_utils.h>
#include <spark_dsg/colormaps.h>

#include "khronos_ros/utils/ros_conversions.h"
#include "khronos_ros/visualization/visualization_utils.h"

namespace khronos {
namespace {

static const auto registration =
    config::RegistrationWithConfig<ActiveWindow::KhronosSink,
                                   ActiveWindowVisualizer,
                                   ActiveWindowVisualizer::Config,
                                   hydra::RobotConfig,
                                   hydra::Labelspace>("ActiveWindowVisualizer");

}

namespace colormaps = spark_dsg::colormaps;

using visualization_msgs::msg::Marker;
using visualization_msgs::msg::MarkerArray;
using ImageMsg = sensor_msgs::msg::Image;

void declare_config(ActiveWindowVisualizer::Config& config) {
  config::base<hydra::VerbosityConfig>(config);
  using namespace config;
  name("ActiveWindowVisualizer");
  field(config.global_frame_name, "global_frame_name");
  field(config.queue_size, "queue_size");
  field(config.slice_height, "slice_height", "m");
  field(config.slice_height_is_relative, "slice_height_is_relative");
  field(config.show_unknown_voxels, "show_unknown_voxels");
  field(config.dynamic_point_scale, "dynamic_point_scale", "m");
  field(config.id_color_revolutions, "id_color_revolutions");
  field(config.bounding_box_line_width, "bounding_box_line_width");
  field(config.track_label_scale, "track_label_scale", "m");
  field(config.track_label_min_observations, "track_label_min_observations");
  field(config.sensor_displays, "sensor_displays");
  field(config.marker_opacity, "marker_opacity");
  field(config.num_slices, "num_slices");
  field(config.slice_distance_multiplier, "slice_distance_multiplier");

  check(config.queue_size, GT, 0, "queue_size");
  check(config.num_slices, GT, 0, "num_slices");
  check(config.dynamic_point_scale, GT, 0, "dynamic_point_scale");
  check(config.marker_opacity, GE, 0, "marker_opacity");
  check(config.marker_opacity, LE, 255, "marker_opacity");
  check(config.id_color_revolutions, GT, 0, "id_color_revolutions");
  check(config.bounding_box_line_width, GT, 0, "bounding_box_line_width");
}

ActiveWindowVisualizer::ActiveWindowVisualizer(const Config& config,
                                               const hydra::RobotConfig& robot,
                                               const hydra::Labelspace&,
                                               const ianvs::NodeHandle* nh)
    : config(config::checkValid(config)),
      frame_(config.global_frame_name.empty() ? robot.frames.map : config.global_frame_name),
      nh_(nh ? *nh : ianvs::NodeHandle::this_node("active_window_visualizer")),
      image_pubs_(nh_),
      sensor_displays_(config.sensor_displays) {
  // Advertise all visualization topics.
  ever_free_slice_pub_ = nh_.create_publisher<Marker>("ever_free_slice", config.queue_size);
  tsdf_slice_pub_ = nh_.create_publisher<Marker>("tsdf_slice", config.queue_size);
  tracking_slice_pub_ = nh_.create_publisher<Marker>("tracking_slice", config.queue_size);
  dynamic_points_pub_ = nh_.create_publisher<Marker>("dynamic_points", config.queue_size);
  object_bb_pub_ = nh_.create_publisher<MarkerArray>("object_bounding_boxes", config.queue_size);
  track_bbox_pub_ = nh_.create_publisher<MarkerArray>("tracking/bounding_box", config.queue_size);
  track_voxels_pub_ = nh_.create_publisher<MarkerArray>("tracking/voxels", config.queue_size);
  track_accumulated_bbox_pub_ =
      nh_.create_publisher<MarkerArray>("tracking/accumulated_bounding_box", config.queue_size);
  track_accumulated_voxels_pub_ =
      nh_.create_publisher<MarkerArray>("tracking/accumulated_voxels", config.queue_size);
  track_pixels_pub_ = nh_.create_publisher<MarkerArray>("tracking/pixels", config.queue_size);
}

void ActiveWindowVisualizer::call(const FrameData& data,
                                  const VolumetricMap& map,
                                  const Tracks& tracks) const {
  stamp_ = rclcpp::Time(data.input.timestamp_ns);
  Timer timer("visualize/active_window/all", data.input.timestamp_ns);
  stamp_is_set_ = true;

  // Visualization.
  visualizeAllMaps(map, data.input.world_T_body.translation().z());
  visualizeAllFrameData(data);
  visualizeAllTracks(tracks, data);
  stamp_is_set_ = false;
}

void ActiveWindowVisualizer::visualizeAllMaps(const VolumetricMap& map, float robot_height) const {
  const bool use_stamp = !stamp_is_set_;
  if (use_stamp) {
    stamp_ = nh_.now();
    stamp_is_set_ = true;
  }

  Timer timer("visualize/active_window/map", stamp_.nanoseconds());
  visualizeEverFreeSlice(map, robot_height);
  visualizeTsdfSlice(map, robot_height);
  visualizeTrackingSlice(map, robot_height);
  if (use_stamp) {
    stamp_is_set_ = false;
  }
}

void ActiveWindowVisualizer::visualizeAllFrameData(const FrameData& data) const {
  const bool use_stamp = !stamp_is_set_;
  if (use_stamp) {
    stamp_ = rclcpp::Time(data.input.timestamp_ns);
    stamp_is_set_ = true;
  }

  Timer timer("visualize/active_window/frame_data", stamp_.nanoseconds());
  visualizeDynamicPoints(data);
  visualizeObjectBoundingBoxes(data);
  visualizeFrameImages(data);

  if (use_stamp) {
    stamp_is_set_ = false;
  }
}

void ActiveWindowVisualizer::visualizeAllTracks(const Tracks& tracks, const FrameData& data) const {
  const bool use_stamp = !stamp_is_set_;
  if (use_stamp) {
    stamp_ = nh_.now();
    stamp_is_set_ = true;
  }

  Timer timer("visualize/active_window/tracking", stamp_.nanoseconds());
  visualizeTrackBoundingBoxes(tracks);
  visualizeTrackVoxels(tracks);
  visualizeTrackAccumulated(tracks);
  visualizeTrackPixels(tracks);
  visualizeTrackingImage(tracks, data);
  if (use_stamp) {
    stamp_is_set_ = false;
  }
}

void ActiveWindowVisualizer::visualizeTrackBoundingBoxes(const Tracks& tracks) const {
  if (track_bbox_pub_->get_subscription_count() == 0u || tracks.empty()) {
    return;
  }

  MarkerArray new_markers;
  size_t id = 0u;
  std_msgs::msg::Header header;
  header.frame_id = frame_;
  header.stamp = getStamp();
  for (const Track& track : tracks) {
    BoundingBox bbox = track.last_bounding_box;
    if (bbox.type == BoundingBox::Type::INVALID) {
      // Compute the Bounding box if visualization is turned on and no Bbox exists already.
      if (!track.last_points.empty()) {
        bbox = BoundingBox(track.last_points);
      } else if (!track.last_voxels.empty()) {
        Points points;
        points.reserve(track.last_voxels.size());
        for (const auto& voxel : track.last_voxels) {
          points.emplace_back(spatial_hash::centerPointFromIndex(voxel, track.last_voxel_size));
        }
        bbox = BoundingBox(points);
      } else {
        continue;
      }
    }

    auto& marker = new_markers.markers.emplace_back(setBoundingBox(
        bbox, colormaps::quality(track.confidence), header, config.bounding_box_line_width));
    marker.id = id++;
  }

  MarkerArray msg;
  bbox_tracks_tracker_.add(new_markers, msg);
  bbox_tracks_tracker_.clearPrevious(header, msg);
  if (!msg.markers.empty()) {
    track_bbox_pub_->publish(msg);
  }
}

void ActiveWindowVisualizer::visualizeTrackVoxels(const Tracks& tracks) const {
  if (track_voxels_pub_->get_subscription_count() == 0u || tracks.empty()) {
    return;
  }

  MarkerArray new_markers;
  size_t id = 0u;
  std_msgs::msg::Header header;
  header.frame_id = frame_;
  header.stamp = getStamp();
  for (const Track& track : tracks) {
    if (track.last_voxels.empty()) {
      continue;
    }
    auto& marker = new_markers.markers.emplace_back();
    marker.action = Marker::ADD;
    marker.id = id++;
    marker.header = header;
    marker.type = Marker::CUBE_LIST;
    marker.scale = setScale(track.last_voxel_size);
    marker.color = setColor(colormaps::quality(track.confidence));
    marker.points.reserve(track.last_voxels.size());
    marker.pose.orientation.w = 1.f;
    for (const auto& voxel : track.last_voxels) {
      marker.points.emplace_back(
          setPoint(spatial_hash::centerPointFromIndex(voxel, track.last_voxel_size)));
    }
  }

  MarkerArray msg;
  voxel_tracks_tracker_.add(new_markers, msg);
  voxel_tracks_tracker_.clearPrevious(header, msg);
  if (!msg.markers.empty()) {
    track_voxels_pub_->publish(msg);
  }
}

void ActiveWindowVisualizer::visualizeTrackAccumulated(const Tracks& tracks) const {
  const bool draw_bbox = track_accumulated_bbox_pub_->get_subscription_count() > 0u;
  const bool draw_voxels = track_accumulated_voxels_pub_->get_subscription_count() > 0u;
  if (!draw_bbox && !draw_voxels) {
    return;
  }

  std_msgs::msg::Header header;
  header.frame_id = frame_;
  header.stamp = getStamp();
  const auto unconfirmed_color = setColor(spark_dsg::Color(128, 128, 128, 80));

  // Marker ids are track ids so a track keeps its marker while other tracks come and go.
  MarkerArray new_bboxes;
  MarkerArray new_voxels;
  for (const Track& track : tracks) {
    if (track.accumulated_voxels.empty()) {
      continue;
    }
    const auto color = colormaps::quality(track.confidence);

    if (draw_bbox && track.accumulated_bounding_box.isValid()) {
      const auto& bbox = track.accumulated_bounding_box;
      auto& marker = new_bboxes.markers.emplace_back(
          setBoundingBox(bbox, color, header, config.bounding_box_line_width));
      marker.ns = "boxes";
      marker.id = track.id;

      // Track id, confidence, observation count and box volume just above the box.
      auto& label = new_bboxes.markers.emplace_back();
      label.header = header;
      label.ns = "labels";
      label.id = track.id;
      label.action = Marker::ADD;
      label.type = Marker::TEXT_VIEW_FACING;
      std::stringstream text;
      text << "T" << track.id << " c=" << std::fixed << std::setprecision(2) << track.confidence
           << " n=" << track.observations.size();
      if (config.track_label_min_observations > 0) {
        text << "/" << config.track_label_min_observations;
      }
      text << " v=" << std::setprecision(1) << bbox.volume() << "m3";
      label.text = text.str();
      label.scale.z = config.track_label_scale;
      label.color = setColor(color);
      label.pose.orientation.w = 1.0;
      label.pose.position.x = bbox.world_P_center.x();
      label.pose.position.y = bbox.world_P_center.y();
      label.pose.position.z =
          bbox.world_P_center.z() + 0.5 * bbox.dimensions.z() + config.track_label_scale;
    }

    if (draw_voxels) {
      // Separate markers: RViz draws a whole marker behind the mesh if any of its points is
      // transparent, so the confirmed voxels need their own opaque marker.
      const auto make_marker = [&](const std::string& ns, const std_msgs::msg::ColorRGBA& color) {
        Marker marker;
        marker.action = Marker::ADD;
        marker.ns = ns;
        marker.id = track.id;
        marker.header = header;
        marker.type = Marker::CUBE_LIST;
        marker.scale = setScale(track.accumulated_voxel_size);
        marker.pose.orientation.w = 1.f;
        marker.color = color;
        return marker;
      };
      Marker confirmed = make_marker("confirmed", setColor(color));
      Marker unconfirmed = make_marker("unconfirmed", unconfirmed_color);
      for (const auto& [index, voxel] : track.accumulated_voxels) {
        auto& marker = voxel.hits >= track.accumulated_min_hits ? confirmed : unconfirmed;
        marker.points.emplace_back(
            setPoint(spatial_hash::centerPointFromIndex(index, track.accumulated_voxel_size)));
      }
      // Empty lists (e.g. nothing confirmed yet) are left out; MarkerTracker deletes old ones.
      for (auto* marker : {&confirmed, &unconfirmed}) {
        if (!marker->points.empty()) {
          new_voxels.markers.push_back(std::move(*marker));
        }
      }
    }
  }

  if (draw_bbox) {
    MarkerArray msg;
    accumulated_bbox_tracker_.add(new_bboxes, msg);
    accumulated_bbox_tracker_.clearPrevious(header, msg);
    if (!msg.markers.empty()) {
      track_accumulated_bbox_pub_->publish(msg);
    }
  }
  if (draw_voxels) {
    MarkerArray msg;
    accumulated_voxels_tracker_.add(new_voxels, msg);
    accumulated_voxels_tracker_.clearPrevious(header, msg);
    if (!msg.markers.empty()) {
      track_accumulated_voxels_pub_->publish(msg);
    }
  }
}

void ActiveWindowVisualizer::visualizeTrackPixels(const Tracks& tracks) const {
  if (track_pixels_pub_->get_subscription_count() == 0u || tracks.empty()) {
    return;
  }

  MarkerArray new_markers;
  size_t id = 0u;
  std_msgs::msg::Header header;
  header.frame_id = frame_;
  header.stamp = getStamp();
  for (const Track& track : tracks) {
    if (track.last_points.empty()) {
      continue;
    }
    auto& marker = new_markers.markers.emplace_back();
    marker.action = Marker::ADD;
    marker.id = id++;
    marker.header = header;
    marker.type = Marker::POINTS;
    marker.scale = setScale(config.dynamic_point_scale);
    marker.color = setColor(colormaps::quality(track.confidence));
    marker.points.reserve(track.last_points.size());
    for (const auto& point : track.last_points) {
      marker.points.emplace_back(setPoint(point));
    }
  }

  MarkerArray msg;
  pixel_tracks_tracker_.add(new_markers, msg);
  pixel_tracks_tracker_.clearPrevious(header, msg);
  if (!msg.markers.empty()) {
    track_pixels_pub_->publish(msg);
  }
}

void ActiveWindowVisualizer::visualizeTrackingImage(const Tracks& tracks,
                                                    const FrameData& data) const {
  std_msgs::msg::Header header;
  header.stamp = rclcpp::Time(data.input.timestamp_ns);

  const auto sensor_name = data.input.getSensor().name;
  const auto display = sensor_displays_.get(sensor_name);
  const auto display_config = display ? display->config : hydra::DisplayConfig{};

  image_pubs_.publish("tracking/image/" + sensor_name, [&]() {
    // Overlay tracking confidence pixels on the color image.
    auto img = data.input.color_image.clone();
    const auto sensor_T_world = data.input.getSensorPose();
    const auto& sensor = data.input.getSensor();
    for (const auto& track : tracks) {
      std::set<Pixel> reprojected_pixels;

      for (const auto& p : track.last_points) {
        int u, v;
        const Eigen::Vector3d p_sensor = sensor_T_world * Eigen::Vector3d(p[0], p[1], p[2]);
        if (sensor.projectPointToImagePlane(p_sensor.cast<float>(), u, v)) {
          reprojected_pixels.emplace(u, v);
        }
      }
      const auto color = colormaps::quality(track.confidence);
      for (const auto& pixel : reprojected_pixels) {
        applyColor(color, img.at<cv::Vec3b>(pixel.v, pixel.u), display_config.overlay_alpha);
      }
    }

    return hydra::convertImage(header, img, display_config);
  });
}

void ActiveWindowVisualizer::visualizeObjectBoundingBoxes(const FrameData& data) const {
  if (object_bb_pub_->get_subscription_count() == 0u) {
    return;
  }
  Timer timer("visualize/object_bb", stamp_.nanoseconds());

  MarkerArray new_markers;
  new_markers.markers.reserve(data.semantic_clusters.size());
  size_t id = 0u;
  std_msgs::msg::Header header;
  header.frame_id = frame_;
  header.stamp = getStamp();
  for (const auto& cluster : data.semantic_clusters) {
    if (cluster.bounding_box.isValid()) {
      auto& marker = new_markers.markers.emplace_back(
          setBoundingBox(cluster.bounding_box,
                         colormaps::rainbowId(cluster.id, config.id_color_revolutions),
                         header,
                         config.bounding_box_line_width));
      marker.id = id++;
    }
  }

  MarkerArray msg;
  object_bbs_tracker_.add(new_markers, msg);
  object_bbs_tracker_.clearPrevious(header, msg);
  if (!msg.markers.empty()) {
    object_bb_pub_->publish(msg);
  }
}

void ActiveWindowVisualizer::visualizeEverFreeSlice(const VolumetricMap& map,
                                                    float robot_height) const {
  if (ever_free_slice_pub_->get_subscription_count() == 0) {
    return;
  }
  Timer timer("visualize_ever_free_slice", stamp_.nanoseconds());
  const TrackingLayer& layer = *map.getTrackingLayer();
  Marker msg;

  // Common properties.
  msg.action = Marker::ADD;
  msg.id = 0;
  msg.header.stamp = getStamp();
  msg.header.frame_id = frame_;
  msg.type = Marker::CUBE_LIST;
  msg.scale = setScale(map.config.voxel_size);
  msg.pose.orientation.w = 1.f;

  // Setup the slice.
  float slice_height = config.slice_height;
  if (config.slice_height_is_relative) {
    slice_height += robot_height;
  }
  // const Point slice_coords(0, 0, slice_height);
  // const VoxelKey slice_key = map.getTrackingLayer()->getVoxelKey(slice_coords);

  std::vector<VoxelKey> slice_keys;
  for (uint8_t i = 0; i < config.num_slices; ++i) {
    int num_distance = (i + 1) / 2;
    float current_slice_height = slice_height + std::pow(-1, i) * num_distance *
                                                    config.slice_distance_multiplier *
                                                    map.config.voxel_size;
    const Point current_slice_coords(0, 0, current_slice_height);
    slice_keys.push_back(layer.getVoxelKey(current_slice_coords));
  }

  // Visualize.
  for (const VoxelKey& slice_key : slice_keys) {
    for (const TrackingBlock& block : layer) {
      if (block.index.z() != slice_key.first.z()) {
        continue;
      }

      for (size_t x = 0; x < block.voxels_per_side; ++x) {
        for (size_t y = 0; y < block.voxels_per_side; ++y) {
          const VoxelIndex voxel_index(x, y, slice_key.second.z());
          const TrackingVoxel& voxel = block.getVoxel(voxel_index);

          const bool is_unknown = voxel.last_observed == 0u;
          if (is_unknown && !config.show_unknown_voxels) {
            continue;
          }

          Point coords = block.getVoxelPosition(voxel_index);
          msg.points.emplace_back(setPoint(coords));
          if (is_unknown) {
            msg.colors.emplace_back(setColor(Color::gray(), config.marker_opacity));
          } else if (voxel.ever_free) {
            msg.colors.emplace_back(
                setColor(Color::green(), config.marker_opacity));  // Free voxel.
          } else {
            msg.colors.emplace_back(
                setColor(Color::red(), config.marker_opacity));  // Occupied voxel.
          }
        }
      }
    }
  }
  if (!msg.points.empty()) {
    ever_free_slice_pub_->publish(msg);
  }
}

void ActiveWindowVisualizer::visualizeTrackingSlice(const VolumetricMap& map,
                                                    float robot_height) const {
  if (tracking_slice_pub_->get_subscription_count() == 0 || !map.getTrackingLayer()) {
    return;
  }
  Timer timer("visualize_tracking_slice", stamp_.nanoseconds());
  const TrackingLayer& layer = *map.getTrackingLayer();
  Marker msg;

  // Common properties.
  msg.action = Marker::ADD;
  msg.id = 0;
  msg.header.stamp = getStamp();
  msg.header.frame_id = frame_;
  msg.type = Marker::CUBE_LIST;
  msg.scale = setScale(map.config.voxel_size);
  msg.pose.orientation.w = 1.f;

  // Setup the slice.
  float slice_height = config.slice_height;
  if (config.slice_height_is_relative) {
    slice_height += robot_height;
  }
  const Point slice_coords(0, 0, slice_height);
  const VoxelKey slice_key = layer.getVoxelKey(slice_coords);

  // Visualize.
  for (const TrackingBlock& block : layer) {
    if (block.index.z() != slice_key.first.z()) {
      continue;
    }

    for (size_t x = 0; x < block.voxels_per_side; ++x) {
      for (size_t y = 0; y < block.voxels_per_side; ++y) {
        const VoxelIndex voxel_index(x, y, slice_key.second.z());
        const TrackingVoxel& voxel = block.getVoxel(voxel_index);

        const bool is_unknown = voxel.last_observed == 0u;
        if (is_unknown && !config.show_unknown_voxels) {
          continue;
        }

        Point coords = block.getVoxelPosition(voxel_index);
        msg.points.emplace_back(setPoint(coords));
        if (is_unknown) {
          msg.colors.emplace_back(setColor(Color::gray()));
        } else {
          const float age = stamp_.seconds() - toSeconds(voxel.last_observed);
          constexpr float max_age = 3;  // TMP: should be the param.
          if (age > max_age) {
            msg.colors.emplace_back(setColor(Color::black()));
          } else {
            msg.colors.emplace_back(setColor(colormaps::ironbow(1.0f - age / max_age)));
          }
        }
      }
    }
  }
  if (!msg.points.empty()) {
    tracking_slice_pub_->publish(msg);
  }
}

void ActiveWindowVisualizer::visualizeTsdfSlice(const VolumetricMap& map,
                                                float robot_height) const {
  if (tsdf_slice_pub_->get_subscription_count() == 0) {
    return;
  }
  Timer timer("visualize_tsdf_slice", stamp_.nanoseconds());
  const TsdfLayer& layer = map.getTsdfLayer();
  Marker msg;

  // Common properties.
  msg.action = Marker::ADD;
  msg.id = 0;
  msg.header.stamp = getStamp();
  msg.header.frame_id = frame_;
  msg.type = Marker::CUBE_LIST;
  msg.scale = setScale(map.config.voxel_size);
  msg.pose.orientation.w = 1.f;

  // Setup the slice.
  float slice_height = config.slice_height;
  if (config.slice_height_is_relative) {
    slice_height += robot_height;
  }
  const Point slice_coords(0, 0, slice_height);
  const VoxelKey slice_key = layer.getVoxelKey(slice_coords);

  // Visualize.

  for (const TsdfBlock& block : layer) {
    if (block.index.z() != slice_key.first.z()) {
      continue;
    }

    for (size_t x = 0; x < block.voxels_per_side; ++x) {
      for (size_t y = 0; y < block.voxels_per_side; ++y) {
        const VoxelIndex voxel_index(x, y, slice_key.second.z());
        const TsdfVoxel& voxel = block.getVoxel(voxel_index);
        Point coords = block.getVoxelPosition(voxel_index);
        msg.points.emplace_back(setPoint(coords));
        if (voxel.weight < 1e-6) {
          msg.colors.emplace_back(setColor(Color::gray()));
        } else {
          const float value = 0.5 + 0.5 * voxel.distance / map.config.truncation_distance;
          msg.colors.emplace_back(setColor(colormaps::quality(value)));
        }
      }
    }
  }
  if (!msg.points.empty()) {
    tsdf_slice_pub_->publish(msg);
  }
}

void ActiveWindowVisualizer::visualizeDynamicPoints(const FrameData& data) const {
  if (dynamic_points_pub_->get_subscription_count() == 0) {
    return;
  }
  Timer timer("visualize/dynamic_points", stamp_.nanoseconds());

  Marker msg;
  msg.action = Marker::ADD;
  msg.id = 0;
  msg.header.stamp = rclcpp::Time(data.input.timestamp_ns);
  msg.header.frame_id = frame_;
  msg.type = Marker::POINTS;

  // Get all cluster points.
  for (const auto& cluster : data.dynamic_clusters) {
    for (const Pixel& p : cluster.pixels) {
      const auto& point = data.input.vertex_map.at<InputData::VertexType>(p.v, p.u);
      const Point p_W(point[0], point[1], point[2]);
      msg.points.push_back(setPoint(p_W));
    }
  }

  if (msg.points.empty()) {
    msg.action = Marker::DELETE;
  } else {
    msg.scale = setScale(config.dynamic_point_scale);
    msg.color = setColor(Color::red());
  }
  dynamic_points_pub_->publish(msg);
}

void ActiveWindowVisualizer::visualizeFrameImages(const FrameData& data) const {
  std_msgs::msg::Header header;
  header.stamp = rclcpp::Time(data.input.timestamp_ns);
  const auto sensor_name = data.input.getSensor().name;
  const auto display = sensor_displays_.get(sensor_name);
  const auto display_config = display ? display->config : hydra::DisplayConfig{};

  // Overlay dynamic pixels colored by id on the color image.
  image_pubs_.publish("dynamic_image/" + sensor_name, [&]() {
    Timer timer("visualize/dynamic_image", stamp_.nanoseconds());
    return hydra::makeOverlayImage(
        header,
        data.dynamic_image,
        data.input.color_image,
        [this](const cv::Mat& img, int r, int c) {
          return getIdColor(img.at<FrameData::DynamicImageType>(r, c));
        },
        display_config);
  });

  // Overlay static object pixels colored by id on the color image.
  image_pubs_.publish("object_image/" + sensor_name, [&]() {
    Timer timer("visualize/object_image", stamp_.nanoseconds());
    return hydra::makeOverlayImage(
        header,
        data.object_image,
        data.input.color_image,
        [this](const cv::Mat& img, int r, int c) {
          return getIdColor(img.at<FrameData::ObjectImageType>(r, c));
        },
        display_config);
  });

  // Overlay original semantic labels colored by category on the color image
  image_pubs_.publish("semantic_image/" + sensor_name, [&]() {
    Timer timer("visualize_semantic_image", stamp_.nanoseconds());
    return hydra::makeOverlayImage(
        header,
        data.input.label_image,
        data.input.color_image,
        [this](const cv::Mat& img, int r, int c) {
          return getIdColor(img.at<InputData::LabelType>(r, c));
        },
        display_config);
  });
}

spark_dsg::Color ActiveWindowVisualizer::getIdColor(int id) const {
  return id != 0 ? colormaps::rainbowId(id, config.id_color_revolutions)
                 : spark_dsg::Color::black();
}

}  // namespace khronos
