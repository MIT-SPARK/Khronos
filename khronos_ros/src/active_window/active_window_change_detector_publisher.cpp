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

#include "khronos_ros/active_window/active_window_change_detector_publisher.h"

#include <config_utilities/config.h>
#include <config_utilities/factory.h>
#include <config_utilities/validation.h>
#include <hydra/utils/logging.h>
#include <rclcpp/time.hpp>

namespace khronos {

// Local aliases (this .cpp only) to shorten the function signatures below; the header keeps the
// fully-qualified names since it's the sink interface's public contract.
using ChangedObjectInfo = khronos_msgs::msg::ChangedObjectInfo;
using RemovedObject = ActiveWindowChangeDetector::RemovedObject;
using AddedObject = ActiveWindowChangeDetector::AddedObject;

namespace {

static const auto registration =
    config::RegistrationWithConfig<ActiveWindowChangeDetector::ActiveWindowCDSink,
                                   ActiveWindowChangeDetectorPublisher,
                                   ActiveWindowChangeDetectorPublisher::Config,
                                   hydra::RobotConfig,
                                   hydra::Labelspace>("ActiveWindowChangeDetectorPublisher");

}

void declare_config(ActiveWindowChangeDetectorPublisher::Config& config) {
  config::base<hydra::VerbosityConfig>(config);
  using namespace config;
  name("ActiveWindowChangeDetectorPublisher");
  field(config.global_frame_name, "global_frame_name");
  field(config.robot_name, "robot_name");
  field(config.topic, "topic");
}

ActiveWindowChangeDetectorPublisher::ActiveWindowChangeDetectorPublisher(
    const Config& config,
    const hydra::RobotConfig& robot,
    const hydra::Labelspace& labelspace,
    const ianvs::NodeHandle* nh)
    : config(config::checkValid(config)),
      frame_(config.global_frame_name.empty() ? robot.frames.map : config.global_frame_name),
      label_names_(labelspace.label_names),
      nh_(nh ? *nh / "change_detector_publisher"
             : ianvs::NodeHandle::this_node("change_detector_publisher")) {
  // Latched: a base station that cleared this robot or lost the link gets the last message again
  // once the robot is rediscovered, even though the robot only publishes on change.
  changes_pub_ = nh_.create_publisher<khronos_msgs::msg::AwcdChanges>(
      config.topic, rclcpp::QoS(1).transient_local().reliable());
  MLOG(1, "Initialized.");
}

void ActiveWindowChangeDetectorPublisher::call(
    const DynamicSceneGraph::Ptr& /* dsg */,
    const std::vector<RemovedObject>& removed_objects,
    const std::vector<AddedObject>& newly_added_objects,
    const Eigen::Isometry3d& /* current_T_prior */,
    const ActiveWindowChangeDetector::ChangeDetectionStatus& status) const {
  // Stopped: stay silent so the base station keeps the last changes. A reset always publishes
  // (empty while stopped) so the base station clears this robot.
  if (!status.detection_enabled && !status.history_reset) {
    return;
  }

  // Only publish if the removed ids or the added ids / prior boxes differ from the last published
  // message. Confidences are not compared: they change every frame.
  std::set<int64_t> cur_removed_ids;
  for (const auto& obj : removed_objects) {
    cur_removed_ids.insert(static_cast<int64_t>(obj.id));
  }
  std::map<int64_t, BoundingBox> cur_added_boxes;
  for (const auto& obj : newly_added_objects) {
    cur_added_boxes.emplace(static_cast<int64_t>(obj.id), obj.prior_bounding_box);
  }

  if (!status.history_reset && last_removed_ids_.has_value() && last_added_boxes_.has_value() &&
      *last_removed_ids_ == cur_removed_ids && *last_added_boxes_ == cur_added_boxes) {
    return;
  }

  khronos_msgs::msg::AwcdChanges msg;
  msg.header.stamp = nh_.now();
  msg.header.frame_id = frame_;
  msg.robot_name = config.robot_name;

  msg.removed_objects.reserve(removed_objects.size());
  for (const auto& obj : removed_objects) {
    msg.removed_objects.push_back(makeRemovedInfo(obj));
  }

  // Added objects are reported with their prior-frame bounding box (placed by the detector).
  msg.added_objects.reserve(newly_added_objects.size());
  for (const auto& obj : newly_added_objects) {
    msg.added_objects.push_back(makeAddedInfo(obj));
  }

  changes_pub_->publish(msg);
  last_removed_ids_ = std::move(cur_removed_ids);
  last_added_boxes_ = std::move(cur_added_boxes);
}

ChangedObjectInfo ActiveWindowChangeDetectorPublisher::makeRemovedInfo(
    const RemovedObject& obj) const {
  ChangedObjectInfo info;
  info.id = static_cast<int64_t>(obj.id);
  // Latched at the detector: constant across every message that reports this object as removed.
  info.stamp = static_cast<builtin_interfaces::msg::Time>(
      rclcpp::Time(static_cast<int64_t>(obj.filter.first_changed_ns)));
  info.change_confidence = obj.filter.change_confidence;
  info.num_frames_observed = obj.filter.num_frames_observed;
  return info;
}

ChangedObjectInfo ActiveWindowChangeDetectorPublisher::makeAddedInfo(const AddedObject& obj) const {
  ChangedObjectInfo info;
  info.id = static_cast<int64_t>(obj.id);
  info.stamp = static_cast<builtin_interfaces::msg::Time>(
      rclcpp::Time(static_cast<int64_t>(obj.first_seen)));

  const BoundingBox& bbox = obj.prior_bounding_box;
  if (bbox.isValid()) {
    info.centroid.x = bbox.world_P_center.x();
    info.centroid.y = bbox.world_P_center.y();
    info.centroid.z = bbox.world_P_center.z();
    info.bbox_center.x = bbox.world_P_center.x();
    info.bbox_center.y = bbox.world_P_center.y();
    info.bbox_center.z = bbox.world_P_center.z();
    info.bbox_dimensions.x = bbox.dimensions.x();
    info.bbox_dimensions.y = bbox.dimensions.y();
    info.bbox_dimensions.z = bbox.dimensions.z();
    const Eigen::Quaternionf q(bbox.world_R_center);
    info.bbox_orientation.w = q.w();
    info.bbox_orientation.x = q.x();
    info.bbox_orientation.y = q.y();
    info.bbox_orientation.z = q.z();
  }

  info.semantic_label = -1;
  if (obj.semantics.has_value()) {
    info.semantic_label = obj.semantics->category_id;
    // The base station matches labels by name: robots may run different label spaces.
    const auto& names = label_names_;
    const auto it = names.find(obj.semantics->category_id);
    if (it != names.end()) {
      info.name = it->second;
    }
  }
  info.confidence = obj.confidence;
  info.change_confidence = obj.filter.change_confidence;
  info.num_frames_observed = obj.filter.num_frames_observed;

  return info;
}

}  // namespace khronos
