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

#include "khronos/active_window/active_window.h"

#include <config_utilities/config.h>
#include <config_utilities/factory.h>
#include <config_utilities/printing.h>
#include <config_utilities/validation.h>
#include <hydra/input/sensor_utilities.h>
#include <hydra/reconstruction/integration_masking.h>
#include <hydra/utils/logging.h>

namespace khronos {
namespace {

static const auto registration =
    config::RegistrationWithConfig<hydra::ActiveWindowModule,
                                   ActiveWindow,
                                   ActiveWindow::Config,
                                   hydra::RunContext::ConstPtr,
                                   hydra::ActiveWindowModule::OutputQueue::Ptr,
                                   std::unique_ptr<hydra::VolumetricWindow>>("ActiveWindow");

std::shared_ptr<KhronosObjectAttributes> createObjectAttributes(const Track& track,
                                                                bool use_accumulated_bbox) {
  auto object = std::make_shared<KhronosObjectAttributes>();
  if (track.semantics) {
    object->semantic_label = track.semantics->category_id;
    object->semantic_feature = track.semantics->feature;
  }

  object->first_observed_ns = {track.first_seen};
  object->last_observed_ns = {track.last_seen};

  object->bounding_box = use_accumulated_bbox && track.accumulated_bounding_box.isValid()
                             ? track.accumulated_bounding_box
                             : track.last_bounding_box;
  object->position = object->bounding_box.world_P_center.cast<double>();
  // Live track; the extracted object replacing it is inactive (see ObjectWorkerPool::runOnce).
  object->is_active = true;

  return object;
}

}  // namespace

void declare_config(SensorProcessor::Config& config) {
  config::base<hydra::VerbosityConfig>(config);
  using namespace config;
  name("SensorProcessor::Config");
  field(config.projective_integrator, "projective_integrator");
  config.motion_detector.setOptional();
  field(config.motion_detector, "motion_detector");
  config.object_detector.setOptional();
  field(config.object_detector, "object_detector");
  config.tracker.setOptional();
  field(config.tracker, "tracker");
}

void declare_config(ActiveWindow::Config& config) {
  using namespace config;
  name("ActiveWindow::Config");
  base<hydra::ActiveWindowModule::Config>(config);
  field(config.detach_object_extraction, "detach_object_extraction");
  field(config.min_output_separation, "min_output_separation", "s");
  // intentionally avoid descend into namespace to keep backwards compatability
  field(config.processors, "processors", false);
  field(config.tracking_integrator, "tracking_integrator");
  config.object_extractor.setOptional();
  field(config.object_extractor, "object_extractor");
  config.dynamic_object_extractor.setOptional();
  field(config.dynamic_object_extractor, "dynamic_object_extractor");
  field(config.extraction_worker, "extraction_worker");
  field(config.track_logger, "track_logger");
  field(config.mesh_integrator, "mesh_integrator");
  field(config.frame_data_buffer, "frame_data_buffer");
  field(config.khronos_sinks, "khronos_sinks");
  field(config.live_accumulated_bounding_box, "live_accumulated_bounding_box");
}

SensorProcessor::SensorProcessor(const Config& config, const hydra::Labelspace& labelspace)
    : config(config::checkValid(config)),
      integrator(config.projective_integrator, &labelspace),
      motion_detector(config.motion_detector.create()),
      object_detector(config.object_detector.create(&labelspace)),
      tracker(config.tracker.create()) {
  if (!tracker && (config.motion_detector || config.object_detector)) {
    MLOG_NAMED(WARN,
               "Tracker was not specified but motion and/or object detector "
               "is present. These detections will not be tracked or extracted.");
  }
}

ActiveWindow::ActiveWindow(const Config& config,
                           hydra::RunContext::ConstPtr context,
                           const OutputQueue::Ptr& output_queue,
                           std::unique_ptr<hydra::VolumetricWindow>&& window)
    : hydra::ActiveWindowModule(config, context, output_queue, std::move(window)),
      config(config::checkValid(config)),
      processors_(config.processors, context->labelspace()),
      tracking_integrator_(config.tracking_integrator, map_window_.get()),
      mesh_integrator_(config.mesh_integrator),
      track_logger_(std::make_shared<TrackLogger>(config.track_logger, context->config.robot)),
      extraction_worker_(config.extraction_worker,
                         config.object_extractor.create(),
                         track_logger_,
                         config.dynamic_object_extractor.create()),
      sinks_(KhronosSink::instantiate(config.khronos_sinks,
                                      context->config.robot,
                                      context->labelspace())),
      frame_data_buffer_(config.frame_data_buffer) {
  if (!map_window_) {
    MLOG_NAMED(WARN,
               "map_window is required. Set active_window.map_window in "
               "config (e.g. type: spatial or type: temporal).");
  }

  if (!map_.config.with_tracking) {
    MLOG_NAMED(
        WARN,
        "Tracking layer disabled for volumetric map! Tracking layer is "
        "strongly recommended as block archival and motion detection may not work as intended!");
  }
}

std::string ActiveWindow::show() const {
  return config::toString(config) + "\n" + KhronosSink::printSinks(sinks_);
}

void ActiveWindow::addKhronosSink(const KhronosSink::Ptr& sink) {
  if (sink) {
    sinks_.push_back(sink);
  }
}

ActiveWindow::~ActiveWindow() { stop(); }

void ActiveWindow::stop(bool force) {
  if (should_shutdown_) {
    return;
  }

  ActiveWindowModule::stop(force);
  if (!force) {
    finishMapping();
  }

  extraction_worker_.join();
  track_logger_->flush();
}

void ActiveWindow::updateTrackingStatus(const FrameData& data) {
  for (auto& track : tracks_) {
    const Eigen::Vector3d track_pos = track.last_bounding_box.world_P_center.cast<double>();
    track.is_active = map_window_->inBounds(
        data.input.timestamp_ns, data.input.world_T_body, track.last_seen, track_pos);
  }
}

hydra::ActiveWindowOutput::Ptr ActiveWindow::spinOnce(const hydra::InputData::Ptr& input) {
  if (!input) {
    return nullptr;
  }

  const auto stamp = input->timestamp_ns;
  std::lock_guard<std::mutex> lock(mutex_);
  latest_stamp_ = stamp;
  Timer timer("active_window/all", stamp);

  // Create a data package for the given input.
  std::shared_ptr<FrameData> data = createData(input);
  const auto sensor_name = data->input.getSensor().name;
  const auto processor = processors_.get(sensor_name);
  if (!processor) {
    MLOG(1, "Unknown sensor '{}'", sensor_name);
    return nullptr;
  }

  // Detect dynamic points.
  if (processor->motion_detector) {
    processor->motion_detector->processInput(map_, *data);
  }

  // Extract semantic objects.
  if (processor->object_detector) {
    processor->object_detector->processInput(map_, *data);
  }

  // Initialize tracking for new detections and track and associate objects
  // throughout frames.
  if (processor->tracker) {
    const auto retracted_ids = processor->tracker->processInput(*data, tracks_);
    pending_retractions_.insert(
        pending_retractions_.end(), retracted_ids.begin(), retracted_ids.end());
  }

  extraction_worker_.update(*data, tracks_);

  // Update track active status using the active window's VolumetricWindow policy.
  updateTrackingStatus(*data);

  // Volumetric reconstruction in active window map.
  updateMap(*processor, *data);

  // Save the frame for later use and free-up memory of frames no longer used.
  frame_data_buffer_.trimBuffer(tracks_);
  const auto evicted = frame_data_buffer_.storeData(data);
  if (evicted && track_logger_->enabled()) {
    // A track may still reference the dropped frame: keep what the track logger needs of it.
    Timer snapshot_timer("active_window/track_logger_snapshot", stamp);
    track_logger_->snapshot(*evicted, tracks_);
  }

  MLOG(3,
       "Frame data buffer size: {}, object extraction threads running: {}.",
       frame_data_buffer_.size(),
       extraction_worker_.numRunning());
  if (num_frames_processed_ % 10 == 0) {
    MLOG(2,
         "Processed input frame {} ({}). Queues: {} input,  {} frontend.",
         num_frames_processed_,
         stamp,
         input_queue_->size(),
         output_queue_->size());
  }

  ++num_frames_processed_;

  Timer sink_timer("active_window/sinks", stamp);
  KhronosSink::callAll(sinks_, *data, map_, tracks_);
  sink_timer.stop();

  // TODO(lschmid): Double check this does what's intended. Check whether we can move mesh
  // extraction here and whether it makes sense to move launching object threads before this.
  if (last_full_upated_ + fromSeconds(config.min_output_separation) > stamp) {
    return nullptr;
  }

  // Extract the resulting output and push to frontend queue.
  MLOG(3, "Extracting output data.");
  auto output = extractOutputData(*data, config.detach_object_extraction);
  last_full_upated_ = stamp;

  // unset update flags
  for (const auto& block : map_.getTsdfLayer()) {
    block.clearUpdated();
  }

  return output;
}

void ActiveWindow::finishMapping() {
  std::lock_guard<std::mutex> lock(mutex_);

  // Mark all voxels and tracks as inactive, then extract the resulting output
  // This will duplicate the last received frame pose and stamp.
  for (auto& block : *map_.getTrackingLayer()) {
    block.has_active_data = false;
  }

  for (auto& track : tracks_) {
    track.is_active = false;
  }

  // Extract objects and wait for them to finish extraction.
  const auto latest = frame_data_buffer_.getLatestData();
  if (!latest) {
    HYDRA_LOG_IF(WARNING, num_frames_processed_ > 0, "Unable to get last frame from buffer!");
    return;
  }

  auto output = extractOutputData(*latest, false);
  if (output && output_queue_) {
    output_queue_->push(output);
  }
}

void ActiveWindow::updateMap(const SensorProcessor& processor, const FrameData& data) {
  Timer timer("active_window/update_map", latest_stamp_);

  // Perform projective TSDF integration for all potentially visible blocks.
  cv::Mat integration_mask = getDefaultIntegrationMask(data.input);
  hydra::maskNonZero(data.dynamic_image, integration_mask);
  processor.integrator.updateMap(data.input, map_, true, integration_mask);

  // Update the tracking information for all touched blocks. This resets
  // deactivated voxels so needs to come after meshing.
  tracking_integrator_.updateBlocks(data, map_);
}

hydra::ActiveWindowOutput::Ptr ActiveWindow::extractOutputData(const FrameData& data,
                                                               bool threaded) {
  using hydra::ActiveWindowOutput;
  using hydra::InputData;

  // Extract background mesh and objects that leaves the active window.
  Timer timer("active_window/extract_output", latest_stamp_);

  // Reconstruct the mesh from TSDF.
  mesh_integrator_.generateMesh(map_, true, true);

  auto output = std::make_shared<ActiveWindowOutput>(std::make_shared<InputData>(data.input));
  output->setMap(map_.cloneUpdated());

  // NOTE(nathan) comes after cloning the map and generating the mesh to preserve updated blocks
  // that have left the temporal window. This can only happen if the active window has a temporal
  // window smaller than min_input_separation_s (or in other rarer situations where the data period
  // is larger than the temporal window)
  tracking_integrator_.resetInactive(map_, &output->archived);
  MLOG(3, "Archiving {} blocks.", output->archived.size());

  extractInactiveObjects();
  if (!threaded) {
    extraction_worker_.join();
  }

  // TODO(nathan) fix the layer update to not use LayerId
  auto update = std::make_shared<hydra::LayerUpdate>(2);
  output->graph_update[update->layer] = update;
  extraction_worker_.fill(*update);

  // Delete the object nodes of tracks merged into other tracks (see MaxIoUTracker::mergeTracks).
  // Deleting a track that never got a node is a no-op downstream.
  for (const int absorbed_id : pending_retractions_) {
    update->updates.push_back(hydra::NodeUpdate{
        nullptr, static_cast<size_t>(absorbed_id), hydra::NodeUpdate::UpdateType::Delete});
  }

  pending_retractions_.clear();

  for (const auto& track : tracks_) {
    if (track.confidence < config.min_object_confidence) {
      continue;
    }

    std::shared_ptr<KhronosObjectAttributes> output_object;
    if (track.is_dynamic) {
      output_object = extraction_worker_.extractDynamic(track, false);
    }

    if (!output_object) {
      output_object = createObjectAttributes(track, config.live_accumulated_bounding_box);
    }

    update->updates.push_back(hydra::NodeUpdate{output_object, static_cast<size_t>(track.id)});
  }

  return output;
}

void ActiveWindow::extractInactiveObjects() {
  // Extract all inactive objects to the output and remove the track from the tracker.
  auto it = tracks_.begin();
  while (it != tracks_.end()) {
    if (it->is_active) {
      it++;
      continue;
    }

    // NOTE(lschmid) Move the track and copy the frame data buffer to the thread. The buffer will
    // keep relevant frames alive while the AW updates.
    extraction_worker_.submit(latest_stamp_, std::move(*it), frame_data_buffer_);
    it = tracks_.erase(it);
  }
}

std::unique_ptr<FrameData> ActiveWindow::createData(const hydra::InputData::Ptr& input) const {
  Timer timer("active_window/create_data", latest_stamp_);
  // Compute all required other data from the inputs. Right now also allocates
  // all other data (such as the dynamic and object image), so we don't need to
  // check for this if these modules are disabled.

  // Normalize raw input packet into the standard format.
  if (!input->finalize(true, map_.hasSemantics())) {
    MLOG_NAMED(ERROR, "Input packet preprocessing failed. Skipping frame.");
    return nullptr;
  }

  // Allocate other data internally carried by Khronos.
  std::unique_ptr<FrameData> result = std::make_unique<FrameData>(std::move(*input));
  result->dynamic_image = cv::Mat::zeros(result->input.range_image.size(), CV_32SC1);
  result->object_image = cv::Mat::zeros(result->input.range_image.size(), CV_32SC1);
  return result;
}

}  // namespace khronos
