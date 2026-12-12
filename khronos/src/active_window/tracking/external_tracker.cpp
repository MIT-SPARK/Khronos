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

#include "khronos/active_window/tracking/external_tracker.h"

#include <optional>

#include <config_utilities/config.h>
#include <config_utilities/factory.h>
#include <config_utilities/validation.h>
#include <spatial_hash/grid.h>

#include "khronos/utils/geometry_utils.h"

namespace khronos {

namespace {
static const auto registration =
    config::RegistrationWithConfig<Tracker, ExternalTracker, ExternalTracker::Config>(
        "ExternalTracker");

}  // namespace

void declare_config(ExternalTracker::Config& config) {
  config::base<hydra::VerbosityConfig>(config);
  using namespace config;
  name("ExternalTracker");
  field(config.min_num_observations, "min_num_observations", "frames");
  field(config.accumulate_voxels, "accumulate_voxels");
  field(config.voxel_size, "voxel_size", "m");
  field(config.min_voxel_hits, "min_voxel_hits");
  check(config.min_num_observations, GT, 0, "min_num_observations");
  check(config.voxel_size, GT, 0.0f, "voxel_size");
  check(config.min_voxel_hits, GE, 1, "min_voxel_hits");
}

ExternalTracker::ExternalTracker(const Config& config) : config(config::checkValid(config)) {}

std::vector<int> ExternalTracker::processInput(FrameData& data, Tracks& tracks) {
  processing_stamp_ = data.input.timestamp_ns;
  Timer timer("tracking/all", processing_stamp_);

  // Compute the bounding boxes for all clusters for visualization and extent.
  for (auto& cluster : data.semantic_clusters) {
    cluster.bounding_box =
        BoundingBox(utils::VertexMapAdaptor(cluster.pixels, data.input.vertex_map));
  }

  // Associate current objects to existing tracks and create new tracks for
  // unassociated objects.
  associateTracks(data, tracks);
  return {};
}

void ExternalTracker::associateTracks(const FrameData& data, Tracks& tracks) {
  // Associate tracks exactly if the IDs are the same.
  std::unordered_set<int> associated_objects;
  for (Track& track : tracks) {
    if (track.is_dynamic) {
      continue;
    }

    for (const auto& cluster : data.semantic_clusters) {
      if (associated_objects.find(cluster.id) != associated_objects.end()) {
        // Duplicate cluster id. This should not happen for 1-to-1 tracking, we'll skip for now.
        continue;
      }

      if (track.id == cluster.id) {
        // Track and cluster IDs match, associate them.
        associated_objects.insert(cluster.id);
        updateTrack(data, cluster, track);
        break;
      }
    }
  }

  // Create new tracks for unassociated objects.
  for (const auto& cluster : data.semantic_clusters) {
    if (associated_objects.find(cluster.id) == associated_objects.end()) {
      addNewTrack(data, cluster, tracks);
    }
  }
}

void ExternalTracker::addNewTrack(const FrameData& data,
                                  const MeasurementCluster& observation,
                                  Tracks& tracks) {
  auto& track = tracks.emplace_back();
  track.is_dynamic = false;
  track.id = observation.id;
  track.first_seen = processing_stamp_;
  updateTrack(data, observation, track);
}

void ExternalTracker::updateTrack(const FrameData& data,
                                  const MeasurementCluster& observation,
                                  Track& track) const {
  // Simple existence probability estimate: count number of observations. We multiply by
  // two so that the minimum observations yield 50% confidence.
  track.updateSemantics(observation.semantics);

  track.last_seen = processing_stamp_;
  track.observations.emplace_back(
      processing_stamp_, observation.id, -1, data.input.getSensor().name);
  track.confidence = std::min(
      static_cast<float>(track.observations.size()) / (config.min_num_observations * 2), 1.f);

  // TODO(nathan) this would be good to unify at some point
  // populate tracking state with geometry
  track.last_bounding_box = observation.bounding_box;
  track.last_points.clear();
  track.last_points.reserve(observation.pixels.size());
  for (const Pixel& pixel : observation.pixels) {
    const auto& point = data.input.vertex_map.at<InputData::VertexType>(pixel.v, pixel.u);
    track.last_points.emplace_back(point[0], point[1], point[2]);
  }

  if (config.accumulate_voxels) {
    const spatial_hash::Grid<GlobalIndex> grid(config.voxel_size);
    GlobalIndexSet voxels;
    std::optional<GlobalIndex> previous;
    for (const auto& point : track.last_points) {
      const auto index = grid.toIndex(point);
      if (previous && index == *previous) {
        continue;
      }

      voxels.insert(index);
      previous = index;
    }

    track.accumulateVoxels(voxels, config.voxel_size, processing_stamp_, config.min_voxel_hits);
  }
}

}  // namespace khronos
