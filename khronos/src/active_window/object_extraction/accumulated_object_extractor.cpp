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

#include "khronos/active_window/object_extraction/accumulated_object_extractor.h"

#include <cmath>

#include <config_utilities/config.h>
#include <config_utilities/validation.h>
#include <hydra/utils/logging.h>
#include <spatial_hash/grid.h>

namespace khronos {
namespace {

GlobalIndexSet largestComponent(const GlobalIndexSet& voxels, float voxel_size, float radius_m) {
  const auto radius = radius_m / voxel_size;
  const auto limit = static_cast<int>(std::ceil(radius));
  std::vector<GlobalIndex> offsets;
  for (int x = -limit; x <= limit; ++x) {
    for (int y = -limit; y <= limit; ++y) {
      for (int z = -limit; z <= limit; ++z) {
        const GlobalIndex offset(x, y, z);
        const auto distance = offset.cast<float>().squaredNorm();
        if (distance > 0 && distance <= radius * radius + 1.0e-5f) {
          offsets.push_back(offset);
        }
      }
    }
  }

  auto remaining = voxels;
  GlobalIndexSet largest;
  while (!remaining.empty()) {
    const auto seed = *remaining.begin();
    remaining.erase(seed);
    GlobalIndexSet component{seed};
    std::vector<GlobalIndex> pending{seed};
    while (!pending.empty()) {
      const auto current = pending.back();
      pending.pop_back();
      for (const auto& offset : offsets) {
        const GlobalIndex neighbor = current + offset;
        if (!remaining.erase(neighbor)) {
          continue;
        }

        component.insert(neighbor);
        pending.push_back(neighbor);
      }
    }

    if (component.size() > largest.size()) {
      largest = std::move(component);
    }
  }

  return largest;
}

BoundingBox voxelBounds(const GlobalIndexSet& voxels, float voxel_size) {
  BoundingBox box;
  const Point dimensions = Point::Constant(voxel_size);
  for (const auto& index : voxels) {
    box.merge(BoundingBox(dimensions, spatial_hash::centerPointFromIndex(index, voxel_size)));
  }

  return box;
}

}  // namespace

void declare_config(AccumulatedObjectExtractor::Config& config) {
  config::base<hydra::VerbosityConfig>(config);
  using namespace config;
  name("AccumulatedObjectExtractor");
  field(config.min_object_allocation_confidence, "min_object_allocation_confidence");
  field(config.min_object_volume, "min_object_volume", "m^3");
  field(config.max_object_volume, "max_object_volume", "m^3");
  field(config.only_largest_component, "only_largest_component");
  field(config.component_radius_m, "component_radius_m", "m");

  checkInRange(
      config.min_object_allocation_confidence, 0.0f, 1.0f, "min_object_allocation_confidence");
  check(config.min_object_volume, GE, 0.0f, "min_object_volume");
  check(config.max_object_volume, GE, config.min_object_volume, "max_object_volume");
  check(config.component_radius_m, GT, 0.0f, "component_radius_m");
}

AccumulatedObjectExtractor::AccumulatedObjectExtractor(const Config& config)
    : config(config::checkValid(config)) {}

KhronosObjectAttributes::Ptr AccumulatedObjectExtractor::extractObject(
    const Track& track,
    const FrameDataBuffer& /* frame_data */) {
  if (track.is_dynamic) {
    return nullptr;
  }

  if (track.confidence <= config.min_object_allocation_confidence) {
    MLOG(3,
         "Dropping track {}: low confidence ({} <= {}).",
         track.id,
         track.confidence,
         config.min_object_allocation_confidence);
    return nullptr;
  }

  if (!track.accumulated_bounding_box.isValid()) {
    if (track.accumulated_voxels.empty()) {
      HYDRA_LOG_FIRST_N(WARNING,
                        1,
                        "{}Track {} has no accumulated voxels. Run the "
                        "tracker with accumulate_voxels: true.",
                        config.get_log_prefix(),
                        track.id);
    }

    MLOG(3, "Dropping track {}: no confirmed voxels.", track.id);
    return nullptr;
  }

  auto voxels = track.confirmedVoxels();
  if (config.only_largest_component) {
    voxels = largestComponent(voxels, track.accumulated_voxel_size, config.component_radius_m);
  }

  const auto bbox = config.only_largest_component
                        ? voxelBounds(voxels, track.accumulated_voxel_size)
                        : track.accumulated_bounding_box;
  const float volume = bbox.volume();
  if (volume < config.min_object_volume || volume > config.max_object_volume) {
    MLOG(3,
         "Dropping track {}: volume {} outside [{}, {}].",
         track.id,
         volume,
         config.min_object_volume,
         config.max_object_volume);
    return nullptr;
  }

  auto object = std::make_unique<KhronosObjectAttributes>();
  object->bounding_box = bbox;

  // Confirmed voxel centers as points, relative to the bounding box center.
  object->mesh.resizeVertices(voxels.size());
  size_t i = 0;
  for (const GlobalIndex& index : voxels) {
    const Point center = spatial_hash::centerPointFromIndex(index, track.accumulated_voxel_size);
    object->mesh.setPos(i++, center - bbox.world_P_center);
  }

  MLOG(3, "Extracted track {} with volume {} and {} points.", track.id, volume, voxels.size());
  if (track.semantics) {
    object->semantic_label = track.semantics->category_id;
    object->semantic_feature = track.semantics->feature;
  }

  object->first_observed_ns = {track.first_seen};
  object->last_observed_ns = {track.last_seen};
  object->position = object->bounding_box.world_P_center.cast<double>();
  return object;
}

}  // namespace khronos
