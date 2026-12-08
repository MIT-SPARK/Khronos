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

#include "khronos/active_window/object_extraction/mesh_object_extractor.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <sstream>

#include <config_utilities/config.h>
#include <config_utilities/types/enum.h>
#include <config_utilities/validation.h>
#include <hydra/utils/logging.h>
#include <spark_dsg/colormaps.h>
#include <spatial_hash/hash.h>

#include "khronos/active_window/data/reconstruction_types.h"
#include "khronos/utils/geometry_utils.h"

namespace khronos {

using FrameIdPairs = MeshObjectExtractor::FrameIdPairs;

namespace {

void allocateSurfaceBlocks(const FrameIdPairs& frames,
                           VolumetricMap& map,
                           const BoundingBox* bounds) {
  spatial_hash::IndexSet surface_blocks;
  for (const auto& [frame, id, cluster] : frames) {
    for (const auto& pixel : cluster.pixels) {
      const auto& vertex = frame->input.vertex_map.at<InputData::VertexType>(pixel.v, pixel.u);
      const Point point(vertex[0], vertex[1], vertex[2]);
      if (point.allFinite() && (!bounds || bounds->contains(point))) {
        surface_blocks.insert(map.getTsdfLayer().getBlockIndex(point));
      }
    }
  }

  // Include the truncation band and the neighboring voxels needed for meshing.
  const auto block_size = map.blockSize();
  const auto num_blocks = (map.config.truncation_distance + map.config.voxel_size) / block_size;
  const auto padding = static_cast<int>(std::ceil(num_blocks));
  for (const auto& index : surface_blocks) {
    for (int x = -padding; x <= padding; ++x) {
      for (int y = -padding; y <= padding; ++y) {
        for (int z = -padding; z <= padding; ++z) {
          map.allocateBlock(index + BlockIndex(x, y, z));
        }
      }
    }
  }
}

VolumetricMap::Config makeMapConfig(const MeshObjectExtractor::Config& config,
                                    const BoundingBox& extent) {
  VolumetricMap::Config map_config;
  if (config.object_reconstruction_resolution < 0.0f) {
    map_config.voxel_size = extent.dimensions.maxCoeff() * -config.object_reconstruction_resolution;
    map_config.voxel_size = std::max(map_config.voxel_size, config.min_reconstruction_resolution);
  } else {
    map_config.voxel_size = config.object_reconstruction_resolution;
  }
  map_config.voxels_per_side = 8;
  map_config.truncation_distance = map_config.voxel_size * 2;
  map_config.with_semantics = true;
  map_config.with_tracking = false;
  return map_config;
}

BoundingBox computeExtentFromBoxes(const FrameIdPairs& frames) {
  BoundingBox extents;
  for (const auto& [frame, id, cluster] : frames) {
    if (cluster.bounding_box.type == BoundingBox::Type::INVALID) {
      continue;
    }

    extents.merge(cluster.bounding_box);
  }

  return extents;
}

BoundingBox computeTrimmedExtent(const FrameIdPairs& frames, float fraction, size_t sample_stride) {
  std::array<std::vector<float>, 3> coordinates;
  for (const auto& [frame, id, cluster] : frames) {
    for (size_t index = 0; index < cluster.pixels.size(); index += sample_stride) {
      const auto& pixel = cluster.pixels[index];
      const auto& vertex = frame->input.vertex_map.at<InputData::VertexType>(pixel.v, pixel.u);
      if (!std::isfinite(vertex[0]) || !std::isfinite(vertex[1]) || !std::isfinite(vertex[2])) {
        continue;
      }

      coordinates[0].push_back(vertex[0]);
      coordinates[1].push_back(vertex[1]);
      coordinates[2].push_back(vertex[2]);
    }
  }

  if (coordinates[0].empty()) {
    return {};
  }

  Point lower;
  Point upper;
  const auto last = coordinates[0].size() - 1;
  const auto lower_index = static_cast<size_t>(std::floor(fraction * last));
  const auto upper_index = static_cast<size_t>(std::ceil((1.0f - fraction) * last));
  for (size_t axis = 0; axis < coordinates.size(); ++axis) {
    // builds bounds from upper and lower percentiles of the coordinates
    auto& values = coordinates[axis];
    std::nth_element(values.begin(), values.begin() + lower_index, values.end());
    lower(axis) = values[lower_index];
    std::nth_element(values.begin(), values.begin() + upper_index, values.end());
    upper(axis) = values[upper_index];
  }

  return BoundingBox(upper - lower, (upper + lower) * 0.5f);
}

}  // namespace

void declare_config(MeshObjectExtractor::Config& config) {
  config::base<hydra::VerbosityConfig>(config);
  using namespace config;
  name("MeshObjectExtractor::Config");
  field(config.min_object_allocation_confidence, "min_object_allocation_confidence");
  field(config.min_object_volume, "min_object_volume");
  field(config.max_object_volume, "max_object_volume");
  field(config.only_extract_reconstructed_objects, "only_extract_reconstructed_objects");
  field(config.min_object_reconstruction_confidence, "min_object_reconstruction_confidence");
  field(config.min_object_reconstruction_observations, "min_object_reconstruction_observations");
  field(config.object_reconstruction_resolution, "object_reconstruction_resolution");
  field(config.min_reconstruction_resolution, "min_reconstruction_resolution");
  field(config.extent_trim_fraction, "extent_trim_fraction");
  field(config.extent_sample_stride, "extent_sample_stride");
  field(config.visualize_classification, "visualize_classification");
  field(config.projective_integrator, "projective_integrator");
  field(config.mesh_integrator, "mesh_integrator");
  field(config.frame_data_buffer, "frame_data_buffer");
  enum_field(config.bbox_type, "bbox_type", std::vector<std::string>{"aabb", "raabb"});

  checkInRange(
      config.min_object_allocation_confidence, 0.0f, 1.0f, "min_object_allocation_confidence");
  checkInRange(config.min_object_reconstruction_confidence,
               0.0f,
               1.0f,
               "min_object_reconstruction_confidence");
  check(config.min_object_volume, GE, 0, "min_object_volume");
  check(config.max_object_volume, GE, config.min_object_volume, "max_object_volume");
  check(config.min_reconstruction_resolution, GE, 0.0f, "min_reconstruction_resolution");
  check(config.extent_trim_fraction, GE, 0.0f, "extent_trim_fraction");
  check(config.extent_trim_fraction, LT, 0.5f, "extent_trim_fraction");
  check(config.extent_sample_stride, GE, 1, "extent_sample_stride");
}

MeshObjectExtractor::MeshObjectExtractor(const Config& config)
    : BufferedObjectExtractor(config.frame_data_buffer),
      config(config::checkValid(config)),
      mesh_integrator_(config.mesh_integrator) {}

KhronosObjectAttributes::Ptr MeshObjectExtractor::extractObject(const Track& track,
                                                                const FrameDataBuffer& frame_data) {
  if (config.object_reconstruction_resolution == 0.0f) {
    return nullptr;  // object extractor is disabled
  }

  if (track.is_dynamic || !trackIsValid(track)) {
    return nullptr;  // track is not valid for extraction
  }

  const auto name = getTrackName(track);
  const auto frames = collectSemanticFrames(track, frame_data);
  if (frames.empty()) {
    MLOG(3, "Dropping {}: no semantic observations", name);
    return nullptr;
  }

  // Compute the maximal extent and resolution.
  const auto extent = computeExtent(frames);
  if (extent.type == BoundingBox::Type::INVALID) {
    MLOG(3, "Dropping {}: invalid extents", name);
    return nullptr;
  }

  MLOG(3, "Using extents of {} for {} during extraction", extent, name);

  // Setup a volumetric map to reconstruct this object.
  const auto map_config = makeMapConfig(config, extent);
  if (!config::isValid(map_config)) {
    return nullptr;
  }

  VolumetricMap map(map_config);

  // Allocate near observed object surfaces instead of filling their bounding box.
  auto bounds = extent;
  bounds.dimensions += Point::Constant(2.0f * map_config.voxel_size);
  const auto crop_extent = config.extent_trim_fraction > 0.0f;
  allocateSurfaceBlocks(frames, map, crop_extent ? &bounds : nullptr);

  auto& tsdf_layer = map.getTsdfLayer();
  auto& confidence_layer = *map.getSemanticLayer();
  MLOG(3,
       "Allocated TSDF layer for {} with {} blocks with voxel size {} [m]",
       name,
       tsdf_layer.numBlocks(),
       map_config.voxel_size);

  // Perform 3D reconstruction using projective updates over all frames.
  hydra::SensorMap<ObjectIntegrator> integrator_map(config.projective_integrator);
  for (const auto& [frame_data, segment_id, cluster] : frames) {
    const auto sensor_name = frame_data->input.getSensor().name;
    const auto integrator = integrator_map.get(sensor_name);
    if (!integrator) {
      MLOG(2, "Skipping Unknown sensor '{}'", sensor_name);
      continue;
    }

    integrator->setFrameData(frame_data.get(), segment_id);
    integrator->updateMap(frame_data->input, map, false);
  }

  // Erase low_confidence voxels to extract the object of interest.
  for (TsdfBlock& tsdf_block : tsdf_layer) {
    const auto& confidence_block = confidence_layer.getBlock(tsdf_block.index);
    for (size_t i = 0; i < tsdf_block.numVoxels(); ++i) {
      TsdfVoxel& tsdf_voxel = tsdf_block.getVoxel(i);
      if (tsdf_voxel.distance > 0.f) {
        continue;
      }

      if (crop_extent && !bounds.contains(tsdf_block.getVoxelPosition(i))) {
        tsdf_voxel.distance = map_config.truncation_distance;
        continue;
      }

      const hydra::SemanticVoxel& confidence_voxel = confidence_block.getVoxel(i);
      const float conf = computeConfidence(tsdf_voxel, confidence_voxel);
      if (config.visualize_classification) {
        // Do not prune away low confidence voxels but instead visualize them.
        // NOTE(lschmid): Hijack confidence -1 to indicate not enough observations.
        tsdf_voxel.color = conf >= 0 ? spark_dsg::colormaps::quality(conf) : Color::gray();
      } else if (conf < config.min_object_reconstruction_confidence) {
        tsdf_voxel.distance = map_config.truncation_distance;
      }
    }
  }

  // Extract the mesh that belongs to this object.
  mesh_integrator_.generateMesh(map, true, false);
  auto object = std::make_unique<KhronosObjectAttributes>();
  object->mesh = utils::combineMeshLayer(map.getMeshLayer());

  if (object->mesh.points.empty() && config.only_extract_reconstructed_objects) {
    MLOG(3, "Dropping {}: no reconstructed mesh.", name);
    return nullptr;
  }

  // Compute the bounding box.
  if (object->mesh.points.empty()) {
    object->bounding_box = extent;
  } else {
    const auto bbox_type = config.bbox_type == Config::BBoxType::kRAABB ? BoundingBox::Type::RAABB
                                                                        : BoundingBox::Type::AABB;
    object->bounding_box = BoundingBox(object->mesh.points, bbox_type);
  }

  const auto volume = object->bounding_box.volume();
  if (volume > config.max_object_volume) {
    MLOG(3, "Dropping {}: large volume ({} > {}).", name, volume, config.max_object_volume);
    return nullptr;
  }

  if (volume < config.min_object_volume) {
    MLOG(3, "Dropping {}: small volume ({} < {}).", name, volume, config.min_object_volume);
    return nullptr;
  }

  MLOG(3,
       "Extracted {} with volume {}, confidence {}, mesh size {}.",
       name,
       volume,
       track.confidence,
       object->mesh.points.size());

  // Move the object mesh to bbox frame.
  const Point offset = object->bounding_box.world_P_center;
  for (Point& point : object->mesh.points) {
    point -= offset;
  }

  // General information.
  if (track.semantics) {
    object->semantic_label = track.semantics->category_id;
    object->semantic_feature = track.semantics->feature;
  }

  object->first_observed_ns = {track.first_seen};
  object->last_observed_ns = {track.last_seen};
  object->position = object->bounding_box.world_P_center.cast<double>();
  return object;
}

FrameIdPairs MeshObjectExtractor::collectSemanticFrames(const Track& track,
                                                        const FrameDataBuffer& frame_data) {
  FrameIdPairs result;
  for (const Observation& observation : track.observations) {
    if (observation.semantic_cluster_id == -1) {
      // TODO(nathan) this might need to be relaxed
      continue;
    }

    const auto frame = frame_data.getData(observation.stamp, observation.sensor);
    if (!frame) {
      continue;
    }

    const auto id = observation.semantic_cluster_id;
    const auto iter = std::find_if(frame->semantic_clusters.begin(),
                                   frame->semantic_clusters.end(),
                                   [id](const auto& cluster) { return cluster.id == id; });
    if (iter == frame->semantic_clusters.end()) {
      continue;  // this shouldn't happen
    }

    result.emplace_back(frame, id, *iter);
  }

  return result;
}

BoundingBox MeshObjectExtractor::computeExtent(const FrameIdPairs& frames) const {
  if (config.extent_trim_fraction == 0.0f) {
    return computeExtentFromBoxes(frames);
  }

  return computeTrimmedExtent(frames, config.extent_trim_fraction, config.extent_sample_stride);
}

float MeshObjectExtractor::computeConfidence(const TsdfVoxel&,
                                             const hydra::SemanticVoxel& voxel) const {
  if (voxel.empty) {
    return 0.0f;
  }

  const float total_observations = voxel.semantic_likelihoods(0) + voxel.semantic_likelihoods(1);
  if (total_observations < config.min_object_reconstruction_observations) {
    return -1.0f;
  }

  return voxel.semantic_likelihoods(1) / total_observations;
}

bool MeshObjectExtractor::trackIsValid(const Track& track) const {
  // Check the track is valid for extraction.
  if (track.confidence <= config.min_object_allocation_confidence) {
    MLOG(3,
         "Dropping {}: low confidence ({} < {}).",
         getTrackName(track),
         track.confidence,
         config.min_object_allocation_confidence);
    return false;
  }
  return true;
}

std::string MeshObjectExtractor::getTrackName(const Track& track) {
  std::string label = "n/a";
  if (track.semantics) {
    label = std::to_string(track.semantics->category_id);
  }

  std::stringstream ss;
  ss << "track " << track.id << " (label=" << label << ")";
  return ss.str();
}

}  // namespace khronos
