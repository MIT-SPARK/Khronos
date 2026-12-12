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

#include <algorithm>
#include <cmath>
#include <set>

#include <config_utilities/config.h>
#include <config_utilities/types/conversions.h>
#include <config_utilities/validation.h>
#include <hydra/common/config_utilities.h>
#include <hydra/common/run_settings.h>
#include <hydra/utils/logging.h>
#include <opencv2/core/utility.hpp>
#include <spatial_hash/grid.h>

namespace khronos {
namespace {

AccumulatedObjectExtractor::Config resolveConfig(AccumulatedObjectExtractor::Config config) {
  config.num_threads = config::ThreadNumConversion::getNumThreads(
      config.num_threads.value_or(hydra::RunSettings::instance().default_num_threads));
  return config::checkValid(config);
}

template <typename Callback>
void parallelFor(size_t count, int num_threads, const Callback& callback) {
  if (num_threads == 1 || count < 2) {
    for (size_t i = 0; i < count; ++i) {
      callback(i);
    }

    return;
  }

  cv::parallel_for_(
      cv::Range(0, static_cast<int>(count)),
      [&](const cv::Range& range) {
        for (int i = range.start; i < range.end; ++i) {
          callback(i);
        }
      },
      num_threads);
}

GlobalIndexSet filterComponents(const GlobalIndexSet& voxels,
                                const AccumulatedShape& shape,
                                float radius_m,
                                bool only_largest,
                                float min_support_fraction) {
  const auto radius = radius_m / shape.config().voxel_size;
  const auto limit = static_cast<int>(std::ceil(radius));
  std::vector<GlobalIndex> offsets;
  for (int x = -limit; x <= limit; ++x) {
    for (int y = -limit; y <= limit; ++y) {
      for (int z = -limit; z <= limit; ++z) {
        const GlobalIndex offset(x, y, z);
        const auto distance = offset.cast<float>().squaredNorm();
        if (distance > 0 && distance <= radius * radius) {
          offsets.push_back(offset);
        }
      }
    }
  }

  auto remaining = voxels;
  GlobalIndexSet largest;
  std::vector<std::pair<GlobalIndexSet, size_t>> components;
  size_t max_support = 0;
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

    if (only_largest) {
      if (component.size() > largest.size()) {
        largest = std::move(component);
      }

      continue;
    }

    const auto support = shape.pixelSupport(component);
    max_support = std::max(max_support, support);
    components.emplace_back(std::move(component), support);
  }

  if (only_largest) {
    return largest;
  }

  GlobalIndexSet selected;
  const auto min_support = static_cast<double>(min_support_fraction) * max_support;
  for (const auto& [component, support] : components) {
    if (support >= min_support) {
      selected.insert(component.begin(), component.end());
    }
  }

  return selected;
}

BoundingBox voxelBounds(const GlobalIndexSet& voxels, float voxel_size) {
  BoundingBox box;
  const Point dimensions = Point::Constant(voxel_size);
  for (const auto& index : voxels) {
    box.merge(BoundingBox(dimensions, spatial_hash::centerPointFromIndex(index, voxel_size)));
  }

  return box;
}

std::pair<Point, Point> trimmedExtent(const AccumulatedShape::PointCloud& cloud,
                                      float fraction,
                                      bool weighted) {
  Point lower;
  Point upper;
  for (int axis = 0; axis < 3; ++axis) {
    std::vector<std::pair<float, double>> coordinates;
    double total = 0;
    for (size_t i = 0; i < cloud.points.size(); ++i) {
      const auto weight = weighted ? cloud.weights[i] : 1.0;
      coordinates.emplace_back(cloud.points[i][axis], weight);
      total += weight;
    }

    std::sort(coordinates.begin(), coordinates.end());
    const auto tail = fraction * (weighted ? total : total - 1);
    double count = 0;
    lower[axis] = coordinates.front().first;
    for (const auto& [coordinate, weight] : coordinates) {
      count += weight;
      if (count > tail) {
        lower[axis] = coordinate;
        break;
      }
    }

    count = 0;
    upper[axis] = coordinates.back().first;
    for (auto it = coordinates.rbegin(); it != coordinates.rend(); ++it) {
      count += it->second;
      if (count > tail) {
        upper[axis] = it->first;
        break;
      }
    }
  }

  return {lower, upper};
}

}  // namespace

void declare_config(AccumulatedObjectExtractor::Config& config) {
  config::base<hydra::VerbosityConfig>(config);
  using namespace config;
  name("AccumulatedObjectExtractor");
  field(config.num_threads, "num_threads");
  field(config.min_object_allocation_confidence, "min_object_allocation_confidence");
  field(config.min_object_volume, "min_object_volume", "m^3");
  field(config.max_object_volume, "max_object_volume", "m^3");
  field(config.geometry, "geometry");
  field(config.fit_point_bounds, "fit_point_bounds");
  field(config.extent_trim_fraction, "extent_trim_fraction");
  field(config.extent_padding, "extent_padding", "voxels");
  check(config.extent_padding, GE, 0.0f, "extent_padding");
  field(config.weight_extents_by_observations, "weight_extents_by_observations");
  field(config.depth_tolerance_m, "depth_tolerance_m", "m");
  check(config.depth_tolerance_m, GT, 0.0f, "depth_tolerance_m");
  field(config.only_largest_component, "only_largest_component");
  field(config.component_radius_m, "component_radius_m", "m");
  field(config.min_component_support_fraction, "min_component_support_fraction");

  checkInRange(
      config.min_object_allocation_confidence, 0.0f, 1.0f, "min_object_allocation_confidence");
  check(config.min_object_volume, GE, 0.0f, "min_object_volume");
  check(config.max_object_volume, GE, config.min_object_volume, "max_object_volume");
  check(config.extent_trim_fraction, GE, 0.0f, "extent_trim_fraction");
  check(config.extent_trim_fraction, LT, 0.5f, "extent_trim_fraction");
  check(config.component_radius_m, GT, 0.0f, "component_radius_m");
  checkInRange(config.min_component_support_fraction, 0.0f, 1.0f, "min_component_support_fraction");
}

AccumulatedObjectExtractor::AccumulatedObjectExtractor(const Config& config)
    : config(resolveConfig(config)) {}

std::vector<size_t> AccumulatedObjectExtractor::associateMeasurements(
    const AccumulatedShape::Frame& frame,
    const Tracks& tracks) {
  std::vector<size_t> associated;
  associated.reserve(tracks.size());
  for (size_t i = 0; i < tracks.size(); ++i) {
    measurements_[i].ids.clear();
    measurements_[i].points.clear();
    if (tracks[i].is_dynamic) {
      continue;
    }

    for (const auto& obs : tracks[i].observations) {
      if (obs.stamp == frame.first && obs.sensor == frame.second && obs.semantic_cluster_id >= 0) {
        measurements_[i].ids.insert(obs.semantic_cluster_id);
      }
    }

    if (!measurements_[i].ids.empty()) {
      associated.push_back(i);
    }
  }

  return associated;
}

void AccumulatedObjectExtractor::gatherMeasurements(const FrameData& data,
                                                    Measurements& result) const {
  size_t capacity = 0;
  for (const auto& cluster : data.semantic_clusters) {
    if (result.ids.count(cluster.id)) {
      capacity += cluster.pixels.size();
    }
  }

  const auto pixel_count = data.input.vertex_map.total();
  result.points.reserve(std::min(capacity, pixel_count));
  result.visited.assign(pixel_count, false);
  for (const auto& cluster : data.semantic_clusters) {
    if (!result.ids.count(cluster.id)) {
      continue;
    }

    for (const auto& pixel : cluster.pixels) {
      if (pixel.u < 0 || pixel.v < 0 || pixel.u >= data.input.vertex_map.cols ||
          pixel.v >= data.input.vertex_map.rows) {
        continue;
      }

      const auto index = static_cast<size_t>(pixel.v) * data.input.vertex_map.cols + pixel.u;
      if (result.visited[index]) {
        continue;
      }

      result.visited[index] = true;
      const auto& vertex = data.input.vertex_map.at<InputData::VertexType>(pixel.v, pixel.u);
      result.points.emplace_back(index, Point(vertex[0], vertex[1], vertex[2]));
    }
  }
}

void AccumulatedObjectExtractor::updateVisibility(const FrameData& data,
                                                  const std::set<int>& ids,
                                                  AccumulatedShape& shape) const {
  if (data.input.range_image.empty() || data.object_image.empty()) {
    return;
  }

  const auto sensor_T_world = data.input.getSensorPose().inverse().cast<float>();
  const auto& sensor = data.input.getSensor();
  const auto& mask = sensor.getStaticMask();
  shape.updateVisibility(
      {data.input.timestamp_ns, sensor.name}, [&](const Point& point) -> std::optional<bool> {
        const Point local = sensor_T_world * point;
        const auto range = local.norm();
        int col;
        int row;
        if (range < sensor.min_range() || range > sensor.max_range() ||
            !sensor.projectPointToImagePlane(local, col, row) || col < 0 || row < 0 ||
            col >= data.input.range_image.cols || row >= data.input.range_image.rows) {
          return std::nullopt;
        }

        if ((!mask.empty() && mask.at<uint8_t>(row, col)) ||
            (!data.input.color_mask.empty() && !data.input.color_mask.at<uint8_t>(row, col))) {
          return std::nullopt;
        }

        const auto observed = data.input.range_image.at<float>(row, col);
        if (!std::isfinite(observed) || observed < sensor.min_range() ||
            observed > sensor.max_range() || range > observed + config.depth_tolerance_m) {
          return std::nullopt;
        }

        if (observed > range + config.depth_tolerance_m) {
          return false;
        }

        return ids.count(data.object_image.at<int>(row, col)) != 0;
      });
}

void AccumulatedObjectExtractor::update(const FrameData::Ptr& data, const Tracks& tracks) {
  const AccumulatedShape::Frame frame{data->input.timestamp_ns, data->input.getSensor().name};
  measurements_.resize(tracks.size());
  Timer measurement_timer("active_window/object_measurements", frame.first);
  const auto associated = associateMeasurements(frame, tracks);
  parallelFor(associated.size(), *config.num_threads, [&](size_t i) {
    gatherMeasurements(*data, measurements_[associated[i]]);
  });
  measurement_timer.stop();
  for (const auto i : associated) {
    if (!tracks[i].shape) {
      tracks[i].shape.emplace(config.geometry);
    }
  }

  Timer accumulation_timer("active_window/accumulate_points", frame.first);
  parallelFor(associated.size(), *config.num_threads, [&](size_t i) {
    const auto index = associated[i];
    tracks[index].shape->add(frame, measurements_[index].points);
  });
  accumulation_timer.stop();
  if (config.geometry.projective_consistency) {
    Timer visibility_timer("active_window/object_visibility", frame.first);
    parallelFor(associated.size(), *config.num_threads, [&](size_t i) {
      const auto index = associated[i];
      updateVisibility(*data, measurements_[index].ids, *tracks[index].shape);
    });
  }
}

KhronosObjectAttributes::Ptr AccumulatedObjectExtractor::extractObject(const Track& track) {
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

  if (!track.shape) {
    return nullptr;
  }

  auto voxels = track.shape->confirmed();
  if (config.only_largest_component || config.min_component_support_fraction > 0) {
    voxels = filterComponents(voxels,
                              *track.shape,
                              config.component_radius_m,
                              config.only_largest_component,
                              config.min_component_support_fraction);
  }

  auto cloud = track.shape->cloud(voxels);
  if (cloud.points.empty()) {
    return nullptr;
  }

  if (config.extent_trim_fraction > 0) {
    const auto [lower, upper] =
        trimmedExtent(cloud, config.extent_trim_fraction, config.weight_extents_by_observations);

    const Point padding = Point::Constant(config.extent_padding * track.shape->config().voxel_size);
    cloud.crop(lower - padding, upper + padding);
    if (cloud.points.empty()) {
      return nullptr;
    }

    if (!config.fit_point_bounds) {
      voxels.clear();
      const auto voxel_size_inv = 1.0f / track.shape->config().voxel_size;
      for (const auto& point : cloud.points) {
        voxels.insert(spatial_hash::indexFromPoint<GlobalIndex>(point, voxel_size_inv));
      }
    }
  }

  auto bbox = config.fit_point_bounds ? BoundingBox(cloud.points)
                                      : voxelBounds(voxels, track.shape->config().voxel_size);
  if (config.fit_point_bounds) {
    bbox.dimensions =
        bbox.dimensions.cwiseMax(Point::Constant(track.shape->config().voxel_size * 0.5f));
  }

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

  object->mesh.resizeVertices(cloud.points.size());
  size_t i = 0;
  for (const auto& point : cloud.points) {
    object->mesh.setPos(i, point - bbox.world_P_center);
    ++i;
  }

  MLOG(3,
       "Extracted track {} with volume {} and {} points ({} retained statistics).",
       track.id,
       volume,
       cloud.points.size(),
       track.shape->evidenceRecords());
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
