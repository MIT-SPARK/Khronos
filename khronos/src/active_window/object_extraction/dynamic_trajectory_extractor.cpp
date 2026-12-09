#include "khronos/active_window/object_extraction/dynamic_trajectory_extractor.h"

#include <algorithm>

#include <config_utilities/config.h>
#include <config_utilities/validation.h>
#include <hydra/common/run_settings.h>

#include "khronos/utils/geometry_utils.h"

namespace khronos {

void declare_config(DynamicTrajectoryExtractor::Config& config) {
  using namespace config;
  base<hydra::VerbosityConfig>(config);
  name("DynamicTrajectoryExtractor");
  field(config.min_object_allocation_confidence, "min_object_allocation_confidence");
  field(config.min_dynamic_displacement, "min_dynamic_displacement", "m");
  checkInRange(
      config.min_object_allocation_confidence, 0.0f, 1.0f, "min_object_allocation_confidence");
  check(config.min_dynamic_displacement, GE, 0.0f, "min_dynamic_displacement");
}

DynamicTrajectoryExtractor::DynamicTrajectoryExtractor(const Config& config)
    : config(config::checkValid(config)) {}

void DynamicTrajectoryExtractor::update(const FrameData& data, Tracks& tracks) const {
  const auto stamp = data.input.timestamp_ns;
  const auto& sensor = data.input.getSensor().name;
  for (auto& track : tracks) {
    if (!track.is_dynamic) {
      continue;
    }

    for (const auto& obs : track.observations) {
      if (obs.stamp != stamp || obs.sensor != sensor || obs.dynamic_cluster_id < 0) {
        continue;
      }

      const auto duplicate =
          std::any_of(track.trajectory.begin(), track.trajectory.end(), [&](const auto& sample) {
            return sample.stamp == stamp && sample.sensor == sensor &&
                   sample.cluster_id == obs.dynamic_cluster_id;
          });
      if (duplicate) {
        continue;
      }

      const auto cluster = std::find_if(
          data.dynamic_clusters.begin(), data.dynamic_clusters.end(), [&](const auto& candidate) {
            return candidate.id == obs.dynamic_cluster_id;
          });
      if (cluster == data.dynamic_clusters.end()) {
        continue;
      }

      Points points;
      points.reserve(cluster->pixels.size());
      for (const auto& pixel : cluster->pixels) {
        if (pixel.u < 0 || pixel.v < 0 || pixel.u >= data.input.vertex_map.cols ||
            pixel.v >= data.input.vertex_map.rows) {
          continue;
        }

        const auto& vertex = data.input.vertex_map.at<InputData::VertexType>(pixel.v, pixel.u);
        const Point point(vertex[0], vertex[1], vertex[2]);
        if (point.allFinite()) {
          points.push_back(point);
        }
      }

      if (points.empty()) {
        continue;
      }

      TrajectorySample sample{stamp,
                              sensor,
                              obs.dynamic_cluster_id,
                              utils::computeCentroid(points),
                              BoundingBox(points).dimensions,
                              {}};
      if (hydra::RunSettings::instance().store_visualization_details) {
        sample.points = std::move(points);
      }

      track.trajectory.push_back(std::move(sample));
    }

    std::stable_sort(track.trajectory.begin(),
                     track.trajectory.end(),
                     [](const auto& a, const auto& b) { return a.stamp < b.stamp; });
  }
}

KhronosObjectAttributes::Ptr DynamicTrajectoryExtractor::extract(const Track& track,
                                                                 bool final) const {
  if (!track.is_dynamic || track.trajectory.empty() ||
      (final && track.confidence <= config.min_object_allocation_confidence)) {
    return nullptr;
  }

  auto object = std::make_unique<KhronosObjectAttributes>();
  Point dimensions = Point::Zero();
  float displacement = 0.0f;
  const auto& origin = track.trajectory.front().centroid;
  for (const auto& sample : track.trajectory) {
    object->trajectory_positions.push_back(sample.centroid);
    object->trajectory_timestamps.push_back(sample.stamp);
    dimensions += sample.dimensions;
    displacement = std::max(displacement, (sample.centroid - origin).norm());
    if (!sample.points.empty()) {
      object->dynamic_object_points.push_back(sample.points);
    }
  }

  if (final && displacement < config.min_dynamic_displacement) {
    return nullptr;
  }

  object->bounding_box = BoundingBox(dimensions / track.trajectory.size(), origin);
  object->position = origin.cast<double>();
  object->is_active = !final;
  object->first_observed_ns = {track.first_seen};
  object->last_observed_ns = {track.last_seen};
  if (track.semantics) {
    object->semantic_label = track.semantics->category_id;
    object->semantic_feature = track.semantics->feature;
  }

  return object;
}

}  // namespace khronos
