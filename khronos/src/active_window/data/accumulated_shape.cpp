#include "khronos/active_window/data/accumulated_shape.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <tuple>

#include <boost/container_hash/hash.hpp>
#include <config_utilities/config.h>
#include <config_utilities/types/enum.h>
#include <config_utilities/validation.h>
#include <spatial_hash/grid.h>

namespace khronos {
namespace {

void limitSamples(std::vector<AccumulatedShape::Sample>& samples, size_t limit) {
  std::sort(samples.begin(), samples.end());
  samples.erase(std::unique(samples.begin(),
                            samples.end(),
                            [](const auto& a, const auto& b) {
                              return a.frame == b.frame && a.pixel == b.pixel;
                            }),
                samples.end());
  if (samples.size() > limit) {
    samples.resize(limit);
  }
}

void retainSample(std::vector<AccumulatedShape::Sample>& samples,
                  const AccumulatedShape::Frame& frame,
                  size_t pixel,
                  const Point& point,
                  uint64_t priority,
                  size_t limit) {
  if (samples.size() == limit && priority > samples.back().priority) {
    return;
  }

  AccumulatedShape::Sample sample{priority, frame, pixel, point};
  const auto position = std::lower_bound(samples.begin(), samples.end(), sample);
  if (position != samples.end() && position->frame == frame && position->pixel == pixel) {
    return;
  }

  samples.insert(position, std::move(sample));
  if (samples.size() > limit) {
    samples.pop_back();
  }
}

void recordObservation(AccumulatedShape::Voxel& voxel, size_t frame, size_t pixels) {
  if (voxel.observations.empty() || voxel.observations.back().first < frame) {
    voxel.observations.emplace_back(frame, pixels);
    voxel.pixel_support += pixels;
    return;
  }

  const auto position =
      std::lower_bound(voxel.observations.begin(),
                       voxel.observations.end(),
                       frame,
                       [](const auto& observation, size_t key) { return observation.first < key; });
  if (position != voxel.observations.end() && position->first == frame) {
    const auto combined = std::max(position->second, pixels);
    voxel.pixel_support += combined - position->second;
    position->second = combined;
    return;
  }

  voxel.observations.insert(position, {frame, pixels});
  voxel.pixel_support += pixels;
}

void recordVisibility(AccumulatedShape::Voxel& voxel, size_t frame, bool positive) {
  if (voxel.visibility.empty() || voxel.visibility.back().first < frame) {
    voxel.visibility.emplace_back(frame, positive);
    voxel.positive_visibility += positive;
    return;
  }

  const auto position =
      std::lower_bound(voxel.visibility.begin(),
                       voxel.visibility.end(),
                       frame,
                       [](const auto& observation, size_t key) { return observation.first < key; });
  if (position != voxel.visibility.end() && position->first == frame) {
    if (positive && !position->second) {
      position->second = true;
      ++voxel.positive_visibility;
    }

    return;
  }

  voxel.visibility.insert(position, {frame, positive});
  voxel.positive_visibility += positive;
}

}  // namespace

void declare_config(AccumulatedShape::Config& config) {
  using namespace config;
  name("AccumulatedShape");
  field(config.voxel_size, "voxel_size", "m");
  field(config.min_observations, "min_observations");
  field(config.max_points_per_voxel, "max_points_per_voxel");
  field(config.projective_consistency, "projective_consistency");
  field(config.min_consistency_confidence, "min_consistency_confidence");
  checkInRange(config.min_consistency_confidence, 0.0f, 1.0f, "min_consistency_confidence");
  enum_field(config.representation,
             "representation",
             std::vector<std::string>{"centers", "samples", "subcells"});
  check(config.voxel_size, GT, 0.0f, "voxel_size");
  checkCondition(std::isfinite(config.voxel_size), "voxel_size must be finite");
  check(config.min_observations, GT, 0, "min_observations");
  check(config.max_points_per_voxel, GT, 0, "max_points_per_voxel");
}

void AccumulatedShape::PointCloud::crop(const Point& lower, const Point& upper) {
  size_t count = 0;
  for (size_t i = 0; i < points.size(); ++i) {
    if ((points[i].array() < lower.array()).any() || (points[i].array() > upper.array()).any()) {
      continue;
    }

    points[count] = points[i];
    weights[count] = weights[i];
    ++count;
  }

  points.resize(count);
  weights.resize(count);
}

AccumulatedShape::AccumulatedShape(const Config& config) : config_(config::checkValid(config)) {}

bool AccumulatedShape::Sample::operator<(const Sample& other) const {
  return std::tie(priority, frame, pixel) < std::tie(other.priority, other.frame, other.pixel);
}

size_t AccumulatedShape::frameId(const Frame& frame) {
  return frames_.try_emplace(frame, frames_.size()).first->second;
}

size_t AccumulatedShape::voxelIndex(const GlobalIndex& index) {
  const auto [location, created] = voxel_indices_.try_emplace(index, voxels_.size());
  if (created) {
    try {
      voxels_.emplace_back(index, Voxel{});
    } catch (...) {
      voxel_indices_.erase(location);
      throw;
    }
  }

  return location->second;
}

void AccumulatedShape::add(const Frame& frame,
                           const std::vector<std::pair<size_t, Point>>& points) {
  struct VoxelUpdate {
    std::optional<size_t> voxel;
    size_t pixels = 0;
  };

  const spatial_hash::Grid<GlobalIndex> grid(config_.voxel_size);
  spatial_hash::IndexHashMap<VoxelUpdate> touched;
  std::optional<GlobalIndex> previous;
  VoxelUpdate* update = nullptr;
  const auto seed = boost::hash_value(frame);
  const auto frame_id = frameId(frame);
  for (const auto& [pixel, point] : points) {
    if (!point.allFinite()) {
      continue;
    }

    const auto index = grid.toIndex(point);
    if (!previous || index != *previous) {
      const auto [entry, inserted] = touched.try_emplace(index);
      previous = index;
      // Entries in touched remain stable across insertion and rehashing.
      update = &entry->second;
      if (inserted) {
        const auto location = voxelIndex(index);
        const auto& voxel = voxels_[location].second;
        if (!voxel.observations.empty() && frame_id <= voxel.observations.back().first) {
          const auto position = std::lower_bound(
              voxel.observations.begin(),
              voxel.observations.end(),
              frame_id,
              [](const auto& observation, size_t key) { return observation.first < key; });
          if (position != voxel.observations.end() && position->first == frame_id) {
            continue;
          }
        }

        update->voxel = location;
      }
    }

    if (!update->voxel) {
      continue;
    }

    ++update->pixels;
    auto& voxel = voxels_[*update->voxel].second;
    if (config_.representation == Representation::kSamples) {
      auto priority = seed;
      boost::hash_combine(priority, pixel);
      retainSample(voxel.samples, frame, pixel, point, priority, config_.max_points_per_voxel);
    } else if (config_.representation == Representation::kSubcells) {
      const auto fine = spatial_hash::indexFromPoint<GlobalIndex>(point, 2.0f / config_.voxel_size);
      const GlobalIndex local = fine - 2 * index;
      const auto cell = local.x() + 2 * local.y() + 4 * local.z();
      if (voxel.subcells.empty()) {
        voxel.subcells.resize(8);
      }

      auto& mean = voxel.subcells.at(cell)[frame];
      mean.sum += point.cast<double>();
      ++mean.count;
    }
  }

  for (const auto& [index, update] : touched) {
    if (!update.voxel) {
      continue;
    }

    auto& voxel = voxels_[*update.voxel].second;
    recordObservation(voxel, frame_id, update.pixels);
    if (config_.projective_consistency) {
      recordVisibility(voxel, frame_id, true);
    }
  }
}

void AccumulatedShape::merge(const AccumulatedShape& other) {
  if (this == &other) {
    return;
  }

  if (config_.voxel_size != other.config_.voxel_size ||
      config_.min_observations != other.config_.min_observations ||
      config_.representation != other.config_.representation ||
      config_.max_points_per_voxel != other.config_.max_points_per_voxel ||
      config_.projective_consistency != other.config_.projective_consistency ||
      config_.min_consistency_confidence != other.config_.min_consistency_confidence) {
    throw std::invalid_argument("Cannot merge incompatible accumulated shapes");
  }

  // Frame IDs are local to each shape; resolve source keys before merging histories.
  std::vector<size_t> frames(other.frames_.size());
  for (const auto& [frame, id] : other.frames_) {
    frames[id] = frameId(frame);
  }

  for (const auto& [index, source] : other.voxels_) {
    const auto location = voxelIndex(index);
    auto& target = voxels_[location].second;
    for (const auto& [frame, count] : source.observations) {
      recordObservation(target, frames[frame], count);
    }

    for (const auto& [frame, positive] : source.visibility) {
      recordVisibility(target, frames[frame], positive);
    }

    target.samples.insert(target.samples.end(), source.samples.begin(), source.samples.end());
    limitSamples(target.samples, config_.max_points_per_voxel);
    target.subcells.resize(source.subcells.size());
    for (size_t i = 0; i < target.subcells.size(); ++i) {
      for (const auto& [frame, mean] : source.subcells[i]) {
        auto& destination = target.subcells[i][frame];
        // One contribution per frame: prefer the fuller observation on overlap.
        const auto first = std::make_tuple(mean.count, mean.sum.x(), mean.sum.y(), mean.sum.z());
        const auto second = std::make_tuple(
            destination.count, destination.sum.x(), destination.sum.y(), destination.sum.z());
        if (first > second) {
          destination = mean;
        }
      }
    }
  }
}

void AccumulatedShape::updateVisibility(
    const Frame& frame,
    const std::function<std::optional<bool>(const Point&)>& classify) {
  if (!config_.projective_consistency) {
    return;
  }

  const auto frame_id = frameId(frame);
  for (auto& [index, voxel] : voxels_) {
    auto position = voxel.visibility.end();
    if (!voxel.visibility.empty()) {
      const auto latest = voxel.visibility.back().first;
      if (latest == frame_id) {
        continue;
      }

      if (frame_id < latest) {
        position = std::lower_bound(
            voxel.visibility.begin(),
            voxel.visibility.end(),
            frame_id,
            [](const auto& observation, size_t key) { return observation.first < key; });
        if (position != voxel.visibility.end() && position->first == frame_id) {
          continue;
        }
      }
    }

    const auto result = classify(spatial_hash::centerPointFromIndex(index, config_.voxel_size));
    if (result) {
      voxel.visibility.insert(position, {frame_id, *result});
      voxel.positive_visibility += *result;
    }
  }
}

GlobalIndexSet AccumulatedShape::confirmed() const {
  GlobalIndexSet result;
  for (const auto& [index, voxel] : voxels_) {
    if (voxel.observations.size() < static_cast<size_t>(config_.min_observations)) {
      continue;
    }

    if (config_.projective_consistency) {
      if (voxel.visibility.empty() ||
          static_cast<double>(voxel.positive_visibility) / voxel.visibility.size() <
              config_.min_consistency_confidence) {
        continue;
      }
    }

    result.insert(index);
  }

  return result;
}

AccumulatedShape::PointCloud AccumulatedShape::cloud(const GlobalIndexSet& selected) const {
  PointCloud result;
  for (const auto& index : selected) {
    const auto& voxel = voxels_[voxel_indices_.at(index)].second;
    const auto begin = result.points.size();
    if (config_.representation == Representation::kCenters) {
      result.points.push_back(spatial_hash::centerPointFromIndex(index, config_.voxel_size));
    } else if (config_.representation == Representation::kSamples) {
      for (const auto& sample : voxel.samples) {
        result.points.push_back(sample.point);
      }
    } else {
      for (const auto& cell : voxel.subcells) {
        Eigen::Vector3d sum = Eigen::Vector3d::Zero();
        size_t count = 0;
        for (const auto& [frame, mean] : cell) {
          sum += mean.sum;
          count += mean.count;
        }

        if (count) {
          result.points.push_back((sum / count).cast<float>());
        }
      }
    }

    const auto count = result.points.size() - begin;
    if (count) {
      result.weights.insert(
          result.weights.end(), count, static_cast<double>(voxel.pixel_support) / count);
    }
  }

  return result;
}

size_t AccumulatedShape::pixelSupport(const GlobalIndexSet& selected) const {
  size_t result = 0;
  for (const auto& index : selected) {
    result += voxels_[voxel_indices_.at(index)].second.pixel_support;
  }

  return result;
}

size_t AccumulatedShape::evidenceRecords() const {
  size_t result = 0;
  for (const auto& [index, voxel] : voxels_) {
    result += voxel.samples.size() + voxel.observations.size() + voxel.visibility.size();
    for (const auto& cell : voxel.subcells) {
      result += cell.size();
    }
  }

  return result;
}

}  // namespace khronos
