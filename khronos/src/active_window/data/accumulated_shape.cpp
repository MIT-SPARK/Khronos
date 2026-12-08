#include "khronos/active_window/data/accumulated_shape.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <tuple>

#include <config_utilities/config.h>
#include <config_utilities/types/enum.h>
#include <config_utilities/validation.h>
#include <spatial_hash/grid.h>

namespace khronos {
namespace {

uint64_t sampleSeed(const AccumulatedShape::Frame& frame) {
  uint64_t value = 14695981039346656037ULL;
  for (const auto ch : frame.second) {
    value = (value ^ static_cast<unsigned char>(ch)) * 1099511628211ULL;
  }

  value ^= frame.first + 0x9e3779b97f4a7c15ULL + (value << 6) + (value >> 2);
  return value;
}

uint64_t samplePriority(uint64_t value, size_t pixel) {
  value ^= pixel + 0x9e3779b97f4a7c15ULL + (value << 6) + (value >> 2);
  value = (value ^ (value >> 30)) * 0xbf58476d1ce4e5b9ULL;
  value = (value ^ (value >> 27)) * 0x94d049bb133111ebULL;
  return value ^ (value >> 31);
}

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

void AccumulatedShape::add(const Frame& frame,
                           const std::vector<std::pair<size_t, Point>>& points) {
  struct VoxelUpdate {
    Voxel* voxel = nullptr;
    size_t pixels = 0;
  };

  const spatial_hash::Grid<GlobalIndex> grid(config_.voxel_size);
  spatial_hash::IndexHashMap<VoxelUpdate> touched;
  const auto seed = sampleSeed(frame);
  for (const auto& [pixel, point] : points) {
    if (!point.allFinite()) {
      continue;
    }

    const auto index = grid.toIndex(point);
    const auto [entry, inserted] = touched.try_emplace(index);
    if (inserted) {
      auto& voxel = voxels_[index];
      if (voxel.observations.empty() || voxel.observations.rbegin()->first < frame ||
          !voxel.observations.count(frame)) {
        // Node addresses in voxels_ remain stable across insertion and rehashing.
        entry->second.voxel = &voxel;
      }
    }

    if (!entry->second.voxel) {
      continue;
    }

    ++entry->second.pixels;
    auto& voxel = *entry->second.voxel;
    if (config_.representation == Representation::kSamples) {
      retainSample(voxel.samples,
                   frame,
                   pixel,
                   point,
                   samplePriority(seed, pixel),
                   config_.max_points_per_voxel);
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

    auto& voxel = *update.voxel;
    voxel.observations.emplace_hint(voxel.observations.end(), frame, update.pixels);
    if (config_.projective_consistency) {
      voxel.visibility.emplace_hint(voxel.visibility.end(), frame, true)->second = true;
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

  for (const auto& [index, source] : other.voxels_) {
    auto& target = voxels_[index];
    for (const auto& [frame, count] : source.observations) {
      target.observations[frame] = std::max(target.observations[frame], count);
    }

    for (const auto& [frame, positive] : source.visibility) {
      target.visibility[frame] = target.visibility[frame] || positive;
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

  for (auto& [index, voxel] : voxels_) {
    auto position = voxel.visibility.end();
    if (!voxel.visibility.empty()) {
      const auto& latest = voxel.visibility.rbegin()->first;
      if (latest == frame) {
        continue;
      }

      if (frame < latest) {
        position = voxel.visibility.lower_bound(frame);
        if (position != voxel.visibility.end() && position->first == frame) {
          continue;
        }
      }
    }

    const auto result = classify(spatial_hash::centerPointFromIndex(index, config_.voxel_size));
    if (result) {
      voxel.visibility.emplace_hint(position, frame, *result);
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
      const auto positive = std::count_if(voxel.visibility.begin(),
                                          voxel.visibility.end(),
                                          [](const auto& entry) { return entry.second; });
      if (voxel.visibility.empty() || static_cast<double>(positive) / voxel.visibility.size() <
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
    const auto& voxel = voxels_.at(index);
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
    size_t pixels = 0;
    for (const auto& [frame, support] : voxel.observations) {
      pixels += support;
    }

    if (count) {
      result.weights.insert(result.weights.end(), count, static_cast<double>(pixels) / count);
    }
  }

  return result;
}

size_t AccumulatedShape::pixelSupport(const GlobalIndexSet& selected) const {
  size_t result = 0;
  for (const auto& index : selected) {
    for (const auto& [frame, support] : voxels_.at(index).observations) {
      result += support;
    }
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
