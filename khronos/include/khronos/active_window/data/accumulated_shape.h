#pragma once

#include <functional>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <spatial_hash/hash.h>

#include "khronos/common/common_types.h"

namespace khronos {

//! Sparse measured geometry, independent of tracking and RGB-D frame lifetime.
class AccumulatedShape {
 public:
  enum class Representation { kCenters, kSamples, kSubcells };
  struct Config {
    float voxel_size = 0.05f;
    int min_observations = 3;
    Representation representation = Representation::kCenters;
    int max_points_per_voxel = 8;
    bool projective_consistency = false;
    float min_consistency_confidence = 0.5f;
  };
  using Frame = std::pair<TimeStamp, std::string>;
  struct Sample {
    uint64_t priority;
    Frame frame;
    size_t pixel;
    Point point;
    bool operator<(const Sample& other) const;
  };
  struct Mean {
    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    size_t count = 0;
  };
  struct Voxel {
    //! Histories sorted by frame ID, local to the owning shape.
    std::vector<std::pair<size_t, size_t>> observations;
    std::vector<std::pair<size_t, bool>> visibility;
    size_t pixel_support = 0;
    size_t positive_visibility = 0;
    std::vector<Sample> samples;
    std::vector<std::map<Frame, Mean>> subcells;
  };

  explicit AccumulatedShape(const Config& config);
  void add(const Frame& frame, const std::vector<std::pair<size_t, Point>>& points);
  void merge(const AccumulatedShape& other);
  void updateVisibility(const Frame& frame,
                        const std::function<std::optional<bool>(const Point&)>& classify);
  struct PointCloud {
    Points points;
    std::vector<double> weights;
    void crop(const Point& lower, const Point& upper);
  };
  PointCloud cloud(const GlobalIndexSet& selected) const;
  GlobalIndexSet confirmed() const;
  //! Observed pixel support, with overlapping frame histories counted once.
  size_t pixelSupport(const GlobalIndexSet& selected) const;
  size_t evidenceRecords() const;

  const Config& config() const { return config_; }

 private:
  size_t frameId(const Frame& frame);
  size_t voxelIndex(const GlobalIndex& index);

  Config config_;
  //! Share frame and sensor keys across voxel histories.
  std::map<Frame, size_t> frames_;
  spatial_hash::IndexHashMap<size_t> voxel_indices_;
  std::vector<std::pair<GlobalIndex, Voxel>> voxels_;
  std::vector<size_t> batch_pixels_;
  std::vector<size_t> touched_;
};

void declare_config(AccumulatedShape::Config& config);

}  // namespace khronos
