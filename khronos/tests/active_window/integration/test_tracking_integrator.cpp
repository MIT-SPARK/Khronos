#include <gtest/gtest.h>

#include "khronos/active_window/integration/tracking_integrator.h"

namespace khronos {
namespace {

struct PointWindow : hydra::VolumetricWindow {
  hydra::SpatialWindowChecker spatial{hydra::SpatialWindowChecker::Config{1.0}};

  bool inBounds(uint64_t stamp,
                const Eigen::Isometry3d& pose,
                uint64_t observed,
                const Eigen::Vector3d& position) const override {
    return spatial.inBounds(stamp, pose, observed, position);
  }
};

const BlockIndices kBlocks{{0, 0, 0}, {20, 0, 0}, {4, 2, 0}};

void initializeMap(VolumetricMap& map) {
  for (const auto& index : kBlocks) {
    map.allocateBlock(index);
    auto block = map.getBlock(index);
    for (size_t i = 0; i < block.tracking->numVoxels(); ++i) {
      auto& tracking = block.tracking->getVoxel(i);
      tracking.first_observed = 1'000'000'000;
      tracking.last_observed = 2'900'000'000;
      tracking.last_occupied = 0;
      tracking.active = true;
      auto& tsdf = block.tsdf->getVoxel(i);
      tsdf.weight = 1;
      tsdf.distance = i % 2 ? -0.1f : 0.3f;
    }
  }
}

}  // namespace

TEST(TrackingIntegrator, BlockClassificationPreservesPerVoxelUpdatesAcrossWindowMovement) {
  VolumetricMap::Config map_config;
  map_config.voxel_size = 0.1f;
  map_config.voxels_per_side = 2;
  map_config.with_tracking = true;
  VolumetricMap optimized(map_config);
  VolumetricMap reference(map_config);
  initializeMap(optimized);
  initializeMap(reference);
  hydra::SpatialWindowChecker spatial(hydra::SpatialWindowChecker::Config{1.0});
  PointWindow point_window;
  TrackingIntegrator::Config config;
  config.num_threads = 1;
  TrackingIntegrator integrator(config, &spatial);
  TrackingIntegrator point_integrator(config, &point_window);
  InputData input(nullptr);
  input.timestamp_ns = 2'900'000'000;
  input.world_T_body.setIdentity();
  for (const auto position : {0.0, 0.4}) {
    input.timestamp_ns += 100'000'000;
    input.world_T_body.translation().x() = position;
    const FrameData data(input);
    for (const auto& index : kBlocks) {
      optimized.getTsdfLayer().getBlock(index).tracking_updated = true;
      reference.getTsdfLayer().getBlock(index).tracking_updated = true;
    }

    integrator.updateBlocks(data, optimized);
    point_integrator.updateBlocks(data, reference);
    size_t active = 0;
    for (const auto& index : kBlocks) {
      const auto& actual = optimized.getTrackingLayer()->getBlock(index);
      const auto& expected = reference.getTrackingLayer()->getBlock(index);
      EXPECT_EQ(actual.has_active_data, expected.has_active_data);
      EXPECT_EQ(actual.getVoxel(1).last_occupied, input.timestamp_ns);
      for (size_t i = 0; i < actual.numVoxels(); ++i) {
        const auto& a = actual.getVoxel(i);
        const auto& b = expected.getVoxel(i);
        EXPECT_EQ(a.active, b.active);
        EXPECT_EQ(a.to_remove, b.to_remove);
        EXPECT_EQ(a.last_occupied, b.last_occupied);
        EXPECT_EQ(a.ever_free, b.ever_free);
        active += a.active;
      }
    }

    EXPECT_GT(active, 0u);
    EXPECT_LT(active, 24u);
  }
}

}  // namespace khronos
