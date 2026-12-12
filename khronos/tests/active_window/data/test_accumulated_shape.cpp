#include <gtest/gtest.h>

#include "khronos/active_window/data/track.h"

namespace khronos {

TEST(AccumulatedShape, ConfirmationCountsFramesAndSensorsRatherThanPoints) {
  AccumulatedShape shape({});
  const std::vector<std::pair<size_t, Point>> points{{0, Point(0.01f, 0.01f, 0.01f)},
                                                     {1, Point(0.02f, 0.01f, 0.01f)}};
  shape.add({1, "a"}, points);
  shape.add({1, "a"}, points);
  EXPECT_TRUE(shape.confirmed().empty());
  shape.add({1, "b"}, points);
  EXPECT_TRUE(shape.confirmed().empty());
  shape.add({2, "a"}, points);
  EXPECT_EQ(shape.confirmed().size(), 1u);
}

TEST(AccumulatedShape, SamplesPreserveTwoSurfacesInsideOneCoarseVoxel) {
  AccumulatedShape::Config config;
  config.representation = AccumulatedShape::Representation::kSamples;
  config.min_observations = 1;
  config.voxel_size = 1;
  AccumulatedShape shape(config);
  shape.add({1, "a"}, {{0, Point(0.1f, 0.1f, 0.1f)}, {1, Point(0.9f, 0.1f, 0.1f)}});
  const auto points = shape.cloud(shape.confirmed()).points;
  ASSERT_EQ(points.size(), 2u);
  EXPECT_NEAR((points[0] - points[1]).norm(), 0.8f, 1.0e-6f);
}

TEST(AccumulatedShape, SampleCapAndMergingAreOrderIndependentAndIdempotent) {
  AccumulatedShape::Config config;
  config.representation = AccumulatedShape::Representation::kSamples;
  config.min_observations = 1;
  config.max_points_per_voxel = 4;
  config.voxel_size = 1;
  AccumulatedShape first(config);
  AccumulatedShape second(config);
  for (size_t i = 0; i < 20; ++i) {
    first.add({i, "a"}, {{i, Point(0.01f * i, 0, 0)}});
    second.add({19 - i, "a"}, {{19 - i, Point(0.01f * (19 - i), 0, 0)}});
  }

  first.merge(second);
  first.merge(second);
  const auto a = first.cloud(first.confirmed()).points;
  const auto b = second.cloud(second.confirmed()).points;
  ASSERT_EQ(a.size(), 4u);
  ASSERT_EQ(b.size(), a.size());
  for (size_t i = 0; i < a.size(); ++i) {
    EXPECT_TRUE(a[i].isApprox(b[i]));
  }
}

TEST(AccumulatedShape, DenseBatchesPreservePixelSupportAcrossReplaysAndOlderFrames) {
  AccumulatedShape::Config config;
  config.representation = AccumulatedShape::Representation::kSamples;
  config.min_observations = 2;
  config.max_points_per_voxel = 4;
  config.voxel_size = 1;
  AccumulatedShape shape(config);
  std::vector<std::pair<size_t, Point>> points;
  for (size_t i = 1; i <= 32; ++i) {
    points.emplace_back(points.size(), Point(0.01f * i, 0.1f, 0.1f));
    points.emplace_back(points.size(), Point(-0.01f * i, 0.1f, 0.1f));
  }

  shape.add({20, "camera"}, points);
  shape.add({20, "camera"}, points);
  EXPECT_TRUE(shape.confirmed().empty());
  shape.add({5, "camera"}, points);
  const auto voxels = shape.confirmed();
  ASSERT_EQ(voxels.size(), 2u);
  EXPECT_EQ(shape.pixelSupport(voxels), 128u);
  const auto cloud = shape.cloud(voxels);
  ASSERT_EQ(cloud.points.size(), 8u);
  for (const auto weight : cloud.weights) {
    EXPECT_DOUBLE_EQ(weight, 16);
  }
}

TEST(AccumulatedShape, SubcellMeansRetainNegativeCoordinatesAndDistinctSurfaces) {
  AccumulatedShape::Config config;
  config.representation = AccumulatedShape::Representation::kSubcells;
  config.min_observations = 2;
  config.voxel_size = 1;
  AccumulatedShape first(config);
  AccumulatedShape second(config);
  const std::vector<std::pair<size_t, Point>> points{{0, Point(-0.9f, -0.9f, 3.1f)},
                                                     {1, Point(-0.7f, -0.9f, 3.1f)},
                                                     {2, Point(-0.1f, -0.9f, 3.1f)}};
  first.add({1, "a"}, points);
  second.add({1, "a"}, points);
  second.add({2, "a"}, points);
  first.merge(second);
  first.merge(second);
  const auto output = first.cloud(first.confirmed()).points;
  ASSERT_EQ(output.size(), 2u);
  EXPECT_TRUE(output[0].isApprox(Point(-0.8f, -0.9f, 3.1f)));
  EXPECT_TRUE(output[1].isApprox(Point(-0.1f, -0.9f, 3.1f)));
}

TEST(AccumulatedShape, AbsorptionRetainsEarlyUnconfirmedGeometry) {
  Track first;
  Track second;
  first.id = 1;
  second.id = 2;
  first.first_seen = 1;
  second.first_seen = 2;
  first.last_seen = 1;
  second.last_seen = 2;
  AccumulatedShape::Config config;
  config.min_observations = 2;
  first.shape.emplace(config);
  second.shape.emplace(config);
  first.shape->add({1, "a"}, {{0, Point(0.01f, 0.01f, 0.01f)}});
  second.shape->add({2, "a"}, {{0, Point(0.01f, 0.01f, 0.01f)}});
  EXPECT_TRUE(first.shape->confirmed().empty());
  first.absorb(std::move(second));
  ASSERT_TRUE(first.shape);
  EXPECT_EQ(first.shape->confirmed().size(), 1u);
}

}  // namespace khronos

namespace khronos {

TEST(AccumulatedShape, OverlappingAbsorbedHistoryDoesNotConfirmGeometryTwice) {
  AccumulatedShape::Config config;
  config.min_observations = 3;
  AccumulatedShape first(config);
  AccumulatedShape second(config);
  const std::vector<std::pair<size_t, Point>> points{{0, Point(0.01f, 0.01f, 0.01f)}};
  first.add({1, "a"}, points);
  first.add({2, "a"}, points);
  second.add({1, "a"}, points);
  second.add({2, "a"}, points);
  first.merge(second);
  first.merge(second);
  EXPECT_TRUE(first.confirmed().empty());
  first.add({3, "a"}, points);
  EXPECT_EQ(first.confirmed().size(), 1u);
}

}  // namespace khronos

namespace khronos {

TEST(AccumulatedShape, VisibilityFilteringCanRecoverWithoutDiscardingEarlyGeometry) {
  AccumulatedShape::Config config;
  config.min_observations = 1;
  config.projective_consistency = true;
  config.min_consistency_confidence = 0.7f;
  AccumulatedShape shape(config);
  const std::vector<std::pair<size_t, Point>> points{{0, Point(0.01f, 0.01f, 0.01f)}};
  shape.add({1, "a"}, points);
  ASSERT_EQ(shape.confirmed().size(), 1u);
  shape.updateVisibility({2, "a"}, [](const Point&) { return std::optional<bool>(false); });
  shape.updateVisibility({2, "a"}, [](const Point&) { return std::optional<bool>(false); });
  EXPECT_TRUE(shape.confirmed().empty());
  shape.updateVisibility({3, "a"}, [](const Point&) { return std::optional<bool>(); });
  EXPECT_TRUE(shape.confirmed().empty());
  shape.add({4, "a"}, points);
  shape.add({5, "a"}, points);
  const auto output = shape.cloud(shape.confirmed()).points;
  ASSERT_EQ(output.size(), 1u);
  EXPECT_TRUE(output.front().isApprox(Point::Constant(0.025f)));
}

TEST(AccumulatedShape, VisibilityPreservesOutOfOrderEvidenceAndIgnoresReplay) {
  AccumulatedShape::Config config;
  config.min_observations = 1;
  config.projective_consistency = true;
  config.min_consistency_confidence = 0.75f;
  AccumulatedShape shape(config);
  shape.add({20, "camera"}, {{0, Point(0.01f, 0.01f, 0.01f)}});
  shape.updateVisibility({30, "camera"}, [](const Point&) { return std::optional<bool>(false); });
  shape.updateVisibility({10, "camera"}, [](const Point&) { return std::optional<bool>(true); });
  EXPECT_TRUE(shape.confirmed().empty());
  shape.updateVisibility({25, "camera"}, [](const Point&) { return std::optional<bool>(true); });
  EXPECT_EQ(shape.confirmed().size(), 1u);
  shape.updateVisibility({10, "camera"}, [](const Point&) { return std::optional<bool>(false); });
  EXPECT_EQ(shape.confirmed().size(), 1u);
  shape.updateVisibility({22, "camera"}, [](const Point&) { return std::optional<bool>(false); });
  EXPECT_TRUE(shape.confirmed().empty());
}

TEST(AccumulatedShape, MergedHistoriesPreserveSensorIdentitySupportAndVisibility) {
  AccumulatedShape::Config config;
  config.voxel_size = 1;
  config.min_observations = 3;
  config.projective_consistency = true;
  config.min_consistency_confidence = 0.8f;
  AccumulatedShape first(config);
  AccumulatedShape second(config);
  const Point point(0.1f, 0.1f, 0.1f);
  first.add({10, "a"}, {{0, point}});
  first.add({20, "a"}, {{0, point}, {1, point}});
  first.updateVisibility({30, "a"}, [](const Point&) { return std::optional<bool>(false); });
  second.add({20, "a"}, {{0, point}, {1, point}, {2, point}});
  second.add({10, "b"}, {{0, point}});
  second.add({30, "a"}, {{0, Point(1.1f, 0.1f, 0.1f)}});
  second.updateVisibility({30, "a"}, [](const Point&) { return std::optional<bool>(false); });

  first.merge(second);
  first.merge(second);
  EXPECT_TRUE(first.confirmed().empty());
  first.add({30, "a"}, {{0, point}});
  const auto cloud = first.cloud(first.confirmed());
  ASSERT_EQ(cloud.points.size(), 1u);
  EXPECT_TRUE(cloud.points.front().isApprox(Point::Constant(0.5f)));
  EXPECT_DOUBLE_EQ(cloud.weights.front(), 6);
}

}  // namespace khronos
