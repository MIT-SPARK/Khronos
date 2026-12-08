#include <gtest/gtest.h>
#include <hydra/common/run_context.h>
#include <hydra/input/camera.h>

#include "khronos/active_window/object_extraction/object_worker_pool.h"

namespace khronos {
namespace {

FrameData makeFrame(TimeStamp stamp, const std::string& name, float x) {
  hydra::Camera::Config config;
  config.width = 2;
  config.height = 1;
  config.fx = 1;
  config.fy = 1;
  config.cx = 0;
  config.cy = 0;
  config.min_range = 0.1f;
  config.max_range = 10;
  config.extrinsics = hydra::ParamSensorExtrinsics::Config();
  InputData input(std::make_shared<hydra::Camera>(config, name));
  input.timestamp_ns = stamp;
  input.vertex_map = cv::Mat(1, 2, CV_32FC3);
  input.vertex_map.at<InputData::VertexType>(0, 0) = {x, 0, 1};
  input.vertex_map.at<InputData::VertexType>(0, 1) = {x + 0.4f, 0.2f, 1.2f};
  FrameData frame(input);
  MeasurementCluster cluster;
  cluster.id = 300;
  cluster.pixels = {Pixel(0, 0), Pixel(1, 0)};
  frame.dynamic_clusters.push_back(cluster);
  return frame;
}

Track makeTrack() {
  Track track;
  track.id = 7;
  track.is_dynamic = true;
  track.confidence = 1.0f;
  track.first_seen = 1;
  track.last_seen = 2;
  track.semantics = SemanticClusterInfo(3);
  return track;
}

}  // namespace

TEST(DynamicTrajectoryExtractor, RetainsEarlyGeometryAndPublishesBeforeDisplacementGate) {
  DynamicTrajectoryExtractor extractor({});
  Tracks tracks{makeTrack()};
  tracks.front().observations.emplace_back(1, -1, 300, "camera");
  extractor.update(makeFrame(1, "camera", 0), tracks);
  extractor.update(makeFrame(1, "camera", 0), tracks);
  auto live = extractor.extract(tracks.front(), false);
  ASSERT_TRUE(live);
  ASSERT_EQ(live->trajectory_positions.size(), 1u);
  EXPECT_TRUE(live->is_active);
  EXPECT_FALSE(extractor.extract(tracks.front(), true));

  tracks.front().observations.emplace_back(2, -1, 300, "camera");
  extractor.update(makeFrame(2, "camera", 1), tracks);
  const auto object = extractor.extract(tracks.front(), true);
  ASSERT_TRUE(object);
  ASSERT_EQ(object->trajectory_positions.size(), 2u);
  EXPECT_TRUE(object->trajectory_positions.front().isApprox(Point(0.2f, 0.1f, 1.1f)));
  EXPECT_TRUE(object->trajectory_positions.back().isApprox(Point(1.2f, 0.1f, 1.1f)));
  EXPECT_TRUE(object->bounding_box.dimensions.isApprox(Point(0.4f, 0.2f, 0.2f)));
  EXPECT_TRUE(object->bounding_box.world_P_center.isApprox(object->trajectory_positions.front()));
  EXPECT_EQ(object->trajectory_timestamps, (std::vector<TimeStamp>{1, 2}));
  EXPECT_EQ(object->semantic_label, 3u);
  EXPECT_FALSE(object->is_active);
}

TEST(DynamicTrajectoryExtractor, DistinguishesSensorsAndIgnoresSemanticOnlyObservations) {
  DynamicTrajectoryExtractor extractor({});
  Tracks tracks{makeTrack()};
  tracks.front().observations = {{1, -1, 300, "a"}, {1, -1, 300, "b"}, {2, 300, -1, "a"}};
  extractor.update(makeFrame(1, "b", 1), tracks);
  extractor.update(makeFrame(1, "a", 0), tracks);
  extractor.update(makeFrame(2, "a", 2), tracks);
  const auto object = extractor.extract(tracks.front(), true);
  ASSERT_TRUE(object);
  ASSERT_EQ(object->trajectory_positions.size(), 2u);
  EXPECT_EQ(object->trajectory_timestamps, (std::vector<TimeStamp>{1, 1}));
}

TEST(DynamicTrajectoryExtractor, WorkerFinalizesWithoutStaticExtractorOrImageHistory) {
  ObjectWorkerPool pool(
      {},
      nullptr,
      nullptr,
      std::make_unique<DynamicTrajectoryExtractor>(DynamicTrajectoryExtractor::Config{}));
  Tracks tracks{makeTrack()};
  tracks.front().observations = {{1, -1, 300, "a"}, {2, -1, 300, "a"}};
  pool.update(std::make_shared<FrameData>(makeFrame(1, "a", 0)), tracks);
  pool.update(std::make_shared<FrameData>(makeFrame(2, "a", 1)), tracks);
  pool.submit(2, tracks.front());
  pool.join();
  hydra::LayerUpdate update(2);
  pool.fill(update);
  ASSERT_EQ(update.updates.size(), 1u);
  EXPECT_NE(update.updates.front().update_type, hydra::NodeUpdate::UpdateType::Delete);
}

TEST(DynamicTrajectoryExtractor, RejectsEmptyInvalidAndLowConfidenceFinalTracks) {
  DynamicTrajectoryExtractor extractor({});
  Tracks tracks{makeTrack()};
  EXPECT_FALSE(extractor.extract(tracks.front(), false));
  tracks.front().observations = {{1, -1, 300, "a"}};
  auto frame = makeFrame(1, "a", 0);
  frame.dynamic_clusters.front().pixels = {Pixel(-1, 0)};
  extractor.update(frame, tracks);
  EXPECT_TRUE(tracks.front().trajectory.empty());
  tracks.front().observations.emplace_back(2, -1, 300, "a");
  extractor.update(makeFrame(1, "a", 0), tracks);
  extractor.update(makeFrame(2, "a", 1), tracks);
  tracks.front().confidence = 0;
  EXPECT_FALSE(extractor.extract(tracks.front(), true));
}

TEST(DynamicTrajectoryExtractor, AbsorbedTracksRetainDistinctSamplesInTimeOrder) {
  DynamicTrajectoryExtractor extractor({});
  Tracks tracks{makeTrack()};
  tracks.front().observations = {{2, -1, 300, "a"}};
  extractor.update(makeFrame(2, "a", 1), tracks);
  Tracks other{makeTrack()};
  other.front().observations = {{1, -1, 300, "a"}, {2, -1, 300, "a"}, {2, -1, 300, "b"}};
  extractor.update(makeFrame(1, "a", 0), other);
  extractor.update(makeFrame(2, "a", 1), other);
  extractor.update(makeFrame(2, "b", 2), other);
  tracks.front().absorb(std::move(other.front()));

  const auto object = extractor.extract(tracks.front(), true);
  ASSERT_TRUE(object);
  ASSERT_EQ(object->trajectory_positions.size(), 3u);
  EXPECT_EQ(object->trajectory_timestamps, (std::vector<TimeStamp>{1, 2, 2}));
  EXPECT_NEAR(object->trajectory_positions.front().x(), 0.2f, 1.0e-6f);
  EXPECT_NEAR(object->trajectory_positions.back().x(), 2.2f, 1.0e-6f);
}

TEST(DynamicTrajectoryExtractor, VisualizationPointsFollowEachRunWithoutLeakingState) {
  hydra::RunContext::Config first;
  first.settings.store_visualization_details = false;
  auto context = std::make_shared<hydra::RunContext>(first);
  DynamicTrajectoryExtractor extractor({});
  Tracks tracks{makeTrack()};
  tracks.front().observations = {{1, -1, 300, "camera"}, {2, -1, 300, "camera"}};
  extractor.update(makeFrame(1, "camera", 0), tracks);
  extractor.update(makeFrame(2, "camera", 1), tracks);
  const auto without_points = extractor.extract(tracks.front(), true);
  ASSERT_TRUE(without_points);
  EXPECT_TRUE(without_points->dynamic_object_points.empty());

  hydra::RunContext::Config second;
  second.settings.store_visualization_details = true;
  auto next = std::make_shared<hydra::RunContext>(second);
  tracks = {makeTrack()};
  tracks.front().observations = {{1, -1, 300, "camera"}, {2, -1, 300, "camera"}};
  extractor.update(makeFrame(1, "camera", 0), tracks);
  extractor.update(makeFrame(2, "camera", 1), tracks);
  const auto with_points = extractor.extract(tracks.front(), true);
  ASSERT_TRUE(with_points);
  ASSERT_EQ(with_points->dynamic_object_points.size(), 2u);
  EXPECT_EQ(with_points->dynamic_object_points.front().size(), 2u);

  context->activate();
  tracks = {makeTrack()};
  tracks.front().observations = {{1, -1, 300, "camera"}, {2, -1, 300, "camera"}};
  extractor.update(makeFrame(1, "camera", 0), tracks);
  extractor.update(makeFrame(2, "camera", 1), tracks);
  const auto restored = extractor.extract(tracks.front(), true);
  ASSERT_TRUE(restored);
  EXPECT_TRUE(restored->dynamic_object_points.empty());
}

}  // namespace khronos
