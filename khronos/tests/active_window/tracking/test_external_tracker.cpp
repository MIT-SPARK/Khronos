#include <gtest/gtest.h>
#include <hydra/input/camera.h>

#include "khronos/active_window/object_extraction/accumulated_object_extractor.h"
#include "khronos/active_window/tracking/external_tracker.h"

namespace khronos {

TEST(ExternalTracker, PreservesOverlappingIdentitiesAndAccumulatesTheirGeometry) {
  hydra::Camera::Config camera;
  camera.width = 2;
  camera.height = 1;
  camera.fx = 1.0f;
  camera.fy = 1.0f;
  camera.cx = 0.0f;
  camera.cy = 0.0f;
  camera.min_range = 0.1f;
  camera.max_range = 10.0f;
  camera.extrinsics = hydra::ParamSensorExtrinsics::Config();
  auto sensor = std::make_shared<hydra::Camera>(camera, "camera");
  InputData input(sensor);
  input.vertex_map = cv::Mat(1, 2, CV_32FC3);
  input.vertex_map.at<InputData::VertexType>(0, 0) = {0.15f, 0.15f, 1.05f};
  input.vertex_map.at<InputData::VertexType>(0, 1) = {0.15f, 0.15f, 1.05f};
  FrameData data(input);
  MeasurementCluster first;
  first.id = 7;
  first.pixels.emplace_back(0, 0);
  first.semantics = SemanticClusterInfo(3);
  MeasurementCluster second = first;
  second.id = 9;
  second.pixels = {Pixel(1, 0)};
  data.semantic_clusters = {first, second};

  ExternalTracker::Config config;
  config.accumulate_voxels = true;
  config.min_num_observations = 1;
  ExternalTracker tracker(config);
  Tracks tracks;
  tracker.processInput(data, tracks);
  input.timestamp_ns = 100000000;
  input.vertex_map.at<InputData::VertexType>(0, 0) = {0.35f, 0.15f, 1.05f};
  FrameData next(input);
  next.semantic_clusters = data.semantic_clusters;
  tracker.processInput(next, tracks);

  ASSERT_EQ(tracks.size(), 2u);
  EXPECT_EQ(tracks[0].id, 7);
  EXPECT_EQ(tracks[1].id, 9);
  AccumulatedObjectExtractor::Config extraction;
  extraction.min_object_volume = 0.0f;
  AccumulatedObjectExtractor extractor(extraction);
  FrameDataBuffer frames({});
  const auto object = extractor.extractObject(tracks[0], frames);
  ASSERT_NE(object, nullptr);
  EXPECT_NEAR(object->bounding_box.dimensions.x(), 0.3f, 1.0e-5f);
  EXPECT_EQ(object->last_observed_ns, std::vector<uint64_t>{100000000});
  EXPECT_EQ(tracks[1].confirmedVoxels().size(), 1u);
}

}  // namespace khronos
