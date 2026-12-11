#include <gtest/gtest.h>
#include <hydra/input/camera.h>

#include "khronos/active_window/object_extraction/mesh_object_extractor.h"

namespace khronos {
namespace {

class TestableMeshExtractor : public MeshObjectExtractor {
 public:
  explicit TestableMeshExtractor(const MeshObjectExtractor::Config& config)
      : MeshObjectExtractor(config) {}

  using MeshObjectExtractor::extractImpl;
};

FrameData::Ptr makePlane() {
  hydra::Camera::Config camera;
  camera.width = 32;
  camera.height = 24;
  camera.fx = 25.0f;
  camera.fy = 25.0f;
  camera.cx = 15.5f;
  camera.cy = 11.5f;
  camera.min_range = 0.1f;
  camera.max_range = 3.0f;
  camera.extrinsics = hydra::ParamSensorExtrinsics::Config();
  auto sensor = std::make_shared<hydra::Camera>(camera, "camera");
  InputData input(sensor);
  input.timestamp_ns = 1;
  input.world_T_body.setIdentity();
  input.depth_image = cv::Mat(24, 32, CV_32FC1, cv::Scalar(2.0f));
  for (int row = 4; row < 20; ++row) {
    for (int col = 8; col < 24; ++col) {
      input.depth_image.at<float>(row, col) = 1.0f;
    }
  }

  if (!input.finalize(true, false)) {
    return nullptr;
  }

  auto frame = std::make_shared<FrameData>(input);
  frame->object_image = cv::Mat(24, 32, CV_32SC1, cv::Scalar(0));
  MeasurementCluster cluster;
  cluster.id = 300;
  for (int row = 4; row < 20; ++row) {
    for (int col = 8; col < 24; ++col) {
      frame->object_image.at<int>(row, col) = cluster.id;
      cluster.pixels.emplace_back(col, row);
    }
  }

  cluster.bounding_box = BoundingBox(Point(0.6f, 0.6f, 0.0f), Point(0, 0, 1.0f));
  frame->semantic_clusters.push_back(cluster);
  return frame;
}

}  // namespace

TEST(MeshObjectExtractor, TrimmedExtentRejectsSparseDistantMeasurements) {
  InputData input(nullptr);
  input.vertex_map = cv::Mat(1, 26, CV_32FC3);

  MeasurementCluster cluster;
  cluster.id = 7;
  int index = 0;
  for (int row = 0; row < 5; ++row) {
    for (int col = 0; col < 5; ++col) {
      input.vertex_map.at<InputData::VertexType>(0, index) = {
          0.1f * col - 0.2f, 0.1f * row - 0.2f, 1.0f + 0.01f * (row + col)};
      cluster.pixels.emplace_back(index, 0);
      ++index;
    }
  }

  input.vertex_map.at<InputData::VertexType>(0, index) = {5.0f, 5.0f, 5.0f};
  cluster.pixels.emplace_back(index, 0);
  cluster.bounding_box = BoundingBox(Point(5.2f, 5.2f, 4.0f), Point(2.4f, 2.4f, 3.0f));

  auto frame = std::make_shared<FrameData>(input);
  frame->semantic_clusters.push_back(cluster);

  MeshObjectExtractor::Config config;
  config.extent_trim_fraction = 0.05f;
  config.extent_sample_stride = 1;

  const auto extent =
      MeshObjectExtractor(config).computeExtent({{frame, 7, frame->semantic_clusters.at(0)}});
  const Point lower = extent.world_P_center - extent.dimensions * 0.5f;
  const Point upper = extent.world_P_center + extent.dimensions * 0.5f;
  EXPECT_TRUE(lower.isApprox(Point(-0.2f, -0.2f, 1.01f), 1.0e-5f));
  EXPECT_TRUE(upper.isApprox(Point(0.2f, 0.2f, 1.08f), 1.0e-5f));
}

TEST(MeshObjectExtractor, ReconstructsTrimmedSegmentedSurfaceWithLargeInstanceId) {
  const auto frame = makePlane();
  ASSERT_TRUE(frame);
  FrameDataBuffer frames({});
  frames.storeData(frame);
  Track track;
  track.id = 300;
  track.first_seen = 1;
  track.last_seen = 1;
  track.confidence = 1.0f;
  track.observations.emplace_back(1, 300, -1, "camera");
  MeshObjectExtractor::Config config;
  config.object_reconstruction_resolution = 0.05f;
  config.extent_trim_fraction = 0.05f;
  config.extent_sample_stride = 1;
  config.min_object_volume = 0.0f;
  config.min_object_reconstruction_observations = 1;
  config.only_extract_reconstructed_objects = true;
  config.projective_integrator.default_config.num_threads = 1;
  const auto object = TestableMeshExtractor(config).extractImpl(track, frames);
  ASSERT_TRUE(object);
  EXPECT_GT(object->mesh.numFaces(), 0u);
  EXPECT_GT(object->bounding_box.dimensions.x(), 0.4f);
  EXPECT_GT(object->bounding_box.dimensions.y(), 0.4f);
  for (const auto& point : object->mesh.points) {
    const Point world = point + object->bounding_box.world_P_center;
    EXPECT_NEAR(world.z(), 1.0f, 0.1f);
  }
}

TEST(MeshObjectExtractor, ReconstructsPlanarObservationsWithoutExtentTrimming) {
  const auto frame = makePlane();
  ASSERT_TRUE(frame);
  FrameDataBuffer frames({});
  frames.storeData(frame);

  Track track;
  track.id = 300;
  track.first_seen = 1;
  track.last_seen = 1;
  track.confidence = 1.0f;
  track.observations.emplace_back(1, 300, -1, "camera");

  MeshObjectExtractor::Config config;
  config.verbosity = 5;
  config.object_reconstruction_resolution = 0.05f;
  config.min_object_volume = 0.001f;
  config.min_object_reconstruction_observations = 1;
  config.only_extract_reconstructed_objects = true;
  config.projective_integrator.default_config.num_threads = 1;

  const auto object = TestableMeshExtractor(config).extractImpl(track, frames);
  ASSERT_TRUE(object);
  EXPECT_GT(object->mesh.numFaces(), 0u);
  EXPECT_GT(object->bounding_box.dimensions.x(), 0.4f);
  EXPECT_GT(object->bounding_box.dimensions.y(), 0.4f);
  EXPECT_GE(object->bounding_box.volume(), config.min_object_volume);
  EXPECT_NEAR(object->position.z(), 1.0, 0.15);
}

}  // namespace khronos

namespace khronos {

TEST(MeshObjectExtractor, PreparedJobPreservesHistoryAcrossEviction) {
  auto frame = makePlane();
  const std::weak_ptr<FrameData> early = frame;
  Track track;
  track.id = 9;
  track.confidence = 1;
  track.first_seen = 1;
  track.last_seen = 1;
  track.observations.emplace_back(1, 300, -1, "camera");
  MeshObjectExtractor::Config config;
  config.frame_data_buffer.max_buffer_size = 1;
  config.object_reconstruction_resolution = 0.05f;
  config.min_object_volume = 0;
  config.min_object_reconstruction_observations = 1;
  config.only_extract_reconstructed_objects = true;
  MeshObjectExtractor extractor(config);
  Tracks tracks{track};
  extractor.update(frame, tracks);
  auto job = extractor.prepare();
  Tracks empty;
  extractor.update(makePlane(), empty);
  frame.reset();
  EXPECT_FALSE(early.expired());
  const auto object = job(track);
  ASSERT_TRUE(object);
  EXPECT_GT(object->mesh.numVertices(), 0u);
  job = {};
  EXPECT_TRUE(early.expired());
}

}  // namespace khronos
