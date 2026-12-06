#include <gtest/gtest.h>
#include <hydra/input/camera.h>

#include "khronos/active_window/object_extraction/mesh_object_extractor.h"

namespace khronos {

TEST(MeshObjectExtractor, ReconstructsTheSegmentedSurfaceWithLargeInstanceId) {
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

  ASSERT_TRUE(input.finalize(true, false));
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

  cluster.bounding_box = BoundingBox(Point(0.6f, 0.6f, 0.0f), Point(0, 0, 1));
  frame->semantic_clusters.push_back(cluster);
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
  config.min_object_volume = 0.0f;
  config.min_object_reconstruction_observations = 1;
  config.only_extract_reconstructed_objects = true;
  config.projective_integrator.default_config.num_threads = 1;
  const auto object = MeshObjectExtractor(config).extractObject(track, frames);
  ASSERT_TRUE(object);
  EXPECT_GT(object->mesh.numFaces(), 0u);
  EXPECT_GT(object->bounding_box.dimensions.x(), 0.4f);
  EXPECT_GT(object->bounding_box.dimensions.y(), 0.4f);
  for (const auto& point : object->mesh.points) {
    const Point world = point + object->bounding_box.world_P_center;
    EXPECT_NEAR(world.z(), 1.0f, 0.1f);
  }
}

}  // namespace khronos
