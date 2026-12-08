#include <gtest/gtest.h>
#include <hydra/common/run_context.h>
#include <hydra/input/camera.h>

#include "khronos/active_window/active_window.h"
#include "khronos/active_window/tracking/max_iou_tracker.h"

namespace khronos {
namespace {

class MovingClusterDetector : public MotionDetector {
 public:
  void processInput(const VolumetricMap&, FrameData& data) override {
    MeasurementCluster cluster;
    cluster.id = 300;
    Points points;
    for (int row = 0; row < data.input.vertex_map.rows; ++row) {
      for (int col = 0; col < data.input.vertex_map.cols; ++col) {
        cluster.pixels.emplace_back(col, row);
        const auto& vertex = data.input.vertex_map.at<InputData::VertexType>(row, col);
        points.emplace_back(vertex[0], vertex[1], vertex[2]);
      }
    }

    cluster.bounding_box = BoundingBox(points);
    data.dynamic_clusters.push_back(std::move(cluster));
    data.dynamic_image.setTo(300);
  }
};

class DynamicInputWindow : public ActiveWindow {
 public:
  DynamicInputWindow(const Config& config,
                     hydra::RunContext::ConstPtr context,
                     const OutputQueue::Ptr& output)
      : ActiveWindow(
            config,
            context,
            output,
            std::make_unique<hydra::SpatialWindowChecker>(hydra::SpatialWindowChecker::Config{})) {
    processors_.get("camera")->motion_detector = std::make_unique<MovingClusterDetector>();
  }
};

InputData::Ptr movingInput(TimeStamp stamp, double x) {
  hydra::Camera::Config config;
  config.width = 2;
  config.height = 2;
  config.fx = 1;
  config.fy = 1;
  config.cx = 0;
  config.cy = 0;
  config.min_range = 0.1f;
  config.max_range = 3;
  config.extrinsics = hydra::ParamSensorExtrinsics::Config();
  auto input = std::make_shared<InputData>(std::make_shared<hydra::Camera>(config, "camera"));
  input->timestamp_ns = stamp;
  input->world_T_body.setIdentity();
  input->world_T_body.translation().x() = x;
  input->depth_image = cv::Mat(2, 2, CV_32FC1, cv::Scalar(1.0f));
  return input;
}

}  // namespace

TEST(ActiveWindow, DynamicTrajectoryIncludesOutputGatedFramesAndFinalizesWithoutHistory) {
  auto context = std::make_shared<hydra::RunContext>(hydra::RunContext::Config{});
  auto output = std::make_shared<ActiveWindow::OutputQueue>();
  ActiveWindow::Config config;
  config.tracking_integrator.num_threads = 1;
  config.min_output_separation = 0.2f;
  config.detach_object_extraction = false;
  config.dynamic_object_extractor = DynamicTrajectoryExtractor::Config{};
  MaxIoUTracker::Config tracker;
  tracker.min_num_observations = 1;
  tracker.max_dynamic_distance = 2;
  config.processors.default_config.tracker = tracker;
  DynamicInputWindow window(config, context, output);
  ASSERT_TRUE(window.step(movingInput(1000000000, 0)));
  output->pop();
  EXPECT_FALSE(window.step(movingInput(1100000000, 0.3)));
  EXPECT_TRUE(output->empty());
  ASSERT_TRUE(window.step(movingInput(1300000000, 0.6)));
  const auto live = output->pop();
  const auto& updates = live->graph_update.at(2)->updates;
  ASSERT_EQ(updates.size(), 1u);
  const auto attrs = dynamic_cast<const KhronosObjectAttributes*>(updates.front().attributes.get());
  ASSERT_TRUE(attrs);
  ASSERT_EQ(attrs->trajectory_positions.size(), 3u);
  EXPECT_TRUE(attrs->is_active);
  EXPECT_NEAR(attrs->trajectory_positions.front().x(), 0.5f, 1.0e-6f);
  EXPECT_NEAR(attrs->trajectory_positions.back().x(), 1.1f, 1.0e-6f);

  window.stop(false);
  ASSERT_FALSE(output->empty());
  const auto final = output->pop();
  const auto& archived = final->graph_update.at(2)->updates;
  ASSERT_EQ(archived.size(), 1u);
  const auto result =
      dynamic_cast<const KhronosObjectAttributes*>(archived.front().attributes.get());
  ASSERT_TRUE(result);
  EXPECT_FALSE(result->is_active);
  EXPECT_EQ(result->trajectory_timestamps,
            (std::vector<TimeStamp>{1000000000, 1100000000, 1300000000}));
}

TEST(ActiveWindow, ShutdownBeforeInputDoesNotProduceOutput) {
  auto context = std::make_shared<hydra::RunContext>(hydra::RunContext::Config{});
  auto output = std::make_shared<ActiveWindow::OutputQueue>();
  ActiveWindow::Config config;
  config.tracking_integrator.num_threads = 1;
  ActiveWindow window(
      config,
      context,
      output,
      std::make_unique<hydra::SpatialWindowChecker>(hydra::SpatialWindowChecker::Config{}));
  window.stop(false);
  EXPECT_TRUE(output->empty());
}

}  // namespace khronos
