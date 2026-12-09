#include <cmath>

#include <config_utilities/parsing/yaml.h>
#include <gtest/gtest.h>
#include <hydra/input/camera.h>
#include <khronos/active_window/object_extraction/accumulated_object_extractor.h>
#include <khronos/active_window/object_extraction/object_worker_pool.h>
#include <spatial_hash/grid.h>

namespace khronos {
namespace {

// Static track whose voxels (at 0.5 m) are all confirmed after two hits.
Track makeStaticTrack(const GlobalIndexSet& voxels) {
  Track track{};
  track.id = 3;
  track.confidence = 1.0f;
  track.first_seen = 10;
  track.last_seen = 20;
  track.semantics = SemanticClusterInfo(7);
  track.accumulateVoxels(voxels, 0.5f, 10, 2);
  track.accumulateVoxels(voxels, 0.5f, 20, 2);
  AccumulatedShape::Config shape_config;
  shape_config.voxel_size = 0.5f;
  shape_config.min_observations = 2;
  track.shape.emplace(shape_config);
  std::vector<std::pair<size_t, Point>> points;
  for (const auto& index : voxels) {
    points.emplace_back(points.size(), spatial_hash::centerPointFromIndex(index, 0.5f));
  }

  track.shape->add({10, "camera"}, points);
  track.shape->add({20, "camera"}, points);
  return track;
}

AccumulatedObjectExtractor makeExtractor(float min_volume = 0.0f, float max_volume = 4.0f) {
  AccumulatedObjectExtractor::Config config;
  config.min_object_volume = min_volume;
  config.max_object_volume = max_volume;
  return AccumulatedObjectExtractor(config);
}

FrameData::Ptr makeDepthFrame(TimeStamp stamp, float depth) {
  hydra::Camera::Config camera;
  camera.width = 2;
  camera.height = 1;
  camera.fx = 20;
  camera.fy = 20;
  camera.cx = 0;
  camera.cy = 0;
  camera.min_range = 0.1f;
  camera.max_range = 3;
  camera.extrinsics = hydra::ParamSensorExtrinsics::Config();
  InputData input(std::make_shared<hydra::Camera>(camera, "camera"));
  input.timestamp_ns = stamp;
  input.world_T_body.setIdentity();
  input.depth_image = cv::Mat(1, 2, CV_32FC1, cv::Scalar(depth));
  if (!input.finalize(true, false)) {
    return nullptr;
  }

  auto frame = std::make_shared<FrameData>(input);
  frame->object_image = cv::Mat(1, 2, CV_32SC1, cv::Scalar(300));
  MeasurementCluster cluster;
  cluster.id = 300;
  cluster.pixels = {Pixel(0, 0), Pixel(1, 0)};
  frame->semantic_clusters.push_back(cluster);
  return frame;
}

std::vector<std::pair<size_t, Point>> denseCubePoints(size_t repetitions) {
  std::vector<std::pair<size_t, Point>> points;
  for (int x = 0; x < 2; ++x) {
    for (int y = 0; y < 2; ++y) {
      for (int z = 0; z < 2; ++z) {
        for (size_t i = 0; i < repetitions; ++i) {
          points.emplace_back(points.size(),
                              Point(0.01f + x * 0.2f, 0.01f + y * 0.2f, 0.01f + z * 0.2f));
        }
      }
    }
  }

  return points;
}

}  // namespace

TEST(AccumulatedObjectExtractor, CopiesConfirmedVoxelsAsPoints) {
  const GlobalIndexSet voxels{GlobalIndex(0, 0, 0), GlobalIndex(1, 0, 0), GlobalIndex(1, 1, 0)};
  Track track = makeStaticTrack(voxels);
  // A voxel hit once is not confirmed and must not be extracted.
  track.shape->add({30, "camera"}, {{0, Point(2.75f, 2.75f, 2.75f)}});
  auto extractor = makeExtractor();

  const auto object = extractor.extractObject(track);
  ASSERT_TRUE(object);
  EXPECT_TRUE(object->bounding_box.dimensions.isApprox(track.accumulated_bounding_box.dimensions));
  EXPECT_TRUE(
      object->bounding_box.world_P_center.isApprox(track.accumulated_bounding_box.world_P_center));
  EXPECT_TRUE(object->position.isApprox(object->bounding_box.world_P_center.cast<double>()));
  EXPECT_EQ(object->mesh.numVertices(), voxels.size());
  EXPECT_EQ(object->mesh.numFaces(), 0u);

  // Vertices are the voxel centers, relative to the bounding box center.
  for (size_t i = 0; i < object->mesh.numVertices(); ++i) {
    const Point world = object->mesh.pos(i) + object->bounding_box.world_P_center;
    const auto index = spatial_hash::indexFromPoint<GlobalIndex>(world, 1.0f / 0.5f);
    EXPECT_TRUE(voxels.count(index));
  }

  EXPECT_EQ(object->semantic_label, 7u);
  EXPECT_EQ(object->first_observed_ns, std::vector<uint64_t>{10});
  EXPECT_EQ(object->last_observed_ns, std::vector<uint64_t>{20});
}

TEST(AccumulatedObjectExtractor, DropsInvalidTracks) {
  const GlobalIndexSet voxels{GlobalIndex(0, 0, 0), GlobalIndex(1, 0, 0)};

  // No confirmed voxels.
  Track unconfirmed;
  unconfirmed.confidence = 1.0f;
  unconfirmed.accumulateVoxels(voxels, 0.5f, 10, 2);
  EXPECT_FALSE(makeExtractor().extractObject(unconfirmed));

  // Low confidence.
  Track low_confidence = makeStaticTrack(voxels);
  low_confidence.confidence = 0.2f;
  EXPECT_FALSE(makeExtractor().extractObject(low_confidence));

  // Volume outside the range: the box is 1.0 x 0.5 x 0.5 = 0.25 m3.
  const Track track = makeStaticTrack(voxels);
  EXPECT_TRUE(makeExtractor(0.2f, 0.3f).extractObject(track));
  EXPECT_FALSE(makeExtractor(0.3f, 4.0f).extractObject(track));
  EXPECT_FALSE(makeExtractor(0.0f, 0.2f).extractObject(track));
}

TEST(AccumulatedObjectExtractor, DisconnectedOutliersDoNotInflateExtentOrVolume) {
  const GlobalIndexSet voxels{
      GlobalIndex(0, 0, 0), GlobalIndex(1, 0, 0), GlobalIndex(1, 1, 0), GlobalIndex(8, 8, 8)};
  const Track track = makeStaticTrack(voxels);
  EXPECT_FALSE(makeExtractor(0.0f, 1.0f).extractObject(track));

  AccumulatedObjectExtractor::Config config;
  config.only_largest_component = true;
  config.component_radius_m = 1.0f;
  config.min_object_volume = 0.0f;
  config.max_object_volume = 1.0f;
  AccumulatedObjectExtractor extractor(config);
  const auto object = extractor.extractObject(track);
  ASSERT_TRUE(object);
  EXPECT_EQ(object->mesh.numVertices(), 3u);
  EXPECT_TRUE(object->bounding_box.dimensions.isApprox(Point(1.0f, 1.0f, 0.5f)));
  for (size_t i = 0; i < object->mesh.numVertices(); ++i) {
    const Point world = object->mesh.pos(i) + object->bounding_box.world_P_center;
    EXPECT_GE(world.minCoeff(), 0.0f);
    EXPECT_LT(world.maxCoeff(), 1.0f);
  }
}

TEST(AccumulatedObjectExtractor, RejectsDynamicTracksWithValidStaticGeometry) {
  auto track = makeStaticTrack({GlobalIndex(0, 0, 0), GlobalIndex(1, 1, 1)});
  auto extractor = makeExtractor();
  ASSERT_TRUE(extractor.extractObject(track));
  track.is_dynamic = true;
  EXPECT_FALSE(extractor.extractObject(track));
}

TEST(AccumulatedObjectExtractor, CreatesFromYaml) {
  const auto node = YAML::Load(
      "{type: AccumulatedObjectExtractor, min_object_allocation_confidence: 0.3, "
      "max_object_volume: 20.0}");
  const auto extractor = config::createFromYaml<ObjectExtractor>(node);
  const auto* derived = dynamic_cast<AccumulatedObjectExtractor*>(extractor.get());
  ASSERT_TRUE(derived);
  EXPECT_FLOAT_EQ(derived->config.min_object_allocation_confidence, 0.3f);
  EXPECT_FLOAT_EQ(derived->config.max_object_volume, 20.0f);
}

}  // namespace khronos

namespace khronos {

TEST(AccumulatedObjectExtractor, WorkerRetainsEarlyGeometryWithoutImageHistory) {
  AccumulatedObjectExtractor::Config config;
  config.min_object_volume = 0;
  config.fit_point_bounds = true;
  config.geometry.representation = AccumulatedShape::Representation::kSamples;
  config.geometry.min_observations = 1;
  ObjectWorkerPool pool({}, std::make_unique<AccumulatedObjectExtractor>(config));
  Track track{};
  track.id = 1;
  track.confidence = 1;
  track.first_seen = 1;
  track.last_seen = 2;
  Tracks tracks{track};
  tracks.front().observations.emplace_back(1, 300, -1, "camera");
  auto early = makeDepthFrame(1, 0.5f);
  const std::weak_ptr<FrameData> observed = early;
  pool.update(early, tracks);
  early.reset();
  EXPECT_TRUE(observed.expired());

  auto later = makeDepthFrame(2, 1.0f);
  later->semantic_clusters.front().id = 301;
  later->object_image.setTo(301);
  tracks.front().observations.emplace_back(2, 301, -1, "camera");
  pool.update(later, tracks);
  later.reset();
  pool.submit(2, std::move(tracks.front()));
  pool.join();
  hydra::LayerUpdate update(2);
  pool.fill(update);
  ASSERT_EQ(update.updates.size(), 1u);
  const auto object =
      dynamic_cast<const KhronosObjectAttributes*>(update.updates.front().attributes.get());
  ASSERT_TRUE(object);
  ASSERT_GT(object->mesh.numVertices(), 0u);
  float lower = 1;
  float upper = 0;
  for (size_t i = 0; i < object->mesh.numVertices(); ++i) {
    const auto z = (object->mesh.pos(i) + object->bounding_box.world_P_center).z();
    lower = std::min(lower, z);
    upper = std::max(upper, z);
  }

  EXPECT_NEAR(lower, 0.5f, 1.0e-6f);
  EXPECT_NEAR(upper, 1.0f, 1.0e-6f);
}

TEST(AccumulatedObjectExtractor, SharedClusterPixelsAreDeduplicatedIndependentlyForEachTrack) {
  AccumulatedObjectExtractor::Config config;
  config.num_threads = 2;
  config.min_object_volume = 0;
  config.fit_point_bounds = true;
  config.geometry.representation = AccumulatedShape::Representation::kSamples;
  config.geometry.min_observations = 1;
  AccumulatedObjectExtractor extractor(config);
  auto frame = makeDepthFrame(1, 1);
  auto cluster = frame->semantic_clusters.front();
  cluster.id = 301;
  cluster.pixels.emplace_back(-1, 0);
  frame->semantic_clusters.push_back(std::move(cluster));
  Tracks tracks(2);
  for (auto& track : tracks) {
    track.confidence = 1;
    track.observations.emplace_back(1, 301, -1, "camera");
  }

  tracks.front().observations.emplace_back(1, 300, -1, "camera");
  extractor.update(frame, tracks);
  for (const auto& track : tracks) {
    const auto object = extractor.extractObject(track);
    ASSERT_TRUE(object);
    EXPECT_EQ(object->mesh.numVertices(), 2u);
    EXPECT_EQ(track.shape->pixelSupport(track.shape->confirmed()), 2u);
  }
}

TEST(AccumulatedObjectExtractor, ReusedBuffersFollowCurrentAssociationsAfterTrackRemoval) {
  AccumulatedObjectExtractor::Config config;
  config.num_threads = 2;
  config.geometry.min_observations = 1;
  AccumulatedObjectExtractor extractor(config);
  Tracks tracks(2);
  for (auto& track : tracks) {
    track.observations.emplace_back(1, 300, -1, "camera");
  }

  extractor.update(makeDepthFrame(1, 1), tracks);
  ASSERT_EQ(tracks.front().shape->confirmed().size(), 2u);
  tracks.front().observations.emplace_back(2, 300, -1, "camera");
  extractor.update(makeDepthFrame(2, 1), tracks);
  EXPECT_EQ(tracks.front().shape->pixelSupport(tracks.front().shape->confirmed()), 4u);
  EXPECT_EQ(tracks.back().shape->pixelSupport(tracks.back().shape->confirmed()), 2u);

  tracks.erase(tracks.begin());
  tracks.front().observations.emplace_back(3, 300, -1, "camera");
  extractor.update(makeDepthFrame(3, 1), tracks);
  EXPECT_EQ(tracks.front().shape->pixelSupport(tracks.front().shape->confirmed()), 4u);
}

TEST(AccumulatedObjectExtractor, TrimmedPointBoundsExcludeConfirmedOutliers) {
  Track track{};
  track.confidence = 1;
  track.first_seen = 1;
  track.last_seen = 3;
  AccumulatedShape::Config geometry;
  geometry.representation = AccumulatedShape::Representation::kSamples;
  track.shape.emplace(geometry);
  std::vector<std::pair<size_t, Point>> points;
  for (int x = 0; x < 5; ++x) {
    for (int y = 0; y < 5; ++y) {
      for (int z = 0; z < 5; ++z) {
        points.emplace_back(points.size(), Point(x * 0.1f, y * 0.1f, z * 0.1f));
      }
    }
  }

  points.emplace_back(points.size(), Point(5, 5, 5));
  for (TimeStamp stamp = 1; stamp <= 3; ++stamp) {
    track.shape->add({stamp, "camera"}, points);
  }

  AccumulatedObjectExtractor::Config config;
  config.min_object_volume = 0;
  config.max_object_volume = 1;
  config.fit_point_bounds = true;
  config.extent_trim_fraction = 0.025f;
  const auto object = AccumulatedObjectExtractor(config).extractObject(track);
  ASSERT_TRUE(object);
  EXPECT_TRUE(object->bounding_box.dimensions.isApprox(Point::Constant(0.4f)));
  EXPECT_GT(object->mesh.numVertices(), 100u);
  for (size_t i = 0; i < object->mesh.numVertices(); ++i) {
    const auto world = object->mesh.pos(i) + object->bounding_box.world_P_center;
    EXPECT_LE(world.maxCoeff(), 0.4f + 1.0e-6f);
  }
}

}  // namespace khronos

namespace khronos {

TEST(AccumulatedObjectExtractor, PointBoundsPreservePlanarGeometryWithValidThickness) {
  Track track{};
  track.confidence = 1;
  AccumulatedShape::Config geometry;
  geometry.representation = AccumulatedShape::Representation::kSamples;
  geometry.min_observations = 1;
  track.shape.emplace(geometry);
  track.shape->add({1, "a"}, {{0, Point(0, 0, 1)}, {1, Point(0.2f, 0.2f, 1)}});
  AccumulatedObjectExtractor::Config config;
  config.fit_point_bounds = true;
  config.min_object_volume = 0;
  const auto object = AccumulatedObjectExtractor(config).extractObject(track);
  ASSERT_TRUE(object);
  EXPECT_TRUE(object->bounding_box.isValid());
  EXPECT_NEAR(object->bounding_box.dimensions.z(), 0.025f, 1.0e-6f);
  for (size_t i = 0; i < object->mesh.numVertices(); ++i) {
    EXPECT_NEAR((object->mesh.pos(i) + object->bounding_box.world_P_center).z(), 1, 1.0e-6f);
  }
}

}  // namespace khronos

namespace khronos {

TEST(AccumulatedObjectExtractor, ProjectiveEvidenceRejectsFreeSpaceButPreservesOccludedPoints) {
  AccumulatedObjectExtractor::Config config;
  config.min_object_volume = 0;
  config.fit_point_bounds = true;
  config.geometry.representation = AccumulatedShape::Representation::kSamples;
  config.geometry.min_observations = 1;
  config.geometry.projective_consistency = true;
  config.geometry.min_consistency_confidence = 0.6f;
  AccumulatedObjectExtractor extractor(config);
  Track track{};
  track.confidence = 1;
  Tracks tracks{track};
  tracks.front().observations.emplace_back(1, 300, -1, "camera");
  extractor.update(makeDepthFrame(1, 0.5f), tracks);
  tracks.front().observations.emplace_back(2, 300, -1, "camera");
  extractor.update(makeDepthFrame(2, 1.0f), tracks);
  const auto visible = extractor.extractObject(tracks.front());
  ASSERT_TRUE(visible);
  ASSERT_GT(visible->mesh.numVertices(), 0u);
  for (size_t i = 0; i < visible->mesh.numVertices(); ++i) {
    EXPECT_NEAR((visible->mesh.pos(i) + visible->bounding_box.world_P_center).z(), 1, 1.0e-6f);
  }

  tracks.front().observations.emplace_back(3, 300, -1, "camera");
  extractor.update(makeDepthFrame(3, 0.25f), tracks);
  const auto occluded = extractor.extractObject(tracks.front());
  ASSERT_TRUE(occluded);
  bool retains_previous_surface = false;
  for (size_t i = 0; i < occluded->mesh.numVertices(); ++i) {
    const auto z = (occluded->mesh.pos(i) + occluded->bounding_box.world_P_center).z();
    retains_previous_surface = retains_previous_surface || std::abs(z - 1) < 1.0e-6f;
  }

  EXPECT_TRUE(retains_previous_surface);
}

}  // namespace khronos

namespace khronos {

TEST(AccumulatedObjectExtractor, WeightedExtentsRejectSparseOverlappingOutlierHistory) {
  Track track{};
  track.id = 1;
  track.confidence = 1;
  track.first_seen = 1;
  track.last_seen = 3;
  Track other = track;
  other.id = 2;
  AccumulatedShape::Config geometry;
  geometry.representation = AccumulatedShape::Representation::kSamples;
  geometry.max_points_per_voxel = 4;
  track.shape.emplace(geometry);
  other.shape.emplace(geometry);
  auto points = denseCubePoints(125);
  std::vector<std::pair<size_t, Point>> outliers;
  for (size_t i = 0; i < 20; ++i) {
    outliers.emplace_back(points.size(), Point(5, 5, 5));
    points.push_back(outliers.back());
  }

  for (TimeStamp stamp = 1; stamp <= 3; ++stamp) {
    track.shape->add({stamp, "camera"}, points);
    other.shape->add({stamp, "camera"}, outliers);
  }

  track.absorb(std::move(other));
  AccumulatedObjectExtractor::Config config;
  config.min_object_volume = 0;
  config.max_object_volume = 1;
  config.fit_point_bounds = true;
  config.extent_trim_fraction = 0.025f;
  config.weight_extents_by_observations = false;
  EXPECT_FALSE(AccumulatedObjectExtractor(config).extractObject(track));
  config.weight_extents_by_observations = true;
  const auto object = AccumulatedObjectExtractor(config).extractObject(track);
  ASSERT_TRUE(object);
  EXPECT_TRUE(object->bounding_box.dimensions.isApprox(Point::Constant(0.2f)));
  EXPECT_EQ(object->mesh.numVertices(), 32u);
}

}  // namespace khronos

namespace khronos {

TEST(AccumulatedObjectExtractor, ExtentPaddingPreservesRareNearbySurfacePoints) {
  Track track{};
  track.confidence = 1;
  AccumulatedShape::Config geometry;
  geometry.min_observations = 1;
  geometry.representation = AccumulatedShape::Representation::kSamples;
  geometry.max_points_per_voxel = 4;
  track.shape.emplace(geometry);
  auto points = denseCubePoints(10);
  points.emplace_back(points.size(), Point(0.25f, 0.01f, 0.01f));
  points.emplace_back(points.size(), Point(5, 5, 5));
  track.shape->add({1, "camera"}, points);
  AccumulatedObjectExtractor::Config config;
  config.min_object_volume = 0;
  config.max_object_volume = 1;
  config.fit_point_bounds = true;
  config.extent_trim_fraction = 0.025f;
  const auto object = AccumulatedObjectExtractor(config).extractObject(track);
  ASSERT_TRUE(object);
  EXPECT_NEAR(object->bounding_box.dimensions.x(), 0.24f, 1.0e-6f);
  bool boundary_present = false;
  for (size_t i = 0; i < object->mesh.numVertices(); ++i) {
    const auto world = object->mesh.pos(i) + object->bounding_box.world_P_center;
    boundary_present = boundary_present || std::abs(world.x() - 0.25f) < 1.0e-6f;
    EXPECT_LE(world.maxCoeff(), 0.25f + 1.0e-6f);
  }

  EXPECT_TRUE(boundary_present);
}

TEST(AccumulatedObjectExtractor, ComponentSupportPreservesSeparatedPartsAndRejectsSparseNoise) {
  Track track{};
  track.confidence = 1;
  AccumulatedShape::Config geometry;
  geometry.min_observations = 1;
  geometry.representation = AccumulatedShape::Representation::kSamples;
  geometry.max_points_per_voxel = 4;
  track.shape.emplace(geometry);
  std::vector<std::pair<size_t, Point>> points;
  for (size_t i = 0; i < 100; ++i) {
    points.emplace_back(points.size(), Point(0.01f, 0.01f, 0.01f));
    points.emplace_back(points.size(), Point(0.06f, 0.01f, 0.01f));
  }

  for (size_t i = 0; i < 40; ++i) {
    points.emplace_back(points.size(), Point(1.01f, 0.01f, 0.01f));
  }

  // The noise occupies more voxels than either real part, but has little support.
  for (size_t i = 0; i < 12; ++i) {
    points.emplace_back(points.size(), Point(3.01f + 0.05f * i, 0.01f, 0.01f));
  }

  track.shape->add({1, "camera"}, points);
  AccumulatedObjectExtractor::Config config;
  config.min_object_volume = 0;
  config.fit_point_bounds = true;
  config.component_radius_m = 0.05f;
  config.min_component_support_fraction = 0.1f;
  const auto object = AccumulatedObjectExtractor(config).extractObject(track);
  ASSERT_TRUE(object);
  ASSERT_GT(object->mesh.numVertices(), 0u);
  EXPECT_NEAR(object->bounding_box.dimensions.x(), 1.0f, 1.0e-6f);
  for (size_t i = 0; i < object->mesh.numVertices(); ++i) {
    const auto world = object->mesh.pos(i) + object->bounding_box.world_P_center;
    EXPECT_LT(world.x(), 1.02f);
  }
}

TEST(AccumulatedObjectExtractor, TrimmingPreservesRequestedVoxelBounds) {
  Track track{};
  track.confidence = 1;
  AccumulatedShape::Config geometry;
  geometry.min_observations = 1;
  geometry.representation = AccumulatedShape::Representation::kSamples;
  track.shape.emplace(geometry);
  auto points = denseCubePoints(10);
  points.emplace_back(points.size(), Point(5, 5, 5));
  track.shape->add({1, "camera"}, points);
  AccumulatedObjectExtractor::Config config;
  config.min_object_volume = 0;
  config.fit_point_bounds = false;
  config.extent_trim_fraction = 0.025f;
  const auto object = AccumulatedObjectExtractor(config).extractObject(track);
  ASSERT_TRUE(object);
  ASSERT_GT(object->mesh.numVertices(), 0u);
  EXPECT_TRUE(object->bounding_box.dimensions.isApprox(Point::Constant(0.25f)));
  EXPECT_TRUE(object->bounding_box.world_P_center.isApprox(Point::Constant(0.125f)));
  for (size_t i = 0; i < object->mesh.numVertices(); ++i) {
    const auto world = object->mesh.pos(i) + object->bounding_box.world_P_center;
    EXPECT_GE(world.minCoeff(), 0.01f - 1.0e-6f);
    EXPECT_LE(world.maxCoeff(), 0.21f + 1.0e-6f);
  }
}

}  // namespace khronos
