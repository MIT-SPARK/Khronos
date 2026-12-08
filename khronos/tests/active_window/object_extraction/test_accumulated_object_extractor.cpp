#include <config_utilities/parsing/yaml.h>
#include <gtest/gtest.h>
#include <hydra/input/camera.h>
#include <khronos/active_window/object_extraction/accumulated_object_extractor.h>
#include <spatial_hash/grid.h>

namespace khronos {
namespace {

// Static track whose voxels (at 0.5 m) are all confirmed after two hits.
Track makeStaticTrack(const GlobalIndexSet& voxels) {
  Track track;
  track.id = 3;
  track.confidence = 1.0f;
  track.first_seen = 10;
  track.last_seen = 20;
  track.semantics = SemanticClusterInfo(7);
  track.accumulateVoxels(voxels, 0.5f, 10, 2);
  track.accumulateVoxels(voxels, 0.5f, 20, 2);
  return track;
}

AccumulatedObjectExtractor makeExtractor(float min_volume = 0.0f, float max_volume = 4.0f) {
  AccumulatedObjectExtractor::Config config;
  config.min_object_volume = min_volume;
  config.max_object_volume = max_volume;
  return AccumulatedObjectExtractor(config);
}

}  // namespace

TEST(AccumulatedObjectExtractor, CopiesConfirmedVoxelsAsPoints) {
  const GlobalIndexSet voxels{GlobalIndex(0, 0, 0), GlobalIndex(1, 0, 0), GlobalIndex(1, 1, 0)};
  Track track = makeStaticTrack(voxels);
  // A voxel hit once is not confirmed and must not be extracted.
  track.accumulateVoxels({GlobalIndex(5, 5, 5)}, 0.5f, 20, 2);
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

TEST(AccumulatedObjectExtractor, PreparationDoesNotRetainFrameHistory) {
  auto extractor = makeExtractor();
  const auto track = makeStaticTrack({GlobalIndex(0, 0, 0), GlobalIndex(1, 0, 0)});
  auto frame = std::make_shared<FrameData>(InputData(nullptr));
  const std::weak_ptr<FrameData> observed = frame;
  extractor.update(frame, {track});
  auto job = extractor.prepare();
  frame.reset();
  EXPECT_TRUE(observed.expired());
  const auto object = job(track);
  ASSERT_TRUE(object);
  EXPECT_EQ(object->mesh.numVertices(), 2u);
}

}  // namespace khronos
