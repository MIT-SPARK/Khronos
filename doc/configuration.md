# Configuring the Khronos Pipeline

## Configuring the Active Window

The active window does the following on every input frame:

- It updates a bounded TSDF and associated tracking information for the volumetric map
- It "detects" objects:
    - It parses the semantics of the input frame to detect semantic objects
    - It detects motion in the input frame
- It associates ("tracks") detected objects to putative object tracks
- It passes input frames to the object extractors to do any incremental processing

When tracks are archived (leave the active window), extractors finalize their attributes in the scene graph:

- For static objects, extractors build representative object shape geometry (e.g., a mesh)
- For dynamic objects, extractors build a trajectory of the object over time

### Object Tracking

#### Instance Forwarding

If you have an external tracker like `boxmot` enabled that is supplying stable instance IDs, you should configure the object tracker this way:

```yaml
active_window:
  tracker:
    type: ExternalTracker
    min_num_observations: 5
    accumulate_voxels: true
    voxel_size: 0.05
    min_voxel_hits: 3
  object_extractor: {type: AccumulatedObjectExtractor, min_object_volume: 0.001}
```

To use incremental object extractors like the `AccumulatedObjectExtractor`, you need to turn on `accumulate_voxels: true` for the external tracker (like the example shows)

### Object geometry extraction

#### Static Object Meshes

To build individual meshes for static objects, configure the `object_extractor` for the active window to be `MeshObjectExtractor`:

```yaml
active_window:
  object_extractor:
    type: MeshObjectExtractor
    object_reconstruction_resolution: 0.02
    min_object_reconstruction_observations: 3
    only_extract_reconstructed_objects: true
```

This is the original Khronos object shape extraction method.
Positive values for the resolution will selected a fixed voxel size in meters, negative values will adaptive select a voxel size based on the estimated object extents.

#### Dynamic Object Trajectories

To add geometry and trajectories for dynamic tracks, turn on a dynamic object extractor:
```yaml
active_window:
  dynamic_object_extractor: {type: DynamicTrajectoryExtractor, min_dynamic_displacement: 0.2}
```

The extractor accumulates centroids and dimensions from associated dynamic clusters on every input frame.
