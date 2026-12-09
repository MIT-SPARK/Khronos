# Configuring the Khronos Active Window

## Dynamic object trajectories

To add geometry and trajectories for dynamic tracks, turn on a dynamic object extractor:
```yaml
active_window:
  dynamic_object_extractor: {type: DynamicTrajectoryExtractor, min_dynamic_displacement: 0.2}
```

The extractor accumulates centroids and dimensions from associated dynamic clusters on every input frame.
