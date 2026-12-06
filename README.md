# Khronos

![Khronos](https://github.com/MIT-SPARK/Khronos/assets/36043993/a3f63175-48cc-4ef2-a810-19e4e5cd360c)

Khronos is a unified approach that can reason about short-term dynamics and long-term changes when performing online metric-semantic simultaneous mapping and localization (SLAM) in dynamic environments. A few instances from Khronos’ spatio-temporal map, representing the scene state at all times, are shown above. Short-term dynamics (left) are shown in magenta and compared against observed human actions over the corresponding time interval. Both humans and inanimate objects (the cart) are detected. Long-term changes (right) are shown for three time instances of the same scene. The earliest instance is at time 0:20 (top right). While the robot is moving through the hallways, a chair is removed and a red cooler is placed on top of the table; these changes are detected as the robot revisits and closes the loop at time 1:52 (bottom right). Lastly, the cooler is removed again, which is detected by the robot at time 3:35.

> This project was supported by Amazon, the ARL DCIST program, the ONR RAPID program, and the Swiss National Science Foundation (SNSF) grant No. 214489.

# Table of Contents
**Credits**
* [Paper](#Paper)
* [Video](#Video)

**Setup**
* [Installation](#setup)
* [Dataset](#download-datasets)

**Examples**
* [Run Khronos](#run-khronos)
* [Run Khronos on real Data](#run-khronos-on-real-data)
* [Open-Set Segmentation](#open-set-segmentation)
* [Supplied instance identities](#supplied-instance-identities)
* [Visualize 4D Map](#visualize-4d-map)
* [Evaluation](#evaluation)

**Contributing**
* [Contributing](#contributing)


# News
* [10/2025] We've released the **ROS2** version of Khronos!
* [07/2025] We've released several new updates, including **Open-set** datasets and real-time setups!
* [07/2024] Khronos won the **Outstanding Systems Paper Award** at RSS in Delft!

# Paper

If you use this code in your work, please cite the following paper:

Lukas Schmid, Marcus Abate, Yun Chang, and Luca Carlone, "**Khronos: A Unified Approach for Spatio-Temporal Metric-Semantic SLAM in Dynamic Environments**", in *Robotics: Science and Systems (RSS)*, Delft, the Netherlands, July, 2024. [ [RSS](https://www.roboticsproceedings.org/rss20/p081.html) | [ArXiv](https://arxiv.org/abs/2402.13817) | [Video](https://www.youtube.com/watch?v=YsH6YIL5_kc) ]

```bibtex
@inproceedings{Schmid-RSS24-Khronos,
title     = {Khronos: A Unified Approach for Spatio-Temporal Metric-Semantic SLAM in Dynamic Environments},
author    = {Lukas Schmid and Marcus Abate and Yun Chang and Luca Carlone},
booktitle = {Proc. of Robotics: Science and Systems (RSS)},
year      = {2024},
month     = {July},
address   = {Delft, Netherlands},
doi       = {10.15607/RSS.2024.XX.081}
}
```

# Video
An overview of Khronos is available on [YouTube](https://www.youtube.com/watch?v=YsH6YIL5_kc):

[<img src=https://github.com/MIT-SPARK/Khronos/assets/36043993/279fe8e8-60d9-44ee-af34-1947d4a1aeb0 alt="Khronos Youtube Video">](https://www.youtube.com/watch?v=YsH6YIL5_kc)

# Setup

> :warning: **Warning** <br>
> The ROS2 version of Khronos is in active development and is unstable and may not fully be feature-complete.

Khronos has been tested on Ubuntu 24.04 & ROS2 Jazzy. It **should** build on newer distributions. It **will not** build on older ROS2 distributions than Iron.

## Installation
Setup a ROS2 workspace:
```bash
sudo apt install python3-vcstool python3-tk
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
```

Install system dependencies:
```bash
sudo apt install ros-$ROS_DISTRO-gtsam libspdlog-dev nlohmann-json3-dev
```

Get Khronos and all source dependencies:
```bash
cd ~/ros2_ws/src
git clone git@github.com:MIT-SPARK/Khronos.git khronos
# Use `https.rosinstall` if you do not have ssh key setup with github.com.
vcs import . < khronos/install/ssh.rosinstall
```

Build:
```bash
cd ~/ros2_ws
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
```

## Semantic Inference (Optional)

By default, Khronos will use ground-truth semantic labels for simulated datasets or pre-recorded segmentation topics for real datasets. To run Khronos with `semantic_inference` for closed-set or open-set online segmentation, use [semantic_inference](https://github.com/MIT-SPARK/semantic_inference), which is included in the rosinstall files. Follow the instructions in the [README](https://github.com/MIT-SPARK/semantic_inference/blob/main/README.md) to build the package without TensorRT if necessary. Note that if you do not have TensorRT, you can only use open-set segmentation.

Make sure to source the virtual environment for `semantic_inference` before running Khronos with the open-set segmentation.

Note that the first time you run `semantic_inference`, it will download the pre-trained model weights. This may take a while.

## Download datasets

Download the simulated datsets used in our paper [here](https://drive.google.com/drive/folders/1KOcX-jP2bTip_Sm48dvEd9KjxJZjJ6po?usp=drive_link) under `tesse_cd`. For the real dataset, download the mezzanine rosbag (with pre-recorded semantic labels) under `khronos_real`.

The `tesse_cd_office` dataset is the longer of the two simulated datasets and contains the most changes and dynamic objects.

**Note:** ROS2 bags are directories, not single files. The downloaded datasets should be extracted to their respective directories.

# Examples
## Run Khronos

Open [uhumans2_khronos.launch.yaml](khronos_ros/launch/uhumans2_khronos.launch.yaml) and modify the bag path to the `tesse_cd` office rosbag directory.

Run the following in commandline:

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch khronos_ros uhumans2_khronos.launch.yaml
```

RVIZ will launch automatically for real-time visualization. You should see the method build an incremental background mesh, detect and segment static and dynamic objects, and generate object nodes. Output will look like this:

<!-- <img src="https://github.com/MIT-SPARK/Khronos/assets/32229998/01c265ac-c2ab-42e7-8a6a-2f9df84fc85b" alt="Khronos Beginning" width="500"/> -->

<img src="https://raw.githubusercontent.com/MIT-SPARK/Khronos/refs/heads/docs/base/docs/khronos_sim.gif" alt = "Khronos Beginning" width="500">

Use the right side panel of rviz to toggle different visualization options to see each component of the method, including inpus, object/motion detection, factor graph, scene graph, and backend visuals. Most of these are disabled by default.

At the end of rosbag playback, Khronos will have a fully completed scene reconstruction with objects, dynamics, and changes:

<img src="https://github.com/MIT-SPARK/Khronos/assets/32229998/66aeae1e-bc96-42b7-bcc2-a94f268d4acd" alt="Khronos End" width="500">

After the rosbag has completed playback and the method is finished, call the following service to guarantee that output is saved before termination:
```bash
ros2 service call /khronos_node/experiment/finish_mapping_and_save std_srvs/srv/Empty
```

You can now terminate Khronos.

To run Khronos with the apartment dataset, change the `dataset` from `tesse_cd_office` to `tesse_cd_apartment` and change the rosbag path accordingly. You can then run the launch file as before.

## Run Khronos on Real Data

Download the mezzanine rosbag [here](https://drive.google.com/drive/folders/1Qja6KVHCfT6PaYcj2NcQy4o3LJxXc8Kc?usp=drive_link).

To run Khronos on real data, use the `jackal_khronos.launch.yaml` file. To use pre-recorded semantic labels, set `use_prerecorded_semantics` to `true`:

```bash
ros2 launch khronos_ros jackal_khronos.launch.yaml bag_path:=PATH_TO_BAG_DIR use_prerecorded_semantics:=true
```

**Note:** The ROS2 version uses `ianvs` for bag playback. Kimera-VIO is not yet ported to ROS2, so odometry transforms are published from recorded odometry messages via the `odom_to_tf.py` node.

Your ouptut will look something like this:

<img src="https://raw.githubusercontent.com/MIT-SPARK/Khronos/refs/heads/docs/base/docs/khronos_real.gif" alt="Khronos on Real Data" width="500">

## Open-Set Segmentation

To run Khronos with semantic_inference, change the `use_gt_semantics` parameter in the launch file from `true` to `false`. Set `use_openset_semantics` to `true` for open-set segmentation.

For example:
```bash
ros2 launch khronos_ros uhumans2_khronos.launch.yaml use_gt_semantics:=false use_openset_semantics:=true
```

## Supplied instance identities

For annotations or an external tracker that supplies stable instance IDs, use `ExternalTracker` to retain those identities across observations.
Enable voxel accumulation when using `AccumulatedObjectExtractor`:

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

Set the volume limit for the smallest objects of interest and the voxel confirmation threshold for the input frame rate.
`AccumulatedObjectExtractor` can suppress disconnected depth or mask outliers with `only_largest_component: true` and `component_radius_m: 0.2`.
The filter applies to both the stored points and their bounding box before testing object volume.

## Visualize 4D map

To visualize the spatio-temporal map of the scene after running Khronos, run the following in commandline:

```bash
ros2 launch khronos_ros 4d_visualizer.launch.yaml
```

The visualizer will load the map located (by default) in [output/tmp](output/tmp/). If you save the map elsewhere, be sure to modify the path in [4d_visualizer.launch.yaml](khronos_ros/launch/4d_visualizer.launch.yaml).

<!-- <img src="https://github.com/MIT-SPARK/Khronos/assets/32229998/d8072aab-a874-483f-aada-24607eb620be" alt="Khronos 4D Map" width="700"> -->

<img src="https://raw.githubusercontent.com/MIT-SPARK/Khronos/refs/heads/docs/base/docs/khronos_4d.gif" alt="Khronos 4D Map" width="700">

You can play forward or backward, and see Khronos' estimate of the state of the scene at each timestamp, with current or future knowledge. As an example, fix the query time to 0 and play forward on robot time mode to see how Khronos' understanding of the initial state of the scene evolves over time.

## Evaluation

For more information on how to perform evaluation, see [this readme](khronos_eval/README.md).

## Configuration

For more information on how to set up various features of khronos, see [this readme](doc/configuration.md).

# Contributing
This is an open-source project and pull requests for features and fixes are very welcome! We follow the [Feature-Branch-Workflow](https://www.atlassian.com/git/tutorials/comparing-workflows/feature-branch-workflow) and the [google C++ style guide](https://google.github.io/styleguide/cppguide.html). To adhere to this, please setup the auto formatter and linter for khronos as follows:
```bash
cd ~/ros2_ws/src/khronos
pip install pre-commit
pre-commit install
```

GitHub Actions runs pre-commit on pull requests and pushes to `main` and `dcist`.
Pull requests targeting `dcist` and pushes to `dcist` also build all Khronos
packages on ROS2 Jazzy and run the `khronos` and `khronos_ros` tests. CI imports
source dependencies from [.ci_install/dcist.yaml](.ci_install/dcist.yaml), using
Hydra's `develop` branch and its development dependencies, with TensorRT disabled.

## Logging

Khronos modules inherit Hydra's `default_verbosity` unless their `verbosity`
is set. Use `log_name` to choose the component label and `log_prefix` and
`log_suffix` for its delimiters. The delimiters default to `[` and `] `.
Labels are hidden by default. Set `show_log_prefix: true` in a module's config to
include its label; an empty `log_name` also hides it.

Diagnostic output uses spdlog through Hydra. Set `log_level` to a textual
severity such as `info` or `warning`; set `default_verbosity` for inherited
module diagnostics. The Khronos node optionally forwards to ROS with
`forward_logs_to_ros: true`. These replace the old glog-specific controls.

Use level 1 for lifecycle messages and summaries, level 2 for per-update
output, and level 3 for normal diagnostic details. Reserve level 4 for very
detailed traces and level 5 for data dumps or test diagnostics. Level 0 remains
available for essential messages.
