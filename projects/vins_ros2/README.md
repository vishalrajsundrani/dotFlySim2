# vins_ros2

A self-contained ROS 2 package around the VINS-Fusion stereo-inertial
estimator. The original ROS 1 folder `VINS-Fusion-m4e-biasrope/` was used only
as the copy source: every algorithm, factor, initialization, feature-tracker
and camera-model source needed at build or run time is vendored under
`projects/vins_ros2/vins_core/` and compiled as one `ament_cmake` package.
Nothing in this package reads, builds or links against
`VINS-Fusion-m4e-biasrope/`, so the upstream folder can be moved or deleted
without affecting `vins_ros2`. Its only remaining role is documentation: see
the copy map in [Updating from the upstream ROS 1 VINS
repository](#updating-from-the-upstream-ros-1-vins-repository).

## Layout

| Path | Purpose |
| --- | --- |
| `src/vins_node.cpp` | ROS 2 node entry point (replaces `rosNodeTest.cpp`): wrapper-topic subscriptions, 3 ms stereo sync, `rclcpp::spin`, restart/switch topics |
| `vins_core/vins_estimator/src/` | Vendored VINS estimator, factors, initialization, feature tracker and utility code |
| `vins_core/camera_models/` | Vendored `camodocal` camera-model library (only the sources needed by the feature tracker are compiled) |
| `vins_core/ros2_compat/ros/` | ROS 1 logging/assert shim (`ROS_INFO`, `ROS_WARN`, `ROS_ASSERT`, throttled variants, ...) so the core compiles without `roscpp` |
| `config/vins_sim.yaml` | Estimator config and wrapper topic names |
| `config/cam_sim.yaml` | Pinhole intrinsics for the 704x704 forward stereo pair |
| `launch/vins_ros2.launch.py` | Launch file that runs `vins_node` with `config/vins_sim.yaml` |

## Build and run

Inside the ROS 2 environment (the repository's container uses Jazzy; the
package also builds on the host's newer ROS 2 distros):

```bash
colcon build --packages-select vins_ros2
source install/setup.bash

# Either run directly (config argument or parameter):
ros2 run vins_ros2 vins_node --ros-args \
  -p config_file:=$(ros2 pkg prefix vins_ros2)/share/vins_ros2/config/vins_sim.yaml

# Or via launch:
ros2 launch vins_ros2 vins_ros2.launch.py
```

The wrapper must be streaming the drone IMU and the forward stereo pair. The
stereo streams appear after the perception camera setup / `start_perception`
selects the forward pair (the wrapper publishes them Best Effort with depth 1;
the node subscribes Best Effort).

## Where wrapper topics are wired in

1. **`config/vins_sim.yaml`** is the main wiring point:

   ```yaml
   imu_topic:   "/wrapper/psdk_ros2/imu"
   image0_topic: "/wrapper/psdk_ros2/perception_stereo_left_stream"
   image1_topic: "/wrapper/psdk_ros2/perception_stereo_right_stream"
   ```

   These replace the upstream Gazebo test topic `/drone/imu_gzavg50`; the
   stereo topic names were already the wrapper topics in the tuned config.
2. **`src/vins_node.cpp`** reads `IMU_TOPIC`, `IMAGE0_TOPIC` and `IMAGE1_TOPIC`
   after `readParameters()` and creates the ROS 2 subscriptions:
   - `/wrapper/psdk_ros2/imu` — `sensor_msgs/msg/Imu` (`linear_acceleration`
     and `angular_velocity`; orientation is ignored by VINS)
   - `/wrapper/psdk_ros2/perception_stereo_left_stream` and
     `/wrapper/psdk_ros2/perception_stereo_right_stream` —
     `sensor_msgs/msg/Image`, converted to `mono8` with `cv_bridge` and paired
     with a 3 ms timestamp tolerance

   The node also accepts parameter overrides without editing YAML:

   ```bash
   ros2 run vins_ros2 vins_node --ros-args \
     -p config_file:=/path/to/vins_sim.yaml \
     -p imu_topic:=/wrapper/psdk_ros2/imu \
     -p left_image_topic:=/wrapper/psdk_ros2/perception_stereo_left_stream \
     -p right_image_topic:=/wrapper/psdk_ros2/perception_stereo_right_stream
   ```

   Both subscriptions use Best Effort/volatile QoS, which matches the wrapper's
   Reliable IMU publisher and Best Effort image publishers. The node does not
   subscribe to any Gazebo topic.

## Estimated position output

The estimator publishes ROS 2 `nav_msgs/msg/Odometry` messages:

- **`/vins_estimator/odometry`** — the primary estimated position (optimized
  sliding-window pose at the latest keyframe/image). Read the position from
  `pose.pose.position` (x, y, z) and orientation from `pose.pose.orientation`;
  linear velocity is in `twist.twist.linear`. `header.frame_id` is `world`.
- **`/vins_estimator/imu_propagate`** — high-rate IMU-propagated pose between
  optimizations, same `nav_msgs/msg/Odometry` layout. Useful for control loops
  that need a fresh pose at IMU rate.

Additional outputs from the same layer: `/vins_estimator/path`,
`/vins_estimator/camera_pose`, `/vins_estimator/point_cloud`,
`/vins_estimator/margin_cloud`, `/vins_estimator/key_poses`,
`/vins_estimator/camera_pose_visual`, `/vins_estimator/keyframe_pose`,
`/vins_estimator/keyframe_point`, `/vins_estimator/extrinsic`,
`/vins_estimator/image_track`, and TF `world -> body` / `body -> camera`.

Note: VINS's `world` frame is its own initialization-relative local frame
(gravity-aligned via the first IMU samples), **not** automatically PX4/wrapper
ENU or the wrapper's local-position frame. If you feed this into PX4 or a
mission controller, apply the appropriate frame/offset transform.

## Logging

The vendored VINS core still contains its upstream `ROS_INFO`/`ROS_WARN`
calls. They are routed through the ROS 1 compatibility shim
(`vins_core/ros2_compat/ros/ros.h`), which writes leveled lines such as
`[vins_ros2][WARN] ...` to stderr. `ROS_DEBUG` is a no-op, so debug-only
upstream traces never reach the console.

Logging is deliberately limited to milestones and faults so it cannot flood or
stall the estimator:

- **Startup (INFO):** config path, mode (`stereo`, `imu`, `num_of_cam`,
  `multiple_thread`), input topics, camera calibration files, extrinsics,
  gravity vector, output path, and the advertised position-output topics.
- **Runtime milestones (INFO):** first IMU sample, first image / first
  synchronized stereo pair, first IMU pose initialization, extrinsic calibration
  success, and `Initialization finish!`.
- **Configuration errors (ERROR/FATAL):** missing or unreadable config, empty
  topic names, invalid `num_of_cam`/image dimensions, missing calibration files,
  and an unwritable output directory. Fatal configuration errors terminate the
  node with a non-zero exit code instead of continuing with bad state.
- **Rate-limited warnings:** waiting for IMU, not enough features/parallax,
  insufficient IMU excitation, large bias or orientation jumps, numerical
  instability, PnP/marginalization failures, and stereo image-queue backlog are
  reported with `*_THROTTLE(2-5 s)`, never on every message.
- **Suppressed:** per-frame pose/`td`/solver-time prints, per-feature
  triangulation dumps, and similar high-rate diagnostics are `ROS_DEBUG` (no-op)
  or removed.

The shim provides `ROS_INFO_THROTTLE`, `ROS_WARN_THROTTLE`,
`ROS_ERROR_THROTTLE` and `ROS_DEBUG_THROTTLE` alongside the unthrottled macros.
Any new diagnostic added to a per-image, per-IMU or solver-inner-loop path
should use the throttled form.

## Updating from the upstream ROS 1 VINS repository

The vendored files under `vins_core/` are copies of
`VINS-Fusion-m4e-biasrope/` with only the adaptations listed below. When the
upstream ROS 1 repo gets estimator/factor/tracker changes, re-copy the changed
files and re-apply the minimal adaptations.

### Files copied from upstream

From `VINS-Fusion-m4e-biasrope/vins_estimator/src/` into
`projects/vins_ros2/vins_core/vins_estimator/src/`:

- `estimator/estimator.{h,cpp}`
- `estimator/feature_manager.{h,cpp}`
- `estimator/parameters.{h,cpp}`
- `factor/*` (all `.h`/`.cpp` present there, including
  `pose_local_parameterization.{h,cpp}`)
- `initial/*`
- `featureTracker/feature_tracker.{h,cpp}`
- `utility/utility.{h,cpp}`, `utility/tic_toc.h`
- (do **not** copy `utility/visualization.*` or
  `utility/CameraPoseVisualization.*`; those are ROS 2 replacements maintained
  in this package)

From `VINS-Fusion-m4e-biasrope/camera_models/` into
`projects/vins_ros2/vins_core/camera_models/`:

- `include/camodocal/camera_models/*`
- `src/camera_models/*` (the CMake target builds `Camera.cc`,
  `CameraFactory.cc`, `CataCamera.cc`, `CostFunctionFactory.cc`,
  `EquidistantCamera.cc`, `PinholeCamera.cc`, `PinholeFullCamera.cc`,
  `ScaramuzzaCamera.cc`)
- `src/gpl/gpl.cc`
- `include/camodocal/gpl/gpl.h`

Do **not** copy `camera_models/src/calib/*`, `src/chessboard/*`,
`src/sparse_graph/*`, `src/gpl/EigenQuaternionParameterization.*`,
`src/intrinsic_calib.cc`, or the ROS 1 `CMakeLists.txt`; those are calibration
tools and not compiled here (the old `LocalParameterization`-based
`EigenQuaternionParameterization` is incompatible with Ceres 2.2).

Config files come from:

- `VINS-Fusion-m4e-biasrope/config/m4e_sim/vins_sim_gzcal_kfpar20.yaml`
  -> `projects/vins_ros2/config/vins_sim.yaml` (then re-apply wrapper topics
  and the writable `output_path` below)
- `VINS-Fusion-m4e-biasrope/config/m4e_sim/cam_sim.yaml`
  -> `projects/vins_ros2/config/cam_sim.yaml`

A convenience copy for all core files (never overwriting the ROS 2-specific
files) from the repository root:

```bash
SRC=VINS-Fusion-m4e-biasrope
DST=projects/vins_ros2/vins_core

# estimator, factor, initial, featureTracker, utility (excluding replaced files)
for d in estimator factor initial featureTracker; do
  cp -a "$SRC/vins_estimator/src/$d/." "$DST/vins_estimator/src/$d/"
done
cp -a "$SRC/vins_estimator/src/utility/utility."* "$DST/vins_estimator/src/utility/"
cp -a "$SRC/vins_estimator/src/utility/tic_toc.h" "$DST/vins_estimator/src/utility/"

# camera models
cp -a "$SRC/camera_models/include/." "$DST/camera_models/include/"
cp -a "$SRC/camera_models/src/camera_models/." "$DST/camera_models/src/camera_models/"
cp -a "$SRC/camera_models/src/gpl/gpl.cc" "$DST/camera_models/src/gpl/gpl.cc"
```

Then re-apply the adaptations below to the re-copied files.

### Minimal adaptations to re-apply after an upstream copy

1. **`estimator/estimator.h`** — remove the ROS 1 message headers
   `#include <std_msgs/Header.h>` and `#include <std_msgs/Float32.h>` (not
   used by the ROS 2 build; `visualization.h` supplies the ROS 2 header type
   to `estimator.cpp`).
2. **`estimator/estimator.cpp`** — in `processMeasurements()` replace ROS 1
   header creation:

   ```cpp
   std_msgs::Header header;
   header.frame_id = "world";
   header.stamp = ros::Time(feature.first);
   ```

   with:

   ```cpp
   std_msgs::msg::Header header;
   header.frame_id = "world";
   header.stamp = vins_ros2::toRosTime(feature.first);
   ```

   and replace the two `ceres::LocalParameterization` declarations in
   `optimization()` with `ceres::Manifold`.
3. **`estimator/parameters.cpp`** — remove the unused ROS 1
   `readParam(ros::NodeHandle&, ...)` template; make the missing-config check
   throw instead of `ROS_BREAK()`; create `OUTPUT_FOLDER` with
   `std::filesystem::create_directories` before opening `vio.csv` (and include
   `<filesystem>` / `<stdexcept>`).
4. **`factor/pose_local_parameterization.{h,cpp}`** — port
   `PoseLocalParameterization` from the removed Ceres `LocalParameterization`
   API to `ceres::Manifold` (`AmbientSize` 7, `TangentSize` 6, `Plus`,
   `PlusJacobian`, `Minus`, `MinusJacobian`). `Plus` keeps the upstream
   `[p(3), q_xyzw(4)]` Eigen-order quaternion update; `Minus`/`MinusJacobian`
   implement the inverse and its derivative for Ceres 2.2.
5. **`initial/initial_sfm.cpp`** — replace
   `ceres::LocalParameterization*` / `new ceres::QuaternionParameterization()`
   with `ceres::Manifold*` / `new ceres::QuaternionManifold()`.
6. **`featureTracker/feature_tracker.cpp`** — replace the removed OpenCV
   macro `CV_GRAY2RGB` with `cv::COLOR_GRAY2RGB` in `drawTrack()`.
7. **`config/vins_sim.yaml`** — set the wrapper topics
   (`/wrapper/psdk_ros2/imu`, stereo streams), and keep `output_path` on a
   writable path (currently `/tmp/vins_ros2_output/`).
8. **Logging (all re-copied files)** — re-apply the logging policy described in
   [Logging](#logging). In particular, re-copied estimator/tracker/factor code
   reintroduces per-frame `printf`/`std::cout` (for example `process time`,
   `td`, triangulation dumps, `summing up costs`) and unguarded `ROS_INFO`
   diagnostics; replace those with `ROS_DEBUG` or the throttled macros, and keep
   the startup/error messages in `parameters.cpp` and `estimator.cpp`.

The ROS 1 logging/assert calls (`ROS_INFO`, `ROS_WARN`, `ROS_ASSERT`, ...) in
the core are handled by `vins_core/ros2_compat/ros/ros.h`; no per-file edit is
needed for those macros themselves, but the *choice* of macro/severity and the
throttling is part of the adaptation above. The ROS 1-facing files that are
replaced rather than copied are:

- `vins_estimator/src/rosNodeTest.cpp` -> `src/vins_node.cpp`
- `vins_estimator/src/utility/visualization.{h,cpp}` -> ROS 2 publishers in the
  same path
- `vins_estimator/src/utility/CameraPoseVisualization.{h,cpp}` -> ROS 2
  marker publisher in the same path
- catkin `CMakeLists.txt`/`package.xml` -> `ament_cmake` package metadata in
  `projects/vins_ros2/`
