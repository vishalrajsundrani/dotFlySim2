# Follow Trajectory With Photos

Follow the timed inspection trajectory in `trajectory/trajectory.csv`, but stop
at every sample the planner marked `take_photo`, turn the aircraft to the
planner's photo heading, save a still image from the payload camera, and then
continue along the trajectory.

This project is derived from `follow_trajectory`. The trajectory parsing,
velocity control and tracking recorder are the same; the new parts are the
photo-stop state and the PPM writer.

| file | job |
|---|---|
| `src/main.cpp` | flight state machine, velocity controller, photo stops |
| `src/trajectory_parser.cpp` | reads/interpolates the CSV, including `take_photo` |
| `src/trajectory_recorder.cpp` | writes the tracking record CSV |
| `src/photo_writer.cpp` | writes `sensor_msgs/Image` frames as binary PPM |
| `compare_trajectory.py` | compares the recording with the reference |

## The trajectory and its photo markers

The CSV is the output of the Python planner. Its frame is local ENU around the
tower base centre (`x` east, `y` north, `z` up), and the world position is:

```text
world = (tower_east + x_m, tower_north + y_m, tower_up + z_m)
```

The default tower is `tower_1` at ENU **(60, 0, 0)**, from `worlds/powerline.sdf`.

Two extra columns drive this mission:

| column | meaning |
|---|---|
| `take_photo` | `1` on a photo-stop sample, `0` elsewhere |
| `photo_number` | planner's 1-based photo number |

The supplied trajectory has **3682 samples** and **79 photo stops**, numbered
1 to 79. The first is at `t = 0.25 s`, the last at `t = 359.97 s`.

`yaw_deg` is the heading the planner wants for that shot, in degrees from +x
towards +y (the same convention as ENU heading).

## Flight sequence

| step | what happens |
|---|---|
| `WAIT_FOR_DATA` | wait for telemetry, `position_fused`, height, `attitude` and the first camera frame |
| `GET_AUTHORITY` | `obtain_ctrl_authority`, wait 2 s |
| `TAKEOFF` | `takeoff`; no setpoints during the automatic climb |
| `CLIMB` | velocity setpoints up to 5 m |
| `CALIBRATE_YAW` | one short turn that measures which sign turns the nose counter-clockwise |
| `TRANSIT_TO_START` | fly to the first trajectory sample |
| `FOLLOW_TRAJECTORY` | fly the timed path |
| `PHOTO_STOP` | freeze the trajectory clock, hold the photo point, turn to `yaw_deg`, save a frame |
| `RETURN_HOME` | fly back to `(0, 0)` |
| `LAND` | settle, `land`, release authority, exit |

### How a photo stop works

When the trajectory clock reaches the next `take_photo` sample:

1. The trajectory clock stops. The reference position becomes that sample, so
   the aircraft holds the exact photo point.
2. The heading is driven to `yaw_deg` with a proportional yaw-rate command,
   using `/wrapper/psdk_ros2/attitude` as feedback.
3. Once horizontal error, vertical error and heading error have been inside
   tolerance for `photo_settle_time`, the mission waits for the **next** frame
   on `/wrapper/psdk_ros2/main_camera_stream` and writes it to
   `photos/photo_<number>.ppm`.
4. The trajectory clock moves one tick past the photo sample and following
   resumes.

A frame that arrived while the aircraft was still turning is deliberately
discarded; the saved picture is from after the aircraft settled.

If the camera does not produce a new frame within `photo_timeout`, that photo
is logged as skipped and the mission continues, so one camera hiccup cannot
strand the aircraft.

## Photos

Output directory:

```text
projects/follow_trajectory_photos/photos/
```

Naming:

```text
photo_001.ppm
photo_002.ppm
...
photo_079.ppm
```

The files are binary PPM (P6): an ASCII header followed by RGB bytes. Supported
input encodings are `rgb8`, `bgr8`, `rgba8`, `bgra8`, `mono8`, `8UC3` and
`8UC1`. Gazebo's payload cameras render `rgb8`; the other forms are accepted
because `main_camera_stream` can change geometry and encoding when the active
lens changes.

No camera service is called. The mission takes the picture from the same
`main_camera_stream` topic a payload application subscribes to. PPM is
uncompressed, so expect roughly 3 bytes per pixel per photo - about 2.7 MB at
1280x720, so several hundred MB for all 79.

## Camera requirement

`project.conf` asks for the payload camera:

```text
CAMERAS=payload
```

The launcher uses that to render a gimbal lens and enable the
`main_camera_out` bridge route, which publishes the simulated active lens as
`/wrapper/psdk_ros2/main_camera_stream`.

The mission waits for the first frame before taking off, so if the camera is
off it will sit in `WAIT_FOR_DATA` and periodically log:

```text
waiting for main_camera_stream -- enable the payload camera (CAMERAS=payload)
```

Select `payload` (or `all`) on walker's camera screen before starting the
project. Set `require_camera:=false` only if you want the trajectory to fly
without photos.

The heading needs `/wrapper/psdk_ros2/attitude`, which the bridge serves in
project-testing mode. Running the binary by hand against a bridge that is not
in that mode leaves the mission waiting with:

```text
waiting for attitude -- the project must be started from walker so the bridge serves it
```

### Heading, and which way is positive

The mission sets the aircraft's **heading**, not the gimbal's pitch. The CSV's
`gimbal_tilt_deg` column is parsed for completeness but is not commanded:
`gimbal_rotation` is a simulation-only command path and is disabled by default
in the bridge, so flying it here would make the mission behave differently on
hardware. The payload keeps whatever pitch the gimbal is already holding.

The direction of the yaw-rate axis is genuinely ambiguous. The trajectory's
`yaw_deg` is ENU (counter-clockwise from +x). The bridge may read axis 3 of
`flight_control_setpoint_ENUvelocity_yawrate` as DJI's clockwise-from-north
rate (`setpoint_yaw_frame=ned`, the default) or as an ENU rate
(`setpoint_yaw_frame=enu`), and both conventions exist in this repository's
documentation.

Rather than assume, `CALIBRATE_YAW` turns the aircraft once for 0.8 s at
10 °/s, compares the change in `/wrapper/psdk_ros2/attitude` with the command,
and stores the measured sign. Every later heading command - the photo aim and
the trajectory's yaw-rate feed-forward - is multiplied by that sign. The
measured value is logged:

```text
yaw-rate direction: +10.0 dps turned the nose -7.16 deg, so a positive axis is clockwise (DJI/NED); using sign -1
```

With `setpoint_yaw_frame=enu` the same burst turns the nose `+` degrees and the
mission logs `using sign +1` instead.

If the aircraft cannot turn (or is already against a limit) the measurement
falls back to the bridge's default and logs a warning; the photos still get
taken, but they may be aimed the long way round.

## Recording

The tracking record is written to:

```text
projects/follow_trajectory_photos/records/follow_trajectory_photos_record.csv
```

It has the same columns as `follow_trajectory`, plus three heading columns,
with photo hovers included as `phase=PHOTO` rows:

```text
ref_yaw_deg,actual_yaw_deg,cmd_yaw_rate_dps
```

`ref_yaw_deg` is `nan` in phases that do not hold a heading (climb, transit,
return), so `phase=PHOTO` rows with a small `ref_yaw_deg - actual_yaw_deg`
difference are the proof that each photo was aimed where the planner asked.
The final console log reports:

- trajectory reference duration and flight time used;
- RMS and maximum tracking error;
- number of photos saved and skipped;
- the photos directory and the recording path.

`compare_trajectory.py` reads this recording by default:

```bash
python3 compare_trajectory.py
```

## Parameters

```bash
ros2 run follow_trajectory_photos follow_trajectory_photos --ros-args \
  -p trajectory_csv:=/path/to/trajectory.csv \
  -p record_csv:=/path/to/record.csv \
  -p photos_directory:=/path/to/photos \
  -p tower_east:=60.0 \
  -p tower_north:=0.0
```

Photo-specific knobs:

| parameter | default | meaning |
|---|---:|---|
| `photo_position_tolerance` | 0.75 m | horizontal radius for "at the photo point" |
| `photo_altitude_tolerance` | 0.50 m | vertical tolerance |
| `photo_settle_time` | 0.8 s | time inside all tolerances before capturing |
| `yaw_tolerance_deg` | 2.0° | heading tolerance |
| `yaw_gain` | 2.0 | yaw-rate command per degree of heading error |
| `max_yaw_rate_dps` | 30°/s | yaw-rate clamp |
| `photo_timeout` | 15 s | per-photo timeout before skipping |
| `require_camera` | true | wait for a camera frame before takeoff |

Other useful knobs: `position_gain`, `vertical_gain`,
`max_horizontal_speed`, `max_vertical_speed`, `max_tracking_error`,
`arrival_radius`, `startup_altitude`, `return_altitude`.

## Run from walker

1. Use the `powerline` world.
2. Select the `payload` camera profile.
3. Press `p`, select `follow_trajectory_photos`, then `Enter` or `Shift+Enter`.

The mission takes about the 360 s trajectory plus one hover per photo stop, so
`project.conf` sets `TIMEOUT=2400`.
