# Follow Trajectory

Follow the timed inspection trajectory in `trajectory/trajectory.csv` using
velocity setpoints, then return home and land.

This project is based on `hello_tower` but replaces the hand-written circle
with a CSV-driven path. It has three C++ translation units:

| file | job |
|---|---|
| `src/main.cpp` | the flight state machine and velocity controller |
| `src/trajectory_parser.cpp` | reads the CSV and interpolates by time |
| `src/trajectory_recorder.cpp` | writes the tracking record CSV |
| `compare_trajectory.py` | compares the recording with the reference, numbers and graphs |

## The trajectory CSV

The file is the planner output. The frame is **local ENU around the tower base
centre**:

```text
+x = east (along the line)
+y = north (across the line)
+z = up
yaw = degrees from +x towards +y
```

Columns used by the parser:

| column | meaning |
|---|---|
| `t_s` | trajectory time, seconds |
| `x_m`, `y_m`, `z_m` | position, metres |
| `vx_mps`, `vy_mps`, `vz_mps` | velocity feed-forward |
| `yaw_deg` | heading |
| `yaw_rate_dps` | yaw-rate feed-forward, **degrees/s** |

The world position is `(tower_east + x_m, tower_north + y_m, tower_up + z_m)`.
The defaults use `tower_1` at ENU **(60, 0, 0)**, from `worlds/powerline.sdf`.

The full CSV is 3682 samples, 360.218 s long, starting at local
`(0, 14.5, 2.0)` and ending at `(-12.62, -12.10, 7.86)`.

## Control

Each 20 Hz tick the reference is sampled by time, then:

```text
v_cmd = v_ref + Kp * (p_ref - p_actual)
```

The command is sent on
`/wrapper/psdk_ros2/flight_control_setpoint_ENUvelocity_yawrate` as
`[v_east, v_north, v_up, yaw_rate_deg]`.

The measured position comes from
`/wrapper/psdk_ros2/position_fused`. That is PX4's fused local position,
computed from Gazebo physics in this simulator; it is NED in the message and is
converted to ENU before use (`east = y`, `north = x`, `up = -z`).

If the aircraft falls more than `max_tracking_error` behind the reference, the
trajectory clock advances at half speed until it catches up, instead of letting
the reference run away.

## Recording

The recorder writes one row per tick from the end of takeoff to the start of
landing:

```text
wall_time_s, mission_time_s, follow_elapsed_s, phase,
ref_t_s, ref_east_m, ref_north_m, ref_up_m,
actual_east_m, actual_north_m, actual_up_m,
error_east_m, error_north_m, error_up_m, error_norm_m,
cmd_east_mps, cmd_north_mps, cmd_up_mps
```

Default output:

```text
projects/follow_trajectory/records/follow_trajectory_record.csv
```

That directory is the host-mounted project directory, so the file is available
on the host as soon as the drone lands. The final console line reports the
trajectory reference duration, the flight time actually used and the RMS/max
tracking error over every recorded tick.

## Comparing the flight with the reference

`compare_trajectory.py` reads the recording and the original trajectory and
produces a numeric report plus graphs. It needs `numpy` and `matplotlib`:

```bash
python3 -m pip install numpy matplotlib
python3 compare_trajectory.py
```

With no arguments it uses `records/follow_trajectory_record.csv`,
`trajectory/trajectory.csv`, and compares the `FOLLOW` phase. The tower offset
is estimated from the recording, so the given and followed paths end up in the
same frame; pass `--tower-east 60 --tower-north 0` to force the known tower_1
position instead.

Output goes to `records/<record-name>_analysis/`:

| file | contents |
|---|---|
| `comparison_summary.txt` | the printed report |
| `comparison_metrics.json` | the same numbers, machine-readable |
| `comparison_samples.csv` | one row per FOLLOW tick with every error |
| `01_xy_path.png` | top view, given vs followed |
| `02_3d_path.png` | 3-D view |
| `03_position_vs_time.png` | east/north/up over time |
| `04_error_vs_time.png` | 3-D, horizontal and vertical error |
| `05_speed_vs_time.png` | given, commanded and measured speed |
| `06_error_histogram.png` | error distribution |
| `07_error_components.png` | signed east/north/up error |

The report contains:

- position error (mean, RMS, median, p95, max) in 3-D, horizontal and vertical;
- path deviation: shortest distance to the given path with timing ignored;
- given, commanded and measured speed;
- along-track and cross-track error;
- reference duration, flight time used, and what fraction of the trajectory
  was covered;
- the percent of samples within 0.25, 0.5, 1, 2 and 5 metres.

Useful options:

```bash
python3 compare_trajectory.py --record records/other_flight.csv
python3 compare_trajectory.py --phase TRANSIT
python3 compare_trajectory.py --output-dir /tmp/report
```

## Parameters

```bash
ros2 run follow_trajectory follow_trajectory --ros-args \
  -p trajectory_csv:=/path/to/trajectory.csv \
  -p record_csv:=/path/to/record.csv \
  -p tower_east:=60.0 \
  -p tower_north:=0.0
```

Other useful knobs: `position_gain`, `vertical_gain`, `max_horizontal_speed`,
`max_vertical_speed`, `max_tracking_error`, `arrival_radius`,
`startup_altitude`, `return_altitude`.

## Run from walker

Use the `powerline` world, press `p`, select `follow_trajectory`, then `Enter`
or `Shift+Enter`.
