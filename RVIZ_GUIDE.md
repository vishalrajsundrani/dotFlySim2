# RViz guide

RViz is the live view of the simulated aircraft, its cameras and the bridge
between PX4/Gazebo and the DJI PSDK wrapper. Three configs ship in
`config/rviz/`; each answers a different question.

| config | use it to see | default state |
| --- | --- | --- |
| `flight.rviz` | aircraft pose, TF, flight trail, LRF and commanded setpoints in the 3D scene | vehicle/TF/path/LRF/control enabled; camera group disabled |
| `cameras.rviz` | every camera as an on/off Image display, with its rendering cost | all 18 cameras and 4 wrapper streams disabled |
| `control_room.rviz` | bridge status, conversion journal, every topic route and every service | status board enabled; flow and service boards disabled |

All three use the same conventions:

- **Fixed Frame:** `map` (ENU: x east, y north, z up).
- **Prefixes:** `World ·`, `Vehicle ·`, `Path ·`, `Sensors ·`, `Control ·`,
  `Cameras ·`, `Debug ·` group displays by what they show.
- **QoS:** markers and paths are **Reliable / Volatile / Keep Last 1**; images
  and the raw LRF scan are **Best Effort / Volatile**.
- **Tools:** Interact, Move Camera, Select, Focus Camera and Measure only.

## Starting RViz

Pressing `v` in walker starts the supervised `rviz` unit, which opens
`config/rviz/flight.rviz`. Start the simulation and bridge first (`s`, `b`) so
there is a TF tree and data to display.

The other two configs are opened directly. From the host:

```bash
docker exec -it dotflysim2 bash -lc '
  source /opt/ros/jazzy/setup.bash
  [ -f /home/developer/ws/install/setup.bash ] && source /home/developer/ws/install/setup.bash
  rviz2 -d /home/developer/ws/config/rviz/cameras.rviz'
```

or the same command with `control_room.rviz` or `flight.rviz`. Inside
`./walker shell`, source the two setup files once and run `rviz2 -d
/home/developer/ws/config/rviz/<file>`.

RViz also has a **Views** panel. Saved views are shortcuts to useful camera
poses; the board and vehicle views in `control_room.rviz` are described below.

## `flight.rviz` — the flight scene

This is the default `v` view.

| display | draws |
| --- | --- |
| `World · Grid` | 5 m ground grid in `map` |
| `World · TF` | `map -> base_link -> gimbal_link -> lens_link` and the three board frames |
| `Vehicle · Model` | the M4E mesh (or a cube if the mesh is unavailable), nose arrow, gimbal line of sight, and the LRF range line/label in the `lrf` namespace |
| `Path · Flight Trail` | the last 400 vehicle poses from `/simty/viz/path` |
| `Control · Setpoints` | the active wrapper command routes from `/simty/viz/control` |
| `Cameras · Streams` | wrapper streams (`main_camera_stream`, `fpv_camera_stream`, and the stereo pair); **the group is disabled by default** |

The bridge broadcasts TF on every visualization tick while `viz_enabled` is on,
even when no marker subscriber exists. Opening RViz after the simulation has
started therefore resolves the frames immediately. Marker topics themselves
are subscriber-gated, so they cost nothing while RViz is closed.

The LRF overlay comes from the bridge markers rather than a raw `LaserScan`
display: Gazebo stamps `/drone/lrf/range` in the simulation time domain while
RViz's default clock is wall time, so a raw scan display is dropped by the TF
message filter. The `lrf` line and `LRF x.xx m` label in `Vehicle · Model`
carry the same reading on the RViz clock.

### Reading the control overlay

Each route that writes `/fmu/in/trajectory_setpoint` records its last command
in PX4 NED coordinates. The overlay draws, for commands received in the last
few seconds:

- **route label:** route key and kind (`[velocity]` or `[position]`), red for the
  most recent command and yellow for other routes still present;
- **velocity routes:** a red/yellow arrow from the current vehicle position in
  the direction and magnitude of the commanded NED velocity (one second of
  travel), plus a detail line with N velocity, E velocity, down velocity, speed
  and yaw rate;
- **position routes:** an arrow from the current vehicle position to the target,
  a cyan target sphere, a cyan heading arrow for absolute yaw, and a detail line
  with the target's NED position, distance and delta;
- **stale entries:** grey, with the age of the last message, until they expire.
  A route with no recent command disappears rather than showing an old value.

The routes are `rc_setpoint`, `psdk_position_setpoint`,
`psdk_velocity_setpoint` and `psdk_body_velocity_setpoint`. If two routes are
present, both are drawn and labelled so a route conflict is visible.

## `cameras.rviz` — the camera switchboard

`config/rviz/cameras.rviz` is generated from the live camera catalogue
(`walkerd/cameras.py::catalogue()`), so its display list and topics match the
current composition.

- **12 payload displays:** wide, medium tele and tele lenses, each in photo,
  preview, FHD and 4K tiers, subscribing to
  `/drone/camera/<lens>[/<tier>]/image_raw`.
- **6 perception displays:** `fl`, `fr`, `rl`, `rr`, `dl`, `dr` fisheyes,
  subscribing to `/drone/perception/<lens>/image_raw`.
- **4 wrapper stream displays:** `main_camera_stream`, `fpv_camera_stream`,
  `perception_stereo_left_stream` and `perception_stereo_right_stream`.

**Every camera display starts disabled.** Rendering is demand-driven: a camera
lens renders in Gazebo only while something subscribes to its topic, and an
enabled RViz Image display is a subscriber. Ticking a display on starts that
lens; unticking it releases the GPU time. The display name carries the sensor
and its nominal cost (for example `Cameras · payload · wide · FHD · 62.2 MP/s`),
and the file header lists the full catalogue.

Practical rules:

1. Enable **one** camera at a time, usually a `preview` or the `wide · FHD`
   tier. All 18 cameras at once would be roughly 1133 MP/s.
2. **Every image display must be Best Effort.** All generated displays already
   are; if you add one by hand and leave it Reliable it will stay blank with no
   error.
3. The wrapper streams follow the same selection rules as the mission surface:
   `main_camera_stream` follows the active payload lens, and the stereo stream
   pair follows the currently selected perception direction. Use the Walker
   panel or walker's `c` screen to change the selected cameras; the raw
   `/drone/...` displays do not require a service call, they are the sensors
   themselves.

After adding or renaming a camera in a drone model, regenerate the file from
inside the container:

```bash
# from the repository root, inside the container
python3 tools/gen_rviz_cameras.py --drone m4e -o config/rviz/cameras.rviz
```

The generated file is mounted into the container at
`/home/developer/ws/config/rviz/cameras.rviz`.

## `control_room.rviz` — bridge diagnostics

This config shows the bridge itself, not the aircraft.

| display | topic | default |
| --- | --- | --- |
| `World · Grid` | — | enabled |
| `World · TF` | `/tf` | enabled |
| `Debug · Status Board` | `/simty/viz/status` | **enabled** |
| `Debug · Flow Board` | `/simty/viz/flow` | disabled |
| `Debug · Services Board` | `/simty/viz/services` | disabled |
| `Vehicle · Model` | `/simty/viz/vehicle` | enabled |
| `Path · Flight Trail` | `/simty/viz/path` | enabled |
| `Control · Setpoints` | `/simty/viz/control` | enabled |

The boards are fixed TF frames under `map`, placed away from the vehicle
(`simty_status_board`, `simty_flow_board`, `simty_service_board`). The saved
views aim at each board:

- **Status Board** — wrapper-surface verdict, RMW/domain/SPDP facts, DDS profile
  and endpoint counts, foreign nodes, provisioning state, armed/nav/RC/offboard
  state and the conversion journal tail.
- **Flow Board** — one row per topic route: wrapper and simulation endpoints,
  the direction arrow scaled by rate, counters, rate cap/drops and live
  conversion warnings. It is large (around 80 m tall), so its view sits further
  back.
- **Services Board** — one row per bridged service with role (`SERVE`/`PROXY`/
  `off`/failure/collision), call count, failure count and last error.
- **Vehicle** — close view of the simulated aircraft and its overlays.

Open the Views panel and choose the saved view for the board you want. Enable
only one of the two large boards at a time; both are disabled on load so the
initial view is the compact status board. The board geometry uses the same
markers everywhere, so the same topics can also be inspected with `ros2 topic
echo`:

```bash
ros2 topic echo --once /simty/viz/status visualization_msgs/msg/MarkerArray
ros2 topic echo --once /simty/diagnostics diagnostic_msgs/msg/DiagnosticArray
```

Boards and the vehicle TF update even if RViz opens later; the board marker
topics themselves are published only while subscribed.

## The Walker panel

All three configs dock the `Walker` panel on the right. It is the thin operator
surface that belongs inside RViz:

- **Header:** `drone in world`.
- **State line:** `ARMED`/`DISARMED`, PX4 mode and wrapper flight-status rate;
  `NO TELEMETRY` when the wrapper is not producing flight status;
  `WALKERD NOT RESPONDING` if `/walker/state` has gone stale.
- **Height and battery:** altitude in metres and battery percentage from
  `/wrapper/psdk_ros2/single_battery_index2` (`—` if absent).
- **Camera line:** current profile and number of lenses currently rendering.
- **Lock line:** flight-lock holder (for example a running mission) and MAVLink
  guard state.
- **Buttons:** `Takeoff`, `Land`, `E-STOP` and camera profile shortcuts
  `none`, `fisheye`, `payload`, `all`.

Buttons send one verb on `/walker/control` (`takeoff`, `land`, `estop`,
`cameras <profile>`); walkerd applies the same policy as walker's keyboard
controls. Takeoff and land are disabled while a mission holds the flight lock
or while there is no fresh telemetry. E-STOP remains enabled. Profile button
tooltips show the approximate cost: `fisheye` is the FRONT pair (~20 MP/s),
`payload` is wide FHD (~62 MP/s), and `all` is both (~82 MP/s).

## Troubleshooting

| symptom | cause | fix |
| --- | --- | --- |
| RViz logs `Failed to load library ... walker_rviz_panel` or shows no Walker dock | the panel plugin is not built/installed in the mounted workspace | inside the container: `source /opt/ros/jazzy/setup.bash && cd /home/developer/ws && colcon build --packages-select walker_rviz_panel`; reopen RViz |
| Empty image panel, no error | Image display was changed to Reliable; camera streams are Best Effort | select `Best Effort`; or reopen `cameras.rviz` |
| Camera display is on but no image | the lens is not composed for the selected drone/world, or the simulation is still starting | start `sim` and `bridge`; check `walker`'s `c` screen for the sensor; regenerate `cameras.rviz` |
| Every marker says `No transform from [base_link]` / board markers missing | bridge is stopped, or `viz_enabled` is off, or RViz started before the bridge's first tick | start `b`, wait one `viz_hz` tick (4 Hz by default), check `/simty/diagnostics` |
| Status board shows `WAITING FOR /wrapper ENDPOINTS` | wrapper endpoints are not in the DDS graph yet | wait for bridge discovery; if it stays yellow, run `./walker doctor` |
| Flow/services boards are blank | those displays are disabled by default | tick the display in Displays, then choose its saved view |
| Control overlay is empty | no setpoint route has published recently | fly through RC or a mission, or call `psdk_position_setpoint`/`psdk_velocity_setpoint`; entries older than a few seconds are hidden |
| A raw `/drone/lrf/range` display is silent or logs a timestamp/frame drop | Gazebo scan stamps are sim time and `lens_link` is Gazebo's frame; RViz runs on wall time here | use the `lrf` line/label in `Vehicle · Model` instead of a raw LaserScan display |
| Changed `bridge/` or `walkerd/` code has no effect | walkerd holds the old Python modules in memory | `./walker up --restart-walkerd` |

Remember that `ros2 topic hz` can report silence on Best Effort topics such as
images and PX4 telemetry because the CLI subscribes Reliable. Use walker's
links panel, `tools/check_surface.py`, or an explicit Best Effort subscription
to check those streams.
