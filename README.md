# dotFlySim2

A simulator for DJI Matrice 4E inspection flights, driven from one keyboard.

You pick a world, an aircraft and which cameras should render; press a key; and
a PX4 + Gazebo simulation comes up inside Docker presenting the **full DJI PSDK
ROS 2 interface**. A C++ mission written against that interface flies the
simulation today and a real Matrice 4E tomorrow, unchanged.


![Alt text description](logo.png)


```
┌ dotFlySim2 · walker ───────────────────────────────────────────────────────┐
│  WORLD     powerline                                          ⨯ sim up     │
│  DRONE     m4e                                                ⨯ sim up     │
│  CAMERAS   fisheye                                          [c] change     │
│  WINDOW    gazebo window                                      ⨯ sim up     │
│ ── units ──────────────────────────────────────────────────────────────────│
│    ● sim        running     308s                             [s] stop      │
│    ● bridge     running     288s                             [b] stop      │
│    ● project    running     demo_orbit_mission  ORBIT 14s    [p] stop      │
│    ● rviz       running     279s                             [v] stop      │
│ ── links ──────────────────────────────────────────────────────────────────│
│    ✔ gazebo clock   250.0 Hz      ✔ px4 attitude          50.0 Hz          │
│    ✔ px4 → xrce → ros 250.0 Hz    ✔ wrapper flight_status  2.0 Hz          │
└────────────────────────────────────────────────────────────────────────────┘
```

---

## Contents

1. [What this is](#1-what-this-is)
2. [Quick start](#2-quick-start)
3. [Walker, feature by feature](#3-walker-feature-by-feature)
4. [What may run alongside what](#4-what-may-run-alongside-what)
5. [When a setting may be changed](#5-when-a-setting-may-be-changed)
6. [Cameras](#6-cameras)
   · [choose what renders](#61-choose-what-renders-any-time)
   · [why a second direction is often free](#62-why-a-second-direction-is-often-free)
   · [rendering vs streaming](#63-rendering-is-not-the-same-as-streaming)
   · [switching from a mission](#64-switching-from-a-mission)
6b. [Recording and replaying a flight](#6b-recording-and-replaying-a-flight)
7. [Adding a world, a drone, a mission](#7-adding-a-world-a-drone-a-mission)
8. [Troubleshooting](#8-troubleshooting)
9. [What is not here yet](#9-what-is-not-here-yet)

---

## 1. What this is

A **Docker image** holding Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, a
prebuilt PX4 SITL and QGroundControl — everything expensive and stable.

Everything you can *choose* is mounted from this repository and scanned on
every start: `models/`, `worlds/`, `projects/`, `bridge/`, `config/`. Adding a
world means putting a `.sdf` in `worlds/` and pressing `F5`. Nothing is baked
into the image, so nothing needs a rebuild.

The colcon workspace's output is mounted too: `ws/build/` and `ws/install/` in
this repository become `~/ws/build` and `~/ws/install` in the container. Both
directions are live — a build inside the container writes to the repository as
it runs, and editing a file in `ws/` on the host is visible in the container
immediately. That is also what keeps a mission's build when the container is
replaced: `walker down --rm`, `walker up --recreate`, or a machine restart with
the layer pruned no longer costs a rebuild. On the very first start walker
copies the image's own `install/` (which holds `px4_msgs` and
`psdk_interfaces`) into `ws/install/`, because the mount would otherwise hide
it; the log says `seeded ws/install`. After that the host directory *is* the
workspace, and `ws/` is gitignored except for the empty directories
themselves.

A container's mounts are fixed when it is created, so a container made before
these rows existed cannot share them. Walker says so rather than leaving a
directory that merely looks mounted: `./walker up` recreates such a container
(refusing if units are running, which it would otherwise kill), and `./walker
status` marks each row `(not mounted)` when the running container lacks it.

**What is simulated faithfully**

| | |
|---|---|
| Flight dynamics | PX4 SITL, the same autopilot firmware family as a real airframe |
| The DJI interface | 56/56 published services, 31 of 41 telemetry topics live, all 3 convertible command topics |
| Aircraft scale | Body footprint within 2% of DJI's published dimensions; takeoff mass exact. See `reports/dotFlySim2_scale_audit.xlsx` |
| Camera optics | Field of view derived from DJI's published figures, per lens and per resolution tier |
| The inspection world | A 220 kV double-circuit line built from real engineering figures — ACSR Zebra conductor, 5 m phase spacing, 13 m ground clearance |

**What is approximated, and said so plainly**

- 7 wrapper telemetry topics are **not synthesised** (accelerations, `esc_data`,
  `magnetic_field`, some RTK). They came from the aircraft's own hardware on a
  real M4E and there was never a conversion to inherit. `tools/check_surface.py`
  reports them as a gap rather than a failure.
- 2 command topics (`..._generic`, `..._rollpitch_yawrate_thrust`) have no
  honest PX4 equivalent. A route that accepted them and did nothing would be
  worse than their absence.
- The forward fisheye pair uses the measured front-left/front-right lens
  calibration: 704×704, equidistant, 114.7° in both axes. DJI quotes
  90°×135° for the real lens, so the square stream is wider than the real
  horizontal but narrower than the real vertical. Gazebo's
  `wideanglecamera` has no intrinsics block: calibrating `fx` sets
  `horizontal_fov`, and `fy`, `cx`, `cy` and distortion are carried in
  `config/perception_calib.yaml`.
- It is SITL on a laptop. Under a full load the simulation runs slower than
  real time — which is why missions count ticks, not seconds.

---

## 2. Quick start

**Prerequisites:** Docker, a graphical session, ~20 GB of disk. A GPU is
optional; without one Gazebo software-renders and you should keep cameras off.

```bash
# 1. build the image (~40 min, once)
cd dotFlySim2
docker build -t dotflysim2:latest .

# 2. check the machine is ready — every failure names its own fix
./walker doctor

# 3. run it
./walker
```

`./walker` starts the container and the supervisor itself; there is no separate
setup step. On exit it asks whether to leave the stack running or stop it.

**Your first flight, from the dashboard:**

| press | what happens |
|---|---|
| `w` | choose a world — `flat` is bare ground and fast; `powerline` is the inspection corridor |
| `d` | choose an aircraft — `m4e` |
| `s` | start the simulation. A Gazebo window opens, and a terminal showing PX4's console |
| `b` | start the bridge. The `/wrapper/psdk_ros2` surface appears; it is ready for missions immediately |
| `p` | choose a mission. **Enter** builds it and flies it |

The mission's terminal shows the build, then the flight:

```
=== building demo_orbit_mission (never built) ===
=== built demo_orbit_mission ===
=== running demo_orbit_mission ===
[INFO] telemetry is flowing, starting
[INFO] obtain_ctrl_authority: ok
[INFO] takeoff: ok
[INFO] reached 2.9 m, starting the circle
[INFO] circle finished after 40 s, landing
[INFO] landed and disarmed
[INFO] flight finished, shutting down
```

**Offline builds.** Drop `PX4-Autopilot.zip` and/or
`QGroundControl-x86_64.AppImage` into `vendor/` and the build uses them instead
of reaching out to GitHub. The zip must come from a *recursive clone with
`.git` kept* — GitHub's "Download ZIP" has neither submodules nor
`git describe` and cannot build. The Dockerfile detects a bad archive and falls
back to a clone rather than failing ten minutes into the compile.

---

## 3. Walker, feature by feature

### The command line

```
./walker              the dashboard (and it starts everything)
./walker up           start the container and supervisor without the TUI
   --restart-walkerd  stop the supervisor first. USE THIS after editing
                      walkerd/ or bridge/ — a running supervisor holds the
                      old code in memory
./walker down [--rm]  stop the container (--rm also removes it)
./walker doctor       every readiness check, each failure with its fix
   --deep             also PROVE discovery isolation, by publishing a topic
                      and confirming a separate container cannot see it
./walker status       container and mounts
./walker shell        an interactive shell inside the container
./walker topics       live ROS 2 topic/service browser (alias: looker)
./walker dump         render one dashboard frame as text (for tests and CI)
```

### The dashboard

| key | action |
|---|---|
| `s` | start / stop the simulation |
| `b` | start / stop the bridge |
| `p` | choose a mission (or stop the running one) |
| `q` | QGroundControl |
| `v` | RViz |
| `r` | record a flight — asks for a name first |
| `R` | replay a recording — shows what is inside it first |
| `c` | cameras — every lens individually |
| `w` `d` | world, drone |
| `g` | Gazebo window on/off |
| `t` | open a terminal on a unit |
| `l` | start / stop the ROS 2 topic/service looker (opens its own terminal) |
| `P` | probe every link now |
| `F5` | rescan `models/ worlds/ projects/` |
| `?` | keys |
| `Q` | quit — asks whether to leave the stack running |

In the **project picker**: **Enter** rebuilds and flies; **Shift+Enter** (or
`b`) reuses an existing build and only compiles when there is no binary.

> Most terminals cannot tell Enter from Shift+Enter — both send byte 13 and the
> modifier is not on the wire. Walker asks the terminal for xterm's
> `modifyOtherKeys` mode, which VTE terminals (ptyxis, gnome-terminal) and
> xterm support. Where it is ignored, **`b` does the same thing**.

### A terminal per unit

`sim`, `bridge`, `rviz`, `looker`, `qgc`, and every running project instance
each open their own window the moment they start — PX4's live console, the
bridge's route table, a mission's build and step transitions, and the
full-screen ROS 2 looker. Closing a window **detaches**; it does not stop the
unit. Walker keeps showing the important lines from the other units in its own
log pane.

**Any number of projects may run at once**, on the same sim and bridge: a
project is a ros2 node, and nothing stops two or twenty of them running
together. Press `p` to launch another one — it never stops whatever is
already running — and `m` to see every instance that has run this session:
its state, how long it has run, and its CPU cost (instantaneous % and the
running total in CPU-seconds, read from `/proc` for the instance's whole
process tree). walkerd arbitrates nothing between simultaneous projects; it
is on you not to fly two that fight over the same command topic.

Walker tries `ptyxis`, `gnome-terminal`, `konsole`, `xfce4-terminal`, `kitty`,
`alacritty`, `wezterm`, `foot`, `x-terminal-emulator`, then `xterm`.
`SIM_TERMINAL='myterm -e {cmd}'` overrides the lot. With none of them, the
simulation still runs — you just read its output in walker.

---

## 4. What may run alongside what

Rows = what you are starting. Columns = what is already running.

| start ↓ / running → | sim | project | replay | record | qgc |
|---|---|---|---|---|---|
| **project** | ✅ required | ✅ **any number at once** | ⛔ the bag owns the surface | ✅ | ✅ full participant |
| **replay** | ✅ **required** | ⛔ stop every project first | ⛔ one at a time | ✅ | ✅ starts locked |
| **record** | ✅ | ✅ **always allowed** | ✅ **always allowed** | ⛔ one at a time | ✅ |
| **qgc** | ✅ required | ✅ full participant | ✅ starts locked | ✅ | — |
| **rviz** | ✅ | ✅ | ✅ | ✅ | ✅ |
| **looker** | ✅ | ✅ | ✅ | ✅ | ✅ |

**Recording is never locked out.** You can start one during a mission, during a
replay, or with nothing running, and stop it at any moment. One recorder at a
time is the only limit.

**Watching is never locked out either.** RViz and the looker only observe the
graph, so both can run alongside anything, including each other.

A refusal always names what is holding the lock and the key that clears it:

```
project refused: a replay owns the wrapper surface   [stop the replay first (R)]
```

**QGC is locked only by a replay, never by a project.** While a *replay* holds
the flight lock, a MAVLink relay drops QGC's arm, disarm, mode-change,
joystick, mission-upload and parameter traffic before it reaches PX4 — while
telemetry keeps flowing, so QGC stays a complete instrument panel. The lock
releases the moment the replay ends. Projects do not take this lock: with
several able to run at once, "whoever is running owns command" stops meaning
anything, so QGC and every running project are equally free to command the
aircraft, and avoiding conflicts between them is on the operator.

The table above lives in `walkerd/constraints.py`. Walker's help screen and
walkerd's enforcement both read it, so they cannot drift.

---

## 5. When a setting may be changed

Some settings are read when the simulation is **composed**, so changing them
under a running simulation would change nothing. Walker refuses those with a
reason instead of accepting them silently.

| setting | when | why |
|---|---|---|
| world, drone | sim **stopped** | composed at start; PX4 reads the airframe once, at boot |
| Gazebo window | sim **stopped** | the client starts alongside the server |
| QGC video | sim **stopped** | decides whether the video plugin is loaded |
| **cameras, lens, tier** | **any time** | rendering is subscription-driven, so a lens starts and stops within a sensor period; the screen shows each row's marginal cost before you pay it |

A locked setting shows `⨯ sim up` where its key would be.

---

## 6. Cameras

The aircraft has two camera systems and they work differently, so walker
treats them differently.

| | what it is | how you choose |
| --- | --- | --- |
| **payload** | the gimbal camera: three lenses, four resolution tiers | one lens reaches `main_camera_stream`; zoom picks which |
| **perception** | six fisheyes for obstacle avoidance | chosen by **direction**, one streaming at a time |

### 6.1 Choose what renders, any time

Press `c` to open the camera screen. It works with the simulation stopped or
running: rendering is demand-driven — every camera is `always_on=false` in the
composed model and its bridge row is lazy, so Gazebo renders a lens only while
something is subscribed, and switching one on *is* subscribing.

A mid-flight switch takes its GPU time from the physics, which can push the
simulation below real time. That is why every row carries its **marginal cost**
given what is already on, recomputed as you toggle. The cost is visible before
you pay it; the decision is yours.

With FRONT rendering and streaming, the screen looks like this:

```
 CAMERAS                                        4 lenses · 39.6 MP/s

 PERCEPTION   six fisheyes shared between five directions; one streams at a time
   [x] FRONT   fl+fr  260 mm  0.4-22.5 m    streaming now
   [ ] DOWN    dl+dr  100 mm  0.3-18.8 m    +20 MP/s
   [x] REAR    rr+rl  260 mm  0.4-22.5 m
   [x] LEFT    rl+fl  370 mm  0.5-32 m      free · shares fl,rl
   [x] RIGHT   fr+rr  370 mm  0.5-32 m      free · shares fr,rr
       UP      no upward stereo pair on the M4E

 PAYLOAD      one lens reaches main_camera_stream; zoom picks which
   [x] wide · FHD       1920x1080 · @30 Hz · 71° · 62.2 MP/s
   [ ] wide · 4K        3840x2160 · @30 Hz · 71° · 248.8 MP/s
   [ ] medium tele · FHD  ...
```

`space` toggles the row under the cursor, `1`–`4` apply the shortcuts
`none` / `fisheye` / `payload` / `all`. Every toggle is applied immediately —
there is nothing to confirm, and no restart.

### 6.2 Why a second direction is often free

The six fisheyes are **shared between five directions**. Four sit at the
corners and two underneath, and a direction is a *pair* drawn from them:

```
       FL o-----------o FR        FRONT = fl+fr      LEFT  = fl+rl
          |           |           REAR  = rr+rl      RIGHT = fr+rr
       RL o-----------o RR        DOWN  = dl+dr
              dl  dr  (underneath)
```

So turning FRONT and REAR on gives you **LEFT and RIGHT at no extra cost** —
all four lenses are already rendering. The screen shows this as `free · shares
fl,rl` rather than charging you twice, and the `+N MP/s` on each row is the
marginal cost *given what is already on*, recomputed every time you toggle
something.

`UP` is listed and cannot be selected: the M4E has no upward stereo pair, and
`start_perception UP` is refused on the aircraft too.

### 6.3 Rendering is not the same as streaming

Two different things choose what you see, at two different times:

| decision | who makes it | when |
| --- | --- | --- |
| which lenses **render** | you, on this screen | any time |
| which direction **streams** | walker, or a mission via `start_perception` | any time during a run |

A mission switches from FRONT to DOWN mid-flight on real hardware, so the
simulation allows it too. Switching a direction on in walker also asks
`start_perception` for it, so the wrapper topics appear without a manual
service call; if a mission then switches to another rendered direction,
walkerd leaves it alone. The two meet in one place: `start_perception` can
only select a direction whose lenses this run is rendering, and refuses by
name if they are not —

```
DOWN is supported by the aircraft but nothing is rendering
/drone/perception/dl/image_raw, /drone/perception/dr/image_raw in this
session. Enable that direction on walker's camera screen, then try again.
```

The direction currently streaming is marked `streaming now` on the camera
screen. It is read off the live graph, not remembered, so a bridge restart
cannot leave it showing something stale. Only the bridge's subscriptions count:
a direction whose lenses are merely rendering is not marked, because rendering
and streaming are different decisions.

Switching a **direction** on is enough to make it stream: walkerd asks
`start_perception` for it once its pair is rendering, and retries briefly while
the bridge and Gazebo discover each other. A single lens does not make a
direction; enable the direction row (both lenses) to get a stereo feed.

The payload feed works the same way. The lens you switch on (or the one
`walker.toml` names as `main_stream_default`) feeds
`/drone/camera/active/image_raw`, and the bridge's `main_camera_out` route
carries it to `/wrapper/psdk_ros2/main_camera_stream`. A service call to
`camera_set_optical_zoom` or `camera_setup_streaming` repoints that feed, but
only to a lens or tier that is already rendering — switching an unrendered
sensor on from a service would raise the run's cost without the camera screen
showing it.

### 6.4 Switching from a mission

Both camera systems are switched with the aircraft's own services, so the
calls below work unchanged on hardware. See `CPP_DESIGN.md` §7 for C++, and
`ROS2_ARCHITECTURE.md` §6 for the full surface.

```bash
# perception: pick a direction (FRONT, REAR, LEFT, RIGHT, DOWN)
ros2 service call /wrapper/psdk_ros2/start_perception \
  psdk_interfaces/srv/PerceptionStereoVisionSetup \
  "{stereo_cameras_direction: 'DOWN', start_stop: true}"

# payload: index 1 is the gimbal camera, 7 the FPV camera
#   camera_source 0 DEFAULT / 1 M4E_VIS  -> FHD
#   camera_source 3 M4E_4K               -> 4K
ros2 service call /wrapper/psdk_ros2/camera_setup_streaming \
  psdk_interfaces/srv/CameraSetupStreaming \
  "{payload_index: 1, camera_source: 3, start_stop: true, decoded_output: true}"

# payload lens follows zoom, exactly as on the aircraft:
#   < 3x wide, 3-7x medium tele, > 7x tele
ros2 service call /wrapper/psdk_ros2/camera_set_optical_zoom \
  psdk_interfaces/srv/CameraSetOpticalZoom "{payload_index: 1, zoom_factor: 5.0}"
```

**`main_camera_stream` changes size while it runs.** Switching lens or source
changes the frame geometry mid-stream, because that is what the aircraft does:
a real recording moves between 1440×1080 and 1920×1080 five times in three
minutes. **Do not cache width, height or intrinsics from the first frame** —
code that does works here and on hardware only until the operator changes
mode.

### 6.5 What the lenses cost

| what is on | cost |
| --- | --- |
| one perception direction (2 lenses) | ~20 MP/s |
| all five directions (6 lenses) | ~60 MP/s |
| payload, wide FHD | ~62 MP/s |
| payload, wide 4K | ~249 MP/s |
| every payload sensor at once | ~1074 MP/s |

These are computed from the models by `tools/sdf_cameras.py`, not measured, so
they track the SDF rather than drifting from it. The older wall-clock
measurements below were taken **before** the perception lenses became
wide-angle RGB sensors and are kept only as an order of magnitude; they want
re-measuring with `tools/gz_cpu.sh`.

| what was on | Gazebo CPU (stale) |
|---|---|
| nothing | ~41% |
| one fisheye | ~40% |
| two fisheyes | 99.8% |
| four cameras | 103.0% |

### 6.6 RViz: flight, cameras and diagnostics

RViz opens from walker with `v` using `config/rviz/flight.rviz` (vehicle, TF,
trail, LRF and commanded-setpoint overlays; its camera group starts disabled).
Two more configs answer the other questions:

- `config/rviz/cameras.rviz` carries one Image display per camera, all
  disabled. Enabling a display subscribes, and subscribing is what makes the
  lens render — ticking a box turns that camera on; unticking it gives the GPU
  time back.
- `config/rviz/control_room.rviz` shows the bridge status board, flow board,
  service board and conversion journal in the 3D scene, with a saved view for
  each board.

> Every image display must be **Best Effort**. Image streams are
> `SensorDataQoS`; a reliable subscriber never matches them and shows an empty
> panel *with no error at all*. This is the single most common "the cameras are
> broken" report, and the cameras are fine.

**[RVIZ_GUIDE.md](RVIZ_GUIDE.md)** covers starting each config, every display,
the control overlay, the Walker panel and its buttons, generating
`cameras.rviz`, and RViz troubleshooting.

### 6.7 If you are modelling the cameras

`reports/CAMERA_ARCHITECTURE.md` is the design record: why there are six
lenses and not seven, why they are `wideanglecamera` with an equidistant lens
rather than pinholes, how `config/perception_calib.yaml` is generated, and
which psdk_ros2 behaviours (including one upstream bug) are reproduced
deliberately.

---

## 6b. Recording and replaying a flight

### Recording

Press `r`. **It asks for a name before it starts** — a flight is never captured
into something called `run_2026-09-29_20-45-13` that nobody can identify a week
later. The name is checked as you type: illegal characters and a clash with an
existing bag are both refused before you commit.

Then it asks **what to capture**, on a screen built from `walkerd/bags.py`'s
`SCOPES` — so a scope added there appears here, with its own description, and
nothing has to be kept in step by hand:

```
 Record into bags/orbit_demo — what to capture
 › wrapper        the wrapper surface: commands, telemetry and service calls
   wrapper-nocam  the wrapper surface without the camera streams
   all            every topic on the graph, including /fmu and raw Gazebo
   topics…        type exact topic names, comma separated
   pattern…       prefix*@*postfix — either side may be left out
```

The last two replace the scope with an exact selection:

* **`topics…`** takes fully-qualified names separated by commas:
  `/fmu/out/vehicle_odometry,/drone/camera/mode`. The count of names that are
  on the live graph is shown as you type, so a typo is visible before the bag
  starts.
* **`pattern…`** takes `prefix*@*postfix`, where `*@*` is the separator.
  `camera*@*image_raw` means "starts with `camera` and ends with `image_raw`";
  the useful form is a path, `/drone/camera/*@*image_raw`. `/fmu/out/*@*`
  selects by prefix alone, `*@*odometry` by postfix alone. A bare `@` works
  too. The live match count appears under the field, so a prefix that matches
  nothing says so before the bag starts.

A custom selection records exactly what it names. Wrapper service calls ride
along only when the selection covers `/wrapper/psdk_ros2/` — a bag of `/fmu`
topics that silently also held `takeoff` would be a surprise, and a bag of
wrapper topics without it could not be re-flown.

The default (`wrapper`) lands in `bags/<name>/` and captures the wrapper surface:
commands, telemetry **and service calls**. Press `r` again to stop, and walker
reports what it got:

```
bags/orbit_demo: 2:11, 68,032 msgs, 36 topics, 59 services, 10.2 MB — can fly back
```

> **Service calls are half of what made a flight happen.** `takeoff`, `land`
> and `obtain_ctrl_authority` are not topics, and a bag without them can re-fly
> a sortie's setpoints but never the takeoff that started it. rosbag2 records a
> service through a hidden `<service>/_service_event` topic that `--regex` does
> not reach, so walker passes the names explicitly — asked of the live graph,
> so a service added to the bridge is recorded without anyone updating a list.

> **A recording is closed with SIGINT, never killed.** rosbag2 writes
> `metadata.yaml` and closes the mcap on Ctrl-C; a killed recorder leaves a
> directory `ros2 bag info` cannot read and `ros2 bag play` will not open —
> the whole flight lost at the last step. Walker gives it 30 seconds.

### Replaying

Press `R` for the recordings, and **Enter to look inside one before playing
it**:

```
 Bag — orbit_demo
   duration         2:11
   messages         68,032
   size             10.2 MB
   topics           36
   service calls    59
   camera streams   0
   command topics   1  (can fly the aircraft back)

   topic                              msgs      Hz      type
   altitude_barometric                4,095     31.2    Float32
   position_fused                     3,914     29.9    PositionFused
   attitude                           3,823     29.2    QuaternionStamped
   ...
 [enter] replay this bag   [esc] back
```

`command topics` is the line that matters. A bag holding one of the five
setpoint topics can **fly the aircraft back**; one holding none replays as
telemetry and nothing moves. Finding that out two minutes into a replay is the
reason this screen exists.

**A replay needs the simulation and the bridge.** There is no
simulation-less replay: the bag drives the aircraft, and the graph the aircraft
lives in has to exist.

While a bag plays, the bridge's own telemetry routes are switched **off** so
the recording owns the wrapper surface — otherwise a subscriber would get the
bridge's telemetry and the bag's interleaved, with nothing saying which is
which. The routes are restored when the replay stops.

---

## 7. Adding a world, a drone, a mission

### A world

Put a `.sdf` in `worlds/` and press `F5`. Optionally add
`worlds/<name>.walker.toml` for a title, the spawn coordinates and the scenery
it needs.

> **Do not declare system plugins in a world.** PX4's `server.config` already
> loads Physics, Sensors, Imu, NavSat and the rest; declaring them again loads
> each twice, which applies forces twice and makes the drone spin on the spot.
> This is the mistake a new world is most likely to make. See the header of
> `worlds/flat.sdf`.

### A drone

A directory in `models/` with `model.sdf`, `model.config` and a
`walker.toml` declaring `kind = "drone"`, its PX4 airframe parameters, its
attachments and its cameras. The airframe file is **generated at start** from
that manifest, so no image rebuild is involved. See `models/m4e/walker.toml`.

A model whose manifest fails to parse is still **listed**, with the parser's
line and column — hiding a broken thing is how you end up staring at a menu
wondering why the drone you just added is not in it.

### A mission

A directory in `projects/` with `package.xml`, `CMakeLists.txt` (exactly one
`add_executable`), `src/`, and optionally `project.conf`. **The package name
must equal the directory name.** See [CPP_DESIGN.md](CPP_DESIGN.md).

### Changing sizes

`reports/dotFlySim2_scale_audit.xlsx` compares every dimension against
real-world figures and names the file and parameter behind each one. The short
version: the whole powerline is regenerated from `tools/gen_powerline.py`, and
`<scale>` is silently ignored inside an SDF `<include>`, so a tower cannot be
resized from the world file.

---

## 8. Troubleshooting

**Run `./walker doctor` first.** Every check names its own fix.

| symptom | cause | fix |
|---|---|---|
| `RTPS_TRANSPORT_SHM Error: Failed to create segment`, or peers that never discover each other | `/dev/shm` too small; Fast DDS takes 32 MB per participant and V2 runs 8+ | `./walker down --rm && ./walker up` — walker starts it with `--shm-size=2g` |
| No Gazebo window | `DISPLAY` unset or not answering | `./walker doctor` reports it; `xhost +local:` on the host |
| Gazebo software-renders, everything crawls | no `/dev/dri/renderD128` | keep cameras off; `doctor` warns about this |
| RViz shows an empty image panel, no error | the display is Reliable; image streams are Best Effort | set **Reliability = Best Effort**, or use `cameras.rviz` |
| RViz cannot load `walker_rviz_panel/WalkerPanel` | the panel plugin is not built in this workspace | inside the container: `source /opt/ros/jazzy/setup.bash && cd /home/developer/ws && colcon build --packages-select walker_rviz_panel` |
| RViz markers show `No transform from [base_link]` | the bridge is stopped or has not ticked yet | start `b`; see [RVIZ_GUIDE.md](RVIZ_GUIDE.md) |
| `Package 'x' not found` right after it compiled | a shell that sourced the overlay before the package existed | units source at spawn, so this should not happen; `./walker up --restart-walkerd` |
| A mission takes off then never steers | the bridge is not running | press `b`. The bridge is ready for missions the moment it is up — there is no mode to set |
| `perception_stereo_left_stream` / `..._right_stream` is absent or silent | no direction is rendering, or `start_perception` was never called for one | enable the direction row (both lenses) on `c`. Walker asks `start_perception` for it automatically and retries while Gazebo discovers the pair; if it still refuses, the `cameras` log names the lens topics that are not rendering |
| Editing `walkerd/` or `bridge/` changes nothing | the supervisor holds the old code in memory | `./walker up --restart-walkerd` |
| `PX4 server already running for instance 0` | a stale `/tmp/px4-sock-0` from a PX4 that was killed | the launcher removes it automatically; if a PX4 really is running, stop the sim unit |
| A mission runs the old code | you pressed Shift+Enter, which reuses the build | press **Enter**, which always rebuilds |
| `ws/install` in the repository is empty, or `px4_msgs` is suddenly not found | the container was created before `ws/build` and `ws/install` were in the mount table, so the image's own workspace was never seeded | `./walker down` then `./walker up` — stopping first lets walker seed the workspace from the container, and the recreate applies the mounts. The `walker up` log says `seeded ws/…` when it happens |
| A build inside the container never appears in `ws/build` | the running container was created before those mounts existed; a directory test cannot tell a bind mount from the image's own copy | `./walker status` marks the row `(not mounted)`. `./walker down && ./walker up` recreates it (mounts cannot be added to an existing container) |

**A note on the ROS 2 CLI.** `ros2 topic hz` reports "no data" on topics
publishing at 250 Hz, because it subscribes Reliable and PX4 publishes Best
Effort. `ros2 topic info` disagrees with `ros2 topic list` because they take
different paths through the daemon cache. **Trust walker's link panel and
`tools/check_surface.py`**, which read the graph through rclpy.

---

## 9. What is not here yet

Stated plainly so nobody hunts for them:

- **`demo_gnss_stereo_inertial`**, the factor-graph SLAM project that consumes
  the fisheye pair. Planned as milestone M9.

Everything else described above is built and verified. `VERSION2_PLAN.md`
carries the full design, every milestone's acceptance evidence, and the
findings behind each decision.

---

## Where things live

```
walker                  the launcher — start here
walkerui/               the host program: TUI, docker control, scanning, checks
walkerd/                the supervisor, inside the container, owning every process
ros2_looker/            the ./walker topics terminal browser (rclpy + curses)
bridge/                 the PSDK bridge (simty): routes, converters, services
simsupport/             the gimbal rig and sensor models
models/  worlds/        content, scanned every start
projects/               C++ missions
ws/build/ ws/install/   the colcon workspace, mounted into the container
config/                 dds.xml, rviz configs, perception_calib.yaml
RVIZ_GUIDE.md           how to use the three RViz configs and the Walker panel
tools/                  the composer, the surface checker, the powerline generator
reports/                audits, calibration records and the reference papers
```

- [CPP_DESIGN.md](CPP_DESIGN.md) — writing a mission that also flies real hardware
- [ROS2_ARCHITECTURE.md](ROS2_ARCHITECTURE.md) — the node graph, every topic and service
- [RVIZ_GUIDE.md](RVIZ_GUIDE.md) — the RViz flight, camera and control-room configs
- [VERSION2_PLAN.md](VERSION2_PLAN.md) — the original plan and why each decision
  was made. A record, not a description of the code as it stands.

Under `reports/`, when you need the detail behind a number:

- [CAMERA_ARCHITECTURE.md](reports/CAMERA_ARCHITECTURE.md) — why six fisheyes
  and not seven, why they are wide-angle rather than pinhole, and which
  psdk_ros2 behaviours are reproduced deliberately
- [CAMERA_FIDELITY.md](reports/CAMERA_FIDELITY.md) — the survey of what differs
  between this simulation, a real M4E recording, and the documentation
- [IMU_CALIBRATION.md](reports/IMU_CALIBRATION.md) — how the IMU noise was
  measured from a real aircraft, and what could not be measured
- `papers/` — the references behind both, with a map from each method to its
  source
