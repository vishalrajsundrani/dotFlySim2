# PSDK ROS 2 Wrapper: `camera_setup_streaming` and `start_perception`

Platform: DJI Matrice 4E + Manifold 3, wrapper namespace `/wrapper`.
Basis: your test-run output, plus the upstream `umdlife/psdk_ros2` source (`liveview.cpp`, `perception.cpp`, `perception.hpp`), its `.srv`/`.msg` definitions, and DJI's PSDK liveview reference.

> **Version caveat.** I read upstream `main` (wrapper 1.3.x, built for PSDK 3.8). Your wrapper runs on an M4E, so it may be a fork or a newer build. Interfaces and service names match your output exactly, but verify anything model-specific (especially `camera_source` values) against your own `dji_liveview.h`:
> `grep -n "LIVEVIEW_CAMERA_SOURCE\|LIVEVIEW_CAMERA_POSITION" $(find / -name dji_liveview.h 2>/dev/null)`

---

## 1. How the wrapper is organised (what your test output shows)

Each module is its own ROS 2 **lifecycle node** under `/wrapper`:

| Node | Owns |
|---|---|
| `/wrapper/camera_node` | camera settings/shoot/SD-card services |
| `/wrapper/liveview_node` | `camera_setup_streaming`, `main_camera_stream`, `fpv_camera_stream` |
| `/wrapper/perception_node` | `start_perception`, `perception_stereo_left/right_stream`, `perception_camera_parameters` |

Your run shows all three nodes in `get_state` -> `id=3 'active'`. So the publishers and services exist and are enabled. "No data" is therefore not a lifecycle problem.

The **topics and services are namespaced `/wrapper/psdk_ros2/...`**, because the nodes are launched in the `wrapper` namespace and the wrapper creates names like `psdk_ros2/...`.

Two facts from your output matter for everything below:

1. `perception_stereo_left/right_stream` were already running at **about 20 Hz with 0 subscribers**. DJI only delivers perception images after someone subscribes through the SDK, so `start_perception` had already been called earlier (by you, another script, or another session). Perception was streaming before your test started.
2. `fpv_camera_stream` and `main_camera_stream` had a publisher but never any messages. The liveview module publishes nothing until `camera_setup_streaming` is called with `start_stop: true`. Your script skipped that service ("Requires explicit hardware arguments"), so streaming was never started.

---

## 2. `camera_setup_streaming`

Type: `psdk_interfaces/srv/CameraSetupStreaming`
Node: `liveview_node`
Service: `/wrapper/psdk_ros2/camera_setup_streaming`

### 2.1 Interface

```
# request
uint8 payload_index 1     # E_DjiLiveViewCameraPosition (dji_liveview.h)
uint8 camera_source 0     # E_DjiLiveViewCameraSource   (dji_liveview.h)
bool  start_stop          # true = start, false = stop
bool  decoded_output 1    # true = decoded rgb8 images, false = raw H.264
---
bool success
```

### 2.2 Field values

**`payload_index`** (`E_DjiLiveViewCameraPosition`)

| Value | Meaning | Output topic |
|---|---|---|
| 1 | Payload port NO1 (the gimbal camera on the M4E: wide/tele cameras) | `main_camera_stream` |
| 2 | Payload port NO2 | not handled by the wrapper (see 2.4) |
| 3 | Payload port NO3 | not handled by the wrapper (see 2.4) |
| 7 | FPV camera | `fpv_camera_stream` |

**`camera_source`** (`E_DjiLiveViewCameraSource`): selects the lens or sensor within a multi-sensor payload.
- `0` is `DEFAULT` for every camera.
- DJI's public enum then lists 1/2/3 as wide/zoom/IR for H20/H20T, and the wrapper's lookup table also has M30/M3E/M3T entries.
- **The upstream wrapper table I could read does not list any Matrice 4E entries.** For the M4E's wide / medium tele / tele cameras, use `grep` on your own `dji_liveview.h` to find the real values. Start by testing 0, 1, 2 and compare the images you get.
- DJI's tutorial also notes that PSDK does not support simultaneous acquisition or switching of images from cameras with several light sources. DJI says switching is done in DJI Pilot. If `camera_source` 1/2 return the same image as 0, this is the likely reason. Check it with the capture script's output: three different sources should give three visibly different fields of view.

**`decoded_output`**
- `true`: the wrapper decodes H.264 on the Manifold and publishes `sensor_msgs/Image` with `encoding: rgb8`. This is what you want for images and PPM.
- `false`: the wrapper publishes the raw H.264 bytes inside a `sensor_msgs/Image` with `encoding: h264` (`width`/`height` unset). It cannot be viewed or converted to PPM without an external decoder.

### 2.3 What the service does (from `liveview.cpp`)

1. Stores `camera_source`, `decoded_output` and `payload_index` in module-wide state.
2. If `start_stop` is true:
   - `payload_index == 1` -> `start_camera_stream(...)` with the main-camera publisher.
   - `payload_index == 7` -> same with the FPV publisher.
   - If decoding, it initialises the per-position decoder, then calls `DjiLiveview_StartH264Stream(position, source, callback)`.
   - Returns `success = true` if DJI returned success.
3. If `start_stop` is false: calls `DjiLiveview_StopH264Stream(position, source)` and cleans up that position's decoder.

Frame headers: `frame_id` is `fpv_camera_link` for FPV, or a name derived from the source (for example `default_optical_link`) for the main camera. The QoS is `SensorDataQoS` (best effort).

### 2.4 Gotchas

- **Only `payload_index` 1 and 7 start a stream.** For 2 or 3, the code never assigns the success variable (uninitialised `bool`), so the response is unpredictable. Do not call those.
- **The decoded/encoded flag is global.** `decode_stream_` is one flag for the whole module, so mixing decoded and raw streams at the same time is not supported.
- **Stop with the same arguments you started with.** The stop path calls `DjiLiveview_StopH264Stream(payload_index, camera_source)`.
- **Switching cameras:** stop the current one first, then start the next.
- **QoS:** subscribers must use best-effort (sensor data) QoS. Reliable subscribers (some GUI tools, `image_view` defaults) can silently receive nothing.
- **Frame rate** depends on Manifold CPU/GPU load. The docs say so explicitly.
- **First frames:** the decoder needs an I-frame, so the first frame can take a second or two. Skip a few frames before you trust an image.

### 2.5 Command reference

```bash
# Start FPV (decoded)
ros2 service call /wrapper/psdk_ros2/camera_setup_streaming \
  psdk_interfaces/srv/CameraSetupStreaming \
  "{payload_index: 7, camera_source: 0, start_stop: true, decoded_output: true}"

# Check it
ros2 topic hz /wrapper/psdk_ros2/fpv_camera_stream
ros2 topic echo /wrapper/psdk_ros2/fpv_camera_stream --no-arr \
  --qos-reliability best_effort --once

# Stop it (same arguments, start_stop false)
ros2 service call /wrapper/psdk_ros2/camera_setup_streaming \
  psdk_interfaces/srv/CameraSetupStreaming \
  "{payload_index: 7, camera_source: 0, start_stop: false, decoded_output: true}"

# Main (payload) camera, source 0
ros2 service call /wrapper/psdk_ros2/camera_setup_streaming \
  psdk_interfaces/srv/CameraSetupStreaming \
  "{payload_index: 1, camera_source: 0, start_stop: true, decoded_output: true}"
ros2 topic hz /wrapper/psdk_ros2/main_camera_stream
```

Success looks like `success=True`. A `success=False` means DJI refused: check the wrapper's terminal log for `Failed to start camera streaming, error code: ...`.

---

## 3. `start_perception`

Type: `psdk_interfaces/srv/PerceptionStereoVisionSetup`
Node: `perception_node`
Service: `/wrapper/psdk_ros2/start_perception`

### 3.1 Interface

```
# request
string stereo_cameras_direction   # DOWN, FRONT, REAR, UP, LEFT, RIGHT (case-insensitive)
bool   start_stop                 # true = start, false = stop
---
bool   success
string message
```

Direction -> numeric index (as published in `PerceptionCameraParameters.stereo_cameras_direction`):

| String | Index |
|---|---|
| DOWN | 0 |
| FRONT | 1 |
| REAR | 2 |
| UP | 3 |
| LEFT | 4 |
| RIGHT | 5 |

### 3.2 Behaviour (from `perception.cpp`)

1. The string is upper-cased. An unknown string returns `success=false, message="Invalid direction string"`.
2. **Every call first unsubscribes all six directions** ("clear previous stream"). Only **one direction (one left+right pair) can stream at a time**. Switching direction = just call `start_perception` with the new direction. There is no need to stop the old one first.
3. On `start_stop: true`:
   - creates a **50 ms wall timer** that publishes `perception_camera_parameters` (so 20 Hz), and
   - calls `DjiPerception_SubscribePerceptionImage(<RECTIFY_direction>, callback)`.
4. Images arrive in `perception_image_callback`: the DJI `dataType` is odd for left cameras and even for right cameras. Left frames go to `perception_stereo_left_stream`, right frames to `perception_stereo_right_stream`. Both are `mono8` (rectified grayscale), `step = width`, `frame_id` = the `perception_camera_frame` parameter, and `SensorDataQoS`.
5. On `start_stop: false`: cancels the timer and unsubscribes that direction.

### 3.3 Topics

| Topic | Type | Notes |
|---|---|---|
| `/wrapper/psdk_ros2/perception_stereo_left_stream` | `sensor_msgs/Image` mono8 | about 20 Hz in your run |
| `/wrapper/psdk_ros2/perception_stereo_right_stream` | `sensor_msgs/Image` mono8 | about 20 Hz in your run |
| `/wrapper/psdk_ros2/perception_camera_parameters` | `psdk_interfaces/PerceptionCameraParameters` | reliable QoS, depth 10; 20 Hz timer, only while a stream was started |

`PerceptionCameraParameters`: `header`, `uint8 stereo_cameras_direction`, `float64[9] left_intrinsics`, `float64[9] right_intrinsics`, `float64[9] rotation_left_in_right`, `float64[3] translation_left_in_right`.

### 3.4 Gotchas

- **Never send `start_stop: false` before any start in the current wrapper process.** The stop branch calls `timer_->cancel()` on a timer that does not exist yet. That is a null dereference and can crash the whole wrapper process. Always start first, then stop.
- The stop branch sets `success = true` even if the SDK failed to unsubscribe.
- The parameters publisher does not stop publishing if `DjiPerception_GetStereoCameraParameters` fails: it logs `Get camera parameters failed` and still publishes the (zeroed) message.
- Perception and the DJI flight-assistant vision system share hardware. On some firmware, perception images are only available under conditions DJI sets (USB link to the Manifold, vision sensors enabled). If `success=false` with an SDK error code, check that first.

### 3.5 Command reference

```bash
ros2 service call /wrapper/psdk_ros2/start_perception \
  psdk_interfaces/srv/PerceptionStereoVisionSetup \
  "{stereo_cameras_direction: 'FRONT', start_stop: true}"

ros2 topic hz /wrapper/psdk_ros2/perception_stereo_left_stream
ros2 topic hz /wrapper/psdk_ros2/perception_stereo_right_stream
ros2 topic echo /wrapper/psdk_ros2/perception_camera_parameters --once

# switch direction (no stop needed)
ros2 service call /wrapper/psdk_ros2/start_perception \
  psdk_interfaces/srv/PerceptionStereoVisionSetup \
  "{stereo_cameras_direction: 'REAR', start_stop: true}"

# stop (only after a start!)
ros2 service call /wrapper/psdk_ros2/start_perception \
  psdk_interfaces/srv/PerceptionStereoVisionSetup \
  "{stereo_cameras_direction: 'REAR', start_stop: false}"
```

---

## 4. Answers to your five questions

### Q1. Why no data in `fpv_camera_stream`?
Because streaming was never started. The topic has a publisher (the lifecycle publisher is created and activated on `liveview_node`), but nothing publishes until `camera_setup_streaming` is called with `payload_index: 7, start_stop: true`. Your script lists that service but skips it. See 2.5 for the exact command.
If it still shows nothing after starting:
- (a) confirm `success=True` in the response and check the wrapper log for an error code;
- (b) wait a few seconds for the first I-frame;
- (c) make sure your subscriber uses best-effort QoS;
- (d) confirm `decoded_output: true`, otherwise you get `h264` bytes with no width/height.

### Q2. Why no data in `main_camera_stream`?
Same cause: `camera_setup_streaming` with `payload_index: 1` was never called. Additionally, `camera_source` selects which lens feeds the stream, and on the M4E the right value is not in the upstream table. Use the `grep` command at the top of this document to find the values for your build.

### Q3. Why no data in `perception_camera_parameters`?
For this topic `ros2 topic hz` printed `WARNING: topic [...] does not appear to be published yet`, i.e. no message arrived during the 10 s window. I can't tell the exact cause from the log alone (I have not run this on your hardware), so here are the candidates, ranked by what the source code makes plausible:

1. **The 20 Hz timer is not running.** It is created *only* inside `start_perception_cb` when `start_stop: true`. The stereo images were already flowing in your run, so perception had been subscribed earlier. If that happened without a matching timer (for example a stop call cancelled it, or the subscription came from another path), images flow but parameters do not. Re-calling `start_perception` with `start_stop: true` recreates the timer.
2. **Python message class not importable in that shell.** `ros2 topic hz` must import `psdk_interfaces.msg.PerceptionCameraParameters`; the Image topics only need `sensor_msgs`. (The script does source `/ros2_ws/install/setup.bash`, so this is less likely, but it is a 2-second check.) Test:
   ```bash
   python3 -c "from psdk_interfaces.msg import PerceptionCameraParameters; print('ok')"
   ```
   If this fails, the workspace overlay is not sourced in the shell (or `psdk_interfaces` Python typesupport was not built). Source `/ros2_ws/install/setup.bash` in the same shell, then retry.
3. **It is publishing zeros or failing to read DJI parameters.** If the wrapper log shows `Get camera parameters failed, Error code ...`, the topic still publishes, but with zeroed intrinsics.

Quick triage:
```bash
ros2 service call /wrapper/psdk_ros2/start_perception psdk_interfaces/srv/PerceptionStereoVisionSetup \
  "{stereo_cameras_direction: 'FRONT', start_stop: true}"
ros2 topic echo /wrapper/psdk_ros2/perception_camera_parameters --once
```

### Q4. Why does `/wrapper/perception_node/list_parameters` give an error?
It is most likely **not a perception_node problem**; it is your test script. Evidence:

- The same error text (`rcl node's context is invalid`) also appeared for `camera_node/get_available_transitions`, `camera_node/get_parameters` and `perception_node/get_parameter_types`. Other services on the very same nodes succeeded in the same run, so the nodes are healthy.
- The script wraps each call in `timeout 3`. A `ros2 service call` has to start Python, create a node, do DDS discovery and wait for the service. On a Jetson that is also decoding 20 Hz stereo this can easily exceed 3 s. `timeout` then sends SIGTERM, rclpy tears its context down mid-call, and prints exactly `failed to check service availability: rcl node's context is invalid`.
- The message also appears unindented, outside the `sed` block, because the script does not redirect stderr (`2>&1`).

Two related defects in the script worth fixing:
1. **The payload variable is never used.** `res=$(timeout ... ros2 service call "$service" "$stype")` omits `"$payload"`, so every call sends default (empty) fields. That is why the logs show `names=[]`, `prefixes=[]`, `depth=0`. The payload table is dead code.
2. **The timeout is too short.**

Fix:
```bash
res=$(timeout "$TIMEOUT_VAL" ros2 service call "$service" "$stype" "$payload" 2>&1)
```
with `TIMEOUT_VAL=15`, and add one retry. To confirm by hand (no timeout):
```bash
ros2 service call /wrapper/perception_node/list_parameters rcl_interfaces/srv/ListParameters "{prefixes: [], depth: 0}"
```
If that works, the node is fine. If DDS discovery is flaky, `ros2 daemon stop && ros2 daemon start` also helps.

### Q5. Command to capture PPM from all cameras and tar the result
See `capture_all_cameras.sh` (section 5).

---

## 5. The capture script

`capture_all_cameras.sh` drives the services itself, saves one frame per camera as a binary PPM (P6), writes a `manifest.csv` and `service_log.txt`, and finishes with a `.tar.gz`. It uses the helper `grab_ppm.py` (rclpy, best-effort QoS, skips the first 3 frames); keep both files in the same folder.

```bash
chmod +x capture_all_cameras.sh grab_ppm.py
./capture_all_cameras.sh
# optional
OUT_ROOT=/ros2_ws/captures GRAB_TIMEOUT=40 ./capture_all_cameras.sh
```

**Default job list (8 jobs)**, edit `JOBS=( ... )` at the top of the script:

| # | Service | Arguments |
|---|---|---|
| 1 | `camera_setup_streaming` | payload 7 (FPV), source 0 |
| 2 | `camera_setup_streaming` | payload 1, source 0 |
| 3 | `camera_setup_streaming` | payload 1, source 1 |
| 4 | `camera_setup_streaming` | payload 1, source 2 |
| 5-8 | `start_perception` | FRONT, REAR, LEFT, RIGHT |

I could not confirm from your message exactly which eight cameras you mean, so please check this list. Notes:
- The wrapper delivers **left and right** images for each perception direction, so the four perception jobs produce 8 files; with the 4 camera-stream jobs the tarball holds 12 PPMs. Add `DOWN` / `UP` to the list if you want them too.
- Verify the three payload `camera_source` numbers (see 2.2). If two sources return identical images, DJI is not switching lenses at that value.

**File naming** (matches the exact service call used):

```
NN_camera_setup_streaming_payload<idx>_source<src>_decoded1_<topic>.ppm
NN_start_perception_<DIRECTION>_<topic>.ppm
```
Examples:
```
01_camera_setup_streaming_payload7_source0_decoded1_fpv_camera_stream.ppm
02_camera_setup_streaming_payload1_source0_decoded1_main_camera_stream.ppm
05_start_perception_FRONT_perception_stereo_left_stream.ppm
05_start_perception_FRONT_perception_stereo_right_stream.ppm
```

**Format notes:** perception images are `mono8`; PPM is a colour format, so the grey value is written into R, G and B (valid P6, three times the size of a PGM). Camera-stream images are `rgb8` and are written as is.

**Not tested against hardware.** I have no ROS or drone in my sandbox. I verified the bash syntax and the PPM-writing code (rgb8, bgr8, mono8, padded rows) with synthetic image messages, but the service and topic behaviour is based on the source, not on running it on your Manifold. Run it once with a single job first if you want a safe check.

---

## Sources

- Upstream wrapper docs: https://umdlife.github.io/psdk_ros2/documentation/ThePSDKWrapper.html
- `liveview.cpp`: https://github.com/umdlife/psdk_ros2/blob/main/psdk_wrapper/src/modules/liveview.cpp
- `perception.cpp`: https://github.com/umdlife/psdk_ros2/blob/main/psdk_wrapper/src/modules/perception.cpp
- `perception.hpp`: https://github.com/umdlife/psdk_ros2/blob/main/psdk_wrapper/include/psdk_wrapper/modules/perception.hpp
- `CameraSetupStreaming.srv`: https://docs.ros.org/en/humble/p/psdk_interfaces/interfaces/srv/CameraSetupStreaming.html
- `PerceptionStereoVisionSetup.srv`: https://github.com/umdlife/psdk_ros2/blob/main/psdk_interfaces/srv/PerceptionStereoVisionSetup.srv
- `PerceptionCameraParameters.msg`: https://docs.ros.org/en/ros2_packages/humble/api/psdk_interfaces/msg/PerceptionCameraParameters.html
- DJI PSDK liveview reference: https://developer.dji.com/doc/payload-sdk-api-reference/en/practice/liveview.html
- DJI PSDK liveview tutorial: https://developer.dji.com/doc/payload-sdk-tutorial/en/function-set/advanced-function/liveview.html
- Wrapper `camera_source_str` table: https://docs.ros.org/en/humble/p/psdk_wrapper/generated/variable_psdk__wrapper__utils_8hpp_1aa3f2a7dc25f13d6772d2e870daeffcc7.html
