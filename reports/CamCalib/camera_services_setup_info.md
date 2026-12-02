# Comprehensive Technical Manual: DJI PSDK ROS 2 Wrapper Video Streaming and Perception Submodules

---

## 1. Executive Summary & System Architecture

The `psdk_ros2` wrapper package provides a robust bridge between DJI's Payload SDK (PSDK) and Robot Operating System 2 (ROS 2) environments. Operating within containerized edge compute architectures (such as NVIDIA Jetson systems running `tegra-ubuntu`), this wrapper exposes hardware payloads—including multi-sensor cameras, gimbals, liveview streaming pipelines, and onboard perception sensors—as native ROS 2 nodes, topics, services, and actions.

Because DJI payload hardware relies on strict initialization sequences and lifecycle states, raw video and perception data are not published immediately upon container startup. Hardware access must be explicitly configured, negotiated, and activated through dedicated ROS 2 lifecycle states and control services.

This manual provides an exhaustive operational reference for two core control interfaces:

1. **`/wrapper/psdk_ros2/camera_setup_streaming`**: Manages the underlying RTSP/SDK stream socket initialization, target selection, and decoding profiles for optical payloads.
2. **Perception Lifecycle Control (`/wrapper/perception_node` services)**: Manages the initialization, state transitions, and activation of stereo vision streams (`perception_stereo_left_stream`, `perception_stereo_right_stream`) and calibration parameters.

---

## 2. Service Reference I: `/wrapper/psdk_ros2/camera_setup_streaming`

### 2.1 Service Definition & Interface Specification

* **Service Name**: `/wrapper/psdk_ros2/camera_setup_streaming`
* **Service Type**: `psdk_interfaces/srv/CameraSetupStreaming`
* **Module Owner**: `LiveviewModule` / `CameraModule`
* **Purpose**: Instructs the PSDK bridge to negotiate a video stream connection with a specific payload slot, enabling the publishing of raw, encoded, or decoded frames to ROS 2 topics such as `/wrapper/psdk_ros2/main_camera_stream` or `/wrapper/psdk_ros2/fpv_camera_stream`.

### 2.2 Detailed Input Parameters

The request structure of `psdk_interfaces/srv/CameraSetupStreaming` requires specific payload identifiers and stream configurations mapping directly to DJI's underlying PSDK data structures (`dji_liveview.h` and associated camera control headers).

| Field Name | Data Type | Default / Range | Description & Operational Notes |
| --- | --- | --- | --- |
| `payload_index` | `uint8` | `1` (Typical primary port) / `0` - `2` | Identifies the physical payload mounting port on the aircraft (e.g., Slot 1 for primary gimbal, Slot 2 for secondary/top mount). Corresponds to enum `E_DjiLiveViewCameraPosition`. |
| `camera_source` *(if supported)* | `uint8` | `0` (Zoom), `1` (Wide), `2` (Infrared), `3` (FPV) | Selects which optical sensor stream to open when dealing with multi-sensor payloads like the Zenmuse H20/H20T series. |
| `enable_stream` *(if exposed)* | `boolean` | `true` / `false` | Toggles the hardware streaming pipeline session open (`true`) or closed (`false`). |

### 2.3 Execution Lifecycle & Operational Mechanics

When `camera_setup_streaming` is invoked:

1. **SDK Handshake**: The wrapper communicates via inter-process hooks with the DJI bridge daemon to request stream allocation.
2. **Socket Opening**: Opens the network socket or hardware DMA buffer designated for liveview imagery.
3. **Publisher Registration**: Instantiates or un-pauses the ROS 2 publisher on the targeted stream topic with matching Quality of Service (QoS) profiles (`BEST_EFFORT` reliability).

### 2.4 Command-Line and Scripted Usage Examples

#### Manual CLI Invocation

To execute a standard stream setup call targeting payload index `1`:

```bash
ros2 service call /wrapper/psdk_ros2/camera_setup_streaming psdk_interfaces/srv/CameraSetupStreaming "{payload_index: 1}"

```

#### Programmatic Invocation via Python (`rclpy`)

```python
import rclpy
from rclpy.node import Node
from psdk_interfaces.srv import CameraSetupStreaming

class StreamClient(Node):
    def __init__(self):
        super().__init__('camera_stream_client')
        self.client = self.create_client(CameraSetupStreaming, '/wrapper/psdk_ros2/camera_setup_streaming')
        while not self.client.wait_for_service(timeout_sec=2.0):
            self.get_logger().info('Service not available, waiting again...')
        self.req = CameraSetupStreaming.Request()

    def send_request(self, payload_idx=1):
        self.req.payload_index = payload_idx
        return self.client.call_async(self.req)

def main():
    rclpy.init()
    node = StreamClient()
    future = node.send_request(1)
    rclpy.spin_until_future_complete(node, future)
    response = future.result()
    node.get_logger().info(f"Stream setup response received: {response}")
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

```

### 2.5 Troubleshooting Common Failures

* **Service Timeout**: Occurs if the parent `camera_node` or `liveview_node` is unconfigured. Verify that the node has transitioned to `active` before calling stream setup.
* **Incompatible QoS Warnings**: If subscribers report missing messages, ensure subscriptions are initialized with `qos_profile_sensor_data` (Best Effort reliability) to match the PSDK driver publisher output.

---

## 3. Service Reference II: Perception Subsystem Management (`/wrapper/perception_node`)

Unlike standard stateless service endpoints, DJI's perception module is engineered around standard **ROS 2 Lifecycle Nodes** (`rclcpp_lifecycle`). The perception subsystem controls stereoscopic camera streams (`perception_stereo_left_stream`, `perception_stereo_right_stream`) and calibration parameters.

### 3.1 Lifecycle States & Architecture

The perception node (`/wrapper/perception_node`) moves through a strict deterministic state machine:

1. **`unconfigured`**: Initial state upon launch. Hardware drivers are closed; no topics publish.
2. **`inactive`**: Configured state. Memory is allocated, parameters are bound, but publishers remain silent.
3. **`active`**: Fully operational state. Stereoscopic pipelines process hardware frames and publish to ROS 2 topics.
4. **`finalized` / `shutdown**`: Terminal cleanup states.

### 3.2 Associated Perception Services

To interact with the perception node, you use the lifecycle transition and inspection services attached to its namespace:

* `/wrapper/perception_node/get_state` (`lifecycle_msgs/srv/GetState`)
* `/wrapper/perception_node/change_state` (`lifecycle_msgs/srv/ChangeState`)
* `/wrapper/perception_node/get_available_states` (`lifecycle_msgs/srv/GetAvailableStates`)
* `/wrapper/perception_node/get_available_transitions` (`lifecycle_msgs/srv/GetAvailableTransitions`)

### 3.3 Detailed Input Parameters for State Transitions (`lifecycle_msgs/srv/ChangeState`)

| Field Name | Data Type | Valid Values / IDs | Description |
| --- | --- | --- | --- |
| `transition.id` | `uint8` | `1` (Configure)<br>

<br>`3` (Activate)<br>

<br>`4` (Deactivate)<br>

<br>`5` (Cleanup)<br>

<br>`6` (Shutdown) | Numeric identifier for the target state transition command. |
| `transition.label` | `string` | `'configure'`<br>

<br>`'activate'`<br>

<br>`'deactivate'`<br>

<br>`'cleanup'`<br>

<br>`'shutdown'` | Human-readable string matching the transition ID. |

### 3.4 Step-by-Step Transition Workflow

#### Step 1: Query Current State

Before modifying state, verify the node's current status:

```bash
ros2 service call /wrapper/perception_node/get_state lifecycle_msgs/srv/GetState

```

*Expected Response (when idle):* `current_state=state(id=1, label='unconfigured')`

#### Step 2: Configure the Perception Node (Unconfigured $\rightarrow$ Inactive)

```bash
ros2 service call /wrapper/perception_node/change_state lifecycle_msgs/srv/ChangeState "{transition: {id: 1, label: 'configure'}}"

```

#### Step 3: Activate the Perception Node (Inactive $\rightarrow$ Active)

This triggers the underlying PSDK stereo sensors to begin outputting frame streams:

```bash
ros2 service call /wrapper/perception_node/change_state lifecycle_msgs/srv/ChangeState "{transition: {id: 3, label: 'activate'}}"

```

---

## 4. End-to-End Integration Workflow: Streaming & Perception Pipeline

To achieve full perception and optical awareness, execute the following orchestrated sequence:

1. **Verify Node States**: Ensure all wrapper nodes (`camera_node`, `liveview_node`, `perception_node`) are reachable.
2. **Transition Lifecycle Nodes**: Move each node from `unconfigured` to `active` using `ChangeState`.
3. **Initialize Streaming**: Call `camera_setup_streaming` for optical zoom/wide feeds.
4. **Verify Topic Frequencies**: Use zero-dependency sampling scripts to confirm that streams publish at operational rates (~20–30 Hz).
5. **Capture & Archive**: Record frames or extract snapshots (`.ppm`/`.png`) for downstream processing or calibration.

---

## 5. Verification & Snapshot Capture Script (Zero-Dependency Python Implementation)

The following production-ready script captures synchronized frames from the main camera and stereo left/right perception streams, packages them into a tar archive, and requires no external libraries outside of standard ROS 2 Python bindings (`rclpy`, `sensor_msgs`).

```python
#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from rclpy.qos import qos_profile_sensor_data
import tarfile
import os

class PSDKStreamArchiver(Node):
    def __init__(self):
        super().__init__('psdk_stream_archiver')
        self.targets = {
            'main_camera.ppm': '/wrapper/psdk_ros2/main_camera_stream',
            'stereo_left.ppm': '/wrapper/psdk_ros2/perception_stereo_left_stream',
            'stereo_right.ppm': '/wrapper/psdk_ros2/perception_stereo_right_stream'
        }
        self.captured = {fname: False for fname in self.targets}
        
        for filename, topic_name in self.targets.items():
            self.create_subscription(
                Image,
                topic_name,
                lambda msg, f=filename: self.image_callback(msg, f),
                qos_profile_sensor_data
            )
        self.get_logger().info("Listening for PSDK streams with SensorData QoS...")

    def image_callback(self, msg, filename):
        if not self.captured[filename]:
            try:
                width, height = msg.width, msg.height
                encoding = msg.encoding.lower()
                data = msg.data
                
                with open(filename, 'wb') as f:
                    if 'bgr8' in encoding:
                        f.write(f"P6\n{width} {height}\n255\n".encode('ascii'))
                        arr = bytearray(data)
                        for i in range(0, len(arr) - 2, 3):
                            arr[i], arr[i+2] = arr[i+2], arr[i]
                        f.write(arr)
                    elif 'mono8' in encoding:
                        f.write(f"P5\n{width} {height}\n255\n".encode('ascii'))
                        f.write(bytes(data))
                    else:
                        f.write(f"P6\n{width} {height}\n255\n".encode('ascii'))
                        f.write(bytes(data))
                        
                self.get_logger().info(f"Successfully captured and written: {filename}")
                self.captured[filename] = True
            except Exception as e:
                self.get_logger().error(f"Failed to process {filename}: {e}")
            
            if all(self.captured.values()):
                archive_name = "psdk_frames_archive.tar"
                self.get_logger().info(f"All streams acquired. Packing into {archive_name}...")
                with tarfile.open(archive_name, "w") as archive:
                    for fname in self.targets.keys():
                        if os.path.exists(fname):
                            archive.add(fname)
                self.get_logger().info("Archive generation complete. Shutting down node.")
                rclpy.shutdown()

def main(args=None):
    rclpy.init(args=args)
    node = PSDKStreamArchiver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()

```
