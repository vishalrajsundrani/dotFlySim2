#!/usr/bin/env python3
"""
camera_manager — one subscription per camera the operator has switched on.

WHAT IT IS FOR
==============
Rendering in this simulation is demand-driven. A camera sensor is
`always_on=false` in the composed model and its ros_gz_bridge row is
`lazy: true`, so Gazebo renders it only while something is subscribed
(SPIKE-1: 12 payload cameras cost 18.9% CPU switched off against a 17.1%
floor, and 106% with one subscriber).

"Something" is this node. It holds exactly the subscriptions walker has asked
for and no others, which makes "enable a camera" and "subscribe to a camera"
the same act. There is no per-camera switch anywhere in Gazebo to flip.

WHY THE CALLBACK DOES NOTHING
=============================
For most cameras the subscription IS the whole point -- it makes the sensor
render, and RViz (or a perception node, or rosbag) subscribes to the same ROS
topic to actually look at the frames. Copying the image here as well would
double the traffic for no one's benefit.

The exception is the payload lens feeding the wrapper surface: psdk_ros2
publishes ONE main_camera_stream, so whichever payload lens is designated
active is republished onto /drone/camera/active/image_raw, which is what the
bridge's main_camera_out route reads.

CONTROL
=======
    /walker/cameras/enabled   std_msgs/String, a JSON document:
        {"enabled": ["/drone/perception/fl/image_raw", ...],
         "active":  "/drone/camera/wide/videofhd/image_raw"}

    /drone/camera/select      std_msgs/String, a lens name (wide, medium_tele,
    /drone/camera/mode        std_msgs/String, photo, video_4k, video_fhd,
                              preview)

Sent whole rather than as deltas: walker knows the complete desired set, and a
node that rebuilds from the full set cannot drift out of step with the screen
the way an incremental protocol can after one dropped message.

The camera services publish select/mode exactly as they do on the aircraft,
and this node follows them for the active feed. It does NOT add a subscription
for a lens walkerd has not enabled: the render set belongs to walker, and a
service choosing an unrendered tier must not quietly raise the run's cost.
"""

from __future__ import annotations

import json

import rclpy
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy, qos_profile_sensor_data)
from sensor_msgs.msg import Image
from std_msgs.msg import String

CONTROL_TOPIC = "/walker/cameras/enabled"
ACTIVE_TOPIC = "/drone/camera/active/image_raw"
SELECT_TOPIC = "/drone/camera/select"
MODE_TOPIC = "/drone/camera/mode"

LENSES = ("wide", "medium_tele", "tele")

# The aircraft's service vocabulary ("video_4k") against the model's topic
# suffix ("video4k"). camera_setup_streaming publishes the first, the sensors
# are named with the second, and camera_switcher had the same table.
TIER_BY_MODE = {
    "photo": "",
    "video_4k": "video4k",
    "video4k": "video4k",
    "video_fhd": "videofhd",
    "videofhd": "videofhd",
    "preview": "preview",
}


def _topic_for(lens: str, tier: str) -> str:
    return (f"/drone/camera/{lens}/{tier}/image_raw" if tier
            else f"/drone/camera/{lens}/image_raw")


def _parse_active(topic: str) -> tuple[str, str]:
    """(lens, tier) from a payload topic, or ("", "") if it is not one."""
    parts = [p for p in topic.split("/") if p]
    # drone camera <lens> [tier] image_raw
    if len(parts) < 4 or parts[0] != "drone" or parts[1] != "camera":
        return "", ""
    lens = parts[2]
    tier = parts[3] if len(parts) >= 5 and parts[4] == "image_raw" else ""
    if parts[-1] != "image_raw" or lens not in LENSES:
        return "", ""
    return lens, tier


class CameraManager(Node):
    def __init__(self) -> None:
        super().__init__("walker_camera_manager")
        self._subs: dict[str, object] = {}
        self._active: str = ""
        self._lens: str = ""
        self._tier: str = ""

        # The wrapper's single payload stream. Created once: a publisher with
        # no subscribers costs nothing, and creating it on demand would race
        # the bridge's route coming up.
        self._active_pub = self.create_publisher(Image, ACTIVE_TOPIC,
                                                 qos_profile_sensor_data)

        # TRANSIENT_LOCAL, to match walkerd's latched publisher.
        #
        # A VOLATILE reader matches a TRANSIENT_LOCAL writer but receives no
        # HISTORY -- only samples published after it subscribed. This node is
        # started at the same moment the set is published, so with a volatile
        # subscription it reliably missed it and rendered nothing while walker
        # showed three cameras on. Matching the durability is what makes a set
        # chosen BEFORE the simulation started actually take effect.
        latched = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             history=HistoryPolicy.KEEP_LAST, depth=1)
        self.create_subscription(String, CONTROL_TOPIC, self._on_control, latched)

        # The payload's own controls. The aircraft's services publish these,
        # and camera_switcher used to be the only listener -- so once it
        # stopped being started, camera_setup_streaming, camera_set_optical_zoom
        # and the panels' lens/mode keys moved a state nobody read. Listening
        # here means the active feed follows them without a second node and
        # without a second publisher on ACTIVE_TOPIC.
        self.create_subscription(String, SELECT_TOPIC, self._on_select, 10)
        self.create_subscription(String, MODE_TOPIC, self._on_mode, 10)

        self.get_logger().info(
            f"camera manager ready; waiting for {CONTROL_TOPIC}")

    # ── control ──────────────────────────────────────────────────────────────

    def _on_control(self, msg: String) -> None:
        try:
            doc = json.loads(msg.data)
        except ValueError:
            self.get_logger().warning(f"ignoring malformed control: {msg.data[:80]}")
            return

        wanted = set(doc.get("enabled", []))
        chosen = doc.get("active", "") or ""
        lens, tier = _parse_active(chosen)
        if lens:
            self._lens, self._tier = lens, tier

        for topic in list(self._subs):
            if topic not in wanted:
                self.destroy_subscription(self._subs.pop(topic))
                self.get_logger().info(f"off  {topic}")

        for topic in sorted(wanted):
            if topic in self._subs:
                continue
            self._subs[topic] = self.create_subscription(
                Image, topic,
                (lambda m, t=topic: self._on_image(m, t)),
                qos_profile_sensor_data)
            self.get_logger().info(f"on   {topic}")

        # An active lens that is no longer rendering cannot feed anything.
        # Point at one that IS rendering rather than leaving the wrapper
        # stream silent because the operator switched the chosen lens off.
        if self._active and self._active not in self._subs:
            self._active = ""
        self._retarget()

        self.get_logger().info(
            f"{len(self._subs)} camera(s) rendering"
            + (f"; active payload lens {self._active}" if self._active else ""))

    # ── payload lens / mode ──────────────────────────────────────────────────

    def _on_select(self, msg: String) -> None:
        lens = msg.data.strip()
        if lens not in LENSES:
            self.get_logger().warning(
                f"unknown lens {lens!r}; choices: {', '.join(LENSES)}")
            return
        self._lens = lens
        self._retarget()

    def _on_mode(self, msg: String) -> None:
        mode = msg.data.strip()
        if mode not in TIER_BY_MODE:
            self.get_logger().warning(
                f"unknown mode {mode!r}; choices: "
                f"{', '.join(sorted(TIER_BY_MODE))}")
            return
        self._tier = TIER_BY_MODE[mode]
        self._retarget()

    def _retarget(self) -> None:
        """
        Point ACTIVE_TOPIC at the chosen lens, if that lens is rendering.

        walkerd owns the render set, so this node must not add a subscription
        here: doing so would quietly raise the run's rendering cost and make
        the camera screen disagree with the simulation. If the requested lens
        or tier is not among the enabled cameras, keep the previous feed and
        say which one was unavailable -- silence with no explanation is the
        failure this whole node exists to prevent.
        """
        if not self._lens:
            return
        wanted = _topic_for(self._lens, self._tier)
        if wanted in self._subs:
            self._set_active(wanted)
            return

        # The requested tier may not be rendered, but another tier of the same
        # lens may be. Following the lens is still better than ignoring the
        # command; the log says which topic is actually feeding the stream.
        same_lens = sorted(t for t in self._subs
                           if _parse_active(t)[0] == self._lens)
        if same_lens:
            self._set_active(same_lens[0])
            self.get_logger().warning(
                f"{wanted} is not rendering; active feed follows "
                f"{self._active} instead")
            return

        self.get_logger().warning(
            f"{wanted} is not rendering; enable that payload lens on walker's "
            f"camera screen. Keeping {self._active or 'no active feed'}")

    def _set_active(self, topic: str) -> None:
        if topic == self._active:
            return
        self._active = topic
        lens, tier = _parse_active(topic)
        if lens:
            self._lens, self._tier = lens, tier
        self.get_logger().info(f"active payload feed -> {topic}")

    def _on_image(self, msg: Image, topic: str) -> None:
        # Deliberately almost nothing: see the module docstring.
        if topic and topic == self._active:
            self._active_pub.publish(msg)


def main() -> None:
    rclpy.init()
    node = CameraManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
