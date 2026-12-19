#!/usr/bin/env python3
"""
Regenerate config/rviz/cameras.rviz from the current drone composition.

Run this after adding or renaming a camera in a drone's model, or after
changing a lens resolution.  The catalogue comes from walkerd/cameras.py so the
RViz control panel, walker's camera screen and the simulation itself all
describe the same sensors.

The generated file carries one Image display per camera, all DISABLED -- an
enabled Image display subscribes, and subscribing is what makes the lazy Gazebo
camera render.  The header records every sensor's resolution and marginal cost
so the camera switch is also a cost table.

    # inside the container, from the repository root:
    python3 tools/gen_rviz_cameras.py > config/rviz/cameras.rviz
    # or directly into the mounted config:
    python3 tools/gen_rviz_cameras.py -o /home/developer/ws/config/rviz/cameras.rviz
"""
from __future__ import annotations

import argparse
import os
import sys

import yaml

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                "..", "walkerd"))
sys.path.insert(0, "/home/developer/ws/src/walkerd")
import cameras  # noqa: E402

WRAPPER_STREAMS = [
    ("main_camera_stream",
     "/wrapper/psdk_ros2/main_camera_stream",
     "payload active feed (follows the selected payload lens)"),
    ("fpv_camera_stream",
     "/wrapper/psdk_ros2/fpv_camera_stream",
     "FPV payload stream (optional, 5 Hz cap)"),
    ("perception_stereo_left_stream",
     "/wrapper/psdk_ros2/perception_stereo_left_stream",
     "chosen perception direction, left eye"),
    ("perception_stereo_right_stream",
     "/wrapper/psdk_ros2/perception_stereo_right_stream",
     "chosen perception direction, right eye"),
]

RESOLUTION_NOTE = {
    "video4k": "4K",
    "videofhd": "FHD",
    "preview": "preview",
}


def _image_display(name: str, topic: str, enabled: bool = False) -> dict:
    return {
        "Class": "rviz_default_plugins/Image",
        "Name": name,
        "Enabled": bool(enabled),
        "Max Value": 1,
        "Median window": 5,
        "Min Value": 0,
        "Normalize Range": True,
        "Queue Size": 5,
        "Topic": {
            "Value": topic,
            "Reliability Policy": "Best Effort",
            "Durability Policy": "Volatile",
            "History Policy": "Keep Last",
            "Depth": 5,
        },
    }


def build_config(drone: str = "") -> tuple[dict, list[dict]]:
    cat = cameras.catalogue(drone)
    payload = [c for c in cat if c.get("group") == "payload"]
    vision = [c for c in cat if c.get("group") == "vision"]
    other = [c for c in cat if c.get("group") not in ("payload", "vision")]

    displays: list[dict] = [
        {
            "Class": "rviz_default_plugins/Grid",
            "Name": "World \u00b7 Grid",
            "Enabled": True,
            "Cell Size": 5,
            "Plane Cell Count": 40,
            "Color": "100; 100; 100",
            "Alpha": 0.4,
        },
        {
            "Class": "rviz_default_plugins/TF",
            "Name": "World \u00b7 TF",
            "Enabled": True,
            "Marker Scale": 2,
            "Show Names": True,
            "Show Axes": True,
            "Show Arrows": True,
            "Frame Timeout": 15,
        },
    ]

    ordered = payload + vision + other
    for entry in ordered:
        mpix = entry.get("mpix_s", 0.0)
        label = entry.get("label") or entry.get("sensor", "?")
        group = entry.get("group", "camera")
        name = f"Cameras \u00b7 {group} \u00b7 {label} \u00b7 {mpix:.1f} MP/s"
        displays.append(_image_display(name, entry["topic"]))

    for short, topic, _why in WRAPPER_STREAMS:
        displays.append(
            _image_display(f"Cameras \u00b7 wrapper \u00b7 {short}", topic)
        )

    config = {
        "Panels": [
            {
                "Class": "rviz_common/Displays",
                "Name": "Displays",
                "Property Tree Widget": {
                    "Expanded": [],
                    "Splitter Ratio": 0.5,
                },
            },
            {"Class": "rviz_common/Views", "Name": "Views"},
            {"Class": "walker_rviz_panel/WalkerPanel", "Name": "Walker"},
        ],
        "Visualization Manager": {
            "Class": "",
            "Displays": displays,
            "Global Options": {
                "Background Color": "48; 48; 48",
                "Fixed Frame": "map",
                "Frame Rate": 30,
            },
            "Tools": [
                {"Class": "rviz_default_plugins/Interact"},
                {"Class": "rviz_default_plugins/MoveCamera"},
                {"Class": "rviz_default_plugins/Select"},
                {"Class": "rviz_default_plugins/FocusCamera"},
                {"Class": "rviz_default_plugins/Measure"},
            ],
            "Value": True,
            "Views": {
                "Current": {
                    "Class": "rviz_default_plugins/Orbit",
                    "Distance": 12.0,
                    "Focal Point": {"X": 0.0, "Y": 0.0, "Z": 0.0},
                    "Name": "Current View",
                    "Near Clip Distance": 0.01,
                    "Pitch": 0.6,
                    "Target Frame": "<Fixed Frame>",
                    "Value": "Orbit (rviz)",
                    "Yaw": 0.8,
                },
            },
        },
        "Window Geometry": {
            "Height": 900,
            "Width": 1400,
            "Displays": {"collapsed": False},
            "Views": {"collapsed": False},
        },
    }
    return config, cat


def header(cat: list[dict], drone: str) -> str:
    total = sum(float(c.get("mpix_s", 0.0)) for c in cat)
    payload = [c for c in cat if c.get("group") == "payload"]
    vision = [c for c in cat if c.get("group") == "vision"]
    lines = [
        "# GENERATED by tools/gen_rviz_cameras.py. Do not edit by hand.",
        "#",
        "# One Image display per camera the current composition carries, all",
        "# disabled, plus separate disabled wrapper-stream displays.",
        "#",
        "# WHY THEY ARE ALL OFF",
        "# Rendering is demand-driven in this simulation: every camera sensor is",
        "# always_on=false and its bridge row is lazy, so Gazebo renders a lens",
        "# only while something subscribes. An RViz Image display subscribes when",
        "# it is enabled, which makes this file a camera CONTROL panel as much as",
        "# a viewer -- tick a display to render that lens; untick it to release",
        "# the GPU time.",
        "#",
        f"# All {len(cat)} camera displays on at once would be about {total:.0f} MP/s.",
        "# Enable one lens at a time, preferably a preview or the wide FHD tier.",
        f"# Payload lenses: {len(payload)} (three lenses x four tiers). "
        f"Perception fisheyes: {len(vision)} (six lenses, shared across directions).",
        "#",
        "# EVERY DISPLAY IS BEST EFFORT. Image streams are SensorDataQoS; a",
        "# reliable subscriber never matches them and shows an empty panel with no",
        "# error at all.",
        "#",
    ]
    if drone:
        lines.append(f"# Catalogue requested for drone: {drone}")
    lines.append("# Sensor catalogue (label | topic | detail | MP/s):")
    for c in cat:
        lines.append(
            f"#   {c.get('group', '?'):7s} {c.get('label', c.get('sensor', '?')):22s} "
            f"{c.get('topic', ''):56s} {c.get('detail', '')}"
        )
    lines.append("#")
    for short, topic, why in WRAPPER_STREAMS:
        lines.append(f"#   wrapper {short:32s} {topic:56s} {why}")
    lines.append("#")
    return "\n".join(lines) + "\n"


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--drone", default="",
        help="drone model name; defaults to the live composition or m4e",
    )
    parser.add_argument(
        "-o", "--output", default="-",
        help="output path (default stdout; use config/rviz/cameras.rviz)",
    )
    args = parser.parse_args(argv)
    config, cat = build_config(args.drone)
    body = yaml.safe_dump(config, sort_keys=False, default_flow_style=False,
                          allow_unicode=True)
    text = header(cat, args.drone) + body
    if args.output in ("-", ""):
        sys.stdout.write(text)
    else:
        with open(args.output, "w", encoding="utf-8") as fh:
            fh.write(text)
        print(f"wrote {args.output}: {len(cat)} camera displays, all disabled",
              file=sys.stderr)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
