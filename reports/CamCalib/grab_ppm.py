#!/usr/bin/env python3
"""Grab one frame from each given image topic and save it as a binary PPM (P6).

Usage: grab_ppm.py [--timeout SEC] [--skip N] TOPIC=OUTFILE [TOPIC=OUTFILE ...]

Supported encodings: rgb8, bgr8, mono8 (grey replicated into R,G,B).
Exit code 0 only if every requested topic was saved.
"""
import sys


def image_to_ppm_bytes(width, height, step, encoding, data):
    """Return P6 PPM bytes for a sensor_msgs/Image-like payload."""
    data = bytes(data)
    if encoding in ("rgb8", "bgr8"):
        bpp = 3
    elif encoding == "mono8":
        bpp = 1
    else:
        raise ValueError("unsupported encoding %r (need rgb8/bgr8/mono8; "
                         "h264 means decoded_output was false)" % encoding)
    if width <= 0 or height <= 0:
        raise ValueError("empty image (%dx%d)" % (width, height))
    if step < width * bpp:
        step = width * bpp
    if len(data) < step * (height - 1) + width * bpp:
        raise ValueError("data too short for %dx%d step %d" % (width, height, step))
    out = bytearray()
    for r in range(height):
        row = data[r * step: r * step + width * bpp]
        if encoding == "rgb8":
            out += row
        elif encoding == "bgr8":
            b = bytearray(row)
            b[0::3], b[2::3] = row[2::3], row[0::3]
            out += b
        else:  # mono8
            b = bytearray(width * 3)
            b[0::3] = row
            b[1::3] = row
            b[2::3] = row
            out += b
    return b"P6\n%d %d\n255\n" % (width, height) + bytes(out)


def main(argv):
    timeout, skip, pairs = 30.0, 3, []
    i = 0
    while i < len(argv):
        a = argv[i]
        if a == "--timeout":
            timeout = float(argv[i + 1]); i += 2
        elif a == "--skip":
            skip = int(argv[i + 1]); i += 2
        elif "=" in a:
            t, f = a.split("=", 1); pairs.append((t, f)); i += 1
        else:
            print("bad argument: %s" % a, file=sys.stderr); return 2
    if not pairs:
        print(__doc__); return 2

    import time
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image

    rclpy.init()
    node = Node("grab_ppm")
    state = {t: {"seen": 0, "done": False, "err": None, "file": f} for t, f in pairs}

    def make_cb(topic):
        def cb(msg):
            s = state[topic]
            if s["done"]:
                return
            s["seen"] += 1
            if s["seen"] <= skip:
                return
            try:
                ppm = image_to_ppm_bytes(msg.width, msg.height, msg.step,
                                         msg.encoding, msg.data)
                with open(s["file"], "wb") as fh:
                    fh.write(ppm)
                s["done"] = True
                print("saved %s (%dx%d %s)" % (s["file"], msg.width, msg.height,
                                              msg.encoding))
            except Exception as e:  # keep waiting only if it is not fatal
                s["err"] = str(e)
                s["done"] = True
        return cb

    subs = [node.create_subscription(Image, t, make_cb(t), qos_profile_sensor_data)
            for t, _ in pairs]
    end = time.time() + timeout
    while time.time() < end and not all(s["done"] for s in state.values()):
        rclpy.spin_once(node, timeout_sec=0.2)
    ok = True
    for t, s in state.items():
        if s["err"]:
            print("FAIL %s: %s" % (t, s["err"]), file=sys.stderr); ok = False
        elif not s["done"]:
            print("FAIL %s: no frame within %.0fs (%d seen)" % (t, timeout, s["seen"]),
                  file=sys.stderr); ok = False
    del subs
    node.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
