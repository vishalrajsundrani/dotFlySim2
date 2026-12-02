#!/usr/bin/env python3
"""Interactive 3-D viewer for a waypoints.npz file and an optional trajectory.

The viewer runs locally in a web browser.  It starts with *no* file required:
open the browser, then use the "Browse waypoints" button to load a
``.npz`` and/or the "Browse trajectory" button to load a trajectory CSV
(e.g. ``trajectory/trajectory.csv``).  Waypoints and trajectory can be loaded
independently or together.  The tower (if a display STL is available) is drawn
with everything else; every waypoint is a sphere, and clicking a sphere draws
that waypoint's camera frustum as a highlighted 3-D trapezoid.

Usage (from anywhere):
    python3 visualize_waypoints/visualize_waypoints.py
    python3 visualize_waypoints/visualize_waypoints.py waypoints/lm3_sp3/waypoints.npz
    python3 visualize_waypoints/visualize_waypoints.py --npz ... --mesh data/meshes/p132_pk_5cm_display.stl

The script serves the viewer on 127.0.0.1 and opens the default browser.
Press Ctrl+C in the terminal to stop the server.

Expected arrays in the .npz (only C is required):
    C              (N, 3)  camera positions, local metres
    capture        (N,)    True at photo waypoints
    yaw_deg/tilt_deg (N,)  heading / gimbal pitch in degrees
    yaw/tilt       (N,)    same, in radians (if the *_deg keys are absent)
    R              (N,3,3) world-to-camera rotation (rows = right, down, forward)
    aim            (N, 3)  look-at points
    clearance      (N,)    nearest steel distance
    wire_clearance (N,)    nearest conductor / earthwire distance
    photo_number   (N,)    1..N for photo points
    leg_length     (N,), cumulative (N,), station (N,)

Expected columns in the trajectory CSV (as produced by
trajectory/csv_to_trajectory.py):
    t_s, x_m, y_m, z_m, vx_mps, vy_mps, vz_mps, speed_mps,
    ax_mps2, ay_mps2, az_mps2, accel_along_mps2, ... distance_m, take_photo, photo_number
"""

from __future__ import annotations

import argparse
import csv
import functools
import html
import io
import json
import math
import re
import struct
import time
import webbrowser
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse, parse_qs

import numpy as np

try:
    import yaml
except Exception:  # pyyaml is no longer strictly needed (kept for compat)
    yaml = None

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
TEMPLATE = HERE / "viewer_template.html"
VENDOR = HERE / "vendor"
VIEWER = HERE / "viewer.html"

# Hardcoded tower display mesh that is always rendered with the viewer.
TOWER_MESH = HERE / "tower_display.stl"

# ---------------------------------------------------------------------------
# Shared app state (read / updated by the HTTP request handlers)
# ---------------------------------------------------------------------------
STATE = {
    "waypoints": None,          # source label shown in the UI
    "trajectory": None,         # parsed trajectory dict (JSON-serialisable)
    "trajectory_source": None,  # label for the loaded trajectory
    "mesh": None,               # pre-built tower mesh dict (reused across loads)
    "payload": None,            # last payload written into viewer.html
}


# ---------------------------------------------------------------------------
# Loading
# ---------------------------------------------------------------------------
def rotation_from_yaw_tilt(yaw_rad: np.ndarray, tilt_rad: np.ndarray) -> np.ndarray:
    """Same convention as src/camera.py: rows are camera right, down, forward."""
    yaw_rad, tilt_rad = np.broadcast_arrays(np.asarray(yaw_rad, float), np.asarray(tilt_rad, float))
    z = np.stack([np.cos(tilt_rad) * np.cos(yaw_rad),
                  np.cos(tilt_rad) * np.sin(yaw_rad),
                  np.sin(tilt_rad)], axis=-1)
    x = np.stack([np.sin(yaw_rad), -np.cos(yaw_rad), np.zeros_like(yaw_rad)], axis=-1)
    y = np.cross(z, x)
    return np.stack([x, y, z], axis=-2)


def load_waypoints_from_dict(d: dict, source: str | None) -> dict:
    """Validate and normalise the arrays of an already-loaded .npz archive."""
    if "C" not in d:
        raise ValueError("the .npz has no 'C' array (camera positions)")
    C = np.asarray(d["C"], dtype=float)
    if C.ndim != 2 or C.shape[1] != 3:
        raise ValueError(f"C must have shape (N, 3), got {C.shape}")
    n = len(C)

    # Rotation: use R when present, otherwise build it from yaw/tilt.
    if "R" in d:
        R = np.asarray(d["R"], dtype=float)
        if R.shape != (n, 3, 3):
            raise ValueError(f"R must have shape ({n}, 3, 3), got {R.shape}")
    else:
        if "yaw_deg" in d:
            yaw = np.radians(np.asarray(d["yaw_deg"], dtype=float))
        elif "yaw" in d:
            yaw = np.asarray(d["yaw"], dtype=float)
        else:
            yaw = np.zeros(n)
        if "tilt_deg" in d:
            tilt = np.radians(np.asarray(d["tilt_deg"], dtype=float))
        elif "tilt" in d:
            tilt = np.asarray(d["tilt"], dtype=float)
        else:
            tilt = np.zeros(n)
        R = rotation_from_yaw_tilt(yaw, tilt)

    forward = R[:, 2, :]
    if "yaw_deg" in d:
        yaw_deg = np.asarray(d["yaw_deg"], dtype=float)
    elif "yaw" in d:
        yaw_deg = np.degrees(np.asarray(d["yaw"], dtype=float))
    else:
        yaw_deg = np.degrees(np.arctan2(forward[:, 1], forward[:, 0]))
    if "tilt_deg" in d:
        tilt_deg = np.asarray(d["tilt_deg"], dtype=float)
    elif "tilt" in d:
        tilt_deg = np.degrees(np.asarray(d["tilt"], dtype=float))
    else:
        tilt_deg = np.degrees(np.arcsin(np.clip(forward[:, 2], -1, 1)))

    # Aim points.
    if "aim" in d:
        aim = np.asarray(d["aim"], dtype=float)
        if aim.shape != (n, 3):
            raise ValueError(f"aim must have shape ({n}, 3), got {aim.shape}")
    else:
        aim = C + 12.0 * forward

    # Photo mask.
    if "capture" in d:
        capture = np.asarray(d["capture"]).astype(bool)
    elif "photo_number" in d:
        capture = np.asarray(d["photo_number"], dtype=float) > 0
    else:
        capture = np.ones(n, dtype=bool)

    if "photo_number" in d:
        photo_number = np.asarray(d["photo_number"], dtype=int)
    else:
        photo_number = np.full(n, -1, dtype=int)
        photo_number[capture] = np.arange(1, int(capture.sum()) + 1)

    def optional(name: str):
        return np.asarray(d[name], dtype=float) if name in d else None

    clearance = optional("clearance")
    wire = optional("wire_clearance")
    leg = optional("leg_length")
    cumulative = optional("cumulative")
    station = optional("station")

    if leg is None:
        leg = np.zeros(n)
        leg[1:] = np.linalg.norm(np.diff(C, axis=0), axis=1)
    if cumulative is None:
        cumulative = np.cumsum(leg)

    return {
        "C": C, "R": R, "yaw_deg": yaw_deg, "tilt_deg": tilt_deg, "aim": aim,
        "capture": capture, "photo_number": photo_number,
        "clearance": clearance, "wire": wire, "leg": leg,
        "cumulative": cumulative, "station": station,
    }


def load_waypoints(path: Path) -> dict:
    """Load a .npz file from disk."""
    return load_waypoints_from_dict(dict(np.load(path, allow_pickle=False)), str(path))


# ---------------------------------------------------------------------------
# Optional tower mesh
# ---------------------------------------------------------------------------
def load_stl(path: Path) -> np.ndarray:
    """Read a binary or ASCII STL and return an (n, 3, 3) float32 triangle array."""
    raw = path.read_bytes()
    looks_ascii = raw[:5].lower() == b"solid" and b"facet" in raw[:4096].lower()
    if not looks_ascii and len(raw) >= 84:
        n = struct.unpack_from("<I", raw, 80)[0]
        if n > 0 and len(raw) >= 84 + n * 50:
            rec = np.frombuffer(raw, dtype=np.uint8, count=n * 50, offset=84).reshape(n, 50)
            tri = rec[:, 12:48].copy().view("<f4").reshape(n, 3, 3)
            return tri.astype(np.float32)

    text = raw.decode("ascii", errors="ignore")
    vals = re.findall(r"vertex\s+([-+0-9.eE]+)\s+([-+0-9.eE]+)\s+([-+0-9.eE]+)", text)
    if not vals:
        raise ValueError(f"{path} is not a readable STL file")
    arr = np.asarray(vals, dtype=np.float32)
    n = len(arr) // 3
    return arr[: n * 3].reshape(n, 3, 3)


def load_tower_mesh(mesh_arg: str | None, enabled: bool) -> dict | None:
    """Load the tower display mesh into a JSON-serialisable dict.

    By default the mesh bundled with the viewer (``visualize_waypoints/
    tower_display.stl``) is always used, so the same tower is rendered every
    time.  ``--mesh`` overrides it; ``--no-mesh`` disables it.
    """
    if not enabled:
        return None
    path = Path(mesh_arg).expanduser() if mesh_arg else TOWER_MESH
    if not path.is_absolute():
        path = (Path.cwd() / path).resolve()
    if not path.exists():
        print(f"Tower mesh not found: {path}; rendering without a tower.")
        return None
    return build_mesh_dict(path)


def build_mesh_dict(mesh_path: Path | None) -> dict | None:
    """Load an STL (if any) into a JSON-serialisable mesh dict for the viewer."""
    if mesh_path is None:
        return None
    tri = load_stl(mesh_path)
    # The display meshes are small (~17k triangles).  Guard against huge ones.
    if len(tri) > 200_000:
        tri = tri[:: max(1, len(tri) // 200_000)]
    return {
        "name": mesh_path.name,
        "triangles": int(len(tri)),
        "positions": np.round(tri.reshape(-1), 4).tolist(),
    }


# ---------------------------------------------------------------------------
# Trajectory CSV (produced by trajectory/csv_to_trajectory.py)
# ---------------------------------------------------------------------------
def load_trajectory(csv_bytes: bytes) -> dict | None:
    """Parse a trajectory CSV into a JSON-serialisable dict.

    Returns None when the file is empty.  Raises ValueError on bad input.
    """
    text = csv_bytes.decode("utf-8")
    reader = csv.DictReader(io.StringIO(text))
    rows = list(reader)
    if not rows:
        return None

    def col(name: str, default: float = 0.0) -> list[float]:
        out = []
        for r in rows:
            try:
                out.append(float(r.get(name) or default))
            except (TypeError, ValueError):
                out.append(default)
        return out

    ax = col("ax_mps2")
    ay = col("ay_mps2")
    az = col("az_mps2")
    accel = [math.sqrt(a * a + b * b + c * c) for a, b, c in zip(ax, ay, az)]

    photo_number = []
    for r in rows:
        try:
            photo_number.append(float(r.get("photo_number") or 0.0))
        except (TypeError, ValueError):
            photo_number.append(0.0)

    return {
        "t": col("t_s"),
        "x": col("x_m"),
        "y": col("y_m"),
        "z": col("z_m"),
        "speed": col("speed_mps"),
        "accel": accel,
        "distance": col("distance_m"),
        "take_photo": col("take_photo"),
        "photo_number": photo_number,
    }


# ---------------------------------------------------------------------------
# Payload
# ---------------------------------------------------------------------------
def finite_round(x, digits=4, default=0.0):
    v = float(x)
    return round(v, digits) if math.isfinite(v) else default


def round_list(a, digits=4):
    return np.round(np.nan_to_num(np.asarray(a, dtype=float), nan=0.0, posinf=0.0, neginf=0.0), digits).tolist()


def empty_payload() -> dict:
    return {
        "title": "Waypoint viewer",
        "source": None,
        "camera": {"hfov_deg": 27.774, "vfov_deg": 21.01},
        "points": [],
        "mesh": None,
    }


def make_payload(source: str | None, data: dict, mesh: dict | None) -> dict:
    n = len(data["C"])
    points = []
    for i in range(n):
        p = data
        item = {
            "i": i,
            "p": round_list(p["C"][i]),
            "photo": bool(p["capture"][i]),
            "photo_number": int(p["photo_number"][i]) if p["capture"][i] else None,
            "yaw": finite_round(p["yaw_deg"][i]),
            "tilt": finite_round(p["tilt_deg"][i]),
            "aim": round_list(p["aim"][i]),
            "R": round_list(p["R"][i].reshape(-1), 5),
            "leg": finite_round(p["leg"][i]),
            "cumulative": finite_round(p["cumulative"][i]),
            "station": int(p["station"][i]) if p["station"] is not None else None,
            "clear": None if p["clearance"] is None else finite_round(p["clearance"][i]),
            "wire": None if p["wire"] is None else finite_round(p["wire"][i]),
        }
        points.append(item)

    title = source or "Waypoint viewer"
    return {
        "title": title,
        "source": source,
        "camera": {"hfov_deg": 27.774, "vfov_deg": 21.01},
        "points": points,
        "mesh": mesh,
    }


# ---------------------------------------------------------------------------
# HTML generation
# ---------------------------------------------------------------------------
def build_viewer_html(payload: dict) -> None:
    """Render viewer.html from the template with the payload embedded."""
    if not TEMPLATE.exists():
        raise FileNotFoundError(f"Missing template: {TEMPLATE}")
    template = TEMPLATE.read_text()
    body = json.dumps(payload, separators=(",", ":"), allow_nan=False).replace("</", "<\\/")
    viewer_html = template.replace("__TITLE__", html.escape(payload.get("title") or "Waypoint viewer")).replace("__DATA__", body)
    VIEWER.write_text(viewer_html)


# ---------------------------------------------------------------------------
# Server
# ---------------------------------------------------------------------------
class QuietHandler(SimpleHTTPRequestHandler):
    def log_message(self, *args):  # keep the terminal clean
        pass


class ViewerHandler(QuietHandler):
    """Static file server plus a few JSON endpoints for in-app browsing."""

    def _json(self, code: int, obj: dict) -> None:
        body = json.dumps(obj).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self) -> None:
        p = urlparse(self.path)
        if p.path == "/status":
            return self._json(200, {
                "waypoints": STATE["waypoints"],
                "trajectory": STATE["trajectory_source"],
            })
        if p.path == "/trajectory-data":
            if STATE["trajectory"] is None:
                return self._json(404, {"error": "no trajectory loaded"})
            return self._json(200, STATE["trajectory"])
        super().do_GET()

    def do_POST(self) -> None:
        p = urlparse(self.path)
        try:
            length = int(self.headers.get("Content-Length", 0))
        except ValueError:
            length = 0
        body = self.rfile.read(length)

        if p.path == "/upload-waypoints":
            return self._upload_waypoints(body)
        if p.path == "/upload-trajectory":
            return self._upload_trajectory(body)
        return self._json(404, {"error": "unknown endpoint"})

    # -- upload handlers ----------------------------------------------------
    def _upload_waypoints(self, body: bytes):
        qs = parse_qs(urlparse(self.path).query)
        filename = (qs.get("name") or [None])[0]

        try:
            d = dict(np.load(io.BytesIO(body), allow_pickle=False))
        except Exception as exc:
            return self._json(400, {"error": f"not a valid .npz: {exc}"})
        try:
            data = load_waypoints_from_dict(d, "uploaded")
        except Exception as exc:
            return self._json(400, {"error": str(exc)})

        source = filename or "Uploaded waypoints.npz"
        # The tower mesh is hardcoded and always available in STATE["mesh"].
        mesh_dict = STATE["mesh"]

        payload = make_payload(source, data, mesh_dict)
        build_viewer_html(payload)
        STATE["waypoints"] = source
        STATE["payload"] = payload
        print(f"Loaded {len(data['C'])} waypoints from {source}")
        if mesh_dict is not None:
            print(f"  tower mesh: {mesh_dict['name']}")
        return self._json(200, {"ok": True, "waypoints": source})

    def _upload_trajectory(self, body: bytes):
        try:
            traj = load_trajectory(body)
        except Exception as exc:
            return self._json(400, {"error": str(exc)})
        if traj is None:
            return self._json(400, {"error": "empty trajectory file"})

        STATE["trajectory"] = traj
        STATE["trajectory_source"] = "Uploaded trajectory.csv"
        print(f"Loaded trajectory with {len(traj['x'])} samples from {STATE['trajectory_source']}")
        return self._json(200, {"ok": True, "trajectory": STATE["trajectory_source"]})


def serve(viewer: Path, host: str, port: int, open_browser: bool) -> None:
    handler = functools.partial(ViewerHandler, directory=str(HERE))
    httpd = ThreadingHTTPServer((host, port), handler)
    actual_port = httpd.server_address[1]
    url = f"http://{host}:{actual_port}/{viewer.name}?v={int(time.time())}"

    print()
    print("Waypoint viewer running:")
    print(f"  {url}")
    print("Press Ctrl+C to stop.")
    if open_browser:
        if not webbrowser.open(url):
            print("Could not open a browser automatically; open the URL above manually.")

    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print("\nStopping viewer.")
    finally:
        httpd.server_close()


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("npz", nargs="?", help="path to waypoints.npz (optional; the browser starts empty otherwise)")
    ap.add_argument("--npz", dest="npz_opt", help="same as the positional path")
    ap.add_argument("--mesh", help="optional tower display STL (auto-detected from summary.yaml)")
    ap.add_argument("--no-mesh", action="store_true", help="do not draw a tower mesh")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=0, help="0 = pick a free port")
    ap.add_argument("--no-browser", action="store_true", help="print the URL instead of opening a browser")
    args = ap.parse_args()

    npz_path = None
    if args.npz_opt or args.npz:
        npz_path = Path(args.npz_opt or args.npz).expanduser()
        npz_path = npz_path.resolve()
        if not npz_path.exists():
            print(f"File not found: {npz_path}")
            raise SystemExit(1)

    for asset in ("three.min.js", "OrbitControls.js"):
        if not (VENDOR / asset).exists():
            print(f"Missing {VENDOR / asset}; the viewer needs the vendored Three.js files.")
            raise SystemExit(1)

    # Load the hardcoded tower mesh (unless --no-mesh was passed)
    mesh_dict = load_tower_mesh(args.mesh, not args.no_mesh)
    STATE["mesh"] = mesh_dict

    if npz_path is not None:
        data = load_waypoints(npz_path)
        STATE["waypoints"] = str(npz_path)
        payload = make_payload(f"{npz_path.parent.name} / {npz_path.name}", data, mesh_dict)
        print(f"Loaded {len(data['C'])} points from {npz_path}")
        print(f"  photo waypoints: {int(data['capture'].sum())}, transit points: {int((~data['capture']).sum())}")
        if mesh_dict is not None:
            print(f"  tower mesh: {mesh_dict['name']}")
        else:
            print("  tower mesh: none (use --mesh to add one)")
    else:
        payload = empty_payload()
        print("Waypoint viewer starting with no file loaded.")
        print("  Use 'Browse waypoints (npz)' in the app to load a .npz")
        print("  Use 'Browse trajectory (csv)' to load a trajectory CSV")
        if mesh_dict is not None:
            print(f"  tower mesh: {mesh_dict['name']} (always rendered)")
        elif not args.no_mesh:
            print("  tower mesh: none (--mesh overrides, --no-mesh disables)")

    STATE["payload"] = payload
    build_viewer_html(payload)

    serve(VIEWER, args.host, args.port, not args.no_browser)


if __name__ == "__main__":
    main()
