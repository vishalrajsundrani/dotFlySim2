#!/usr/bin/env python3
"""Extract trajectory-ready waypoints from the coverage-planner outputs.

The planner stores its result in ``outputs/helix/<mesh>/<run>/path.npz``:

    C              (N, 3)  camera positions, local frame, metres
    capture        (N,)    True where a photo is taken (a "waypoint")
    yaw, tilt      (N,)    camera heading / gimbal pitch, radians
    R              (N,3,3) world-to-camera rotation (rows = right, down, forward)
    aim            (N, 3)  look-at point in the same local frame
    clearance      (N,)    nearest steel distance, metres
    wire_clearance (N,)    nearest conductor / earthwire distance, metres
    reason         (N,)    0 = valid

This script turns that into CSV / JSON / NPZ files that are easy to load in a
trajectory optimiser.  It only needs numpy and pyyaml.

Usage (repo root):
    python3 waypoints/extract_waypoints.py
    python3 waypoints/extract_waypoints.py --runs lm3_sp3 lm3_ub
"""

from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
OUT = Path(__file__).resolve().parent

FRAME = {
    "origin": "tower base centre, ground level (z = 0)",
    "x": "along the transmission line",
    "y": "across the transmission line",
    "z": "up",
    "units": "metres",
    "yaw": "degrees, from +x towards +y (aircraft heading; roll locked)",
    "tilt": "degrees above horizontal, negative = down; gimbal range [-90, +35]",
}

# Published mid-evaluation flight assumptions (mid eval results/results.yaml).
TIMING = {
    "cruise_m_s": 3.0,
    "accel_m_s2": 2.0,
    "settle_s": 1.5,
    "photo_s": 1.0,
    "note": "reference only; the path.npz has geometry, not an optimised time profile",
}


def wrap_deg(a: np.ndarray) -> np.ndarray:
    """Wrap angles to (-180, 180]."""
    return (np.asarray(a) + 180.0) % 360.0 - 180.0


def trap_time(distance: float, v: float, a: float) -> float:
    """Time for a 1-D trapezoidal (or triangular) speed profile over `distance`."""
    if distance <= 0.0:
        return 0.0
    if distance < v * v / a:
        return 2.0 * math.sqrt(distance / a)
    return distance / v + v / a


def load_run(mesh: str, run: str) -> tuple[dict, dict]:
    folder = ROOT / "outputs" / "helix" / mesh / run
    path_file = folder / "path.npz"
    if not path_file.exists():
        raise FileNotFoundError(path_file)
    d = {k: np.asarray(v) for k, v in np.load(path_file).items()}
    metrics = {}
    if (folder / "metrics.yaml").exists():
        metrics = yaml.safe_load((folder / "metrics.yaml").read_text())
    return d, metrics


def derive(d: dict) -> dict:
    """Add the columns a trajectory tool usually wants."""
    C = np.asarray(d["C"], dtype=float)
    capture = np.asarray(d["capture"], dtype=bool)
    aim = np.asarray(d["aim"], dtype=float)
    n = len(C)

    seg = np.zeros(n)
    seg[1:] = np.linalg.norm(np.diff(C, axis=0), axis=1)
    cumulative = np.cumsum(seg)

    travel_heading = np.full(n, np.nan)
    travel_climb = np.full(n, np.nan)
    if n > 1:
        delta = np.diff(C, axis=0)
        travel_heading[1:] = np.degrees(np.arctan2(delta[:, 1], delta[:, 0]))
        horiz = np.linalg.norm(delta[:, :2], axis=1)
        travel_climb[1:] = np.degrees(np.arctan2(delta[:, 2], horiz))

    yaw_deg = wrap_deg(np.degrees(np.asarray(d["yaw"], dtype=float)))
    tilt_deg = np.degrees(np.asarray(d["tilt"], dtype=float))

    # Group photo poses that sit on top of each other (gimbal re-aims at one station).
    station = np.full(n, -1, dtype=int)
    sid = 0
    last = None
    for k in np.flatnonzero(capture):
        if last is None or np.linalg.norm(C[k] - C[last]) > 0.2:
            sid += 1
        station[k] = sid
        last = k

    photo_number = np.full(n, -1, dtype=int)
    photo_number[capture] = np.arange(1, capture.sum() + 1)

    return {
        "C": C,
        "capture": capture,
        "aim": aim,
        "yaw_deg": yaw_deg,
        "tilt_deg": tilt_deg,
        "R": np.asarray(d["R"], dtype=float),
        "clearance": np.asarray(d["clearance"], dtype=float),
        "wire_clearance": np.asarray(d["wire_clearance"], dtype=float),
        "reason": np.asarray(d["reason"], dtype=int),
        "leg_length": seg,
        "cumulative": cumulative,
        "travel_heading_deg": travel_heading,
        "travel_climb_deg": travel_climb,
        "station": station,
        "photo_number": photo_number,
    }


def row_for(k: int, x: dict, with_station: bool) -> dict:
    row = {
        "index": k,
        "kind": "photo" if x["capture"][k] else "transit",
        "photo_number": int(x["photo_number"][k]) if x["capture"][k] else "",
        "station_id": int(x["station"][k]) if (with_station and x["capture"][k]) else "",
        "x_m": round(float(x["C"][k, 0]), 4),
        "y_m": round(float(x["C"][k, 1]), 4),
        "z_m": round(float(x["C"][k, 2]), 4),
        "yaw_deg": round(float(x["yaw_deg"][k]), 3),
        "tilt_deg": round(float(x["tilt_deg"][k]), 3),
        "aim_x_m": round(float(x["aim"][k, 0]), 4),
        "aim_y_m": round(float(x["aim"][k, 1]), 4),
        "aim_z_m": round(float(x["aim"][k, 2]), 4),
        "leg_length_m": round(float(x["leg_length"][k]), 4),
        "cumulative_m": round(float(x["cumulative"][k]), 4),
        "travel_heading_deg": "" if np.isnan(x["travel_heading_deg"][k]) else round(float(x["travel_heading_deg"][k]), 3),
        "travel_climb_deg": "" if np.isnan(x["travel_climb_deg"][k]) else round(float(x["travel_climb_deg"][k]), 3),
        "steel_clearance_m": round(float(x["clearance"][k]), 4),
        "wire_clearance_m": round(float(x["wire_clearance"][k]), 4),
        "valid": int(x["reason"][k] == 0),
    }
    return row


def write_csv(path: Path, rows: list[dict], columns: list[str]) -> None:
    with path.open("w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=columns)
        w.writeheader()
        w.writerows(rows)


def json_safe(v):
    if isinstance(v, dict):
        return {str(k): json_safe(x) for k, x in v.items()}
    if isinstance(v, (list, tuple)):
        return [json_safe(x) for x in v]
    if isinstance(v, (np.floating, float)):
        return float(v)
    if isinstance(v, (np.integer, int)):
        return int(v)
    if isinstance(v, (np.bool_, bool)):
        return bool(v)
    return v


def write_outputs(outdir: Path, x: dict, all_rows: list[dict], photo_rows: list[dict], summary: dict) -> None:
    """Write path_waypoints.csv, photo_waypoints.csv, waypoints.npz, waypoints.json, summary.yaml."""
    outdir.mkdir(parents=True, exist_ok=True)

    columns = [
        "index", "kind", "photo_number", "station_id",
        "x_m", "y_m", "z_m", "yaw_deg", "tilt_deg",
        "aim_x_m", "aim_y_m", "aim_z_m",
        "leg_length_m", "cumulative_m", "travel_heading_deg", "travel_climb_deg",
        "steel_clearance_m", "wire_clearance_m", "valid",
    ]
    write_csv(outdir / "path_waypoints.csv", all_rows, columns)

    photo_cols = columns + ["distance_from_previous_photo_m", "yaw_change_deg", "tilt_change_deg"]
    prev = None
    for r in photo_rows:
        k = int(r["index"])
        if prev is None:
            r["distance_from_previous_photo_m"] = ""
            r["yaw_change_deg"] = ""
            r["tilt_change_deg"] = ""
        else:
            r["distance_from_previous_photo_m"] = round(float(np.linalg.norm(x["C"][k] - x["C"][prev])), 4)
            r["yaw_change_deg"] = round(float(wrap_deg(x["yaw_deg"][k] - x["yaw_deg"][prev])), 3)
            r["tilt_change_deg"] = round(float(x["tilt_deg"][k] - x["tilt_deg"][prev]), 3)
        prev = k
    write_csv(outdir / "photo_waypoints.csv", photo_rows, photo_cols)

    # Convenient NumPy arrays for a trajectory script.
    np.savez(
        outdir / "waypoints.npz",
        C=x["C"], capture=x["capture"], yaw_deg=x["yaw_deg"], tilt_deg=x["tilt_deg"],
        aim=x["aim"], R=x["R"], clearance=x["clearance"], wire_clearance=x["wire_clearance"],
        reason=x["reason"], leg_length=x["leg_length"], cumulative=x["cumulative"],
        station=x["station"], photo_number=x["photo_number"],
    )

    payload = {
        "summary": json_safe(summary),
        "waypoints": [json_safe(r) for r in all_rows],
    }
    with (outdir / "waypoints.json").open("w") as fh:
        json.dump(payload, fh, indent=2)
    with (outdir / "summary.yaml").open("w") as fh:
        yaml.safe_dump(json_safe(summary), fh, sort_keys=False)


def export_path(mesh: str, run: str, outdir: Path) -> dict:
    d, metrics = load_run(mesh, run)
    x = derive(d)

    columns = [
        "index", "kind", "photo_number", "station_id",
        "x_m", "y_m", "z_m", "yaw_deg", "tilt_deg",
        "aim_x_m", "aim_y_m", "aim_z_m",
        "leg_length_m", "cumulative_m", "travel_heading_deg", "travel_climb_deg",
        "steel_clearance_m", "wire_clearance_m", "valid",
    ]
    all_rows = [row_for(k, x, True) for k in range(len(x["C"]))]
    photo_rows = [all_rows[k] for k in np.flatnonzero(x["capture"])]

    path_metrics = metrics.get("path", {})
    cov = metrics.get("coverage", {})
    safety = metrics.get("safety", {})
    summary = {
        "source": {
            "mesh": mesh,
            "run": run,
            "path_file": str((ROOT / "outputs" / "helix" / mesh / run / "path.npz").relative_to(ROOT)),
            "preset": metrics.get("inputs", {}).get("preset", mesh.split("_5cm")[0]),
        },
        "frame": FRAME,
        "counts": {
            "path_points": int(len(x["C"])),
            "photo_waypoints": int(x["capture"].sum()),
            "transit_points": int((~x["capture"]).sum()),
            "photo_stations_within_0p2m": int(len(set(x["station"][x["capture"]]))),
        },
        "coverage": {
            "external_area_m2": cov.get("total_area_m2"),
            "seen_area_m2": round(float(cov.get("total_area_m2", 0.0) * cov.get("seen_area_frac_of_reachable", 0.0)), 3)
            if cov.get("total_area_m2") is not None else None,
            "fraction_of_external_surface": cov.get("seen_area_frac_of_reachable"),
            "by_orientation": cov.get("by_orientation_frac_of_reachable"),
        },
        "path": {
            "length_m": path_metrics.get("length_m"),
            "flight_time_flythrough_min": path_metrics.get("flight_time_min"),
            "capture_points": path_metrics.get("capture_points"),
            "height_min_m": path_metrics.get("height_min_m"),
            "height_max_m": path_metrics.get("height_max_m"),
            "turns_over_90_deg": path_metrics.get("corners_over_90deg"),
            "min_steel_clearance_m": safety.get("min_steel_clearance_m"),
            "min_wire_clearance_m": safety.get("min_wire_clearance_m"),
            "min_earthwire_clearance_m": safety.get("min_earthwire_clearance_m"),
            "all_clear": safety.get("all_clear"),
        },
        "timing_reference": TIMING,
        "notes": [
            "The first and last points are inspection-path endpoints, not the take-off pad.",
            "Photo poses can repeat a station with a different gimbal aim; station_id groups those within 0.2 m.",
            "The path is already checked against steel, conductors and the earthwire.",
        ],
    }
    write_outputs(outdir, x, all_rows, photo_rows, summary)
    return summary


def export_folder(folder: Path, outdir: Path) -> dict:
    """Extract waypoints from an existing helix output folder that contains path.npz.

    Example folder: outputs/helix/p132_pk_5cm/lm4_b
    """
    folder = Path(folder).expanduser().resolve()
    path_file = folder / "path.npz"
    if not path_file.exists():
        raise FileNotFoundError(f"{path_file} does not exist")

    d = {k: np.asarray(v) for k, v in np.load(path_file).items()}
    metrics = {}
    mf = folder / "metrics.yaml"
    if mf.exists():
        try:
            metrics = yaml.safe_load(mf.read_text()) or {}
        except Exception:
            metrics = {}
    x = derive(d)

    columns = [
        "index", "kind", "photo_number", "station_id",
        "x_m", "y_m", "z_m", "yaw_deg", "tilt_deg",
        "aim_x_m", "aim_y_m", "aim_z_m",
        "leg_length_m", "cumulative_m", "travel_heading_deg", "travel_climb_deg",
        "steel_clearance_m", "wire_clearance_m", "valid",
    ]
    all_rows = [row_for(k, x, True) for k in range(len(x["C"]))]
    photo_rows = [all_rows[k] for k in np.flatnonzero(x["capture"])]

    path_metrics = metrics.get("path", {})
    cov = metrics.get("coverage", {})
    safety = metrics.get("safety", {})
    inputs = metrics.get("inputs", {}) if isinstance(metrics.get("inputs"), dict) else {}
    preset = inputs.get("preset")
    mesh_name = f"{preset}_5cm" if preset else None
    # Fall back to detecting the tower name from the folder path.
    if mesh_name is None:
        text = str(folder).lower()
        for t in ("p220_pk", "p132_pk"):
            if t in text:
                mesh_name = f"{t}_5cm"
                break
    summary = {
        "source": {
            "mesh": mesh_name,
            "run": folder.name,
            "path_file": str(path_file.relative_to(ROOT)) if path_file.is_relative_to(ROOT) else str(path_file),
            "preset": inputs.get("preset"),
        },
        "frame": FRAME,
        "counts": {
            "path_points": int(len(x["C"])),
            "photo_waypoints": int(x["capture"].sum()),
            "transit_points": int((~x["capture"]).sum()),
            "photo_stations_within_0p2m": int(len(set(x["station"][x["capture"]]))),
        },
        "coverage": {
            "external_area_m2": cov.get("total_area_m2"),
            "seen_area_m2": round(float(cov.get("total_area_m2", 0.0) * cov.get("seen_area_frac_of_reachable", 0.0)), 3)
            if cov.get("total_area_m2") is not None else None,
            "fraction_of_external_surface": cov.get("seen_area_frac_of_reachable"),
            "by_orientation": cov.get("by_orientation_frac_of_reachable"),
        },
        "path": {
            "length_m": path_metrics.get("length_m"),
            "flight_time_flythrough_min": path_metrics.get("flight_time_min"),
            "capture_points": path_metrics.get("capture_points"),
            "height_min_m": path_metrics.get("height_min_m"),
            "height_max_m": path_metrics.get("height_max_m"),
            "turns_over_90_deg": path_metrics.get("corners_over_90deg"),
            "min_steel_clearance_m": safety.get("min_steel_clearance_m"),
            "min_wire_clearance_m": safety.get("min_wire_clearance_m"),
            "min_earthwire_clearance_m": safety.get("min_earthwire_clearance_m"),
            "all_clear": safety.get("all_clear"),
        },
        "timing_reference": TIMING,
        "notes": [
            "The first and last points are inspection-path endpoints, not the take-off pad.",
            "Photo poses can repeat a station with a different gimbal aim; station_id groups those within 0.2 m.",
            "The path is already checked against steel, conductors and the earthwire.",
        ],
    }
    write_outputs(outdir, x, all_rows, photo_rows, summary)
    return summary


def order_setcover(points: np.ndarray, start: np.ndarray) -> np.ndarray:
    """Nearest-neighbour + 2-opt order of photo poses, starting at `start`."""
    n = len(points)
    allp = np.vstack([start[None], points])
    D = np.linalg.norm(allp[:, None] - allp[None], axis=2)

    # nearest neighbour from the pad (index 0)
    left = set(range(1, n + 1))
    tour = [0]
    while left:
        k = min(left, key=lambda j: D[tour[-1], j])
        tour.append(k)
        left.remove(k)

    # open-path 2-opt, keeping the pad first
    def cost(t):
        return float(sum(D[t[i], t[i + 1]] for i in range(len(t) - 1)))

    improved = True
    while improved:
        improved = False
        for i in range(1, len(tour) - 1):
            for j in range(i + 1, len(tour)):
                cand = tour[:i] + tour[i:j + 1][::-1] + tour[j + 1:]
                if cost(cand) + 1e-9 < cost(tour):
                    tour = cand
                    improved = True
                    break
            if improved:
                break
    return np.asarray(tour[1:], dtype=int) - 1  # drop the pad, back to point indices


def export_setcover(mesh: str, run: str, outdir: Path) -> dict:
    vp_file = ROOT / "outputs" / "viewpoints" / mesh / run / "viewpoints.npz"
    vis_file = ROOT / "outputs" / "viewpoints" / mesh / run / "visibility.npz"
    sol_file = ROOT / "outputs" / "setcover" / mesh / run / "solution.npz"
    if not (vp_file.exists() and vis_file.exists() and sol_file.exists()):
        raise FileNotFoundError(f"{vp_file}, {vis_file} or {sol_file}")
    vp = dict(np.load(vp_file))
    vis = dict(np.load(vis_file))
    sol = dict(np.load(sol_file))
    chosen = np.asarray(sol["chosen"], dtype=int)

    # `chosen` indexes the rows of the visibility matrix (valid viewpoints only),
    # not the full candidate array in viewpoints.npz.  Map each row back.
    row_to_candidate = np.full(len(vis["vp_C"]), -1, dtype=int)
    valid = np.flatnonzero(np.asarray(vp["row"]) >= 0)
    row_to_candidate[np.asarray(vp["row"])[valid]] = valid
    cand = row_to_candidate[chosen]
    if np.any(cand < 0):
        raise ValueError("set-cover row has no matching candidate viewpoint")

    C = np.asarray(vis["vp_C"], dtype=float)[chosen]
    R = np.asarray(vis["vp_R"], dtype=float)[chosen]
    yaw = wrap_deg(np.degrees(np.asarray(vp["yaw"], dtype=float)[cand]))
    tilt = np.degrees(np.asarray(vp["tilt"], dtype=float)[cand])
    patch = np.asarray(vis["vp_patch"], dtype=int)[chosen]
    clearance = np.asarray(vp["clearance"], dtype=float)[cand]
    wire = np.asarray(vp["wire_clearance"], dtype=float)[cand]

    # The aim point is the patch this viewpoint was built for.
    patches_file = ROOT / "outputs" / "patches" / mesh / "full" / "B_outward" / "patches.npz"
    if patches_file.exists():
        patch_pos = np.asarray(np.load(patches_file)["position"], dtype=float)
        aim = patch_pos[patch]
    else:
        aim = C + 12.0 * R[:, 2, :]

    pad = np.array([0.0, -30.0, 0.0])
    order = order_setcover(C, pad)
    C, R, yaw, tilt, patch = C[order], R[order], yaw[order], tilt[order], patch[order]
    clearance, wire, aim = clearance[order], wire[order], aim[order]
    chosen = chosen[order]

    seg = np.zeros(len(C))
    seg[1:] = np.linalg.norm(np.diff(C, axis=0), axis=1)
    cum = np.cumsum(seg)
    np.savez(
        outdir / "waypoints.npz",
        C=C, capture=np.ones(len(C), dtype=bool), yaw_deg=yaw, tilt_deg=tilt,
        aim=aim, R=R, clearance=clearance, wire_clearance=wire,
        photo_number=np.arange(1, len(C) + 1), station=np.arange(1, len(C) + 1),
        leg_length=seg, cumulative=cum,
    )
    rows = []
    for k in range(len(C)):
        rows.append({
            "order": k + 1,
            "viewpoint_row": int(chosen[k]),
            "x_m": round(float(C[k, 0]), 4),
            "y_m": round(float(C[k, 1]), 4),
            "z_m": round(float(C[k, 2]), 4),
            "yaw_deg": round(float(yaw[k]), 3),
            "tilt_deg": round(float(tilt[k]), 3),
            "aimed_patch": int(patch[k]),
            "leg_length_m": round(float(seg[k]), 4),
            "cumulative_m": round(float(cum[k]), 4),
            "steel_clearance_m": round(float(clearance[k]), 4),
            "wire_clearance_m": round(float(wire[k]), 4),
        })
    outdir.mkdir(parents=True, exist_ok=True)
    write_csv(outdir / "photo_waypoints.csv", rows, list(rows[0].keys()))

    metrics_file = ROOT / "outputs" / "setcover" / mesh / run / "metrics.yaml"
    met = yaml.safe_load(metrics_file.read_text()) if metrics_file.exists() else {}
    summary = {
        "source": {
            "mesh": mesh,
            "run": run,
            "viewpoints_file": str(vp_file.relative_to(ROOT)),
            "solution_file": str(sol_file.relative_to(ROOT)),
        },
        "frame": FRAME,
        "counts": {"photo_waypoints": int(len(C)), "path_points": int(len(C))},
        "coverage": {
            "coverable_patches": met.get("universe", {}).get("coverable_patches"),
            "coverable_area_m2": met.get("universe", {}).get("coverable_vec_area_m2"),
            "fraction_of_coverable_patches": 1.0,
            "fraction_of_external_surface": None,
        },
        "path": {
            "length_m": round(float(cum[-1]), 3),
            "note": "straight-line order from the pad; legs are NOT safety-checked",
        },
        "notes": [
            "This is the minimum set-cover photo set, not a flyable route.",
            "It covers 100% of the patches reachable under the 10 m steel clearance and 1.5 mm/px GSD limit.",
            "Straight legs between these poses can pass through steel or conductors; route them before flying.",
            "Order is nearest-neighbour + 2-opt from the pad (0, -30, 0); no return-to-pad leg is included.",
        ],
    }
    with (outdir / "summary.yaml").open("w") as fh:
        yaml.safe_dump(json_safe(summary), fh, sort_keys=False)
    with (outdir / "waypoints.json").open("w") as fh:
        json.dump({"summary": json_safe(summary), "waypoints": rows}, fh, indent=2)
    return summary


def plot_overview(mesh: str, run: str, outdir: Path) -> None:
    """Quick 3-D / top / side sanity plot of the path and its photo poses."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    d, _ = load_run(mesh, run)
    x = derive(d)
    C, cap = x["C"], x["capture"]

    fig = plt.figure(figsize=(11, 9))
    ax = fig.add_subplot(2, 2, 1, projection="3d")
    ax.plot(C[:, 0], C[:, 1], C[:, 2], color="0.55", lw=1, label="path")
    ax.scatter(C[cap, 0], C[cap, 1], C[cap, 2], c="tab:red", s=18, label="photo pose")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_zlabel("z (m)")
    ax.set_title("3-D")
    ax.legend(loc="upper left", fontsize=8)

    for k, (a, b, title) in enumerate([(0, 1, "top (x-y)"), (0, 2, "front (x-z)"), (1, 2, "side (y-z)")]):
        ax = fig.add_subplot(2, 2, k + 2)
        ax.plot(C[:, a], C[:, b], color="0.55", lw=1)
        ax.scatter(C[cap, a], C[cap, b], c="tab:red", s=18)
        ax.set_xlabel("xyz"[a] + " (m)")
        ax.set_ylabel("xyz"[b] + " (m)")
        ax.set_title(title)
        ax.set_aspect("equal", adjustable="datalim")
        ax.grid(alpha=0.3)
    fig.suptitle(f"{mesh} / {run}: {int(cap.sum())} photo poses, {len(C)} path points")
    fig.tight_layout()
    fig.savefig(outdir / "overview.png", dpi=150)
    plt.close(fig)


def plot_overview_folder(folder: Path, outdir: Path) -> None:
    """Quick 3-D / top / side sanity plot for an existing output folder."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    folder = Path(folder).expanduser().resolve()
    path_file = folder / "path.npz"
    d = {k: np.asarray(v) for k, v in np.load(path_file).items()}
    x = derive(d)
    C, cap = x["C"], x["capture"]
    run = folder.name

    fig = plt.figure(figsize=(11, 9))
    ax = fig.add_subplot(2, 2, 1, projection="3d")
    ax.plot(C[:, 0], C[:, 1], C[:, 2], color="0.55", lw=1, label="path")
    ax.scatter(C[cap, 0], C[cap, 1], C[cap, 2], c="tab:red", s=18, label="photo pose")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_zlabel("z (m)")
    ax.set_title("3-D")
    ax.legend(loc="upper left", fontsize=8)

    for k, (a, b, title) in enumerate([(0, 1, "top (x-y)"), (0, 2, "front (x-z)"), (1, 2, "side (y-z)")]):
        ax = fig.add_subplot(2, 2, k + 2)
        ax.plot(C[:, a], C[:, b], color="0.55", lw=1)
        ax.scatter(C[cap, a], C[cap, b], c="tab:red", s=18)
        ax.set_xlabel("xyz"[a] + " (m)")
        ax.set_ylabel("xyz"[b] + " (m)")
        ax.set_title(title)
        ax.set_aspect("equal", adjustable="datalim")
        ax.grid(alpha=0.3)
    fig.suptitle(f"{run}: {int(cap.sum())} photo poses, {len(C)} path points")
    fig.tight_layout()
    fig.savefig(outdir / "overview.png", dpi=150)
    plt.close(fig)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--mesh", default="p132_pk_5cm")
    ap.add_argument("--runs", nargs="+", default=["lm3_sp3", "lm3_ub"])
    ap.add_argument(
        "--folder",
        help="path to an existing helix output folder that contains path.npz "
        "(e.g. outputs/helix/p132_pk_5cm/lm4_b). Overrides --runs/--mesh.",
    )
    ap.add_argument("--setcover-run", default="outward_patch_gsd1.5_w10")
    ap.add_argument("--skip-setcover", action="store_true")
    ap.add_argument("--plot", action="store_true", help="write an overview.png for each helix run")
    args = ap.parse_args()

    if args.folder:
        outdir = OUT / ("folder_" + Path(args.folder).name)
        s = export_folder(args.folder, outdir)
        c = s["coverage"]
        p = s["path"]
        print(f"{s['source']['run']}: {s['counts']['photo_waypoints']} photo waypoints / "
              f"{s['counts']['path_points']} path points, {p['length_m']} m, "
              f"coverage {c['fraction_of_external_surface']:.1%} -> {outdir}")
        if args.plot:
            plot_overview_folder(args.folder, outdir)
            print(f"  plot -> {outdir / 'overview.png'}")
        return

    for run in args.runs:
        outdir = OUT / run
        s = export_path(args.mesh, run, outdir)
        c = s["coverage"]
        p = s["path"]
        print(f"{run}: {s['counts']['photo_waypoints']} photo waypoints / {s['counts']['path_points']} path points, "
              f"{p['length_m']} m, coverage {c['fraction_of_external_surface']:.1%} -> {outdir}")
        if args.plot:
            plot_overview(args.mesh, run, outdir)
            print(f"  plot -> {outdir / 'overview.png'}")

    if not args.skip_setcover:
        outdir = OUT / ("setcover_" + args.setcover_run)
        s = export_setcover(args.mesh, args.setcover_run, outdir)
        print(f"setcover: {s['counts']['photo_waypoints']} photo waypoints, "
              f"{s['coverage']['coverable_area_m2']} m^2 coverable -> {outdir}")


if __name__ == "__main__":
    main()
