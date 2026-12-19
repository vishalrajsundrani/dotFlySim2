#!/usr/bin/env python3
"""
compare_trajectory.py - compare the trajectory that was given with the flight
that was actually recorded, in numbers and graphs.

Inputs
  trajectory/trajectory.csv          the planner's timed reference path
  records/<name>.csv                 the mission's per-tick recording

The recording and the trajectory are both interpreted in the local tower frame:
x east, y north, z up.  The tower offset (default tower_1 = 60, 0, 0) is
estimated from the recording unless --tower-east/--tower-north are supplied.

Outputs (default: records/<record-stem>_analysis/)
  comparison_summary.txt             human-readable report
  comparison_metrics.json            the same numbers, machine-readable
  comparison_samples.csv             one row per FOLLOW tick, with all errors
  01_xy_path.png                     top-down given vs followed path
  02_3d_path.png                     3-D given vs followed path
  03_position_vs_time.png            reference and measured east/north/up
  04_error_vs_time.png               3-D, horizontal and vertical error
  05_speed_vs_time.png               reference, commanded and measured speed
  06_error_histogram.png             distribution of 3-D/horizontal error
  07_error_components.png            signed east/north/up error

Usage
  python3 compare_trajectory.py
  python3 compare_trajectory.py --record records/flight.csv
  python3 compare_trajectory.py --phase FOLLOW --output-dir /tmp/report
  python3 compare_trajectory.py --tower-east 60 --tower-north 0
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np

try:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
except ImportError as exc:  # pragma: no cover - only on a machine without plotting
    print("matplotlib is required for the graphs: python3 -m pip install matplotlib",
          file=sys.stderr)
    raise SystemExit(2) from exc

HERE = Path(__file__).resolve().parent
DEFAULT_RECORD = HERE / "records" / "follow_trajectory_photos_record.csv"
DEFAULT_TRAJECTORY = HERE / "trajectory" / "trajectory.csv"

RECORD_FIELDS = (
    "wall_time_s", "mission_time_s", "follow_elapsed_s",
    "ref_t_s", "ref_east_m", "ref_north_m", "ref_up_m",
    "actual_east_m", "actual_north_m", "actual_up_m",
    "error_east_m", "error_north_m", "error_up_m", "error_norm_m",
    "cmd_east_mps", "cmd_north_mps", "cmd_up_mps",
)


# ---------------------------------------------------------------------------
# files
# ---------------------------------------------------------------------------

def load_record(path: Path) -> tuple[dict[str, np.ndarray], list[str]]:
    if not path.is_file():
        raise SystemExit(
            f"recording not found: {path}\n"
            "Run follow_trajectory_photos first, or pass --record <file>.")

    rows: list[dict[str, object]] = []
    with path.open(newline="", encoding="utf-8-sig") as handle:
        reader = csv.DictReader(handle)
        if reader.fieldnames is None:
            raise SystemExit(f"recording has no header: {path}")
        missing = [name for name in RECORD_FIELDS if name not in reader.fieldnames]
        if missing:
            raise SystemExit(
                f"recording is missing columns: {', '.join(missing)}\n"
                f"header: {', '.join(reader.fieldnames)}")

        for line_number, raw in enumerate(reader, start=2):
            if not raw or not raw.get("phase"):
                continue
            try:
                row: dict[str, object] = {"phase": str(raw["phase"]).strip()}
                for name in RECORD_FIELDS:
                    row[name] = float(raw[name])
            except (TypeError, ValueError) as exc:
                raise SystemExit(
                    f"{path}: bad number on line {line_number}: {exc}") from exc
            rows.append(row)

    if not rows:
        raise SystemExit(f"recording has no data rows: {path}")

    columns: dict[str, np.ndarray] = {}
    for name in RECORD_FIELDS:
        columns[name] = np.asarray([float(row[name]) for row in rows], dtype=float)
    columns["phase"] = np.asarray([str(row["phase"]) for row in rows])

    phases = list(dict.fromkeys(str(value) for value in columns["phase"]))
    return columns, phases


def load_trajectory(path: Path) -> dict[str, np.ndarray]:
    if not path.is_file():
        raise SystemExit(f"trajectory not found: {path}")

    wanted = {
        "t_s": "t", "x_m": "x", "y_m": "y", "z_m": "z",
        "vx_mps": "vx", "vy_mps": "vy", "vz_mps": "vz",
        "speed_mps": "speed",
    }
    series: dict[str, list[float]] = {name: [] for name in wanted.values()}

    with path.open(newline="", encoding="utf-8-sig") as handle:
        reader = csv.DictReader(handle)
        if reader.fieldnames is None:
            raise SystemExit(f"trajectory has no header: {path}")
        missing = [name for name in wanted if name not in reader.fieldnames]
        if missing:
            raise SystemExit(
                f"trajectory is missing columns: {', '.join(missing)}")

        for line_number, raw in enumerate(reader, start=2):
            if not raw or not str(raw.get("t_s", "")).strip():
                continue
            try:
                for csv_name, short_name in wanted.items():
                    series[short_name].append(float(raw[csv_name]))
            except (TypeError, ValueError) as exc:
                raise SystemExit(
                    f"{path}: bad number on line {line_number}: {exc}") from exc

    if len(series["t"]) < 2:
        raise SystemExit(f"trajectory needs at least two samples: {path}")

    out = {name: np.asarray(values, dtype=float) for name, values in series.items()}
    if np.any(np.diff(out["t"]) < 0.0):
        raise SystemExit("trajectory time goes backwards")
    return out


# ---------------------------------------------------------------------------
# maths
# ---------------------------------------------------------------------------

def moving_average(values: np.ndarray, window: int = 5) -> np.ndarray:
    if window <= 1 or values.size < window:
        return values.copy()
    pad_left = (window - 1) // 2
    pad_right = window - 1 - pad_left
    kernel = np.ones(window, dtype=float) / float(window)
    padded = np.pad(values, (pad_left, pad_right), mode="edge")
    return np.convolve(padded, kernel, mode="valid")


def derivative(values: np.ndarray, time: np.ndarray) -> np.ndarray:
    """First derivative of each row of `values` with respect to `time`."""
    if values.shape[0] < 2:
        return np.zeros_like(values)

    # A recording normally has strictly increasing wall time, but a resumed or
    # hand-edited file might not. Fall back to uniform tick spacing rather than
    # producing infinities.
    if np.any(np.diff(time) <= 0.0):
        time = np.arange(values.shape[0], dtype=float) / max(1.0, values.shape[0] - 1.0)

    if values.shape[0] == 2:
        dt = max(float(time[1] - time[0]), 1e-9)
        return np.vstack([(values[1] - values[0]) / dt,
                          (values[1] - values[0]) / dt])
    return np.gradient(values, time, axis=0)


def statistics(values: np.ndarray) -> dict[str, float]:
    values = np.asarray(values, dtype=float)
    values = values[np.isfinite(values)]
    if values.size == 0:
        return {key: float("nan") for key in
                ("mean", "rms", "median", "p95", "max", "std")}
    return {
        "mean": float(np.mean(values)),
        "rms": float(np.sqrt(np.mean(values * values))),
        "median": float(np.median(values)),
        "p95": float(np.percentile(values, 95)),
        "max": float(np.max(values)),
        "std": float(np.std(values)),
    }


def distance_to_polyline(points: np.ndarray, polyline: np.ndarray) -> np.ndarray:
    """
    Shortest distance from every point to a 3-D polyline.

    Computed in chunks so a 7,000-row recording against a 3,700-point reference
    does not allocate the whole point-segment matrix at once.
    """
    points = np.asarray(points, dtype=float)
    polyline = np.asarray(polyline, dtype=float)
    if points.shape[0] == 0 or polyline.shape[0] < 2:
        return np.full(points.shape[0], np.nan)

    starts = polyline[:-1]
    ends = polyline[1:]
    segments = ends - starts
    length_sq = np.einsum("ij,ij->i", segments, segments)
    length_sq[length_sq < 1e-15] = 1e-15

    out = np.empty(points.shape[0], dtype=float)
    # Keep one temporary array around 25 MB at the default reference size.
    chunk = max(1, int(1_000_000 / max(1, segments.shape[0])))

    for begin in range(0, points.shape[0], chunk):
        block = points[begin:begin + chunk]
        delta = block[:, None, :] - starts[None, :, :]
        projection = np.einsum("cij,ij->ci", delta, segments) / length_sq[None, :]
        projection = np.clip(projection, 0.0, 1.0)
        closest = starts[None, :, :] + projection[:, :, None] * segments[None, :, :]
        offset = block[:, None, :] - closest
        out[begin:begin + chunk] = np.sqrt(
            np.min(np.einsum("cij,cij->ci", offset, offset), axis=1))
    return out


def interpolate(reference_t: np.ndarray, sample_t: np.ndarray,
                values: np.ndarray) -> np.ndarray:
    return np.interp(sample_t, reference_t, values)


# ---------------------------------------------------------------------------
# report
# ---------------------------------------------------------------------------

def fmt(value: float, digits: int = 3) -> str:
    if not math.isfinite(value):
        return "n/a"
    return f"{value:.{digits}f}"


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Compare a follow_trajectory_photos recording with its reference CSV.")
    parser.add_argument("--record", type=Path, default=DEFAULT_RECORD,
                        help=f"recording CSV (default: {DEFAULT_RECORD})")
    parser.add_argument("--trajectory", type=Path, default=DEFAULT_TRAJECTORY,
                        help=f"reference trajectory CSV (default: {DEFAULT_TRAJECTORY})")
    parser.add_argument("--phase", default="FOLLOW",
                        help="recording phase to compare (default: FOLLOW)")
    parser.add_argument("--output-dir", type=Path, default=None,
                        help="where to write reports (default: <record>_analysis/)")
    parser.add_argument("--tower-east", type=float, default=None,
                        help="tower-frame east offset in metres (default: estimate)")
    parser.add_argument("--tower-north", type=float, default=None,
                        help="tower-frame north offset in metres (default: estimate)")
    parser.add_argument("--tower-up", type=float, default=None,
                        help="tower-frame up offset in metres (default: estimate)")
    parser.add_argument("--smooth", type=int, default=5,
                        help="moving-average window for measured speed (default: 5 ticks)")
    args = parser.parse_args()

    record_path = args.record.expanduser().resolve()
    trajectory_path = args.trajectory.expanduser().resolve()
    output_dir = (args.output_dir.expanduser().resolve()
                  if args.output_dir is not None
                  else record_path.with_name(record_path.stem + "_analysis"))
    output_dir.mkdir(parents=True, exist_ok=True)

    record, phases = load_record(record_path)
    trajectory = load_trajectory(trajectory_path)

    mask = record["phase"] == args.phase
    if not np.any(mask):
        raise SystemExit(
            f"no '{args.phase}' rows in {record_path}; found phases: "
            + ", ".join(phases))

    index = np.flatnonzero(mask)
    ref_t = record["ref_t_s"][index]
    ref = np.column_stack((
        record["ref_east_m"][index],
        record["ref_north_m"][index],
        record["ref_up_m"][index],
    ))
    actual = np.column_stack((
        record["actual_east_m"][index],
        record["actual_north_m"][index],
        record["actual_up_m"][index],
    ))
    follow_time = record["follow_elapsed_s"][index]
    wall_time = record["wall_time_s"][index]
    mission_time = record["mission_time_s"][index]

    # -- tower offset -------------------------------------------------------
    # ref = tower + local_csv_point, so the offset can be read straight off a
    # FOLLOW row.  Use the median so one bad estimator sample cannot move it.
    csv_at_ref = np.column_stack((
        interpolate(trajectory["t"], ref_t, trajectory["x"]),
        interpolate(trajectory["t"], ref_t, trajectory["y"]),
        interpolate(trajectory["t"], ref_t, trajectory["z"]),
    ))
    estimate = np.median(ref - csv_at_ref, axis=0)
    offset = np.array([
        args.tower_east if args.tower_east is not None else estimate[0],
        args.tower_north if args.tower_north is not None else estimate[1],
        args.tower_up if args.tower_up is not None else estimate[2],
    ], dtype=float)

    given = np.column_stack((
        trajectory["x"] + offset[0],
        trajectory["y"] + offset[1],
        trajectory["z"] + offset[2],
    ))

    # -- errors -------------------------------------------------------------
    error = actual - ref                      # measured minus commanded
    err_east, err_north, err_up = error[:, 0], error[:, 1], error[:, 2]
    err_horizontal = np.hypot(err_east, err_north)
    err_3d = np.sqrt(np.sum(error * error, axis=1))

    # -- speed --------------------------------------------------------------
    given_speed = interpolate(trajectory["t"], ref_t, trajectory["speed"])
    actual_velocity = derivative(actual, wall_time)
    actual_speed_raw = np.sqrt(np.sum(actual_velocity * actual_velocity, axis=1))
    actual_speed = moving_average(actual_speed_raw, max(1, args.smooth))

    cmd_speed = np.sqrt(
        record["cmd_east_mps"][index] ** 2 +
        record["cmd_north_mps"][index] ** 2 +
        record["cmd_up_mps"][index] ** 2)

    # -- along / cross track ------------------------------------------------
    given_vx = interpolate(trajectory["t"], ref_t, trajectory["vx"])
    given_vy = interpolate(trajectory["t"], ref_t, trajectory["vy"])
    horiz_speed_ref = np.hypot(given_vx, given_vy)
    direction = np.zeros_like(ref)
    valid = horiz_speed_ref > 1e-6
    direction[valid, 0] = given_vx[valid] / horiz_speed_ref[valid]
    direction[valid, 1] = given_vy[valid] / horiz_speed_ref[valid]
    along_track = error[:, 0] * direction[:, 0] + error[:, 1] * direction[:, 1]
    cross_track = direction[:, 0] * error[:, 1] - direction[:, 1] * error[:, 0]
    along_track[~valid] = np.nan
    cross_track[~valid] = np.nan

    # -- timing / completion ------------------------------------------------
    trajectory_duration = float(trajectory["t"][-1] - trajectory["t"][0])
    ref_span = float(ref_t[-1] - ref_t[0]) if ref_t.size > 1 else 0.0
    wall_span = float(wall_time[-1] - wall_time[0]) if wall_time.size > 1 else 0.0
    mission_span = float(mission_time[-1] - mission_time[0]) if mission_time.size > 1 else 0.0
    completion = ref_span / trajectory_duration if trajectory_duration > 0 else float("nan")

    # -- time-independent path deviation ------------------------------------
    path_deviation = distance_to_polyline(actual, given)

    thresholds = (0.25, 0.5, 1.0, 2.0, 5.0)
    fraction_within = {
        f"within_{threshold:g}_m": float(np.mean(err_3d <= threshold))
        for threshold in thresholds
    }

    # -- metrics ------------------------------------------------------------
    metrics = {
        "inputs": {
            "record": str(record_path),
            "trajectory": str(trajectory_path),
            "phase": args.phase,
            "record_rows": int(record["phase"].size),
            "compared_rows": int(index.size),
            "phases_in_record": phases,
        },
        "frame": {
            "description": "local ENU: east, north, up (metres)",
            "tower_offset_m": {
                "east": float(offset[0]),
                "north": float(offset[1]),
                "up": float(offset[2]),
            },
            "offset_source": {
                "east": "argument" if args.tower_east is not None else "estimated from recording",
                "north": "argument" if args.tower_north is not None else "estimated from recording",
                "up": "argument" if args.tower_up is not None else "estimated from recording",
            },
        },
        "time": {
            "trajectory_duration_s": trajectory_duration,
            "reference_time_covered_s": ref_span,
            "follow_wall_time_s": wall_span,
            "follow_mission_time_s": mission_span,
            "completion_fraction": float(completion),
            "follow_wall_over_reference": float(wall_span / ref_span) if ref_span > 0 else float("nan"),
        },
        "position_error_m": {
            "3d": statistics(err_3d),
            "horizontal": statistics(err_horizontal),
            "vertical_abs": statistics(np.abs(err_up)),
            "east_abs": statistics(np.abs(err_east)),
            "north_abs": statistics(np.abs(err_north)),
            "start_3d": float(err_3d[0]),
            "end_3d": float(err_3d[-1]),
        },
        "path_deviation_m": statistics(path_deviation),
        "speed_mps": {
            "given": statistics(given_speed),
            "commanded": statistics(cmd_speed),
            "measured": statistics(actual_speed),
            "measured_minus_given": statistics(actual_speed - given_speed),
        },
        "along_cross_track_m": {
            "along_signed": statistics(along_track),
            "along_abs": statistics(np.abs(along_track)),
            "cross_signed": statistics(cross_track),
            "cross_abs": statistics(np.abs(cross_track)),
        },
        "fraction_of_samples": fraction_within,
    }

    # -- merged sample table ------------------------------------------------
    samples_path = output_dir / "comparison_samples.csv"
    with samples_path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow([
            "follow_elapsed_s", "wall_time_s", "mission_time_s", "ref_t_s",
            "ref_east_m", "ref_north_m", "ref_up_m",
            "actual_east_m", "actual_north_m", "actual_up_m",
            "error_east_m", "error_north_m", "error_up_m",
            "error_horizontal_m", "error_3d_m",
            "given_speed_mps", "commanded_speed_mps", "measured_speed_mps",
            "along_track_m", "cross_track_m", "path_deviation_m",
        ])
        for row_index in range(index.size):
            writer.writerow([
                f"{follow_time[row_index]:.6f}",
                f"{wall_time[row_index]:.6f}",
                f"{mission_time[row_index]:.6f}",
                f"{ref_t[row_index]:.6f}",
                f"{ref[row_index, 0]:.6f}",
                f"{ref[row_index, 1]:.6f}",
                f"{ref[row_index, 2]:.6f}",
                f"{actual[row_index, 0]:.6f}",
                f"{actual[row_index, 1]:.6f}",
                f"{actual[row_index, 2]:.6f}",
                f"{err_east[row_index]:.6f}",
                f"{err_north[row_index]:.6f}",
                f"{err_up[row_index]:.6f}",
                f"{err_horizontal[row_index]:.6f}",
                f"{err_3d[row_index]:.6f}",
                f"{given_speed[row_index]:.6f}",
                f"{cmd_speed[row_index]:.6f}",
                f"{actual_speed[row_index]:.6f}",
                f"{along_track[row_index]:.6f}",
                f"{cross_track[row_index]:.6f}",
                f"{path_deviation[row_index]:.6f}",
            ])

    metrics_path = output_dir / "comparison_metrics.json"
    metrics_path.write_text(json.dumps(metrics, indent=2) + "\n", encoding="utf-8")

    # -- text report --------------------------------------------------------
    e3 = metrics["position_error_m"]["3d"]
    eh = metrics["position_error_m"]["horizontal"]
    ev = metrics["position_error_m"]["vertical_abs"]
    path_stats = metrics["path_deviation_m"]
    given_stats = metrics["speed_mps"]["given"]
    actual_stats = metrics["speed_mps"]["measured"]
    along_stats = metrics["along_cross_track_m"]["along_abs"]
    cross_stats = metrics["along_cross_track_m"]["cross_abs"]

    lines = [
        "TRAJECTORY COMPARISON",
        "=" * 72,
        f"record          : {record_path}",
        f"trajectory      : {trajectory_path}",
        f"phase compared  : {args.phase}",
        f"rows compared   : {index.size} of {record['phase'].size}",
        f"phases present  : {', '.join(phases)}",
        "",
        "FRAME",
        f"  tower offset  : east {fmt(offset[0], 2)} m, north {fmt(offset[1], 2)} m, "
        f"up {fmt(offset[2], 2)} m",
        "",
        "TIME",
        f"  reference duration       : {fmt(trajectory_duration, 2)} s",
        f"  reference time covered   : {fmt(ref_span, 2)} s "
        f"({fmt(completion * 100.0, 1)} % of the trajectory)",
        f"  flight time used (wall)  : {fmt(wall_span, 2)} s",
        f"  flight time used (ticks) : {fmt(mission_span, 2)} s",
        f"  wall / reference         : {fmt(metrics['time']['follow_wall_over_reference'], 3)} x",
        "",
        "POSITION ERROR (measured minus commanded, metres)",
        "  3-D error          mean    rms   median    p95     max",
        f"                     {fmt(e3['mean']):>6}  {fmt(e3['rms']):>6}  "
        f"{fmt(e3['median']):>6}  {fmt(e3['p95']):>6}  {fmt(e3['max']):>6}",
        f"  horizontal         {fmt(eh['mean']):>6}  {fmt(eh['rms']):>6}  "
        f"{fmt(eh['median']):>6}  {fmt(eh['p95']):>6}  {fmt(eh['max']):>6}",
        f"  vertical |error|   {fmt(ev['mean']):>6}  {fmt(ev['rms']):>6}  "
        f"{fmt(ev['median']):>6}  {fmt(ev['p95']):>6}  {fmt(ev['max']):>6}",
        f"  start / end 3-D    : {fmt(metrics['position_error_m']['start_3d'])} m / "
        f"{fmt(metrics['position_error_m']['end_3d'])} m",
        "",
        "PATH DEVIATION (shortest distance to the given path, timing ignored)",
        f"  mean {fmt(path_stats['mean'])} m   rms {fmt(path_stats['rms'])} m   "
        f"median {fmt(path_stats['median'])} m   p95 {fmt(path_stats['p95'])} m   "
        f"max {fmt(path_stats['max'])} m",
        "",
        "SPEED (m/s)",
        f"  given      mean {fmt(given_stats['mean'])}   max {fmt(given_stats['max'])}",
        f"  commanded  mean {fmt(metrics['speed_mps']['commanded']['mean'])}   "
        f"max {fmt(metrics['speed_mps']['commanded']['max'])}",
        f"  measured   mean {fmt(actual_stats['mean'])}   max {fmt(actual_stats['max'])}",
        f"  measured - given: rms {fmt(metrics['speed_mps']['measured_minus_given']['rms'])}   "
        f"mean {fmt(metrics['speed_mps']['measured_minus_given']['mean'])}",
        "",
        "ALONG / CROSS TRACK",
        f"  |along-track|  mean {fmt(along_stats['mean'])} m   rms {fmt(along_stats['rms'])} m   "
        f"max {fmt(along_stats['max'])} m",
        f"  |cross-track|  mean {fmt(cross_stats['mean'])} m   rms {fmt(cross_stats['rms'])} m   "
        f"max {fmt(cross_stats['max'])} m",
        "",
        "SAMPLES WITHIN THRESHOLD (3-D error)",
    ]
    for threshold, fraction in fraction_within.items():
        lines.append(f"  {threshold:<18}: {fmt(fraction * 100.0, 1)} %")

    lines += [
        "",
        "OUTPUTS",
        f"  {metrics_path}",
        f"  {samples_path}",
        f"  {output_dir / '01_xy_path.png'} ... {output_dir / '07_error_components.png'}",
        "=" * 72,
    ]
    report_text = "\n".join(lines) + "\n"
    (output_dir / "comparison_summary.txt").write_text(report_text, encoding="utf-8")
    print(report_text)

    # -- figures ------------------------------------------------------------
    plt.rcParams.update({
        "figure.dpi": 120,
        "savefig.dpi": 160,
        "axes.grid": True,
        "grid.alpha": 0.3,
        "axes.titlesize": 12,
        "axes.labelsize": 10,
        "legend.fontsize": 8,
    })

    all_index = np.arange(record["phase"].size)
    actual_all = np.column_stack((
        record["actual_east_m"][all_index],
        record["actual_north_m"][all_index],
        record["actual_up_m"][all_index],
    ))

    # 1. top-down path ------------------------------------------------------
    fig, ax = plt.subplots(figsize=(9, 8))
    ax.plot(given[:, 0], given[:, 1], "k--", linewidth=1.4, label="Given trajectory")
    ax.plot(actual_all[:, 0], actual_all[:, 1], color="0.78", linewidth=1.0,
            label="Full recorded flight")
    ax.plot(actual[:, 0], actual[:, 1], color="tab:blue", linewidth=1.8,
            label=f"Followed ({args.phase})")
    ax.plot(given[0, 0], given[0, 1], "o", color="tab:green", markersize=7,
            label="Given start")
    ax.plot(given[-1, 0], given[-1, 1], "s", color="tab:red", markersize=6,
            label="Given end")
    ax.plot(offset[0], offset[1], "^", color="black", markersize=10,
            label=f"Tower ({offset[0]:.0f}, {offset[1]:.0f})")
    ax.set_xlabel("East (m)")
    ax.set_ylabel("North (m)")
    ax.set_title("Given vs followed trajectory - top view")
    ax.set_aspect("equal", adjustable="datalim")
    ax.legend(loc="best")
    fig.tight_layout()
    fig.savefig(output_dir / "01_xy_path.png")
    plt.close(fig)

    # 2. 3-D path -----------------------------------------------------------
    fig = plt.figure(figsize=(10, 8))
    ax = fig.add_subplot(111, projection="3d")
    ax.plot(given[:, 0], given[:, 1], given[:, 2], "k--", linewidth=1.3,
            label="Given trajectory")
    ax.plot(actual_all[:, 0], actual_all[:, 1], actual_all[:, 2],
            color="0.78", linewidth=0.9, label="Full recorded flight")
    ax.plot(actual[:, 0], actual[:, 1], actual[:, 2],
            color="tab:blue", linewidth=1.7, label=f"Followed ({args.phase})")
    ax.scatter([offset[0]], [offset[1]], [offset[2]], marker="^", color="black",
               s=60, label="Tower base")
    ax.set_xlabel("East (m)")
    ax.set_ylabel("North (m)")
    ax.set_zlabel("Up (m)")
    ax.set_title("Given vs followed trajectory - 3-D view")
    ax.legend(loc="best")
    fig.tight_layout()
    fig.savefig(output_dir / "02_3d_path.png")
    plt.close(fig)

    # 3. position vs time ---------------------------------------------------
    fig, axes = plt.subplots(3, 1, figsize=(11, 9), sharex=True)
    labels = ("East", "North", "Up")
    for axis, component, label in zip(axes, range(3), labels):
        axis.plot(follow_time, ref[:, component], "k--", linewidth=1.2,
                  label="Given")
        axis.plot(follow_time, actual[:, component], color="tab:blue",
                  linewidth=1.2, label="Measured")
        axis.set_ylabel(f"{label} (m)")
        axis.legend(loc="upper right")
    axes[-1].set_xlabel("Flight time since FOLLOW started (s)")
    axes[0].set_title("Position: given vs measured")
    fig.tight_layout()
    fig.savefig(output_dir / "03_position_vs_time.png")
    plt.close(fig)

    # 4. error vs time ------------------------------------------------------
    fig, ax = plt.subplots(figsize=(11, 5))
    ax.plot(follow_time, err_3d, color="tab:red", linewidth=1.3, label="3-D error")
    ax.plot(follow_time, err_horizontal, color="tab:blue", linewidth=1.1,
            label="Horizontal error")
    ax.plot(follow_time, np.abs(err_up), color="tab:green", linewidth=1.1,
            label="Vertical |error|")
    ax.set_xlabel("Flight time since FOLLOW started (s)")
    ax.set_ylabel("Error (m)")
    ax.set_title("Tracking error over time")
    ax.legend(loc="upper right")
    fig.tight_layout()
    fig.savefig(output_dir / "04_error_vs_time.png")
    plt.close(fig)

    # 5. speed vs time ------------------------------------------------------
    fig, ax = plt.subplots(figsize=(11, 5))
    ax.plot(follow_time, given_speed, "k--", linewidth=1.4, label="Given speed")
    ax.plot(follow_time, cmd_speed, color="tab:orange", linewidth=1.1,
            label="Commanded speed")
    ax.plot(follow_time, actual_speed, color="tab:blue", linewidth=1.4,
            label=f"Measured speed (smoothed, {args.smooth} ticks)")
    ax.set_xlabel("Flight time since FOLLOW started (s)")
    ax.set_ylabel("Speed (m/s)")
    ax.set_title("Speed: given, commanded and measured")
    ax.legend(loc="upper right")
    fig.tight_layout()
    fig.savefig(output_dir / "05_speed_vs_time.png")
    plt.close(fig)

    # 6. error histogram ----------------------------------------------------
    fig, ax = plt.subplots(figsize=(9, 5))
    bins = min(60, max(10, int(math.sqrt(index.size) * 1.5)))
    ax.hist(err_3d, bins=bins, color="tab:red", alpha=0.45, label="3-D error")
    ax.hist(err_horizontal, bins=bins, color="tab:blue", alpha=0.45,
            label="Horizontal error")
    ax.axvline(e3["mean"], color="tab:red", linestyle="--", linewidth=1.2,
               label=f"3-D mean {e3['mean']:.2f} m")
    ax.axvline(e3["p95"], color="tab:red", linestyle=":", linewidth=1.2,
               label=f"3-D p95 {e3['p95']:.2f} m")
    ax.set_xlabel("Error (m)")
    ax.set_ylabel("Samples")
    ax.set_title("Distribution of tracking error")
    ax.legend(loc="upper right")
    fig.tight_layout()
    fig.savefig(output_dir / "06_error_histogram.png")
    plt.close(fig)

    # 7. signed error components -------------------------------------------
    fig, ax = plt.subplots(figsize=(11, 5))
    ax.plot(follow_time, err_east, color="tab:blue", linewidth=1.0, label="East error")
    ax.plot(follow_time, err_north, color="tab:orange", linewidth=1.0, label="North error")
    ax.plot(follow_time, err_up, color="tab:green", linewidth=1.0, label="Up error")
    ax.axhline(0.0, color="black", linewidth=0.8)
    ax.set_xlabel("Flight time since FOLLOW started (s)")
    ax.set_ylabel("Measured - commanded (m)")
    ax.set_title("Signed position error components")
    ax.legend(loc="upper right")
    fig.tight_layout()
    fig.savefig(output_dir / "07_error_components.png")
    plt.close(fig)

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
