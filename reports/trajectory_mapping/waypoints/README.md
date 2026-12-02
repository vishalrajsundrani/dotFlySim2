# Tower coverage waypoints

Trajectory-ready waypoints extracted from the existing coverage-planner results in this repo.

The complete plans are for the **132 kV tower** (`p132_pk_5cm`). The 220 kV tower has a mesh and patches, but no viewpoint/path run yet, so there is no p220 waypoint set here.

---

## What to use

| folder | method | photo poses | path points | coverage of external steel | path length | fly-through time | safety |
|---|---|---|---:|---:|---:|---:|---|
| **`lm3_sp3/`** | Stream 3, lawn-mower lanes + SCP | **63** | 315 | **86.8 %** (59.56 / 68.62 m²) | **583.3 m** | **3.97 min** | all clear: steel 10.07 m, wire 10.06 m, earthwire 6.37 m |
| `lm3_ub/` | Stream 3, maximum-coverage variant | 66 | 400 | 87.1 % (59.77 / 68.62 m²) | 780.8 m | 5.55 min | all clear: steel 10.07 m, wire 10.09 m, earthwire 6.14 m |
| `setcover_outward_patch_gsd1.5_w10/` | Stream 1, minimum set cover | 104 | 104 | 100 % of the 7 475 *reachable* patches = 42.0 m² (≈ 61 % of the external skin) | 345.5 m straight-line order | — | **photo poses only; legs are not safety-checked** |

**Recommended starting point: `lm3_sp3/`.** It is the run used in `mid eval results/results.yaml`: 63 photo poses, 583.3 m, 86.8 % external coverage, and it was checked against steel, conductors and the earthwire.

`lm3_ub/` is only 0.3 percentage points better but 34 % longer and has twice the sharp turns. Use it only if you need the last bit of coverage.

`setcover_*` is the "minimum photos that see every reachable patch" solution. It covers less *external* area than the lawn-mower path because it is limited to patches reachable under the 10 m steel clearance and 1.5 mm/px GSD rules. Its straight-line order crosses steel, so it is useful as a **photo-pose set**, not as a flyable route.

---

## Files in each folder

```
lm3_sp3/
  photo_waypoints.csv    63 rows, one per photo pose (the actual waypoints)
  path_waypoints.csv     all 315 ordered path vertices (photo + transit)
  waypoints.npz          NumPy arrays for direct loading
  waypoints.json         same data as JSON (summary + rows)
  summary.yaml           coverage, safety, frame and source metadata
  overview.png           3-D / top / front / side sanity plot
```

`setcover_*` has `photo_waypoints.csv`, `waypoints.npz`, `waypoints.json` and `summary.yaml`.

### CSV columns

| column | meaning |
|---|---|
| `index` | row in the planner's ordered path |
| `kind` | `photo` (take a picture here) or `transit` (route vertex) |
| `photo_number` | 1…N for photo rows, blank for transit |
| `station_id` | groups photo poses within 0.2 m (a hover with several gimbal aims) |
| `x_m`, `y_m`, `z_m` | camera position in the local tower frame |
| `yaw_deg` | aircraft / camera heading, degrees from +x towards +y |
| `tilt_deg` | gimbal pitch, degrees above horizontal; negative is down; range −90…+35 |
| `aim_x_m`, `aim_y_m`, `aim_z_m` | look-at point in the same frame |
| `leg_length_m` | distance from the previous path vertex |
| `cumulative_m` | cumulative path distance |
| `travel_heading_deg` | direction of travel of this leg, degrees from +x |
| `travel_climb_deg` | climb angle of this leg, degrees above horizontal |
| `steel_clearance_m` | distance to the nearest steel |
| `wire_clearance_m` | distance to the nearest conductor / earthwire |
| `valid` | 1 = the planner's safety checks passed |

The photo CSV also has `distance_from_previous_photo_m`, `yaw_change_deg` and `tilt_change_deg`.

---

## Frame and angle conventions

All positions are **local metres**, not latitude/longitude:

```
origin = tower base centre, ground level (z = 0)
+x     = along the transmission line
+y     = across the transmission line
+z     = up
yaw    = degrees, from +x towards +y (roll locked)
tilt   = degrees above horizontal, negative down (gimbal −90…+35)
```

The camera rotation matrix is also stored in `waypoints.npz` as `R` (rows = camera right, down, forward), in case your trajectory tool needs the full orientation.

To convert to GPS, the repo has the frame conversion in `src/dji_export.py` (`to_geo`, `heading_deg`) and `src/export_px4.py` (`enu_to_geo`, `px4_heading`). Both need the tower latitude/longitude and the line bearing; those are placeholders in the code.

---

## Load it

```python
import numpy as np

d = np.load("waypoints/lm3_sp3/waypoints.npz")
C        = d["C"]             # (315, 3) positions, metres
capture  = d["capture"]       # (315,) bool, True at the 63 photo poses
yaw_deg  = d["yaw_deg"]       # (315,) heading
tilt_deg = d["tilt_deg"]      # (315,) gimbal pitch
aim      = d["aim"]           # (315, 3) look-at points
R        = d["R"]             # (315, 3, 3) world-to-camera rotation

photo_C     = C[capture]       # 63 x 3
photo_yaw   = yaw_deg[capture]
photo_tilt  = tilt_deg[capture]
photo_aim   = aim[capture]
```

Or with the CSV:

```python
import csv
rows = list(csv.DictReader(open("waypoints/lm3_sp3/photo_waypoints.csv")))
C = [(float(r["x_m"]), float(r["y_m"]), float(r["z_m"])) for r in rows]
```

---

## Important notes before using it as a trajectory

1. **The path is geometric, not dynamically feasible.** It is an ordered waypoint list with sharp corners and large yaw jumps at some gimbal re-aim stations (e.g. photo poses 8 and 9 are 0.06 m apart with different aims, and pose 7 is 2 m before them). Your trajectory generator still has to smooth, time and check it.
2. **The first and last points are inspection-path endpoints, not the take-off pad.** The pad used by the planner is `(0, -30, 0)`; add take-off, transit-to-start and return/landing legs yourself.
3. **The path is already checked for clearance** (steel ≥ 10 m, conductor ≥ 10 m, earthwire ≥ 6 m). If you re-order or shortcut it, re-check those clearances.
4. **Coverage is 86.8 % of the external skin, not 100 %.** Downward-facing surfaces are 0 % covered by the lane pattern; inner/occluded steel is also missed. The set-cover variant covers 100 % of *reachable* patches but only ≈ 61 % of the external skin.
5. **No p220 waypoints here.** `p220_pk_5cm` has patches but no viewpoints/helix run. To make one, run the normal pipeline (`run_viewpoints.py`, then `run_helix.py --preset p220_pk`) with the full environment from `requirements.txt`.

---

## Regenerate

From the repo root, with `numpy` and `pyyaml`:

```bash
python3 waypoints/extract_waypoints.py
python3 waypoints/extract_waypoints.py --plot
```

The script reads `outputs/helix/p132_pk_5cm/<run>/path.npz`, `outputs/viewpoints/.../viewpoints.npz`, `outputs/viewpoints/.../visibility.npz` and `outputs/setcover/.../solution.npz`. It does not modify the source outputs.

To extract another run:

```bash
python3 waypoints/extract_waypoints.py --runs lm3_sp lm3_sp3 lm3_ub
python3 waypoints/extract_waypoints.py --folder outputs/helix/p132_pk_5cm/lm4_b
python3 waypoints/extract_waypoints.py --folder "/home/vishalrajsundrani/Downloads/VPG_PP Main/FYp_project_testing-main/outputs/helix/p132_pk_5cm/lm4_b"
```

---

## Visualise in 3-D

Use the local browser viewer:

```bash
python3 visualize_waypoints/visualize_waypoints.py waypoints/lm3_sp3/waypoints.npz
```

It shows the tower, all points, and the selected camera's frustum. See
`visualize_waypoints/README.md` for controls.

---

## Source results

- `outputs/helix/p132_pk_5cm/lm3_sp3/metrics.yaml` — coverage, safety and path metrics
- `outputs/helix/p132_pk_5cm/lm3_sp3/path.npz` — original ordered path
- `outputs/viewpoints/p132_pk_5cm/outward_patch_gsd1.5_w10/` — visibility matrix
- `outputs/setcover/p132_pk_5cm/outward_patch_gsd1.5_w10/` — set-cover solution
- `mid eval results/results.yaml` — the mid-evaluation numbers for the Stream 3 run
