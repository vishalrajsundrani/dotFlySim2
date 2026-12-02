# visualize_waypoints

A small local web viewer for a `waypoints.npz` file. It shows the tower and all
waypoints in 3-D, lets you orbit / pan / zoom, and draws the selected camera's
frustum as a highlighted 3-D trapezoid.

## Run

From the repo root:

```bash
python3 visualize_waypoints/visualize_waypoints.py
```

The browser opens with **nothing loaded**. Use the in-app buttons to load data:

* **Browse waypoints (npz)…** — pick a `waypoints.npz` (for example
  `waypoints/lm3_sp3/waypoints.npz`). Can be clicked again to load a different
  file; a previously loaded trajectory stays in memory.
* **Browse trajectory (csv)…** — pick a trajectory CSV from `trajectory/`
  (for example `trajectory/trajectory.csv`). The path is drawn over the tower
  and coloured by speed or acceleration, whichever is selected.

Waypoints and trajectory can be loaded independently or together. You can also
still pass a file directly:

```bash
python3 visualize_waypoints/visualize_waypoints.py waypoints/lm3_sp3/waypoints.npz
python3 visualize_waypoints/visualize_waypoints.py waypoints/lm3_ub/waypoints.npz
```

Use the `.npz` files, not the `.json` exports.

### Options

```bash
--mesh PATH        use a specific tower display STL
--no-mesh          do not draw a tower mesh
--no-browser       print the URL instead of opening a browser
--host 127.0.0.1   bind address
--port 0           port (0 = pick a free one)
```

The tower mesh is auto-detected from the `summary.yaml` next to the `.npz`
(`source.mesh` → `data/meshes/<mesh>_display.stl`). If there is no summary, the
script falls back to a `p132_pk` or `p220_pk` display mesh if the path mentions
one; otherwise it shows only the points, grid and axes.

## Controls

| action | result |
|---|---|
| left drag | orbit |
| right drag / two-finger drag | pan |
| mouse wheel / pinch | zoom |
| click a sphere | select it and draw its camera frustum |
| `Esc` | clear the selection |
| checkboxes | show/hide photo points, transit points, the trajectory and the tower |
| Reset view | fit the camera back to the loaded waypoints + trajectory |
| Trajectory colour | Speed (low = yellow, high = red) or Acceleration (low = green, high = blue) |

Photo waypoints are red, transit points are blue, and the selected camera and
its frustum are yellow. The info panel shows the selected point's position,
yaw, tilt, aim point, range, steel/wire clearance and path distance.

Photo waypoints are red, transit points are blue, and the selected camera and
its frustum are yellow. The info panel shows the selected point's position,
yaw, tilt, aim point, range, steel/wire clearance and path distance.

## What is drawn

- The tower display mesh (semi-transparent) when available.
- Every waypoint as a sphere.
- The optional trajectory as a polyline over the tower, coloured per vertex:
  speed (low = yellow, high = red) or acceleration (low = green, high = blue),
  chosen in the app.
- On click: a camera frustum from the camera position to the look-at point,
  using the Matrice 4E medium-tele field of view (27.774° × 21.010°). The far
  image plane has a 3 × 3 grid, the optical axis is dashed, and the aim point
  is marked with a small sphere.

The frustum uses the `R` matrix stored in the `.npz` when present, so it matches
the planner's actual camera orientation (including any gimbal tilt clamp).

## Files

```
visualize_waypoints.py    launcher: file dialog, data loading, local server
viewer_template.html      the Three.js page (data is injected at runtime)
vendor/three.min.js       vendored Three.js r128 (no internet needed)
vendor/OrbitControls.js   vendored OrbitControls
viewer.html               generated at runtime
```

## Notes

- The server binds to `127.0.0.1` only and serves this folder; nothing is
  uploaded anywhere.
- Requires `numpy`, `pyyaml`, `tkinter` (usually included with Python) and a
  browser with WebGL.
- If the file dialog does not appear (headless/remote session), pass the `.npz`
  path on the command line and use `--no-browser`.
- To stop the viewer, press `Ctrl+C` in the terminal.
