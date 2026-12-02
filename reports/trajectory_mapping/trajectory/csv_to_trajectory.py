#!/usr/bin/env python3
"""
csv_to_trajectory.py - turn a photo/transit waypoint CSV into a timed,
variable-velocity trajectory for the DJI Matrice 4E.

    python csv_to_trajectory.py path_waypoints.csv
    python csv_to_trajectory.py path_waypoints.csv -o out_folder --rate 20
    python csv_to_trajectory.py path_waypoints.csv --profile trapezoid

Needs: numpy, pandas, scipy   (matplotlib only for --plot)

Output files (in the -o folder)
  trajectory.csv              the selected profile (default: snap)
  trajectory_trapezoid.csv, trajectory_scurve.csv, trajectory_snap.csv
  speed_profile.csv           speed and its limit along the path
  report.json                 every check and the profile comparison
  path.png, profiles.png      pictures (with --plot)

Input columns (required): kind (photo|transit), x_m, y_m, z_m, yaw_deg, tilt_deg
Optional: photo_number, aim_x_m, aim_y_m, aim_z_m,
          steel_clearance_m, wire_clearance_m, valid
Frame: x East, y North, z Up (metres); yaw in degrees counter-clockwise from +x.

Method sources
  [Li25]   Li et al., Drones 2025, 9, 339 - power, energy, speed/acceleration
           limits, trapezoid speed profiles, dynamic programming over speeds.
  [Rios25] Rios et al., Sensors 2025, 25, 5220 - speed limit from photo interval.
Motion profiles (all three are computed; --profile picks trajectory.csv)
  trapezoid  position is 2nd order in time: acceleration jumps
  scurve     position is 3rd order: jerk is limited
  snap       position is 4th order: jerk and snap are limited (default)
  The higher orders pass the trapezoid motion through moving-average filters
  [Biagiotti and Melchiorri, Control Eng. Practice 20, 2012, 1385-1399].

Anything marked ASSUMED is an engineering choice, not from the papers or specs.
"""
import argparse, json, math, sys
from dataclasses import dataclass, asdict, fields
from pathlib import Path

import numpy as np
import pandas as pd
from scipy import sparse
from scipy.sparse.linalg import splu
from scipy.spatial import cKDTree


# --------------------------------------------------------------------------
# 0. Parameters
# --------------------------------------------------------------------------
@dataclass
class Params:
    # ---- from the DJI Matrice 4E spec sheet ----
    mass: float = 1.219            # kg, take-off weight, standard propellers
    battery_wh: float = 99.5
    hover_min: float = 42.0        # max hover time
    endur_min: float = 49.0        # max flight time, flown at about 9 m/s
    range_km: float = 35.0         # max range, flown at about 14 m/s
    prop_in: float = 10.8
    spec_vh: float = 21.0
    spec_vup: float = 10.0
    spec_vdown: float = 8.0
    max_pitch_deg: float = 35.0
    gimbal_min: float = -90.0
    gimbal_max: float = 35.0
    gimbal_rate_spec: float = 100.0
    photo_interval: float = 0.5    # s, minimum photo interval (4E)
    img_w: int = 5280              # wide camera
    img_h: int = 3956
    dfov_deg: float = 84.0
    # ---- ASSUMED mission limits (change from the command line) ----
    vh_max: float = 5.0            # m/s
    vup_max: float = 3.0
    vdown_max: float = 2.0
    a_lat_h: float = 2.0           # m/s^2 used for turning (horizontal)
    a_tan_h: float = 2.0           # m/s^2 used for speeding up / braking
    a_lat_v: float = 1.0
    a_tan_v: float = 1.0
    yaw_rate: float = 60.0         # deg/s
    yaw_acc: float = 90.0          # deg/s^2
    gimbal_rate: float = 60.0      # deg/s (60 % of spec)
    gimbal_acc: float = 120.0      # deg/s^2
    jerk_max: float = 8.0          # m/s^3 along the path (scurve, snap)
    snap_max: float = 40.0         # m/s^4 along the path (snap)
    dt: float = 0.002              # s, internal time step
    shutter: float = 1.0 / 1000    # s
    blur_px: float = 0.5           # allowed motion blur at a photo
    aim_dist: float = 11.0         # m, used if the CSV has no aim point
    max_dev: float = 0.30          # m, how far we may leave a transit point
    min_clear: float = 10.0        # m, clearance that must be kept
    smooth_len: float = 0.5        # m, smoothing strength
    spur_max: float = 0.8          # m, largest back-and-forth "spur" that is cut off
    spur_angle: float = 90.0       # deg
    stop_angle: float = 100.0      # deg, sharper turn at a photo = full stop
    dwell: float = 0.5             # s, hover at a stop photo
    ds: float = 0.05               # m, sample spacing along the path
    u_tip: float = 100.0           # m/s, rotor tip speed for the power model
    rho: float = 1.225             # kg/m^3
    g: float = 9.81
    v_min: float = 0.5             # m/s, lowest cruise level in the search
    n_cap: int = 18                # delta_2 in [Li25] Eq. (20)
    min_pieces: int = 40           # least samples between two photo points
    n_node: int = 9                # speed levels at each photo point
    time_weight: float = 0.0       # W; >0 trades extra energy for less time

    @property
    def f_px(self):
        """Focal length in pixels from the diagonal field of view."""
        return math.hypot(self.img_w, self.img_h) / 2 / math.tan(math.radians(self.dfov_deg) / 2)


# --------------------------------------------------------------------------
# 1. Power model, [Li25] Eq. (3), fitted to three spec-sheet numbers
# --------------------------------------------------------------------------
class Power:
    def __init__(self, p: Params):
        r = p.prop_in * 0.0254 / 2
        self.area = 4 * math.pi * r * r
        # induced velocity in hover (Zeng et al. 2019, source of Eq. (3))
        self.v0 = math.sqrt(p.mass * p.g / (2 * p.rho * self.area))
        self.u = p.u_tip
        e = p.battery_wh * 3600
        self.anchor_v = np.array([0.0, 9.0, 14.0])
        self.anchor_p = np.array([e / (p.hover_min * 60), e / (p.endur_min * 60),
                                  e / (p.range_km * 1000 / 14.0)])
        A = np.array([self._basis(v) for v in self.anchor_v])
        self.P0, self.Pi, self.c = np.linalg.solve(A, self.anchor_p)
        if min(self.P0, self.Pi, self.c) <= 0:
            raise SystemExit("power-model fit gave a negative coefficient; check specs")

    def _basis(self, v):
        v = np.asarray(v, float)
        profile = 1 + 3 * v**2 / self.u**2
        # printed in [Li25] with 4*v0^2; the original (Zeng) uses 4*v0^4
        inner = np.sqrt(1 + v**4 / (4 * self.v0**4)) - v**2 / (2 * self.v0**2)
        return np.stack([profile, np.sqrt(np.maximum(inner, 0)), v**3], axis=-1)

    def __call__(self, v):
        return self._basis(v) @ np.array([self.P0, self.Pi, self.c])


# --------------------------------------------------------------------------
# 2. Read the CSV
# --------------------------------------------------------------------------
def load(path, p: Params):
    d = pd.read_csv(path)
    need = ["kind", "x_m", "y_m", "z_m", "yaw_deg", "tilt_deg"]
    miss = [c for c in need if c not in d.columns]
    if miss:
        raise SystemExit(f"CSV is missing columns: {miss}")
    d["kind"] = d["kind"].astype(str).str.strip().str.lower()
    bad = sorted(set(d.kind) - {"photo", "transit"})
    if bad:
        raise SystemExit(f"unknown kind values: {bad}")
    if "valid" in d.columns:
        off = d.valid.astype(str).str.strip().str.lower().isin(["0", "0.0", "false", "no"])
        if (off & (d.kind == "photo")).any():
            raise SystemExit("a photo waypoint is marked invalid; fix the path first")
        d = d[~off]
    d = d.reset_index(drop=True)
    for c in need[1:]:
        d[c] = pd.to_numeric(d[c], errors="coerce")
    if d[["x_m", "y_m", "z_m"]].isna().any().any():
        raise SystemExit("empty or non-numeric position values")
    if d.loc[d.kind == "photo", ["yaw_deg", "tilt_deg"]].isna().any().any():
        raise SystemExit("a photo point has no yaw or tilt")
    for c in ("yaw_deg", "tilt_deg"):      # transit angles are not used between photos
        d[c] = d[c].ffill().bfill().fillna(0.0)
    if len(d) < 2:
        raise SystemExit("need at least two waypoints")
    ph = d[d.kind == "photo"]
    if ((ph.tilt_deg < p.gimbal_min - 1e-6) | (ph.tilt_deg > p.gimbal_max + 1e-6)).any():
        raise SystemExit("a photo needs a gimbal tilt outside -90..35 deg")
    if "photo_number" not in d.columns or d.loc[d.kind == "photo", "photo_number"].isna().any():
        d["photo_number"] = np.nan
        d.loc[d.kind == "photo", "photo_number"] = np.arange(1, len(ph) + 1)
    # a transit point at exactly the same place as its neighbour adds nothing
    keep, last = [], None
    for i, r in d.iterrows():
        q = r[["x_m", "y_m", "z_m"]].to_numpy(float)
        if last is not None and np.linalg.norm(q - last) < 1e-6:
            if r.kind == "transit":
                continue
            if d.kind[keep[-1]] == "transit":
                keep.pop()
            else:
                raise SystemExit(f"two photo points at the same position (row {i}); "
                                 "separate them by a few mm or merge them")
        keep.append(i)
        last = q
    return d.loc[keep].reset_index(drop=True)


# --------------------------------------------------------------------------
# 3. Path geometry: exact at photos, smooth and close at transit points
# --------------------------------------------------------------------------
def clearance_model(raw):
    """No obstacle map is given, so estimate: clearance at the nearest point of the
    input path minus our distance from that point. Returns None without columns."""
    cl = [c for c in ("steel_clearance_m", "wire_clearance_m") if c in raw.columns]
    if not cl:
        return None
    xyz = raw[["x_m", "y_m", "z_m"]].to_numpy(float)
    s0 = np.r_[0, np.cumsum(np.linalg.norm(np.diff(xyz, axis=0), axis=1))]
    ss = np.arange(0, s0[-1] + 0.01, 0.01)
    tree = cKDTree(np.column_stack([np.interp(ss, s0, xyz[:, k]) for k in range(3)]))
    c = np.interp(ss, s0, np.nan_to_num(raw[cl].min(axis=1).to_numpy(float), nan=1e9))

    def estimate(points):
        off, i = tree.query(points)
        return c[i] - off, off
    return estimate


def remove_spurs(d, p: Params, est=None):
    """Delete transit points where the path pokes out and comes straight back."""
    xyz = d[["x_m", "y_m", "z_m"]].to_numpy(float)
    photo = (d.kind == "photo").to_numpy()
    keep = list(range(len(d)))
    while True:
        worst = None
        for n in range(1, len(keep) - 1):
            i = keep[n]
            if photo[i]:
                continue
            a, b, c = xyz[keep[n - 1]], xyz[i], xyz[keep[n + 1]]
            u, w = b - a, c - b
            cos = u @ w / max(np.linalg.norm(u) * np.linalg.norm(w), 1e-12)
            if cos >= math.cos(math.radians(p.spur_angle)):
                continue
            ac = c - a
            f = np.clip((b - a) @ ac / max(ac @ ac, 1e-12), 0, 1)
            depth = np.linalg.norm(b - a - f * ac)
            # depth is how far the point sticks out beyond the shortcut
            if est is not None:   # the shortcut must keep the clearance
                if est(a + np.linspace(0, 1, 50)[:, None] * ac)[0].min() < p.min_clear + 0.01:
                    continue
            gone = xyz[keep[n - 1] + 1:keep[n + 1]]
            f2 = np.clip((gone - a) @ ac / max(ac @ ac, 1e-12), 0, 1)
            depth = np.linalg.norm(gone - a - f2[:, None] * ac, axis=1).max()
            if depth <= p.spur_max and (worst is None or cos < worst[0]):
                worst = (cos, n)
        if worst is None:
            break
        del keep[worst[1]]
    return d.iloc[keep].reset_index(drop=True)


def resample(d, p: Params, est=None):
    """Dense samples on the straight-line path. Photo points are always samples."""
    xyz = d[["x_m", "y_m", "z_m"]].to_numpy(float)
    s_wp = np.r_[0, np.cumsum(np.linalg.norm(np.diff(xyz, axis=0), axis=1))]
    anchors = sorted(set([0, len(d) - 1] + list(np.where(d.kind == "photo")[0])))
    s, nodes = [0.0], [0]
    for a, b in zip(anchors[:-1], anchors[1:]):
        L = s_wp[b] - s_wp[a]
        n = max(p.min_pieces, int(math.ceil(L / p.ds)))
        s.extend(np.linspace(s_wp[a], s_wp[b], n + 1)[1:])
        nodes.append(len(s) - 1)
    s = np.array(s)
    interp = lambda col: np.interp(s, s_wp, col)
    ref = np.column_stack([interp(xyz[:, k]) for k in range(3)])
    radius = np.full(len(s), p.max_dev)
    if est is not None:
        radius = np.clip(est(ref)[0] - p.min_clear, 0, p.max_dev)
    return dict(s=s, ref=ref, radius=radius,
                anchors=anchors, nodes=np.array(nodes), s_wp=s_wp)


def smooth(ref, s, radius, breaks, length, iters=6000, tol=2e-5):
    """minimise |q-ref|^2 + length^4 |q''|^2  subject to |q-ref| <= radius (ADMM)."""
    n = len(s)
    h = np.maximum(np.diff(s), 1e-6)
    i = np.array([k for k in range(1, n - 1) if k not in breaks])
    h1, h2 = h[i - 1], h[i]
    w = length**2 / ((h1 + h2) / 2)
    rows = np.repeat(np.arange(len(i)), 3)
    cols = np.stack([i - 1, i, i + 1], 1).ravel()
    vals = np.stack([w / h1, -w * (1 / h1 + 1 / h2), w / h2], 1).ravel()
    D = sparse.csc_matrix((vals, (rows, cols)), shape=(len(i), n))
    rho = 20.0
    solve = splu((D.T @ D + (1 + rho) * sparse.identity(n)).tocsc()).solve
    z, u = ref.copy(), np.zeros_like(ref)
    for _ in range(iters):
        q = solve(ref + rho * (z - u))
        off = q + u - ref
        norm = np.linalg.norm(off, axis=1)
        scale = np.minimum(1, radius / np.maximum(norm, 1e-12))
        z_new = ref + off * scale[:, None]
        u += q - z_new
        done = max(np.abs(q - z_new).max(), np.abs(z_new - z).max()) < tol
        z = z_new
        if done:
            break
    return z


def geometry(d, p: Params, est=None):
    g = resample(d, p, est)
    s, ref, nodes = g["s"], g["ref"], g["nodes"]
    photo_nodes = {int(nodes[j]) for j, a in enumerate(g["anchors"]) if d.kind[a] == "photo"}
    # full stop where the path turns back sharply at a photo
    stops = {0, len(s) - 1}
    for k in nodes[1:-1]:
        a = np.searchsorted(s, s[k] - 0.3)
        b = min(np.searchsorted(s, s[k] + 0.3), len(s) - 1)
        a = max(a, nodes[nodes < k].max())
        b = min(b, nodes[nodes > k].min())
        u1, u2 = ref[k] - ref[a], ref[b] - ref[k]
        c = u1 @ u2 / max(np.linalg.norm(u1) * np.linalg.norm(u2), 1e-12)
        if math.degrees(math.acos(np.clip(c, -1, 1))) > p.stop_angle:
            stops.add(int(k))
    radius = g["radius"].copy()
    for k in photo_nodes | {0, len(s) - 1}:
        radius[k] = 0
    q = smooth(ref, s, radius, stops, p.smooth_len)
    # second pass measures bending against the real distance of the first result
    s2 = np.r_[0, np.cumsum(np.maximum(np.linalg.norm(np.diff(q, axis=0), axis=1), 0.01))]
    q = smooth(ref, s2, radius, stops, p.smooth_len)
    # where the clearance estimate is still short, pull back towards the input path
    for _ in range(10):
        if est is None:
            break
        short = p.min_clear + 0.02 - est(q)[0]
        short[radius <= 0] = 0
        if short.max() <= 0:
            break
        radius = np.where(short > 0, np.clip(radius - short - 0.01, 0, None), radius)
        q = smooth(ref, s2, radius, stops, p.smooth_len)
    g.update(q=q, stops=stops, photo_nodes=photo_nodes)
    camera_angles(d, g)
    return g


def camera_angles(d, g):
    """Only photo angles matter. Ease from one photo's angle to the next with
    10t^3 - 15t^4 + 6t^5: no camera turning speed or acceleration at a photo."""
    q, nodes = g["q"], g["nodes"]
    dist = np.r_[0, np.cumsum(np.linalg.norm(np.diff(q, axis=0), axis=1))]
    a = g["anchors"]
    yaw_a = np.unwrap(d.yaw_deg.to_numpy(float)[a], period=360)
    tilt_a = d.tilt_deg.to_numpy(float)[a]
    yaw, tilt = np.zeros(len(q)), np.zeros(len(q))
    for j in range(len(nodes) - 1):
        i0, i1 = nodes[j], nodes[j + 1]
        t = (dist[i0:i1 + 1] - dist[i0]) / max(dist[i1] - dist[i0], 1e-9)
        e = t**3 * (10 - 15 * t + 6 * t * t)
        yaw[i0:i1 + 1] = yaw_a[j] + (yaw_a[j + 1] - yaw_a[j]) * e
        tilt[i0:i1 + 1] = tilt_a[j] + (tilt_a[j + 1] - tilt_a[j]) * e
    g.update(yaw_s=yaw, tilt_s=tilt)


# --------------------------------------------------------------------------
# 4. Speed limit at every sample
# --------------------------------------------------------------------------
def speed_limits(d, g, p: Params):
    g["dist"] = {}                              # camera-to-target distance at photos
    q = g["q"]
    seg = np.diff(q, axis=0)
    h = np.maximum(np.linalg.norm(seg, axis=1), 1e-9)
    u = seg / h[:, None]
    n = len(q)
    T = np.zeros((n, 3)); K = np.zeros((n, 3))
    T[0], T[-1] = u[0], u[-1]
    mid = u[:-1] + u[1:]
    T[1:-1] = mid / np.maximum(np.linalg.norm(mid, axis=1), 1e-9)[:, None]
    K[1:-1] = (u[1:] - u[:-1]) / ((h[:-1] + h[1:]) / 2)[:, None]
    # any remaining kink (> 30 deg between neighbouring pieces) also needs a stop
    kink = np.where((u[:-1] * u[1:]).sum(1) < math.cos(math.radians(30)))[0] + 1
    g["stops"] |= {int(k) for k in kink}
    for k in g["stops"]:
        K[k] = 0

    def per_s(a):                     # |d(angle)/ds| at each sample
        r = np.abs(np.diff(a)) / h
        return np.r_[r[0], np.maximum(r[:-1], r[1:]), r[-1]]
    dyaw, dtilt = per_s(g["yaw_s"]), per_s(g["tilt_s"])
    big = 1e9
    div = lambda a, b: a / np.maximum(b, 1e-12)
    lim = {
        "horizontal": div(p.vh_max, np.hypot(T[:, 0], T[:, 1])),
        "vertical": np.where(T[:, 2] >= 0, div(p.vup_max, T[:, 2]), div(p.vdown_max, -T[:, 2])),
        # 8 % reserve covers the error of working with small straight pieces
        "turning": np.minimum(np.sqrt(div(0.92 * p.a_lat_h, np.hypot(K[:, 0], K[:, 1]))),
                              np.sqrt(div(0.92 * p.a_lat_v, np.abs(K[:, 2])))),
        "yaw rate": div(p.yaw_rate, dyaw),
        "gimbal rate": div(p.gimbal_rate, dtilt),
        "photo blur": np.full(n, big),
        "photo interval": np.full(n, big),
    }
    # photo blur: pixels = v * t_shutter * f_px / distance
    nodes, anchors = g["nodes"], g["anchors"]
    for j, a in enumerate(anchors):
        if d.kind[a] != "photo":
            continue
        k = nodes[j]
        dist = p.aim_dist
        if {"aim_x_m", "aim_y_m", "aim_z_m"} <= set(d.columns):
            v = d.loc[a, ["aim_x_m", "aim_y_m", "aim_z_m"]].to_numpy(float) - q[k]
            if np.isfinite(v).all():
                dist = max(np.linalg.norm(v), 1.0)
        lim["photo blur"][k] = p.blur_px * dist / (p.shutter * p.f_px)
        g.setdefault("dist", {})[int(k)] = dist
    # [Rios25] Eq. (1) rearranged: time between two photos >= Ip + 0.1
    length = np.r_[0, np.cumsum(h)]
    for j in range(len(nodes) - 1):
        a, b = nodes[j], nodes[j + 1]
        if int(a) in g["photo_nodes"] and int(b) in g["photo_nodes"]:
            cap = (length[b] - length[a]) / (p.photo_interval + 0.1)
            lim["photo interval"][a:b + 1] = np.minimum(lim["photo interval"][a:b + 1], cap)
    stack = np.stack(list(lim.values()))
    vlim = stack.min(axis=0)
    reason = np.array(list(lim.keys()))[stack.argmin(axis=0)]
    for k in g["stops"]:
        vlim[k] = 0
        reason[k] = "stop"
    Tz = np.abs(u[:, 2])
    Th = np.hypot(u[:, 0], u[:, 1])
    at = np.minimum(div(p.a_tan_h, Th), div(p.a_tan_v, Tz))
    at = np.minimum(at, p.a_tan_h)
    return dict(vlim=vlim, reason=reason, lim=lim, at=at, h=h, T=T, K=K, u=u)


# --------------------------------------------------------------------------
# 5. Accelerate / brake (the trapezoid of [Li25] Eqs. (13)-(14), sample by sample)
# --------------------------------------------------------------------------
def accel_pass(ub, h, at):
    """Largest speeds <= ub that respect  v_next^2 <= v^2 + 2*a*h  both ways."""
    v = ub.copy()
    for i in range(len(h)):
        v[i + 1] = np.minimum(v[i + 1], np.sqrt(v[i]**2 + 2 * at[i] * h[i]))
    for i in range(len(h) - 1, -1, -1):
        v[i] = np.minimum(v[i], np.sqrt(v[i + 1]**2 + 2 * at[i] * h[i]))
    return v


def segment_times(v, h, at):
    vs = v[:-1] + v[1:]
    t = np.where(vs > 1e-9, 2 * h / np.maximum(vs, 1e-9), 0.0)
    z = vs <= 1e-9                              # stop to stop: triangle, Eq. (14)
    if v.ndim == 1:
        t[z] = 2 * np.sqrt(h[z] / at[z])
    return t


# --------------------------------------------------------------------------
# 6. Energy ([Li25] Eqs. (4)-(8)) and dynamic programming (Eqs. (20)-(23))
# --------------------------------------------------------------------------
def energy_terms(v, h, at, dz, power, p):
    """v: (samples,) or (samples, options). Returns propulsion, climb, kinetic, time."""
    col = (lambda a: a) if v.ndim == 1 else (lambda a: a[:, None])
    t = segment_times(v, col(h), col(at))
    vm = (v[:-1] + v[1:]) / 2
    if v.ndim == 1:
        z = (v[:-1] + v[1:]) <= 1e-9
        vm = np.where(z, np.sqrt(at * h) / 2, vm)
    prop = (power(vm) * t).sum(axis=0)
    climb = p.mass * p.g * np.clip(dz, 0, None).sum()
    kin = 0.5 * p.mass * np.clip(np.diff(v**2, axis=0), 0, None).sum(axis=0)
    return prop, climb, kin, t.sum(axis=0)


def optimise(g, L, power, p):
    """Choose a cruise speed for each photo-to-photo section with least energy."""
    nodes = g["nodes"]
    vlim, h, at = L["vlim"], L["h"], L["at"]
    base = accel_pass(vlim, h, at)               # fastest feasible profile
    caps = p.v_min + (max(p.vh_max, p.vup_max) - p.v_min) / p.n_cap * np.arange(p.n_cap + 1)
    caps = np.r_[caps, 1e9]                      # last option: no extra cap
    levels = np.linspace(0, 1, p.n_node)
    levels = [np.unique(np.round(base[k] * levels, 6)) for k in nodes]
    cost = np.zeros(1)                           # TE(0) = 0, Eq. (22)
    back = []
    for j in range(len(nodes) - 1):
        a, b = nodes[j], nodes[j + 1]
        vin, vout = levels[j], levels[j + 1]
        I, O, C = np.meshgrid(np.arange(len(vin)), np.arange(len(vout)),
                              np.arange(len(caps)), indexing="ij")
        I, O, C = I.ravel(), O.ravel(), C.ravel()
        ub = np.minimum(vlim[a:b + 1, None], caps[C][None, :])
        ub[0] = np.minimum(ub[0], vin[I])
        ub[-1] = np.minimum(ub[-1], vout[O])
        v = accel_pass(ub, h[a:b], at[a:b])
        ok = (np.abs(v[0] - vin[I]) < 1e-5) & (np.abs(v[-1] - vout[O]) < 1e-5)
        # a zero-speed sample pair inside a section is only allowed at real stops
        z = (v[:-1] + v[1:]) <= 1e-9
        ok &= ~z.any(axis=0) | np.all(~z | ((vlim[a:b] + vlim[a + 1:b + 1]) <= 1e-9)[:, None], axis=0)
        prop, climb, kin, t = energy_terms(v, h[a:b], at[a:b], np.diff(g["q"][a:b + 1, 2]), power, p)
        if z.any():
            tz = np.where(z, 2 * np.sqrt(h[a:b] / at[a:b])[:, None], 0).sum(axis=0)
            t = t + tz
            prop = prop + power(0.0) * tz
        c = np.where(ok, cost[I] + prop + climb + kin + p.time_weight * t, np.inf)
        c = c.reshape(len(vin), len(vout), len(caps))
        flat = c.transpose(1, 0, 2).reshape(len(vout), -1)
        best = flat.argmin(axis=1)
        cost = flat[np.arange(len(vout)), best]   # Eq. (21)
        if not np.isfinite(cost).any():
            raise SystemExit(f"no feasible speed profile in section {j}")
        back.append([(bi // len(caps), bi % len(caps)) for bi in best])
    o = int(np.argmin(cost))
    ub = vlim.copy()
    chosen = np.zeros(len(nodes) - 1)
    for j in range(len(nodes) - 2, -1, -1):       # Eq. (23): read back the best choices
        i, c = back[j][o]
        a, b = nodes[j], nodes[j + 1]
        ub[a:b + 1] = np.minimum(ub[a:b + 1], caps[c])
        ub[b] = min(ub[b], levels[j + 1][o])
        ub[a] = min(ub[a], levels[j][i])
        chosen[j] = caps[c]
        o = i
    return ub, chosen


def rotation_state(v, g, L, p):
    """Camera accelerations along the profile and total blur at every photo."""
    t = segment_times(v, L["h"], L["at"])
    tm = (t[:-1] + t[1:]) / 2
    out = {}
    for key in ("yaw_s", "tilt_s"):
        rate = np.diff(g[key]) / t
        out[key] = np.abs(np.diff(rate)) / tm
    blur = {}
    for k, dist in g["dist"].items():
        around = [i for i in (k - 1, k) if 0 <= i < len(t)]
        if k in g["stops"]:
            rot = 0.0                              # hovering: nothing moves
        else:
            yr = np.mean([(g["yaw_s"][i + 1] - g["yaw_s"][i]) / t[i] for i in around])
            tr = np.mean([(g["tilt_s"][i + 1] - g["tilt_s"][i]) / t[i] for i in around])
            rot = math.radians(math.hypot(yr * math.cos(math.radians(g["tilt_s"][k])), tr))
        blur[k] = p.f_px * p.shutter * (v[k] / dist + rot)
    return out["yaw_s"], out["tilt_s"], blur


def limit_rotation(ub, g, L, p):
    """Slow down locally until camera accelerations and photo blur are acceptable."""
    ub = ub.copy()
    for it in range(1500):
        v = accel_pass(ub, L["h"], L["at"])
        ya, ta, blur = rotation_state(v, g, L, p)
        bad = np.where((ya > p.yaw_acc) | (ta > p.gimbal_acc))[0] + 1
        bad = np.r_[bad, [k for k, b in blur.items() if b > p.blur_px * 1.0000001]].astype(int)
        if not len(bad):
            return v
        idx = np.unique(np.clip(bad[:, None] + np.arange(-4, 5), 0, len(v) - 1))
        ub[idx] = np.minimum(ub[idx], v[idx] * 0.97)
    raise SystemExit("could not satisfy camera limits; raise --yaw-acc / --gimbal-acc")


# --------------------------------------------------------------------------
# 7. Motion profiles: put the path on a clock
# --------------------------------------------------------------------------
ORDERS = {"trapezoid": 2, "scurve": 3, "snap": 4}


def filter_times(order, p):
    """Widths of the moving-average filters. Acceleration of the trapezoid motion
    lies in [-a, +a], so one filter of width T1 keeps |jerk| <= 2a/T1, and a
    second one of width T2 keeps |snap| <= 2*jerk_max/T2."""
    a = p.a_tan_h
    times = []
    if order >= 3:
        times.append(2 * a / p.jerk_max)
    if order >= 4:
        times.append(2 * p.jerk_max / p.snap_max)
    return times


def moving_average(x, n):
    """Average of the last n samples; the signal rests before and after."""
    y = x - x[0]
    ext = np.r_[np.zeros(n - 1), y, np.full(n - 1, y[-1])]
    return x[0] + np.convolve(ext, np.full(n, 1.0 / n), mode="valid")


def section_motion(v, L, S, a, b, p):
    """Distance along the path every dt, stop a to stop b, constant
    acceleration on every small piece: s = s_i + v_i*t + a_i*t^2/2."""
    h, at = L["h"][a:b], L["at"][a:b]
    vv = v[a:b + 1]
    T = segment_times(vv, h, at)
    t0 = np.r_[0.0, np.cumsum(T)]
    t = np.minimum(np.arange(int(math.ceil(t0[-1] / p.dt)) + 1) * p.dt, t0[-1])
    i = np.clip(np.searchsorted(t0, t, side="right") - 1, 0, len(T) - 1)
    tau = t - t0[i]
    acc = (vv[i + 1] - vv[i]) / T[i]
    s = S[a + i] + vv[i] * tau + 0.5 * acc * tau**2
    z = (vv[i] + vv[i + 1]) <= 1e-9              # triangle between two stops
    if z.any():
        j, tz = i[z], tau[z]
        s[z] = S[a + j] + np.where(tz <= T[j] / 2, 0.5 * at[j] * tz**2,
                                   h[j] - 0.5 * at[j] * (T[j] - tz)**2)
    s[-1] = S[b]
    return s


def motion(d, g, L, v, order, p):
    """Complete time history s(t) for one profile order."""
    S = np.r_[0, np.cumsum(L["h"])]
    stops = sorted(g["stops"])
    widths = [max(1, int(round(T / p.dt))) for T in filter_times(order, p)]
    hold = lambda k: int(round(p.dwell / p.dt)) if k in g["photo_nodes"] else 0
    parts = [np.full(hold(stops[0]) + 1, S[stops[0]])]
    stop_time, count = {stops[0]: hold(stops[0]) / 2 * p.dt}, len(parts[0])
    for a, b in zip(stops[:-1], stops[1:]):
        s = section_motion(v, L, S, a, b, p)
        for n in widths:
            s = moving_average(s, n)
        s[-1] = S[b]
        wait = np.full(hold(b), S[b])
        parts += [s[1:], wait]
        count += len(s) - 1
        stop_time[b] = (count - 1 + len(wait) / 2) * p.dt
        count += len(wait)
    s = np.concatenate(parts)
    t = np.arange(len(s)) * p.dt
    shots = []
    for j, a in enumerate(g["anchors"]):
        if d.kind[a] != "photo":
            continue
        k = int(g["nodes"][j])
        if k in g["stops"]:                      # fired in the middle of a hover
            ts = stop_time[k]
        else:                                    # fired as the drone passes
            m = int(np.searchsorted(s, S[k]))
            ts = float(np.interp(S[k], s[m - 1:m + 1], t[m - 1:m + 1]))
        shots.append((k, ts, int(d.photo_number[a]), a))
    return dict(t=t, s=s, S=S, shots=shots, total=float(t[-1]))


def states(g, L, m, p):
    """Position, velocity, acceleration and camera motion at every time step."""
    S, s, dt = m["S"], m["s"], p.dt
    # exact differences of the filtered distance (so the filter guarantees hold)
    pad = np.r_[np.full(4, s[0]), s, np.full(4, s[-1])]
    d1, d2 = np.diff(pad) / dt, np.diff(pad, 2) / dt**2
    d3, d4 = np.diff(pad, 3) / dt**3, np.diff(pad, 4) / dt**4
    n = len(s)
    sd = (d1[3:3 + n] + d1[4:4 + n]) / 2         # centred at each time
    sdd = d2[3:3 + n]
    on = lambda arr: np.interp(s, S, arr)
    vec = lambda arr: np.column_stack([on(arr[:, k]) for k in range(3)])
    T, K = vec(L["T"]), vec(L["K"])
    out = dict(pos=vec(g["q"]), vel=sd[:, None] * T,
               acc=sdd[:, None] * T + (sd**2)[:, None] * K,
               speed=sd, acc_s=sdd,
               jerk_s=(d3[2:2 + n] + d3[3:3 + n]) / 2, snap_s=d4[2:2 + n],
               max_jerk=float(np.abs(d3).max()), max_snap=float(np.abs(d4).max()))
    for key, name in (("yaw_s", "yaw"), ("tilt_s", "tilt")):
        a1 = np.gradient(g[key], S)
        a2 = np.gradient(a1, S)
        out[name] = on(g[key])
        out[name + "_rate"] = on(a1) * sd
        out[name + "_acc"] = on(a2) * sd**2 + on(a1) * sdd
    return out


def violations(g, L, m, x, p):
    """Boolean mask of time steps (and list of photo nodes) that break a limit."""
    tol = 1.001                                   # 0.1 % numerical tolerance
    vel, acc = x["vel"], x["acc"]
    bad = ((np.hypot(vel[:, 0], vel[:, 1]) > p.vh_max * tol)
           | (vel[:, 2] > p.vup_max * tol) | (-vel[:, 2] > p.vdown_max * tol)
           | (np.hypot(acc[:, 0], acc[:, 1]) > math.hypot(p.a_lat_h, p.a_tan_h) * tol)
           | (np.abs(acc[:, 2]) > (p.a_lat_v + p.a_tan_v) * tol)
           | (np.abs(x["yaw_rate"]) > p.yaw_rate * tol)
           | (np.abs(x["tilt_rate"]) > p.gimbal_rate * tol)
           | (np.abs(x["yaw_acc"]) > p.yaw_acc * tol)
           | (np.abs(x["tilt_acc"]) > p.gimbal_acc * tol))
    blur, slow = {}, []
    for k, ts, *_ in m["shots"]:
        at = lambda arr: float(np.interp(ts, m["t"], arr))
        rot = math.radians(math.hypot(at(x["yaw_rate"]) * math.cos(math.radians(at(x["tilt"]))),
                                      at(x["tilt_rate"])))
        blur[k] = p.f_px * p.shutter * (at(x["speed"]) / g["dist"][k] + rot)
        if blur[k] > p.blur_px * tol:
            slow.append(k)
    for one, two in zip(m["shots"][:-1], m["shots"][1:]):
        if two[1] - one[1] < p.photo_interval + 0.1 - p.dt:
            slow.extend(range(one[0], two[0] + 1))
    return bad, slow, blur


def plan_profile(d, g, L, start, order, p):
    """Plan one profile; slow down locally until every limit holds."""
    ub = start.copy()
    for it in range(600):
        v = accel_pass(ub, L["h"], L["at"])
        m = motion(d, g, L, v, order, p)
        x = states(g, L, m, p)
        bad, slow, blur = violations(g, L, m, x, p)
        if not bad.any() and not slow:
            return dict(v=v, m=m, x=x, blur=blur, iterations=it)
        nodes = np.searchsorted(m["S"], m["s"][bad])
        idx = np.r_[nodes, np.array(slow, int)].astype(int)
        idx = np.unique(np.clip(idx[:, None] + np.arange(-6, 7), 0, len(v) - 1))
        ub[idx] = np.minimum(ub[idx], v[idx] * 0.97)
    raise SystemExit(f"order {order}: could not satisfy all limits "
                     f"({int(bad.sum())} time steps left); relax a limit")


# --------------------------------------------------------------------------
# 8. Output table, checks, energy
# --------------------------------------------------------------------------
def sample(g, L, plan, rate, p):
    m, x = plan["m"], plan["x"]
    shot_t = {round(float(t), 6): num for _, t, num, _ in m["shots"]}
    times = np.unique(np.round(np.r_[np.arange(0, m["total"], 1 / rate), m["total"],
                                     np.array(list(shot_t), float)], 6))
    at = lambda arr: np.interp(times, m["t"], arr)
    cols = {"t_s": times}
    for key, names in (("pos", ("x_m", "y_m", "z_m")),
                       ("vel", ("vx_mps", "vy_mps", "vz_mps"))):
        for k, name in enumerate(names):
            cols[name] = at(x[key][:, k])
    cols["speed_mps"] = at(x["speed"])
    for k, name in enumerate(("ax_mps2", "ay_mps2", "az_mps2")):
        cols[name] = at(x["acc"][:, k])
    cols.update(accel_along_mps2=at(x["acc_s"]), jerk_along_mps3=at(x["jerk_s"]),
                snap_along_mps4=at(x["snap_s"]),
                yaw_deg=(at(x["yaw"]) + 180) % 360 - 180, yaw_rate_dps=at(x["yaw_rate"]),
                gimbal_tilt_deg=at(x["tilt"]), gimbal_rate_dps=at(x["tilt_rate"]),
                distance_m=at(m["s"]))
    # a trapezoid has no finite jerk, an S-curve no finite snap: leave blank
    if plan["order"] < 3:
        cols["jerk_along_mps3"] = np.full(len(times), np.nan)
    if plan["order"] < 4:
        cols["snap_along_mps4"] = np.full(len(times), np.nan)
    num = [shot_t.get(round(float(t), 6)) for t in times]
    cols["take_photo"] = [int(n is not None) for n in num]
    cols["photo_number"] = ["" if n is None else n for n in num]
    return pd.DataFrame(cols)


def energy_report(plan, power, p):
    """[Li25] Eqs. (4)-(8) summed over the time steps (climbing and speeding up only)."""
    x, m = plan["x"], plan["m"]
    sp, z = np.abs(x["speed"]), x["pos"][:, 2]
    prop = float(np.sum(power((sp[:-1] + sp[1:]) / 2)) * p.dt)
    climb = float(p.mass * p.g * np.clip(np.diff(z), 0, None).sum())
    kin = float(0.5 * p.mass * np.clip(np.diff(sp**2), 0, None).sum())
    total = prop + climb + kin
    signed = float(prop + p.mass * p.g * (z[-1] - z[0]))
    return dict(propulsion_J=prop, climb_J=climb, kinetic_J=kin, total_J=total,
                total_with_signed_terms_J=signed, total_Wh=total / 3600,
                battery_percent=100 * total / 3600 / p.battery_wh, time_s=m["total"])


def check(raw, d, g, L, plan, traj, p, est=None):
    m, x, order = plan["m"], plan["x"], plan["order"]
    shot_rows = traj[traj.take_photo == 1]
    want = d.loc[[a for *_, a in m["shots"]]]
    err = np.linalg.norm(shot_rows[["x_m", "y_m", "z_m"]].to_numpy() -
                         want[["x_m", "y_m", "z_m"]].to_numpy(), axis=1)
    yaw_err = np.abs((shot_rows.yaw_deg.to_numpy() - want.yaw_deg.to_numpy() + 180) % 360 - 180)
    tilt_err = np.abs(shot_rows.gimbal_tilt_deg.to_numpy() - want.tilt_deg.to_numpy())
    dev = np.linalg.norm(g["q"] - g["ref"], axis=1)
    tr = raw[raw.kind == "transit"][["x_m", "y_m", "z_m"]].to_numpy()
    miss = cKDTree(g["q"]).query(tr)[0] if len(tr) else np.zeros(1)
    st = np.diff([x_[1] for x_ in m["shots"]])
    vel, acc = x["vel"], x["acc"]
    top = lambda arr: float(np.max(np.abs(arr)))
    # jerk of the full 3-D motion, bends included, seen over 0.1 s steps
    step = max(1, int(round(0.1 / p.dt)))
    j3 = np.linalg.norm(np.diff(x["pos"][::step], 3, axis=0), axis=1) / (step * p.dt)**3
    rep = dict(
        order=order, filter_widths_s=filter_times(order, p), replan_iterations=plan["iterations"],
        waypoints=len(raw), spur_points_removed=len(raw) - len(d),
        photos=len(m["shots"]), photos_taken=int(len(shot_rows)),
        full_stops=len(g["stops"]), photo_stops=len(g["stops"] & g["photo_nodes"]),
        original_length_m=float(np.linalg.norm(np.diff(
            raw[["x_m", "y_m", "z_m"]].to_numpy(), axis=0), axis=1).sum()),
        final_length_m=float(L["h"].sum()), flight_time_s=m["total"],
        mean_speed_mps=float(L["h"].sum() / m["total"]),
        max_speed_mps=top(x["speed"]),
        max_horizontal_speed_mps=float(np.hypot(vel[:, 0], vel[:, 1]).max()),
        max_climb_mps=float(vel[:, 2].max()), max_descent_mps=float(-vel[:, 2].min()),
        max_horizontal_acc_mps2=float(np.hypot(acc[:, 0], acc[:, 1]).max()),
        max_vertical_acc_mps2=top(acc[:, 2]),
        max_along_acc_mps2=top(x["acc_s"]),
        max_along_jerk_mps3=x["max_jerk"] if order >= 3 else None,
        max_along_snap_mps4=x["max_snap"] if order >= 4 else None,
        rms_along_acc_mps2=float(np.sqrt(np.mean(x["acc_s"]**2))),
        rms_3d_jerk_mps3=float(np.sqrt(np.mean(j3**2))),
        p99_3d_jerk_mps3=float(np.percentile(j3, 99)),
        max_yaw_rate_dps=top(x["yaw_rate"]), max_yaw_acc_dps2=top(x["yaw_acc"]),
        max_gimbal_rate_dps=top(x["tilt_rate"]), max_gimbal_acc_dps2=top(x["tilt_acc"]),
        gimbal_tilt_range_deg=[float(x["tilt"].min()), float(x["tilt"].max())],
        max_photo_position_error_m=float(err.max(initial=0.0)),
        max_photo_yaw_error_deg=float(yaw_err.max(initial=0.0)),
        max_photo_tilt_error_deg=float(tilt_err.max(initial=0.0)),
        max_photo_blur_px=float(max(plan["blur"].values(), default=0.0)),
        min_time_between_photos_s=float(st.min()) if len(st) else None,
        max_path_shift_m=float(dev.max()),
        transit_miss_mean_m=float(miss.mean()), transit_miss_max_m=float(miss.max()),
    )
    if est is not None:
        S = m["S"]
        ss = np.arange(0, S[-1], 0.005)
        clear, off = est(np.column_stack([np.interp(ss, S, g["q"][:, k]) for k in range(3)]))
        rep["estimated_min_clearance_m"] = float(clear.min())
        rep["input_min_clearance_m"] = float(
            raw[[c for c in raw.columns if c.endswith("clearance_m")]].min().min())
        rep["max_distance_from_input_path_m"] = float(off.max())
    lim = dict(max_horizontal_speed_mps=p.vh_max, max_climb_mps=p.vup_max,
               max_descent_mps=p.vdown_max,
               max_horizontal_acc_mps2=math.hypot(p.a_lat_h, p.a_tan_h),
               max_vertical_acc_mps2=p.a_lat_v + p.a_tan_v,
               max_along_acc_mps2=p.a_tan_h,
               max_yaw_rate_dps=p.yaw_rate, max_yaw_acc_dps2=p.yaw_acc,
               max_gimbal_rate_dps=p.gimbal_rate, max_gimbal_acc_dps2=p.gimbal_acc,
               max_photo_blur_px=p.blur_px)
    if order >= 3:
        lim["max_along_jerk_mps3"] = p.jerk_max
    if order >= 4:
        lim["max_along_snap_mps4"] = p.snap_max
    rep["limit_check"] = {k: dict(value=round(rep[k], 4), limit=round(mx, 4),
                                  ok=bool(rep[k] <= mx * 1.002 + 1e-6)) for k, mx in lim.items()}
    if rep["min_time_between_photos_s"] is not None:
        need = p.photo_interval + 0.1
        rep["limit_check"]["min_time_between_photos_s"] = dict(
            value=round(rep["min_time_between_photos_s"], 4), limit=need,
            ok=rep["min_time_between_photos_s"] >= need - p.dt)
    return rep


def plot(path, d, g, L, plans):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    ph = d[d.kind == "photo"]
    fig = plt.figure(figsize=(12, 4.5))
    ax = fig.add_subplot(1, 2, 1, projection="3d")
    ax.plot(*g["q"].T, lw=0.8)
    ax.scatter(ph.x_m, ph.y_m, ph.z_m, s=10, c="red")
    ax.set_title("Path (red = photo points)")
    ax2 = fig.add_subplot(1, 2, 2)
    ax2.plot(g["q"][:, 0], g["q"][:, 1], lw=0.8)
    ax2.scatter(ph.x_m, ph.y_m, s=10, c="red"); ax2.axis("equal"); ax2.set_title("Top view")
    fig.tight_layout(); fig.savefig(path / "path.png", dpi=140); plt.close(fig)
    rows = (("s", "distance (m)"), ("speed", "speed (m/s)"), ("acc_s", "acceleration (m/s2)"),
            ("jerk_s", "jerk (m/s3)"), ("snap_s", "snap (m/s4)"))
    fig, axes = plt.subplots(len(rows), 1, figsize=(12, 11), sharex=True)
    for name, plan in plans.items():
        m, x = plan["m"], plan["x"]
        w = m["t"] <= 20
        for ax, (key, label) in zip(axes, rows):
            if (key == "jerk_s" and plan["order"] < 3) or (key == "snap_s" and plan["order"] < 4):
                continue
            ax.plot(m["t"][w], (m["s"] if key == "s" else x[key])[w], lw=0.9, label=name,
                    color=f"C{plan['order'] - 2}")      # same colour in every panel
            ax.set_ylabel(label)
    axes[0].legend(); axes[-1].set_xlabel("time (s), first 20 s")
    fig.tight_layout(); fig.savefig(path / "profiles.png", dpi=140); plt.close(fig)


def main(argv=None):
    ap = argparse.ArgumentParser(description="Waypoint CSV -> variable-velocity trajectory (Matrice 4E)")
    ap.add_argument("csv")
    ap.add_argument("-o", "--out", default="trajectory_out")
    ap.add_argument("--rate", type=float, default=10.0, help="output samples per second")
    ap.add_argument("--plot", action="store_true")
    ap.add_argument("--profile", choices=list(ORDERS), default="snap",
                    help="which profile becomes trajectory.csv")
    for f in fields(Params):
        ap.add_argument("--" + f.name.replace("_", "-"), type=type(f.default), default=f.default)
    a = ap.parse_args(argv)
    p = Params(**{f.name: getattr(a, f.name) for f in fields(Params)})
    if p.vh_max > p.spec_vh or p.vup_max > p.spec_vup or p.vdown_max > p.spec_vdown:
        raise SystemExit("a speed limit is above the aircraft specification")
    if math.hypot(p.a_lat_h, p.a_tan_h) > p.g * math.tan(math.radians(p.max_pitch_deg)):
        raise SystemExit("horizontal acceleration needs more than the 35 deg maximum pitch")
    if p.gimbal_rate > p.gimbal_rate_spec:
        raise SystemExit("gimbal rate is above specification")
    if a.rate <= 0 or p.ds <= 0 or p.dt <= 0 or p.jerk_max <= 0 or p.snap_max <= 0:
        raise SystemExit("--rate, --ds, --dt, --jerk-max and --snap-max must be positive")
    out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
    raw = load(a.csv, p)
    est = clearance_model(raw)
    d = remove_spurs(raw, p, est)
    power = Power(p)
    g = geometry(d, p, est)
    L = speed_limits(d, g, p)
    ub, chosen = optimise(g, L, power, p)
    start = limit_rotation(ub, g, L, p)
    plans, reports, tables = {}, {}, {}
    for name, order in ORDERS.items():
        plan = plan_profile(d, g, L, start, order, p)
        plan["order"] = order
        plans[name] = plan
        tables[name] = sample(g, L, plan, a.rate, p)
        reports[name] = check(raw, d, g, L, plan, tables[name], p, est)
        reports[name]["energy"] = energy_report(plan, power, p)
    traj, plan = tables[a.profile], plans[a.profile]
    v, m = plan["v"], plan["m"]
    rep = dict(selected_profile=a.profile, **reports[a.profile])
    rep["profiles"] = reports
    # same path and limits, other cruise-speed choices (trapezoid profile)
    rep["cruise_speed_comparison"] = {"optimised": reports["trapezoid"]["energy"]}
    for name, cap in (("no cruise cap", 1e9), ("cap 2 m/s", 2.0), ("cap 1 m/s", 1.0)):
        other = plan_profile(d, g, L, limit_rotation(np.minimum(L["vlim"], cap), g, L, p), 2, p)
        rep["cruise_speed_comparison"][name] = energy_report(other, power, p)
    rep["power_model"] = dict(P0=float(power.P0), Pi=float(power.Pi), c=float(power.c),
                              v0=float(power.v0), u_tip=float(power.u), disc_area=float(power.area))
    names, counts = np.unique(L["reason"], return_counts=True)
    rep["what_sets_the_speed_limit_percent_of_samples"] = {
        str(n): round(100 * float(c) / len(L["vlim"]), 1) for n, c in zip(names, counts)}
    rep["parameters"] = asdict(p)

    for name, table in tables.items():
        table.to_csv(out / f"trajectory_{name}.csv", index=False, float_format="%.6f")
    traj.to_csv(out / "trajectory.csv", index=False, float_format="%.6f")
    (out / "report.json").write_text(json.dumps(rep, indent=2))
    # dense debug table, handy for studying each step
    s = m["S"]
    # first time each path point is reached
    first = np.minimum(np.searchsorted(m["s"], s - 1e-9), len(m["t"]) - 1)
    pd.DataFrame(dict(distance_m=s, x_m=g["q"][:, 0], y_m=g["q"][:, 1], z_m=g["q"][:, 2],
                      speed_limit_mps=np.minimum(L["vlim"], 99), limited_by=L["reason"],
                      speed_mps=plan["x"]["speed"][first], time_s=m["t"][first])).to_csv(
        out / "speed_profile.csv", index=False, float_format="%.5f")
    if a.plot:
        plot(out, d, g, L, plans)
    print(f"{'profile':10s} {'time s':>8s} {'energy kJ':>10s} {'max jerk':>9s} {'max snap':>9s}  limits")
    failed = []
    for name, r in reports.items():
        bad = [f"{name}:{k}" for k, c in r["limit_check"].items() if not c["ok"]]
        failed += bad
        show = lambda v_: "jump" if v_ is None else f"{v_:.2f}"
        print(f"{name:10s} {r['flight_time_s']:8.1f} {r['energy']['total_J'] / 1000:10.2f} "
              f"{show(r['max_along_jerk_mps3']):>9s} {show(r['max_along_snap_mps4']):>9s}  "
              f"{'all met' if not bad else bad}")
    print(f"photos taken: {rep['photos_taken']}/{rep['photos']}; "
          f"trajectory.csv = {a.profile}; files in {out}/")
    if failed:
        print("WARNING: limits exceeded:", failed, file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
