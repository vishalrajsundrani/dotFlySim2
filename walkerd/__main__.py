#!/usr/bin/env python3
"""
walkerd — the supervisor, inside the container.

It owns every process the simulation is made of, enforces what may run
alongside what, and answers walker over a unix socket. Nothing else starts or
stops a unit; that single ownership is what makes the constraint rules real
rather than advisory.

    walkerd                 run the supervisor (walker starts it this way)
    walkerd status          one-shot status of a running walkerd, as text
"""

from __future__ import annotations

import argparse
import json
import os
import re
import signal
import socket
import subprocess
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import constraints                      # noqa: E402
import probes                           # noqa: E402
import bags as bagreg                   # noqa: E402
import cameras as camreg                # noqa: E402
import projects                         # noqa: E402
from mavguard import MavGuard           # noqa: E402
from rosnode import RosWatcher          # noqa: E402
from server import Server               # noqa: E402
from units import (FAILED, LogRule, RUNNING, STARTING, STOPPED,  # noqa: E402
                   Unit, UnitSpec)

# project.conf spells the setpoint frame the way a mission author thinks about
# it; the bridge names the same routes slightly differently.
_SETPOINT_ALIASES = {
    "velocity": "velocity", "enu_velocity": "velocity",
    "position": "position", "enu_position": "position",
    "body": "body", "body_velocity": "body", "flu": "body",
    "rc": "rc",
}

HOME = os.path.expanduser("~")
WS = os.path.join(HOME, "ws")
TOOLS = os.path.join(WS, "src", "tools")
BRIDGE = os.path.join(WS, "src", "bridge")
SIMSUPPORT = os.path.join(WS, "src", "simsupport")

# Wrapper video routes are owned by the aircraft's own services:
# start_perception decides which stereo direction streams, and
# camera_setup_streaming decides whether a payload feed is on. walkerd must
# NOT toggle the stereo routes from the render set -- doing so fights
# start_perception's direction bookkeeping and can stop a stream the operator
# did not touch. The payload route is kept in step with the chosen lens
# because that is what makes "select a lens, see it on the wrapper surface"
# true without an extra service call.
PAYLOAD_ROUTE = "main_camera_out"

RUNTIME = os.path.join(HOME, "gz_runtime")
SOCKET = os.environ.get("WALKERD_SOCKET", "/run/walker/walkerd.sock")


# ── readiness probes, per unit ───────────────────────────────────────────────
# Each returns True when the unit is USABLE, not merely alive. The difference
# matters: "Gazebo is running but has not finished loading the world" and
# "Gazebo is running" look identical to a process check and completely
# different to anything that then tries to spawn a model into it.

# Set once the Daemon exists; the probe closures read it.
WATCH: RosWatcher | None = None


def _sim_ready() -> bool:
    """
    Usable, not merely alive.

    Both halves matter and they fail differently: a missing PROCESS means
    something crashed or never started, while processes-up-but-no-telemetry
    means a link in the chain is not forwarding -- most often the XRCE agent.
    Reporting them as one thing is what makes "the simulation won't start"
    undiagnosable.
    """
    p = probes.process_links()
    if not (p["gazebo"] and p["px4"] and p["xrce_agent"] and p["ros_gz_bridge"]):
        return False
    # Read the persistent watcher's counters -- no new participant, no
    # discovery delay, no repeated rclpy init. See rosnode.py.
    return bool(WATCH and WATCH.ready(("clock", "imu")))


def _bridge_ready() -> bool:
    """
    The bridge is ready when the WRAPPER SURFACE is live, not when its process
    is. Those are far apart in time: the process starts in under a second and
    then spends several building ~46 routes and 56 service servers, and a
    project that starts in between finds half a surface.

    flight_status is the right thing to wait on because it is what every
    mission's first step blocks on.
    """
    return bool(WATCH and WATCH.ready(("w_status",)))


class Daemon:
    def __init__(self) -> None:
        global WATCH
        self.watch = RosWatcher()
        WATCH = self.watch
        # Always in PX4's MAVLink path; the lock only changes what it forwards.
        self.guard = MavGuard()
        self.units: dict[str, Unit] = {}
        self.server = Server(SOCKET, self.handle)
        self.selection = {"drone": "m4e", "world": "powerline",
                          "cameras": "none", "qgc_video": False,
                          # The payload lens the aircraft feeds to
                          # main_camera_stream. From walker.toml's
                          # [cameras] main_stream_default, so the wrapper has a
                          # picture as soon as a payload lens is rendered --
                          # which is what "select a camera and see it" means.
                          "active_lens": camreg.default_active_topic("m4e"),
                          # A Gazebo window by default: the usual reason to run
                          # a simulation is to watch it. CI and remote shells
                          # turn it off, and start_sim.sh falls back to
                          # headless by itself when DISPLAY does not answer.
                          "gui": True}
        # Topics of the cameras currently switched on. The set, not a profile:
        # every lens is individually controllable and a profile is only a
        # shortcut for a particular set.
        self.enabled_cameras: set[str] = set()
        # Which stereo direction walkerd is trying to put on the wrapper, and
        # the retry window for doing it. Rendering a pair is not enough for the
        # wrapper topics to exist: start_perception is what repoints and enables
        # the two outbound routes. walkerd asks for a rendered direction once
        # and retries briefly while the bridge and Gazebo discover each other.
        self._perception_target = ""
        self._perception_topics: list[str] = []
        self._perception_deadline = 0.0
        self._perception_next = 0.0
        # Every project instance ever started this run, in start order --
        # "project#1", "project#2", ... Each lives as its own Unit in
        # self.units, named by this id; this list is just the ordering and
        # the pruning cursor. project_pkg maps an id to the package it is
        # running, since the Unit itself only knows its argv.
        self._project_seq = 0
        self.project_order: list[str] = []
        self.project_pkg: dict[str, str] = {}
        self._define_units()

    # ── the unit table ───────────────────────────────────────────────────────

    def _define_units(self) -> None:
        def add(spec: UnitSpec) -> None:
            self.units[spec.name] = Unit(spec, self.server.broadcast)

        add(UnitSpec(
            name="sim",
            argv=["/bin/bash", "-lc", os.path.join(TOOLS, "start_sim.sh")],
            cwd=HOME,
            ready=_sim_ready,
            ready_timeout=180.0,
            # PX4 is not a program that stops politely on SIGINT from a script;
            # SIGTERM to the whole group is what actually ends the simulation.
            stop_signal=signal.SIGTERM,
            stop_timeout=25.0,
            description="Gazebo + PX4 SITL + XRCE agent + ros_gz_bridge",
            log_rules=[
                LogRule(r"^\[sim\]", "info"),
                LogRule(r"SYS_AUTOSTART|gz_bridge.*model:", "info"),
                LogRule(r"Preflight Fail|ERROR|Unknown model", "warn"),
                LogRule(r"\[commander\].*(Takeoff|Landing|Armed|Disarmed)", "info"),
            ],
        ))

        add(UnitSpec(
            name="bridge",
            argv=["python3", "-B", os.path.join(BRIDGE, "ROS_Bridge_Simty.py")],
            cwd=BRIDGE,
            ready=_bridge_ready,
            ready_timeout=120.0,
            # SIGINT: the bridge tears its endpoints down and says so. Killed,
            # it leaves the wrapper names on the graph for a few seconds and
            # the next start races its own corpse.
            stop_signal=signal.SIGINT,
            stop_timeout=20.0,
            description="PSDK wrapper surface: 41 telemetry + 5 command topics, 56 services",
            log_rules=[
                LogRule(r"^\[simty\]!", "warn"),
                LogRule(r"serving /wrapper|shutting down", "info"),
                LogRule(r"surface:|routes|services", "info"),
            ],
        ))

        # PROJECT UNITS ARE NOT DECLARED HERE.
        #
        # Every other unit is a fixed slot: one sim, one bridge, one recorder.
        # A project is not -- several C++ missions run at once, on the same
        # sim and bridge, each one a ros2 node walkerd happens to supervise.
        # So there is no static "project" entry in self.units; _op_start_project
        # creates a fresh Unit, named "project#<n>", every time one is started,
        # and it lives in self.units (and therefore on the dashboard, in logs,
        # attach, everything else keyed by unit name) for exactly as long as
        # that instance is interesting. See _op_start_project and
        # _prune_projects.
        self._project_log_rules = [
            # A mission's step transitions are the whole story, and
            # demo_orbit_mission's own logging convention is what these
            # match: "[STEP 12s] status=... mode=... height=..."
            LogRule(r"^\[[A-Z_]+ ", "info"),
            LogRule(r"telemetry is flowing|reached|finished|landed|starting the circle",
                    "info"),
            LogRule(r"ok$|: ok", "info"),
            LogRule(r"refused|not available|ERROR|could not|never switched", "warn"),
        ]

        add(UnitSpec(
            name="cameras",
            argv=["/bin/bash", "-c",
                  "set +u; source /opt/ros/jazzy/setup.bash; "
                  f"source {WS}/install/setup.bash 2>/dev/null; "
                  f"exec python3 -u {SIMSUPPORT}/camera_manager.py"],
            cwd=SIMSUPPORT,
            ready=None,
            stop_signal=signal.SIGINT,
            stop_timeout=10.0,
            description="holds one subscription per switched-on camera, which is "
                        "what makes Gazebo render it",
            log_rules=[LogRule(r"lens|mode|zoom|active", "info")],
        ))

        add(UnitSpec(
            name="rviz",
            argv=["/bin/bash", "-c",
                  "set +u; source /opt/ros/jazzy/setup.bash; "
                  f"source {WS}/install/setup.bash 2>/dev/null; "
                  f"exec rviz2 -d {WS}/config/rviz/flight.rviz"],
            cwd=HOME,
            ready=None,
            stop_signal=signal.SIGTERM,
            stop_timeout=12.0,
            description="RViz: TF, odometry, obstacle markers and any enabled camera",
            log_rules=[LogRule(r"error|Error|failed", "warn")],
        ))

        add(UnitSpec(
            name="looker",
            argv=["/bin/bash", "-c",
                  "set +u; source /opt/ros/jazzy/setup.bash; "
                  f"source {WS}/install/setup.bash 2>/dev/null; "
                  f"export PYTHONPATH={HOME}${{PYTHONPATH:+:$PYTHONPATH}}; "
                  "exec python3 -u -B -m ros2_looker"],
            cwd=HOME,
            env={"TERM": (os.environ.get("TERM")
                          if os.environ.get("TERM") not in (None, "", "dumb")
                          else "xterm-256color")},
            ready=None,
            stop_signal=signal.SIGINT,
            stop_timeout=8.0,
            description="ROS 2 topics/services browser (full-screen terminal)",
            raw_output=True,
        ))

        add(UnitSpec(
            name="qgc",
            argv=["/bin/bash", "-c",
                  "cd $HOME && exec ./QGroundControl-x86_64.AppImage "
                  "--appimage-extract-and-run"],
            cwd=HOME,
            env={"APPIMAGE_EXTRACT_AND_RUN": "1"},
            ready=None,
            stop_signal=signal.SIGTERM,
            stop_timeout=15.0,
            description="QGroundControl on MAVLink UDP 14550, behind the guard",
            log_rules=[LogRule(r"error|Error|failed|Connected", "info")],
        ))

        add(UnitSpec(
            name="record",
            argv=["/bin/true"],          # rewritten per recording, see op_start
            cwd=HOME,
            ready=None,
            # SIGINT, NOT SIGTERM. rosbag2 finalises the bag on Ctrl-C: it
            # writes metadata.yaml and closes the mcap. A killed recorder
            # leaves a directory `ros2 bag info` cannot read and `ros2 bag
            # play` will not open -- the whole flight, lost at the last step.
            stop_signal=signal.SIGINT,
            stop_timeout=30.0,
            description="ros2 bag record, writing straight into bags/",
            log_rules=[
                LogRule(r"^===", "info"),
                LogRule(r"Recording|Listening|error|Error", "info"),
            ],
        ))

        add(UnitSpec(
            name="replay",
            argv=["/bin/true"],          # rewritten per replay
            cwd=HOME,
            ready=None,
            stop_signal=signal.SIGINT,
            stop_timeout=15.0,
            description="ros2 bag play onto the wrapper surface",
            log_rules=[
                LogRule(r"^===", "info"),
                LogRule(r"error|Error|failed", "warn"),
            ],
        ))

    # ── state ────────────────────────────────────────────────────────────────

    # ── the RViz panel ───────────────────────────────────────────────────────

    def panel_state(self) -> dict:
        """
        What the RViz panel draws, digested so the panel does no work.

        Deliberately small and flat. Every value here is something a person
        glances at while watching the aircraft; anything needing a scroll bar
        belongs in walker, not in a dock inside RViz.
        """
        rates = self.watch.rates()
        status_hz = float(rates.get("w_status", 0.0))
        units = {n: u.state for n, u in self.units.items()}
        guard_locked = bool(self.guard.locked)
        battery = self.watch.last_battery
        return {
            "t": time.time(),
            "drone": self.selection.get("drone", "?"),
            "world": self.selection.get("world", "?"),
            "cameras": self.selection.get("cameras", "none"),
            "cameras_on": len(self.enabled_cameras),
            "units": units,
            "flight_lock": constraints.flight_lock_holder(self.running()) or "",
            "guard_locked": guard_locked,
            "guard": "locked" if guard_locked else "open",
            "telemetry": round(status_hz, 1),
            # Fresh means the wrapper flight_status topic is actually being
            # received, not merely that a cached last mode exists.
            "fresh": bool(status_hz > 0.2),
            "height": round(self.watch.last_height, 2),
            "armed": bool(self.watch.last_armed),
            "mode": self.watch.last_mode,
            "battery": None if battery is None else round(float(battery), 1),
        }

    def on_panel_command(self, verb: str) -> None:
        """
        Act on a button in the RViz panel.

        The panel owns no service clients and no policy: it sends a verb and
        walkerd does what walker's own keys would do. One place decides what
        "land" means.
        """
        verb = (verb or "").strip().lower()
        self.server.broadcast({"ev": "log", "unit": "rviz", "level": "info",
                               "t": time.time(), "text": f"panel: {verb}"})
        if verb in ("takeoff", "land", "estop"):
            service = {"takeoff": "takeoff", "land": "land",
                       "estop": "start_force_landing"}[verb]
            self.watch.call_wrapper_service(service)
        elif verb.startswith("cameras "):
            self.op_cameras({"profile": verb.split(None, 1)[1].strip()})

    def _sync_flight_lock(self) -> None:
        """
        Keep the MAVLink guard in step with who holds the flight lock.

        Called after every unit transition rather than only at start and stop,
        so a mission that EXITS ON ITS OWN releases QGC as surely as one that
        is stopped from the dashboard. A lock that is only released on the
        tidy path is a lock that eventually sticks.
        """
        holder = constraints.flight_lock_holder(self.running())
        was = self.guard.locked
        self.guard.set_locked(holder is not None, holder or "")
        if bool(holder) != was:
            self.server.broadcast({
                "ev": "log", "unit": "qgc", "level": "warn" if holder else "info",
                "t": time.time(),
                "text": (f"QGC is now an OBSERVER: {holder} holds the flight lock"
                         if holder else
                         "QGC has full control again: nothing holds the flight lock")})

    @staticmethod
    def _category(unit_name: str) -> str:
        """
        The name constraints.py reasons about, for a unit on the table.

        Every fixed unit is its own category. A project instance is not --
        "project#7" is a category of one, which would make the constraint
        table (one row per category) blind to it -- so every instance folds
        back to the single category "project", the way the old singleton
        unit used to BE that category.
        """
        return "project" if unit_name.startswith("project#") else unit_name

    def running(self) -> set[str]:
        return {self._category(n) for n, u in self.units.items()
                if u.state in (RUNNING, STARTING)}

    def running_projects(self) -> list[Unit]:
        return [u for n, u in self.units.items()
                if n.startswith("project#") and u.state in (RUNNING, STARTING)]

    def snapshot(self) -> dict:
        return {
            "units": [u.snapshot() for u in self.units.values()],
            "selection": dict(self.selection),
            "flight_lock": constraints.flight_lock_holder(self.running()),
            # walker greys out keys from THIS, rather than re-deriving the
            # rules on the host: one table, enforced and displayed from the
            # same place, so what the UI offers and what walkerd accepts can
            # never disagree.
            "editable": constraints.editable(self.running()),
            "guard": self.guard.status(),
            "composed": os.path.isfile(os.path.join(RUNTIME, "compose.json")),
        }

    # ── operations ───────────────────────────────────────────────────────────

    def op_start(self, req: dict) -> dict:
        name = req.get("unit", "")

        # Projects are not a slot in self.units -- see _define_units -- so
        # they are not looked up there at all. Every other unit is.
        if name == "project":
            return self._op_start_project(req)

        unit = self.units.get(name)
        if unit is None:
            # Naming the unit alone reads as if the unit were the reason for a
            # refusal, which is how a not-yet-implemented feature looks exactly
            # like a constraint violation on the dashboard.
            return {"ok": False, "error": "no such unit",
                    "reason": f"'{name}' is not a unit this walkerd knows",
                    "hint": f"units: {', '.join(self.units)}"}

        verdict = constraints.check(name, self.running())
        if not verdict.allowed:
            return {"ok": False, "error": "refused", "reason": verdict.reason,
                    "held_by": verdict.held_by, "hint": verdict.hint}

        if name == "record":
            err = self._prepare_record(req.get("args", {}) or {})
            if err:
                return {"ok": False, "error": "record", "reason": err}

        if name == "replay":
            err = self._prepare_replay(req.get("args", {}) or {})
            if err:
                return {"ok": False, "error": "replay", "reason": err}

        # The simulation is COMPOSED before it starts: which drone, which world
        # and which camera profile are decisions made on walker's screens, and
        # compose_sim.py turns them into the files PX4 and Gazebo will read.
        if name == "sim":
            # The window is a per-run choice, so it is passed at start rather
            # than baked into the unit.
            self.units["sim"].spec.env["SIM_HEADLESS"] = (
                "0" if self.selection.get("gui", True) else "1")
            err = self.compose()
            if err:
                return {"ok": False, "error": "compose failed", "reason": err}

        unit.start()
        return {"ok": True, "advisories": list(verdict.advisories)}

    def _new_project_id(self) -> str:
        self._project_seq += 1
        return f"project#{self._project_seq}"

    def _prune_projects(self, keep_finished: int = 10) -> None:
        """
        Forget old, finished project instances once there are too many.

        Every instance is kept around after it ends so its last log line and
        exit code are still on the dashboard a minute later -- but kept
        forever, a session that flies forty missions would grow self.units
        without bound. Only STOPPED/FAILED ones are ever dropped; anything
        still RUNNING or STARTING is never touched here.
        """
        finished = [iid for iid in self.project_order
                    if self.units.get(iid) and
                    self.units[iid].state in (STOPPED, FAILED)]
        excess = len(finished) - keep_finished
        for iid in finished[:max(0, excess)]:
            self.units.pop(iid, None)
            self.project_pkg.pop(iid, None)
            self.project_order.remove(iid)

    def _op_start_project(self, req: dict) -> dict:
        """
        Start ONE MORE project instance, alongside any already running.

        Unlike every other unit, a project is not a slot: self.units gets a
        brand new entry, "project#<n>", every time this is called, so two or
        twenty missions can fly on the same sim and bridge at once. walkerd
        enforces nothing between them -- see constraints.py -- they are
        independent ros2 nodes and it is on the operator to not fly two that
        fight over the same command topic.
        """
        verdict = constraints.check("project", self.running())
        if not verdict.allowed:
            return {"ok": False, "error": "refused", "reason": verdict.reason,
                    "held_by": verdict.held_by, "hint": verdict.hint}

        args = req.get("args", {}) or {}
        package = (args.get("package") or "").strip()
        if not package:
            return {"ok": False, "error": "no project named"}

        self._prune_projects()
        inst_id = self._new_project_id()
        unit = Unit(UnitSpec(
            name=inst_id,
            argv=["/bin/true"],          # rewritten below, once the build is known
            cwd=projects.PROJECTS,
            ready=None,                  # a mission is "ready" as soon as it runs
            stop_signal=signal.SIGINT,
            stop_timeout=15.0,
            description=f"{package} — wrapper surface only",
            log_rules=self._project_log_rules,
        ), self.server.broadcast)
        self.units[inst_id] = unit
        self.project_pkg[inst_id] = package
        self.project_order.append(inst_id)

        # PREPARING A PROJECT CAN TAKE MINUTES, so it does not happen inside
        # the request. A stale mission is rebuilt first (57 s is typical),
        # then the unit starts -- and a request that blocked for all of that
        # would time out on the client, which is exactly what happened the
        # first time.
        #
        # The reply says "accepted" and everything after it is reported the
        # way every other unit transition is: as events, against this
        # instance's own id. The unit goes STARTING -> RUNNING, or
        # STARTING -> FAILED with the reason in its detail, and walker's
        # dashboard shows either without waiting.
        def prepare_and_start():
            err = self._prepare_project(unit, args)
            if err:
                unit.mark(FAILED, err)
                return
            unit.start()

        unit.mark(STARTING, "building and starting — see its terminal")
        threading.Thread(target=prepare_and_start, daemon=True,
                         name=f"prepare-{inst_id}").start()
        return {"ok": True, "accepted": True, "unit": inst_id,
                "package": package, "advisories": list(verdict.advisories)}

    def _prepare_record(self, args: dict) -> str:
        """Point the recorder at a named bag. Returns "" or a reason."""
        name = (args.get("name") or "").strip()
        problem = bagreg.valid_name(name)
        if problem:
            return problem
        scope = args.get("scope", "wrapper")
        if scope not in bagreg.SCOPES:
            return f"unknown scope '{scope}'"

        # A CUSTOM SELECTION IS EITHER A LIST OR A PATTERN, NEVER BOTH. Two
        # filters on one command would mean "--topics OR --regex", which is not
        # what anyone asked for, and a bag holding the union of two intents is
        # harder to explain after the fact than a refusal now.
        topics = [t.strip() for t in (args.get("topics") or []) if t.strip()]
        pattern = (args.get("pattern") or "").strip()
        if topics and pattern:
            return "give either a topic list or a pattern, not both"
        if topics:
            problem = bagreg.valid_topics(topics)
            if problem:
                return problem
        if pattern:
            problem = bagreg.valid_pattern(pattern)
            if problem:
                return problem

        # The wrapper service names, for --services. Asked of the live graph
        # rather than hard-coded, so a service added to the bridge is recorded
        # without anyone remembering to update a list here.
        #
        # A CUSTOM SELECTION ONLY BRINGS THEM ALONG WHEN IT COVERS THE WRAPPER.
        # Recording /fmu topics and silently also capturing takeoff would be a
        # surprise; recording wrapper topics without takeoff makes a bag that
        # cannot be re-flown. So the operator's own selection decides.
        services: list[str] = []
        custom = bool(topics or pattern)
        if scope != "all" and ((not custom) or
                               self._selection_covers_wrapper(topics, pattern)):
            services = self.watch.wrapper_service_names()
            if not services:
                self.server.broadcast({
                    "ev": "log", "unit": "record", "level": "warn",
                    "t": time.time(),
                    "text": "no wrapper services on the graph - service CALLS "
                            "will not be recorded, only topics"})

        unit = self.units["record"]
        unit.spec.argv = bagreg.record_argv(name, scope, services,
                                            topics, pattern)
        if topics:
            what = (f"topics: {', '.join(topics[:2])}"
                    f"{'…' if len(topics) > 2 else ''}")
        elif pattern:
            what = f"pattern {pattern}"
        else:
            what = scope
        unit.spec.description = f"recording bags/{name} ({what})"
        self.selection["recording"] = name
        return ""

    def _selection_covers_wrapper(self, topics: list[str], pattern: str) -> bool:
        """
        Does a custom selection include any of the wrapper surface?

        Asked of the live graph when there is one. Without a graph (nothing
        running yet) the pattern is matched against the wrapper namespace
        itself, which is the only honest guess available -- and the service
        list would be empty in that case anyway.
        """
        if topics:
            return any(t.startswith(bagreg.WRAPPER + "/") for t in topics)
        rx = bagreg.pattern_regex(pattern)
        if not rx:
            return False
        live = self.watch.topic_names()
        if live:
            return any(re.search(rx, t) for t in live
                       if t.startswith(bagreg.WRAPPER + "/"))
        return bool(re.search(rx, bagreg.WRAPPER + "/_probe"))

    def _prepare_replay(self, args: dict) -> str:
        """Point the player at a bag, and get the bridge out of its way."""
        name = (args.get("bag") or "").strip()
        bag = bagreg.detail(name)
        if not bag:
            return f"no bag called '{name}' under bags/"
        if bag.get("error"):
            return bag["error"]

        # THE BAG OWNS THE WRAPPER SURFACE WHILE IT PLAYS.
        #
        # Without this the bridge keeps publishing its own telemetry onto the
        # same topics the bag is replaying, and a subscriber gets the two
        # interleaved with nothing saying which is which. Replay mode switches
        # the bridge's own routes off and restores them afterwards; the
        # services stay served, so a caller still gets an answer.
        if not self.watch.send_control("replay value=on"):
            return ("the bridge did not accept replay mode (is it running?) - "
                    "without it the bridge would publish over the recording")
        time.sleep(6.0)    # one endpoint mutation per tick; replay touches all

        unit = self.units["replay"]
        unit.spec.argv = bagreg.play_argv(bag["path"],
                                          float(args.get("rate", 1.0)),
                                          bool(args.get("loop", False)))
        kind = "fly-back" if bag["can_fly"] else "telemetry-only"
        unit.spec.description = f"replaying {name} ({kind})"
        self.selection["replaying"] = name
        self.server.broadcast({
            "ev": "log", "unit": "replay", "level": "info", "t": time.time(),
            "text": (f"{name}: {kind}; bridge routes off so the bag owns the "
                     f"surface")})
        return ""

    def _prepare_project(self, unit: Unit, args: dict) -> str:
        """
        Point this project INSTANCE's unit at a mission, building it if need be.
        Returns "" or an error meant for a human.
        """
        name = args.get("package", "")
        if not name:
            return "no project named"
        st = projects.status(name)
        if st["state"] in ("missing", "broken"):
            return f"{name}: {st['detail']}"

        # Build when it has never been built, or when the source is newer than
        # the binary. Running a stale binary is the failure that wastes the
        # most time: the mission runs, behaves like the old code, and nothing
        # says why.
        # THE BUILD RUNS INSIDE THE UNIT, not here.
        #
        # Building in walkerd sent compiler output to the socket as log events,
        # so the mission's own terminal opened only after the build had
        # finished and showed none of it. A build failure was then a one-line
        # "failed to build; see the log" with the actual error somewhere else.
        #
        # Putting the build in the unit's command means its terminal carries
        # the whole story in order: what is being built, the compiler's output,
        # and then the mission's own logs -- which is what you want open when a
        # mission misbehaves.
        # WHAT "REBUILD" MEANS, from the two ways a mission is started.
        #
        #   enter          rebuild always. You are iterating on the code, and
        #                  the alternative is running yesterday's binary because
        #                  a timestamp comparison disagreed with you.
        #   shift+enter    reuse what is built. Skips ~60 s when you are
        #                  re-flying an unchanged mission with new parameters.
        #
        # Either way a project with NO binary is built, because there is
        # nothing else to run.
        if args.get("rebuild", True):
            needs_build = True
        else:
            needs_build = st["state"] in ("unbuilt", "missing")

        unit.spec.argv = projects.run_argv(name, args.get("params"),
                                           build=needs_build,
                                           why=st.get("detail", ""))
        unit.spec.description = f"{name} — wrapper surface only"

        # NO PROJECT MODE SWITCHING. The bridge is ready for missions the
        # moment it is up.
        #
        # V1 needed a per-session "project testing mode" because the same
        # bridge also served a real Manifold: it enabled the telemetry routes,
        # set the services to SERVE, picked one setpoint route and turned
        # auto_offboard on. In V2 the surface policy already enables every
        # route and serves every service (finding F-1), and auto_offboard is
        # the bridge's default (settings.py) -- so the whole dance reduced to a
        # four-second pause that could only fail.
        #
        # Starting a project is therefore exactly: build it if it needs
        # building, then run it.
        return ""

    def op_cameras(self, args: dict) -> dict:
        """
        Switch cameras -- individually, or by profile shortcut. Live.

        Accepts any of:
            {"profile": "fisheye"}            the four shortcuts
            {"on": [topic, ...]}              switch these on
            {"off": [topic, ...]}             switch these off
            {"toggle": topic}                 flip one
            {"active": topic}                 which payload lens feeds
                                              the wrapper's main_camera_stream

        Nothing restarts. A camera goes on by making the manager subscribe and
        off by making it stop; Gazebo follows within a sensor period.
        """
        verdict = constraints.can_edit("cameras", self.running())
        if not verdict.allowed:
            return {"ok": False, "error": "locked", "reason": verdict.reason,
                    "hint": verdict.hint}
        # "cameras" is editable at any time. Rendering is subscription-driven,
        # so a change takes effect within a sensor period whether the
        # simulation is up or not. The cost is real -- a 4K lens is hundreds of
        # MP/s -- which is why the camera screen shows each row's marginal
        # price rather than pretending every lens is equally cheap.
        #
        # `live` only says whether there is a manager and bridge to talk to
        # now; a set chosen while stopped is applied when the simulation comes
        # up (see _apply_cameras).
        live = "sim" in self.running()
        drone = self.selection.get("drone", "")
        known = {c["topic"] for c in camreg.catalogue(drone)}
        before = set(self.enabled_cameras)

        if "profile" in args:
            profile = args["profile"]
            if profile not in ("none", "fisheye", "payload", "all"):
                return {"ok": False, "error": "bad profile", "reason": profile}
            self.enabled_cameras = set(camreg.profile_topics(profile, drone))
            self.selection["cameras"] = profile
            preferred = self.selection.get("active_lens", "")
        else:
            for topic in args.get("on", []):
                if topic in known:
                    self.enabled_cameras.add(topic)
            for topic in args.get("off", []):
                self.enabled_cameras.discard(topic)
            if args.get("toggle"):
                topic = args["toggle"]
                if topic in self.enabled_cameras:
                    self.enabled_cameras.discard(topic)
                elif topic in known:
                    self.enabled_cameras.add(topic)
            # A hand-picked set is no longer one of the four shortcuts, and
            # saying "fisheye" when three lenses are on would be a lie.
            self.selection["cameras"] = self._profile_name()

            # The payload lens just switched on becomes the feed; that is what
            # the operator pointed at. With no new payload lens, keep the
            # current one if it survived, otherwise fall back to the manifest's
            # default.
            newly = self.enabled_cameras - before
            added_payload = sorted(t for t in newly if "/camera/" in t)
            preferred = (added_payload[-1] if added_payload
                         else self.selection.get("active_lens", ""))

        if args.get("active"):
            # Something has to be rendering for it to feed anything.
            self.enabled_cameras.add(args["active"])
            preferred = args["active"]

        self.selection["active_lens"] = self._pick_active(preferred)

        # A direction the operator just completed is the one they want to see,
        # even if another complete direction was already streaming. This is the
        # difference between "FRONT is rendering" and "FRONT is the stream":
        # the former only costs GPU time, the latter makes the wrapper topics
        # appear. `newly` is what changed in THIS call, so a payload toggle
        # does not silently switch the stereo direction.
        newly = self.enabled_cameras - before
        ready = [d for d in camreg.directions(drone, self.enabled_cameras)
                 if d.get("on") and d.get("topics")]
        # A direction row sends its exact pair. Prefer that over inferring a
        # direction from "which pairs became complete": lenses are shared, so
        # turning FRONT on can also complete LEFT if rl was already rendering,
        # and the operator pointed at FRONT.
        requested = set(args.get("on") or [])
        exact = [d for d in ready
                 if requested and set(d["topics"]) == requested]
        if exact:
            preferred_direction = exact[0]["direction"]
        else:
            turned_on = [d for d in ready
                         if any(t in newly for t in d.get("topics", []))]
            preferred_direction = (turned_on[-1]["direction"]
                                   if turned_on else "")

        if live:
            self._apply_cameras(preferred_direction)

        added = sorted(newly)
        removed = sorted(before - self.enabled_cameras)
        self.server.broadcast({"ev": "selection", **self.selection})
        self.server.broadcast({
            "ev": "log", "unit": "cameras", "level": "info", "t": time.time(),
            "text": (f"{len(self.enabled_cameras)} camera(s) on"
                     + (f"; +{len(added)}" if added else "")
                     + (f"; -{len(removed)}" if removed else ""))})
        return {"ok": True, "enabled": sorted(self.enabled_cameras),
                "added": added, "removed": removed,
                "profile": self.selection["cameras"]}

    def _report_recording(self) -> None:
        """
        Say what was actually captured, once the recorder has closed the bag.

        rosbag2 writes metadata.yaml when it finalises, so this runs after the
        unit has stopped -- and if the file is missing, the recording is not
        readable and saying so now is far better than discovering it on the
        Bags screen a week later.
        """
        name = self.selection.get("recording", "")
        if not name:
            return
        time.sleep(1.5)                       # let the finaliser land
        bag = bagreg.detail(name)
        if not bag or bag.get("error"):
            self.server.broadcast({
                "ev": "log", "unit": "record", "level": "warn", "t": time.time(),
                "text": f"bags/{name} has no metadata.yaml - it may not be "
                        f"readable. Try: ros2 bag reindex -s mcap bags/{name}"})
            return
        mins, secs = divmod(int(bag["duration_s"]), 60)
        self.server.broadcast({
            "ev": "log", "unit": "record", "level": "info", "t": time.time(),
            "text": (f"bags/{name}: {mins}:{secs:02d}, {bag['messages']:,} msgs, "
                     f"{bag['n_topics']} topics, {bag['n_services']} services, "
                     f"{bag['size_bytes']/1e6:.1f} MB - "
                     f"{'can fly back' if bag['can_fly'] else 'telemetry only'}")})

    def _apply_cameras(self, preferred_direction: str = "") -> None:
        """
        Make the running simulation render exactly the chosen set.

        Called when a camera is switched AND when the simulation reaches
        running, so a set chosen while it was down is honoured on start, and a
        set changed during a run takes effect without a restart.

        `preferred_direction` is a stereo direction the operator just finished
        switching on. It becomes the stream, instead of leaving whichever
        direction happened to be streaming before.
        """
        unit = self.units["cameras"]
        if self.enabled_cameras and unit.state not in (RUNNING, STARTING):
            unit.start()
        elif not self.enabled_cameras and unit.alive:
            threading.Thread(target=unit.stop, daemon=True).start()

        # Keep the feed pointer honest before publishing it. If the chosen
        # lens was switched off, this falls back to the manifest's default (or
        # to another payload lens that is still rendering), and clears it when
        # no payload lens is on at all.
        self.selection["active_lens"] = self._pick_active(
            self.selection.get("active_lens", ""))

        # Published twice on purpose: once now, and once shortly after, because
        # the manager may only just have been started above and a latched
        # sample is the belt to that brace.
        self.watch.publish_cameras(list(self.enabled_cameras),
                                   self.selection.get("active_lens", ""))
        threading.Timer(3.0, lambda: self.watch.publish_cameras(
            list(self.enabled_cameras),
            self.selection.get("active_lens", ""))).start()

        # THE STEREO ROUTES ARE NOT OURS TO TOGGLE.
        #
        # start_perception owns them because it also owns which DIRECTION they
        # point at. walkerd used to enable them from the render set, using
        # /drone/perception/front/left and .../front/right after the model had
        # renamed those sensors to fl/fr. The commands therefore never matched
        # anything the bridge knew about -- and, worse, every camera change
        # sent "disable" to a route start_perception may have just enabled.
        # Rendering and streaming are different decisions; leave the streaming
        # decision to the service that has the direction bookkeeping.

        # The payload route is the exception: it reads the camera manager's
        # /drone/camera/active/image_raw rather than one lens directly, so it
        # follows "is any payload lens on" rather than one topic.
        payload_on = any("/camera/" in t for t in self.enabled_cameras)
        self.watch.send_control(
            f"enable route={PAYLOAD_ROUTE} value={1 if payload_on else 0}")

        self._request_perception(preferred_direction)

    # ── perception streaming ─────────────────────────────────────────────────

    def _request_perception(self, preferred_direction: str = "") -> None:
        """
        Ask for the rendered stereo direction that should reach the wrapper.

        Rendering a pair only makes Gazebo produce frames. The two outbound
        routes exist only after start_perception repoints and enables them, so
        "select FRONT and start the bridge" would otherwise leave
        perception_stereo_{left,right}_stream absent even though the sensors
        are rendering. The aircraft has the same split -- an app calls the
        service -- and this is the simulation doing that call for the operator
        when they have plainly asked for a direction.

        The choice, in order: the direction just switched on, whatever is
        already streaming if its pair is still rendered, then FRONT. A mission
        can still call start_perception itself; while its chosen direction is
        rendered, this leaves it alone.
        """
        dirs = camreg.directions(self.selection.get("drone", ""),
                                 self.enabled_cameras)
        ready = {d["direction"]: list(d.get("topics") or [])
                 for d in dirs if d.get("on") and d.get("topics")}
        if not ready:
            self._perception_target = ""
            self._perception_topics = []
            return

        if preferred_direction in ready:
            target = preferred_direction
        else:
            live = self.watch.perception_active(ready)
            if live in ready:
                target = live
            else:
                target = next((n for n in ("FRONT", "REAR", "LEFT", "RIGHT",
                                           "DOWN") if n in ready),
                              next(iter(ready)))

        # Already streaming the direction we would ask for: asking again would
        # run stop_both() and tear the pair down only to rebuild it, which the
        # consumer sees as a flicker every time an unrelated camera changes.
        if self.watch.perception_active({target: ready[target]}) == target:
            self._perception_target = ""
            self._perception_topics = []
            return

        changed = (target != self._perception_target or
                   ready[target] != self._perception_topics)
        self._perception_target = target
        self._perception_topics = ready[target]
        if not changed and time.monotonic() < self._perception_deadline:
            return
        self._perception_deadline = time.monotonic() + 20.0
        self._perception_next = 0.0
        self.server.broadcast({
            "ev": "log", "unit": "cameras", "level": "info", "t": time.time(),
            "text": f"perception: requesting {target} on the wrapper"})

    def _perception_tick(self) -> None:
        """
        Drive the pending start_perception request until the bridge takes it.

        The service is not instant with respect to discovery: Gazebo's
        publisher for a newly rendered lens appears a moment after the camera
        manager subscribes, and start_perception refuses a pair with no
        publisher. Retrying for a few seconds is what turns "selected FRONT"
        into a live wrapper topic without making the operator call the service
        by hand.
        """
        if not self._perception_target:
            return
        now = time.monotonic()
        if now >= self._perception_deadline:
            self.server.broadcast({
                "ev": "log", "unit": "cameras", "level": "warn", "t": time.time(),
                "text": (f"perception: {self._perception_target} never started; "
                         "check that its two lenses are rendering")})
            self._perception_target = ""
            self._perception_topics = []
            return

        target = self._perception_target
        live = self.watch.perception_active({target: self._perception_topics})
        if live == target:
            self._perception_target = ""
            self._perception_topics = []
            return

        # Do NOT treat "another direction is still live" as a mission override
        # here. While switching, the bridge asynchronously disables the old
        # pair, so the previous direction is still subscribable for a moment.
        # Cancelling on that would abandon the request the operator just made.
        # Once our target IS live this method clears itself, so a mission that
        # later switches to another direction is never fought.

        if now < self._perception_next:
            return

        self._perception_next = now + 4.0
        self.watch.send_control(
            "call route=start_perception "
            f"arg.stereo_cameras_direction={target} arg.start_stop=1",
            wait_for_bridge=0.6)

    def _pick_active(self, preferred: str = "") -> str:
        """
        Choose the payload lens that feeds the wrapper's single camera stream.

        Prefer the caller's choice, then the drone manifest's
        main_stream_default, then any payload lens that is still rendering.
        """
        payload = {t for t in self.enabled_cameras if "/camera/" in t}
        if preferred and preferred in payload:
            return preferred
        default = camreg.default_active_topic(self.selection.get("drone", ""))
        if default in payload:
            return default
        return sorted(payload)[0] if payload else ""

    def _profile_name(self) -> str:
        """Name the current set if it happens to be one of the shortcuts."""
        drone = self.selection.get("drone", "")
        for profile in ("none", "fisheye", "payload", "all"):
            if set(camreg.profile_topics(profile, drone)) == self.enabled_cameras:
                return profile
        return f"custom ({len(self.enabled_cameras)})"

    def op_stop(self, req: dict) -> dict:
        name = req.get("unit", "")
        unit = self.units.get(name)
        if unit is None:
            return {"ok": False, "error": "no such unit"}

        def go():
            unit.stop()
            # Hand the bridge its route table back. Leaving it in project mode
            # would leave the simulation quietly wide open -- auto_offboard on,
            # setpoint routes live -- for whatever runs next.
            if name == "replay":
                # Give the bridge its own routes back. Left in replay mode it
                # publishes nothing at all, and the next mission would sit
                # waiting for telemetry that no longer comes.
                self.watch.send_control("replay value=off", wait_for_bridge=2.0)
            if name == "record":
                self._report_recording()

        threading.Thread(target=go, daemon=True).start()
        return {"ok": True}

    def compose(self) -> str:
        """Run the composer for the current selection. Returns "" or an error."""
        s = self.selection
        # The camera label is recorded, not acted on: every sensor is composed
        # either way and which ones render is decided at run time. The ENABLED
        # SET is what matters, and it is applied when the simulation comes up
        # (see _apply_cameras).
        cmd = [sys.executable, os.path.join(TOOLS, "compose_sim.py"),
               "--drone", s["drone"], "--world", s["world"],
               "--cameras", str(s.get("cameras", "none"))]
        if s.get("qgc_video"):
            cmd.append("--qgc-video")
        cp = subprocess.run(cmd, capture_output=True, text=True, timeout=180)
        if cp.returncode != 0:
            return (cp.stderr or cp.stdout).strip()[-500:]
        for line in (cp.stdout or "").splitlines():
            self.server.broadcast({"ev": "log", "unit": "compose",
                                   "level": "info", "text": line.strip(),
                                   "t": time.time()})
        return ""

    def handle(self, req: dict) -> dict:
        op = req.get("op", "")
        if op == "ping":
            return {"ok": True, "t": time.time()}
        if op == "state":
            return {"ok": True, **self.snapshot()}
        if op == "start":
            return self.op_start(req)
        if op == "stop":
            return self.op_stop(req)
        if op == "select":
            args = req.get("args", {}) or {}
            running = self.running()
            # Check EVERY requested change before applying ANY of them: a
            # partially applied selection is worse than a refused one, because
            # the screen then shows a mixture of what you asked for and what
            # you had.
            for k in args:
                verdict = constraints.can_edit(k, running)
                if not verdict.allowed:
                    return {"ok": False, "error": "locked", "reason": verdict.reason,
                            "held_by": verdict.held_by, "hint": verdict.hint,
                            "setting": k}
            for k in ("drone", "world", "cameras", "qgc_video", "gui"):
                if k in args:
                    self.selection[k] = args[k]
            self.server.broadcast({"ev": "selection", **self.selection})
            return {"ok": True, "selection": dict(self.selection)}
        if op == "probe":
            # Instant: the watcher has been counting since walkerd started, so
            # this is a subtraction rather than a subscription.
            return {"ok": True,
                    "processes": probes.process_links(),
                    "links": self.watch.links(wrapper=req.get("wrapper", True)),
                    "watcher_error": self.watch.error}
        if op == "cameras":
            return self.op_cameras(req.get("args", {}) or {})
        if op == "camera_list":
            drone = self.selection.get("drone", "")
            dirs = camreg.directions(drone, self.enabled_cameras)
            # Which direction is STREAMING is a different question from which
            # lenses are rendering: walker chooses the second, start_perception
            # the first. Read off the graph rather than remembered, so a bridge
            # restart cannot leave this confidently wrong.
            live = self.watch.perception_active(
                {d["direction"]: d["topics"] for d in dirs})
            return {"ok": True,
                    "cameras": camreg.catalogue(drone),
                    "directions": dirs,
                    "live_direction": live,
                    "enabled": sorted(self.enabled_cameras),
                    "active": self.selection.get("active_lens", "")}
        if op == "bags":
            return {"ok": True, "bags": bagreg.listing(),
                    "scopes": bagreg.SCOPES}
        if op == "scopes":
            # What a recording can capture, straight from bags.SCOPES, plus the
            # live topic list so walker can show a hand-typed selection's match
            # count while it is being typed. One place decides both.
            return {"ok": True, "scopes": bagreg.SCOPES,
                    "topics": self.watch.topic_names()}
        if op == "bag_detail":
            bag = bagreg.detail(req.get("bag", ""))
            return ({"ok": True, "bag": bag} if bag else
                    {"ok": False, "error": "no such bag",
                     "reason": req.get("bag", "")})
        if op == "check_name":
            return {"ok": True, "problem": bagreg.valid_name(req.get("name", ""))}
        if op == "projects":
            return {"ok": True, "projects": projects.listing()}
        if op == "projects_running":
            # Every project INSTANCE walkerd is or was supervising this run,
            # oldest first -- as opposed to "projects" above, which is the
            # catalogue of packages under projects/ that could be started.
            rows = []
            for iid in self.project_order:
                u = self.units.get(iid)
                if u is None:
                    continue
                row = u.snapshot()
                row["id"] = iid
                row["package"] = self.project_pkg.get(iid, "?")
                rows.append(row)
            return {"ok": True, "projects": rows,
                    "total_cpu_pct": round(sum(r["cpu_pct"] for r in rows), 1),
                    "total_cpu_seconds": round(
                        sum(r["cpu_seconds"] for r in rows), 1)}
        if op == "build":
            name = req.get("package", "")
            ok, out = projects.build(name)
            return {"ok": ok, "output": out.splitlines()[-20:],
                    "status": projects.status(name)}
        if op == "constraints":
            return {"ok": True, "table": constraints.as_table(),
                    "rules": [{"want": r.want, "blocker": r.blocker,
                               "reason": r.reason, "hint": r.hint}
                              for r in constraints.RULES]}
        if op == "attach":
            # Output events already go to every client, so attaching is really
            # just an acknowledgement: attach.py filters by unit name. Keeping
            # it as an explicit op means walkerd can refuse a name that does
            # not exist, rather than leaving a terminal silently showing
            # nothing.
            unit = self.units.get(req.get("unit", ""))
            if unit is None:
                return {"ok": False, "error": "no such unit",
                        "reason": f"'{req.get('unit')}' is not a unit",
                        "hint": f"units: {', '.join(self.units)}"}
            return {"ok": True, "attached": unit.spec.name,
                    "raw_output": unit.spec.raw_output,
                    "state": unit.state}
        if op == "logs":
            unit = self.units.get(req.get("unit", ""))
            if unit is None:
                return {"ok": False, "error": "no such unit"}
            n = int(req.get("lines", 200))
            if unit.spec.raw_output:
                import base64
                raw, seq = unit.raw_history()
                return {"ok": True, "lines": [], "raw": True,
                        "data": base64.b64encode(raw).decode("ascii"),
                        "seq": seq}
            return {"ok": True, "lines": list(unit.ring)[-n:]}
        if op == "input":
            unit = self.units.get(req.get("unit", ""))
            if unit is None:
                return {"ok": False, "error": "no such unit"}
            unit.write(req.get("data", ""))
            return {"ok": True}
        if op == "resize":
            unit = self.units.get(req.get("unit", ""))
            if unit:
                unit.resize(int(req.get("rows", 50)), int(req.get("cols", 200)))
            return {"ok": True}
        if op == "shutdown":
            threading.Thread(target=self.shutdown, daemon=True).start()
            return {"ok": True}
        return {"ok": False, "error": "unknown op", "reason": op}

    # ── run ──────────────────────────────────────────────────────────────────

    def shutdown(self) -> None:
        # Stop units in reverse dependency order so nothing is left talking to
        # a graph that has gone away.
        for name in reversed(list(self.units)):
            u = self.units[name]
            if u.alive:
                u.stop()
        self.watch.stop()
        self.guard.stop()
        self.server.stop()
        os._exit(0)

    def run(self) -> int:
        self.watch.start()
        self.guard.start()
        self.server.start()

        # The guard must track the flight lock even when nothing calls
        # start/stop -- a mission that ends by itself is the common case.
        self.watch.on_panel_command = self.on_panel_command

        def lock_watch():
            tick = 0
            sim_was = bridge_was = ""
            while True:
                try:
                    self._sync_flight_lock()
                    # A camera set chosen while the simulation was down is
                    # applied the moment it comes up.
                    # Re-apply the camera set when EITHER the simulation or
                    # the bridge comes up.
                    #
                    # The bridge matters as much as the simulation: the route
                    # commands that put a camera's frames onto the wrapper
                    # surface go to the bridge, and one started after the
                    # simulation would never receive them. The symptom was a
                    # lens rendering happily while
                    # /wrapper/psdk_ros2/perception_stereo_left_stream stayed
                    # silent, which reads as a broken bridge and is not.
                    sim_now = self.units["sim"].state
                    bridge_now = self.units["bridge"].state
                    came_up = ((sim_now == RUNNING and sim_was != RUNNING) or
                               (bridge_now == RUNNING and bridge_was != RUNNING))
                    if came_up and self.enabled_cameras:
                        self._apply_cameras()
                        self.server.broadcast({
                            "ev": "log", "unit": "cameras", "level": "info",
                            "t": time.time(),
                            "text": f"applied {len(self.enabled_cameras)} "
                                    "camera(s) chosen before start"})
                    self._perception_tick()
                    sim_was, bridge_was = sim_now, bridge_now
                    # 5 Hz to the panel: fast enough to feel live, slow enough
                    # that the panel never repaints faster than a person reads.
                    if tick % 1 == 0:
                        self.watch.publish_panel_state(self.panel_state())
                    # CPU is sampled at 1 Hz, not 5 -- a /proc walk of every
                    # unit's whole process tree is cheap but not free, and
                    # cost figures that move once a second are already far
                    # steadier than anything a person is reading off them.
                    # Re-broadcasting each unit as a "unit" event (not a new
                    # event type) is what lets walker pick up the new numbers
                    # with the same handler it already has for state changes.
                    if tick % 5 == 0:
                        for u in self.units.values():
                            if u.pid is not None:
                                u.sample_cpu()
                                self.server.broadcast({"ev": "unit", **u.snapshot()})
                except Exception:
                    pass
                tick += 1
                time.sleep(0.2)
        threading.Thread(target=lock_watch, daemon=True, name="flightlock").start()
        print(f"walkerd: listening on {SOCKET}", flush=True)
        print(f"walkerd: units: {', '.join(self.units)}", flush=True)

        stop = threading.Event()
        for sig in (signal.SIGINT, signal.SIGTERM):
            signal.signal(sig, lambda *_: stop.set())
        while not stop.is_set():
            stop.wait(0.5)
        self.shutdown()
        return 0


def cmd_status() -> int:
    """Ask a running walkerd for its state, as text. Used by the `units` alias."""
    try:
        s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        s.settimeout(5)
        s.connect(SOCKET)
        s.sendall(b'{"id":1,"op":"state"}\n')
        buf = b""
        while b"\n" not in buf:
            buf += s.recv(65536)
        data = json.loads(buf.split(b"\n")[0])
    except OSError as e:
        print(f"walkerd is not running ({e})", file=sys.stderr)
        return 1
    sel = data.get("selection", {})
    print(f"\n  selection: {sel.get('drone')} in {sel.get('world')}, "
          f"cameras={sel.get('cameras')}\n")
    for u in data.get("units", []):
        up = f"{u['uptime']:.0f}s" if u["uptime"] else ""
        print(f"  {u['state']:<9} {u['name']:<10} {up:<8} {u['detail'][:60]}")
    print()
    return 0


def main() -> int:
    p = argparse.ArgumentParser(prog="walkerd")
    p.add_argument("command", nargs="?", default="run", choices=["run", "status"])
    a = p.parse_args()
    if a.command == "status":
        return cmd_status()
    return Daemon().run()


if __name__ == "__main__":
    sys.exit(main())
