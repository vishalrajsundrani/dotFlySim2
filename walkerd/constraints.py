"""
What may run at the same time as what.

THIS TABLE IS THE ONLY COPY. walker's help screen renders it, README.md quotes
it, and walkerd enforces it -- all three read `RULES` below, so the
documentation cannot drift away from the behaviour. That drift is exactly what
happened in Version 1, where the rules lived as scattered `if` statements and
the README described an older set of them.

THE RULES, AS THE PROJECT OWNER STATED THEM
-------------------------------------------
  * any number of C++ projects may run at once, on the same sim and bridge --
    a project is just a ros2 node, and nothing here arbitrates between
    several of them publishing to the aircraft. That is on the projects, not
    on walkerd.
  * a replay locks out projects and other replays -- the bag is publishing the
    wrapper surface, and a project publishing setpoints into that same surface
    gives two writers on one topic with no way to tell whose message won
  * a replay REQUIRES the simulation (decision D3); there is no
    simulation-less replay in V2
  * recording is never locked out: during a project, during a replay, during
    nothing at all. One recorder at a time is the only limit
  * QGC may run alongside anything, because the MAVLink guard makes it
    read-only whenever a REPLAY holds the flight lock (decision D4). Projects
    do not hold it: with several of them allowed at once, "whoever is running
    owns command" stops meaning anything, so QGC stays a full participant
    while projects run and conflicts between a project and QGC are the
    operator's to manage, same as between two projects.
"""

from __future__ import annotations

from dataclasses import dataclass

# Units that, while running, hold the right to command the aircraft. walkerd
# locks QGC's command traffic for as long as any of these is up. "project" is
# deliberately absent -- see the module docstring.
FLIGHT_LOCK_HOLDERS = ("replay",)


@dataclass(frozen=True)
class Rule:
    """`want` may not start while `blocker` runs. `hint` names the way out."""
    want: str
    blocker: str
    reason: str
    hint: str


RULES: tuple[Rule, ...] = (
    Rule("project", "replay",
         "a replay owns the wrapper surface; a project would be a second writer "
         "on the same command topics",
         "stop the replay first (R)"),
    Rule("replay", "project",
         "a project is steering the aircraft; a bag would fight it for the same "
         "command topics",
         "stop the project first (p)"),
    Rule("replay", "replay",
         "one replay at a time",
         "stop the running replay first (R)"),
    Rule("record", "record",
         "one recorder at a time; two would write two bags of one flight",
         "stop the running recording first (r)"),
)

# What must already be running before a unit may start.
REQUIRES: dict[str, tuple[str, ...]] = {
    "project": ("sim", "bridge"),
    "qgc": ("sim",),
    # D3: every replay needs a live simulation, including a telemetry-only bag.
    "replay": ("sim", "bridge"),
    "bridge": ("sim",),
    # rviz, looker and record deliberately require nothing: watching an empty
    # graph or recording one is useless but harmless, and refusing it would be
    # a surprise with no upside.
}

# Warnings, not refusals: allowed, but the operator should know.
ADVISORIES: dict[tuple[str, str], str] = {
    ("project", "qgc"):
        "QGC is open alongside this project; projects do not hold the flight "
        "lock, so QGC stays a full participant -- avoid commanding both at once",
    ("qgc", "replay"):
        "QGC is now an OBSERVER: the MAVLink guard is dropping its commands "
        "while the replay holds the flight lock",
    ("replay", "qgc"):
        "QGC is open; it has been switched to observer for this replay",
}


@dataclass
class Verdict:
    allowed: bool
    reason: str = ""
    held_by: str = ""
    hint: str = ""
    advisories: tuple[str, ...] = ()


def check(want: str, running: set[str]) -> Verdict:
    """May `want` start, given the set of units currently running?"""
    for rule in RULES:
        if rule.want == want and rule.blocker in running:
            return Verdict(False, rule.reason, rule.blocker, rule.hint)

    missing = [u for u in REQUIRES.get(want, ()) if u not in running]
    if missing:
        first = missing[0]
        return Verdict(
            False,
            f"{want} needs {' and '.join(missing)}",
            first,
            {"sim": "start the simulation first (s)",
             "bridge": "the bridge starts with the simulation; check its unit"}
            .get(first, f"start {first} first"))

    notes = tuple(msg for (w, r), msg in ADVISORIES.items()
                  if w == want and r in running)
    return Verdict(True, advisories=notes)


def flight_lock_holder(running: set[str]) -> str | None:
    """Which unit, if any, currently owns the right to command the aircraft."""
    for name in FLIGHT_LOCK_HOLDERS:
        if name in running:
            return name
    return None


def as_table() -> list[list[str]]:
    """The matrix, rendered for walker's help screen and for README.md."""
    units = ["sim", "project", "replay", "record", "qgc", "rviz", "looker"]
    rows = [["start \\ running"] + units]
    for want in units:
        row = [want]
        for other in units:
            if want == other and want not in {r.want for r in RULES if r.want == r.blocker}:
                row.append("--")
                continue
            v = check(want, {other} | set(REQUIRES.get(want, ())))
            if not v.allowed and v.held_by == other:
                row.append("BLOCKED")
            elif any(other == r for (w, r) in ADVISORIES if w == want):
                row.append("warn")
            else:
                row.append("ok")
        rows.append(row)
    return rows


# ═══════════════════════════════════════════════════════════════════════════
# WHEN A SETTING MAY BE CHANGED
# ═══════════════════════════════════════════════════════════════════════════
#
# The rules above say what may RUN alongside what. These say what may be
# CHANGED, and when. They are a different question and they were missing: a
# setting that is read once, when the simulation is composed, can be edited
# freely while it runs and will appear to have been accepted while changing
# nothing at all.
#
# That is the worst kind of failure this project keeps finding: the interface
# says yes, and the system does not change. So each setting declares when it is
# editable, walker greys out the key when it is not, and walkerd refuses the
# change with the reason rather than accepting it quietly.
#
# THREE KINDS
#
#   COMPOSE TIME   read by tools/compose_sim.py when the simulation starts, so
#                  changing it under a running simulation is meaningless until
#                  the next start. Editable only while `sim` is stopped.
#
#   LIVE           takes effect immediately on a running simulation, and means
#                  nothing without one. Editable only while `sim` runs.
#
#   ANYTIME        safe either way.

ANYTIME = "anytime"
SIM_STOPPED = "sim_stopped"
SIM_RUNNING = "sim_running"


@dataclass(frozen=True)
class SettingRule:
    name: str
    when: str
    what: str        # what the setting does, for the UI
    reason: str      # why it is gated, in the operator's terms


SETTINGS: tuple[SettingRule, ...] = (
    SettingRule(
        "world", SIM_STOPPED, "which world to fly in",
        "the world is composed and symlinked into PX4's path when the "
        "simulation starts; changing it now would change nothing until it is "
        "restarted"),
    SettingRule(
        "drone", SIM_STOPPED, "which aircraft to fly",
        "the airframe file and the model are generated from the drone's "
        "manifest at start, and PX4 reads the airframe once, at boot"),
    SettingRule(
        "gui", SIM_STOPPED, "open a Gazebo window",
        "the Gazebo client is started alongside the server; a running "
        "simulation already has a window or does not"),
    SettingRule(
        "qgc_video", SIM_STOPPED, "load the video plugin for QGC",
        "GstCameraSystem is written into the gz server config at compose "
        "time, and loading it later is not possible. It also holds camera "
        "subscriptions open, which is why it is not simply always on"),
    SettingRule(
        # LIVE CAPABILITY, LIVE CONTROL.
        #
        # Rendering is subscription-driven: a lens renders while something is
        # subscribed to it and stops when the last subscriber goes away.
        # SPIKE-1 measured the cost moving from 18.8% to 106% CPU and back, so
        # switching a lens during a flight really does take effect immediately.
        #
        # This used to be gated to "simulation stopped" as a matter of policy:
        # the worry was that a 4K lens switched on mid-mission would take GPU
        # time from the physics and push the simulation below real time,
        # quietly changing the flight being measured. That is a real cost, but
        # hiding the control made the camera screen lie about a capability the
        # simulation has, and left no way to see a different lens without
        # restarting the run. The screen now shows each row's marginal cost
        # instead, so the price of a mid-flight toggle is visible before it is
        # paid and the operator can decide.
        "cameras", ANYTIME, "which lenses render",
        "rendering follows subscriptions, so a lens can be switched at any time; "
        "the marginal cost shown on the screen starts when it does"),
    # TWO CONTROLS, TWO TIMES, AND THEY ARE NOT THE SAME DECISION.
    #
    # The rule above governs which LENSES RENDER. Which DIRECTION STREAMS is a
    # different choice, made at run time by the aircraft's own
    # start_perception service, and it has to stay open: a payload switches
    # from FRONT to DOWN mid-flight on real hardware.
    #
    # They meet in one place. start_perception can only select a direction
    # whose two lenses are among the ones this run is rendering, so the bridge
    # checks for publishers on that direction's pair and refuses by name if
    # they are absent. There is no rule here for it because walker does not
    # gate it; the gate lives where the service is served, in
    # registry._h_start_perception, which is also where a PSDK client meets it.
    #
    # A payload lens is the same kind of thing for the main feed: the lens
    # must be rendering before it can be the active feed, but switching
    # between lenses that are already on costs nothing and takes effect
    # immediately.
    SettingRule(
        "lens", ANYTIME, "which payload lens feeds the stream",
        "the active feed is repointed immediately; only a lens that is "
        "rendering can be selected"),
    SettingRule(
        "tier", ANYTIME, "photo, 4K, FHD or preview",
        "changing tier selects another sensor, so it starts rendering when "
        "chosen; the main feed follows it"),
)

_BY_NAME = {r.name: r for r in SETTINGS}


def can_edit(setting: str, running: set[str]) -> Verdict:
    """May `setting` be changed right now?"""
    rule = _BY_NAME.get(setting)
    if rule is None:
        # Unknown settings are allowed: refusing something this table has not
        # heard of would make adding one a two-file change.
        return Verdict(True)

    sim_up = "sim" in running
    if rule.when == SIM_STOPPED and sim_up:
        return Verdict(False, rule.reason, "sim",
                       "stop the simulation first (s), then change it")
    if rule.when == SIM_RUNNING and not sim_up:
        return Verdict(False, rule.reason, "",
                       "start the simulation first (s)")
    return Verdict(True)


def editable(running: set[str]) -> dict[str, bool]:
    """{setting: may be changed now} -- what walker greys out."""
    return {r.name: can_edit(r.name, running).allowed for r in SETTINGS}
