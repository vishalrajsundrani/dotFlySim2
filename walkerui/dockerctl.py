"""
The container's lifecycle, from the host.

Everything `docker` in walker goes through here. Two rules the rest of walker
depends on:

  1. NOTHING HERE BLOCKS FOREVER. Every call has a timeout, because this code
     runs on walker's worker threads and a wedged docker daemon must degrade
     into a red status line, not a frozen TUI.

  2. EVERY FAILURE SAYS WHAT TO DO. "docker: permission denied" is a dead end;
     "your user is not in the docker group -- run `sudo usermod -aG docker
     $USER` and log out" is an answer.
"""

from __future__ import annotations

import json
import os
import shutil
import subprocess
from dataclasses import dataclass

from . import paths


class DockerError(RuntimeError):
    """A docker operation failed, with a message meant for a human."""


# ── engine detection ─────────────────────────────────────────────────────────
# Resolved once. Docker without group membership needs sudo, and discovering
# that through a permission error halfway into a container start is worse than
# probing for it up front.
_ENGINE: list[str] | None = None


def engine() -> list[str]:
    global _ENGINE
    if _ENGINE is not None:
        return _ENGINE

    exe = shutil.which("docker") or shutil.which("podman")
    if not exe:
        raise DockerError(
            "neither docker nor podman is installed.\n"
            "  Install docker:  sudo apt install docker.io  (then log out and back in)"
        )

    # Plain first: a user in the docker group needs no sudo, and asking for a
    # password when none is required is its own kind of wrong.
    probe = subprocess.run(
        [exe, "version", "--format", "{{.Server.Version}}"],
        capture_output=True, text=True, timeout=20,
    )
    if probe.returncode == 0:
        _ENGINE = [exe]
        return _ENGINE

    err = (probe.stderr or "").lower()
    if "permission denied" in err or "connect" in err:
        if shutil.which("sudo"):
            _ENGINE = ["sudo", exe]
            return _ENGINE
        raise DockerError(
            f"{exe} needs privileges this user does not have, and sudo is missing.\n"
            f"  Fix:  sudo usermod -aG docker $USER   (then log out and back in)"
        )
    raise DockerError(
        f"{exe} is installed but not responding:\n  {(probe.stderr or '').strip()}\n"
        f"  Is the daemon running?  systemctl status docker"
    )


def _run(args: list[str], timeout: float = 60, check: bool = True) -> str:
    cp = subprocess.run(engine() + args, capture_output=True, text=True, timeout=timeout)
    if check and cp.returncode != 0:
        raise DockerError((cp.stderr or cp.stdout or "").strip() or f"docker {args[0]} failed")
    return cp.stdout.strip()


# ── image ────────────────────────────────────────────────────────────────────


def image_present() -> bool:
    try:
        _run(["image", "inspect", paths.IMAGE], timeout=30)
        return True
    except DockerError:
        return False


# ── container ────────────────────────────────────────────────────────────────


@dataclass
class ContainerState:
    exists: bool
    running: bool
    status: str = ""

    @property
    def label(self) -> str:
        if not self.exists:
            return "absent"
        return "up" if self.running else f"stopped ({self.status})"


def state() -> ContainerState:
    out = _run(
        ["ps", "-a", "--filter", f"name=^{paths.CONTAINER}$",
         "--format", "{{.State}}\t{{.Status}}"],
        timeout=30, check=False,
    )
    if not out:
        return ContainerState(exists=False, running=False)
    st, _, status = out.partition("\t")
    return ContainerState(exists=True, running=(st == "running"), status=status)


def _gpu_args() -> list[str]:
    """
    Render-group access, but only when the render node actually exists.

    Passing a group id for a missing device fails the run outright, which is
    how V1 broke on GPU-less machines. Without it Gazebo falls back to software
    rendering: slow, but it flies.
    """
    node = "/dev/dri/renderD128"
    try:
        import os
        gid = os.stat(node).st_gid
    except OSError:
        return []
    return ["--group-add", str(gid)]


def allow_x11() -> str | None:
    """
    Let the container's GUI clients (Gazebo, RViz, QGC) reach this display.

    Returns a note for the log, or None if nothing was needed. On this host
    that is XWayland: DISPLAY=:0 with the X11 socket bind-mounted. `xhost` is
    best-effort -- many setups already allow local connections, and a machine
    without xhost installed should not fail to start a simulation over it.
    """
    import os
    if not os.environ.get("DISPLAY"):
        return "DISPLAY is unset -- Gazebo, RViz and QGC will have nowhere to draw"
    if not shutil.which("xhost"):
        return None
    cp = subprocess.run(["xhost", "+local:"], capture_output=True, text=True, timeout=15)
    return None if cp.returncode == 0 else "xhost failed; GUI windows may be refused"


def _rel(p: paths.Path) -> str:
    """A path as the operator sees it: relative to the repository when it is in it."""
    return str(p.relative_to(paths.REPO)) if p.is_relative_to(paths.REPO) else str(p)


def container_binds() -> set[str] | None:
    """
    Destination paths the existing container actually has bind-mounted.

    None means "could not ask" (no container, daemon hiccup), which is not the
    same answer as "none" and must not be guessed at: assuming a match would
    leave a workspace silently unshared, and assuming a mismatch would tear
    down a healthy container.
    """
    out = _run(["inspect", "-f", "{{json .Mounts}}", paths.CONTAINER],
               timeout=30, check=False)
    if not out:
        return None
    try:
        rows = json.loads(out)
    except ValueError:
        return None
    return {r["Destination"] for r in rows if r.get("Destination")}


def missing_binds() -> list[paths.Mount]:
    """
    Mount-table rows this container does NOT carry. Empty means all present.

    BIND MOUNTS ARE FIXED WHEN A CONTAINER IS CREATED. Adding a row to the
    table therefore does nothing to a container that already exists, and the
    symptom is not an error but a lie: `~/ws/build` exists (the image made
    one), writes inside it succeed, and the files never appear in the
    repository. That is what made walker "copy from docker and to docker"
    instead of sharing a directory, so it is detected here rather than
    discovered later.
    """
    have = container_binds()
    if have is None:
        return []
    return [m for m in paths.MOUNTS if m.container not in have]


def binds_match() -> bool:
    """Every mount in paths.MOUNTS is in the container. Unknown counts as yes."""
    return not missing_binds()


def running_units() -> list[str]:
    """
    Units walkerd reports as live right now. Empty if walkerd is not answering.

    Used for one decision only: whether recreating the container to fix an old
    mount table would destroy something the operator did not ask to destroy.
    """
    socket = paths.socket_path()
    if not socket.exists():
        return []
    # Imported here so dockerctl never needs walkerd to exist, and so a broken
    # socket cannot stop the container from being created.
    from .client import Client
    c = Client(str(socket))
    try:
        c.connect(timeout=2)
        st = c.call("state", timeout=5)
    except Exception:
        return []
    finally:
        c.close()
    return [u.get("name", "?") for u in st.get("units") or []
            if u.get("state") in ("starting", "running", "stopping")]


def seed_workspace(notes: list[str], force: bool = False) -> None:
    """
    Copy ws/build and ws/install out to the host before a mount hides them.

    THE IMAGE BUILDS px4_msgs AND psdk_interfaces INTO ~/ws/install, and every
    project compiles against them. Mounting an empty host directory over that
    path would make the first build fail with "px4_msgs not found" -- a
    failure a long way from its cause. So the directories are filled once,
    before the container is created or removed:

      * from the container that exists, which may hold projects built since
        the image was made -- this is also what keeps them when a container is
        about to be replaced;
      * otherwise from a throwaway container made from the image, which only
        exists to be read.

    `force` ignores the marker and copies again. It is used for the one case
    where the host copy may be behind the container: a container created
    before these mounts existed, whose workspace has been changing in its own
    layer the whole time. Anything built there since the last copy would be
    lost the moment the mount is applied over it.

    `docker cp` runs as THIS user, so the files end up owned by whoever will
    write to them later. Doing it inside the container would leave them owned
    by the container's uid instead.
    """
    todo = [(m, marker) for m, marker in paths.SEEDS
            if force or not (m.host / marker).exists()]
    if not todo:
        return

    st = state()
    tmp = ""
    if st.exists:
        src, where = paths.CONTAINER, f"container '{paths.CONTAINER}'"
    else:
        tmp = f"{paths.CONTAINER}-seed"
        _run(["rm", "-f", tmp], timeout=60, check=False)
        _run(["create", "--name", tmp, paths.IMAGE, "true"], timeout=120)
        src, where = tmp, f"image {paths.IMAGE}"

    try:
        for m, marker in todo:
            m.host.mkdir(parents=True, exist_ok=True)
            _run(["cp", f"{src}:{m.container}/.", str(m.host)], timeout=900)
            if not (m.host / marker).exists():
                raise DockerError(
                    f"{where} does not contain {m.container}/{marker}, so "
                    f"{m.host} cannot be seeded")
            notes.append(
                f"seeded {m.host.relative_to(paths.REPO)} from {where}"
                if m.host.is_relative_to(paths.REPO) else
                f"seeded {m.host} from {where}")
    finally:
        if tmp:
            _run(["rm", "-f", tmp], timeout=60, check=False)


def start(force_recreate: bool = False, keep_running: bool = False) -> list[str]:
    """
    Bring the container up, idempotently. Returns notes for the log.

    Detached with `sleep infinity` as PID 1, exactly as V1 settled on: the
    container must outlive any one terminal, so that closing the window a
    simulation was started from does not kill the simulation.

    `keep_running` is for callers that only want to LOOK at the stack (the
    dashboard, `walker topics`, a dump). A container created from an older
    mount table is then left alone rather than torn down under a live
    simulation; `walker up` does the opposite -- it recreates it, because
    starting the container is exactly the moment to make it match the table.
    """
    notes: list[str] = []

    if not image_present():
        raise DockerError(
            f"image '{paths.IMAGE}' is not built.\n"
            f"  Build it (~40 min):  cd {paths.REPO} && docker build -t {paths.IMAGE} ."
        )

    missing = paths.missing_mounts()
    if missing:
        raise DockerError(
            "these mount sources are missing from the repository:\n"
            + "\n".join(f"    {m.host}   ({m.why})" for m in missing)
        )

    # Make the directories docker would otherwise create as root.
    for d in paths.AUTOCREATE:
        d.mkdir(parents=True, exist_ok=True)

    st = state()
    stale = missing_binds() if st.exists else []

    if st.running and not force_recreate:
        if not stale:
            notes.append(f"container '{paths.CONTAINER}' already running -- reusing it")
            return notes

        names = ", ".join(_rel(m.host) for m in stale[:4])
        if len(stale) > 4:
            names += f" and {len(stale) - 4} more"
        busy = running_units()
        if busy and keep_running:
            notes.append(
                f"container '{paths.CONTAINER}' was created before {names} were "
                f"mounted, so write-through is OFF: what its units write there "
                f"stays inside the container ({', '.join(busy)} are running). "
                f"`./walker down && ./walker up` applies the mounts")
            return notes
        if busy:
            raise DockerError(
                f"container '{paths.CONTAINER}' does not mount {names}, and a "
                f"container's mounts cannot be changed while it exists.\n"
                f"  recreating it would stop: {', '.join(busy)}\n"
                f"  stop them first, then start again:\n"
                f"      ./walker down && ./walker up"
            )
        notes.append(
            f"container '{paths.CONTAINER}' predates the current mount table "
            f"({names}); recreating it so those directories are shared")

    # BEFORE the removal below, which is the last chance to read the old
    # container's workspace: after it, or after the mount is in place, the
    # image's copy is unreachable. A stale container is copied in full, not
    # just seeded: its workspace has been changing in its own layer, and the
    # mount is about to hide every bit of it.
    seed_workspace(notes, force=bool(stale))

    if st.exists:
        if st.running:
            busy = running_units()
            if busy:
                notes.append("stopping the running container; these units end "
                             "with it: " + ", ".join(busy))
        notes.append(f"removing the existing '{paths.CONTAINER}' container")
        _run(["rm", "-f", paths.CONTAINER], timeout=60)

    note = allow_x11()
    if note:
        notes.append(note)

    import os
    args = [
        "run", "-d", "--name", paths.CONTAINER,
        # Gazebo's renderer and the GPU nodes.
        "--privileged",
        # Fast DDS allocates a 32 MB SHM segment PER participant and V2 runs
        # 8+ of them. Docker's default /dev/shm is 64 MB, at which the fourth
        # participant fails with "RTPS_TRANSPORT_SHM Error: Failed to create
        # segment" and then silently fails to discover its peers.
        "--shm-size=2g",
        # NOTE: no --network host. V1 needed it for DDS multicast to a Manifold
        # on the LAN. V2's entire graph is in this one container, so the default
        # bridge network is correct AND safer: nothing can discover the
        # simulation from outside, and two engineers on one office network
        # cannot see each other's aircraft.
        *_gpu_args(),
        "-e", f"DISPLAY={os.environ.get('DISPLAY', ':0')}",
        "-v", "/tmp/.X11-unix:/tmp/.X11-unix:rw",
    ]
    for m in paths.MOUNTS:
        args += ["-v", m.spec()]
    args += [paths.IMAGE, "sleep", "infinity"]

    _run(args, timeout=180)

    # `docker run -d` returns as soon as the container is created; give the
    # daemon a moment to actually mark it running before the first exec.
    import time
    for _ in range(20):
        if state().running:
            late = missing_binds()
            if late:
                raise DockerError(
                    "the container started but docker did not apply: "
                    + ", ".join(_rel(m.host) for m in late)
                    + "\n  check `docker inspect " + paths.CONTAINER
                    + " --format '{{json .Mounts}}'`")
            notes.append("container up")
            return notes
        time.sleep(1)
    raise DockerError(f"container '{paths.CONTAINER}' did not reach the running state")


def stop(remove: bool = False) -> list[str]:
    st = state()
    if not st.exists:
        return ["no container to stop"]
    if remove:
        _run(["rm", "-f", paths.CONTAINER], timeout=120)
        return ["container removed"]
    if st.running:
        _run(["stop", paths.CONTAINER], timeout=120)
        return ["container stopped (it still exists; `walker up` starts it again, "
                "recreating it first if the mount table has changed)"]
    return ["container was already stopped"]


# ── running things inside ────────────────────────────────────────────────────


def exec_(cmd: str, timeout: float = 60, ros: bool = True, check: bool = False) -> tuple[int, str]:
    """
    One command inside the container. Returns (returncode, combined output).

    `docker exec ... bash -c` is a NON-interactive shell: it does not read
    .bashrc, so none of the image's aliases or `source` lines are in effect.
    The load-bearing variables (RMW, domain, discovery range, DDS profile) are
    real ENV in the Dockerfile and do survive; what has to be added here is the
    ROS overlay, and nothing else.

    `set +u` around the sourcing is deliberate: ROS's own setup.bash reads
    $AMENT_TRACE_SETUP_FILES with no default, which under `set -u` is a fatal
    unbound-variable error naming a file nobody here wrote.
    """
    prelude = (
        "set +u; source /opt/ros/jazzy/setup.bash; "
        f"[ -f {paths.WORKSPACE}/install/setup.bash ] && source {paths.WORKSPACE}/install/setup.bash; "
    ) if ros else ""
    cp = subprocess.run(
        engine() + ["exec", paths.CONTAINER, "bash", "-c", prelude + cmd],
        capture_output=True, text=True, timeout=timeout,
    )
    out = (cp.stdout or "") + (cp.stderr or "")
    if check and cp.returncode != 0:
        raise DockerError(out.strip() or f"command failed inside the container: {cmd}")
    return cp.returncode, out.strip()


# ── the ROS 2 topic/service looker ───────────────────────────────────────────


LOOKER_CONTAINER_DIR = f"{paths.HOME}/ros2_looker"


def ensure_looker_source() -> None:
    """
    Make sure the container can see ros2_looker/__main__.py.

    Fresh containers get it through the bind mount in paths.MOUNTS.  A
    container created before that mount existed still has no /home/developer/
    ros2_looker, so copy the host folder in instead of forcing a container
    recreate that could kill a running simulation.
    """
    # A mounted folder is live: the container sees host edits immediately.
    rc, _ = exec_(f"grep -q ' {LOOKER_CONTAINER_DIR} ' /proc/mounts",
                  ros=False, timeout=20)
    if rc == 0:
        return
    src = paths.REPO / "ros2_looker"
    if not src.is_dir():
        raise DockerError(f"{src} is missing from the repository")
    # Legacy container (predates the mount): copy the current host folder on
    # every launch so edits are picked up there too.  Remove the old copy first
    # so docker cp does not nest the source directory inside it.
    exec_(f"rm -rf {LOOKER_CONTAINER_DIR}", ros=False, timeout=20)
    _run(["cp", str(src), f"{paths.CONTAINER}:{LOOKER_CONTAINER_DIR}"], timeout=60)
    rc, out = exec_(f"test -f {LOOKER_CONTAINER_DIR}/__main__.py", ros=False, timeout=20)
    if rc != 0:
        raise DockerError("could not install ros2_looker into the container: " +
                          (out or "unknown error"))


def looker_argv() -> list[str]:
    """
    argv for running the looker interactively inside the container.

    Kept here rather than in __main__.py because both `./walker topics` and
    any terminal-window opener need the same ROS overlay sourcing, workspace
    overlay (for psdk_interfaces / px4_msgs types) and TERM passthrough.
    """
    prelude = (
        "set +u; source /opt/ros/jazzy/setup.bash; "
        f"[ -f {paths.WORKSPACE}/install/setup.bash ] && "
        f"source {paths.WORKSPACE}/install/setup.bash; "
        f"export PYTHONPATH={paths.HOME}${{PYTHONPATH:+:$PYTHONPATH}}; "
        "exec python3 -B -m ros2_looker"
    )
    term = os.environ.get("TERM", "xterm-256color")
    return engine() + [
        "exec", "-it", "-e", f"TERM={term}",
        paths.CONTAINER, "bash", "-c", prelude,
    ]


def walkerd_running() -> bool:
    """
    Is walkerd actually SERVING?

    Checking only for the process is not enough, and got this wrong once: a
    `pkill` followed immediately by `walker up` finds the dying process still
    listed, reports "already running", starts nothing, and leaves walker
    talking to a socket that no longer exists. The socket is the thing callers
    depend on, so the socket is what gets checked -- along with the process, so
    a stale socket file from a crashed walkerd is not mistaken for a live one.
    """
    if not paths.socket_path().exists():
        return False
    rc, _ = exec_("pgrep -r DRSW -f '[w]alkerd/__main__.py' >/dev/null",
                  ros=False, timeout=30)
    return rc == 0


def stop_walkerd(wait: float = 20.0) -> list[str]:
    """
    Stop walkerd and WAIT until it is really gone.

    "Really gone" means both the process and its socket. Killing it and
    starting another one immediately is a race that bit repeatedly during
    development: the replacement sees the dying process (or its leftover
    socket), concludes one is already running, starts nothing, and walker then
    talks to a socket that is about to be unlinked.

    Stopping walkerd stops its units too -- that is the point of a supervisor
    -- so this is a real teardown, not a restart of the UI.
    """
    import time
    notes = []
    rc, _ = exec_("pgrep -r DRSW -f '[w]alkerd/__main__.py' >/dev/null",
                  ros=False, timeout=30)
    if rc != 0 and not paths.socket_path().exists():
        return ["walkerd was not running"]

    exec_("pkill -f '[w]alkerd/__main__.py'", ros=False, timeout=30)
    deadline = time.time() + wait
    while time.time() < deadline:
        rc, _ = exec_("pgrep -r DRSW -f '[w]alkerd/__main__.py' >/dev/null",
                      ros=False, timeout=30)
        if rc != 0 and not paths.socket_path().exists():
            return ["walkerd stopped"]
        time.sleep(0.5)

    exec_("pkill -9 -f '[w]alkerd/__main__.py'", ros=False, timeout=30)
    # A socket file outlives a SIGKILLed walkerd and would then make the next
    # bind() fail with EADDRINUSE against nothing.
    exec_(f"rm -f {paths.container_socket()}", ros=False, timeout=30)
    notes.append("walkerd did not stop cleanly; killed it and removed its socket")
    return notes


def start_walkerd(wait: float = 15.0) -> list[str]:
    """
    Start the supervisor inside the container, if it is not already up.

    Detached and in its own session, so it outlives the `docker exec` that
    started it. It is walkerd, not this exec, that must own the units -- that
    ownership is the whole reason the orphan problems of V1 do not recur.
    """
    import time
    if walkerd_running():
        return ["walkerd already running"]

    # Clear the ground first: a walkerd that is mid-exit still holds the socket
    # path, and a stale socket file makes bind() fail with EADDRINUSE even
    # though nothing is listening.
    notes: list[str] = []
    rc, _ = exec_("pgrep -r DRSW -f '[w]alkerd/__main__.py' >/dev/null",
                  ros=False, timeout=30)
    if rc == 0:
        exec_("pkill -f '[w]alkerd/__main__.py'", ros=False, timeout=30)
        for _ in range(20):
            rc, _ = exec_("pgrep -r DRSW -f '[w]alkerd/__main__.py' >/dev/null",
                          ros=False, timeout=30)
            if rc != 0:
                break
            time.sleep(0.5)
        notes.append("stopped a previous walkerd")
    # Invoked directly rather than through the image's /usr/local/bin/walkerd
    # shim. The shim is a convenience for a human in `walker shell`; walker
    # itself must not depend on it, because the shim is baked into the image
    # and an older image would silently have an older one. (It did: the first
    # build's shim carried `set -u`, which is fatal the moment ROS's setup.bash
    # reads $AMENT_TRACE_SETUP_FILES.) Spelling the command out here means
    # walker works against any image that has the mounts.
    cmd = (
        "set -eo pipefail; "
        "source /opt/ros/jazzy/setup.bash; "
        f"[ -f {paths.WORKSPACE}/install/setup.bash ] && "
        f"source {paths.WORKSPACE}/install/setup.bash; "
        # setsid + nohup: walkerd must outlive the exec session that started
        # it. `docker exec -d` returns immediately, but the process it started
        # stays in that session's process group -- so when the docker client is
        # killed (a CI step timing out, a terminal closing, an interrupted
        # script) the group gets SIGTERM and walkerd shuts down cleanly and
        # invisibly. The symptom is a supervisor that "keeps dying" with an
        # empty log and a container that has not restarted.
        #
        # Its own session means only walkerd's own lifecycle stops it.
        f"setsid nohup python3 -B {paths.WORKSPACE}/src/walkerd/__main__.py "
        "> /tmp/walkerd.log 2>&1 < /dev/null &"
    )
    subprocess.Popen(
        engine() + ["exec", "-d", paths.CONTAINER, "bash", "-c", cmd],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    deadline = time.time() + wait
    while time.time() < deadline:
        if walkerd_running():
            return notes + ["walkerd up"]
        time.sleep(0.5)
    rc, out = exec_("tail -5 /tmp/walkerd.log", ros=False, timeout=30)
    raise DockerError("walkerd did not start. Its last words:\n    " +
                      out.replace("\n", "\n    "))
