"""The ROS 2 side of ros2_looker: one long-lived node, owned by one thread.

WHY ONE LONG-LIVED NODE
=======================
The shelling-out alternative (``ros2 topic list``, ``ros2 topic hz``, ...) pays
seconds of Python/daemon start-up per call and has two known failure modes in
this stack: ``ros2 topic info`` disagrees with the graph, and a RELIABLE
``ros2 topic hz`` subscription never matches PX4's BEST_EFFORT topics.  A
single rclpy node sees the graph directly and can subscribe BEST_EFFORT, which
matches both kinds of publisher.

WHAT THE UI THREAD SEES
=======================
The curses thread never touches rclpy.  It reads ``snapshot()``, hands over a
set of visible topics and an optional inspected topic, and drains service-call
results.  All rclpy work (node creation, subscriptions, service clients) stays
in the one ROS thread, so there is no concurrent node mutation.

RATE MEASUREMENT IS DELIBERATELY SCOPED
=======================================
Only topics in the visible viewport (plus the topic opened in the message
viewer) get a rate subscription.  Subscribing to *every* topic would wake
lazy camera streams in ros_gz_bridge and turn a harmless viewer into a heavy
sensor load.  For the same reason image / point-cloud types are never
subscribed merely to compute a frequency: opening one to read its messages
subscribes to it and its rate is then shown too.  Subscriber counts shown to
the user are corrected by subtracting this node's own measurement
subscriptions, so the viewer does not appear in the graph it is reporting.
"""

from __future__ import annotations

import collections
import itertools
import os
import queue
import threading
import time
from typing import Any

from .formatting import default_request_template, format_message, parse_service_request


# Message kinds that are expensive to subscribe to (camera frames, point
# clouds, maps).  They are still listed and can be opened on demand; they are
# simply not auto-subscribed for a Hz reading.
HEAVY_MESSAGE_NAMES = frozenset({
    "Image",
    "CompressedImage",
    "PointCloud",
    "PointCloud2",
    "OccupancyGrid",
    "GridMap",
    "CompressedVideo",
    "Packet",           # theora_image_transport/msg/Packet
})


def is_heavy_message_type(type_str: str) -> bool:
    return type_str.rsplit("/", 1)[-1] in HEAVY_MESSAGE_NAMES


class RosLooker:
    """Thread-safe facade over the ROS graph, rate probes and service calls."""

    REFRESH_INTERVAL = 0.4       # seconds between graph snapshots
    RATE_WINDOW = 3.0            # seconds of arrivals used for a rate estimate
    STALE_AFTER = 1.5            # seconds without a message => 0.0 Hz
    FIRST_RATE_GRACE = 0.8       # reading starts at ... instead of 0.0 before this
    SERVER_WAIT_TIMEOUT = 8.0
    RESPONSE_TIMEOUT = 60.0
    MAX_INSPECTOR_MESSAGES = 80

    def __init__(self) -> None:
        self._lock = threading.RLock()
        self._stop = threading.Event()
        self._ready = threading.Event()
        self._thread: threading.Thread | None = None

        self.error = ""
        self._node = None
        self._graph_types: dict[str, list[str]] = {}
        self._topic_info: dict[str, dict] = {}
        self._service_info: dict[str, dict] = {}
        self._own_publishers: collections.Counter = collections.Counter()
        self._own_services: set[str] = set()
        self._class_cache: dict[tuple[str, str], Any] = {}
        self._service_template_cache: dict[str, str] = {}

        # Rate probes for the visible rows.
        self._visible_topics: set[str] = set()
        self._rate_subs: dict[str, Any] = {}
        self._rate_sub_types: dict[str, str] = {}
        self._rate_since: dict[str, float] = {}
        self._rate_errors: dict[str, str] = {}
        self._rate_history: dict[str, collections.deque] = {}

        # The one inspected topic, with its own subscription (any type allowed).
        self._inspector_request: str | None = None
        self._inspector_topic: str | None = None
        self._inspector_type: str = ""
        self._inspector_sub = None
        self._inspector_gen = 0
        self._inspector_paused = False
        self._inspector_error = ""
        self._inspector_meta: dict = {
            "topic": None, "type": "", "state": "closed", "error": "", "paused": False,
        }
        self._inspector_msgs: collections.deque = collections.deque(
            maxlen=self.MAX_INSPECTOR_MESSAGES)
        self._inspector_seq = 0
        self._subs_dirty = True

        # Service calls: requests in, results out, all processed on the ROS thread.
        self._call_requests: queue.Queue = queue.Queue()
        self._pending_calls: list[dict] = []
        self._service_events: queue.Queue = queue.Queue()
        self._next_call_id = 1

        self._version = 0
        self._last_refresh = 0.0
        self._refresh_requested = False

    # ── lifecycle ────────────────────────────────────────────────────────────

    def start(self) -> None:
        if self._thread is not None:
            return
        self._thread = threading.Thread(target=self._thread_main,
                                        daemon=True, name="ros2-looker-ros")
        self._thread.start()

    def close(self) -> None:
        self._stop.set()
        t = self._thread
        if t is not None and t.is_alive() and t is not threading.current_thread():
            t.join(timeout=4.0)

    @property
    def ready(self) -> bool:
        return self._ready.is_set()

    def _thread_main(self) -> None:
        rclpy = None
        node = None
        executor = None
        try:
            import rclpy as _rclpy
            from rclpy.executors import SingleThreadedExecutor
            from rclpy.node import Node

            rclpy = _rclpy
            rclpy.init(args=None)
            # Disable rosout / parameter services so the observer adds as
            # little as possible to the graph.  Jazzy still creates the
            # type-description service and /parameter_events publisher; those
            # are recorded below and subtracted from the counts we display.
            node = Node(
                f"walker_looker_{os.getpid()}",
                enable_rosout=False,
                start_parameter_services=False,
                enable_logger_service=False,
            )
            executor = SingleThreadedExecutor()
            executor.add_node(node)
            self._node = node
            try:
                self._own_publishers = collections.Counter(
                    p.topic_name for p in node.publishers)
            except Exception:
                self._own_publishers = collections.Counter()
            try:
                self._own_services = {s.service_name for s in node.services}
            except Exception:
                self._own_services = set()

            self._ready.set()
            next_refresh = 0.0
            while not self._stop.is_set():
                now = time.monotonic()
                self._process_calls(now)

                if self._refresh_requested:
                    self._refresh_requested = False
                    next_refresh = 0.0

                if now >= next_refresh:
                    self._refresh_graph(now)
                    next_refresh = now + self.REFRESH_INTERVAL
                elif self._subs_dirty:
                    self._reconcile_subs()

                executor.spin_once(timeout_sec=0.01)
        except Exception as e:                       # keep the UI alive to show it
            with self._lock:
                self.error = f"{type(e).__name__}: {e}"
                self._ready.set()
        finally:
            with self._lock:
                self._destroy_subscriptions()
                self._pending_calls.clear()
            try:
                if executor is not None:
                    executor.shutdown()
            except Exception:
                pass
            try:
                if node is not None:
                    node.destroy_node()
            except Exception:
                pass
            try:
                if rclpy is not None and rclpy.ok():
                    rclpy.shutdown()
            except Exception:
                pass

    # ── requests from the UI thread ──────────────────────────────────────────

    def set_visible_topics(self, names: set[str] | list[str]) -> None:
        """Tell the probe which topic rows are currently on screen."""
        wanted = set(names)
        with self._lock:
            if wanted != self._visible_topics:
                self._visible_topics = wanted
                self._subs_dirty = True

    def request_refresh(self) -> None:
        self._refresh_requested = True

    def open_inspector(self, topic: str) -> None:
        with self._lock:
            self._inspector_request = topic
            self._inspector_gen += 1
            self._inspector_paused = False
            self._inspector_msgs.clear()
            self._inspector_seq = 0
            self._inspector_meta = {
                "topic": topic, "type": "", "state": "waiting", "error": "",
                "paused": False,
            }
            self._subs_dirty = True

    def close_inspector(self) -> None:
        with self._lock:
            self._inspector_request = None
            self._inspector_gen += 1
            self._inspector_paused = False
            self._inspector_msgs.clear()
            self._inspector_meta = {
                "topic": None, "type": "", "state": "closed", "error": "",
                "paused": False,
            }
            self._subs_dirty = True

    def set_inspector_paused(self, paused: bool) -> None:
        with self._lock:
            self._inspector_paused = bool(paused)
            self._inspector_meta["paused"] = bool(paused)

    def clear_inspector_messages(self) -> None:
        with self._lock:
            self._inspector_msgs.clear()

    def inspector_state(self) -> tuple[dict, list[dict], int]:
        with self._lock:
            return (dict(self._inspector_meta),
                    [dict(m) for m in self._inspector_msgs],
                    self._inspector_seq)

    def call_service(self, name: str, type_str: str, raw_input: str) -> int:
        with self._lock:
            call_id = self._next_call_id
            self._next_call_id += 1
        self._call_requests.put({
            "id": call_id,
            "service": name,
            "type": type_str,
            "input": raw_input,
            "started_wall": time.time(),
            "started_mono": time.monotonic(),
        })
        return call_id

    def drain_service_events(self) -> list[dict]:
        events = []
        while True:
            try:
                events.append(self._service_events.get_nowait())
            except queue.Empty:
                return events

    def service_template(self, type_str: str) -> str:
        """YAML example of a service's request, or '' if the type is unavailable."""
        with self._lock:
            if type_str in self._service_template_cache:
                return self._service_template_cache[type_str]
        srv_cls = self._class_for("srv", type_str)
        text = ""
        if srv_cls is not None:
            try:
                text = default_request_template(srv_cls)
            except Exception:
                text = ""
        with self._lock:
            self._service_template_cache[type_str] = text
        return text

    # ── snapshots for the UI ─────────────────────────────────────────────────

    def snapshot(self) -> dict:
        with self._lock:
            now = time.monotonic()
            topics = []
            for info in self._topic_info.values():
                name = info["name"]
                own_subs = self._own_sub_count(name)
                own_pubs = self._own_publishers.get(name, 0)
                measuring = (
                    name in self._rate_subs
                    or (name == self._inspector_topic
                        and name == self._inspector_request
                        and self._inspector_sub is not None)
                )
                if measuring:
                    # Recompute here rather than only on graph refreshes, so
                    # opening a topic (or pausing) is reflected immediately and
                    # the Hz column moves smoothly between snapshots.
                    rate_state = "measuring"
                    hz = self._compute_hz(name, now)
                    rate_error = ""
                elif info["rate_state"] == "measuring":
                    rate_state, hz, rate_error = "paused", None, ""
                else:
                    rate_state = info["rate_state"]
                    hz = info["hz"]
                    rate_error = info["rate_error"]
                topics.append({
                    "name": name,
                    "type": info["type"],
                    "types": list(info["types"]),
                    "publishers": max(0, info["raw_publishers"] - own_pubs),
                    "subscribers": max(0, info["raw_subscribers"] - own_subs),
                    "hz": hz,
                    "rate_state": rate_state,
                    "rate_error": rate_error,
                })
            services = []
            for info in self._service_info.values():
                services.append({
                    "name": info["name"],
                    "type": info["type"],
                    "types": list(info["types"]),
                    "servers": info["servers"],
                })
            return {
                "topics": topics,
                "services": services,
                "version": self._version,
                "updated": self._last_refresh,
                "error": self.error,
                "inspector": dict(self._inspector_meta),
                "node_ready": self._ready.is_set(),
            }

    # ── ROS graph and subscriptions (ROS thread only) ────────────────────────

    def _class_for(self, kind: str, type_str: str) -> Any:
        key = (kind, type_str)
        cache = self._class_cache
        with self._lock:
            if key in cache:
                return cache[key]
        cls = None
        try:
            if kind == "msg":
                from rosidl_runtime_py.utilities import get_message
                cls = get_message(type_str)
            else:
                from rosidl_runtime_py.utilities import get_service
                cls = get_service(type_str)
        except Exception:
            cls = None
        with self._lock:
            cache[key] = cls
        return cls

    @staticmethod
    def _qos(depth: int):
        from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                               ReliabilityPolicy)
        # BEST_EFFORT is intentional: a reliable subscription simply never
        # matches PX4's best-effort publishers, and would show silence.
        return QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=depth,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

    def _note_arrival(self, topic: str, now: float) -> None:
        dq = self._rate_history.get(topic)
        if dq is None:
            dq = collections.deque(maxlen=5000)
            self._rate_history[topic] = dq
        dq.append(now)

    def _rate_callback(self, topic: str):
        def cb(_msg) -> None:
            # Runs on the ROS thread (single-threaded executor): no lock needed
            # for the deque append, but the lock keeps snapshot() consistent.
            with self._lock:
                self._note_arrival(topic, time.monotonic())
        return cb

    def _inspector_callback(self, generation: int, topic: str):
        def cb(msg) -> None:
            now = time.monotonic()
            with self._lock:
                self._note_arrival(topic, now)
                if generation != self._inspector_gen or self._inspector_paused:
                    return
                lines = format_message(msg)
                seq = self._inspector_seq
                self._inspector_seq += 1
                self._inspector_msgs.append({
                    "seq": seq,
                    "time": time.time(),
                    "lines": lines,
                })
        return cb

    def _own_sub_count(self, name: str) -> int:
        count = 0
        if name in self._rate_subs:
            count += 1
        if (name == self._inspector_topic and name == self._inspector_request
                and self._inspector_sub is not None):
            count += 1
        return count

    def _destroy_rate_sub(self, name: str) -> None:
        sub = self._rate_subs.pop(name, None)
        self._rate_sub_types.pop(name, None)
        self._rate_since.pop(name, None)
        if sub is not None and self._node is not None:
            try:
                self._node.destroy_subscription(sub)
            except Exception:
                pass

    def _destroy_inspector_sub(self) -> None:
        sub = self._inspector_sub
        self._inspector_sub = None
        self._inspector_type = ""
        self._inspector_error = ""
        if self._inspector_topic is not None:
            self._rate_since.pop(self._inspector_topic, None)
        if sub is not None and self._node is not None:
            try:
                self._node.destroy_subscription(sub)
            except Exception:
                pass

    def _destroy_subscriptions(self) -> None:
        for name in list(self._rate_subs):
            self._destroy_rate_sub(name)
        self._destroy_inspector_sub()

    def _reconcile_subs(self) -> None:
        """Bring subscriptions in line with the visible set and inspector."""
        with self._lock:
            if self._node is None:
                self._subs_dirty = False
                return

            req = self._inspector_request
            gen = self._inspector_gen

            # Inspector: recreate when the request or the topic's type changed.
            if req != self._inspector_topic:
                self._destroy_inspector_sub()
                self._inspector_topic = req
                self._inspector_paused = False
                self._inspector_meta = {
                    "topic": req, "type": "", "state": "waiting" if req else "closed",
                    "error": "", "paused": False,
                }
            if req is not None and self._inspector_sub is not None:
                types = self._graph_types.get(req, [])
                if not types or types[0] != self._inspector_type:
                    self._destroy_inspector_sub()
                    self._inspector_meta.update(
                        {"type": "", "state": "waiting", "error": ""})

            if req is not None and self._inspector_sub is None:
                types = self._graph_types.get(req, [])
                if not types:
                    self._inspector_error = "waiting for the topic to appear in the ROS graph"
                    self._inspector_meta.update(
                        {"type": "", "state": "waiting",
                         "error": self._inspector_error})
                else:
                    type_str = types[0]
                    cls = self._class_for("msg", type_str)
                    if cls is None:
                        err = f"message type '{type_str}' is not importable"
                        self._inspector_error = err
                        self._inspector_meta.update(
                            {"type": type_str, "state": "error", "error": err})
                    else:
                        try:
                            sub = self._node.create_subscription(
                                cls, req, self._inspector_callback(gen, req),
                                self._qos(10))
                        except Exception as e:
                            err = f"{type(e).__name__}: {e}"
                            self._inspector_error = err
                            self._inspector_meta.update(
                                {"type": type_str, "state": "error", "error": err})
                        else:
                            self._inspector_sub = sub
                            self._inspector_type = type_str
                            self._inspector_error = ""
                            self._rate_since[req] = time.monotonic()
                            self._inspector_meta.update(
                                {"type": type_str, "state": "live", "error": ""})

            # Rate probes: only visible topics, never the inspected one (its
            # own subscription already feeds the arrival history), and never
            # heavy types.
            wanted = set(self._visible_topics)
            for name in list(self._rate_subs):
                types = self._graph_types.get(name, [])
                if (name not in wanted or name == req or not types
                        or self._rate_sub_types.get(name) != types[0]):
                    self._destroy_rate_sub(name)

            for name in wanted:
                if name == req or name in self._rate_subs:
                    continue
                types = self._graph_types.get(name)
                if not types:
                    continue
                type_str = types[0]
                if is_heavy_message_type(type_str):
                    continue
                cls = self._class_for("msg", type_str)
                if cls is None:
                    continue
                try:
                    sub = self._node.create_subscription(
                        cls, name, self._rate_callback(name), self._qos(1))
                except Exception as e:
                    self._rate_errors[name] = f"{type(e).__name__}: {e}"
                else:
                    self._rate_subs[name] = sub
                    self._rate_sub_types[name] = type_str
                    self._rate_since[name] = time.monotonic()
                    self._rate_errors.pop(name, None)

            self._subs_dirty = False

    def _compute_hz(self, name: str, now: float) -> float | None:
        dq = self._rate_history.get(name)
        if not dq:
            since = self._rate_since.get(name)
            if since is not None and now - since >= self.FIRST_RATE_GRACE:
                return 0.0
            return None
        cutoff = now - self.RATE_WINDOW
        while dq and dq[0] < cutoff:
            dq.popleft()
        if not dq:
            return 0.0
        if now - dq[-1] > self.STALE_AFTER:
            return 0.0
        if len(dq) < 2:
            return None
        span = dq[-1] - dq[0]
        if span <= 1e-9:
            return None
        return (len(dq) - 1) / span

    def _refresh_graph(self, now: float) -> None:
        try:
            topic_pairs = self._node.get_topic_names_and_types()
            service_pairs = self._node.get_service_names_and_types()
        except Exception as e:
            with self._lock:
                self.error = f"ROS graph query failed: {type(e).__name__}: {e}"
                self._subs_dirty = True
            return

        with self._lock:
            graph_types: dict[str, list[str]] = {}
            for name, types in topic_pairs:
                graph_types[name] = sorted(set(types))
            self._graph_types = graph_types

            services: dict[str, dict] = {}
            for name, types in service_pairs:
                if name in self._own_services:
                    continue
                types = sorted(set(types))
                try:
                    servers = int(self._node.count_services(name))
                except Exception:
                    servers = 0
                services[name] = {
                    "name": name,
                    "types": types,
                    "type": ", ".join(types),
                    "servers": servers,
                }
            self._service_info = dict(sorted(services.items()))

            # Apply subscription changes before measuring, so a brand-new
            # visible topic starts collecting arrivals in this cycle.
            self._reconcile_subs()

            cutoff = now - self.RATE_WINDOW
            for name in list(self._rate_history):
                dq = self._rate_history[name]
                while dq and dq[0] < cutoff:
                    dq.popleft()
                if not dq and name not in graph_types:
                    self._rate_history.pop(name, None)
                    self._rate_errors.pop(name, None)

            topics: dict[str, dict] = {}
            for name in sorted(graph_types):
                types = graph_types[name]
                type_str = types[0] if types else ""
                try:
                    raw_pubs = int(self._node.count_publishers(name))
                except Exception:
                    raw_pubs = 0
                try:
                    raw_subs = int(self._node.count_subscribers(name))
                except Exception:
                    raw_subs = 0

                measuring = (
                    name in self._rate_subs
                    or (name == self._inspector_topic
                        and name == self._inspector_request
                        and self._inspector_sub is not None)
                )
                hz: float | None = None
                rate_error = ""
                if measuring:
                    rate_state = "measuring"
                    hz = self._compute_hz(name, now)
                elif not types or not type_str:
                    rate_state = "error"
                    rate_error = "topic has no type"
                elif self._class_for("msg", type_str) is None:
                    rate_state = "error"
                    rate_error = f"message type '{type_str}' is not importable"
                else:
                    # Paused for now: not visible, or a heavy sensor stream
                    # that is only subscribed when explicitly opened.
                    rate_state = "paused"

                topics[name] = {
                    "name": name,
                    "types": types,
                    "type": ", ".join(types),
                    "raw_publishers": raw_pubs,
                    "raw_subscribers": raw_subs,
                    "hz": hz,
                    "rate_state": rate_state,
                    "rate_error": rate_error,
                }
            self._topic_info = topics
            self._version += 1
            self._last_refresh = now
            self.error = ""

    # ── service calls (ROS thread only) ──────────────────────────────────────

    def _emit_service(self, event: dict) -> None:
        self._service_events.put(event)

    def _fail_call(self, pending: dict, error: str) -> None:
        elapsed_ms = (time.monotonic() - pending["started"]) * 1000.0
        self._emit_service({
            "event": "service_result",
            "id": pending["id"],
            "service": pending["service"],
            "ok": False,
            "error": error,
            "elapsed_ms": elapsed_ms,
        })
        self._cleanup_call(pending)

    def _cleanup_call(self, pending: dict) -> None:
        if pending in self._pending_calls:
            self._pending_calls.remove(pending)
        client = pending.get("client")
        if client is not None and self._node is not None:
            try:
                self._node.destroy_client(client)
            except Exception:
                pass
            pending["client"] = None

    def _process_calls(self, now: float) -> None:
        while True:
            try:
                req = self._call_requests.get_nowait()
            except queue.Empty:
                break
            self._begin_call(req, now)

        for pending in list(self._pending_calls):
            try:
                self._poll_call(pending, now)
            except Exception as e:
                self._fail_call(pending, f"{type(e).__name__}: {e}")

    def _begin_call(self, req: dict, now: float) -> None:
        call_id = req["id"]
        service = req["service"]
        srv_type = req["type"]

        def fail(error: str) -> None:
            self._emit_service({
                "event": "service_result",
                "id": call_id,
                "service": service,
                "ok": False,
                "error": error,
                "elapsed_ms": (now - req["started_mono"]) * 1000.0,
            })

        srv_cls = self._class_for("srv", srv_type)
        if srv_cls is None:
            fail(f"service type '{srv_type}' is not importable")
            return
        try:
            request = srv_cls.Request()
            parse_service_request(request, req["input"])
        except Exception as e:
            fail(str(e) or type(e).__name__)
            return
        try:
            client = self._node.create_client(srv_cls, service)
        except Exception as e:
            fail(f"could not create client: {type(e).__name__}: {e}")
            return
        self._pending_calls.append({
            "id": call_id,
            "service": service,
            "client": client,
            "request": request,
            "phase": "waiting",
            "deadline": now + self.SERVER_WAIT_TIMEOUT,
            "started": req["started_mono"],
            "raw_input": req["input"],
        })

    def _poll_call(self, pending: dict, now: float) -> None:
        client = pending["client"]
        if pending["phase"] == "waiting":
            if client.service_is_ready():
                try:
                    pending["future"] = client.call_async(pending["request"])
                except Exception as e:
                    self._fail_call(pending, f"call failed: {type(e).__name__}: {e}")
                    return
                pending["phase"] = "response"
                pending["deadline"] = now + self.RESPONSE_TIMEOUT
            elif now >= pending["deadline"]:
                self._fail_call(
                    pending,
                    f"service is not available (no server answered within "
                    f"{self.SERVER_WAIT_TIMEOUT:.0f}s)")
            return

        future = pending["future"]
        if future.done():
            try:
                result = future.result()
            except Exception as e:
                self._fail_call(pending, f"service call failed: {type(e).__name__}: {e}")
                return
            lines = format_message(result) if result is not None else ["(empty response)"]
            self._emit_service({
                "event": "service_result",
                "id": pending["id"],
                "service": pending["service"],
                "ok": True,
                "lines": lines,
                "elapsed_ms": (time.monotonic() - pending["started"]) * 1000.0,
            })
            self._cleanup_call(pending)
        elif now >= pending["deadline"]:
            self._fail_call(
                pending,
                f"service call timed out after {self.RESPONSE_TIMEOUT:.0f}s")
