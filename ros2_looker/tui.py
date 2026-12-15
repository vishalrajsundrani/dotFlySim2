"""The curses interface for ros2_looker.

The UI thread only reads snapshots from ``RosLooker`` and sends small
requests back.  Everything that can block (ROS graph discovery, importing a
message type, waiting for a service) happens on the backend thread, so a slow
discovery never freezes the keyboard.

Mouse support is part of the interface, not an extra: clicking a topic row
opens its message viewer, clicking a service row opens the call dialog, the
tab labels switch tabs, and the wheel scrolls lists and message viewers.
"""

from __future__ import annotations

import curses
import textwrap
import time
from typing import Any

from .backend import RosLooker

# Colour pair indices, allocated once per curses session.
C_TITLE = 1
C_OK = 2
C_DIM = 3
C_WARN = 4
C_ERR = 5
C_KEY = 6
C_FIELD = 7
C_ACCENT = 8


def _fit(text: str, width: int) -> str:
    """Clip/pad text to exactly ``width`` terminal cells."""
    if width <= 0:
        return ""
    if len(text) > width:
        if width == 1:
            return text[:1]
        return text[:width - 1] + "…"
    return text.ljust(width)


def _wrap(text: str, width: int) -> list[str]:
    if width <= 4:
        return [text]
    out: list[str] = []
    for raw in text.splitlines() or [""]:
        if not raw:
            out.append("")
            continue
        wrapped = textwrap.wrap(
            raw, width=width, subsequent_indent="  ",
            break_long_words=True, break_on_hyphens=False,
            replace_whitespace=False, drop_whitespace=True,
        )
        out.extend(wrapped or [""])
    return out


def _key_char(ch: int) -> str:
    if 0 <= ch < 0x110000:
        try:
            return chr(ch)
        except ValueError:
            return ""
    return ""


def _mouse_flags() -> tuple[int, int, int]:
    def get(name: str) -> int:
        return int(getattr(curses, name, 0))
    wheel_up = get("BUTTON4_PRESSED") | get("BUTTON4_CLICKED")
    wheel_down = get("BUTTON5_PRESSED") | get("BUTTON5_CLICKED")
    left = get("BUTTON1_CLICKED") | get("BUTTON1_PRESSED")
    return wheel_up, wheel_down, left


class LookerTUI:
    def __init__(self, scr, backend: RosLooker) -> None:
        self.scr = scr
        self.backend = backend
        self.has_colors = False

        self.tab = "topics"
        self.filter = ""
        self.editing_filter = False
        self.sel = {"topics": 0, "services": 0}
        self.sel_name: dict[str, str | None] = {"topics": None, "services": None}
        self.scroll = {"topics": 0, "services": 0}

        self.snapshot: dict = {
            "topics": [], "services": [], "version": 0, "updated": 0.0,
            "error": "", "inspector": {}, "node_ready": False,
        }
        self._filtered_topics: list[dict] = []
        self._filtered_services: list[dict] = []

        self.view = "list"                 # "list" | "detail"
        self.detail_topic: str | None = None
        self.detail_offset = 0             # lines from the bottom; 0 = follow live
        self.detail_max_offset = 0
        self.detail_page = 10

        self.svc: dict | None = None
        self.help = False
        self.status = ""
        self.status_until = 0.0
        self.quit = False

        self._row_hits: list[tuple[int, str, int]] = []
        self._tab_hits: list[tuple[int, int, str]] = []
        self._cursor: tuple[int, int] | None = None
        self._svc_visual: list[str] = []
        self._svc_result_page = 5
        self._list_page = 10

    # ── small text helpers ───────────────────────────────────────────────────

    def cp(self, pair: int) -> int:
        if not self.has_colors:
            return 0
        try:
            return curses.color_pair(pair)
        except curses.error:
            return 0

    def put(self, y: int, x: int, text: str, attr: int = 0) -> None:
        h, w = self.scr.getmaxyx()
        if y < 0 or y >= h or x < 0 or x >= w or not text:
            return
        room = w - x
        if y == h - 1:
            room -= 1
        if room <= 0:
            return
        try:
            self.scr.addnstr(y, x, text, room, attr)
        except curses.error:
            pass

    def fill(self, y: int, x: int, width: int, attr: int = 0) -> None:
        if width > 0:
            self.put(y, x, " " * width, attr)

    def say(self, text: str, seconds: float = 4.0) -> None:
        self.status = text
        self.status_until = time.monotonic() + seconds

    def active_status(self) -> str:
        if self.status and time.monotonic() < self.status_until:
            return self.status
        if self.status and time.monotonic() >= self.status_until:
            self.status = ""
        return ""

    def reset_selection(self) -> None:
        self.sel = {"topics": 0, "services": 0}
        self.sel_name = {"topics": None, "services": None}
        self.scroll = {"topics": 0, "services": 0}

    # ── filtering and selection ──────────────────────────────────────────────

    def _filtered(self, snap: dict) -> tuple[list[dict], list[dict]]:
        tokens = [t for t in self.filter.lower().split() if t]

        def matches(item: dict) -> bool:
            hay = (item["name"] + " " + item.get("type", "")).lower()
            return all(tok in hay for tok in tokens)

        topics = [t for t in snap.get("topics", []) if matches(t)]
        services = [s for s in snap.get("services", []) if matches(s)]
        return topics, services

    def _items(self, tab: str | None = None) -> list[dict]:
        tab = tab or self.tab
        topics, services = self._filtered(self.snapshot)
        return topics if tab == "topics" else services

    def _resolved_index(self, tab: str, items: list[dict]) -> int:
        want = self.sel_name[tab]
        if want is not None:
            for i, item in enumerate(items):
                if item["name"] == want:
                    self.sel[tab] = i
                    return i
        if not items:
            self.sel[tab] = 0
            self.sel_name[tab] = None
            return 0
        idx = max(0, min(self.sel[tab], len(items) - 1))
        self.sel[tab] = idx
        self.sel_name[tab] = items[idx]["name"]
        return idx

    def _move_selection(self, delta: int) -> None:
        items = self._items()
        if not items:
            return
        idx = self._resolved_index(self.tab, items)
        idx = max(0, min(len(items) - 1, idx + delta))
        self.sel[self.tab] = idx
        self.sel_name[self.tab] = items[idx]["name"]

    def _switch_tab(self, tab: str | None = None) -> None:
        if tab is None:
            tab = "services" if self.tab == "topics" else "topics"
        self.tab = tab

    # ── running loop ─────────────────────────────────────────────────────────

    def _init_screen(self) -> None:
        try:
            curses.curs_set(0)
        except curses.error:
            pass
        # Without this ncurses waits ESCDELAY (often a full second) after a
        # lone Esc to decide whether it begins an escape sequence, which makes
        # "Esc to go back" feel unresponsive.
        try:
            curses.set_escdelay(25)
        except (AttributeError, curses.error):
            pass
        try:
            self.has_colors = bool(curses.has_colors())
            if self.has_colors:
                curses.start_color()
                curses.use_default_colors()
                curses.init_pair(C_TITLE, curses.COLOR_BLACK, curses.COLOR_CYAN)
                curses.init_pair(C_OK, curses.COLOR_GREEN, -1)
                curses.init_pair(C_DIM, curses.COLOR_WHITE, -1)
                curses.init_pair(C_WARN, curses.COLOR_YELLOW, -1)
                curses.init_pair(C_ERR, curses.COLOR_RED, -1)
                curses.init_pair(C_KEY, curses.COLOR_CYAN, -1)
                curses.init_pair(C_FIELD, curses.COLOR_BLACK, curses.COLOR_WHITE)
                curses.init_pair(C_ACCENT, curses.COLOR_MAGENTA, -1)
        except curses.error:
            self.has_colors = False
        try:
            curses.mousemask(curses.ALL_MOUSE_EVENTS)
        except curses.error:
            pass
        self.scr.keypad(True)
        self.scr.timeout(80)

    def run(self) -> int:
        self._init_screen()
        try:
            while not self.quit:
                ch = self.scr.getch()
                if ch != -1:
                    self.handle_key(ch)
                self._drain_service_events()
                self.snapshot = self.backend.snapshot()
                self.draw()
        finally:
            try:
                curses.mousemask(0)
            except curses.error:
                pass
        return 0

    # ── input routing ────────────────────────────────────────────────────────

    def handle_key(self, ch: int) -> None:
        if ch == curses.KEY_MOUSE:
            self.handle_mouse()
            return
        if ch == curses.KEY_RESIZE:
            return
        if self.help:
            self.help = False
            return
        if self.svc is not None:
            self.svc_key(ch)
            return
        if self.view == "detail":
            self.detail_key(ch)
            return
        if self.editing_filter:
            self.search_key(ch)
            return
        self.list_key(ch)

    def handle_mouse(self) -> None:
        try:
            _id, mx, my, _z, bstate = curses.getmouse()
        except curses.error:
            return
        wheel_up_flag, wheel_down_flag, left_flag = _mouse_flags()
        wheel_up = bool(bstate & wheel_up_flag) if wheel_up_flag else False
        wheel_down = bool(bstate & wheel_down_flag) if wheel_down_flag else False
        left = bool(bstate & left_flag) if left_flag else False

        if self.help:
            if left or wheel_up or wheel_down:
                self.help = False
            return
        if self.svc is not None:
            if wheel_up:
                self._scroll_svc(-3)
            elif wheel_down:
                self._scroll_svc(3)
            return
        if self.view == "detail":
            if wheel_up:
                self.detail_offset += 3
            elif wheel_down:
                self.detail_offset = max(0, self.detail_offset - 3)
            return

        if wheel_up:
            self._move_selection(-3)
            return
        if wheel_down:
            self._move_selection(3)
            return
        if not left:
            return

        # Tab bar is screen row 1.
        if my == 1:
            for x0, x1, tab in self._tab_hits:
                if x0 <= mx <= x1:
                    self._switch_tab(tab)
                    return
        for y, tab, idx in self._row_hits:
            if my == y:
                self.tab = tab
                self.sel[tab] = idx
                items = self._items(tab)
                if 0 <= idx < len(items):
                    self.sel_name[tab] = items[idx]["name"]
                self.activate_current()
                return

    def search_key(self, ch: int) -> None:
        k = _key_char(ch)
        if ch == 27:
            self.filter = ""
            self.editing_filter = False
            self.reset_selection()
        elif ch in (10, 13, curses.KEY_ENTER):
            self.editing_filter = False
        elif ch in (curses.KEY_BACKSPACE, 127, 8):
            self.filter = self.filter[:-1]
            self.reset_selection()
        elif ch == 21:                       # Ctrl+U
            self.filter = ""
            self.reset_selection()
        elif k and k.isprintable() and len(self.filter) < 200:
            self.filter += k
            self.reset_selection()

    def list_key(self, ch: int) -> None:
        k = _key_char(ch)
        if ch in (curses.KEY_UP, ord("k")):
            self._move_selection(-1)
        elif ch in (curses.KEY_DOWN, ord("j")):
            self._move_selection(1)
        elif ch == curses.KEY_PPAGE:
            self._move_selection(-max(1, self._list_page - 1))
        elif ch == curses.KEY_NPAGE:
            self._move_selection(max(1, self._list_page - 1))
        elif ch == curses.KEY_HOME:
            self._move_selection(-10 ** 9)
        elif ch == curses.KEY_END:
            self._move_selection(10 ** 9)
        elif ch == 9 or ch == curses.KEY_BTAB:       # Tab / Shift+Tab
            self._switch_tab()
        elif k == "1":
            self._switch_tab("topics")
        elif k == "2":
            self._switch_tab("services")
        elif k == "/":
            self.editing_filter = True
        elif k == "r":
            self.backend.request_refresh()
            self.say("refreshing ROS graph…", 2)
        elif k == "?":
            self.help = True
        elif k == "q":
            self.quit = True
        elif ch == 27:
            if self.filter:
                self.filter = ""
                self.reset_selection()
        elif ch in (10, 13, curses.KEY_ENTER, curses.KEY_RIGHT):
            self.activate_current()

    def activate_current(self) -> None:
        if self.tab == "topics":
            self.open_topic_detail()
        else:
            self.open_service_dialog()

    # ── topic message viewer ─────────────────────────────────────────────────

    def open_topic_detail(self) -> None:
        items = self._items("topics")
        if not items:
            return
        idx = self._resolved_index("topics", items)
        topic = items[idx]
        self.backend.open_inspector(topic["name"])
        self.view = "detail"
        self.detail_topic = topic["name"]
        self.detail_offset = 0
        self.detail_max_offset = 0
        self.status = ""

    def close_topic_detail(self) -> None:
        self.backend.close_inspector()
        self.view = "list"
        self.detail_topic = None
        self.detail_offset = 0
        self.detail_max_offset = 0

    def detail_key(self, ch: int) -> None:
        k = _key_char(ch)
        meta, _msgs, _seq = self.backend.inspector_state()
        if ch in (27, curses.KEY_LEFT, curses.KEY_BACKSPACE) or k == "q":
            self.close_topic_detail()
        elif ch in (curses.KEY_UP, ord("k")):
            self.detail_offset = min(self.detail_max_offset, self.detail_offset + 1)
        elif ch in (curses.KEY_DOWN, ord("j")):
            self.detail_offset = max(0, self.detail_offset - 1)
        elif ch == curses.KEY_PPAGE:
            self.detail_offset = min(self.detail_max_offset,
                                     self.detail_offset + max(1, self.detail_page))
        elif ch == curses.KEY_NPAGE:
            self.detail_offset = max(0, self.detail_offset - max(1, self.detail_page))
        elif ch == curses.KEY_HOME:
            self.detail_offset = self.detail_max_offset
        elif ch == curses.KEY_END:
            self.detail_offset = 0
        elif k in ("p", " "):
            paused = not bool(meta.get("paused"))
            self.backend.set_inspector_paused(paused)
            self.say("message view paused" if paused else "following live messages", 2)
        elif k == "c":
            self.backend.clear_inspector_messages()
            self.detail_offset = 0
            self.say("messages cleared", 2)
        elif k == "?":
            self.help = True

    # ── service dialog ───────────────────────────────────────────────────────

    def open_service_dialog(self) -> None:
        items = self._items("services")
        if not items:
            return
        idx = self._resolved_index("services", items)
        svc = items[idx]
        if not svc.get("types"):
            self.say(f"{svc['name']} has no usable service type", 4)
            return
        type_str = svc["types"][0]
        template = self.backend.service_template(type_str)
        self.svc = {
            "name": svc["name"],
            "type": type_str,
            "template": template,
            "input": "",
            "state": "edit",             # edit | calling | done | error
            "call_id": None,
            "started": 0.0,
            "lines": [],
            "error": "",
            "elapsed_ms": 0.0,
            "scroll": 0,
            "servers": svc.get("servers", 0),
        }

    def close_service_dialog(self) -> None:
        self.svc = None
        self._svc_visual = []

    def _scroll_svc(self, delta: int) -> None:
        dlg = self.svc
        if dlg is None or dlg["state"] not in ("done", "error"):
            return
        max_scroll = max(0, len(self._svc_visual) - max(1, self._svc_result_page))
        dlg["scroll"] = max(0, min(max_scroll, dlg["scroll"] + delta))

    def submit_service(self) -> None:
        dlg = self.svc
        if dlg is None or dlg["state"] != "edit":
            return
        call_id = self.backend.call_service(dlg["name"], dlg["type"], dlg["input"])
        dlg["call_id"] = call_id
        dlg["state"] = "calling"
        dlg["started"] = time.monotonic()
        dlg["lines"] = []
        dlg["error"] = ""
        dlg["scroll"] = 0

    def svc_key(self, ch: int) -> None:
        dlg = self.svc
        if dlg is None:
            return
        k = _key_char(ch)
        state = dlg["state"]
        if state == "edit":
            if ch == 27:
                self.close_service_dialog()
            elif ch in (10, 13, curses.KEY_ENTER):
                self.submit_service()
            elif ch in (curses.KEY_BACKSPACE, 127, 8):
                dlg["input"] = dlg["input"][:-1]
            elif ch == 21:                   # Ctrl+U
                dlg["input"] = ""
            elif k and k.isprintable() and len(dlg["input"]) < 4000:
                dlg["input"] += k
            return

        if state == "calling":
            if ch == 27:
                self.close_service_dialog()
                self.say("service call continues in the background", 3)
            return

        # done / error
        if ch in (27, 10, 13, curses.KEY_ENTER) or k == "q":
            self.close_service_dialog()
        elif ch in (curses.KEY_UP, ord("k")):
            self._scroll_svc(-1)
        elif ch in (curses.KEY_DOWN, ord("j")):
            self._scroll_svc(1)
        elif ch == curses.KEY_PPAGE:
            self._scroll_svc(-max(1, self._svc_result_page))
        elif ch == curses.KEY_NPAGE:
            self._scroll_svc(max(1, self._svc_result_page))
        elif ch == curses.KEY_HOME:
            dlg["scroll"] = 0
        elif ch == curses.KEY_END:
            dlg["scroll"] = 10 ** 9
            self._scroll_svc(0)

    def _drain_service_events(self) -> None:
        for ev in self.backend.drain_service_events():
            dlg = self.svc
            if dlg is not None and dlg.get("call_id") == ev.get("id") and dlg["state"] == "calling":
                if ev.get("ok"):
                    dlg["state"] = "done"
                    dlg["lines"] = ev.get("lines", [])
                    dlg["elapsed_ms"] = ev.get("elapsed_ms", 0.0)
                else:
                    dlg["state"] = "error"
                    dlg["error"] = ev.get("error", "service call failed")
                    dlg["elapsed_ms"] = ev.get("elapsed_ms", 0.0)
                dlg["scroll"] = 0
                self._svc_visual = []
            elif dlg is None or dlg.get("call_id") != ev.get("id"):
                if ev.get("ok"):
                    self.say(f"{ev.get('service', 'service')} responded", 3)
                else:
                    self.say(f"{ev.get('service', 'service')}: {ev.get('error', 'failed')}", 5)

    # ── drawing: shared chrome ───────────────────────────────────────────────

    def _draw_title(self, h: int, w: int, left: str, right: str) -> None:
        attr = self.cp(C_TITLE)
        self.fill(0, 0, w, attr)
        self.put(0, 0, " " + left, attr | curses.A_BOLD)
        if right:
            self.put(0, max(0, w - len(right) - 1), right, attr)

    def _draw_status(self, h: int, w: int, fallback: str) -> None:
        status = self.active_status()
        if status:
            text, attr = status, self.cp(C_WARN) | curses.A_BOLD
        elif self.snapshot.get("error"):
            text, attr = "ROS: " + self.snapshot["error"], self.cp(C_ERR) | curses.A_BOLD
        else:
            text, attr = fallback, self.cp(C_DIM)
        self.put(h - 2, 1, _fit(text, w - 2), attr)

    def _draw_footer(self, h: int, w: int, text: str) -> None:
        self.put(h - 1, 1, _fit(text, w - 2), self.cp(C_DIM))

    def _draw_tabs(self, w: int, topics: list[dict], services: list[dict]) -> None:
        self._tab_hits = []
        x = 1
        labels = (
            ("topics", f" 1 Topics {len(topics)} "),
            ("services", f" 2 Services {len(services)} "),
        )
        for tab, label in labels:
            if x + len(label) > w - 2:
                break
            if tab == self.tab:
                attr = curses.A_REVERSE | curses.A_BOLD
            else:
                attr = self.cp(C_KEY)
            self.put(1, x, label, attr)
            self._tab_hits.append((x, x + len(label) - 1, tab))
            x += len(label) + 1

        field_x = x + 1
        max_text = w - 2 - field_x
        prefix = "Search: "
        if max_text >= len(prefix) + 3:
            if self.editing_filter or self.filter:
                shown = self.filter[-(max_text - len(prefix)):] if self.filter else ""
                self.put(1, field_x, prefix, self.cp(C_DIM))
                self.put(1, field_x + len(prefix), shown, curses.A_BOLD)
                if self.editing_filter:
                    cx = min(w - 2, field_x + len(prefix) + len(shown))
                    self._cursor = (1, cx)
            else:
                self.put(1, field_x, prefix + "/ to search", self.cp(C_DIM))

    # ── drawing: lists ───────────────────────────────────────────────────────

    def _topic_layout(self, w: int) -> dict:
        inner = max(10, w - 2)
        pub_w, sub_w, hz_w = 4, 4, 8
        if inner >= 56:
            type_w = min(32, max(14, int((inner - 24) * 0.30)))
            name_w = inner - 24 - type_w
            if name_w < 12:
                type_w = max(0, type_w - (12 - name_w))
                name_w = inner - 24 - type_w
            return {"inner": inner, "type_w": type_w, "name_w": name_w,
                    "pub_w": pub_w, "sub_w": sub_w, "hz_w": hz_w}
        name_w = max(8, inner - 19)
        return {"inner": inner, "type_w": 0, "name_w": name_w,
                "pub_w": pub_w, "sub_w": sub_w, "hz_w": hz_w}

    @staticmethod
    def _rate_text(topic: dict) -> tuple[str, str]:
        """(display text, style key) for the Hz column."""
        state = topic.get("rate_state", "paused")
        hz = topic.get("hz")
        if state == "error":
            return "err", "err"
        if state == "measuring":
            if hz is None:
                return "…", "wait"
            if hz <= 0:
                return "0.0", "zero"
            if hz >= 1000:
                return f"{hz:.0f}", "live"
            return f"{hz:.1f}", "live"
        return "-", "off"

    def _topic_parts(self, layout: dict, topic: dict) -> tuple[str, str, str, str, str]:
        name = _fit(topic["name"], layout["name_w"])
        type_s = _fit(topic.get("type", ""), layout["type_w"]) if layout["type_w"] else ""
        pubs = f"{topic.get('publishers', 0):>{layout['pub_w']}}"
        subs = f"{topic.get('subscribers', 0):>{layout['sub_w']}}"
        hz_text, _ = self._rate_text(topic)
        hz = f"{hz_text:>{layout['hz_w']}}"
        return name, type_s, pubs, subs, hz

    def _topic_positions(self, layout: dict) -> dict:
        inner = layout["inner"]
        name_w = layout["name_w"]
        type_w = layout["type_w"]
        pub_w = layout["pub_w"]
        sub_w = layout["sub_w"]
        hz_w = layout["hz_w"]
        x = 1
        pos = {"name": x, "inner": inner, "end": x + inner}
        x += name_w
        if type_w:
            x += 2
            pos["type"] = x
            x += type_w + 2
        else:
            pos["type"] = None
            x += 1
        pos["pub"] = x
        x += pub_w + (2 if type_w else 1)
        pos["sub"] = x
        x += sub_w + (2 if type_w else 1)
        pos["hz"] = x
        return pos

    def _draw_topics(self, snap: dict, top: int, bottom: int, w: int) -> None:
        topics = self._filtered_topics
        layout = self._topic_layout(w)
        pos = self._topic_positions(layout)
        head_attr = self.cp(C_KEY) | curses.A_BOLD

        if layout["type_w"]:
            header = (f"{'TOPIC':<{layout['name_w']}}  {'TYPE':<{layout['type_w']}}  "
                      f"{'PUB':>{layout['pub_w']}}  {'SUB':>{layout['sub_w']}}  "
                      f"{'HZ':>{layout['hz_w']}}")
        else:
            header = (f"{'TOPIC':<{layout['name_w']}} {'PUB':>{layout['pub_w']}} "
                      f"{'SUB':>{layout['sub_w']}} {'HZ':>{layout['hz_w']}}")
        self.put(2, 1, _fit(header, layout["inner"]), head_attr)

        avail = max(0, bottom - top)
        self._list_page = max(1, avail)
        if not topics:
            self.backend.set_visible_topics([])
            if not snap.get("node_ready"):
                msg = "Starting the ROS 2 looker node…"
            elif snap.get("error"):
                msg = "ROS graph unavailable — see the status line below."
            elif self.filter:
                msg = f"No topics match '{self.filter}'."
            else:
                msg = ("No ROS 2 topics discovered yet. Start the simulation or a "
                       "node, then wait for discovery.")
            self.put(top + 1, 1, _fit(msg, w - 2), self.cp(C_DIM))
            return

        idx = self._resolved_index("topics", topics)
        scroll = self.scroll["topics"]
        if idx < scroll:
            scroll = idx
        elif idx >= scroll + avail:
            scroll = idx - avail + 1
        scroll = max(0, min(scroll, max(0, len(topics) - avail)))
        self.scroll["topics"] = scroll

        selected_attr = curses.A_REVERSE | curses.A_BOLD
        for row in range(avail):
            i = scroll + row
            if i >= len(topics):
                break
            topic = topics[i]
            y = top + row
            name, type_s, pubs, subs, hz_text = self._topic_parts(layout, topic)
            if i == idx:
                if layout["type_w"]:
                    line = f"{name}  {type_s}  {pubs}  {subs}  {hz_text}"
                else:
                    line = f"{name} {pubs} {subs} {hz_text}"
                self.put(y, 1, _fit(line, layout["inner"]), selected_attr)
            else:
                self.put(y, pos["name"], name, self.cp(C_ACCENT) | curses.A_BOLD)
                if pos["type"] is not None:
                    self.put(y, pos["type"], type_s, self.cp(C_DIM))
                self.put(y, pos["pub"], pubs)
                self.put(y, pos["sub"], subs)
                _text, style = self._rate_text(topic)
                hz_attr = {
                    "live": self.cp(C_OK) | curses.A_BOLD,
                    "wait": self.cp(C_DIM),
                    "zero": self.cp(C_DIM),
                    "off": self.cp(C_DIM),
                    "err": self.cp(C_ERR) | curses.A_BOLD,
                }.get(style, 0)
                self.put(y, pos["hz"], hz_text, hz_attr)
            self._row_hits.append((y, "topics", i))

        visible_names = [topics[scroll + r]["name"] for r in range(avail)
                         if scroll + r < len(topics)]
        self.backend.set_visible_topics(visible_names)

    def _service_layout(self, w: int) -> dict:
        inner = max(10, w - 2)
        srv_w = 7 if inner >= 60 else 4
        if inner >= 54:
            type_w = min(34, max(14, int((inner - 4 - srv_w) * 0.36)))
            name_w = inner - 4 - srv_w - type_w
            if name_w < 12:
                type_w = max(0, type_w - (12 - name_w))
                name_w = inner - 4 - srv_w - type_w
            return {"inner": inner, "type_w": type_w, "name_w": name_w, "srv_w": srv_w}
        name_w = max(8, inner - 1 - srv_w)
        return {"inner": inner, "type_w": 0, "name_w": name_w, "srv_w": srv_w}

    def _draw_services(self, snap: dict, top: int, bottom: int, w: int) -> None:
        self.backend.set_visible_topics([])
        services = self._filtered_services
        layout = self._service_layout(w)
        head_attr = self.cp(C_KEY) | curses.A_BOLD
        srv_label = "SERVERS" if layout["srv_w"] == 7 else "SRV"

        if layout["type_w"]:
            header = (f"{'SERVICE':<{layout['name_w']}}  {'TYPE':<{layout['type_w']}}  "
                      f"{srv_label:>{layout['srv_w']}}")
        else:
            header = f"{'SERVICE':<{layout['name_w']}} {srv_label:>{layout['srv_w']}}"
        self.put(2, 1, _fit(header, layout["inner"]), head_attr)

        x = 1
        pos = {"inner": layout["inner"]}
        pos["name"] = x
        x += layout["name_w"]
        if layout["type_w"]:
            x += 2
            pos["type"] = x
            x += layout["type_w"] + 2
        else:
            pos["type"] = None
            x += 1
        pos["srv"] = x

        avail = max(0, bottom - top)
        self._list_page = max(1, avail)
        if not services:
            if not snap.get("node_ready"):
                msg = "Starting the ROS 2 looker node…"
            elif snap.get("error"):
                msg = "ROS graph unavailable — see the status line below."
            elif self.filter:
                msg = f"No services match '{self.filter}'."
            else:
                msg = ("No ROS 2 services discovered yet. Start the bridge or a "
                       "node, then wait for discovery.")
            self.put(top + 1, 1, _fit(msg, w - 2), self.cp(C_DIM))
            return

        idx = self._resolved_index("services", services)
        scroll = self.scroll["services"]
        if idx < scroll:
            scroll = idx
        elif idx >= scroll + avail:
            scroll = idx - avail + 1
        scroll = max(0, min(scroll, max(0, len(services) - avail)))
        self.scroll["services"] = scroll

        selected_attr = curses.A_REVERSE | curses.A_BOLD
        for row in range(avail):
            i = scroll + row
            if i >= len(services):
                break
            svc = services[i]
            y = top + row
            name = _fit(svc["name"], layout["name_w"])
            type_s = _fit(svc.get("type", ""), layout["type_w"]) if layout["type_w"] else ""
            servers = f"{svc.get('servers', 0):>{layout['srv_w']}}"
            if i == idx:
                line = (f"{name}  {type_s}  {servers}" if layout["type_w"]
                        else f"{name} {servers}")
                self.put(y, 1, _fit(line, layout["inner"]), selected_attr)
            else:
                self.put(y, pos["name"], name, self.cp(C_ACCENT) | curses.A_BOLD)
                if pos["type"] is not None:
                    self.put(y, pos["type"], type_s, self.cp(C_DIM))
                self.put(y, pos["srv"], servers)
            self._row_hits.append((y, "services", i))

    def _draw_list(self, h: int, w: int) -> None:
        snap = self.snapshot
        topics, services = self._filtered(snap)
        self._filtered_topics, self._filtered_services = topics, services

        age = max(0.0, time.monotonic() - snap.get("updated", 0.0)) if snap.get("updated") else 0.0
        right = (f" {len(snap.get('topics', []))} topics · {len(snap.get('services', []))} services"
                 + (f" · {age:.1f}s" if snap.get("updated") else "") + " ")
        self._draw_title(h, w, "ROS 2 Looker", right)
        self._draw_tabs(w, topics, services)

        top, bottom = 3, max(3, h - 2)
        if self.tab == "topics":
            self._draw_topics(snap, top, bottom, w)
        else:
            self._draw_services(snap, top, bottom, w)

        if self.tab == "topics":
            total = len(snap.get("topics", []))
            shown = (f"{len(topics)} of {total} topics" if self.filter
                     else f"{total} topics")
            fallback = (f"{shown} · {len(snap.get('services', []))} services · "
                        "Hz is measured for visible rows; open a heavy topic to sample it")
            footer = ("↑↓ move  Enter/click open messages  Tab switch  / search  "
                      "r refresh  ? help  q quit")
        else:
            total = len(snap.get("services", []))
            shown = (f"{len(services)} of {total} services" if self.filter
                     else f"{total} services")
            fallback = f"{shown} · Enter or click a service to fill in a request and call it"
            footer = ("↑↓ move  Enter/click call service  Tab switch  / search  "
                      "r refresh  ? help  q quit")
        self._draw_status(h, w, fallback)
        self._draw_footer(h, w, footer)

    # ── drawing: topic message viewer ────────────────────────────────────────

    def _draw_detail(self, h: int, w: int) -> None:
        self.backend.set_visible_topics([])
        snap = self.snapshot
        topic_name = self.detail_topic or ""
        meta, msgs, _seq = self.backend.inspector_state()
        topic = next((t for t in snap.get("topics", []) if t["name"] == topic_name), None)

        self._draw_title(h, w, f"ROS 2 Looker › {topic_name}",
                         " Esc back ")
        type_str = meta.get("type") or (topic.get("type", "") if topic else "")
        pubs = topic.get("publishers", "-") if topic else "-"
        subs = topic.get("subscribers", "-") if topic else "-"
        if topic:
            hz_text, _ = self._rate_text(topic)
        else:
            hz_text = "-"
        state = meta.get("state", "waiting")
        flags = []
        if meta.get("paused"):
            flags.append("PAUSED")
        if self.detail_offset == 0:
            flags.append("following")
        else:
            flags.append(f"scrolled -{self.detail_offset} lines")
        info = (f"type: {type_str or '?'}   pub: {pubs}   sub: {subs}   "
                f"Hz: {hz_text}   [{state}; {', '.join(flags)}]")
        self.put(1, 1, _fit(info, w - 2), self.cp(C_DIM))

        head_attr = self.cp(C_KEY) | curses.A_BOLD
        mode = "PAUSED" if meta.get("paused") else "LIVE"
        self.put(2, 1, _fit(f"── messages  [{mode}]  ({len(msgs)} buffered; newest last) "
                            + "─" * max(0, w), w - 2), head_attr)

        lines: list[str] = []
        separators: list[bool] = []
        for m in msgs:
            stamp = time.localtime(m.get("time", 0))
            millis = int((m.get("time", 0.0) % 1.0) * 1000)
            lines.append(f"--- #{m.get('seq', 0)}  {time.strftime('%H:%M:%S', stamp)}.{millis:03d} ---")
            separators.append(True)
            for line in m.get("lines", []):
                lines.append(line)
                separators.append(False)

        top, bottom = 3, max(3, h - 2)
        avail = max(1, bottom - top)
        self.detail_page = avail
        if not lines:
            if state == "error":
                msg = f"Error: {meta.get('error', 'could not subscribe')}"
            elif state == "waiting":
                msg = meta.get("error") or "Waiting for the topic to appear…"
            elif meta.get("paused"):
                msg = "Paused — press p to resume."
            else:
                msg = f"Waiting for messages on {topic_name}…"
            self.put(top + 1, 1, _fit(msg, w - 2), self.cp(C_DIM))
            self.detail_max_offset = 0
            self.detail_offset = 0
        else:
            max_offset = max(0, len(lines) - avail)
            self.detail_max_offset = max_offset
            self.detail_offset = max(0, min(self.detail_offset, max_offset))
            end = len(lines) - self.detail_offset
            start = max(0, end - avail)
            for row, i in enumerate(range(start, end)):
                attr = self.cp(C_DIM) if separators[i] else 0
                self.put(top + row, 1, lines[i], attr)
            if self.detail_offset > 0 and max_offset > 0:
                pos = f" {start + 1}-{end} of {len(lines)} lines "
                self.put(bottom - 1, max(1, w - len(pos) - 1), pos,
                         self.cp(C_WARN) | curses.A_BOLD)

        if state == "error" or meta.get("error"):
            fallback = meta.get("error", "")
        elif self.detail_offset == 0:
            fallback = "following live messages · p pause · c clear · Esc back"
        else:
            fallback = "scrolled up — End follows live again · Esc back"
        self._draw_status(h, w, fallback)
        self._draw_footer(h, w, "↑↓/PgUp/PgDn scroll  Home/End  p pause  c clear  "
                                "Esc/q back  ? help")

    # ── drawing: overlays ────────────────────────────────────────────────────

    def _box(self, top: int, left: int, height: int, width: int) -> None:
        attr = self.cp(C_TITLE)
        for i in range(height):
            self.put(top + i, left, " " * width, attr)

    def _draw_help(self, h: int, w: int) -> None:
        lines = [
            "ROS 2 Looker — keys",
            "",
            "  Up/Down, j/k, PgUp/PgDn, Home/End   move selection / scroll text",
            "  Enter, click, Right                 open topic messages / call service",
            "  Tab, 1, 2                           switch Topics / Services",
            "  /                                   search topics and services",
            "  Esc                                 clear search / go back",
            "  r                                   refresh the ROS graph now",
            "  p, c (message viewer)               pause / resume, clear messages",
            "  ?                                   this help",
            "  q                                   quit (q in message viewer goes back)",
            "",
            "  Mouse: click a tab, topic, or service row; wheel scrolls.",
            "  Hz is sampled live for visible rows (plus the opened topic).",
            "  Heavy image / point-cloud topics are only subscribed when opened.",
        ]
        box_w = min(w - 4, max(44, min(86, max(len(x) for x in lines) + 6)))
        box_h = min(h - 2, len(lines) + 4)
        top = max(0, (h - box_h) // 2)
        left = max(0, (w - box_w) // 2)
        attr = self.cp(C_TITLE)
        self._box(top, left, box_h, box_w)
        for i, line in enumerate(lines):
            if top + 2 + i >= top + box_h - 1:
                break
            self.put(top + 2 + i, left + 3, _fit(line, box_w - 6),
                     attr | (curses.A_BOLD if i == 0 else 0))
        self.put(top + box_h - 2, left + 3,
                 _fit("press any key to close", box_w - 6), attr | curses.A_DIM)

    def _draw_service_dialog(self, h: int, w: int) -> None:
        dlg = self.svc
        if dlg is None:
            return
        box_w = max(36, min(w - 4, 94))
        if dlg["state"] == "edit":
            box_h = max(12, min(h - 4, 14))
        elif dlg["state"] == "calling":
            box_h = max(12, min(h - 4, 14))
        else:
            box_h = max(14, min(h - 4, 19))
        top = max(0, (h - box_h) // 2)
        left = max(0, (w - box_w) // 2)
        inner_w = max(10, box_w - 4)
        x = left + 2
        base = self.cp(C_TITLE)
        bold = base | curses.A_BOLD
        field_attr = self.cp(C_FIELD)
        self._box(top, left, box_h, box_w)

        def row(y: int, text: str, attr: int = base) -> None:
            self.put(y, x, _fit(text, inner_w), attr)

        row(top + 1, "Call service", bold)
        row(top + 2, f"Service: {dlg['name']}")
        row(top + 3, f"Type:    {dlg['type']}")
        row(top + 4, "─" * inner_w, base | curses.A_DIM)

        controls_y = top + box_h - 2
        state = dlg["state"]
        if state == "edit":
            field_y = controls_y - 2
            label_y = field_y - 1
            y = top + 5
            help_lines = [
                "Enter a YAML request. Leave empty to call with defaults.",
                "Single-field services also accept a bare value (e.g. hello).",
            ]
            for line in help_lines:
                if y >= label_y - 1:
                    break
                for wrapped in _wrap(line, inner_w):
                    if y >= label_y - 1:
                        break
                    row(y, wrapped)
                    y += 1
            template = dlg.get("template") or "(could not import this service type)"
            if y < label_y:
                for wrapped in _wrap("Template: " + template, inner_w):
                    if y >= label_y:
                        break
                    row(y, wrapped, base | curses.A_DIM)
                    y += 1
            row(label_y, "Request (YAML)", bold)
            prefix = "> "
            room = max(1, inner_w - len(prefix))
            text = dlg["input"]
            shown = text[-room:] if len(text) > room else text
            self.put(field_y, x, _fit(prefix + shown, inner_w), field_attr)
            self._cursor = (field_y, min(left + box_w - 2, x + len(prefix) + len(shown)))
            row(controls_y, "[Enter] call   [Esc] cancel   [Ctrl+U] clear")
            return

        if state == "calling":
            spinner = "|/-\\"[int(time.monotonic() * 8) % 4]
            elapsed = max(0.0, time.monotonic() - dlg.get("started", time.monotonic()))
            row(top + 5, f"{spinner} Calling {dlg['name']} …", bold)
            row(top + 6, f"Waiting for response · {elapsed:.1f}s")
            y = top + 8
            note = ("Press Esc to hide this dialog; the call continues and its result "
                    "is reported in the status line.")
            for wrapped in _wrap(note, inner_w):
                if y >= controls_y - 1:
                    break
                row(y, wrapped, base | curses.A_DIM)
                y += 1
            row(controls_y, "[Esc] hide dialog")
            return

        # done / error
        ok = state == "done"
        if ok:
            summary = f"[OK] response received in {dlg.get('elapsed_ms', 0.0):.1f} ms"
            content: list[str] = []
            for line in dlg.get("lines", []):
                content.extend(_wrap(line, inner_w))
            if not content:
                content = ["(empty response)"]
        else:
            summary = "[ERROR] service call failed"
            content = _wrap(dlg.get("error") or "service call failed", inner_w)
        row(top + 5, summary, bold)
        self._svc_visual = content
        body_top = top + 7
        body_rows = max(1, controls_y - body_top)
        self._svc_result_page = body_rows
        scroll = max(0, min(dlg.get("scroll", 0), max(0, len(content) - body_rows)))
        dlg["scroll"] = scroll
        for i in range(body_rows):
            j = scroll + i
            if j >= len(content):
                break
            row(body_top + i, content[j])
        if len(content) > body_rows:
            pos = f" lines {scroll + 1}-{min(len(content), scroll + body_rows)} of {len(content)} "
            self.put(controls_y - 1, max(left + 2, left + box_w - len(pos) - 2),
                     pos, base | curses.A_BOLD)
        controls = ("[Esc/Enter] close   Up/Down PgUp/PgDn scroll"
                    if len(content) > body_rows else "[Esc/Enter] close")
        row(controls_y, controls)

    # ── frame composition ────────────────────────────────────────────────────

    def draw(self) -> None:
        self._cursor = None
        self._row_hits = []
        self._tab_hits = []
        try:
            h, w = self.scr.getmaxyx()
        except curses.error:
            return
        self.scr.erase()
        if h < 18 or w < 48:
            self.put(0, 0, _fit("ROS 2 Looker: terminal too small (need 48x18)", max(1, w - 1)), 0)
            self.scr.noutrefresh()
            curses.doupdate()
            return

        if self.view == "detail":
            self._draw_detail(h, w)
        else:
            self._draw_list(h, w)

        if self.svc is not None:
            self._draw_service_dialog(h, w)
        if self.help:
            self._draw_help(h, w)

        try:
            if self._cursor:
                cy, cx = self._cursor
                cy = max(0, min(h - 1, cy))
                cx = max(0, min(w - 1, cx))
                curses.curs_set(1)
                self.scr.move(cy, cx)
            else:
                curses.curs_set(0)
        except curses.error:
            pass
        self.scr.noutrefresh()
        curses.doupdate()


def run(backend: RosLooker) -> int:
    return curses.wrapper(lambda scr: LookerTUI(scr, backend).run())
