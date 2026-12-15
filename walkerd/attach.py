#!/usr/bin/env python3
"""
walker-attach — give this terminal a unit's console.

    walker-attach sim          PX4's pxh prompt, live
    walker-attach project      the running mission's output
    walker-attach bridge --read-only

WHAT ATTACHING IS AND IS NOT
============================
Attaching is a VIEW. The unit belongs to walkerd, which started it and will
stop it; closing this window detaches and leaves the unit running. That is the
property that makes per-unit terminals safe to open and close freely, and it is
why walker can offer one for any unit at any time.

Keystrokes go to the unit's pty, so `walker-attach sim` is a real PX4 console:
`commander status`, `param show MPC_THR_HOVER`, `listener sensor_combined` all
work, exactly as if you had started PX4 by hand. --read-only withholds that for
a unit you only want to watch.

FULL-SCREEN UNITS
=================
Most units speak lines. The ROS 2 looker is a curses application and speaks
terminal control sequences instead, so walkerd keeps its pty stream raw
(`raw_output` units) and this viewer forwards the bytes unchanged in both
directions. It replays walkerd's raw history on attach, filters duplicate
sequence numbers, and restores the alternate screen on detach so closing the
window never leaves the underlying shell mangled.

Ctrl-\\ detaches. Ctrl-C is FORWARDED to the unit rather than killing this
viewer, because in a console that is what it means -- and a mission is meant to
be interruptible from its own terminal.
"""

from __future__ import annotations

import argparse
import base64
import json
import os
import select
import signal
import socket
import sys
import termios
import tty

SOCKET = os.environ.get("WALKERD_SOCKET", "/run/walker/walkerd.sock")
DETACH_KEY = b"\x1c"          # Ctrl-\
ENTER_ALT = b"\x1b[?1049h"
LEAVE_ALT = b"\x1b[?1049l"


def _send(sock: socket.socket, obj: dict) -> bool:
    try:
        sock.sendall((json.dumps(obj) + "\n").encode())
        return True
    except OSError:
        return False


def _emit_text(text: str) -> None:
    try:
        sys.stdout.write(text)
        sys.stdout.flush()
    except OSError:
        pass


def _emit_bytes(data: bytes) -> None:
    try:
        sys.stdout.flush()
        sys.stdout.buffer.write(data)
        sys.stdout.buffer.flush()
    except OSError:
        pass


def main() -> int:
    ap = argparse.ArgumentParser(prog="walker-attach")
    ap.add_argument("unit")
    ap.add_argument("--read-only", action="store_true",
                    help="watch without being able to type into the unit")
    ap.add_argument("--replay", type=int, default=200,
                    help="lines of history to show first (0 for none)")
    a = ap.parse_args()

    try:
        sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        sock.connect(SOCKET)
    except OSError as e:
        print(f"walker-attach: walkerd is not answering on {SOCKET} ({e}).\n"
              f"  It is started with `walker up` from the host.", file=sys.stderr)
        return 69

    # Handshake before changing terminal modes. The server answers requests on
    # one connection in order, while broadcasts may interleave; anything that
    # is not a reply is kept and replayed after the mode is known.
    if a.replay > 0:
        _send(sock, {"id": 1, "op": "logs", "unit": a.unit, "lines": a.replay})
    _send(sock, {"id": 2, "op": "attach", "unit": a.unit})

    # Tell the unit how big this window is, so anything that draws (PX4's
    # prompt, a curses tool) wraps correctly.
    try:
        cols, rows = os.get_terminal_size()
        _send(sock, {"id": 3, "op": "resize", "unit": a.unit,
                     "rows": rows, "cols": cols})
    except OSError:
        pass

    replies: dict[int, dict] = {}
    buffered: list[dict] = []
    buf = b""
    need = {2} | ({1} if a.replay > 0 else set())
    try:
        while not need.issubset(replies):
            chunk = sock.recv(65536)
            if not chunk:
                print("walker-attach: walkerd closed the connection", file=sys.stderr)
                return 69
            buf += chunk
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                if not line.strip():
                    continue
                try:
                    msg = json.loads(line)
                except ValueError:
                    continue
                rid = msg.get("id")
                if rid in (1, 2, 3):
                    replies[rid] = msg
                elif "ev" in msg:
                    buffered.append(msg)
    except OSError as e:
        print(f"walker-attach: connection failed ({e})", file=sys.stderr)
        return 69

    attach_reply = replies.get(2, {})
    logs_reply = replies.get(1, {})
    if not attach_reply.get("ok"):
        reason = attach_reply.get("reason") or "cannot attach"
        print(f"walker-attach: {reason}", file=sys.stderr)
        try:
            sock.close()
        except OSError:
            pass
        return 69

    logs_raw = bool(logs_reply.get("raw"))
    raw_mode = bool(attach_reply.get("raw_output") or logs_raw)
    last_state = attach_reply.get("state", "")
    is_live = last_state in ("running", "starting")
    raw_seq_seen = 0
    alt_active = False
    alt_tail = b""

    def track_alt(chunk: bytes) -> None:
        nonlocal alt_active, alt_tail
        data = alt_tail + chunk
        # Whichever alternate-screen switch occurs LAST in the stream wins.
        enter = data.rfind(ENTER_ALT)
        leave = data.rfind(LEAVE_ALT)
        if enter != -1 or leave != -1:
            alt_active = enter > leave
        alt_tail = data[-len(ENTER_ALT):]

    def emit_unit_bytes(chunk: bytes) -> None:
        track_alt(chunk)
        _emit_bytes(chunk)

    interactive = sys.stdin.isatty() and not a.read_only
    old_term = None
    if interactive:
        old_term = termios.tcgetattr(sys.stdin)
        # Raw mode: every keystroke goes straight through, so the unit's own
        # line editing and control characters behave as they would natively.
        tty.setraw(sys.stdin.fileno())

    banner = (f"\r\n-- attached to '{a.unit}'. Ctrl-\\ detaches"
              f"{'' if interactive else ' (read-only)'}. "
              f"Closing this window leaves the unit running. --\r\n")

    if raw_mode:
        if not is_live:
            _emit_text(f"\r\n-- {a.unit} is {last_state}; "
                       f"full-screen unit is not running --\r\n")
        elif logs_raw and a.replay > 0:
            try:
                history = base64.b64decode(logs_reply.get("data", ""))
            except (ValueError, TypeError):
                history = b""
            raw_seq_seen = int(logs_reply.get("seq", 0))
            if history:
                emit_unit_bytes(history)
    else:
        _emit_text(banner)
        if logs_reply.get("ok") and logs_reply.get("lines"):
            for line in logs_reply["lines"]:
                _emit_text(line + "\r\n")

    def handle_event(msg: dict) -> None:
        nonlocal raw_seq_seen, last_state, is_live
        kind = msg.get("ev")
        if kind == "pty" and msg.get("unit") == a.unit:
            if not raw_mode:
                return
            try:
                seq = int(msg.get("seq", 0))
            except (TypeError, ValueError):
                seq = 0
            if seq <= raw_seq_seen:
                return
            raw_seq_seen = seq
            try:
                data = base64.b64decode(msg.get("data", ""))
            except (ValueError, TypeError):
                return
            emit_unit_bytes(data)
            return
        if kind == "output" and msg.get("unit") == a.unit:
            if raw_mode:
                return
            _emit_text(msg.get("line", "") + "\r\n")
            return
        if kind == "unit" and msg.get("name") == a.unit:
            new_state = msg.get("state")
            # walkerd republishes every unit once a second for CPU/memory
            # figures. Only a real state transition is worth a line -- printing
            # each snapshot would bury a console and corrupt a full-screen app.
            if new_state == last_state:
                return
            if raw_mode and new_state == "starting":
                # Raw sequence numbers restart with each run of the unit.
                raw_seq_seen = 0
            was_live = is_live
            last_state = new_state or ""
            is_live = last_state in ("running", "starting")
            if raw_mode and was_live and not is_live and alt_active:
                # A killed full-screen unit never sends its own leave-alt
                # sequence; do it for it so the terminal is usable again.
                emit_unit_bytes(b"\x1b[0m" + LEAVE_ALT + b"\x1b[?25h")
            if not raw_mode or new_state in ("stopped", "failed"):
                _emit_text(
                    f"\r\n-- {a.unit} is now {new_state}"
                    f"{': ' + msg['detail'] if msg.get('detail') else ''} --\r\n")

    for msg in buffered:
        handle_event(msg)
    buffered.clear()

    def on_winch(_sig, _frm):
        try:
            cols, rows = os.get_terminal_size()
            _send(sock, {"id": 4, "op": "resize", "unit": a.unit,
                         "rows": rows, "cols": cols})
        except OSError:
            pass

    if interactive:
        signal.signal(signal.SIGWINCH, on_winch)

    try:
        while True:
            watch = [sock] + ([sys.stdin] if interactive else [])
            ready, _, _ = select.select(watch, [], [], 0.5)

            if sys.stdin in ready:
                data = os.read(sys.stdin.fileno(), 4096)
                if not data:
                    break
                if DETACH_KEY in data:
                    break
                _send(sock, {"id": 5, "op": "input", "unit": a.unit,
                             "data": data.decode("utf-8", "replace")})

            if sock in ready:
                chunk = sock.recv(65536)
                if not chunk:
                    if raw_mode and alt_active:
                        _emit_bytes(b"\x1b[0m" + LEAVE_ALT + b"\x1b[?25h")
                        alt_active = False
                    _emit_text("\r\n-- walkerd closed the connection --\r\n")
                    break
                buf += chunk
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    if not line.strip():
                        continue
                    try:
                        msg = json.loads(line)
                    except ValueError:
                        continue
                    rid = msg.get("id")
                    if rid == 1:
                        logs_reply = msg
                    elif rid in (2, 3, 4, 5):
                        continue
                    elif "ev" in msg:
                        handle_event(msg)
    except (OSError, KeyboardInterrupt):
        pass
    finally:
        if raw_mode and alt_active:
            _emit_bytes(b"\x1b[0m" + LEAVE_ALT + b"\x1b[0m\x1b[?25h")
        elif raw_mode:
            _emit_bytes(b"\x1b[0m\x1b[?25h")
        if old_term is not None:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_term)
        try:
            sock.close()
        except OSError:
            pass
        if raw_mode:
            if is_live:
                _emit_text("\r\n-- detached; the unit is still running --\r\n")
            else:
                _emit_text(f"\r\n-- detached; {a.unit} is {last_state} --\r\n")
        else:
            _emit_text("\r\n-- detached; the unit is still running --\r\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
