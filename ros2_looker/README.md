# ros2_looker

A small live ROS 2 topic and service browser for the terminal, built with
`rclpy` and `curses`. It is a normal part of walker's operator surface:

```bash
./walker topics          # alias: ./walker looker
```

`./walker topics` starts the container and walkerd if needed, then opens the
looker in the current terminal. It leaves the stack running when you quit.

In the walker dashboard the looker is a supervised unit alongside RViz:
press `l` to start/stop it, and it opens in its own terminal window. Closing
that window detaches from the running looker; it does not stop the unit.

Inside a sourced ROS 2 environment it can also be run directly:

```bash
python3 -m ros2_looker
```

## What it shows

- **Topics** — every topic in the ROS graph with its type, publisher count,
  subscriber count and a live frequency estimate. Frequencies are sampled for
  the rows currently on screen, so scrolling a topic into view starts its
  measurement. Heavy sensor types (`Image`, `CompressedImage`, `PointCloud2`,
  …) are deliberately **not** auto-subscribed because a subscription would wake
  lazy camera streams in `ros_gz_bridge`; open one to subscribe, read its
  messages and see its frequency.
- **Services** — every service with its type and server count. Selecting one
  opens a request dialog; enter YAML (or a bare value for a single-field
  request), press Enter, and the formatted response appears in the dialog.
- **Search** — `/` filters both tabs at once by name or type. Space-separated
  words must all match.
- **Live message viewer** — Enter or a mouse click on a topic row opens a live
  stream of formatted messages. Large arrays, numpy buffers and byte strings
  are summarised rather than dumped.

## Keys and mouse

| key | action |
|---|---|
| `↑` `↓`, `j` `k`, `PgUp` `PgDn`, `Home` `End` | move / scroll |
| `Enter`, `→`, click a row | open messages for a topic / call a service |
| `Tab`, `1`, `2` | switch Topics / Services |
| `/` | search (Enter applies, Esc clears) |
| `Esc` | clear search, go back from a viewer, cancel a dialog |
| `r` | refresh the ROS graph immediately |
| `p` / `c` | in the message viewer: pause/resume and clear messages |
| `?` | keys help |
| `q` | quit (inside the message viewer `q` goes back) |

The mouse wheel scrolls lists and message text. Clicking a topic row opens its
message viewer; clicking a service row opens its call dialog; clicking a tab
label switches tabs.

## Design notes

- One long-lived `rclpy` node runs on its own thread. The curses thread never
  calls rclpy; it reads snapshots and sends requests to that thread.
- Subscriptions use BEST_EFFORT QoS so they match both PX4's best-effort
  topics and reliable topics. This is the same reason `walkerd` avoids
  `ros2 topic hz`: the CLI's reliable subscription reports silence on PX4
  topics.
- Publisher/subscriber counts shown exclude this node's own measurement
  subscriptions (and its own `/parameter_events` publisher / type-description
  service), so the observer does not appear in the numbers it reports.
- Service calls are asynchronous. The dialog stays responsive while waiting;
  Esc hides it and the result is reported in the status line.

## Files

| file | role |
|---|---|
| `__main__.py` | argument parsing and entry point |
| `backend.py` | ROS graph, rate probes, inspector subscription, service calls |
| `formatting.py` | message formatting and service request parsing |
| `tui.py` | curses layout, keys, mouse and dialogs |
| `tests/` | unit tests for formatting/parsing (run inside the container) |
