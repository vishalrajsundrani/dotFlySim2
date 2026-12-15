"""Entry point: ``python3 -m ros2_looker`` (or ``./walker topics``)."""

from __future__ import annotations

import argparse
import sys


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="ros2_looker",
        description="Live ROS 2 topic and service browser for the terminal.",
    )
    parser.add_argument("--version", action="store_true", help="print version and exit")
    args = parser.parse_args(argv)

    if args.version:
        from . import __version__
        print(f"ros2_looker {__version__}")
        return 0

    try:
        from .backend import RosLooker
        from .tui import run
    except Exception as e:                       # e.g. rclpy missing on the host
        print(f"ros2_looker: could not import its ROS 2 dependencies: {e}\n"
              "  Run it through walker inside the container:  ./walker topics",
              file=sys.stderr)
        return 1

    backend = RosLooker()
    backend.start()
    try:
        return run(backend)
    except KeyboardInterrupt:
        return 130
    except Exception as e:
        print(f"ros2_looker: {type(e).__name__}: {e}", file=sys.stderr)
        return 1
    finally:
        backend.close()


if __name__ == "__main__":
    if __package__ in (None, ""):
        # Allows `python3 /path/to/ros2_looker/__main__.py` as well as -m.
        import pathlib
        sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))
        from ros2_looker.__main__ import main as _main
        raise SystemExit(_main())
    raise SystemExit(main())
