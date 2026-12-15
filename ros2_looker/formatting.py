"""Turning ROS messages into readable terminal text, and service input into requests.

This module deliberately does not import rclpy at module import time: the
formatting rules are plain Python over ROS message instances and can be tested
without a ROS graph.  The only ROS runtime dependency is rosidl_runtime_py,
imported lazily where a service type has to be inspected.

A full ``message_to_yaml`` dump is not used for the live viewer because camera
frames are megabytes of uint8 data.  Every sequence / byte buffer is therefore
summarised after a small preview; the message's structure and scalar fields
remain visible.
"""

from __future__ import annotations

import array
import math
from typing import Any

MAX_SEQUENCE_PREVIEW = 8
MAX_STRING_PREVIEW = 180
MAX_MESSAGE_LINES = 160


def _is_message(value: Any) -> bool:
    return (
        value is not None
        and not isinstance(value, type)
        and callable(getattr(value, "get_fields_and_field_types", None))
    )


def _is_numpy(value: Any) -> bool:
    return (
        value is not None
        and hasattr(value, "dtype")
        and hasattr(value, "shape")
        and hasattr(value, "size")
        and hasattr(value, "ravel")
    )


def _fmt_float(value: float) -> str:
    if math.isnan(value):
        return "nan"
    if math.isinf(value):
        return "inf" if value > 0 else "-inf"
    return f"{value:.7g}"


def _fmt_string(value: str, limit: int = MAX_STRING_PREVIEW) -> str:
    if len(value) <= limit:
        return repr(value)
    return f"{value[:limit]!r} ... (+{len(value) - limit} chars)"


def _fmt_u8_preview(values, total: int) -> str:
    shown = " ".join(f"{int(v) & 0xff:02x}" for v in values)
    return f"<{total} bytes: {shown}{' ...' if total > len(values) else ''}>"


def _fmt_number_list(values: list, total: int) -> str:
    shown = ", ".join(_fmt_scalar(v) for v in values)
    more = f", ... (+{total - len(values)} more)" if total > len(values) else ""
    return f"[{shown}{more}]"


def _fmt_scalar(value: Any) -> str:
    if value is None:
        return "null"
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, int):
        return str(value)
    if isinstance(value, float):
        return _fmt_float(value)
    if isinstance(value, str):
        return _fmt_string(value)
    if isinstance(value, (bytes, bytearray, memoryview)):
        total = len(value)
        shown = list(value[:MAX_SEQUENCE_PREVIEW])
        return _fmt_u8_preview(shown, total)
    return _fmt_string(str(value), 80)


def compact_value(value: Any, depth: int = 0, max_items: int = MAX_SEQUENCE_PREVIEW) -> str:
    """One-line summary of any ROS field value, safe for large arrays."""
    if depth > 5:
        return "..."

    if _is_numpy(value):
        if value.ndim == 0:
            return _fmt_scalar(value.item())
        # A flat view plus a tiny slice avoids copying a multi-megabyte image
        # just to print eight bytes of it.
        flat = value.ravel()
        preview = flat[:max_items].tolist()
        if value.dtype.kind == "u" and value.dtype.itemsize == 1:
            return f"<array shape={value.shape} dtype={value.dtype}, " + _fmt_u8_preview(
                preview, int(value.size))[1:-1] + ">"
        return f"<array shape={value.shape} dtype={value.dtype}: {_fmt_number_list(preview, int(value.size))}>"

    if isinstance(value, array.array):
        total = len(value)
        first = list(value[:max_items])
        if value.typecode in ("B", "b"):
            return _fmt_u8_preview([int(v) & 0xff for v in first], total)
        return _fmt_number_list(first, total)

    if isinstance(value, (bytes, bytearray, memoryview)):
        return _fmt_u8_preview(list(value[:max_items]), len(value))

    if isinstance(value, str):
        return _fmt_string(value)

    if isinstance(value, (bool, int, float)) or value is None:
        return _fmt_scalar(value)

    if isinstance(value, (list, tuple)):
        total = len(value)
        if total == 0:
            return "[]"
        preview = [compact_value(v, depth + 1, max(2, max_items // 2))
                   for v in value[:max_items]]
        more = f", ... (+{total - len(preview)} more)" if total > len(preview) else ""
        return "[" + ", ".join(preview) + more + "]"

    if _is_message(value):
        fields = value.get_fields_and_field_types()
        if not fields:
            return "{}"
        parts = []
        names = list(fields.keys())
        for name in names[:6]:
            parts.append(f"{name}: {compact_value(getattr(value, name, None), depth + 1, 4)}")
        if len(names) > 6:
            parts.append(f"... (+{len(names) - 6} fields)")
        return "{" + ", ".join(parts) + "}"

    return _fmt_string(str(value), 80)


def format_message(msg: Any, max_lines: int = MAX_MESSAGE_LINES) -> list[str]:
    """Format a ROS message as indented ``field: value`` lines.

    Top-level fields and nested messages (for example ``header.stamp``) get
    their own lines.  Lists, byte arrays and numpy buffers stay on one line
    with a short preview, which is what makes image-bearing messages usable.
    """
    lines: list[str] = []

    def walk(obj: Any, indent: int, depth: int) -> None:
        fields = obj.get_fields_and_field_types()
        if not fields:
            lines.append("  " * indent + "{}")
            return
        for name in fields:
            value = getattr(obj, name, None)
            prefix = "  " * indent + f"{name}:"
            if _is_message(value):
                subfields = value.get_fields_and_field_types()
                if not subfields:
                    lines.append(prefix + " {}")
                elif depth >= 6:
                    lines.append(prefix + " " + compact_value(value))
                else:
                    lines.append(prefix)
                    walk(value, indent + 1, depth + 1)
            else:
                lines.append(prefix + " " + compact_value(value))
            if len(lines) > max_lines + 20:
                # Do not let a pathological message consume the terminal.
                break

    if _is_message(msg):
        walk(msg, 0, 0)
    else:
        lines.append(compact_value(msg))

    if not lines:
        return ["(empty message)"]
    if len(lines) > max_lines:
        lines = lines[:max_lines]
        lines[-1] = f"... (truncated at {max_lines} lines)"
    return lines


# ── services ─────────────────────────────────────────────────────────────────


def _to_plain(value: Any) -> Any:
    """Convert a ROS message to plain Python for a YAML request template."""
    if _is_numpy(value):
        if value.ndim == 0:
            return value.item()
        # Request defaults are normally empty or small fixed arrays.  Keep the
        # template bounded even if a service type declares a huge fixed array.
        flat = value.ravel()
        return [_to_plain(v) for v in flat[:32].tolist()]
    if isinstance(value, array.array):
        return list(value)
    if isinstance(value, (bytes, bytearray, memoryview)):
        return list(value)
    if _is_message(value):
        # Plain dict (Python 3.7+ keeps insertion order) — PyYAML's safe_dump
        # knows dict but not OrderedDict.
        return {
            name: _to_plain(getattr(value, name, None))
            for name in value.get_fields_and_field_types()
        }
    if isinstance(value, (list, tuple)):
        return [_to_plain(v) for v in value]
    if isinstance(value, dict):
        return {k: _to_plain(v) for k, v in value.items()}
    return value


def default_request_template(srv_cls: Any) -> str:
    """One-line YAML example showing every request field of a service type."""
    import yaml

    request = srv_cls.Request()
    plain = _to_plain(request)
    text = yaml.safe_dump(plain, sort_keys=False, default_flow_style=True,
                          width=100000, allow_unicode=True).strip()
    if text.endswith("\n..."):
        text = text[:-4].rstrip()
    return text or "{}"


def parse_service_request(request: Any, raw: str) -> Any:
    """Fill ``request`` from one line of YAML (or a bare single-field value).

    Mirrors ``ros2 service call``'s YAML argument while being forgiving for
    the common one-field case: ``hello`` on a service whose request is just
    ``string data`` means ``{data: hello}``.  Raises ValueError with a message
    suitable for showing in the dialog.
    """
    import yaml
    from rosidl_runtime_py.set_message import set_message_fields

    raw = raw.strip()
    if not raw:
        return request                      # all fields keep their defaults

    fields = list(request.get_fields_and_field_types().keys())
    parse_error: Exception | None = None
    try:
        data = yaml.safe_load(raw)
    except yaml.YAMLError as e:
        parse_error = e
        data = None
        wrapped = None
        # Accept ``a: 1, b: 2`` without requiring the surrounding braces.
        if len(fields) > 1 and (":" in raw or "," in raw):
            try:
                wrapped = yaml.safe_load("{" + raw + "}")
            except yaml.YAMLError:
                wrapped = None
        if isinstance(wrapped, dict):
            data = wrapped
            parse_error = None

    if parse_error is not None:
        raise ValueError(f"invalid YAML: {parse_error}") from parse_error

    if not isinstance(data, dict):
        if len(fields) == 1:
            data = {fields[0]: data}
        elif ":" in raw or "," in raw:
            try:
                wrapped = yaml.safe_load("{" + raw + "}")
            except yaml.YAMLError:
                wrapped = None
            if isinstance(wrapped, dict):
                data = wrapped
            else:
                raise ValueError(_mapping_hint(fields))
        else:
            raise ValueError(_mapping_hint(fields))

    try:
        set_message_fields(request, data)
    except Exception as e:
        msg = str(e).strip() or type(e).__name__
        raise ValueError(msg) from e
    return request


def _mapping_hint(fields: list[str]) -> str:
    if not fields:
        return "this request has no fields; leave the input empty or enter {}"
    example = ", ".join(f"{name}: ..." for name in fields[:4])
    if len(fields) > 4:
        example += ", ..."
    return "expected a YAML mapping, e.g. {" + example + "}"
