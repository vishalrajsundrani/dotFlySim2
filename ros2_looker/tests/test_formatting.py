"""Tests for ros2_looker.formatting.

The message-formatting cases use plain fake message objects, so they run on the
host too:

    python3 -m unittest discover -s ros2_looker/tests

The service parsing cases need ``rosidl_runtime_py`` and are skipped when they
run outside a sourced ROS 2 environment.  Inside the container:

    python3 -m unittest discover -s ros2_looker/tests -v
"""

from __future__ import annotations

import unittest

from ros2_looker.formatting import (
    compact_value,
    default_request_template,
    format_message,
    parse_service_request,
)


class FakeMessage:
    def __init__(self, fields: dict, types: dict | None = None) -> None:
        self._fields = fields
        self._types = types or {}
        for name, value in fields.items():
            setattr(self, name, value)

    def get_fields_and_field_types(self) -> dict:
        return self._types or {name: "" for name in self._fields}


class FormattingTests(unittest.TestCase):
    def test_simple_scalars_and_strings(self):
        msg = FakeMessage({"frame_id": "cam", "count": 3, "ok": True, "x": 1.5})
        self.assertEqual(
            format_message(msg),
            ["frame_id: 'cam'", "count: 3", "ok: true", "x: 1.5"],
        )

    def test_nested_message_gets_indented(self):
        hdr = FakeMessage({"frame_id": "map"})
        msg = FakeMessage({"header": hdr, "value": 7})
        self.assertEqual(
            format_message(msg),
            ["header:", "  frame_id: 'map'", "value: 7"],
        )

    def test_large_byte_buffer_is_summarised(self):
        data = bytes(range(200))
        msg = FakeMessage({"data": data})
        lines = format_message(msg)
        self.assertEqual(len(lines), 1)
        self.assertIn("<200 bytes:", lines[0])
        self.assertIn("00 01 02", lines[0])
        self.assertLess(len(lines[0]), 120)

    def test_large_list_is_summarised(self):
        msg = FakeMessage({"values": list(range(1000))})
        text = compact_value(msg)
        self.assertIn("... (+996 more)", text)
        self.assertLess(len(text), 200)

    def test_long_string_is_truncated(self):
        msg = FakeMessage({"data": "x" * 1000})
        line = format_message(msg)[0]
        self.assertIn("+820 chars", line)

    def test_long_message_truncated_to_line_cap(self):
        fields = {f"f{i}": i for i in range(10)}
        for i in range(10):
            fields[f"nested{i}"] = FakeMessage({f"g{j}": j for j in range(10)})
        lines = format_message(FakeMessage(fields), max_lines=20)
        self.assertEqual(len(lines), 20)
        self.assertIn("truncated at 20 lines", lines[-1])

    def test_empty_message(self):
        class Empty:
            def get_fields_and_field_types(self):
                return {}

        self.assertEqual(format_message(Empty()), ["{}"])


class _SkipIfNoRos:
    @staticmethod
    def get_service(type_str: str):
        try:
            from rosidl_runtime_py.utilities import get_service
        except Exception:
            return None
        try:
            return get_service(type_str)
        except Exception:
            return None


class ServiceRequestTests(unittest.TestCase):
    def _service(self, type_str: str):
        cls = _SkipIfNoRos.get_service(type_str)
        if cls is None:
            self.skipTest("ROS 2 service types are not available")
        return cls

    def test_template_lists_request_fields(self):
        cls = self._service("example_interfaces/srv/AddTwoInts")
        self.assertEqual(default_request_template(cls), "{a: 0, b: 0}")

    def test_empty_input_uses_defaults(self):
        cls = self._service("std_srvs/srv/Trigger")
        request = parse_service_request(cls.Request(), "")
        self.assertEqual(default_request_template(cls), "{}")
        self.assertIsNotNone(request)

    def test_flow_mapping_and_bare_mapping(self):
        cls = self._service("example_interfaces/srv/AddTwoInts")
        req = parse_service_request(cls.Request(), "{a: 2, b: 40}")
        self.assertEqual((req.a, req.b), (2, 40))
        req = parse_service_request(cls.Request(), "a: 5, b: 6")
        self.assertEqual((req.a, req.b), (5, 6))

    def test_bare_value_for_single_field_request(self):
        cls = self._service("std_srvs/srv/SetBool")
        req = parse_service_request(cls.Request(), "true")
        self.assertTrue(req.data)

    def test_bad_input_reports_value_error(self):
        cls = self._service("example_interfaces/srv/AddTwoInts")
        with self.assertRaises(ValueError) as cm:
            parse_service_request(cls.Request(), "not-a-mapping")
        self.assertIn("expected a YAML mapping", str(cm.exception))
        with self.assertRaises(ValueError):
            parse_service_request(cls.Request(), "a: x, b: 2")


if __name__ == "__main__":
    unittest.main()
