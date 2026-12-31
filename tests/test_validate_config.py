#!/usr/bin/env python3

import configparser
import tempfile
import unittest
from pathlib import Path

import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))

import validate_config


class ValidateConfigTest(unittest.TestCase):
    def test_alia_adds_body_view_without_reassigning_previous_camera_keys(self):
        config = configparser.ConfigParser(interpolation=None)
        config.read_string("[global]\n" + Path("config/config.ini").read_text())
        views = [item.strip().split("|") for item in config["Alia250"]["cameraViews"].split(";")]
        self.assertEqual([item[0] for item in views[:4]], ["Forward", "Down", "Chase", "ALIA FPV"])
        self.assertEqual(views[3], ["ALIA FPV", *views[0][1:], "body"])
        self.assertEqual(len(views[0]), 8)

    def test_project_config_is_valid(self):
        issues = validate_config.validate_config(Path("config/config.ini"))
        errors = [issue for issue in issues if issue.level == "error"]
        self.assertEqual(errors, [])

    def test_camera_mount_is_optional_and_validated(self):
        rule = {"type": "camera_views"}
        valid = "FPV|0.85|0|0|90|0|0|0.9"
        for suffix in ("", "|body"):
            self.assertEqual(list(validate_config.validate_scalar_field("Test", "cameraViews", valid + suffix, rule)), [])
        self.assertTrue(list(validate_config.validate_scalar_field("Test", "cameraViews", valid + "|invalid", rule)))

    def test_detects_missing_active_section_and_bad_channel(self):
        with tempfile.TemporaryDirectory() as tmp_dir:
            path = Path(tmp_dir) / "config.ini"
            path.write_text(
                "\n".join(
                    [
                        "config_name = Missing",
                        "",
                        "[Aircraft]",
                        "channel0 = , intArray, [0], [0 1]",
                        "autoPropBrakes = 0, 9, bad",
                        "autoPropBrakeApplyThreshold = 0.20",
                        "autoPropBrakeReleaseThreshold = 0.10",
                        "autoPropBrakeMode = broken",
                    ]
                ),
                encoding="utf-8",
            )

            messages = [str(issue) for issue in validate_config.validate_config(path)]

        self.assertTrue(any("active config 'Missing'" in message for message in messages))
        self.assertTrue(any("empty dataref" in message for message in messages))
        self.assertTrue(any("unsupported type 'intArray'" in message for message in messages))
        self.assertTrue(any("motor index 9 outside" in message for message in messages))
        self.assertTrue(any("invalid motor index 'bad'" in message for message in messages))
        self.assertTrue(any("release threshold must be greater" in message for message in messages))
        self.assertTrue(any("expected one of: feather, hard_lock, prop_separate" in message for message in messages))

    def test_detects_float_array_without_index_and_bad_range(self):
        with tempfile.TemporaryDirectory() as tmp_dir:
            path = Path(tmp_dir) / "config.ini"
            path.write_text(
                "\n".join(
                    [
                        "config_name = Aircraft",
                        "",
                        "[Aircraft]",
                        "channel0 = sim/test/ref, floatArray, 0, [1 1]",
                    ]
                ),
                encoding="utf-8",
            )

            messages = [str(issue) for issue in validate_config.validate_config(path)]

        self.assertTrue(any("floatArray mapping must specify" in message for message in messages))
        self.assertTrue(any("invalid range" in message for message in messages))

    def test_schema_validates_global_types_and_ranges(self):
        with tempfile.TemporaryDirectory() as tmp_dir:
            path = Path(tmp_dir) / "config.ini"
            path.write_text(
                "\n".join(
                    [
                        "config_name = Aircraft",
                        "diagnostic_log_enabled = maybe",
                        "fps_warning_threshold = 5",
                        "mavlink_sensor_rate_hz = 900",
                        "unexpected_key = true",
                        "",
                        "[Aircraft]",
                        "channel0 = sim/test/ref, float, 0, [0 1]",
                    ]
                ),
                encoding="utf-8",
            )

            messages = [str(issue) for issue in validate_config.validate_config(path)]

        self.assertTrue(any("expected boolean" in message for message in messages))
        self.assertTrue(any("below minimum 20" in message for message in messages))
        self.assertTrue(any("above maximum 500" in message for message in messages))
        self.assertTrue(any("unknown global config key" in message for message in messages))

    def test_schema_field_listing_is_available(self):
        schema = validate_config.load_schema()
        self.assertIn("global_fields", schema)
        self.assertIn("config_name", schema["global_fields"])
        self.assertIn("airspeedSource", schema["airframe_fields"])
        self.assertIn("body_axis", schema["airframe_fields"]["airspeedSource"]["enum"])
        self.assertEqual(schema["global_fields"]["config_name"]["reload_policy"], "reconnect_before_flight")
        self.assertEqual(
            schema["global_fields"]["hil_sensor_flow_control"]["enum"],
            ["actuator_feedback", "async_unsafe"],
        )

    def test_legacy_async_is_not_exported_as_a_supported_mode(self):
        with tempfile.TemporaryDirectory() as tmp_dir:
            path = Path(tmp_dir) / "config.ini"
            path.write_text(
                "\n".join(
                    [
                        "config_name = Aircraft",
                        "hil_sensor_flow_control = async",
                        "",
                        "[Aircraft]",
                        "channel0 = sim/test/ref, float, 0, [0 1]",
                    ]
                ),
                encoding="utf-8",
            )

            messages = [str(issue) for issue in validate_config.validate_config(path)]

        self.assertTrue(any("expected one of: actuator_feedback, async_unsafe" in message for message in messages))


if __name__ == "__main__":
    unittest.main()
