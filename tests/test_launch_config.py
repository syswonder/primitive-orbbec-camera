# SPDX-License-Identifier: Apache-2.0
import unittest

from orbbec_camera.launch_config import (
    device_preset_args,
    device_selector_args,
    disparity_args,
    disparity_controls,
)


class DeviceSelectorArgsTest(unittest.TestCase):
    def test_omits_selectors_for_single_camera_auto_discovery(self):
        self.assertEqual(device_selector_args({}), [])
        self.assertEqual(
            device_selector_args({"serial_number": "", "usb_port": "  "}),
            [],
        )

    def test_forwards_serial_number(self):
        self.assertEqual(
            device_selector_args({"serial_number": "CP123456"}),
            ["serial_number:=CP123456"],
        )

    def test_forwards_usb_port(self):
        self.assertEqual(
            device_selector_args({"usb_port": "2-3"}),
            ["usb_port:=2-3"],
        )

    def test_preserves_both_selectors_in_upstream_argument_order(self):
        self.assertEqual(
            device_selector_args({"usb_port": "2-3", "serial_number": 1234}),
            ["serial_number:=1234", "usb_port:=2-3"],
        )


class DevicePresetArgsTest(unittest.TestCase):
    def test_omits_preset_to_preserve_upstream_default(self):
        self.assertEqual(device_preset_args({}), [])
        self.assertEqual(device_preset_args({"device_preset": "  "}), [])

    def test_forwards_named_string_preset(self):
        self.assertEqual(
            device_preset_args({"device_preset": " Default "}),
            ["device_preset:=Default"],
        )

    def test_rejects_numeric_preset_that_ros_driver_cannot_apply(self):
        with self.assertRaisesRegex(ValueError, "named string"):
            device_preset_args({"device_preset": 1})


class DisparityArgsTest(unittest.TestCase):
    def test_returns_validated_controls_for_runtime_application(self):
        self.assertEqual(disparity_controls({}), {})
        self.assertEqual(
            disparity_controls(
                {"disparity_range_mode": "64", "disparity_search_offset": "45"}
            ),
            {"disparity_range_mode": 64, "disparity_search_offset": 45},
        )
        self.assertEqual(
            disparity_controls(
                {"disparity_range_mode": 256, "disparity_search_offset": 0}
            ),
            {"disparity_range_mode": 256, "disparity_search_offset": 0},
        )
        self.assertEqual(
            disparity_controls(
                {"disparity_range_mode": -1, "disparity_search_offset": -1}
            ),
            {},
        )

    def test_omits_unset_blank_or_default_sentinel_values(self):
        configs = (
            {},
            {"disparity_range_mode": None, "disparity_search_offset": None},
            {"disparity_range_mode": "", "disparity_search_offset": "  "},
            {"disparity_range_mode": -1, "disparity_search_offset": -1},
            {"disparity_range_mode": " -1 ", "disparity_search_offset": "-1"},
        )
        for cfg in configs:
            with self.subTest(cfg=cfg):
                self.assertEqual(disparity_args(cfg), [])

    def test_forwards_supported_range_modes(self):
        for mode in (64, 128, 256):
            for value in (mode, str(mode), f" {mode} "):
                with self.subTest(value=value):
                    self.assertEqual(
                        disparity_args({"disparity_range_mode": value}),
                        [f"disparity_range_mode:={mode}"],
                    )

    def test_forwards_valid_search_offsets_including_zero_and_upper_bound(self):
        for offset in (0, 1, 45, 127):
            for value in (offset, str(offset)):
                with self.subTest(value=value):
                    self.assertEqual(
                        disparity_args({"disparity_search_offset": value}),
                        [f"disparity_search_offset:={offset}"],
                    )

    def test_forwards_both_controls_in_upstream_argument_order(self):
        self.assertEqual(
            disparity_args(
                {"disparity_search_offset": 45, "disparity_range_mode": 64}
            ),
            ["disparity_range_mode:=64", "disparity_search_offset:=45"],
        )

    def test_forwards_only_the_explicitly_configured_control(self):
        self.assertEqual(
            disparity_args({"disparity_range_mode": 256}),
            ["disparity_range_mode:=256"],
        )
        self.assertEqual(
            disparity_args({"disparity_search_offset": 0}),
            ["disparity_search_offset:=0"],
        )

    def test_rejects_non_integer_values(self):
        for key in ("disparity_range_mode", "disparity_search_offset"):
            for bad in ("abc", "64.0", 64.0, 1.5, True, False, [], {}):
                with self.subTest(key=key, bad=bad):
                    with self.assertRaisesRegex(ValueError, key):
                        disparity_args({key: bad})

    def test_rejects_unsupported_range_modes(self):
        for bad in (-2, 0, 1, 32, 63, 65, 127, 129, 255, 257, 512):
            with self.subTest(bad=bad):
                with self.assertRaisesRegex(ValueError, "disparity_range_mode"):
                    disparity_args({"disparity_range_mode": bad})

    def test_rejects_out_of_range_search_offsets(self):
        for bad in (-2, -100, 128, 255, 256, 999):
            with self.subTest(bad=bad):
                with self.assertRaisesRegex(ValueError, "disparity_search_offset"):
                    disparity_args({"disparity_search_offset": bad})


if __name__ == "__main__":
    unittest.main()
