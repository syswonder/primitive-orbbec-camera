#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Dependency-free helpers for constructing Orbbec ROS launch arguments."""

from __future__ import annotations


def device_selector_args(cfg: dict) -> list[str]:
    """Return explicit Orbbec device selectors from a Robonix config.

    The upstream launch files accept both values as strings. Omitting empty
    values preserves their single-camera auto-discovery behavior.
    """
    args: list[str] = []
    for key in ("serial_number", "usb_port"):
        value = cfg.get(key)
        if value is None:
            continue
        value = str(value).strip()
        if value:
            args.append(f"{key}:={value}")
    return args


def device_preset_args(cfg: dict) -> list[str]:
    """Return an optional named preset without changing the driver default.

    The ROS parameter is string-typed.  In particular, forwarding the integer
    ``1`` makes the Gemini 330 driver reject the override.  Omitting the
    argument lets the upstream launch file use its working ``Default`` preset.
    """
    value = cfg.get("device_preset")
    if value is None:
        return []
    if not isinstance(value, str):
        raise ValueError("device_preset must be a named string preset")
    value = value.strip()
    return [f"device_preset:={value}"] if value else []


_DISPARITY_RANGE_MODES = (64, 128, 256)
_DISPARITY_SEARCH_OFFSET_RANGE = (0, 127)


def _optional_disparity_int(cfg: dict, key: str) -> int | None:
    """Read an optional integer launch argument without guessing at bad input."""
    value = cfg.get(key)
    if value is None:
        return None
    if isinstance(value, bool):
        raise ValueError(f"{key} must be an integer")
    if isinstance(value, str):
        value = value.strip()
        if not value:
            return None
        try:
            return int(value, 10)
        except ValueError as exc:
            raise ValueError(f"{key} must be an integer") from exc
    if isinstance(value, int):
        return value
    raise ValueError(f"{key} must be an integer")


def disparity_controls(cfg: dict) -> dict[str, int]:
    """Return validated, explicitly configured Gemini 330 disparity controls.

    Both keys are opt-in: omitting them (or using upstream's -1 sentinel)
    leaves the driver defaults untouched.  Values are returned in a stable
    order (range mode, then search offset) so callers can apply them in that
    order.  The driver's range-mode service accepts only certain raw depth
    profiles, so deployments that set ``disparity_range_mode`` must choose a
    supported ``depth_profile``.
    """
    controls: dict[str, int] = {}

    range_mode = _optional_disparity_int(cfg, "disparity_range_mode")
    if range_mode is not None and range_mode != -1:
        if range_mode not in _DISPARITY_RANGE_MODES:
            raise ValueError(
                "disparity_range_mode must be one of 64, 128, 256 "
                "(or -1/omitted for the device default)"
            )
        controls["disparity_range_mode"] = range_mode

    search_offset = _optional_disparity_int(cfg, "disparity_search_offset")
    if search_offset is not None and search_offset != -1:
        offset_min, offset_max = _DISPARITY_SEARCH_OFFSET_RANGE
        if not offset_min <= search_offset <= offset_max:
            raise ValueError(
                f"disparity_search_offset must be between {offset_min} and "
                f"{offset_max} inclusive (or -1/omitted for the device default)"
            )
        controls["disparity_search_offset"] = search_offset

    return controls


def disparity_args(cfg: dict) -> list[str]:
    """Return optional Gemini 330 disparity launch arguments from a config."""
    return [f"{key}:={value}" for key, value in disparity_controls(cfg).items()]
