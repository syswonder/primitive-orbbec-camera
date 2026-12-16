#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""orbbec_camera_rbnx — Orbbec Gemini 330-series RGBD primitive
(capability_id=orbbec_camera).

Owns `robonix/primitive/camera/*`. Uses the apt-installed
ros-humble-orbbec-camera package (no source build needed).

Capability surface:
  lifecycle/driver                rpc gRPC (implicit shared lifecycle)
  primitive/camera/rgb            topic_out ROS2 (continuous, raw)
  primitive/camera/depth          topic_out ROS2 (continuous, raw)
  primitive/camera/snapshot       rpc MCP (one-shot RGB JPEG — VLM-facing)
  primitive/camera/depth_snapshot rpc MCP (one-shot depth as 8-bit JPEG)
  primitive/camera/extrinsics     topic_out ROS2 (latched TF)
  primitive/camera/intrinsics     topic_out ROS2 (latched CameraInfo)

Lifecycle:
    on_init      — spawn orbbec_camera.launch.py with camera_name + profiles
                   → subscribe rgb+depth + intrinsics relay →
                   resolve extrinsics via tf2 → wait for first RGB frame →
                   if disparity controls are configured, wait for RGB+depth
                   frames and confirm them through the driver services →
                   declare rgb/depth/intrinsics/extrinsics topic_out
                   + snapshot + depth_snapshot.
    on_shutdown  — kill orbbec subprocess.
    watchdog     — after bring-up, respawn the driver when frames stall
                   while an Orbbec USB device is enumerated (unplug/replug
                   can wedge the running driver's device state); each
                   restart sweeps the old process group and resets the
                   device on the bus before spawning a fresh driver.

Config (from manifest):
    camera_name          default "camera"
    camera_model         default "gemini330_series"
    color_profile        default "640x480x15"
    depth_profile        default "640x480x15"
    depth_registration   default false
    enable_color         default true
    enable_depth         default true
    enable_point_cloud   default false
    enable_imu           default false
    disparity_range_mode    optional (default -1): 64 / 128 / 256
    disparity_search_offset optional (default -1): 0..127
                         (disparity_range_mode requires a supported raw
                          depth_profile: 1280x800/1280x720/640x400/424x266;
                          controls are applied after frames arrive and
                          confirmed by readback, or INIT fails)
    serial_number        default "" (optional device selector)
    usb_port             default "" (optional device selector)
    sentinel_timeout_s   default 30.0
    camera_info_topic    default "/<camera_name>/color/camera_info"
    intrinsics_topic     default "/<camera_name>/intrinsics"
    extrinsics_topic     default "/<camera_name>/extrinsics"
    base_frame           default "base_link"
    cam_frame            default "camera_color_optical_frame"
"""
from __future__ import annotations

import fcntl
import logging
import os
import signal
import subprocess
import threading
import time
from io import BytesIO
from pathlib import Path

import numpy as np

from robonix_api import Primitive, Ok, Err
from .launch_config import (
    device_preset_args,
    device_selector_args,
    disparity_controls,
)

logging.basicConfig(
    level=os.environ.get("ORBBEC_LOG_LEVEL", "INFO"),
    format="[orbbec] %(message)s",
)
log = logging.getLogger("orbbec")

cap = Primitive(id="orbbec_camera", namespace="robonix/primitive/camera")

_pkg_root: Path = Path(__file__).resolve().parent.parent
_orbbec_proc: subprocess.Popen | None = None


class _DisparityStatus:
    """Result of applying one driver generation's disparity controls."""

    def __init__(self, generation: int, deadline: float) -> None:
        self.generation = generation
        self.deadline = deadline
        self.done = threading.Event()
        self.error: str | None = None


class _DisparitySuperseded(Exception):
    """The driver generation that requested a setting is no longer current."""


_disparity_lock = threading.Lock()
_disparity_generation = 0
_disparity_status: _DisparityStatus | None = None


def _check_disparity_generation(proc: subprocess.Popen, generation: int) -> None:
    if generation != _disparity_generation or proc is not _orbbec_proc:
        raise _DisparitySuperseded()
    returncode = proc.poll()
    if returncode is not None:
        raise RuntimeError(f"driver exited with code {returncode}")


def _apply_disparity_controls(
    proc: subprocess.Popen,
    generation: int,
    camera_name: str,
    controls: dict[str, int],
    status: _DisparityStatus,
) -> None:
    """Apply opt-in disparity controls after the driver's streams are active.

    ros-humble-orbbec-camera 2.10.7 consumes the launch-file
    ``disparity_range_mode`` in setupDevices() before the depth pipeline
    starts.  On a Gemini 336L the property then still reads back 128 after a
    launch request for 64 or 256.  The driver's own services run while the
    stream is active and return the value read back from the device, so use
    them here as the source of truth.  A rejected or inactive setting must
    fail bring-up instead of silently running with the wrong working range.
    """
    try:
        from robonix_api.ros import RosBackend  # type: ignore
        from orbbec_camera_msgs.srv import SetInt32  # type: ignore

        backend = RosBackend.get()
        services = {
            "disparity_range_mode": "set_disparity_range_mode",
            "disparity_search_offset": "set_disparity_search_offset",
        }
        # The services can advertise themselves before the depth pipeline is
        # ready.  At that point Gemini 336L answers a valid request with
        # "Invalid disparity range mode. Allowed values:/128".  Wait until
        # this wrapper has actually received RGB and depth frames from the
        # current driver generation before touching either property.
        while not (_rgb_received.is_set() and _depth_received.is_set()):
            _check_disparity_generation(proc, generation)
            if time.monotonic() >= status.deadline:
                raise TimeoutError("no RGB/depth frames before applying disparity controls")
            time.sleep(0.05)
        for key, value in controls.items():
            _check_disparity_generation(proc, generation)
            client = backend.create_client(
                SetInt32, f"/{camera_name}/{services[key]}",
            )
            while not client.service_is_ready():
                _check_disparity_generation(proc, generation)
                if time.monotonic() >= status.deadline:
                    raise TimeoutError(f"service /{camera_name}/{services[key]} did not become ready")
                time.sleep(0.1)

            request = SetInt32.Request()
            request.data = value
            future = client.call_async(request)
            while not future.done():
                _check_disparity_generation(proc, generation)
                if time.monotonic() >= status.deadline:
                    raise TimeoutError(f"service /{camera_name}/{services[key]} did not respond")
                time.sleep(0.05)
            response = future.result()
            expected = f"{key} updated to {value}"
            if response is None:
                raise RuntimeError(f"{key}={value}: driver returned no response")
            if not response.success:
                raise RuntimeError(f"{key}={value} rejected: {response.message}")
            if expected not in response.message:
                raise RuntimeError(f"{key}={value} was not applied: {response.message}")
            log.info("%s; device readback confirmed", response.message)
    except _DisparitySuperseded:
        log.debug("disparity setup superseded by a newer driver generation")
    except Exception as e:  # noqa: BLE001
        log.error("failed to apply disparity controls: %s", e)
        with _disparity_lock:
            if status.generation == _disparity_generation:
                status.error = str(e)
    finally:
        status.done.set()

# ── driver supervision state (monotonic seconds) ─────────────────────────────
_spawn_mono: float = 0.0
_rgb_last_mono: float = 0.0
_respawn_last_mono: float = 0.0
_watchdog_started = False

# ── snapshot state ───────────────────────────────────────────────────────────
_state_lock = threading.Lock()
_latest_rgb_jpeg: bytes | None = None
_latest_depth_jpeg: bytes | None = None
_rgb_frame_id: str = "camera_color_optical_frame"
_depth_frame_id: str = "camera_depth_optical_frame"
_rgb_received = threading.Event()
_depth_received = threading.Event()
_extrinsics_pub = None  # rclpy publisher for the latched TF
_intrinsics_pub = None  # rclpy publisher for the latched CameraInfo
_intrinsics_published = False  # publish K once; intrinsics are static


def _parse_profile(profile: str) -> tuple[int, int, int]:
    """Parse 'WxHxFPS' string → (width, height, fps)."""
    parts = profile.split("x")
    if len(parts) != 3:
        raise ValueError(f"invalid profile format '{profile}' — expected WxHxFPS")
    return int(parts[0]), int(parts[1]), int(parts[2])


def _spawn_orbbec(cfg: dict) -> None:
    """Launch ros2 launch orbbec_camera orbbec_camera.launch.py with config args."""
    global _orbbec_proc, _rgb_last_mono, _spawn_mono
    cam = cfg.get("camera_name", "camera")
    cam_model = cfg.get("camera_model", "gemini330_series")
    depth_reg = cfg.get("depth_registration", False)
    enable_color = cfg.get("enable_color", True)
    enable_depth = cfg.get("enable_depth", True)
    enable_pc = cfg.get("enable_point_cloud", False)
    enable_imu = cfg.get("enable_imu", False)

    # Parse profiles — use 15fps default to reduce USB3 bus bandwidth on
    # embedded platforms where USB3 and Ethernet share a PCIe root complex.
    color_w, color_h, color_fps = 0, 0, 0
    depth_w, depth_h, depth_fps = 0, 0, 0
    try:
        color_w, color_h, color_fps = _parse_profile(cfg.get("color_profile", "640x480x15"))
    except ValueError:
        log.warning("invalid color_profile, using default (640x480x15)")
        color_w, color_h, color_fps = 640, 480, 30
    try:
        depth_w, depth_h, depth_fps = _parse_profile(cfg.get("depth_profile", "640x480x15"))
    except ValueError:
        log.warning("invalid depth_profile, using default (640x480x15)")
        depth_w, depth_h, depth_fps = 640, 480, 30

    # Use the model-specific launch file for proper parameter handling.
    # gemini_330_series.launch.py handles all flat params directly (no YAML
    # merging) and is designed for Gemini 330-series cameras (335/336/330/etc).
    # Fall back to orbbec_camera.launch.py for other models.
    if cam_model == "gemini330_series":
        launch_file = "gemini_330_series.launch.py"
    else:
        launch_file = "orbbec_camera.launch.py"

    selectors = device_selector_args(cfg)
    preset = device_preset_args(cfg)
    controls = disparity_controls(cfg)
    if controls and not enable_depth:
        raise ValueError("disparity controls require enable_depth=true")
    disparity = [f"{key}:={value}" for key, value in controls.items()]
    args = [
        "ros2", "launch", "orbbec_camera", launch_file,
        f"camera_name:={cam}",
        f"depth_registration:={'true' if depth_reg else 'false'}",
        f"enable_color:={'true' if enable_color else 'false'}",
        f"enable_depth:={'true' if enable_depth else 'false'}",
        f"enable_point_cloud:={'true' if enable_pc else 'false'}",
        f"enable_imu:={'true' if enable_imu else 'false'}",
        f"color_width:={color_w}",
        f"color_height:={color_h}",
        f"color_fps:={color_fps}",
        f"depth_width:={depth_w}",
        f"depth_height:={depth_h}",
        f"depth_fps:={depth_fps}",
    ]
    # Opt-in Gemini 330 disparity controls.  Leave both unset to preserve the
    # upstream launch defaults (-1).  They are also applied through the
    # driver's runtime services once streaming is active: the upstream
    # launch-time range-mode write is not retained by the device before the
    # depth pipeline starts (see _apply_disparity_controls).
    args.extend(disparity)
    # Preserve the upstream string-typed Default preset unless the deployment
    # explicitly selects another named preset.
    args.extend(preset)
    # Multi-camera robots must select the intended physical camera explicitly;
    # otherwise the upstream driver may bind whichever Orbbec enumerates first.
    args.extend(selectors)
    if launch_file == "orbbec_camera.launch.py":
        args.append(f"camera_model:={cam_model}")

    log_path = _pkg_root / "rbnx-build" / "data" / "orbbec.log"
    log_path.parent.mkdir(parents=True, exist_ok=True)
    log_fh = open(log_path, "ab", buffering=0)
    selector_text = ", ".join(selectors) if selectors else "auto-discovery"
    log.info("spawning orbbec camera (model=%s, cam=%s, device=%s) → %s",
             cam_model, cam, selector_text, log_path)
    log.debug("launch args: %s", " ".join(args))
    # Re-arm the frame readiness gates for every (re)spawn so the disparity
    # controls cannot run against the previous generation or a half-open
    # pipeline.
    _rgb_received.clear()
    _depth_received.clear()
    _orbbec_proc = subprocess.Popen(
        args, stdout=log_fh, stderr=log_fh, start_new_session=True,
    )
    _spawn_mono = time.monotonic()
    _rgb_last_mono = 0.0  # a fresh driver has not delivered frames yet

    global _disparity_generation, _disparity_status
    timeout_s = max(1.0, float(cfg.get("sentinel_timeout_s", 30.0)))
    with _disparity_lock:
        _disparity_generation += 1
        generation = _disparity_generation
        status = _DisparityStatus(generation, _spawn_mono + timeout_s)
        _disparity_status = status
    if controls:
        threading.Thread(
            target=_apply_disparity_controls,
            args=(_orbbec_proc, generation, cam, controls, status),
            daemon=True,
            name="orbbec-disparity-controls",
        ).start()
    else:
        status.done.set()


def _pgid_alive(pgid: int) -> bool:
    """True while any process is left in the group (zombies included)."""
    try:
        os.killpg(pgid, 0)
    except ProcessLookupError:
        return False
    return True


def _kill_orbbec() -> int | None:
    """Stop the driver's process group, escalating to SIGKILL.

    The container that holds the camera can ignore SIGTERM (it stalls in
    graceful shutdown while still owning the USB device, which then wedges
    the next spawn), so sweep the whole group — leader pid == pgid because
    Popen used start_new_session — and never early-return on the leader's
    exit. Returns the pgid so callers can wait out stragglers stuck in
    kernel USB I/O.
    """
    p = _orbbec_proc
    if p is None:
        return None
    pgid = p.pid  # group leader
    try:
        os.killpg(pgid, signal.SIGTERM)
    except ProcessLookupError:
        return pgid
    try:
        p.wait(timeout=3.0)  # reap the leader so a zombie cannot mask _pgid_alive()
    except subprocess.TimeoutExpired:
        pass
    deadline = time.monotonic() + 2.0
    while _pgid_alive(pgid) and time.monotonic() < deadline:
        time.sleep(0.2)
    if not _pgid_alive(pgid):
        return pgid
    log.warning("orbbec driver: SIGKILLing straggler(s) in pgid %d", pgid)
    try:
        os.killpg(pgid, signal.SIGKILL)
    except ProcessLookupError:
        return pgid
    try:
        p.wait(timeout=1.0)  # reap a leader TERM could not stop
    except subprocess.TimeoutExpired:
        pass
    deadline = time.monotonic() + 3.0
    while _pgid_alive(pgid) and time.monotonic() < deadline:
        time.sleep(0.1)
    if _pgid_alive(pgid):
        log.warning("orbbec driver: pgid %d still alive after SIGKILL", pgid)
    return pgid


# ── driver supervision ───────────────────────────────────────────────────────
def _orbbec_usb_present() -> bool:
    """True if an Orbbec device (USB vendor 2bc5) is enumerated."""
    try:
        entries = list(Path("/sys/bus/usb/devices").iterdir())
    except OSError:
        return False
    for entry in entries:
        try:
            if (entry / "idVendor").read_text().strip() == "2bc5":
                return True
        except OSError:
            continue
    return False


USBDEVFS_RESET = 21780  # linux/usbdevice_fs.h, _IO('U', 20)


def _orbbec_usb_reset() -> None:
    """Reset the Orbbec device on the bus — the software replug.

    After a replug the SDK can hold on to a stale device identity, which no
    fresh driver process inherits away; only a bus-level reset (= what
    physically re-seating the cable does) reliably clears it. Failures are
    logged and ignored: the watchdog retry loop still runs.
    """
    for entry in Path("/sys/bus/usb/devices").iterdir():
        try:
            if (entry / "idVendor").read_text().strip() != "2bc5":
                continue
            bus = int((entry / "busnum").read_text())
            dev = int((entry / "devnum").read_text())
        except OSError:
            continue
        node = Path(f"/dev/bus/usb/{bus:03d}/{dev:03d}")
        try:
            fd = os.open(node, os.O_RDWR)
        except OSError as e:
            log.warning("usb reset: cannot open %s: %s", node, e)
            return
        try:
            fcntl.ioctl(fd, USBDEVFS_RESET, 0)
            log.info("usb reset: %s reset ok", node)
        except OSError as e:
            log.warning("usb reset: ioctl on %s failed: %s", node, e)
        finally:
            os.close(fd)
        return
    log.warning("usb reset: no Orbbec device node found")


def _watchdog_loop(cfg: dict) -> None:
    """Restart the driver when it cannot deliver frames on its own.

    The upstream driver reconnects internally, but its USB device state can
    wedge after an unplug/replug: the device enumerates again for fresh
    processes while the running one keeps reporting 'serial not found'
    forever. Only a fresh process recovers. Restart only when the device is
    actually present (or the driver process exited) so a deliberately
    removed camera does not cause respawn churn.
    """
    stall_s = float(os.environ.get("ORBBEC_STALL_RESTART_S", "20"))
    cooldown_s = float(os.environ.get("ORBBEC_RESTART_COOLDOWN_S", "60"))
    retry_s = float(os.environ.get("ORBBEC_RESTART_RETRY_S", "15"))
    global _respawn_last_mono
    while True:
        time.sleep(5.0)
        now = time.monotonic()
        proc = _orbbec_proc
        dead = proc is None or proc.poll() is not None
        last = _rgb_last_mono or _spawn_mono
        stalled = now - last > stall_s
        if not dead and not stalled:
            continue
        if not dead and not _orbbec_usb_present():
            continue
        # A restart that never delivered a frame did not clear the fault
        # (Gemini 336L at USB2 often needs a second spawn after a replug);
        # retry quickly instead of waiting out the full cooldown.
        cooldown = cooldown_s if _rgb_last_mono > _respawn_last_mono else retry_s
        if now - _respawn_last_mono < cooldown:
            continue
        log.warning("orbbec driver %s (no frames for %.0fs) — restarting",
                    "exited" if dead else "stalled", now - last)
        pgid = _kill_orbbec()
        _orbbec_usb_reset()
        # A container stuck in kernel USB I/O survives SIGKILL until the
        # transfer aborts; the bus reset above unblocks it. Do not spawn
        # while it still holds the device: the fresh driver would come up
        # without frames.
        deadline = time.monotonic() + 30.0
        while pgid is not None and _pgid_alive(pgid) and time.monotonic() < deadline:
            time.sleep(0.5)
        try:
            _spawn_orbbec(cfg)
        except Exception as e:  # noqa: BLE001
            log.warning("orbbec driver restart failed: %s", e)
        else:
            # A restarted driver must not silently return with default optics.
            # Watchdog respawns use the same generation-tracked runtime
            # service path as INIT; stop a generation whose requested controls
            # were rejected or never confirmed so the next attempt can retry.
            with _disparity_lock:
                restart_status = _disparity_status
            if restart_status is not None:
                remaining = max(0.0, restart_status.deadline - time.monotonic())
                if not restart_status.done.wait(timeout=remaining + 2.0):
                    log.warning("disparity controls were not confirmed after restart — stopping driver")
                    _kill_orbbec()
                elif restart_status.error is not None:
                    log.warning("disparity controls rejected after restart (%s) — stopping driver",
                                restart_status.error)
                    _kill_orbbec()
        _respawn_last_mono = time.monotonic()


# ── extrinsics: tf2 lookup once at startup, republish on a latched topic ────
def _publish_extrinsics_when_ready(base_frame: str, cam_frame: str, topic: str) -> None:
    """Resolve `base_frame → cam_frame` from tf2, publish on latched extrinsics
    topic, exit. tf2 is used here purely as the local-to-this-primitive
    mechanism for reading the URDF chain — consumers never touch tf2; they
    go through the declared `primitive/camera/extrinsics` contract."""
    from rclpy.duration import Duration  # type: ignore
    from rclpy.time import Time  # type: ignore
    from tf2_ros import Buffer, TransformListener  # type: ignore
    from robonix_api.ros import RosBackend
    node = RosBackend.get().node
    tf_buf = Buffer()
    TransformListener(tf_buf, node)
    deadline = time.monotonic() + 60.0
    while time.monotonic() < deadline:
        try:
            tf = tf_buf.lookup_transform(base_frame, cam_frame, Time(), Duration(seconds=0.5))
        except Exception:  # noqa: BLE001
            time.sleep(0.5)
            continue
        tf.header.frame_id = base_frame
        tf.child_frame_id = cam_frame
        if _extrinsics_pub is not None:
            _extrinsics_pub.publish(tf)
        t = tf.transform.translation
        log.info("published extrinsics %s→%s: (%.3f, %.3f, %.3f) → %s",
                 base_frame, cam_frame, t.x, t.y, t.z, topic)
        return
    log.warning("extrinsics publish gave up — tf2 chain %s→%s not resolvable.",
                base_frame, cam_frame)


# ── image conversion ─────────────────────────────────────────────────────────
def _ros_image_to_jpeg(msg) -> bytes:
    """Encode a sensor_msgs/Image into JPEG bytes.
    Supports: rgb8, bgr8, rgba8, bgra8, mono8, 16uc1, 32fc1."""
    h, w = msg.height, msg.width
    enc = msg.encoding.lower()
    if enc == "rgb8":
        arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(h, w, 3)
    elif enc == "bgr8":
        arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(h, w, 3)[:, :, ::-1]
    elif enc == "rgba8":
        arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(h, w, 4)[:, :, :3]
    elif enc == "bgra8":
        arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(h, w, 4)[:, :, :3][:, :, ::-1]
    elif enc == "mono8":
        arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(h, w)
        arr = np.stack([arr, arr, arr], axis=-1)
    elif enc == "16uc1":
        raw = np.frombuffer(msg.data, dtype=np.uint16).reshape(h, w)
        arr = (raw / raw.max() * 255).astype(np.uint8) if raw.max() > 0 else np.zeros((h, w), np.uint8)
        arr = np.stack([arr, arr, arr], axis=-1)
    elif enc == "32fc1":
        raw = np.frombuffer(msg.data, dtype=np.float32).reshape(h, w)
        valid = np.isfinite(raw)
        if valid.any():
            mn, mx = raw[valid].min(), raw[valid].max()
            norm = np.where(valid, (raw - mn) / max(mx - mn, 1e-6) * 255, 0).astype(np.uint8)
        else:
            norm = np.zeros((h, w), np.uint8)
        arr = np.stack([norm, norm, norm], axis=-1)
    else:
        raise ValueError(f"unsupported image encoding: {enc}")
    from PIL import Image as PILImage
    buf = BytesIO()
    PILImage.fromarray(np.ascontiguousarray(arr)).save(buf, format="JPEG", quality=85)
    return buf.getvalue()


def _on_rgb(msg) -> None:
    global _latest_rgb_jpeg, _rgb_frame_id, _rgb_last_mono
    _rgb_last_mono = time.monotonic()
    # INIT uses the permanent RGB subscription as its readiness sentinel.
    # Avoid Capability.wait_for_topic(): destroying its temporary subscription
    # while the Zenoh executor is spinning can terminate the shared spin loop.
    _rgb_received.set()
    try:
        jpg = _ros_image_to_jpeg(msg)
        with _state_lock:
            _latest_rgb_jpeg = jpg
            if msg.header.frame_id:
                _rgb_frame_id = msg.header.frame_id
    except Exception as e:  # noqa: BLE001
        log.warning("RGB conversion error: %s", e)


def _on_depth(msg) -> None:
    global _latest_depth_jpeg, _depth_frame_id
    # Disparity controls are applied only after the depth stream is active.
    _depth_received.set()
    try:
        jpg = _ros_image_to_jpeg(msg)
        with _state_lock:
            _latest_depth_jpeg = jpg
            if msg.header.frame_id:
                _depth_frame_id = msg.header.frame_id
    except Exception as e:  # noqa: BLE001
        log.warning("depth conversion error: %s", e)


# ── MCP snapshot tools (typed against codegen MCP dataclasses) ──────────────
import builtin_interfaces_mcp  # noqa: E402
import std_msgs_mcp  # noqa: E402
from sensor_msgs_mcp import Image  # noqa: E402
from std_msgs_mcp import Empty  # noqa: E402


def _now_header(frame_id: str) -> std_msgs_mcp.Header:
    now = time.time()
    sec = int(now)
    ns = int((now % 1) * 1e9) % 1_000_000_000
    return std_msgs_mcp.Header(
        stamp=builtin_interfaces_mcp.Time(sec=sec, nanosec=ns),
        frame_id=frame_id,
    )


def _jpeg_to_image_mcp(jpg: bytes, frame_id: str) -> Image:
    from PIL import Image as PILImage
    im = PILImage.open(BytesIO(jpg))
    w, h = im.size
    return Image(
        header=_now_header(frame_id),
        height=h, width=w,
        encoding="jpeg",
        is_bigendian=0,
        step=len(jpg),
        data=jpg,
    )


def _empty_image_error(reason: str) -> Image:
    """Return a tiny black 1x1 JPEG when we can't deliver a frame."""
    from PIL import Image as PILImage
    buf = BytesIO()
    PILImage.new("RGB", (1, 1), (0, 0, 0)).save(buf, format="JPEG")
    return _jpeg_to_image_mcp(buf.getvalue(), f"error:{reason}")


@cap.mcp("robonix/primitive/camera/snapshot")
def snapshot(msg: Empty) -> Image:
    """PRIMARY perception tool. Use freely — between every chassis/cmd
    burst — to see what's in front of the robot and decide what to do
    next. Returns the current RGB frame as a JPEG-encoded
    sensor_msgs/Image (encoding='jpeg', data=JPEG bytes)."""
    with _state_lock:
        data = _latest_rgb_jpeg
        frame_id = _rgb_frame_id
    if data is None:
        return _empty_image_error("no RGB frame received yet")
    return _jpeg_to_image_mcp(data, frame_id)


@cap.mcp("robonix/primitive/camera/depth_snapshot")
def depth_snapshot(msg: Empty) -> Image:
    """Depth snapshot as 8-bit JPEG (normalized for visualization).
    Returns sensor_msgs/Image with encoding='jpeg'. For actual metric
    depth, subscribe to robonix/primitive/camera/depth (16UC1)."""
    with _state_lock:
        data = _latest_depth_jpeg
        frame_id = _depth_frame_id
    if data is None:
        return _empty_image_error("no depth frame received yet")
    return _jpeg_to_image_mcp(data, frame_id)


# ── lifecycle ────────────────────────────────────────────────────────────────
@cap.on_init
def init(cfg: dict):
    """REGISTERED → INACTIVE: spawn orbbec, subscribe RGB+depth, declare."""
    global _extrinsics_pub, _intrinsics_pub, _watchdog_started
    cam = cfg.get("camera_name", "camera")
    # Orbbec topics — orbbec_camera.launch.py publishes under /<camera_name>/
    rgb_topic = cfg.get("rgb_topic", f"/{cam}/color/image_raw")
    depth_topic = cfg.get("depth_topic", f"/{cam}/depth/image_raw")
    sentinel_timeout = float(cfg.get("sentinel_timeout_s", 30.0))
    _rgb_received.clear()

    # ── extrinsics + intrinsics config ───────────────────────────────────
    camera_info_topic = cfg.get("camera_info_topic") or os.environ.get(
        "ORBBEC_CAMERA_INFO_TOPIC", f"/{cam}/color/camera_info")
    intrinsics_topic = cfg.get("intrinsics_topic") or os.environ.get(
        "ORBBEC_INTRINSICS_TOPIC", f"/{cam}/intrinsics")
    extrinsics_topic = cfg.get("extrinsics_topic") or os.environ.get(
        "ORBBEC_EXTRINSICS_TOPIC", f"/{cam}/extrinsics")
    base_frame = cfg.get("base_frame") or os.environ.get(
        "ORBBEC_BASE_FRAME", "base_link")
    cam_frame = cfg.get("cam_frame") or os.environ.get(
        "ORBBEC_RGB_FRAME_ID", "camera_color_optical_frame")

    try:
        _spawn_orbbec(cfg)
    except Exception as e:  # noqa: BLE001
        return Err(f"spawn orbbec failed: {e}")

    # Subscribe RGB + depth via robonix_api (declare=False — we declare
    # the ros2 topic_out interfaces explicitly below, after sentinel passes).
    cap.create_subscription(
        "robonix/primitive/camera/rgb",
        topic=rgb_topic, msg_type="Image",
        callback=_on_rgb, qos="best_effort", declare=False,
    )
    cap.create_subscription(
        "robonix/primitive/camera/depth",
        topic=depth_topic, msg_type="Image",
        callback=_on_depth, qos="best_effort", declare=False,
    )

    # ── latched extrinsics publisher ─────────────────────────────────────
    from geometry_msgs.msg import TransformStamped  # type: ignore
    _extrinsics_pub = cap.create_publisher(
        "robonix/primitive/camera/extrinsics",
        topic=extrinsics_topic, msg_type=TransformStamped, qos="latched",
    )
    threading.Thread(
        target=_publish_extrinsics_when_ready,
        args=(base_frame, cam_frame, extrinsics_topic),
        daemon=True,
    ).start()

    # ── latched intrinsics relay ─────────────────────────────────────────
    from sensor_msgs.msg import CameraInfo  # type: ignore
    _intrinsics_pub = cap.create_publisher(
        "robonix/primitive/camera/intrinsics",
        topic=intrinsics_topic, msg_type=CameraInfo, qos="latched",
    )

    def _on_camera_info(msg, _topic=intrinsics_topic):
        global _intrinsics_published
        if _intrinsics_pub is None:
            return
        # Validate K before relaying: skip zero/partial CameraInfo.
        k = list(msg.k) if hasattr(msg, "k") else list(getattr(msg, "K", []))
        if len(k) < 6 or k[0] <= 0 or k[4] <= 0:
            return
        # Relay on EVERY frame, not once. Scene subscribes with
        # DURABILITY=VOLATILE so a one-shot publish before the subscriber
        # connects would be missed. Stream K continuously (K is static,
        # cost is negligible; publisher is latched for TRANSIENT_LOCAL).
        _intrinsics_pub.publish(msg)
        if not _intrinsics_published:
            _intrinsics_published = True
            log.info("publishing intrinsics: fx=%.1f fy=%.1f cx=%.1f cy=%.1f "
                     "%dx%d -> %s",
                     k[0], k[4], k[2], k[5], msg.width, msg.height, _topic)

    cap.create_subscription(
        "robonix/primitive/camera/intrinsics",
        topic=camera_info_topic, msg_type="CameraInfo",
        callback=_on_camera_info, qos="best_effort", declare=False,
    )

    # Give-up watchdog: warn if no usable CameraInfo lands within deadline.
    def _warn_if_no_intrinsics(source_topic: str, deadline_s: float = 60.0) -> None:
        end = time.monotonic() + deadline_s
        while time.monotonic() < end:
            if _intrinsics_published:
                return
            time.sleep(0.5)
        if not _intrinsics_published:
            log.warning("intrinsics never published — no usable CameraInfo "
                        "seen on %s", source_topic)

    threading.Thread(
        target=_warn_if_no_intrinsics,
        args=(camera_info_topic,),
        daemon=True,
    ).start()

    # Gate INIT on the permanent RGB subscription. USB cameras can lag on cold
    # boot, but no temporary ROS subscription should be created or destroyed
    # while the process-wide executor is spinning.
    if not _rgb_received.wait(timeout=sentinel_timeout):
        _kill_orbbec()
        return Err(f"no Image on {rgb_topic} within {sentinel_timeout:.1f}s")

    # Opt-in disparity settings are confirmed by the driver's own device
    # readback after streaming starts.  Do not declare a configured camera as
    # ready if the requested working range could not be applied.
    with _disparity_lock:
        status = _disparity_status
    if status is not None:
        remaining = max(0.0, status.deadline - time.monotonic())
        if not status.done.wait(timeout=remaining + 2.0):
            _kill_orbbec()
            return Err("disparity controls were not confirmed before timeout")
        if status.error is not None:
            _kill_orbbec()
            return Err(f"disparity setup failed: {status.error}")

    cap.declare_ros2_topic(
        "robonix/primitive/camera/rgb",
        topic=rgb_topic, qos="best_effort",
    )
    cap.declare_ros2_topic(
        "robonix/primitive/camera/depth",
        topic=depth_topic, qos="best_effort",
    )

    # Start supervision only after bring-up succeeded; INIT has its own
    # first-frame sentinel and the watchdog must not race it.
    if not _watchdog_started:
        _watchdog_started = True
        threading.Thread(
            target=_watchdog_loop, args=(cfg,), daemon=True,
            name="orbbec-driver-watchdog",
        ).start()

    log.info("init complete: rgb=%s depth=%s + intrinsics=%s extrinsics=%s "
             "+ snapshot/depth_snapshot MCP exposed",
             rgb_topic, depth_topic, intrinsics_topic, extrinsics_topic)
    return Ok()


@cap.on_shutdown
def shutdown():
    _kill_orbbec()
    return Ok()


if __name__ == "__main__":
    cap.run()
