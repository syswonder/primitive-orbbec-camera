# orbbec_camera_rbnx

Robonix package wrapping the **Orbbec Gemini 330-series** (and other Orbbec) RGBD cameras. Owns the `primitive/camera/*` namespace. Exposes the camera's RGB + aligned-depth streams under generic contracts so that mapping, scene, and any vision skill can resolve topic names through atlas (no hardcoded `/camera/...` paths on the consumer side).

Uses the apt-installed `ros-humble-orbbec-camera` / `ros-humble-orbbec-description` packages — no source build needed.

## Capability surface

| Contract                                  | Mode      | Transport | Source / handler                                          |
| ----------------------------------------- | --------- | --------- | --------------------------------------------------------- |
| `robonix/lifecycle/driver`                | rpc       | gRPC      | implicit shared `Driver(CMD_INIT, config_json)` lifecycle |
| `robonix/primitive/camera/rgb`            | topic_out | ROS 2     | `/<cam>/color/image_raw` (sensor_msgs/Image)              |
| `robonix/primitive/camera/depth`          | topic_out | ROS 2     | `/<cam>/depth/image_raw` (sensor_msgs/Image, 16UC1)      |
| `robonix/primitive/camera/extrinsics`     | topic_out | ROS 2     | latched TransformStamped (TODO)                           |
| `robonix/primitive/camera/snapshot`       | rpc       | MCP       | one-shot RGB capture                                      |
| `robonix/primitive/camera/depth_snapshot` | rpc       | MCP       | one-shot depth capture (8-bit JPEG visualization)         |

## Driver-init lifecycle

`start.sh` only brings up the atlas bridge process. The bridge registers the
shared lifecycle Driver automatically; the package manifest must not declare
the deprecated camera-specific Driver contract. It then awaits
`Driver(CMD_INIT, config_json)`.

When `rbnx boot` invokes Init it passes the manifest's `config:` block as JSON. The handler parses config (camera name, model, profiles, depth_registration, IMU on/off), spawns `ros2 launch orbbec_camera orbbec_camera.launch.py …`, waits for the first frame on the configured RGB topic, declares `primitive/camera/{rgb, depth}` on atlas, and returns ok. Atlas only ever advertises endpoints we've confirmed are publishing.

## Layout

```
orbbec_camera_rbnx/
├── package_manifest.yaml
├── orbbec_camera/
│   └── main.py                    driver gRPC + lazy Init
├── scripts/
│   ├── build.sh                   rbnx codegen only (no colcon — apt-installed)
│   └── start.sh                   source ROS, exec atlas_bridge
└── .gitignore
```

## Config (passed via `Driver(CMD_INIT, config_json)`)

```json
{
  "camera_name":          "camera",
  "camera_model":         "gemini330_series",
  "color_profile":        "640x480x30",
  "depth_profile":        "640x480x30",
  "depth_registration":   true,
  "enable_color":         true,
  "enable_depth":         true,
  "enable_point_cloud":   false,
  "enable_imu":           false,
  "disparity_range_mode": -1,
  "disparity_search_offset": -1,
  "device_preset":        "",
  "serial_number":        "",
  "usb_port":             "",
  "sentinel_timeout_s":   30.0
}
```

Leave `device_preset` empty to use the upstream driver's working `Default`
preset. If set, it must be a named string preset rather than a numeric value.

On robots with more than one Orbbec camera, set either `serial_number` or
`usb_port` so the driver cannot bind a different camera due to USB enumeration
order. `usb_port` is the stable topology path reported by the Orbbec driver,
for example `2-3`.

### Gemini 330 disparity controls

`disparity_range_mode` and `disparity_search_offset` are optional controls for
Gemini 330-series cameras. Leave a key unset (or use `-1`) to keep the driver
default. When set, both values must be integers (or decimal integer strings):

- `disparity_range_mode`: `64`, `128`, or `256`.
- `disparity_search_offset`: integer from `0` through `127` inclusive (`0` is
  passed through, not treated as unset).

Smaller disparity ranges increase the minimum working distance and reduce
power; larger ranges reduce the minimum working distance at higher power. The
driver's disparity range-mode service accepts only these raw depth
resolutions: `1280x800`, `1280x720`, `640x400`, or `424x266`. When setting
`disparity_range_mode`, choose `depth_profile` accordingly, for example:

```json
{
  "depth_profile": "1280x720x15",
  "disparity_range_mode": 64,
  "disparity_search_offset": 45
}
```

Other raw depth profiles are rejected by the driver's disparity range-mode
service, even if color streaming works. Values outside the ranges above are
rejected by the primitive during startup with a descriptive error.

The validated values are passed to `gemini_330_series.launch.py`, and are also
confirmed at runtime: after the first RGB and depth frames arrive, the
primitive calls the driver's `set_disparity_range_mode` and
`set_disparity_search_offset` services under `/<camera_name>/`. Initialization
succeeds only when each configured control is acknowledged with the requested
value read back from the device. A rejection or timeout stops the driver and
fails initialization instead of silently keeping the default working range.
The controls are reapplied after a watchdog restart.

This runtime confirmation matters with `ros-humble-orbbec-camera` 2.10.7:
launching with `disparity_range_mode:=64` or `256` still starts the Gemini
336L at `128`, before the depth pipeline is ready. The runtime service then
successfully switches the device between `64`, `128`, and `256` at
`1280x720`. Note that `ros2 param get /<camera_name>/<camera_name>
disparity_range_mode` reports the launch parameter, not this runtime change;
the service response (device readback) is authoritative.

Supported `camera_model` values (from `/opt/ros/humble/share/orbbec_camera/config/`):
- `gemini330_series` — default, covers Gemini 335/336/330/335L/336L/330L/335Lg/335Le
- `gemini2`, `gemini2L`, `gemini210`
- `femto_bolt`, `femto_mega`, `femto`
- `astra2`, `astra`
- `gemini305`, `gemini345`, `gemini345_lg`, `gemini435_le`
- `lidar` — Pulsar ME450 / SL450

## Build / run standalone

```bash
bash scripts/build.sh
bash scripts/start.sh        # registers driver iface, waits for INIT
```

## Prerequisites

```bash
sudo apt install ros-humble-orbbec-camera ros-humble-orbbec-description
# Register udev rules (required for USB camera access)
sudo cp /opt/ros/humble/share/orbbec_camera/udev/99-obsensor-libusb.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
```

## License

Apache-2.0 (matches orbbec_camera upstream).
