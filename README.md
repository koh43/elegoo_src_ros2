# ELEGOO Smart Robot Car — ROS 2 Nodes

![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy-22314e?logo=ros)
![Ubuntu](https://img.shields.io/badge/Ubuntu-24.04-orange?logo=ubuntu)
![Python](https://img.shields.io/badge/Python-3.12-blue?logo=python)
![License](https://img.shields.io/badge/License-MIT-green)

ROS 2 (Jazzy) Python package for the ELEGOO Smart Robot Car V4: sensor publishing from the ESP32 Wi-Fi bridge, `cmd_vel` driving, camera publishing with rectification, and autonomous behaviors — teach-and-repeat route following and Bug-algorithm mapping captures.

> Depends on [`elegoo_src_ros2_interfaces`](https://github.com/koh43/elegoo_src_ros2_interfaces) for custom messages and on the firmware in [`elegoo_src_base`](https://github.com/koh43/elegoo_src_base).

## System overview

```mermaid
flowchart LR
    FW[Uno + ESP32-S3 firmware] -->|UDP 9750 / HTTP| RAW[pub_serial_raw]
    RAW --> FILT[pub_serial_filt<br/>Kalman + Madgwick]
    CAM[ESP32 camera] --> PC[pub_cam_raw / rect]
    CMD[pub_serial_cmd] -->|UDP drive:| FW
    TR[teach_repeat / bug_capture] -->|cmd_vel| CMD
    PC --> TR
    FILT --> TR
```

## Quick start

Requirements: Ubuntu 24.04 with ROS 2 Jazzy (or the Docker workspace in [`elegoo_src_ros2_ws`](https://github.com/koh43/elegoo_src_ros2_ws)), plus Python packages `opencv`, `scipy`, `filterpy`, and `ahrs`.

```bash
# Build this package together with the interface package
colcon build --symlink-install \
  --paths ../elegoo_src_ros2_interfaces ../elegoo_src_ros2
source install/setup.bash

# Sensors + driving (raw IMU/US/voltage/line tracker, filtered IMU, cmd_vel)
ros2 launch elegoo_src_ros2 pub_serial.py

# Camera (raw image + CameraInfo, rectified image)
ros2 launch elegoo_src_ros2 pub_cam.py
```

> The package is normally cloned next to the workspace, not inside `src/`, hence `--paths`. With `--symlink-install`, edits to `.py` files take effect without rebuilding.

## Nodes

| Node | Description | Status |
|---|---|---|
| `pub_serial_raw` | Non-blocking UDP telemetry listener; publishes raw IMU / ultrasonic / voltage / line tracker. Covariance is estimated asynchronously from live samples; no blocking startup calibration | ✅ |
| `pub_serial_filt` | Kalman low-pass + Madgwick orientation filter → `filt/imu` | ✅ |
| `pub_serial_cmd` | Subscribes `cmd_vel`, sends `drive:L,R` over UDP. Sends stop at startup; **watchdog stops the car if no command arrives for 0.5 s** | ✅ |
| `pub_cam_raw` | ESP32 MJPEG capture in a dedicated thread (latest-frame slot, auto-reopen on failure) | ✅ |
| `pub_cam_raw_info` | Publishes `CameraInfo` from the calibration file (`espcam_calib_params.mat`, MATLAB struct) | ✅ |
| `pub_cam_rect` | Undistorts with `getOptimalNewCameraMatrix` and crops to the ROI | ⚠️ Published rectified `K` does not adjust for the ROI crop (known; use the corrected intrinsics below for mapping) |
| `pub_cam_vo` | Frame-to-frame visual odometry experiment | ⚠️ **Experimental only** — measured pose drift on a stationary car is severe; not used for navigation |
| `teach_record` | Records ORB keyframes + descriptors + per-frame commands (`meta.json`). Saves only while the car is commanded to move | ✅ |
| `teach_repeat` | Follows a recorded route by continuous visual servoing: lookahead steering (next keyframe used only when it matches at least as strongly), IMU yaw damping, ultrasonic guard (spin away below 0.5 m), and meta-driven pivot segments for recorded in-place turns | ✅ |
| `bug_capture` | Bug-algorithm perimeter driving for mapping. Stream mode drives two gyro-guided loops while an external `ros2 bag` records; sparse mode saves selected frames + sidecar metadata | ✅ |
| `teleop_keys` | Terminal WASD teleoperation publishing `cmd_vel` | ✅ (needs a terminal at the host) |
| `cap_calib_imgs` | Calibration image capture helper | ⚠️ Currently broken (typo in `ros2_utils` call) — unused |

### Topics

| Topic | Type | Notes |
|---|---|---|
| `/arduino/serial/raw/imu` | `sensor_msgs/Imu` | Firmware-calibrated; acceleration includes gravity |
| `/arduino/serial/filt/imu` | `sensor_msgs/Imu` | Orientation from Madgwick filter |
| `/arduino/serial/raw/ultrasonic` | `elegoo_src_ros2_interfaces/Ultrasonic` | Published only when an echo returns (< ~2 m) |
| `/arduino/serial/raw/voltage` | `elegoo_src_ros2_interfaces/Voltage` | Battery voltage |
| `/arduino/serial/raw/linetracker` | `elegoo_src_ros2_interfaces/LineTracker` | L/M/R line tracker values |
| `/arduino/serial/cmd_vel` | `geometry_msgs/Twist` | Drive commands (see scaling below) |
| `/espcam/rect/image_color` | `sensor_msgs/CompressedImage` | Rectified camera frames (460×349) used by teach nodes |

### Command scaling — read before tuning

The wrapper constants `max_linear = 0.5` and `max_angular = 1.0` are **nominal placeholders**, not measurements. Measured on the car (fresh battery ≈ 8.2 V):

| Command | Measured |
|---|---|
| linear 0.06 | 0.081 m/s |
| linear 0.10 | 0.161 m/s |
| pivot 0.10 | 0 rad/s — **dead zone: no motion from a stop** |
| pivot 0.15 | 0.32 rad/s |
| pivot 0.25 | 1.53 rad/s |
| pivot 0.35 | 2.46 rad/s |

Drivers in this repo are tuned in these command units with feedback (gyro / ultrasonic / vision), so they work despite the placeholder scale. If you change the scale constants, expect to retune every gain.

Pivot-from-stop needs |angular| ≳ 0.13 to move at all; the drivers jump straight to ≥ 0.24 on turn entry for this reason.

## Teach & repeat

```bash
# 1. Drive while recording (keyframe route saved to ~/elegoo_routes/route1 by default)
ros2 run elegoo_src_ros2 teach_record

# 2. Later: place the car at the recorded start pose and replay
ros2 run elegoo_src_ros2 teach_repeat
```

Parameters live in the wrapper files (`elegoo_src_ros2/espcam/teach_*.py`); route directory, speed, gains, and guard distance are set there. Tested configurations complete straight and single-90°-turn routes. Completion is match-based, so end pose is approximate (frame-difference ≈ 40 in tests).

## Mapping captures (Bug)

`bug_capture` drives Bug-style perimeter loops with gyro-measured 90° turns and wall-stop distances from the ultrasonic sensor, recording synchronously with the IMU/ultrasonic/`cmd_vel` streams for offline reconstruction. Sparse mode instead saves selected JPG frames with a `meta.jsonl` sidecar (state, leg, gyro, match counts). Stream mode is the default in the wrapper.

## Camera calibration for mapping

Rectified frames are 460×349 (ROI crop from 640×480). For COLMAP-style reconstruction from these frames, the corrected pinhole prior is:

```
fx = 242.72   fy = 245.63   cx = 240.23   cy = 168.83
```

(not the raw `.mat` values — those describe the uncropped sensor image).

## Repository layout

| Path | Contents |
|---|---|
| `elegoo_src_ros2/` | Entry-point wrappers: node parameters, `main()` |
| `nodes/` | Implementations: `serial/`, `espcam/`, `misc/` |
| `launch/` | `pub_serial.py`, `pub_cam.py` |
| `utils/` | Shared helpers (camera init, ROS utils) |

## Known limitations

- No wheel encoders: speed is open-loop PWM and drifts with battery voltage and surface. There is a hard repeatability ceiling.
- IMU-only heading drifts (no compass); `filt/imu` yaw is short-term only.
- The ultrasonic sensor cannot see low objects below its beam cone at close range; the 0.5 m guard threshold exists for this reason. Do not lower it.
- `pub_cam_vo` pose estimates drift badly (see table) — included for reference only.
- Rectified `CameraInfo.K` ignores the ROI crop (see table). Teach nodes do not use `K`; mapping should use the corrected prior above.

## License

MIT — see [LICENSE](LICENSE).
