# Architecture & Implementation Specification

## Workspace Structure

The repository is organized as a Cargo workspace with three crates:

- **`crates/cubesat-protocol`** — Shared wire schema (`serde` + `postcard`) and 4-byte big-endian length-prefixed framing helpers shared between the satellite On-Board Computer (OBC) and Ground Control (GC).
- **`crates/cubesat-sat-control`** — Satellite OBC flight application written on the asynchronous [Tokio](https://tokio.rs/) runtime for the Raspberry Pi Compute Module 4 (CM4).
- **`crates/cubesat-ground-control`** — Ground Control Station crate.

### `cubesat-sat-control` Modules

- `main.rs` — Application entrypoint. Initializes dual console + rotating-file `tracing` subscribers, loads layered configuration, instantiates real or mock hardware backends, and spawns all Tokio tasks.
- `config.rs` — Strongly-typed configuration schema (`SatelliteConfig`) covering network parameters, servo PWM ranges, laser GPIO interlock defaults, PID gains, and camera field-of-view.
- `arbiter.rs` — Central command arbiter (`spawn_command_arbiter`). Arbitrates between local autonomous targeting commands and remote Ground Control commands, enforcing independent runtime toggles for computer vision (`cv_enabled`), autonomous tracking (`tracking_enabled`), and Class 2 laser power (`laser_enabled`, defaulting to **`OFF`** on boot).
- `control.rs` — Closed-loop `PidController` and `spawn_targeting_computer` task. Converts CV target/laser coordinates into closed-loop PID trims, damped laser-dropout TTL holds, or open-loop geometric pointing angles.
- `hardware.rs` — Hardware traits (`Servo`, `Laser`, `FlightComputer`) with Raspberry Pi implementations (`PiServo`, `PiLaser`, sysfs CPU temperature sensor behind `--features enable_hardware`) and bench simulation equivalents (`MockServo`, `MockLaser`, `MockFlightComputer`, and a 3D planar-distorted simulated wall camera feed).
- `protocol.rs` — QUIC client (`quinn` + `rustls`/`ring`) handling automatic reconnection, outgoing telemetry streaming, and incoming `CommandEnvelope` dispatch to the Arbiter.
- `vision.rs` — Pure-Rust computer vision pipeline (`image`, `imageproc`, `nalgebra`, `rqrr`) running on `tokio::task::spawn_blocking`.

## Communication Protocol

Ground Control hosts a QUIC endpoint (default `127.0.0.1:8080`, ALPN `cubesat-gcs`, TLS 1.3). `cubesat-sat-control` connects as a QUIC client, retrying every 3 seconds when unreachable, with transport keep-alives every 3 seconds and a 12-second idle timeout.

Wire messages are encoded with **`postcard`** and framed on unidirectional QUIC byte streams with a 4-byte big-endian `u32` byte-length prefix (capped at `DEFAULT_MAX_FRAME_BYTES = 64 KiB`):

- **Satellite $\rightarrow$ GC (Telemetry):** Client opens a unidirectional stream and writes `TelemetryEnvelope { uptime_ms, data }`, where `TelemetryData` carries `CpuTempSensor`, `TargetingTelemetry`, `Camera`, or `System` payloads.
- **GC $\rightarrow$ Satellite (Commands):** GC opens unidirectional streams carrying `CommandEnvelope`:
  - `CommandEnvelope::System(SystemCommands)` — `Ping`, `Reboot`, `SetCvEnabled(bool)`, `SetLaserEnabled(bool)`
  - `CommandEnvelope::Flight(FlightComputerCommands)` — `YawRight`, `RelativeYaw { delta_deg: f32 }`
  - `CommandEnvelope::Gimbal(GimbalCommands)` — `TrimPan(f32)`, `TrimTilt(f32)`, `SetPan(f32)`, `SetTilt(f32)`, `ManualOverride { pan, tilt }`, `SetTrackingMode(bool)`

## Hardware & Hybrid Pointing Model

- **Camera (Mock & Planned Physical):**
  - The physical camera is mounted fixed relative to the CubeSat chassis, viewing a flat target wall 2m away where the target sits above or below camera elevation and moves **horizontally only**.
  - `spawn_camera_feed` simulates this 3D geometry via an exact pinhole planar homography (horizontal wall translation at $Z = 2.0\text{ m}$, vertical elevation offset, and oblique wall yaw/pitch/roll inducing planar foreshortening), overlaid with a cyclic red laser dot that periodically drops out to exercise PID TTL and geometric fallback modes.
- **Actuators & Inter-Board Link:**
  - **Vertical Fine Pointing:** 1-axis vertical gimbal servo controlled directly via PWM on the CM4 (`tilt_servo`).
  - **Horizontal Attitude Control:** Relative horizontal yaw deltas (`FlightComputerCommands::RelativeYaw`) are dispatched through the `FlightComputer` trait (`MockFlightComputer` in software; physical CAN bus bridge to the STM32 Command MCU planned). A `pan_servo` backend is also retained for 2-axis bench testing.
  - **Laser Safety Interlock:** Controlled via GPIO (`PiLaser` / `MockLaser`). Hard-defaults to `OFF` (`LOW`) at startup so the laser remains strictly unpowered during pre-mission State of Health checks until armed by Ground Control.
- **Thermal Monitoring:**
  - Reads `/sys/class/thermal/thermal_zone0/temp` every 3 seconds under `enable_hardware` (or generates simulated readings otherwise) without panicking on transient sysfs I/O errors.

## Async Concurrency & Channel Architecture

- **`watch` channels (`tokio::sync::watch`):** Hold only the newest value so slow consumers never accumulate latency queues:
  - `camera_tx -> cv_rx` (`RawFrame` at ~30 FPS): CV always processes the latest camera frame, dropping stale frames if a frame takes longer than 33 ms.
  - `cv_enabled_tx -> cv_enabled_rx` (`bool`): Allows the Arbiter to pause/resume CV processing immediately.
  - `targeting_tx -> targeting_rx` (`CvOutput`): Consumed immediately by `spawn_targeting_computer` and peeked every 10 seconds by `spawn_targeting_telemetry_watcher`.
- **`mpsc` channels (`tokio::sync::mpsc`):**
  - `command_tx -> command_rx` (`LocalCommand`): Aggregates autonomous pointing commands and remote QUIC commands into `spawn_command_arbiter`.
  - `telemetry_tx -> telemetry_rx` (`TelemetryEnvelope`): Aggregates subsystem telemetry into `run_quic_client`.

## Computer Vision & Targeting

### Computer Vision (`vision.rs`)

Because the target lies on a flat wall 2m away and may sit above or below the camera while moving horizontally, circular target rings experience **planar projective distortion** into rotated ellipses:

1. **Adaptive Dark-Stroke Segmentation:** Masks out strong red laser pixels (preventing a laser spot overlapping a ring from perturbing contour geometry) and computes an integral-image local adaptive threshold to handle uneven indoor lighting.
2. **Primary Concentric-Ellipse Bullseye Detection:** Extracts contours (`imageproc::contours::find_contours`), fits normalized 5-parameter rotated conics (`nalgebra`), rejects non-elliptical shapes (such as the square card border and QR finder boxes) via RMS radial residual and 8-octant angular coverage checks, and clusters $\ge 2$ concentric rings of distinct radii, weighting inner rings higher to minimize projective center shift.
3. **Supplementary / Backup Fiducial QR Homography (`rqrr`):**
   - **Confirmation:** When both bullseye rings and the top-right fiducial QR code are detected, solves the exact $3 \times 3$ planar homography from the QR's 4 corners, confirms that the bullseye lies at the expected down-and-left planar offset, and refines the local QR-to-bullseye scale ratio online.
   - **Occlusion Backup:** If an object passes in front of the concentric rings while the top-right QR code remains visible, projects the bullseye center directly through the current frame's QR planar homography.
4. **Motion Filtering:** Applies exponential smoothing ($\alpha = 0.8$) for frame-to-frame displacements below `100 px`, while allowing instant jumps above `100 px`.

### Targeting Loop (`control.rs`)

- **Closed-Loop PID (`target` + `laser` visible):** Runs pan and tilt PID controllers on pixel error `(target - laser)` and emits `LocalCommand::AutoTrim`.
- **Laser Dropout TTL (`target` visible, `laser` lost `< 500 ms`):** Emits damped hold trims from the last valid PID step to avoid actuator thrashing across 1–2 frame laser flickers.
- **Open-Loop Geometric Fallback (`laser` OFF or lost `>= 500 ms`):** Resets PID integrals and computes direct angular offsets from the active frame's optical center (`LocalCommand::AutoPointGeometric`), keeping the vertical gimbal servo pointed cleanly at the target's elevation angle without integral windup.

## Raspberry Pi Deployment (`systemd`)

```ini
[Unit]
Description=CubeSat OBC Targeting & Telemetry Controller
After=multi-user.target network-online.target
Wants=network-online.target

[Service]
Type=simple
User=pi
ExecStart=/home/pi/cubesat-sat-control
WorkingDirectory=/home/pi

Restart=always
RestartSec=1
StartLimitIntervalSec=0

Nice=-10
IOSchedulingClass=realtime

[Install]
WantedBy=multi-user.target
```

## Planned Follow-Up Work

- Physical camera frame capture (`libcamera` / V4L2) and wide-FOV lens distortion calibration.
- Physical SocketCAN transport for `FlightComputer` (`CM4 <-> STM32 Command MCU`).
- Non-blocking offline telemetry persistence and multi-stage `NetworkManager` Wi-Fi watchdog.
