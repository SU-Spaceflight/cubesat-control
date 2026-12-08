# CubeSat-Control

Flight and ground control software workspace for a 3U CubeSat targeting and telemetry system designed to run on a Raspberry Pi Compute Module 4 (CM4).

For architectural and protocol details, refer to [docs/SPEC.md](docs/SPEC.md).

To enable the repository pre-commit hook (`rustfmt` + zero-warning `clippy`), run:

```bash
git config core.hooksPath .githooks
```

## Workspace Crates

- **`crates/cubesat-protocol`** — Shared wire types (`TelemetryEnvelope`, `CommandEnvelope`, `SystemCommands`, `FlightComputerCommands`, `GimbalCommands`) and length-prefixed `postcard` codecs.
- **`crates/cubesat-sat-control`** — On-Board Computer (OBC) controller: pure-Rust computer vision (concentric-ellipse bullseye detection with QR planar-homography confirmation/backup), PID + geometric targeting loop, command arbiter with laser-OFF startup safety interlock, hardware/mock abstractions, and `quinn` QUIC client.
- **`crates/cubesat-ground-control`** — Ground Control Station crate (in development).

## Prerequisites & Dependencies

### Option A: Nix (Recommended)

[flake.nix](flake.nix) provides a reproducible development shell and static `musl` binary derivations for both `x86_64-linux` and `aarch64-linux` (no system OpenCV, Clang, or C++ runtime libraries required):

```bash
nix develop
```

### Option B: Native Rust Toolchain

Because computer vision and QUIC transport are implemented in pure Rust (`image`, `imageproc`, `nalgebra`, `rqrr`, `quinn`, `rustls`/`ring`), only a modern Rust toolchain (Edition 2024 / nightly or stable supporting Edition 2024) and basic C compiler (`cc` for `ring`) are required.

## Running & Testing Locally

Run the full workspace test suite:

```bash
cargo test --workspace
```

Run the satellite controller in simulated bench mode (uses a 3D planar-distorted simulated wall target 2m away with cyclic red laser dropouts and mock servos/laser/flight-computer):

```bash
# Standard run (from workspace root)
cargo run -p cubesat-sat-control --release

# Run with verbose logging
RUST_LOG=debug cargo run -p cubesat-sat-control --release
RUST_LOG=trace cargo run -p cubesat-sat-control --release
```

Logs are mirrored to daily rotating files in `./log/*.flight_system.log` at `debug` level, while console output follows `RUST_LOG` (defaulting to `info`).

> [!IMPORTANT]
> **Laser Safety Default:** On startup, the laser GPIO interlock defaults to **`OFF`** (`default_enabled = false`) so the laser remains strictly unpowered during pre-mission State of Health checks until an explicit `SetLaserEnabled(true)` command is received.

## Configuration

Configuration types are defined in [crates/cubesat-sat-control/src/config.rs](crates/cubesat-sat-control/src/config.rs), with compiled-in defaults in [crates/cubesat-sat-control/config/config.toml](crates/cubesat-sat-control/config/config.toml).

Configuration layers are merged in order (later layers override earlier ones):
1. Compiled-in defaults (`crates/cubesat-sat-control/config/config.toml`)
2. Optional local `config/config.toml` file
3. Optional custom file path set via `SAT_CONFIG_PATH=/path/to/config.toml`
4. Environment variables prefixed with `SAT__`

Example override of Ground Control IP and port:

```bash
SAT__NETWORK__GROUND_STATION_IP="192.168.1.100" SAT__NETWORK__TELEMETRY_PORT="9095" \
  cargo run -p cubesat-sat-control --release
```

## Debugging CV & Recording Video

Both the live debug-frame dump and the single-image inspector render the input frame with an on-screen HUD legend and all five CV predictions overlaid:

- **Target ellipses** — lime green rotated ellipse curves fitted to the concentric rings
- **Target center** — bright green `+` crosshair
- **Laser** — cyan hollow targeting reticle (preserving the red laser pixels inside)
- **QR code** — orange 4-corner perspective polygon (`TL` corner marked) + center cross
- **Target center from QR** — magenta `X` + ring + projection vector from the QR code's 2D planar homography

### Live Annotated Frames (`save_debug_frames`)

To dump every processed CV frame to `./debug_frames/frame_XXXXX.jpg`:

```bash
cargo run -p cubesat-sat-control --release --features save_debug_frames
```

Render captured frames into an MP4 video with `ffmpeg`:

```bash
ffmpeg -framerate 30 -i debug_frames/frame_%05d.jpg -c:v libx264 -pix_fmt yuv420p cv_tracking_output.mp4
```

### Single-Image CV Inspection (`--inspect-image`)

To run the CV step on a single image file and write the annotated output image without starting the control/QUIC runtime:

```bash
cargo run -p cubesat-sat-control --release -- --inspect-image path/to/input.png cv_debug_output.png
```

## Static `musl` Builds & Raspberry Pi CM4 Deployment

Static zero-dependency Linux binaries can be built directly via Nix from an `x86_64-linux` or `aarch64-linux` host:

```bash
# Native static musl binary (mock hardware)
nix build .#cubesat-sat-control

# Cross-compiled aarch64 static musl binary (mock hardware, for simulation on ARM)
nix build .#cubesat-sat-control-aarch64

# Cross-compiled aarch64 static musl binary WITH Raspberry Pi hardware support (rppal PWM/GPIO + thermal sysfs)
nix build .#cubesat-sat-control-rpi

# Ground Control Station static musl binaries (native x86_64 and cross-compiled aarch64)
nix build .#cubesat-ground-control
nix build .#cubesat-ground-control-aarch64
```

Because the output binary in `./result/bin/cubesat-sat-control` is statically linked against `musl` and embeds default configuration, deploying to the Raspberry Pi CM4 requires copying only the single binary:

```bash
scp ./result/bin/cubesat-sat-control pi@{PI-IP-ADDRESS}:~/cubesat-sat-control
```
