//! Functionality for interfacing with hardware devices and simulated bench equivalents.

#![allow(
    clippy::cast_possible_truncation,
    clippy::cast_precision_loss,
    clippy::cast_sign_loss,
    clippy::as_conversions,
    clippy::cast_possible_wrap,
    clippy::arithmetic_side_effects,
    dead_code
)]

use std::{
    error::Error,
    fs, io,
    path::Path,
    sync::Arc,
    time::{Duration, Instant},
};

use cubesat_protocol::{CpuTempData, FlightComputerCommands, TelemetryData, TelemetryEnvelope};
use image::{DynamicImage, Rgb, RgbImage};
use imageproc::drawing::{draw_filled_circle_mut, draw_filled_rect_mut};
use imageproc::rect::Rect;
use nalgebra::{Matrix3, Rotation3, Vector3};
use rand::{RngExt, rand_core::UnwrapErr, rngs::SysRng};
#[cfg(feature = "enable_hardware")]
use rppal::{
    gpio::{Gpio, OutputPin},
    pwm::{Channel, Polarity, Pwm},
};
use tokio::{
    sync::{mpsc, watch},
    task::JoinHandle,
    time,
};
use tracing::{debug, info, trace, warn};

use crate::{
    config::{LaserConfig, ServoConfig},
    vision::RawFrame,
};

const EMBEDDED_TARGET_PNG: &[u8] = include_bytes!("../target.png");

pub fn mock_temperature_sensor() -> f64 {
    UnwrapErr(SysRng).random_range(20.0..100.0)
}

pub fn temperature_sensor() -> Result<f64, io::Error> {
    let content = fs::read_to_string("/sys/class/thermal/thermal_zone0/temp")?;
    let raw_temp: f64 = content
        .trim()
        .parse()
        .map_err(|e| io::Error::new(io::ErrorKind::InvalidData, e))?;

    Ok(raw_temp / 1000.0)
}

pub fn spawn_temperature_monitor(
    telemetry_tx: mpsc::Sender<TelemetryEnvelope>,
    start_time: Instant,
) -> JoinHandle<()> {
    tokio::spawn(async move {
        let mut interval = time::interval(Duration::from_secs(3));

        loop {
            interval.tick().await;
            let temp = {
                #[cfg(feature = "enable_hardware")]
                {
                    match temperature_sensor() {
                        Ok(val) => val,
                        Err(e) => {
                            warn!("Failed to read hardware temperature sensor: {e}");
                            continue;
                        }
                    }
                }
                #[cfg(not(feature = "enable_hardware"))]
                {
                    mock_temperature_sensor()
                }
            };

            if temp < 80.0 {
                debug!("CPU Temp: {temp:.1}°C");
            } else {
                warn!("CPU temp high: {temp:.1}°C");
            }

            let msg = TelemetryEnvelope {
                uptime_ms: start_time.elapsed().as_millis(),
                data: TelemetryData::CpuTempSensor(CpuTempData { cpu_temp_c: temp }),
            };

            if telemetry_tx.send(msg).await.is_err() {
                warn!("Telemetry channel closed, shutting down temperature monitor.");
                break;
            }
        }
    })
}

pub trait Servo: Send {
    fn set_absolute(&mut self, angle: f32) -> Result<(), Box<dyn Error + Send + Sync>>;
    fn current_angle(&self) -> f32;
}

pub struct MockServo {
    current_angle: f32,
    config: ServoConfig,
}

impl MockServo {
    #[must_use]
    pub const fn new(config: ServoConfig) -> Self {
        Self {
            current_angle: 0.0,
            config,
        }
    }
}

impl Servo for MockServo {
    fn set_absolute(&mut self, angle: f32) -> Result<(), Box<dyn Error + Send + Sync>> {
        let clamped = angle.clamp(self.config.min_angle, self.config.max_angle);
        self.current_angle = clamped;

        let angle_range = self.config.max_angle - self.config.min_angle;
        let pulse_range = self.config.max_pulse_ms - self.config.min_pulse_ms;

        let pulse_ms = f64::mul_add(
            f64::from((clamped - self.config.min_angle) / angle_range),
            pulse_range,
            self.config.min_pulse_ms,
        );

        let duty_cycle = pulse_ms / 20.0;

        trace!(
            "Setting servo on pin {} to {:.1}° (Duty: {:.2}%)",
            self.config.pin,
            clamped,
            duty_cycle * 100.0
        );

        Ok(())
    }

    fn current_angle(&self) -> f32 {
        self.current_angle
    }
}

#[cfg(feature = "enable_hardware")]
pub struct PiServo {
    pwm: Pwm,
    config: ServoConfig,
    current_angle: f32,
}

#[cfg(feature = "enable_hardware")]
impl PiServo {
    pub fn new(
        channel: Channel,
        config: ServoConfig,
    ) -> Result<Self, Box<dyn Error + Send + Sync>> {
        let pwm = Pwm::with_frequency(channel, 50.0, 0.0, Polarity::Normal, true)?;

        Ok(Self {
            pwm,
            config,
            current_angle: 0.0,
        })
    }
}

#[cfg(feature = "enable_hardware")]
impl Servo for PiServo {
    fn set_absolute(&mut self, angle: f32) -> Result<(), Box<dyn Error + Send + Sync>> {
        let clamped = angle.clamp(self.config.min_angle, self.config.max_angle);
        self.current_angle = clamped;

        let angle_range = self.config.max_angle - self.config.min_angle;
        let pulse_range = self.config.max_pulse_ms - self.config.min_pulse_ms;

        let pulse_ms = f64::mul_add(
            f64::from((clamped - self.config.min_angle) / angle_range),
            pulse_range,
            self.config.min_pulse_ms,
        );

        let duty_cycle = pulse_ms / 20.0;

        trace!(
            "Setting servo on pin {} to {:.1}° (Duty: {:.2}%)",
            self.config.pin,
            clamped,
            duty_cycle * 100.0
        );
        self.pwm.set_duty_cycle(duty_cycle)?;

        Ok(())
    }

    fn current_angle(&self) -> f32 {
        self.current_angle
    }
}

/// Hardware abstraction for the Class 2 red dot laser GPIO switch.
///
/// Must default to `OFF` during startup and the pre-mission State of Health check.
pub trait Laser: Send {
    fn set_enabled(&mut self, enabled: bool) -> Result<(), Box<dyn Error + Send + Sync>>;
    fn is_enabled(&self) -> bool;
}

pub struct MockLaser {
    pin: u8,
    enabled: bool,
}

impl MockLaser {
    #[must_use]
    pub fn new(config: LaserConfig) -> Self {
        info!(
            "Initializing mock laser on GPIO {} (initial state: {})",
            config.pin,
            if config.default_enabled { "ON" } else { "OFF" }
        );
        Self {
            pin: config.pin,
            enabled: config.default_enabled,
        }
    }
}

impl Laser for MockLaser {
    fn set_enabled(&mut self, enabled: bool) -> Result<(), Box<dyn Error + Send + Sync>> {
        if self.enabled != enabled {
            self.enabled = enabled;
            info!(
                "Mock laser on GPIO {} -> {}",
                self.pin,
                if enabled { "ON" } else { "OFF" }
            );
        }
        Ok(())
    }

    fn is_enabled(&self) -> bool {
        self.enabled
    }
}

#[cfg(feature = "enable_hardware")]
pub struct PiLaser {
    output_pin: OutputPin,
    pin_num: u8,
    enabled: bool,
}

#[cfg(feature = "enable_hardware")]
impl PiLaser {
    pub fn new(config: LaserConfig) -> Result<Self, Box<dyn Error + Send + Sync>> {
        let gpio = Gpio::new()?;
        let pin = gpio.get(config.pin)?;
        let output_pin = if config.default_enabled {
            pin.into_output_high()
        } else {
            pin.into_output_low()
        };
        info!(
            "Initialized hardware laser on GPIO {} (initial state: {})",
            config.pin,
            if config.default_enabled { "ON" } else { "OFF" }
        );
        Ok(Self {
            output_pin,
            pin_num: config.pin,
            enabled: config.default_enabled,
        })
    }
}

#[cfg(feature = "enable_hardware")]
impl Laser for PiLaser {
    fn set_enabled(&mut self, enabled: bool) -> Result<(), Box<dyn Error + Send + Sync>> {
        if enabled {
            self.output_pin.set_high();
        } else {
            self.output_pin.set_low();
        }
        if self.enabled != enabled {
            self.enabled = enabled;
            info!(
                "Hardware laser on GPIO {} -> {}",
                self.pin_num,
                if enabled { "ON" } else { "OFF" }
            );
        }
        Ok(())
    }

    fn is_enabled(&self) -> bool {
        self.enabled
    }
}

/// Inter-board link to the Flight Computer (Command MCU) for horizontal attitude control.
pub trait FlightComputer: Send {
    fn send_command(
        &mut self,
        cmd: FlightComputerCommands,
    ) -> Result<(), Box<dyn Error + Send + Sync>>;
}

#[derive(Default)]
pub struct MockFlightComputer {
    accumulated_yaw_deg: f32,
}

impl MockFlightComputer {
    #[must_use]
    pub const fn new() -> Self {
        Self {
            accumulated_yaw_deg: 0.0,
        }
    }

    #[must_use]
    pub const fn accumulated_yaw_deg(&self) -> f32 {
        self.accumulated_yaw_deg
    }
}

impl FlightComputer for MockFlightComputer {
    fn send_command(
        &mut self,
        cmd: FlightComputerCommands,
    ) -> Result<(), Box<dyn Error + Send + Sync>> {
        match cmd {
            FlightComputerCommands::RelativeYaw { delta_deg } => {
                self.accumulated_yaw_deg += delta_deg;
                trace!(
                    "FC relative yaw command: {delta_deg:+.2}° (cumulative: {:+.2}°)",
                    self.accumulated_yaw_deg
                );
            }
            FlightComputerCommands::YawRight => {
                self.accumulated_yaw_deg += 5.0;
                info!("Forwarded manual YawRight command to Flight Computer");
            }
        }
        Ok(())
    }
}

/// Converts a `DynamicImage` into an `RgbImage` by alpha-compositing transparent pixels onto white.
#[must_use]
pub fn decode_rgba_over_white(img: &DynamicImage) -> RgbImage {
    let rgba = img.to_rgba8();
    let (width, height) = rgba.dimensions();
    let mut rgb = RgbImage::new(width, height);
    for (px_x, px_y, px) in rgba.enumerate_pixels() {
        let [red, green, blue, alpha_u8] = px.0;
        let alpha = u16::from(alpha_u8);
        let inv = 255_u16.saturating_sub(alpha);
        let blend = |chan: u8| -> u8 { ((u16::from(chan) * alpha + 255_u16 * inv) / 255) as u8 };
        rgb.put_pixel(px_x, px_y, Rgb([blend(red), blend(green), blend(blue)]));
    }
    rgb
}

/// Loads the target image from `test_image_path` if it exists on disk, falling back to the
/// compiled-in `target.png`.
pub fn load_target_image(test_image_path: &str) -> Result<RgbImage, image::ImageError> {
    let candidates = [
        test_image_path,
        "crates/cubesat-sat-control/target.png",
        "target.png",
    ];
    for candidate in candidates {
        if !candidate.is_empty()
            && Path::new(candidate).exists()
            && let Ok(img) = image::open(candidate)
        {
            return Ok(decode_rgba_over_white(&img));
        }
    }
    let embedded = image::load_from_memory(EMBEDDED_TARGET_PNG)?;
    Ok(decode_rgba_over_white(&embedded))
}

/// Parameters describing the 3D position and orientation of the flat target card on a wall 2m away.
#[derive(Debug, Clone, Copy)]
pub struct WallTargetPose {
    /// Horizontal offset along the wall in meters (`+X` right).
    pub x_m: f64,
    /// Vertical offset on the wall in meters (`-Y` above camera centerline, `+Y` below).
    pub y_m: f64,
    /// Distance from camera to wall plane center in meters (nominally `2.0`).
    pub wall_distance_m: f64,
    /// Physical side length of the square target card in meters.
    pub card_size_m: f64,
    /// Yaw angle of the wall normal relative to the camera optical axis in radians (induces horizontal foreshortening).
    pub wall_yaw_rad: f64,
    /// Pitch angle of the wall normal relative to the camera optical axis in radians (induces vertical foreshortening).
    pub wall_pitch_rad: f64,
    /// Roll angle of the suspended `CubeSat` relative to the wall horizon in radians.
    pub camera_roll_rad: f64,
}

fn bilerp_channel(c00: u8, c10: u8, c01: u8, c11: u8, fx: f64, fy: f64) -> u8 {
    let top = f64::from(c00).mul_add(1.0 - fx, f64::from(c10) * fx);
    let bot = f64::from(c01).mul_add(1.0 - fx, f64::from(c11) * fx);
    top.mul_add(1.0 - fy, bot * fy).round().clamp(0.0, 255.0) as u8
}

/// Projects `target_rgb` onto a `canvas_width x canvas_height` pinhole camera image using an exact
/// 3D-to-2D planar homography for a target mounted on a flat wall.
///
/// Returns the rendered canvas and the exact projected pixel coordinate `(u, v)` of a given
/// texture point `tex_point` (e.g., the bullseye center).
#[must_use]
pub fn render_planar_wall_frame(
    target_rgb: &RgbImage,
    canvas_width: u32,
    canvas_height: u32,
    diagonal_fov_deg: f64,
    pose: &WallTargetPose,
    tex_point: (f64, f64),
) -> (RgbImage, (f32, f32)) {
    let mut canvas = RgbImage::from_pixel(canvas_width, canvas_height, Rgb([255, 255, 255]));
    let tex_w = f64::from(target_rgb.width());
    let tex_h = f64::from(target_rgb.height());

    let w_f = f64::from(canvas_width);
    let h_f = f64::from(canvas_height);
    let cx = w_f * 0.5;
    let cy = h_f * 0.5;
    let half_diag = 0.5 * w_f.hypot(h_f);
    let focal_px = half_diag / (0.5 * diagonal_fov_deg.to_radians()).tan();

    let k_mat = Matrix3::new(focal_px, 0.0, cx, 0.0, focal_px, cy, 0.0, 0.0, 1.0);

    let rot =
        Rotation3::from_euler_angles(pose.wall_pitch_rad, pose.wall_yaw_rad, pose.camera_roll_rad);
    let e_x = rot * Vector3::new(1.0, 0.0, 0.0);
    let e_y = rot * Vector3::new(0.0, 1.0, 0.0);
    let center_3d = Vector3::new(0.0, 0.0, pose.wall_distance_m) + e_x * pose.x_m + e_y * pose.y_m;

    let scale_u = pose.card_size_m / tex_w.max(1.0);
    let scale_v = pose.card_size_m / tex_h.max(1.0);
    let top_left_3d = center_3d - e_x * (0.5 * pose.card_size_m) - e_y * (0.5 * pose.card_size_m);

    let col1 = e_x * scale_u;
    let col2 = e_y * scale_v;
    let col3 = top_left_3d;

    let homography = k_mat * Matrix3::from_columns(&[col1, col2, col3]);

    let project = |u_t: f64, v_t: f64| -> (f64, f64) {
        let p = homography * Vector3::new(u_t, v_t, 1.0);
        let z = p.z.max(1e-6);
        (p.x / z, p.y / z)
    };

    let corners = [
        project(0.0, 0.0),
        project(tex_w, 0.0),
        project(tex_w, tex_h),
        project(0.0, tex_h),
    ];

    let min_x = corners
        .iter()
        .map(|c| c.0.floor())
        .fold(f64::INFINITY, f64::min)
        .clamp(0.0, w_f - 1.0) as u32;
    let max_x = corners
        .iter()
        .map(|c| c.0.ceil())
        .fold(f64::NEG_INFINITY, f64::max)
        .clamp(0.0, w_f - 1.0) as u32;
    let min_y = corners
        .iter()
        .map(|c| c.1.floor())
        .fold(f64::INFINITY, f64::min)
        .clamp(0.0, h_f - 1.0) as u32;
    let max_y = corners
        .iter()
        .map(|c| c.1.ceil())
        .fold(f64::NEG_INFINITY, f64::max)
        .clamp(0.0, h_f - 1.0) as u32;

    if let Some(h_inv) = homography.try_inverse() {
        let tex_limit_x = target_rgb.width().saturating_sub(1);
        let tex_limit_y = target_rgb.height().saturating_sub(1);
        let step_x = h_inv * Vector3::new(1.0, 0.0, 0.0);

        for py in min_y..=max_y {
            let mut q = h_inv * Vector3::new(f64::from(min_x) + 0.5, f64::from(py) + 0.5, 1.0);
            for px in min_x..=max_x {
                let q_curr = q;
                q += step_x;
                if q_curr.z <= 1e-6 {
                    continue;
                }
                let inv_z = 1.0 / q_curr.z;
                let tu = q_curr.x * inv_z;
                let tv = q_curr.y * inv_z;
                if tu < 0.0 || tv < 0.0 || tu >= tex_w - 1.0 || tv >= tex_h - 1.0 {
                    continue;
                }

                let x0 = (tu.floor() as u32).min(tex_limit_x);
                let y0 = (tv.floor() as u32).min(tex_limit_y);
                let x1 = (x0 + 1).min(tex_limit_x);
                let y1 = (y0 + 1).min(tex_limit_y);
                let fx = tu - f64::from(x0);
                let fy = tv - f64::from(y0);

                let [r00, g00, b00] = target_rgb.get_pixel(x0, y0).0;
                let [r10, g10, b10] = target_rgb.get_pixel(x1, y0).0;
                let [r01, g01, b01] = target_rgb.get_pixel(x0, y1).0;
                let [r11, g11, b11] = target_rgb.get_pixel(x1, y1).0;

                let out = [
                    bilerp_channel(r00, r10, r01, r11, fx, fy),
                    bilerp_channel(g00, g10, g01, g11, fx, fy),
                    bilerp_channel(b00, b10, b01, b11, fx, fy),
                ];
                canvas.put_pixel(px, py, Rgb(out));
            }
        }
    }

    let (proj_u, proj_v) = project(tex_point.0, tex_point.1);
    (canvas, (proj_u as f32, proj_v as f32))
}

/// Stamps a crisp Version-1 (21x21) QR fiducial marker into the top-right fiducial box of the
/// simulated target card if the loaded image's placeholder QR sketch is not decodable by `rqrr`.
pub fn ensure_decodable_mock_fiducial_qr(card: &mut RgbImage) {
    let gray = image::imageops::grayscale(card);
    let mut prep = rqrr::PreparedImage::prepare(gray);
    if !prep.detect_grids().is_empty() {
        return;
    }

    if card.width() < 500 || card.height() < 500 {
        return;
    }

    let mut grid = [[false; 21]; 21];
    let mut place_finder = |ox: usize, oy: usize| {
        for (dy, row) in grid.iter_mut().skip(oy).take(7).enumerate() {
            for (dx, cell) in row.iter_mut().skip(ox).take(7).enumerate() {
                let outer = dx == 0 || dx == 6 || dy == 0 || dy == 6;
                let inner = (2..=4).contains(&dx) && (2..=4).contains(&dy);
                *cell = outer || inner;
            }
        }
    };
    place_finder(0, 0);
    place_finder(14, 0);
    place_finder(0, 14);

    for idx in 8..=12 {
        let bit = idx % 2 == 0;
        if let Some(cell) = grid.get_mut(6).and_then(|r| r.get_mut(idx)) {
            *cell = bit;
        }
        if let Some(cell) = grid.get_mut(idx).and_then(|r| r.get_mut(6)) {
            *cell = bit;
        }
    }
    if let Some(cell) = grid.get_mut(13).and_then(|r| r.get_mut(8)) {
        *cell = true;
    }
    for (row_idx, grid_row) in grid.iter_mut().enumerate().take(20).skip(9) {
        for (col_idx, cell) in grid_row.iter_mut().enumerate().take(20).skip(9) {
            *cell = ((row_idx * 5 + col_idx * 3) % 4) == 0;
        }
    }

    draw_filled_rect_mut(
        card,
        Rect::at(376, 8).of_size(122, 122),
        Rgb([255, 255, 255]),
    );
    let scale: i32 = 4;
    let origin_x: i32 = 395;
    let origin_y: i32 = 27;
    for (ry, row) in grid.iter().enumerate() {
        for (cx, &is_black) in row.iter().enumerate() {
            if is_black {
                draw_filled_rect_mut(
                    card,
                    Rect::at(
                        origin_x + (cx as i32) * scale,
                        origin_y + (ry as i32) * scale,
                    )
                    .of_size(scale as u32, scale as u32),
                    Rgb([0, 0, 0]),
                );
            }
        }
    }
}

/// Spawns a simulated camera feed modeling the UKSEDS target mounted on a wall 2m away.
///
/// The target is positioned at a non-zero vertical offset (above/below the camera) and moves
/// **horizontally only**, undergoing 3D planar foreshortening as viewing angle and tether sway vary.
pub fn spawn_camera_feed(tx: watch::Sender<RawFrame>, test_image_path: &str) -> JoinHandle<()> {
    let mut target_rgb = match load_target_image(test_image_path) {
        Ok(img) => img,
        Err(e) => {
            warn!("Failed to load target image ({test_image_path}): {e}");
            return tokio::spawn(async {});
        }
    };
    ensure_decodable_mock_fiducial_qr(&mut target_rgb);

    let canvas_width: u32 = 1280;
    let canvas_height: u32 = 720;
    let tex_center = (
        f64::from(target_rgb.width()) * 0.5,
        f64::from(target_rgb.height()) * 0.5,
    );

    let target_arc = Arc::new(target_rgb);

    tokio::spawn(async move {
        let mut interval = time::interval(Duration::from_millis(33));
        let mut tick_counter: f64 = 0.0;
        let mut frame_count: u64 = 0;

        // Target sits above the camera centerline (-0.22m on the 2.0m wall) and slides horizontally only.
        let vertical_offset_m: f64 = -0.22;

        loop {
            interval.tick().await;
            tick_counter += 0.03;
            frame_count += 1;

            let horizontal_pos_m = 0.72 * (tick_counter * 0.7).sin();
            let pose = WallTargetPose {
                x_m: horizontal_pos_m,
                y_m: vertical_offset_m,
                wall_distance_m: 2.0,
                card_size_m: 0.95,
                // Oblique viewing angles + gentle suspended-CubeSat sway induce realistic planar distortion
                wall_yaw_rad: 0.32 * (tick_counter * 0.45).cos(),
                wall_pitch_rad: 0.08_f64.mul_add((tick_counter * 0.3).sin(), 0.22),
                camera_roll_rad: 0.06 * (tick_counter * 0.25).sin(),
            };

            let card_ref = Arc::clone(&target_arc);
            let tick = tick_counter;
            let f_num = frame_count;
            let Ok(canvas) = tokio::task::spawn_blocking(move || {
                let (mut canvas, _) = render_planar_wall_frame(
                    &card_ref,
                    canvas_width,
                    canvas_height,
                    100.0,
                    &pose,
                    tex_center,
                );

                let cycle = f_num % 300;
                #[allow(clippy::match_same_arms)]
                let laser_visible = match cycle {
                    50 | 51 => false,
                    80 => false,
                    110..=140 => cycle % 4 < 2,
                    180..=220 => false,
                    _ => true,
                };

                if laser_visible {
                    let laser_x =
                        180.0f64.mul_add((tick * 0.9).cos(), f64::from(canvas_width) / 2.0) as i32;
                    let laser_y =
                        90.0f64.mul_add((tick * 0.9).sin(), f64::from(canvas_height) * 0.42) as i32;

                    draw_filled_circle_mut(&mut canvas, (laser_x, laser_y), 4, Rgb([255, 0, 0]));
                }
                canvas
            })
            .await
            else {
                warn!("Mock camera render task failed");
                continue;
            };

            let frame = RawFrame {
                image: Arc::new(canvas),
            };

            if tx.send(frame).is_err() {
                warn!("CV Pipeline disconnected, shutting down camera feed.");
                break;
            }
        }
    })
}
