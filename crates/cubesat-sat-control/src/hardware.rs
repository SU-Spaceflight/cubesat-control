//! Functionality for interfacing with hardware devices.

#![allow(
    clippy::cast_possible_truncation,
    clippy::as_conversions,
    clippy::cast_possible_wrap,
    clippy::arithmetic_side_effects,
    dead_code
)]

use std::{
    error::Error,
    fs, io,
    sync::Arc,
    time::{Duration, Instant},
};

use cubesat_protocol::{CpuTempData, TelemetryData, TelemetryEnvelope};
use image::{Rgb, RgbImage, imageops};
use imageproc::drawing::draw_filled_circle_mut;
use rand::{RngExt, rand_core::UnwrapErr, rngs::SysRng};
#[cfg(feature = "enable_hardware")]
use rppal::pwm::{Channel, Polarity, Pwm};
use tokio::{
    sync::{mpsc, watch},
    task::JoinHandle,
    time,
};
use tracing::{debug, trace, warn};

use crate::{config::ServoConfig, vision::RawFrame};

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

pub fn spawn_camera_feed(tx: watch::Sender<RawFrame>, test_image_path: &str) -> JoinHandle<()> {
    let Ok(loaded) = image::open(test_image_path) else {
        warn!("Failed to load static test image at {test_image_path}");
        return tokio::spawn(async {});
    };
    let target_rgb = loaded.to_rgb8();

    let base_width = f64::from(target_rgb.width());
    let base_height = f64::from(target_rgb.height());

    let canvas_width: u32 = 1280;
    let canvas_height: u32 = 720;

    tokio::spawn(async move {
        let mut interval = time::interval(Duration::from_millis(33));

        let mut x: i32 = 0;
        let mut y: i32 = 0;
        let mut dx: i32 = 8;
        let mut dy: i32 = 8;
        let mut tick_counter: f64 = 0.0;
        let mut frame_count: u64 = 0;

        loop {
            interval.tick().await;
            tick_counter += 0.05;
            frame_count += 1;

            let scale_x = 0.5f64.mul_add(tick_counter.sin().abs(), 0.5);
            let scale_y = 0.5f64.mul_add(tick_counter.cos().abs(), 0.5);

            #[allow(clippy::cast_sign_loss)]
            let current_w = ((base_width * scale_x).max(1.0) as u32).min(canvas_width);
            #[allow(clippy::cast_sign_loss)]
            let current_h = ((base_height * scale_y).max(1.0) as u32).min(canvas_height);

            x += dx;
            y += dy;

            let max_x = (canvas_width as i32 - current_w as i32).max(0);
            let max_y = (canvas_height as i32 - current_h as i32).max(0);

            if x <= 0 || x >= max_x {
                dx = -dx;
                x = x.clamp(0, max_x);
            }
            if y <= 0 || y >= max_y {
                dy = -dy;
                y = y.clamp(0, max_y);
            }

            let mut canvas =
                RgbImage::from_pixel(canvas_width, canvas_height, Rgb([255, 255, 255]));

            let squashed = imageops::resize(
                &target_rgb,
                current_w,
                current_h,
                imageops::FilterType::Triangle,
            );
            imageops::overlay(&mut canvas, &squashed, i64::from(x), i64::from(y));

            let cycle = frame_count % 300;
            #[allow(clippy::match_same_arms)]
            let laser_visible = match cycle {
                50 | 51 => false,
                80 => false,
                110..=140 => cycle % 4 < 2,
                180..=220 => false,
                _ => true,
            };

            if laser_visible {
                let laser_x = 150.0f64
                    .mul_add((tick_counter * 0.8).cos(), f64::from(canvas_width) / 2.0)
                    as i32;
                let laser_y = 150.0f64
                    .mul_add((tick_counter * 0.8).sin(), f64::from(canvas_height) / 2.0)
                    as i32;

                draw_filled_circle_mut(&mut canvas, (laser_x, laser_y), 4, Rgb([255, 0, 0]));
            }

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
