//! The main entry point for the `CubeSat` satellite controller.
//!
//! This application is built on the Tokio asynchronous runtime. The `main` module
//! is responsible for initializing system-wide configurations, instantiating shared
//! state, and orchestrating the various background tasks that make up the
//! satellite's operating system.

use std::sync::Arc;
use std::time::Instant;

use ::config::{Config, Environment, File};
use cubesat_protocol::TelemetryEnvelope;
use image::RgbImage;
use tokio::sync;
use tracing::info;
use tracing::level_filters::LevelFilter;
use tracing_appender::rolling::Rotation;
use tracing_subscriber::layer::SubscriberExt;
use tracing_subscriber::{EnvFilter, Layer};

use crate::arbiter::{LocalCommand, spawn_command_arbiter};
use crate::config::SatelliteConfig;
use crate::control::spawn_targeting_computer;
#[cfg(not(feature = "enable_hardware"))]
use crate::hardware::{MockServo, Servo, spawn_camera_feed, spawn_temperature_monitor};
#[cfg(feature = "enable_hardware")]
use crate::hardware::{PiServo, Servo, spawn_camera_feed, spawn_temperature_monitor};
use crate::protocol::run_quic_client;
use crate::vision::{CvOutput, RawFrame, spawn_cv_pipeline, spawn_targeting_telemetry_watcher};

mod arbiter;
mod config;
mod control;
mod hardware;
mod protocol;
mod vision;

#[tokio::main]
async fn main() {
    // Logging setup
    #[allow(clippy::expect_used)]
    let file_appender = tracing_appender::rolling::Builder::new()
        .rotation(Rotation::DAILY)
        .filename_suffix("flight_system.log")
        .build("log")
        .expect("Failed to initialize rolling file appender");

    let (non_blocking_writer, _guard) = tracing_appender::non_blocking(file_appender);

    let console_filter = EnvFilter::builder()
        .with_default_directive(LevelFilter::INFO.into())
        .from_env_lossy();

    let console_layer = tracing_subscriber::fmt::layer()
        .with_writer(std::io::stdout)
        .with_filter(console_filter);

    let file_layer = tracing_subscriber::fmt::layer()
        .with_writer(non_blocking_writer)
        .with_ansi(false)
        .with_filter(LevelFilter::DEBUG);

    let subscriber = tracing_subscriber::registry()
        .with(console_layer)
        .with(file_layer);

    #[allow(clippy::expect_used)]
    tracing::subscriber::set_global_default(subscriber)
        .expect("Unable to create tracing subscriber");

    // Config setup
    // Override config values at runtime via environment variables with `SAT__` prefix,
    // e.g. `SAT__NETWORK__GROUND_STATION_IP="192.168.1.100" cargo run -r`.
    #[allow(clippy::expect_used)]
    let settings = Config::builder()
        .add_source(File::with_name("config/config.toml"))
        .add_source(Environment::with_prefix("SAT").separator("__"))
        .build()
        .expect("Failed to build config");

    #[allow(clippy::expect_used)]
    let app_config: SatelliteConfig = settings
        .try_deserialize()
        .expect("Failed to deserialize config");

    info!("Starting mainboard");

    let start_time = Instant::now();

    let (pan_servo, tilt_servo): (Box<dyn Servo>, Box<dyn Servo>) = {
        #[cfg(feature = "enable_hardware")]
        {
            #[allow(clippy::expect_used)]
            let pan = Box::new(
                PiServo::new(rppal::pwm::Channel::Pwm0, app_config.hardware.pan_servo)
                    .expect("Failed to initialize pan PWM servo"),
            );
            #[allow(clippy::expect_used)]
            let tilt = Box::new(
                PiServo::new(rppal::pwm::Channel::Pwm1, app_config.hardware.tilt_servo)
                    .expect("Failed to initialize tilt PWM servo"),
            );
            (pan, tilt)
        }
        #[cfg(not(feature = "enable_hardware"))]
        {
            let pan = Box::new(MockServo::new(app_config.hardware.pan_servo));
            let tilt = Box::new(MockServo::new(app_config.hardware.tilt_servo));
            (pan, tilt)
        }
    };

    // Channel setup
    let (telemetry_tx, telemetry_rx) = sync::mpsc::channel::<TelemetryEnvelope>(16);

    let initial_frame = RawFrame {
        image: Arc::new(RgbImage::new(0, 0)),
    };

    let (camera_tx, cv_rx) = sync::watch::channel::<RawFrame>(initial_frame);
    let (targeting_tx, targeting_rx) = sync::watch::channel(CvOutput {
        target: None,
        laser: None,
    });

    let (command_tx, command_rx) = sync::mpsc::channel::<LocalCommand>(16);

    // Background tasks
    spawn_temperature_monitor(telemetry_tx.clone(), start_time);
    spawn_targeting_telemetry_watcher(targeting_rx.clone(), telemetry_tx, start_time);

    spawn_camera_feed(camera_tx, "tools/target.png");
    spawn_cv_pipeline(cv_rx, targeting_tx);
    spawn_targeting_computer(targeting_rx, command_tx.clone(), app_config.control);

    spawn_command_arbiter(command_rx, pan_servo, tilt_servo);

    // QUIC telemetry & command client loop
    run_quic_client(telemetry_rx, command_tx, app_config.network).await;
}
