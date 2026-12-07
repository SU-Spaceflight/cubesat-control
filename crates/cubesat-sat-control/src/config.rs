//! Defines the configuration options available.

use serde::Deserialize;

pub const DEFAULT_CONFIG_TOML: &str = include_str!("../config/config.toml");

#[derive(Debug, Deserialize, Clone)]
pub struct SatelliteConfig {
    pub network: NetworkConfig,
    pub hardware: HardwareConfig,
    pub control: ControlConfig,
}

#[derive(Debug, Deserialize, Clone)]
pub struct NetworkConfig {
    pub ground_station_ip: String,
    pub telemetry_port: u16,
}

#[derive(Debug, Deserialize, Clone)]
pub struct HardwareConfig {
    pub pan_servo: ServoConfig,
    pub tilt_servo: ServoConfig,
    #[serde(default = "default_laser_config")]
    pub laser: LaserConfig,
}

const fn default_laser_config() -> LaserConfig {
    LaserConfig {
        pin: 17,
        default_enabled: false,
    }
}

#[derive(Debug, Deserialize, Clone, Copy)]
pub struct ServoConfig {
    pub pin: u8,
    pub min_angle: f32,
    pub max_angle: f32,
    pub min_pulse_ms: f64,
    pub max_pulse_ms: f64,
}

#[derive(Debug, Deserialize, Clone, Copy)]
pub struct LaserConfig {
    pub pin: u8,
    #[serde(default)]
    pub default_enabled: bool,
}

#[derive(Debug, Deserialize, Clone, Copy)]
pub struct ControlConfig {
    #[serde(alias = "pan_servo")]
    pub pan_pid: PidConfig,
    #[serde(alias = "tilt_servo")]
    pub tilt_pid: PidConfig,
    pub camera: CameraConfig,
}

#[derive(Debug, Deserialize, Clone, Copy)]
pub struct PidConfig {
    pub kp: f32,
    pub ki: f32,
    pub kd: f32,
    pub integral_limit: f32,
}

#[derive(Debug, Deserialize, Clone, Copy)]
pub struct CameraConfig {
    pub width: u32,
    pub height: u32,
    pub fov: u32,
}

#[cfg(test)]
mod tests {
    use ::config::{Config, File, FileFormat};

    use super::{DEFAULT_CONFIG_TOML, SatelliteConfig};

    #[test]
    fn embedded_default_config_deserializes_with_laser_off() {
        let settings = Config::builder()
            .add_source(File::from_str(DEFAULT_CONFIG_TOML, FileFormat::Toml))
            .build()
            .expect("embedded config should parse");

        let cfg: SatelliteConfig = settings
            .try_deserialize()
            .expect("embedded config should match SatelliteConfig schema");

        assert!(!cfg.hardware.laser.default_enabled);
        assert_eq!(cfg.network.telemetry_port, 8080);
        assert!(cfg.control.pan_pid.kp > 0.0);
        assert!(cfg.control.tilt_pid.kp > 0.0);
    }
}
