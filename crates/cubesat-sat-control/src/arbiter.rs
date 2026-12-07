//! Manages internal command routing, actuator arbitration, and safety interlocks.
//!
//! All commands from the autonomous targeting computer and from Ground Control pass through the
//! arbiter, which enforces independent toggles for CV processing, autonomous tracking, and the
//! Class 2 laser GPIO (kept strictly OFF until explicitly enabled after State of Health checks).

use cubesat_protocol::FlightComputerCommands;
use tokio::sync::{mpsc, watch};
use tokio::task::JoinHandle;
use tracing::{debug, error, info};

use crate::hardware::{FlightComputer, Laser, Servo};

/// Commands issued locally within the satellite or forwarded from Ground Control.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum LocalCommand {
    /// Disables automated tracking and forces gimbal / pan axes to specific angles.
    ManualOverride { pan: f32, tilt: f32 },

    /// Disables automated tracking and sets pan angle directly.
    SetPan(f32),

    /// Disables automated tracking and sets vertical tilt angle directly.
    SetTilt(f32),

    /// Incrementally adjusts horizontal attitude / pan angle.
    TrimPan(f32),

    /// Incrementally adjusts vertical gimbal tilt angle.
    TrimTilt(f32),

    /// Closed-loop PID incremental adjustment (ignored when `tracking_enabled == false`).
    AutoTrim { pan_delta: f32, tilt_delta: f32 },

    /// Open-loop geometric pointing relative to the chassis camera optical center when the laser
    /// is OFF or lost past TTL (ignored when `tracking_enabled == false`).
    AutoPointGeometric { pan_angle: f32, tilt_angle: f32 },

    /// Enables or disables autonomous targeting commands (`AutoTrim` / `AutoPointGeometric`).
    SetTrackingMode(bool),

    /// Enables or disables the computer vision pipeline.
    SetCvEnabled(bool),

    /// Enables or disables the Class 2 red laser GPIO.
    SetLaserEnabled(bool),

    /// Forwards a flight computer (ADCS) command to the Command MCU link.
    Flight(FlightComputerCommands),
}

struct ArbiterState {
    tracking_enabled: bool,
    cv_enabled: bool,
    pan_servo: Box<dyn Servo>,
    tilt_servo: Box<dyn Servo>,
    laser: Box<dyn Laser>,
    flight_computer: Box<dyn FlightComputer>,
    cv_enabled_tx: watch::Sender<bool>,
}

impl ArbiterState {
    fn set_pan_and_notify_fc(&mut self, target_pan: f32) {
        let pan_delta = target_pan - self.pan_servo.current_angle();
        if let Err(e) = self.pan_servo.set_absolute(target_pan) {
            error!("Pan servo hardware fault: {e}");
        }
        if pan_delta.abs() > 1e-4
            && let Err(e) = self
                .flight_computer
                .send_command(FlightComputerCommands::RelativeYaw {
                    delta_deg: pan_delta,
                })
        {
            error!("Flight computer link fault: {e}");
        }
    }

    fn set_tilt_only(&mut self, target_tilt: f32) {
        if let Err(e) = self.tilt_servo.set_absolute(target_tilt) {
            error!("Tilt servo hardware fault: {e}");
        }
    }

    fn apply_command(&mut self, cmd: LocalCommand) {
        match cmd {
            LocalCommand::ManualOverride { pan, tilt } => {
                self.tracking_enabled = false;
                debug!("Manual override: Pan: {pan:.2}°, Tilt: {tilt:.2}°");
                self.set_pan_and_notify_fc(pan);
                self.set_tilt_only(tilt);
            }
            LocalCommand::SetPan(pan) => {
                self.tracking_enabled = false;
                debug!("Manual SetPan: {pan:.2}°");
                self.set_pan_and_notify_fc(pan);
            }
            LocalCommand::SetTilt(tilt) => {
                self.tracking_enabled = false;
                debug!("Manual SetTilt: {tilt:.2}°");
                self.set_tilt_only(tilt);
            }
            LocalCommand::TrimPan(delta) => {
                let new_pan = self.pan_servo.current_angle() + delta;
                debug!("Manual TrimPan: {delta:+.2}° -> {new_pan:.2}°");
                self.set_pan_and_notify_fc(new_pan);
            }
            LocalCommand::TrimTilt(delta) => {
                let new_tilt = self.tilt_servo.current_angle() + delta;
                debug!("Manual TrimTilt: {delta:+.2}° -> {new_tilt:.2}°");
                self.set_tilt_only(new_tilt);
            }
            LocalCommand::AutoTrim {
                pan_delta,
                tilt_delta,
            } => {
                if self.tracking_enabled && self.cv_enabled {
                    let new_pan = self.pan_servo.current_angle() + pan_delta;
                    let new_tilt = self.tilt_servo.current_angle() + tilt_delta;
                    self.set_pan_and_notify_fc(new_pan);
                    self.set_tilt_only(new_tilt);
                }
            }
            LocalCommand::AutoPointGeometric {
                pan_angle,
                tilt_angle,
            } => {
                if self.tracking_enabled && self.cv_enabled {
                    self.set_pan_and_notify_fc(pan_angle);
                    self.set_tilt_only(tilt_angle);
                }
            }
            LocalCommand::SetTrackingMode(enabled) => {
                self.tracking_enabled = enabled;
                info!(
                    "Tracking mode: {}",
                    if enabled { "ENGAGED" } else { "DISENGAGED" }
                );
            }
            LocalCommand::SetCvEnabled(enabled) => {
                self.cv_enabled = enabled;
                let _ = self.cv_enabled_tx.send(enabled);
                info!(
                    "CV pipeline: {}",
                    if enabled { "ENABLED" } else { "DISABLED" }
                );
            }
            LocalCommand::SetLaserEnabled(enabled) => {
                if let Err(e) = self.laser.set_enabled(enabled) {
                    error!("Laser GPIO fault: {e}");
                } else {
                    info!(
                        "Laser power: {}",
                        if self.laser.is_enabled() {
                            "ARMED/ON"
                        } else {
                            "SAFE/OFF"
                        }
                    );
                }
            }
            LocalCommand::Flight(flight_cmd) => {
                if let Err(e) = self.flight_computer.send_command(flight_cmd) {
                    error!("Failed to forward command to Flight Computer: {e}");
                }
            }
        }
    }
}

/// Spawns the command arbiter as a background task.
pub fn spawn_command_arbiter(
    mut rx: mpsc::Receiver<LocalCommand>,
    pan_servo: Box<dyn Servo>,
    tilt_servo: Box<dyn Servo>,
    laser: Box<dyn Laser>,
    flight_computer: Box<dyn FlightComputer>,
    cv_enabled_tx: watch::Sender<bool>,
) -> JoinHandle<()> {
    tokio::spawn(async move {
        let mut state = ArbiterState {
            tracking_enabled: true,
            cv_enabled: true,
            pan_servo,
            tilt_servo,
            laser,
            flight_computer,
            cv_enabled_tx,
        };

        while let Some(cmd) = rx.recv().await {
            state.apply_command(cmd);
        }
    })
}

#[cfg(test)]
mod tests {
    use cubesat_protocol::FlightComputerCommands;
    use tokio::sync::watch;

    use super::{ArbiterState, LocalCommand};
    use crate::config::{LaserConfig, ServoConfig};
    use crate::hardware::{MockFlightComputer, MockLaser, MockServo};

    fn test_servo_cfg(pin: u8) -> ServoConfig {
        ServoConfig {
            pin,
            min_angle: -90.0,
            max_angle: 90.0,
            min_pulse_ms: 1.0,
            max_pulse_ms: 2.0,
        }
    }

    #[test]
    fn arbiter_enforces_laser_interlock_and_mode_toggles() {
        let (cv_tx, cv_rx) = watch::channel(true);
        let laser_cfg = LaserConfig {
            pin: 17,
            default_enabled: false,
        };
        let mut state = ArbiterState {
            tracking_enabled: true,
            cv_enabled: true,
            pan_servo: Box::new(MockServo::new(test_servo_cfg(18))),
            tilt_servo: Box::new(MockServo::new(test_servo_cfg(19))),
            laser: Box::new(MockLaser::new(laser_cfg)),
            flight_computer: Box::new(MockFlightComputer::new()),
            cv_enabled_tx: cv_tx,
        };

        // Mandatory SoH safety check: laser starts OFF
        assert!(!state.laser.is_enabled());

        // AutoTrim updates servos while tracking & CV are enabled
        state.apply_command(LocalCommand::AutoTrim {
            pan_delta: 4.0,
            tilt_delta: -3.5,
        });
        assert!((state.pan_servo.current_angle() - 4.0).abs() < 1e-4);
        assert!((state.tilt_servo.current_angle() + 3.5).abs() < 1e-4);

        // ManualOverride disables tracking_enabled
        state.apply_command(LocalCommand::ManualOverride {
            pan: -10.0,
            tilt: 15.0,
        });
        assert!(!state.tracking_enabled);
        assert!((state.pan_servo.current_angle() + 10.0).abs() < 1e-4);
        assert!((state.tilt_servo.current_angle() - 15.0).abs() < 1e-4);

        // Subsequent AutoTrim is ignored while tracking is disengaged
        state.apply_command(LocalCommand::AutoTrim {
            pan_delta: 20.0,
            tilt_delta: 20.0,
        });
        assert!((state.pan_servo.current_angle() + 10.0).abs() < 1e-4);

        // Re-enable tracking, but disable CV -> AutoPointGeometric still suppressed
        state.apply_command(LocalCommand::SetTrackingMode(true));
        state.apply_command(LocalCommand::SetCvEnabled(false));
        assert!(!*cv_rx.borrow());
        state.apply_command(LocalCommand::AutoPointGeometric {
            pan_angle: 25.0,
            tilt_angle: -20.0,
        });
        assert!((state.tilt_servo.current_angle() - 15.0).abs() < 1e-4);

        // Enable CV -> AutoPointGeometric sets bounded geometric target angle directly
        state.apply_command(LocalCommand::SetCvEnabled(true));
        state.apply_command(LocalCommand::AutoPointGeometric {
            pan_angle: 12.0,
            tilt_angle: -18.0,
        });
        assert!((state.tilt_servo.current_angle() + 18.0).abs() < 1e-4);

        // Arm and disarm laser explicitly
        state.apply_command(LocalCommand::SetLaserEnabled(true));
        assert!(state.laser.is_enabled());
        state.apply_command(LocalCommand::SetLaserEnabled(false));
        assert!(!state.laser.is_enabled());

        // Forward flight command
        state.apply_command(LocalCommand::Flight(FlightComputerCommands::YawRight));
    }
}
