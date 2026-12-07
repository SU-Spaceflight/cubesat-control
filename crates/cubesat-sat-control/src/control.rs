//! Manages the satellite's control loop and targeting systems.
//!
//! Translates computer vision outputs into vertical 1-axis gimbal commands and horizontal
//! relative attitude delta commands. Handles brief laser dropouts via a PID Time-To-Live (TTL)
//! hold and falls back to open-loop geometric pointing when the laser is OFF or lost past TTL.

use std::time::{Duration, Instant};

use tokio::{
    sync::{mpsc, watch},
    task::JoinHandle,
};
use tracing::{error, info, trace, warn};

use crate::{
    arbiter::LocalCommand,
    config::{CameraConfig, ControlConfig, PidConfig},
    vision::CvOutput,
};

/// A standard Proportional-Integral-Derivative (PID) controller.
pub struct PidController {
    kp: f32,
    ki: f32,
    kd: f32,
    integral: f32,
    prev_error: f32,
    integral_limit: f32,
}

impl PidController {
    /// Constructs a new `PidController` from given P, I, and D terms, as well as an integral limit.
    #[must_use]
    #[allow(dead_code)]
    pub const fn new(kp: f32, ki: f32, kd: f32, integral_limit: f32) -> Self {
        Self {
            kp,
            ki,
            kd,
            integral: 0.0,
            prev_error: 0.0,
            integral_limit,
        }
    }

    /// Constructs a `PidController` from a given `PidConfig`.
    #[must_use]
    pub const fn from_config(config: &PidConfig) -> Self {
        Self {
            kp: config.kp,
            ki: config.ki,
            kd: config.kd,
            integral: 0.0,
            prev_error: 0.0,
            integral_limit: config.integral_limit,
        }
    }

    /// Calculates the next control output based on the current system error.
    pub fn calculate(&mut self, setpoint: f32, current_value: f32, dt: f32) -> f32 {
        let safe_dt = dt.max(1e-4);
        let error = setpoint - current_value;

        let p_out = self.kp * error;

        self.integral = error
            .mul_add(safe_dt, self.integral)
            .clamp(-self.integral_limit, self.integral_limit);

        let i_out = self.ki * self.integral;

        let derivative = (error - self.prev_error) / safe_dt;
        let d_out = self.kd * derivative;

        self.prev_error = error;

        p_out + i_out + d_out
    }

    /// Resets the integral and previous error to 0.
    pub const fn reset_integral(&mut self) {
        self.integral = 0.0;
        self.prev_error = 0.0;
    }
}

#[allow(clippy::as_conversions, clippy::cast_precision_loss)]
fn compute_camera_geometry(
    frame_width: u32,
    frame_height: u32,
    camera_cfg: &CameraConfig,
) -> (f32, f32, f32, f32) {
    let width = if frame_width > 0 {
        frame_width as f32
    } else {
        camera_cfg.width.max(1) as f32
    };
    let height = if frame_height > 0 {
        frame_height as f32
    } else {
        camera_cfg.height.max(1) as f32
    };
    let diagonal = width.hypot(height);

    let half_dfov_rad = (camera_cfg.fov as f32 / 2.0).to_radians();
    let tan_half_dfov = half_dfov_rad.tan();

    let tan_half_horizontal_fov = tan_half_dfov * (width / diagonal);
    let tan_half_vertical_fov = tan_half_dfov * (height / diagonal);

    let hfov_deg = (2.0 * tan_half_horizontal_fov.atan()).to_degrees();
    let vfov_deg = (2.0 * tan_half_vertical_fov.atan()).to_degrees();

    (
        width / 2.0,
        height / 2.0,
        hfov_deg / width,
        vfov_deg / height,
    )
}

struct TargetingLoopState {
    pan_pid: PidController,
    tilt_pid: PidController,
    camera_cfg: CameraConfig,
    last_laser_seen: Option<Instant>,
    last_pid_trim: Option<(f32, f32)>,
    laser_ttl: Duration,
}

impl TargetingLoopState {
    fn step(&mut self, cv_state: &CvOutput, now: Instant, dt: f32) -> Option<LocalCommand> {
        match (cv_state.target, cv_state.laser) {
            (Some(target), Some(laser)) => {
                self.last_laser_seen = Some(now);
                let pan_trim = self.pan_pid.calculate(target.x, laser.x, dt);
                let tilt_trim = self.tilt_pid.calculate(target.y, laser.y, dt);
                self.last_pid_trim = Some((pan_trim, tilt_trim));
                trace!("PID Trim - Pan: {pan_trim:.3}°, Tilt: {tilt_trim:.3}°");
                Some(LocalCommand::AutoTrim {
                    pan_delta: pan_trim,
                    tilt_delta: tilt_trim,
                })
            }
            (Some(target), None) => {
                let within_ttl = self
                    .last_laser_seen
                    .is_some_and(|seen| now.duration_since(seen) < self.laser_ttl);

                if within_ttl {
                    let (pan_trim, tilt_trim) = self.last_pid_trim?;
                    let damped_pan = pan_trim * 0.5;
                    let damped_tilt = tilt_trim * 0.5;
                    self.last_pid_trim = Some((damped_pan, damped_tilt));
                    Some(LocalCommand::AutoTrim {
                        pan_delta: damped_pan,
                        tilt_delta: damped_tilt,
                    })
                } else {
                    self.pan_pid.reset_integral();
                    self.tilt_pid.reset_integral();
                    self.last_pid_trim = None;

                    let (cx, cy, deg_per_px_x, deg_per_px_y) = compute_camera_geometry(
                        cv_state.frame_width,
                        cv_state.frame_height,
                        &self.camera_cfg,
                    );
                    let pan_angle = (target.x - cx) * deg_per_px_x;
                    let tilt_angle = (target.y - cy) * deg_per_px_y;
                    trace!(
                        "Geometric fallback - Pan angle: {pan_angle:.2}°, Tilt angle: {tilt_angle:.2}°"
                    );
                    Some(LocalCommand::AutoPointGeometric {
                        pan_angle,
                        tilt_angle,
                    })
                }
            }
            (None, _) => {
                self.pan_pid.reset_integral();
                self.tilt_pid.reset_integral();
                self.last_pid_trim = None;
                None
            }
        }
    }
}

/// Spawns the targeting computer background task.
pub fn spawn_targeting_computer(
    mut rx: watch::Receiver<CvOutput>,
    tx: mpsc::Sender<LocalCommand>,
    config: ControlConfig,
) -> JoinHandle<()> {
    tokio::spawn(async move {
        let mut loop_state = TargetingLoopState {
            pan_pid: PidController::from_config(&config.pan_pid),
            tilt_pid: PidController::from_config(&config.tilt_pid),
            camera_cfg: config.camera,
            last_laser_seen: None,
            last_pid_trim: None,
            laser_ttl: Duration::from_millis(500),
        };

        let mut last_time = Instant::now();
        let mut target_acquired = false;
        let mut laser_acquired = false;

        loop {
            if rx.changed().await.is_err() {
                error!("Error in targeting computer input channel");
                break;
            }

            let cv_state = *rx.borrow_and_update();
            let now = Instant::now();
            let dt = now.duration_since(last_time).as_secs_f32();
            last_time = now;

            let currently_has_target = cv_state.target.is_some();
            if currently_has_target != target_acquired {
                target_acquired = currently_has_target;
                if target_acquired {
                    info!(
                        "Target acquired (qr_confirmed={}, qr_backup={})",
                        cv_state.qr_confirmed, cv_state.used_qr_backup
                    );
                } else {
                    info!("Target lost");
                }
            }

            let currently_has_laser = cv_state.laser.is_some();
            if currently_has_laser != laser_acquired {
                laser_acquired = currently_has_laser;
                if laser_acquired {
                    info!("Laser acquired");
                } else {
                    info!("Laser lost");
                }
            }

            if let Some(cmd) = loop_state.step(&cv_state, now, dt)
                && let Err(e) = tx.try_send(cmd)
            {
                warn!("Could not add command to Arbiter channel: {e}");
            }
        }
    })
}

#[cfg(test)]
mod tests {
    use std::time::{Duration, Instant};

    use cubesat_protocol::Point;

    use super::{PidController, TargetingLoopState};
    use crate::arbiter::LocalCommand;
    use crate::config::{CameraConfig, PidConfig};
    use crate::vision::CvOutput;

    #[test]
    fn targeting_loop_handles_pid_ttl_and_geometric_fallback() {
        let pid_cfg = PidConfig {
            kp: 0.05,
            ki: 0.0,
            kd: 0.0,
            integral_limit: 5.0,
        };
        let mut state = TargetingLoopState {
            pan_pid: PidController::from_config(&pid_cfg),
            tilt_pid: PidController::from_config(&pid_cfg),
            camera_cfg: CameraConfig {
                width: 4608,
                height: 2592,
                fov: 120,
            },
            last_laser_seen: None,
            last_pid_trim: None,
            laser_ttl: Duration::from_millis(500),
        };

        let t0 = Instant::now();

        // Startup with laser OFF (SoH / initial state): immediately uses 1280x720 optical center (640, 360),
        // NOT the 4608x2592 static default, and outputs bounded geometric angle rather than accumulating trim.
        let startup_cv = CvOutput {
            target: Some(Point::new(640.0, 220.0)),
            laser: None,
            qr_confirmed: true,
            used_qr_backup: false,
            frame_width: 1280,
            frame_height: 720,
        };
        let cmd0 = state
            .step(&startup_cv, t0, 0.033)
            .expect("should emit geometric command");
        match cmd0 {
            LocalCommand::AutoPointGeometric {
                pan_angle,
                tilt_angle,
            } => {
                assert!(
                    pan_angle.abs() < 1e-3,
                    "target at x=640 should have 0 pan error"
                );
                assert!(
                    tilt_angle < 0.0,
                    "target above center (y=220 < 360) should tilt negative"
                );
            }
            other => panic!("expected AutoPointGeometric, got {other:?}"),
        }

        // Laser turns ON: switches to closed-loop PID AutoTrim
        let closed_cv = CvOutput {
            target: Some(Point::new(700.0, 220.0)),
            laser: Some(Point::new(640.0, 260.0)),
            ..startup_cv
        };
        let t1 = t0 + Duration::from_millis(33);
        let cmd1 = state.step(&closed_cv, t1, 0.033).expect("PID trim");
        assert!(matches!(cmd1, LocalCommand::AutoTrim { .. }));

        // Brief 1-frame laser dropout (< 500ms TTL): damped PID hold
        let dropout_cv = CvOutput {
            laser: None,
            ..closed_cv
        };
        let t2 = t1 + Duration::from_millis(33);
        let cmd2 = state.step(&dropout_cv, t2, 0.033).expect("TTL hold trim");
        assert!(matches!(cmd2, LocalCommand::AutoTrim { .. }));

        // Laser still missing after 600ms (> 500ms TTL): switches back to AutoPointGeometric
        let t3 = t1 + Duration::from_millis(600);
        let cmd3 = state
            .step(&dropout_cv, t3, 0.033)
            .expect("post-TTL geometric fallback");
        assert!(matches!(cmd3, LocalCommand::AutoPointGeometric { .. }));
    }
}
