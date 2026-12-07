//! Manages internal command routing. For example, when sent a command to control the gimbal, it will forward that command to the relevant gimbal control system.

use crate::hardware::Servo;
use tokio::sync::mpsc;
use tokio::task::JoinHandle;
use tracing::{debug, error, info};

/// Commands issued locally within the satellite
///
/// These commands are either sent from automated systems within the satellite, or are forwarded from ground control.
#[derive(Debug, Clone, Copy)]
pub enum LocalCommand {
    /// Incrementally adjusts the gimbal position.
    ///
    /// This command is ignored if the system is not currently in tracking mode.
    AutoTrim { pan_delta: f32, tilt_delta: f32 },
}

/// Spawns the command arbiter as a background task. The arbiter handles all internal commands sent to it via its `mpsc` channel.
///
/// # Arguments
/// * `rx` - An `mpsc` receiver that contains the `LocalCommands` sent by the program.
/// * `pan_servo` - Thread safe `MockServo` that is being used for testing purposes. In future servo control will be abstracted out.
/// * `tilt_servo` - See `pan_servo`.
///
/// # Returns
/// A `JoinHandle` to the spawned Tokio task.
pub fn spawn_command_arbiter(
    mut rx: mpsc::Receiver<LocalCommand>,
    mut pan_servo: Box<dyn Servo>,
    mut tilt_servo: Box<dyn Servo>,
) -> JoinHandle<()> {
    tokio::spawn(async move {
        let mut tracking_enabled = true;

        while let Some(cmd) = rx.recv().await {
            match cmd {
                _ => debug!("Command recieved:\n\t{cmd:#?}"),
            }
        }
    })
}
