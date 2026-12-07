//! Shared wire protocol types and `postcard` codecs for `CubeSat` flight and ground control.

use serde::{Deserialize, Serialize, de::DeserializeOwned};
use thiserror::Error;

/// Default maximum size of a single length-prefixed `postcard` frame (64 KiB).
pub const DEFAULT_MAX_FRAME_BYTES: usize = 64 * 1024;

/// Errors returned when encoding or decoding wire messages.
#[derive(Debug, Error)]
pub enum ProtocolError {
    #[error("postcard serialization failed: {0}")]
    Serialize(#[from] postcard::Error),

    #[error("postcard deserialization failed: {0}")]
    Deserialize(postcard::Error),

    #[error("frame length {actual} exceeds maximum allowed {max}")]
    FrameTooLarge { actual: usize, max: usize },

    #[error("frame length prefix {actual} cannot fit in u32")]
    LengthOverflow { actual: usize },

    #[error("truncated frame: expected {expected} bytes, got {actual}")]
    TruncatedFrame { expected: usize, actual: usize },
}

/// 2D image coordinate in pixels.
#[derive(Serialize, Deserialize, Debug, Clone, Copy, PartialEq)]
pub struct Point {
    pub x: f32,
    pub y: f32,
}

impl Point {
    #[must_use]
    pub const fn new(x: f32, y: f32) -> Self {
        Self { x, y }
    }
}

/// System-level and payload safety commands sent from Ground Control.
#[derive(Serialize, Deserialize, Debug, Clone, Copy, PartialEq, Eq)]
pub enum SystemCommands {
    Ping,
    Reboot,
    SetCvEnabled(bool),
    SetLaserEnabled(bool),
}

/// Flight computer (ADCS) commands sent from Ground Control or OBC targeting.
#[derive(Serialize, Deserialize, Debug, Clone, Copy, PartialEq)]
pub enum FlightComputerCommands {
    YawRight,
    RelativeYaw { delta_deg: f32 },
}

/// Gimbal and targeting commands sent from Ground Control.
#[derive(Serialize, Deserialize, Debug, Clone, Copy, PartialEq)]
pub enum GimbalCommands {
    TrimPan(f32),
    TrimTilt(f32),
    SetPan(f32),
    SetTilt(f32),
    ManualOverride { pan: f32, tilt: f32 },
    SetTrackingMode(bool),
}

/// Top-level command envelope routed by subsystem destination.
#[derive(Serialize, Deserialize, Debug, Clone, PartialEq)]
pub enum CommandEnvelope {
    System(SystemCommands),
    Flight(FlightComputerCommands),
    Gimbal(GimbalCommands),
}

/// Top-level telemetry packet sent from the satellite to Ground Control.
#[derive(Serialize, Deserialize, Debug, Clone, PartialEq)]
pub struct TelemetryEnvelope {
    /// System uptime in milliseconds.
    pub uptime_ms: u128,
    /// Telemetry payload.
    pub data: TelemetryData,
}

/// Telemetry payloads emitted by satellite subsystems.
#[derive(Serialize, Deserialize, Debug, Clone, PartialEq)]
pub enum TelemetryData {
    CpuTempSensor(CpuTempData),
    Camera(CameraData),
    TargetingTelemetry(TargetingTele),
    System(SystemData),
}

/// CPU thermal sensor reading.
#[derive(Serialize, Deserialize, Debug, Clone, Copy, PartialEq)]
pub struct CpuTempData {
    pub cpu_temp_c: f64,
}

/// General satellite status telemetry.
#[derive(Serialize, Deserialize, Debug, Clone, PartialEq, Eq)]
pub struct SystemData {
    pub status: String,
}

/// Targeting loop output telemetry.
#[derive(Serialize, Deserialize, Debug, Clone, Copy, PartialEq)]
pub struct TargetingTele {
    pub target: Option<Point>,
    pub laser: Option<Point>,
}

/// Camera detection telemetry.
#[derive(Serialize, Deserialize, Debug, Clone, Copy, PartialEq)]
pub struct CameraData {
    pub target: Option<Point>,
    pub laser: Option<Point>,
}

/// Encodes a message into a `postcard` byte vector.
///
/// # Errors
///
/// Returns [`ProtocolError::Serialize`] if `postcard` serialization fails.
pub fn encode_postcard<T: Serialize>(value: &T) -> Result<Vec<u8>, ProtocolError> {
    postcard::to_allocvec(value).map_err(ProtocolError::from)
}

/// Decodes a message from a `postcard` byte slice.
///
/// # Errors
///
/// Returns [`ProtocolError::Deserialize`] if `bytes` cannot be decoded as `T`.
pub fn decode_postcard<T: DeserializeOwned>(bytes: &[u8]) -> Result<T, ProtocolError> {
    postcard::from_bytes(bytes).map_err(ProtocolError::Deserialize)
}

/// Encodes a message with a 4-byte big-endian length prefix for byte streams.
///
/// # Errors
///
/// Returns [`ProtocolError::Serialize`] if serialization fails, [`ProtocolError::FrameTooLarge`]
/// if the encoded payload exceeds `max_frame_bytes`, or [`ProtocolError::LengthOverflow`] if the
/// payload length does not fit in a `u32`.
pub fn encode_length_prefixed<T: Serialize>(
    value: &T,
    max_frame_bytes: usize,
) -> Result<Vec<u8>, ProtocolError> {
    let payload = encode_postcard(value)?;
    if payload.len() > max_frame_bytes {
        return Err(ProtocolError::FrameTooLarge {
            actual: payload.len(),
            max: max_frame_bytes,
        });
    }

    let len_u32 = u32::try_from(payload.len()).map_err(|_| ProtocolError::LengthOverflow {
        actual: payload.len(),
    })?;

    let mut out = Vec::with_capacity(4_usize.saturating_add(payload.len()));
    out.extend_from_slice(&len_u32.to_be_bytes());
    out.extend_from_slice(&payload);
    Ok(out)
}

/// Attempts to decode one length-prefixed `postcard` frame from the start of `buf`.
///
/// # Errors
///
/// Returns [`ProtocolError::FrameTooLarge`] if the declared length exceeds
/// `max_frame_bytes`, or [`ProtocolError::Deserialize`] if the payload is invalid.
pub fn decode_length_prefixed<T: DeserializeOwned>(
    buf: &[u8],
    max_frame_bytes: usize,
) -> Result<Option<(T, usize)>, ProtocolError> {
    let Some(header) = buf.get(..4) else {
        return Ok(None);
    };

    let Ok(len_bytes) = <[u8; 4]>::try_from(header) else {
        return Ok(None);
    };
    let payload_len = usize::try_from(u32::from_be_bytes(len_bytes)).unwrap_or(usize::MAX);

    if payload_len > max_frame_bytes {
        return Err(ProtocolError::FrameTooLarge {
            actual: payload_len,
            max: max_frame_bytes,
        });
    }

    let total_len = 4_usize.saturating_add(payload_len);
    let Some(payload) = buf.get(4..total_len) else {
        return Ok(None);
    };

    let decoded = decode_postcard::<T>(payload)?;
    Ok(Some((decoded, total_len)))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn telemetry_roundtrip_postcard() {
        let env = TelemetryEnvelope {
            uptime_ms: 42_500,
            data: TelemetryData::TargetingTelemetry(TargetingTele {
                target: Some(Point::new(320.5, 240.0)),
                laser: None,
            }),
        };

        let bytes = encode_postcard(&env).expect("encode should succeed");
        let decoded: TelemetryEnvelope = decode_postcard(&bytes).expect("decode should succeed");
        assert_eq!(env, decoded);
    }

    #[test]
    fn length_prefixed_partial_and_multiple_frames() {
        let cmd1 = CommandEnvelope::Gimbal(GimbalCommands::ManualOverride {
            pan: -12.5,
            tilt: 6.25,
        });
        let cmd2 = CommandEnvelope::Gimbal(GimbalCommands::SetTrackingMode(true));

        let mut stream_bytes = encode_length_prefixed(&cmd1, DEFAULT_MAX_FRAME_BYTES).unwrap();
        stream_bytes.extend(encode_length_prefixed(&cmd2, DEFAULT_MAX_FRAME_BYTES).unwrap());

        // Partial header
        assert!(
            decode_length_prefixed::<CommandEnvelope>(&stream_bytes[..2], DEFAULT_MAX_FRAME_BYTES)
                .unwrap()
                .is_none()
        );

        // Partial body
        assert!(
            decode_length_prefixed::<CommandEnvelope>(&stream_bytes[..5], DEFAULT_MAX_FRAME_BYTES)
                .unwrap()
                .is_none()
        );

        // First full frame
        let (first, used1) =
            decode_length_prefixed::<CommandEnvelope>(&stream_bytes, DEFAULT_MAX_FRAME_BYTES)
                .unwrap()
                .unwrap();
        assert_eq!(first, cmd1);

        // Second full frame
        let (second, used2) = decode_length_prefixed::<CommandEnvelope>(
            &stream_bytes[used1..],
            DEFAULT_MAX_FRAME_BYTES,
        )
        .unwrap()
        .unwrap();
        assert_eq!(second, cmd2);
        assert_eq!(used1.saturating_add(used2), stream_bytes.len());
    }

    #[test]
    fn rejects_oversized_frame() {
        let cmd = CommandEnvelope::Flight(FlightComputerCommands::YawRight);
        let err = encode_length_prefixed(&cmd, 2).unwrap_err();
        assert!(matches!(err, ProtocolError::FrameTooLarge { max: 2, .. }));
    }
}
