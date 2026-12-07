#![allow(
    clippy::cast_possible_truncation,
    clippy::cast_precision_loss,
    clippy::as_conversions,
    clippy::cast_possible_wrap,
    clippy::arithmetic_side_effects
)]

use std::fs;
use std::sync::Arc;
use std::time::{Duration, Instant};

use cubesat_protocol::{Point, TargetingTele, TelemetryData, TelemetryEnvelope};
use image::{GrayImage, Rgb, RgbImage};
use imageproc::drawing::draw_filled_circle_mut;
use imageproc::region_labelling::{Connectivity, connected_components};
use nalgebra::Point2;
use serde::{Deserialize, Serialize};
use tokio::{
    sync::{mpsc, watch},
    task::JoinHandle,
    time,
};
use tracing::{error, warn};

fn to_protocol_point(pt: Point2<f32>) -> Point {
    Point { x: pt.x, y: pt.y }
}

#[derive(Serialize, Deserialize, Debug, Clone, Copy)]
#[serde(rename_all = "snake_case")]
pub struct CvOutput {
    pub target: Option<Point>,
    pub laser: Option<Point>,
}

#[derive(Clone)]
pub struct RawFrame {
    pub image: Arc<RgbImage>,
}

fn detect_target_qr(rgb: &RgbImage) -> Option<Point2<f32>> {
    let gray: GrayImage = image::imageops::grayscale(rgb);
    let mut prepared = rqrr::PreparedImage::prepare(gray);
    let grids = prepared.detect_grids();

    let first_grid = grids.first()?;
    let corners = first_grid.bounds;
    let sum = corners
        .iter()
        .fold(Point2::new(0.0_f32, 0.0_f32), |acc, pt| {
            Point2::new(acc.x + (pt.x as f32), acc.y + (pt.y as f32))
        });
    let count = corners.len().max(1) as f32;
    Some(Point2::new(sum.x / count, sum.y / count))
}

#[allow(clippy::many_single_char_names)]
fn detect_laser_spot(rgb: &RgbImage) -> Option<Point2<f32>> {
    let (w, h) = rgb.dimensions();
    if w == 0 || h == 0 {
        return None;
    }

    // Threshold strong red pixels (R >= 180 and clearly ahead of G/B)
    let mut mask = GrayImage::new(w, h);
    for (x, y, px) in rgb.enumerate_pixels() {
        let [r, g, b] = px.0;
        let is_red = r >= 180 && r.saturating_sub(g) >= 80 && r.saturating_sub(b) >= 80;
        if is_red {
            mask.put_pixel(x, y, image::Luma([255u8]));
        }
    }

    let labels = connected_components(&mask, Connectivity::Eight, image::Luma([0u8]));
    let mut sums: std::collections::HashMap<u32, (f64, f64, u64)> =
        std::collections::HashMap::new();

    for (x, y, lbl) in labels.enumerate_pixels() {
        let id = lbl.0[0];
        if id == 0 {
            continue;
        }
        let entry = sums.entry(id).or_insert((0.0, 0.0, 0));
        entry.0 += f64::from(x);
        entry.1 += f64::from(y);
        entry.2 += 1;
    }

    sums.into_values()
        .filter(|(_, _, count)| *count >= 2)
        .max_by_key(|(_, _, count)| *count)
        .map(|(sx, sy, count)| {
            let c = count as f32;
            Point2::new((sx as f32) / c, (sy as f32) / c)
        })
}

pub fn spawn_cv_pipeline(
    mut rx: watch::Receiver<RawFrame>,
    tx: watch::Sender<CvOutput>,
) -> JoinHandle<()> {
    if cfg!(feature = "save_debug_frames") {
        let _ = fs::create_dir_all("debug_frames");
    }

    tokio::spawn(async move {
        let mut frame_counter: u64 = 0;

        let mut last_target: Option<Point> = None;
        let alpha = 0.8_f32;
        let jump_threshold = 100.0_f32;

        loop {
            if rx.changed().await.is_err() {
                warn!("Camera feed disconnected, shutting down CV pipeline.");
                break;
            }

            let frame_wrapper = rx.borrow().clone();
            frame_counter += 1;

            let compute_frame = frame_wrapper.clone();
            let start_cv = Instant::now();

            let (raw_target_point, raw_laser_point) = tokio::task::spawn_blocking(move || {
                let rgb = compute_frame.image.as_ref();
                if rgb.width() == 0 || rgb.height() == 0 {
                    return (None, None);
                }

                let target = detect_target_qr(rgb).map(to_protocol_point);
                let laser = detect_laser_spot(rgb).map(to_protocol_point);
                (target, laser)
            })
            .await
            .unwrap_or((None, None));

            let duration = start_cv.elapsed();
            tracing::trace!("CV Frame processed in {:?}", duration);
            if duration > Duration::from_millis(50) {
                tracing::warn!("CV processing lagging: took {:?}", duration);
            }

            let filtered_target_point = match (raw_target_point, last_target) {
                (Some(new_pt), Some(last_pt)) => {
                    let dist = (new_pt.x - last_pt.x).hypot(new_pt.y - last_pt.y);

                    if dist > jump_threshold {
                        Some(new_pt)
                    } else {
                        Some(Point {
                            x: f32::mul_add(alpha, new_pt.x - last_pt.x, last_pt.x),
                            y: f32::mul_add(alpha, new_pt.y - last_pt.y, last_pt.y),
                        })
                    }
                }
                (Some(new_pt), None) => Some(new_pt),
                (None, _) => None,
            };

            last_target = filtered_target_point;

            if cfg!(feature = "save_debug_frames") {
                let mut debug_img = (*frame_wrapper.image).clone();
                if let Some(pt) = filtered_target_point {
                    draw_filled_circle_mut(
                        &mut debug_img,
                        (pt.x as i32, pt.y as i32),
                        5,
                        Rgb([0u8, 255u8, 0u8]),
                    );
                }

                let filename = format!("debug_frames/frame_{frame_counter:05}.jpg");
                if let Err(e) = debug_img.save(&filename) {
                    tracing::error!("Failed to save debug frame {filename}: {e}");
                }
            }

            let output = CvOutput {
                target: filtered_target_point,
                laser: raw_laser_point,
            };

            let _ = tx.send(output);
        }
    })
}

pub fn spawn_targeting_telemetry_watcher(
    rx: watch::Receiver<CvOutput>,
    tx: mpsc::Sender<TelemetryEnvelope>,
    start_time: Instant,
) -> JoinHandle<()> {
    tokio::spawn(async move {
        let mut interval = time::interval(Duration::from_secs(10));

        loop {
            interval.tick().await;
            let latest_cv_state = *rx.borrow();

            let msg = TelemetryEnvelope {
                uptime_ms: start_time.elapsed().as_millis(),
                data: TelemetryData::TargetingTelemetry(TargetingTele {
                    target: latest_cv_state.target,
                    laser: latest_cv_state.laser,
                }),
            };

            if tx.send(msg).await.is_err() {
                error!("Failed to send watch telemetry");
                break;
            }
        }
    })
}
