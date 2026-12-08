//! Pure-Rust computer vision pipeline for concentric bullseye target detection,
//! fiducial QR confirmation/backup under planar wall distortion, red laser spot tracking,
//! and visual debug frame rendering.

#![allow(
    clippy::cast_possible_truncation,
    clippy::cast_precision_loss,
    clippy::cast_sign_loss,
    clippy::as_conversions,
    clippy::cast_possible_wrap,
    clippy::arithmetic_side_effects,
    clippy::suboptimal_flops
)]

use std::collections::HashMap;
use std::fs;
use std::sync::Arc;
use std::time::{Duration, Instant};

use cubesat_protocol::{Point, TargetingTele, TelemetryData, TelemetryEnvelope};
use image::{GrayImage, Luma, Rgb, RgbImage};
use imageproc::contours::{BorderType, find_contours};
use imageproc::drawing::{
    draw_filled_circle_mut, draw_filled_rect_mut, draw_hollow_circle_mut, draw_line_segment_mut,
};
use imageproc::integral_image::{integral_image, sum_image_pixels};
use imageproc::rect::Rect;
use imageproc::region_labelling::{Connectivity, connected_components};
use nalgebra::{Matrix3, Point2, SMatrix, SVector, Vector3};
use serde::{Deserialize, Serialize};
use tokio::{
    sync::{mpsc, watch},
    task::JoinHandle,
    time,
};
use tracing::{debug, error, trace, warn};

/// Default bullseye center coordinates in the QR code's normalized unit-square basis
/// (`(0,0)=TL, (1,0)=TR, (1,1)=BR, (0,1)=BL`), calibrated to the top-right fiducial layout
/// and refined online whenever both bullseye rings and QR code are visible simultaneously.
const DEFAULT_QR_LOCAL_BULLSEYE: (f64, f64) = (-1.65, 2.58);

const COLOR_ELLIPSES: Rgb<u8> = Rgb([0, 215, 65]);
const COLOR_TARGET_CENTER: Rgb<u8> = Rgb([40, 255, 40]);
const COLOR_LASER: Rgb<u8> = Rgb([0, 225, 255]);
const COLOR_QR_CODE: Rgb<u8> = Rgb([255, 155, 0]);
const COLOR_QR_TARGET_EST: Rgb<u8> = Rgb([240, 45, 255]);

#[must_use]
pub fn to_protocol_point(pt: Point2<f32>) -> Point {
    Point { x: pt.x, y: pt.y }
}

#[derive(Serialize, Deserialize, Debug, Clone, Copy)]
#[serde(rename_all = "snake_case")]
pub struct CvOutput {
    pub target: Option<Point>,
    pub laser: Option<Point>,
    pub qr_confirmed: bool,
    pub used_qr_backup: bool,
    pub frame_width: u32,
    pub frame_height: u32,
}

impl CvOutput {
    #[must_use]
    pub const fn empty() -> Self {
        Self {
            target: None,
            laser: None,
            qr_confirmed: false,
            used_qr_backup: false,
            frame_width: 0,
            frame_height: 0,
        }
    }
}

#[derive(Clone)]
pub struct RawFrame {
    pub image: Arc<RgbImage>,
}

/// Fitted planar ellipse parameters in image pixel coordinates.
#[derive(Debug, Clone, Copy)]
pub struct FittedEllipse {
    pub center_x: f64,
    pub center_y: f64,
    pub semi_major: f64,
    pub semi_minor: f64,
    /// Orientation of the semi-major axis in radians relative to `+X`.
    pub angle_rad: f64,
}

/// Validates radial ellipse fit residual and angular octant coverage across contour perimeter points.
#[allow(clippy::too_many_arguments)]
fn verify_ellipse_points(
    points: &[imageproc::point::Point<i32>],
    mean_x: f64,
    mean_y: f64,
    scale: f64,
    uc: f64,
    vc: f64,
    conic_horiz: f64,
    conic_cross: f64,
    conic_vert: f64,
) -> bool {
    let mut sq_err_sum = 0.0_f64;
    let mut octant_mask = 0_u8;
    for pt in points {
        let du = (f64::from(pt.x) - mean_x) / scale - uc;
        let dv = (f64::from(pt.y) - mean_y) / scale - vc;
        let quad = conic_horiz * du * du + 2.0 * conic_cross * du * dv + conic_vert * dv * dv;
        if quad <= 0.0 {
            return false;
        }
        let radial_err = quad.sqrt() - 1.0;
        sq_err_sum += radial_err * radial_err;

        let angle = dv.atan2(du);
        let octant = (((angle + std::f64::consts::PI) / (2.0 * std::f64::consts::PI)) * 8.0)
            .floor()
            .clamp(0.0, 7.0) as u8;
        octant_mask |= 1_u8 << octant;
    }

    let rms_radial_err = (sq_err_sum / (points.len() as f64)).sqrt();
    rms_radial_err <= 0.065 && octant_mask.count_ones() >= 7
}

/// Fits a general rotated ellipse `A u^2 + B u v + C v^2 + D u + E v = 1` in normalized
/// contour-centered coordinates.
fn fit_contour_ellipse(
    points: &[imageproc::point::Point<i32>],
    img_w: u32,
    img_h: u32,
) -> Option<FittedEllipse> {
    if points.len() < 20 {
        return None;
    }

    let point_count = points.len() as f64;
    let (sum_x, sum_y) = points.iter().fold((0.0_f64, 0.0_f64), |(sx, sy), pt| {
        (sx + f64::from(pt.x), sy + f64::from(pt.y))
    });
    let mean_x = sum_x / point_count;
    let mean_y = sum_y / point_count;

    let var_sum = points.iter().fold(0.0_f64, |acc, pt| {
        let dx = f64::from(pt.x) - mean_x;
        let dy = f64::from(pt.y) - mean_y;
        acc + dx * dx + dy * dy
    });
    let scale = (var_sum / point_count).sqrt();
    let max_allowed_radius = f64::from(img_w.min(img_h)) * 0.48;
    if scale < 5.0 || scale > max_allowed_radius {
        return None;
    }

    let mut ata = SMatrix::<f64, 5, 5>::zeros();
    let mut atb = SVector::<f64, 5>::zeros();
    for pt in points {
        let norm_u = (f64::from(pt.x) - mean_x) / scale;
        let norm_v = (f64::from(pt.y) - mean_y) / scale;
        let row = SVector::<f64, 5>::new(
            norm_u * norm_u,
            norm_u * norm_v,
            norm_v * norm_v,
            norm_u,
            norm_v,
        );
        ata += row * row.transpose();
        atb += row;
    }

    let params: [f64; 5] = ata.lu().solve(&atb)?.into();
    let [c_a, c_b, c_c, c_d, c_e] = params;

    let disc = 4.0 * c_a * c_c - c_b * c_b;
    if disc <= 1e-6 || c_a <= 0.0 || c_c <= 0.0 {
        return None;
    }

    let uc = (c_b * c_e - 2.0 * c_c * c_d) / disc;
    let vc = (c_b * c_d - 2.0 * c_a * c_e) / disc;
    if uc.hypot(vc) > 0.85 {
        return None;
    }

    let rhs_shifted = 1.0 + c_a * uc * uc + c_b * uc * vc + c_c * vc * vc;
    if rhs_shifted <= 1e-6 {
        return None;
    }

    let conic_horiz = c_a / rhs_shifted;
    let conic_cross = (0.5 * c_b) / rhs_shifted;
    let conic_vert = c_c / rhs_shifted;

    let trace_m = conic_horiz + conic_vert;
    let det_m = conic_horiz.mul_add(conic_vert, -(conic_cross * conic_cross));
    if trace_m <= 0.0 || det_m <= 1e-9 {
        return None;
    }
    let gap = (trace_m * trace_m - 4.0 * det_m).max(0.0).sqrt();
    let lambda_max = f64::midpoint(trace_m, gap);
    let lambda_min = 0.5 * (trace_m - gap);
    if lambda_min <= 1e-9 {
        return None;
    }

    let semi_major = scale / lambda_min.sqrt();
    let semi_minor = scale / lambda_max.sqrt();
    if semi_minor < 4.0 || semi_major > max_allowed_radius || (semi_minor / semi_major) < 0.25 {
        return None;
    }

    if !verify_ellipse_points(
        points,
        mean_x,
        mean_y,
        scale,
        uc,
        vc,
        conic_horiz,
        conic_cross,
        conic_vert,
    ) {
        return None;
    }

    let center_x = mean_x + scale * uc;
    let center_y = mean_y + scale * vc;
    if center_x < 0.0
        || center_y < 0.0
        || center_x >= f64::from(img_w)
        || center_y >= f64::from(img_h)
    {
        return None;
    }

    let angle_rad = 0.5 * (-2.0 * conic_cross).atan2(conic_vert - conic_horiz);

    Some(FittedEllipse {
        center_x,
        center_y,
        semi_major,
        semi_minor,
        angle_rad,
    })
}

/// Interval at which aggregated CV pipeline stage timings are written to the saved debug logs.
const CV_SUMMARY_INTERVAL: Duration = Duration::from_secs(5);

/// Per-stage timing breakdown (in milliseconds) for profiling the CV pipeline.
#[derive(Debug, Clone, Copy, Default)]
pub struct CvStageTimingsMs {
    pub grayscale: f64,
    pub clean_gray: f64,
    pub integral: f64,
    pub adaptive_thresh: f64,
    pub contours: f64,
    pub fit_ellipses: f64,
    pub cluster: f64,
    pub qr_roi_1x: f64,
    pub qr_roi_2x: f64,
    pub qr_full_1x: f64,
    pub qr_full_2x: f64,
    pub qr_fusion: f64,
    pub laser_scan: f64,
    pub laser_cc: f64,
    pub worker_total: f64,
}

fn elapsed_ms(start: Instant) -> f64 {
    start.elapsed().as_secs_f64() * 1000.0
}

/// Builds a binary dark-stroke foreground mask using an integral-image local adaptive threshold,
/// masking out strong red laser pixels so the laser dot cannot perturb ring contours.
fn build_dark_stroke_mask(
    rgb: &RgbImage,
    gray: &GrayImage,
    timings: &mut CvStageTimingsMs,
) -> GrayImage {
    let t_clean = Instant::now();
    let (width, height) = rgb.dimensions();
    let mut cleaned_gray = GrayImage::new(width, height);

    for py in 0..height {
        for px in 0..width {
            let [red, green, blue] = rgb.get_pixel(px, py).0;
            let is_laser_red =
                red >= 180 && red.saturating_sub(green) >= 80 && red.saturating_sub(blue) >= 80;
            let lum = if is_laser_red {
                255_u8
            } else {
                gray.get_pixel(px, py).0[0]
            };
            cleaned_gray.put_pixel(px, py, Luma([lum]));
        }
    }
    timings.clean_gray = elapsed_ms(t_clean);

    let t_int = Instant::now();
    let integral = integral_image::<_, u64>(&cleaned_gray);
    timings.integral = elapsed_ms(t_int);

    let t_thr = Instant::now();
    let radius = (width.min(height) / 28).max(10);
    let contrast_margin = 20_u64;
    let mut mask = GrayImage::new(width, height);
    let max_x = width.saturating_sub(1);
    let max_y = height.saturating_sub(1);

    for py in 0..height {
        let top = py.saturating_sub(radius);
        let bottom = (py + radius).min(max_y);
        for px in 0..width {
            let left = px.saturating_sub(radius);
            let right = (px + radius).min(max_x);
            let count = u64::from((bottom - top + 1) * (right - left + 1));
            let sum = sum_image_pixels(&integral, left, top, right, bottom)[0];
            let px_val = u64::from(cleaned_gray.get_pixel(px, py).0[0]);

            if (px_val + contrast_margin) * count < sum {
                mask.put_pixel(px, py, Luma([255_u8]));
            }
        }
    }
    timings.adaptive_thresh = elapsed_ms(t_thr);

    mask
}

/// Primary target detector: finds concentric planar-distorted bullseye rings and returns their
/// shared center alongside the matched `FittedEllipse` ring contours.
fn detect_bullseye_concentric_timed(
    rgb: &RgbImage,
    gray: &GrayImage,
    timings: &mut CvStageTimingsMs,
) -> Option<(Point2<f32>, Vec<FittedEllipse>)> {
    let (w, h) = rgb.dimensions();
    if w == 0 || h == 0 {
        return None;
    }

    let mask = build_dark_stroke_mask(rgb, gray, timings);

    let t_contours = Instant::now();
    let contours = find_contours::<i32>(&mask);
    timings.contours = elapsed_ms(t_contours);

    let t_fit = Instant::now();
    let mut ellipses: Vec<FittedEllipse> = Vec::new();
    for contour in &contours {
        if matches!(contour.border_type, BorderType::Outer | BorderType::Hole)
            && let Some(el) = fit_contour_ellipse(&contour.points, w, h)
        {
            ellipses.push(el);
        }
    }
    timings.fit_ellipses = elapsed_ms(t_fit);

    let t_cluster = Instant::now();
    if ellipses.len() < 2 {
        timings.cluster = elapsed_ms(t_cluster);
        return None;
    }

    let mut best_cluster: Option<(usize, Point2<f32>, Vec<FittedEllipse>)> = None;

    for (idx, seed) in ellipses.iter().enumerate() {
        let mut members = vec![*seed];
        for (other_idx, cand) in ellipses.iter().enumerate() {
            if idx == other_idx {
                continue;
            }
            let max_major = seed.semi_major.max(cand.semi_major);
            let tol = (0.09 * max_major).max(6.0);
            let dist = (seed.center_x - cand.center_x).hypot(seed.center_y - cand.center_y);

            let ratio_a = seed.semi_minor / seed.semi_major;
            let ratio_b = cand.semi_minor / cand.semi_major;
            if dist <= tol && (ratio_a - ratio_b).abs() <= 0.22 {
                members.push(*cand);
            }
        }

        if members.len() < 2 {
            continue;
        }

        let min_r = members
            .iter()
            .map(|e| e.semi_major)
            .fold(f64::INFINITY, f64::min);
        let max_r = members.iter().map(|e| e.semi_major).fold(0.0_f64, f64::max);

        if max_r < min_r * 1.30 {
            continue;
        }

        let mut w_sum = 0.0_f64;
        let mut wx = 0.0_f64;
        let mut wy = 0.0_f64;
        for el in &members {
            let weight = 1.0 / (el.semi_major * el.semi_minor).sqrt().max(1.0);
            w_sum += weight;
            wx += weight * el.center_x;
            wy += weight * el.center_y;
        }

        let center = Point2::new((wx / w_sum) as f32, (wy / w_sum) as f32);
        let score = members.len();
        if best_cluster
            .as_ref()
            .is_none_or(|(best_score, _, _)| score > *best_score)
        {
            best_cluster = Some((score, center, members));
        }
    }
    timings.cluster = elapsed_ms(t_cluster);

    best_cluster.map(|(_, pt, rings)| (pt, rings))
}

/// Computes the exact 3x3 planar homography mapping the QR unit square
/// `[(0,0), (1,0), (1,1), (0,1)]` to detected image corners `[TL, TR, BR, BL]`.
#[allow(clippy::indexing_slicing)]
fn solve_unit_square_homography(corners: [(f64, f64); 4]) -> Option<Matrix3<f64>> {
    let unit = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)];
    let mut mat_a = SMatrix::<f64, 8, 8>::zeros();
    let mut vec_b = SVector::<f64, 8>::zeros();

    for idx in 0..4 {
        let (src_u, src_v) = unit[idx];
        let (dst_x, dst_y) = corners[idx];
        let r0 = 2 * idx;
        let r1 = r0 + 1;

        mat_a[(r0, 0)] = src_u;
        mat_a[(r0, 1)] = src_v;
        mat_a[(r0, 2)] = 1.0;
        mat_a[(r0, 6)] = -src_u * dst_x;
        mat_a[(r0, 7)] = -src_v * dst_x;
        vec_b[r0] = dst_x;

        mat_a[(r1, 3)] = src_u;
        mat_a[(r1, 4)] = src_v;
        mat_a[(r1, 5)] = 1.0;
        mat_a[(r1, 6)] = -src_u * dst_y;
        mat_a[(r1, 7)] = -src_v * dst_y;
        vec_b[r1] = dst_y;
    }

    let sol: [f64; 8] = mat_a.lu().solve(&vec_b)?.into();
    let [h0, h1, h2, h3, h4, h5, h6, h7] = sol;
    Some(Matrix3::new(h0, h1, h2, h3, h4, h5, h6, h7, 1.0))
}

fn apply_homography(homography: &Matrix3<f64>, coord_u: f64, coord_v: f64) -> Option<(f64, f64)> {
    let projected = homography * Vector3::new(coord_u, coord_v, 1.0);
    if projected.z.abs() <= 1e-7 {
        return None;
    }
    Some((projected.x / projected.z, projected.y / projected.z))
}

#[derive(Debug, Clone)]
pub struct QrFiducialDetection {
    pub homography: Matrix3<f64>,
    pub qr_center: Point2<f32>,
    pub corners: [(f32, f32); 4],
    pub payload: Option<String>,
}

fn detect_qr_with_transform(
    img: GrayImage,
    offset_x: f64,
    offset_y: f64,
    inv_scale: f64,
) -> Option<QrFiducialDetection> {
    let mut prepared = rqrr::PreparedImage::prepare(img);
    let grids = prepared.detect_grids();
    let first_grid = grids.first()?;

    let [b0, b1, b2, b3] = first_grid.bounds;
    let corners_f64 = [
        (
            f64::from(b0.x).mul_add(inv_scale, offset_x),
            f64::from(b0.y).mul_add(inv_scale, offset_y),
        ),
        (
            f64::from(b1.x).mul_add(inv_scale, offset_x),
            f64::from(b1.y).mul_add(inv_scale, offset_y),
        ),
        (
            f64::from(b2.x).mul_add(inv_scale, offset_x),
            f64::from(b2.y).mul_add(inv_scale, offset_y),
        ),
        (
            f64::from(b3.x).mul_add(inv_scale, offset_x),
            f64::from(b3.y).mul_add(inv_scale, offset_y),
        ),
    ];
    let homography = solve_unit_square_homography(corners_f64)?;
    let (cx, cy) = apply_homography(&homography, 0.5, 0.5)?;
    let payload = first_grid.decode().ok().map(|(_, text)| text);
    let corners = [
        (corners_f64[0].0 as f32, corners_f64[0].1 as f32),
        (corners_f64[1].0 as f32, corners_f64[1].1 as f32),
        (corners_f64[2].0 as f32, corners_f64[2].1 as f32),
        (corners_f64[3].0 as f32, corners_f64[3].1 as f32),
    ];

    Some(QrFiducialDetection {
        homography,
        qr_center: Point2::new(cx as f32, cy as f32),
        corners,
        payload,
    })
}

/// Detects the top-right fiducial QR code and solves its 2D planar wall homography.
///
/// When `bullseye_hint` is available, searches a compact upper-right ROI first (`1x` then `2x`)
/// for `< 2 ms` per-frame detection before falling back to full-frame search.
fn detect_qr_fiducial_timed(
    gray: &GrayImage,
    bullseye_hint: Option<(Point2<f32>, f64)>,
    timings: &mut CvStageTimingsMs,
) -> Option<QrFiducialDetection> {
    let (w, h) = gray.dimensions();

    if let Some((hint, outer_radius)) = bullseye_hint {
        let span = ((outer_radius * 3.0).round() as u32).clamp(180, 420);
        let cx = (hint.x.round() as i64).clamp(0, i64::from(w));
        let cy = (hint.y.round() as i64).clamp(0, i64::from(h));
        let x0 = (cx - i64::from(span / 4)).clamp(0, i64::from(w)) as u32;
        let y0 = (cy - i64::from(span)).clamp(0, i64::from(h)) as u32;
        let crop_w = (span + span / 4).min(w.saturating_sub(x0));
        let crop_h = (span + span / 4).min(h.saturating_sub(y0));

        if crop_w >= 32 && crop_h >= 32 {
            let t_roi1 = Instant::now();
            let sub = image::imageops::crop_imm(gray, x0, y0, crop_w, crop_h).to_image();
            let found_1x = detect_qr_with_transform(sub.clone(), f64::from(x0), f64::from(y0), 1.0);
            timings.qr_roi_1x = elapsed_ms(t_roi1);
            if found_1x.is_some() {
                return found_1x;
            }

            let t_roi2 = Instant::now();
            let upscaled = image::imageops::resize(
                &sub,
                crop_w * 2,
                crop_h * 2,
                image::imageops::FilterType::Triangle,
            );
            let found_2x = detect_qr_with_transform(upscaled, f64::from(x0), f64::from(y0), 0.5);
            timings.qr_roi_2x = elapsed_ms(t_roi2);
            if found_2x.is_some() {
                return found_2x;
            }
        }
    }

    let t_full1 = Instant::now();
    let found_full1 = detect_qr_with_transform(gray.clone(), 0.0, 0.0, 1.0);
    timings.qr_full_1x = elapsed_ms(t_full1);
    if found_full1.is_some() {
        return found_full1;
    }

    if bullseye_hint.is_none() && w <= 1600 && h <= 1200 {
        let t_full2 = Instant::now();
        let upscaled =
            image::imageops::resize(gray, w * 2, h * 2, image::imageops::FilterType::Triangle);
        let found_full2 = detect_qr_with_transform(upscaled, 0.0, 0.0, 0.5);
        timings.qr_full_2x = elapsed_ms(t_full2);
        if found_full2.is_some() {
            return found_full2;
        }
    }

    None
}

/// Combined target detection state holding online-refined QR-to-bullseye local offset.
pub struct TargetDetector {
    qr_local_bullseye: (f64, f64),
    has_calibrated_offset: bool,
}

impl Default for TargetDetector {
    fn default() -> Self {
        Self::new()
    }
}

#[derive(Debug, Clone)]
pub struct TargetDetectionResult {
    /// Final target center chosen by fusion (bullseye primary, QR homography backup when occluded).
    pub target: Option<Point2<f32>>,
    /// Concentric ellipses matched as the target rings.
    pub target_ellipses: Vec<FittedEllipse>,
    /// Detected fiducial QR code center.
    pub qr_center: Option<Point2<f32>>,
    /// Detected fiducial QR code 4 corners `[TL, TR, BR, BL]`.
    pub qr_corners: Option<[(f32, f32); 4]>,
    /// Target center projected solely from the QR code's 2D planar homography.
    pub qr_projected_target: Option<Point2<f32>>,
    pub qr_confirmed: bool,
    pub used_qr_backup: bool,
}

impl TargetDetector {
    #[must_use]
    pub const fn new() -> Self {
        Self {
            qr_local_bullseye: DEFAULT_QR_LOCAL_BULLSEYE,
            has_calibrated_offset: false,
        }
    }

    /// Runs primary concentric bullseye detection and supplementary/backup QR fiducial detection.
    pub fn detect(&mut self, rgb: &RgbImage) -> TargetDetectionResult {
        let mut dummy = CvStageTimingsMs::default();
        self.detect_timed(rgb, &mut dummy)
    }

    #[allow(clippy::too_many_lines)]
    pub fn detect_timed(
        &mut self,
        rgb: &RgbImage,
        timings: &mut CvStageTimingsMs,
    ) -> TargetDetectionResult {
        let (w, h) = rgb.dimensions();

        let t_gray = Instant::now();
        let gray: GrayImage = image::imageops::grayscale(rgb);
        timings.grayscale = elapsed_ms(t_gray);

        let bullseye_match = detect_bullseye_concentric_timed(rgb, &gray, timings);

        let qr_hint = bullseye_match.as_ref().map(|(center, rings)| {
            let max_r = rings.iter().map(|r| r.semi_major).fold(60.0_f64, f64::max);
            (*center, max_r)
        });

        let qr_opt = detect_qr_fiducial_timed(&gray, qr_hint, timings);
        let t_fusion = Instant::now();
        if let Some(ref qr) = qr_opt
            && let Some(ref text) = qr.payload
        {
            trace!("Decoded fiducial QR payload: {text}");
        }

        let qr_center = qr_opt.as_ref().map(|q| q.qr_center);
        let qr_corners = qr_opt.as_ref().map(|q| q.corners);

        let result = match (bullseye_match, qr_opt) {
            (Some((bullseye, rings)), Some(qr)) => {
                let mut confirmed = false;
                if let Some(h_inv) = qr.homography.try_inverse()
                    && let Some((qu, qv)) =
                        apply_homography(&h_inv, f64::from(bullseye.x), f64::from(bullseye.y))
                    && (-8.0..=-0.4).contains(&qu)
                    && (0.4..=8.0).contains(&qv)
                {
                    if self.has_calibrated_offset {
                        let err_in_qr_units =
                            (qu - self.qr_local_bullseye.0).hypot(qv - self.qr_local_bullseye.1);
                        if err_in_qr_units <= 1.25 {
                            confirmed = true;
                            self.qr_local_bullseye.0 =
                                0.20_f64.mul_add(qu, 0.80 * self.qr_local_bullseye.0);
                            self.qr_local_bullseye.1 =
                                0.20_f64.mul_add(qv, 0.80 * self.qr_local_bullseye.1);
                        }
                    } else {
                        self.qr_local_bullseye = (qu, qv);
                        self.has_calibrated_offset = true;
                        confirmed = true;
                    }
                }

                let qr_projected_target = apply_homography(
                    &qr.homography,
                    self.qr_local_bullseye.0,
                    self.qr_local_bullseye.1,
                )
                .map(|(px, py)| Point2::new(px as f32, py as f32));

                TargetDetectionResult {
                    target: Some(bullseye),
                    target_ellipses: rings,
                    qr_center,
                    qr_corners,
                    qr_projected_target,
                    qr_confirmed: confirmed,
                    used_qr_backup: false,
                }
            }
            (Some((bullseye, rings)), None) => TargetDetectionResult {
                target: Some(bullseye),
                target_ellipses: rings,
                qr_center: None,
                qr_corners: None,
                qr_projected_target: None,
                qr_confirmed: false,
                used_qr_backup: false,
            },
            (None, Some(qr)) => {
                let qr_projected_target = apply_homography(
                    &qr.homography,
                    self.qr_local_bullseye.0,
                    self.qr_local_bullseye.1,
                )
                .filter(|&(px, py)| {
                    px >= 0.0 && py >= 0.0 && px < f64::from(w) && py < f64::from(h)
                })
                .map(|(px, py)| Point2::new(px as f32, py as f32));

                if qr_projected_target.is_some() {
                    debug!("Bullseye occluded; using QR homography backup target estimate");
                }

                TargetDetectionResult {
                    target: qr_projected_target,
                    target_ellipses: Vec::new(),
                    qr_center,
                    qr_corners,
                    qr_projected_target,
                    qr_confirmed: qr_projected_target.is_some(),
                    used_qr_backup: qr_projected_target.is_some(),
                }
            }
            (None, None) => TargetDetectionResult {
                target: None,
                target_ellipses: Vec::new(),
                qr_center: None,
                qr_corners: None,
                qr_projected_target: None,
                qr_confirmed: false,
                used_qr_backup: false,
            },
        };
        timings.qr_fusion = elapsed_ms(t_fusion);
        result
    }
}

#[must_use]
pub fn detect_laser_spot(rgb: &RgbImage) -> Option<Point2<f32>> {
    let mut dummy = CvStageTimingsMs::default();
    detect_laser_spot_timed(rgb, &mut dummy)
}

#[allow(clippy::many_single_char_names)]
fn detect_laser_spot_timed(rgb: &RgbImage, timings: &mut CvStageTimingsMs) -> Option<Point2<f32>> {
    let t_scan = Instant::now();
    let (w, h) = rgb.dimensions();
    if w == 0 || h == 0 {
        return None;
    }

    let mut red_coords: Vec<(u32, u32)> = Vec::new();
    let mut min_x = w;
    let mut min_y = h;
    let mut max_x = 0_u32;
    let mut max_y = 0_u32;

    for (x, y, px) in rgb.enumerate_pixels() {
        let [r, g, b] = px.0;
        if r >= 180 && r.saturating_sub(g) >= 80 && r.saturating_sub(b) >= 80 {
            red_coords.push((x, y));
            min_x = min_x.min(x);
            min_y = min_y.min(y);
            max_x = max_x.max(x);
            max_y = max_y.max(y);
        }
    }
    timings.laser_scan = elapsed_ms(t_scan);

    if red_coords.len() < 2 {
        return None;
    }

    let t_cc = Instant::now();
    let roi_w = max_x - min_x + 1;
    let roi_h = max_y - min_y + 1;
    let mut mask = GrayImage::new(roi_w, roi_h);
    for (rx, ry) in red_coords {
        mask.put_pixel(rx - min_x, ry - min_y, Luma([255_u8]));
    }

    let labels = connected_components(&mask, Connectivity::Eight, Luma([0_u8]));
    let mut sums: HashMap<u32, (f64, f64, u64)> = HashMap::new();

    for (lx, ly, lbl) in labels.enumerate_pixels() {
        let id = lbl.0[0];
        if id == 0 {
            continue;
        }
        let entry = sums.entry(id).or_insert((0.0, 0.0, 0));
        entry.0 += f64::from(lx + min_x);
        entry.1 += f64::from(ly + min_y);
        entry.2 += 1;
    }

    let res = sums
        .into_values()
        .filter(|(_, _, count)| *count >= 2)
        .max_by_key(|(_, _, count)| *count)
        .map(|(sx, sy, count)| {
            let c = count as f32;
            Point2::new((sx as f32) / c, (sy as f32) / c)
        });
    timings.laser_cc = elapsed_ms(t_cc);
    res
}

fn draw_thick_segment(img: &mut RgbImage, start: (f32, f32), end: (f32, f32), color: Rgb<u8>) {
    draw_line_segment_mut(img, start, end, color);
    draw_line_segment_mut(img, (start.0 + 1.0, start.1), (end.0 + 1.0, end.1), color);
    draw_line_segment_mut(img, (start.0, start.1 + 1.0), (end.0, end.1 + 1.0), color);
}

fn draw_rotated_ellipse(img: &mut RgbImage, ellipse: &FittedEllipse, color: Rgb<u8>) {
    let steps = 96_usize;
    let (sin_a, cos_a) = ellipse.angle_rad.sin_cos();
    let point_at = |step: usize| -> (f32, f32) {
        let phi = (2.0 * std::f64::consts::PI * (step as f64)) / (steps as f64);
        let (sin_p, cos_p) = phi.sin_cos();
        let lx = ellipse.semi_major * cos_p;
        let ly = ellipse.semi_minor * sin_p;
        let px = ellipse.center_x + lx * cos_a - ly * sin_a;
        let py = ellipse.center_y + lx * sin_a + ly * cos_a;
        (px as f32, py as f32)
    };

    let mut prev = point_at(0);
    for step in 1..=steps {
        let curr = point_at(step);
        draw_thick_segment(img, prev, curr, color);
        prev = curr;
    }
}

/// Minimal 5x7 uppercase/digit/punctuation bitmap glyph table for self-contained HUD legends.
#[allow(clippy::too_many_lines)]
const fn glyph_5x7(ch: char) -> [u8; 7] {
    match ch.to_ascii_uppercase() {
        'A' => [
            0b01110, 0b10001, 0b10001, 0b11111, 0b10001, 0b10001, 0b10001,
        ],
        'B' => [
            0b11110, 0b10001, 0b10001, 0b11110, 0b10001, 0b10001, 0b11110,
        ],
        'C' => [
            0b01110, 0b10001, 0b10000, 0b10000, 0b10000, 0b10001, 0b01110,
        ],
        'D' => [
            0b11100, 0b10010, 0b10001, 0b10001, 0b10001, 0b10010, 0b11100,
        ],
        'E' => [
            0b11111, 0b10000, 0b10000, 0b11110, 0b10000, 0b10000, 0b11111,
        ],
        'F' => [
            0b11111, 0b10000, 0b10000, 0b11110, 0b10000, 0b10000, 0b10000,
        ],
        'G' => [
            0b01110, 0b10001, 0b10000, 0b10111, 0b10001, 0b10001, 0b01110,
        ],
        'I' => [
            0b01110, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b01110,
        ],
        'K' => [
            0b10001, 0b10010, 0b10100, 0b11000, 0b10100, 0b10010, 0b10001,
        ],
        'L' => [
            0b10000, 0b10000, 0b10000, 0b10000, 0b10000, 0b10000, 0b11111,
        ],
        'M' => [
            0b10001, 0b11011, 0b10101, 0b10101, 0b10001, 0b10001, 0b10001,
        ],
        'N' => [
            0b10001, 0b11001, 0b10101, 0b10011, 0b10001, 0b10001, 0b10001,
        ],
        'O' => [
            0b01110, 0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b01110,
        ],
        'P' => [
            0b11110, 0b10001, 0b10001, 0b11110, 0b10000, 0b10000, 0b10000,
        ],
        'Q' => [
            0b01110, 0b10001, 0b10001, 0b10001, 0b10101, 0b10010, 0b01101,
        ],
        'R' => [
            0b11110, 0b10001, 0b10001, 0b11110, 0b10100, 0b10010, 0b10001,
        ],
        'S' => [
            0b01111, 0b10000, 0b10000, 0b01110, 0b00001, 0b00001, 0b11110,
        ],
        'T' => [
            0b11111, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100,
        ],
        'U' => [
            0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b01110,
        ],
        'X' => [
            0b10001, 0b10001, 0b01010, 0b00100, 0b01010, 0b10001, 0b10001,
        ],
        '0' => [
            0b01110, 0b10011, 0b10101, 0b10101, 0b11001, 0b10001, 0b01110,
        ],
        '1' => [
            0b00100, 0b01100, 0b00100, 0b00100, 0b00100, 0b00100, 0b01110,
        ],
        '2' => [
            0b01110, 0b10001, 0b00001, 0b00110, 0b01000, 0b10000, 0b11111,
        ],
        '3' => [
            0b11110, 0b00001, 0b00001, 0b01110, 0b00001, 0b00001, 0b11110,
        ],
        '4' => [
            0b00010, 0b00110, 0b01010, 0b10010, 0b11111, 0b00010, 0b00010,
        ],
        '5' => [
            0b11111, 0b10000, 0b11110, 0b00001, 0b00001, 0b10001, 0b01110,
        ],
        '6' => [
            0b01110, 0b10000, 0b10000, 0b11110, 0b10001, 0b10001, 0b01110,
        ],
        '7' => [
            0b11111, 0b00001, 0b00010, 0b00100, 0b01000, 0b01000, 0b01000,
        ],
        '8' => [
            0b01110, 0b10001, 0b10001, 0b01110, 0b10001, 0b10001, 0b01110,
        ],
        '9' => [
            0b01110, 0b10001, 0b10001, 0b01111, 0b00001, 0b00001, 0b01110,
        ],
        ':' => [
            0b00000, 0b00100, 0b00100, 0b00000, 0b00100, 0b00100, 0b00000,
        ],
        ',' => [
            0b00000, 0b00000, 0b00000, 0b00000, 0b00100, 0b00100, 0b01000,
        ],
        '.' => [
            0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b00100, 0b00100,
        ],
        '-' => [
            0b00000, 0b00000, 0b00000, 0b11111, 0b00000, 0b00000, 0b00000,
        ],
        '+' => [
            0b00000, 0b00100, 0b00100, 0b11111, 0b00100, 0b00100, 0b00000,
        ],
        '(' => [
            0b00010, 0b00100, 0b01000, 0b01000, 0b01000, 0b00100, 0b00010,
        ],
        ')' => [
            0b01000, 0b00100, 0b00010, 0b00010, 0b00010, 0b00100, 0b01000,
        ],
        _ => [0; 7],
    }
}

fn draw_bitmap_text(
    img: &mut RgbImage,
    mut x: u32,
    y: u32,
    scale: u32,
    text: &str,
    color: Rgb<u8>,
) {
    let (w, h) = img.dimensions();
    for ch in text.chars() {
        let rows = glyph_5x7(ch);
        for (ry, &bits) in rows.iter().enumerate() {
            for cx in 0..5_u32 {
                if (bits & (1_u8 << (4 - cx))) != 0 {
                    for sy in 0..scale {
                        for sx in 0..scale {
                            let px = x + cx * scale + sx;
                            let py = y + (ry as u32) * scale + sy;
                            if px < w && py < h {
                                img.put_pixel(px, py, color);
                            }
                        }
                    }
                }
            }
        }
        x += 6 * scale;
    }
}

fn fmt_opt_point(pt: Option<Point>) -> String {
    pt.map_or_else(
        || "NONE".to_string(),
        |p| format!("({:.1}, {:.1})", p.x, p.y),
    )
}

fn draw_cv_hud_legend(
    img: &mut RgbImage,
    ellipse_count: usize,
    target_center: Option<Point>,
    laser_pt: Option<Point>,
    qr_center: Option<Point>,
    qr_target_est: Option<Point>,
) {
    let box_w = 475_u32.min(img.width());
    let box_h = 132_u32.min(img.height());

    // Darken top-left HUD background box so colored labels pop on any image brightness
    for py in 8..box_h {
        for px in 8..box_w {
            let [r, g, b] = img.get_pixel(px, py).0;
            img.put_pixel(px, py, Rgb([r / 5, g / 5, b / 5]));
        }
    }

    let entries = [
        (COLOR_ELLIPSES, format!("ELLIPSES: {ellipse_count}")),
        (
            COLOR_TARGET_CENTER,
            format!("TARGET CENTER (+): {}", fmt_opt_point(target_center)),
        ),
        (COLOR_LASER, format!("LASER: {}", fmt_opt_point(laser_pt))),
        (
            COLOR_QR_CODE,
            format!("QR CODE: {}", fmt_opt_point(qr_center)),
        ),
        (
            COLOR_QR_TARGET_EST,
            format!("QR TARGET EST (X): {}", fmt_opt_point(qr_target_est)),
        ),
    ];

    for (idx, (color, label)) in entries.iter().enumerate() {
        let row_y = 16 + (idx as u32) * 22;
        draw_filled_rect_mut(img, Rect::at(16, row_y as i32).of_size(14, 14), *color);
        draw_bitmap_text(img, 38, row_y, 2, label, *color);
    }
}

fn draw_qr_and_projection_overlay(out: &mut RgbImage, det: &TargetDetectionResult) {
    if let Some([c0, c1, c2, c3]) = det.qr_corners {
        draw_thick_segment(out, c0, c1, COLOR_QR_CODE);
        draw_thick_segment(out, c1, c2, COLOR_QR_CODE);
        draw_thick_segment(out, c2, c3, COLOR_QR_CODE);
        draw_thick_segment(out, c3, c0, COLOR_QR_CODE);
        draw_filled_rect_mut(
            out,
            Rect::at((c0.0 as i32) - 3, (c0.1 as i32) - 3).of_size(7, 7),
            COLOR_QR_CODE,
        );
    }
    if let Some(qpt) = det.qr_center {
        draw_thick_segment(
            out,
            (qpt.x - 6.0, qpt.y),
            (qpt.x + 6.0, qpt.y),
            COLOR_QR_CODE,
        );
        draw_thick_segment(
            out,
            (qpt.x, qpt.y - 6.0),
            (qpt.x, qpt.y + 6.0),
            COLOR_QR_CODE,
        );
    }

    if let Some(qr_est) = det.qr_projected_target {
        if let Some(qpt) = det.qr_center {
            draw_line_segment_mut(
                out,
                (qpt.x, qpt.y),
                (qr_est.x, qr_est.y),
                COLOR_QR_TARGET_EST,
            );
        }
        draw_hollow_circle_mut(
            out,
            (qr_est.x as i32, qr_est.y as i32),
            12,
            COLOR_QR_TARGET_EST,
        );
        draw_thick_segment(
            out,
            (qr_est.x - 11.0, qr_est.y - 11.0),
            (qr_est.x + 11.0, qr_est.y + 11.0),
            COLOR_QR_TARGET_EST,
        );
        draw_thick_segment(
            out,
            (qr_est.x - 11.0, qr_est.y + 11.0),
            (qr_est.x + 11.0, qr_est.y - 11.0),
            COLOR_QR_TARGET_EST,
        );
    }
}

/// Renders an annotated debug copy of `input_rgb` showing all five CV predictions:
/// 1. Target ellipses (lime green rotated ellipses)
/// 2. Target center (bright green `+` crosshair)
/// 3. Laser spot (cyan targeting reticle)
/// 4. QR code bounds & orientation (orange 4-corner polygon + `TL` marker)
/// 5. Target center estimated from the QR code (magenta `X` + ring + projection vector)
#[must_use]
pub fn render_cv_debug_overlay(
    input_rgb: &RgbImage,
    det: &TargetDetectionResult,
    target_center: Option<Point>,
    laser_pt: Option<Point>,
) -> RgbImage {
    let mut out = input_rgb.clone();

    for ellipse in &det.target_ellipses {
        draw_rotated_ellipse(&mut out, ellipse, COLOR_ELLIPSES);
    }

    draw_qr_and_projection_overlay(&mut out, det);

    if let Some(pt) = target_center {
        draw_thick_segment(
            &mut out,
            (pt.x - 15.0, pt.y),
            (pt.x + 15.0, pt.y),
            COLOR_TARGET_CENTER,
        );
        draw_thick_segment(
            &mut out,
            (pt.x, pt.y - 15.0),
            (pt.x, pt.y + 15.0),
            COLOR_TARGET_CENTER,
        );
        draw_filled_circle_mut(&mut out, (pt.x as i32, pt.y as i32), 3, COLOR_TARGET_CENTER);
    }

    // 3. Laser spot (cyan hollow reticle preserving red laser pixels inside)
    if let Some(lpt) = laser_pt {
        draw_hollow_circle_mut(&mut out, (lpt.x as i32, lpt.y as i32), 9, COLOR_LASER);
        draw_hollow_circle_mut(&mut out, (lpt.x as i32, lpt.y as i32), 10, COLOR_LASER);
        draw_thick_segment(
            &mut out,
            (lpt.x - 17.0, lpt.y),
            (lpt.x - 11.0, lpt.y),
            COLOR_LASER,
        );
        draw_thick_segment(
            &mut out,
            (lpt.x + 11.0, lpt.y),
            (lpt.x + 17.0, lpt.y),
            COLOR_LASER,
        );
        draw_thick_segment(
            &mut out,
            (lpt.x, lpt.y - 17.0),
            (lpt.x, lpt.y - 11.0),
            COLOR_LASER,
        );
        draw_thick_segment(
            &mut out,
            (lpt.x, lpt.y + 11.0),
            (lpt.x, lpt.y + 17.0),
            COLOR_LASER,
        );
    }

    draw_cv_hud_legend(
        &mut out,
        det.target_ellipses.len(),
        target_center,
        laser_pt,
        det.qr_center.map(to_protocol_point),
        det.qr_projected_target.map(to_protocol_point),
    );

    out
}

fn spawn_debug_frame_save(
    debug_arc: Arc<RgbImage>,
    det_res: TargetDetectionResult,
    target_pt: Option<Point>,
    laser_pt: Option<Point>,
    frame_num: u64,
) {
    tokio::task::spawn_blocking(move || {
        let debug_img = render_cv_debug_overlay(&debug_arc, &det_res, target_pt, laser_pt);
        let filename = format!("debug_frames/frame_{frame_num:05}.jpg");
        if let Err(e) = debug_img.save(&filename) {
            error!("Failed to save debug frame {filename}: {e}");
        }
    });
}

fn smooth_target_point(
    raw_target: Option<Point>,
    last_target: Option<Point>,
    alpha: f32,
    jump_threshold: f32,
) -> Option<Point> {
    match (raw_target, last_target) {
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
    }
}

fn log_periodic_cv_summary(
    frame_num: u64,
    window_elapsed: Duration,
    window: &[(f64, CvStageTimingsMs)],
) {
    if window.is_empty() {
        return;
    }

    let frame_count = window.len();
    let count_f = frame_count as f64;
    let avg = |f: fn(&CvStageTimingsMs) -> f64| -> f64 {
        window.iter().map(|(_, t)| f(t)).sum::<f64>() / count_f
    };
    let avg_wall = window.iter().map(|(w, _)| *w).sum::<f64>() / count_f;
    let max_wall = window.iter().map(|(w, _)| *w).fold(0.0_f64, f64::max);
    let elapsed_secs = window_elapsed.as_secs_f64().max(1e-3);
    let achieved_fps = count_f / elapsed_secs;
    let capacity_fps = 1000.0 / avg_wall.max(1e-3);

    debug!(
        "CV timing summary ({frame_count} frames in {elapsed_secs:.1}s @ {achieved_fps:.1} FPS | avg={avg_wall:.2}ms [{capacity_fps:.1} FPS cap] max={max_wall:.2}ms | total_frames={frame_num}):\n  \
         1. grayscale:        {:5.2} ms\n  \
         2. clean_gray(red):  {:5.2} ms\n  \
         3. integral_image:   {:5.2} ms\n  \
         4. adaptive_thresh:  {:5.2} ms\n  \
         5. find_contours:    {:5.2} ms\n  \
         6. fit_ellipses:     {:5.2} ms\n  \
         7. cluster_rings:    {:5.2} ms\n  \
         8. qr (roi1/roi2/f1/f2/fuse): {:5.2} / {:5.2} / {:5.2} / {:5.2} / {:5.2} ms\n  \
         9. laser (scan/cc):  {:5.2} / {:5.2} ms\n  \
         10. worker_total:    {:5.2} ms (async/pool overhead: {:5.2} ms)",
        avg(|t| t.grayscale),
        avg(|t| t.clean_gray),
        avg(|t| t.integral),
        avg(|t| t.adaptive_thresh),
        avg(|t| t.contours),
        avg(|t| t.fit_ellipses),
        avg(|t| t.cluster),
        avg(|t| t.qr_roi_1x),
        avg(|t| t.qr_roi_2x),
        avg(|t| t.qr_full_1x),
        avg(|t| t.qr_full_2x),
        avg(|t| t.qr_fusion),
        avg(|t| t.laser_scan),
        avg(|t| t.laser_cc),
        avg(|t| t.worker_total),
        (avg_wall - avg(|t| t.worker_total)).max(0.0),
    );
}

pub fn spawn_cv_pipeline(
    mut rx: watch::Receiver<RawFrame>,
    mut cv_enabled_rx: watch::Receiver<bool>,
    tx: watch::Sender<CvOutput>,
) -> JoinHandle<()> {
    if cfg!(feature = "save_debug_frames") {
        let _ = fs::create_dir_all("debug_frames");
    }

    tokio::spawn(async move {
        let mut frame_counter: u64 = 0;
        let mut last_target: Option<Point> = None;
        let mut detector = TargetDetector::new();
        let mut timing_window: Vec<(f64, CvStageTimingsMs)> = Vec::with_capacity(200);
        let mut last_summary_time = Instant::now();

        loop {
            tokio::select! {
                res = rx.changed() => {
                    if res.is_err() {
                        warn!("Camera feed disconnected, shutting down CV pipeline.");
                        break;
                    }
                }
                res = cv_enabled_rx.changed() => {
                    if res.is_ok() && !*cv_enabled_rx.borrow() {
                        last_target = None;
                        timing_window.clear();
                        last_summary_time = Instant::now();
                        let _ = tx.send(CvOutput::empty());
                    }
                    continue;
                }
            }

            if !*cv_enabled_rx.borrow() {
                continue;
            }

            let frame_wrapper = rx.borrow().clone();
            let (frame_width, frame_height) = frame_wrapper.image.dimensions();
            if frame_width == 0 || frame_height == 0 {
                continue;
            }

            frame_counter += 1;
            let compute_frame = frame_wrapper.clone();
            let start_cv = Instant::now();

            let Ok((returned_detector, det_res, raw_laser_point, stage_timings)) =
                tokio::task::spawn_blocking(move || {
                    let t_worker = Instant::now();
                    let mut timings = CvStageTimingsMs::default();
                    let rgb = compute_frame.image.as_ref();
                    let det = detector.detect_timed(rgb, &mut timings);
                    let laser = detect_laser_spot_timed(rgb, &mut timings).map(to_protocol_point);
                    timings.worker_total = elapsed_ms(t_worker);
                    (detector, det, laser, timings)
                })
                .await
            else {
                error!("CV blocking task panicked");
                detector = TargetDetector::new();
                continue;
            };
            detector = returned_detector;

            let duration = start_cv.elapsed();
            timing_window.push((duration.as_secs_f64() * 1000.0, stage_timings));
            let window_elapsed = last_summary_time.elapsed();
            if window_elapsed >= CV_SUMMARY_INTERVAL {
                log_periodic_cv_summary(frame_counter, window_elapsed, &timing_window);
                timing_window.clear();
                last_summary_time = Instant::now();
            }

            trace!("CV Frame processed in {duration:?}");
            if duration > Duration::from_millis(50) {
                warn!("CV processing lagging: took {duration:?}");
            }

            let filtered_target_point = smooth_target_point(
                det_res.target.map(to_protocol_point),
                last_target,
                0.8_f32,
                100.0_f32,
            );
            last_target = filtered_target_point;

            let qr_confirmed = det_res.qr_confirmed;
            let used_qr_backup = det_res.used_qr_backup;

            if cfg!(feature = "save_debug_frames") {
                spawn_debug_frame_save(
                    Arc::clone(&frame_wrapper.image),
                    det_res,
                    filtered_target_point,
                    raw_laser_point,
                    frame_counter,
                );
            }

            let _ = tx.send(CvOutput {
                target: filtered_target_point,
                laser: raw_laser_point,
                qr_confirmed,
                used_qr_backup,
                frame_width,
                frame_height,
            });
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

#[cfg(test)]
mod tests {
    use image::Rgb;
    use imageproc::drawing::{draw_filled_circle_mut, draw_filled_rect_mut};
    use imageproc::rect::Rect;

    use super::{TargetDetector, detect_laser_spot, render_cv_debug_overlay, to_protocol_point};
    use crate::hardware::{
        WallTargetPose, ensure_decodable_mock_fiducial_qr, load_target_image,
        render_planar_wall_frame,
    };

    #[test]
    fn bullseye_detected_across_planar_wall_poses() {
        let target_rgb = load_target_image("").expect("embedded target.png should load");
        let mut raw_detector = TargetDetector::new();
        let unwarped = raw_detector.detect(&target_rgb);
        let tex_bullseye = unwarped
            .target
            .expect("bullseye should be detected in unwarped target.png");
        assert!(unwarped.target_ellipses.len() >= 2);
        assert!(!unwarped.used_qr_backup);

        let poses = [
            WallTargetPose {
                x_m: -0.75,
                y_m: -0.35,
                wall_distance_m: 2.0,
                card_size_m: 1.05,
                wall_yaw_rad: 0.28,
                wall_pitch_rad: 0.22,
                camera_roll_rad: 0.05,
            },
            WallTargetPose {
                x_m: 0.0,
                y_m: -0.35,
                wall_distance_m: 2.0,
                card_size_m: 1.05,
                wall_yaw_rad: -0.15,
                wall_pitch_rad: 0.20,
                camera_roll_rad: -0.04,
            },
            WallTargetPose {
                x_m: 0.75,
                y_m: 0.35,
                wall_distance_m: 2.0,
                card_size_m: 1.05,
                wall_yaw_rad: -0.30,
                wall_pitch_rad: -0.22,
                camera_roll_rad: 0.06,
            },
        ];

        let mut detector = TargetDetector::new();
        for pose in &poses {
            let (canvas, truth_px) = render_planar_wall_frame(
                &target_rgb,
                1280,
                720,
                100.0,
                pose,
                (f64::from(tex_bullseye.x), f64::from(tex_bullseye.y)),
            );

            let res = detector.detect(&canvas);
            let detected = res
                .target
                .expect("concentric bullseye should be detected under planar wall distortion");
            assert!(!res.used_qr_backup, "primary bullseye should be used");
            assert!(res.target_ellipses.len() >= 2);

            let err_px = (detected.x - truth_px.0).hypot(detected.y - truth_px.1);
            assert!(
                err_px < 6.0,
                "bullseye center error {err_px:.2}px too large for pose {pose:?} (got {detected:?}, expected {truth_px:?})"
            );
        }
    }

    #[test]
    fn qr_homography_confirms_recovers_and_renders_debug_overlay() {
        let mut target_rgb = load_target_image("").expect("embedded target.png should load");
        ensure_decodable_mock_fiducial_qr(&mut target_rgb);

        let mut detector = TargetDetector::new();
        let unwarped = detector.detect(&target_rgb);
        let unwarped_center = unwarped.target.expect("unwarped bullseye");
        assert!(unwarped.qr_confirmed);
        assert!(unwarped.qr_corners.is_some());
        assert!(unwarped.qr_projected_target.is_some());

        let pose = WallTargetPose {
            x_m: 0.22,
            y_m: -0.16,
            wall_distance_m: 2.0,
            card_size_m: 1.0,
            wall_yaw_rad: 0.16,
            wall_pitch_rad: 0.14,
            camera_roll_rad: 0.03,
        };

        let (mut frame, truth_px) = render_planar_wall_frame(
            &target_rgb,
            1280,
            720,
            85.0,
            &pose,
            (f64::from(unwarped_center.x), f64::from(unwarped_center.y)),
        );
        draw_filled_circle_mut(&mut frame, (612, 298), 4, Rgb([255, 0, 0]));

        let initial = detector.detect(&frame);
        let laser = detect_laser_spot(&frame).map(to_protocol_point);
        assert!(initial.target.is_some());
        assert!(initial.qr_confirmed);
        assert!(initial.qr_projected_target.is_some());
        assert!(laser.is_some());

        let annotated = render_cv_debug_overlay(
            &frame,
            &initial,
            initial.target.map(to_protocol_point),
            laser,
        );
        assert_eq!(annotated.dimensions(), frame.dimensions());

        // Occlude the concentric bullseye rings while keeping the top-right fiducial QR visible
        let mask_x = (truth_px.0 as i32) - 90;
        let mask_y = (truth_px.1 as i32) - 90;
        draw_filled_rect_mut(
            &mut frame,
            Rect::at(mask_x, mask_y).of_size(180, 180),
            Rgb([255, 255, 255]),
        );

        let backup = detector.detect(&frame);
        let recovered = backup
            .target
            .expect("QR homography backup should recover occluded bullseye position");
        assert!(backup.used_qr_backup);
        assert!(backup.qr_confirmed);

        let err_px = (recovered.x - truth_px.0).hypot(recovered.y - truth_px.1);
        assert!(
            err_px < 12.0,
            "QR backup projection error {err_px:.2}px too large (got {recovered:?}, expected {truth_px:?})"
        );
    }

    #[test]
    fn laser_spot_detected_on_target_frame() {
        let target_rgb = load_target_image("").expect("embedded target.png should load");
        let pose = WallTargetPose {
            x_m: 0.0,
            y_m: -0.25,
            wall_distance_m: 2.0,
            card_size_m: 1.0,
            wall_yaw_rad: 0.1,
            wall_pitch_rad: 0.1,
            camera_roll_rad: 0.0,
        };
        let (mut frame, _) =
            render_planar_wall_frame(&target_rgb, 1280, 720, 100.0, &pose, (253.0, 250.0));
        draw_filled_circle_mut(&mut frame, (612, 298), 4, Rgb([255, 0, 0]));

        let laser = detect_laser_spot(&frame).expect("red laser spot should be detected");
        assert!((laser.x - 612.0).hypot(laser.y - 298.0) < 1.5);
    }
}
