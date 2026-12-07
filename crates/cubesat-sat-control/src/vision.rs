//! Pure-Rust computer vision pipeline for concentric bullseye target detection,
//! fiducial QR confirmation/backup under planar wall distortion, and red laser spot tracking.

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
use imageproc::drawing::{draw_cross_mut, draw_filled_circle_mut, draw_hollow_circle_mut};
use imageproc::integral_image::{integral_image, sum_image_pixels};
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
const DEFAULT_QR_LOCAL_BULLSEYE: (f64, f64) = (-2.69, 2.66);

fn to_protocol_point(pt: Point2<f32>) -> Point {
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
struct FittedEllipse {
    center_x: f64,
    center_y: f64,
    semi_major: f64,
    semi_minor: f64,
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
    // Square contours have rms_radial_err >= ~0.085; true planar ellipses stay well below 0.065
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

    Some(FittedEllipse {
        center_x,
        center_y,
        semi_major,
        semi_minor,
    })
}

/// Builds a binary dark-stroke foreground mask using an integral-image local adaptive threshold,
/// masking out strong red laser pixels so the laser dot cannot perturb ring contours.
fn build_dark_stroke_mask(rgb: &RgbImage, gray: &GrayImage) -> GrayImage {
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

    let integral = integral_image::<_, u64>(&cleaned_gray);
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

    mask
}

/// Primary target detector: finds concentric planar-distorted bullseye rings and computes their
/// shared center, weighting smaller inner rings more heavily to minimize projective center shift.
#[must_use]
pub fn detect_bullseye_concentric(rgb: &RgbImage, gray: &GrayImage) -> Option<Point2<f32>> {
    let (w, h) = rgb.dimensions();
    if w == 0 || h == 0 {
        return None;
    }

    let mask = build_dark_stroke_mask(rgb, gray);
    let contours = find_contours::<i32>(&mask);

    let mut ellipses: Vec<FittedEllipse> = Vec::new();
    for contour in &contours {
        if matches!(contour.border_type, BorderType::Outer | BorderType::Hole)
            && let Some(el) = fit_contour_ellipse(&contour.points, w, h)
        {
            ellipses.push(el);
        }
    }

    if ellipses.len() < 2 {
        return None;
    }

    let mut best_cluster: Option<(usize, Point2<f32>)> = None;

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

        // Require at least two distinct concentric rings (not merely inner+outer edge of 1 thin line)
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
        if best_cluster.is_none_or(|(best_score, _)| score > best_score) {
            best_cluster = Some((score, center));
        }
    }

    best_cluster.map(|(_, pt)| pt)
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
    let corners = [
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
    let homography = solve_unit_square_homography(corners)?;
    let (cx, cy) = apply_homography(&homography, 0.5, 0.5)?;
    let payload = first_grid.decode().ok().map(|(_, text)| text);

    Some(QrFiducialDetection {
        homography,
        qr_center: Point2::new(cx as f32, cy as f32),
        payload,
    })
}

/// Detects the top-right fiducial QR code and solves its 2D planar wall homography.
///
/// Falls back to a 2x upscaled ROI (or full-frame 2x upscale when the bullseye is occluded on
/// `<= 1600px` frames) so distant ~3 px/module QR codes at 2m range remain detectable.
#[must_use]
pub fn detect_qr_fiducial(
    gray: &GrayImage,
    bullseye_hint: Option<Point2<f32>>,
) -> Option<QrFiducialDetection> {
    if let Some(found) = detect_qr_with_transform(gray.clone(), 0.0, 0.0, 1.0) {
        return Some(found);
    }

    let (w, h) = gray.dimensions();
    if let Some(hint) = bullseye_hint {
        // Fiducial QR sits in the upper-right vicinity of the bullseye; search a compact ROI
        let roi_w: u32 = (w / 4).clamp(180, 320);
        let roi_h: u32 = (h / 3).clamp(180, 320);
        let cx = (hint.x.round() as i64).clamp(0, i64::from(w));
        let cy = (hint.y.round() as i64).clamp(0, i64::from(h));
        let x0 = (cx - i64::from(roi_w / 5)).clamp(0, i64::from(w)) as u32;
        let y0 = (cy - i64::from((roi_h * 4) / 5)).clamp(0, i64::from(h)) as u32;
        let crop_w = roi_w.min(w.saturating_sub(x0));
        let crop_h = roi_h.min(h.saturating_sub(y0));
        if crop_w >= 32 && crop_h >= 32 {
            let sub = image::imageops::crop_imm(gray, x0, y0, crop_w, crop_h).to_image();
            let upscaled = image::imageops::resize(
                &sub,
                crop_w * 2,
                crop_h * 2,
                image::imageops::FilterType::Triangle,
            );
            if let Some(found) =
                detect_qr_with_transform(upscaled, f64::from(x0), f64::from(y0), 0.5)
            {
                return Some(found);
            }
        }
    } else if w <= 1600 && h <= 1200 {
        let upscaled =
            image::imageops::resize(gray, w * 2, h * 2, image::imageops::FilterType::Triangle);
        if let Some(found) = detect_qr_with_transform(upscaled, 0.0, 0.0, 0.5) {
            return Some(found);
        }
    }

    None
}

/// Combined target detection state holding online-refined QR-to-bullseye local offset.
pub struct TargetDetector {
    qr_local_bullseye: (f64, f64),
    has_calibrated_offset: bool,
    frame_tick: u64,
    cached_qr_confirmed: bool,
    cached_qr_center: Option<Point2<f32>>,
}

impl Default for TargetDetector {
    fn default() -> Self {
        Self::new()
    }
}

#[derive(Debug, Clone, Copy)]
pub struct TargetDetectionResult {
    pub target: Option<Point2<f32>>,
    pub qr_center: Option<Point2<f32>>,
    pub qr_confirmed: bool,
    pub used_qr_backup: bool,
}

impl TargetDetector {
    #[must_use]
    pub const fn new() -> Self {
        Self {
            qr_local_bullseye: DEFAULT_QR_LOCAL_BULLSEYE,
            has_calibrated_offset: false,
            frame_tick: 0,
            cached_qr_confirmed: false,
            cached_qr_center: None,
        }
    }

    /// Runs primary concentric bullseye detection and supplementary/backup QR fiducial detection.
    pub fn detect(&mut self, rgb: &RgbImage) -> TargetDetectionResult {
        self.frame_tick = self.frame_tick.wrapping_add(1);
        let gray: GrayImage = image::imageops::grayscale(rgb);
        let bullseye_opt = detect_bullseye_concentric(rgb, &gray);

        // Always run QR detection immediately if bullseye is missing (occlusion backup) or on
        // initial frames; when bullseye is locked, verify QR periodically every 5 frames (~6 Hz)
        // to keep frame latency well under 33ms.
        let should_run_qr =
            bullseye_opt.is_none() || self.frame_tick <= 2 || self.frame_tick.is_multiple_of(5);
        if !should_run_qr && let Some(bullseye) = bullseye_opt {
            return TargetDetectionResult {
                target: Some(bullseye),
                qr_center: self.cached_qr_center,
                qr_confirmed: self.cached_qr_confirmed,
                used_qr_backup: false,
            };
        }

        let qr_opt = detect_qr_fiducial(&gray, bullseye_opt);
        let qr_center = qr_opt.as_ref().map(|q| q.qr_center);

        if let Some(ref qr) = qr_opt
            && let Some(ref text) = qr.payload
        {
            trace!("Decoded fiducial QR payload: {text}");
        }

        match (bullseye_opt, qr_opt) {
            (Some(bullseye), Some(qr)) => {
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

                self.cached_qr_confirmed = confirmed;
                self.cached_qr_center = qr_center;

                TargetDetectionResult {
                    target: Some(bullseye),
                    qr_center,
                    qr_confirmed: confirmed,
                    used_qr_backup: false,
                }
            }
            (Some(bullseye), None) => {
                self.cached_qr_confirmed = false;
                self.cached_qr_center = None;
                TargetDetectionResult {
                    target: Some(bullseye),
                    qr_center: None,
                    qr_confirmed: false,
                    used_qr_backup: false,
                }
            }
            (None, Some(qr)) => {
                let (w, h) = rgb.dimensions();
                let projected = apply_homography(
                    &qr.homography,
                    self.qr_local_bullseye.0,
                    self.qr_local_bullseye.1,
                )
                .filter(|&(px, py)| {
                    px >= 0.0 && py >= 0.0 && px < f64::from(w) && py < f64::from(h)
                })
                .map(|(px, py)| Point2::new(px as f32, py as f32));

                if projected.is_some() {
                    debug!("Bullseye occluded; using QR homography backup target estimate");
                }

                TargetDetectionResult {
                    target: projected,
                    qr_center,
                    qr_confirmed: projected.is_some(),
                    used_qr_backup: projected.is_some(),
                }
            }
            (None, None) => TargetDetectionResult {
                target: None,
                qr_center: None,
                qr_confirmed: false,
                used_qr_backup: false,
            },
        }
    }
}

#[allow(clippy::many_single_char_names)]
#[must_use]
pub fn detect_laser_spot(rgb: &RgbImage) -> Option<Point2<f32>> {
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

    if red_coords.len() < 2 {
        return None;
    }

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

    sums.into_values()
        .filter(|(_, _, count)| *count >= 2)
        .max_by_key(|(_, _, count)| *count)
        .map(|(sx, sy, count)| {
            let c = count as f32;
            Point2::new((sx as f32) / c, (sy as f32) / c)
        })
}

fn spawn_debug_frame_save(
    debug_arc: Arc<RgbImage>,
    target_pt: Option<Point>,
    qr_pt: Option<Point2<f32>>,
    laser_pt: Option<Point>,
    qr_ok: bool,
    frame_num: u64,
) {
    tokio::task::spawn_blocking(move || {
        let mut debug_img = (*debug_arc).clone();
        if let Some(pt) = target_pt {
            let color = if qr_ok {
                Rgb([0_u8, 255_u8, 0_u8])
            } else {
                Rgb([255_u8, 200_u8, 0_u8])
            };
            draw_filled_circle_mut(&mut debug_img, (pt.x as i32, pt.y as i32), 5, color);
            draw_hollow_circle_mut(&mut debug_img, (pt.x as i32, pt.y as i32), 12, color);
        }
        if let Some(qpt) = qr_pt {
            draw_cross_mut(
                &mut debug_img,
                Rgb([255_u8, 165_u8, 0_u8]),
                qpt.x as i32,
                qpt.y as i32,
            );
        }
        if let Some(lpt) = laser_pt {
            draw_hollow_circle_mut(
                &mut debug_img,
                (lpt.x as i32, lpt.y as i32),
                8,
                Rgb([0_u8, 220_u8, 255_u8]),
            );
        }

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

            let Ok((returned_detector, det_res, raw_laser_point)) =
                tokio::task::spawn_blocking(move || {
                    let rgb = compute_frame.image.as_ref();
                    let det = detector.detect(rgb);
                    let laser = detect_laser_spot(rgb).map(to_protocol_point);
                    (detector, det, laser)
                })
                .await
            else {
                error!("CV blocking task panicked");
                detector = TargetDetector::new();
                continue;
            };
            detector = returned_detector;

            let duration = start_cv.elapsed();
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

            if cfg!(feature = "save_debug_frames") {
                spawn_debug_frame_save(
                    Arc::clone(&frame_wrapper.image),
                    filtered_target_point,
                    det_res.qr_center,
                    raw_laser_point,
                    det_res.qr_confirmed,
                    frame_counter,
                );
            }

            let _ = tx.send(CvOutput {
                target: filtered_target_point,
                laser: raw_laser_point,
                qr_confirmed: det_res.qr_confirmed,
                used_qr_backup: det_res.used_qr_backup,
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
    use image::{Rgb, RgbImage};
    use imageproc::drawing::{draw_filled_circle_mut, draw_filled_rect_mut};
    use imageproc::rect::Rect;

    use super::{TargetDetector, detect_laser_spot};
    use crate::hardware::{WallTargetPose, load_target_image, render_planar_wall_frame};

    /// Stamps a crisp Version-1 (21x21) QR fiducial marker with a 4-module white quiet zone
    /// into the top-right fiducial corner of a cloned target card image for testing `rqrr`
    /// planar homography confirmation and occlusion backup.
    fn stamp_v1_fiducial_qr(card: &mut RgbImage) {
        let mut grid = [[false; 21]; 21];

        let mut place_finder = |ox: usize, oy: usize| {
            for dy in 0..7 {
                for dx in 0..7 {
                    let outer = dx == 0 || dx == 6 || dy == 0 || dy == 6;
                    let inner = (2..=4).contains(&dx) && (2..=4).contains(&dy);
                    grid[oy + dy][ox + dx] = outer || inner;
                }
            }
        };
        place_finder(0, 0);
        place_finder(14, 0);
        place_finder(0, 14);

        // Timing patterns along row 6 and col 6
        for idx in 8..=12 {
            grid[6][idx] = idx % 2 == 0;
            grid[idx][6] = idx % 2 == 0;
        }
        // Dark module + deterministic interior pattern outside finder separators
        grid[13][8] = true;
        for (row, grid_row) in grid.iter_mut().enumerate().take(20).skip(9) {
            for (col, cell) in grid_row.iter_mut().enumerate().take(20).skip(9) {
                *cell = ((row * 5 + col * 3) % 4) == 0;
            }
        }

        // Clear the placeholder rulebook sketch in top-right (376..498, 8..130) and render
        // 21x21 modules at 4px/module (= 84x84 px) with a full >=4-module white quiet zone.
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

    #[test]
    fn bullseye_detected_across_planar_wall_poses() {
        let target_rgb = load_target_image("").expect("embedded target.png should load");
        let mut raw_detector = TargetDetector::new();
        let unwarped = raw_detector.detect(&target_rgb);
        let tex_bullseye = unwarped
            .target
            .expect("bullseye should be detected in unwarped target.png");
        assert!(!unwarped.used_qr_backup);

        // Test horizontal wall positions at 2.0m distance, both above (-0.35m) and below (+0.35m)
        // the camera optical axis, with oblique planar distortion and slight roll.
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

            let err_px = (detected.x - truth_px.0).hypot(detected.y - truth_px.1);
            assert!(
                err_px < 6.0,
                "bullseye center error {err_px:.2}px too large for pose {pose:?} (got {detected:?}, expected {truth_px:?})"
            );
        }
    }

    #[test]
    fn qr_homography_confirms_and_recovers_target_when_bullseye_occluded() {
        let mut target_rgb = load_target_image("").expect("embedded target.png should load");
        stamp_v1_fiducial_qr(&mut target_rgb);

        let mut detector = TargetDetector::new();
        let unwarped = detector.detect(&target_rgb);
        let unwarped_center = unwarped.target.expect("unwarped bullseye");
        assert!(
            unwarped.qr_confirmed,
            "decodable fiducial QR in top-right should confirm bullseye"
        );

        // Project onto an oblique planar wall 2.0m away above the camera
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

        let initial = detector.detect(&frame);
        assert!(initial.target.is_some());
        assert!(initial.qr_confirmed, "initial={initial:?}");
        assert!(!initial.used_qr_backup);

        // Occlude the concentric bullseye rings (simulating an Object of Interest passing over the rings)
        // while keeping the top-right fiducial QR code visible.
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
