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
use imageproc::rect::Rect;
use imageproc::region_labelling::{Connectivity, connected_components};
use nalgebra::{Matrix3, Point2, SMatrix, SVector, Vector3};
use rayon::prelude::*;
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
    if points.len() < 16 {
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
    if scale < 3.5 || scale > max_allowed_radius {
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
    if semi_minor < 3.0 || semi_major > max_allowed_radius || (semi_minor / semi_major) < 0.25 {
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

#[inline]
const fn is_laser_red(red: u8, green: u8, blue: u8) -> bool {
    red >= 180 && red.saturating_sub(green) >= 80 && red.saturating_sub(blue) >= 80
}

#[inline]
const fn bt601_luma(red: u8, green: u8, blue: u8) -> u8 {
    ((77 * (red as u32) + 150 * (green as u32) + 29 * (blue as u32) + 128) >> 8) as u8
}

#[derive(Debug, Clone)]
struct RedLaserScan {
    coords: Vec<(u32, u32)>,
    min_x: u32,
    min_y: u32,
    max_x: u32,
    max_y: u32,
}

impl RedLaserScan {
    const fn empty() -> Self {
        Self {
            coords: Vec::new(),
            min_x: u32::MAX,
            min_y: u32::MAX,
            max_x: 0,
            max_y: 0,
        }
    }

    #[inline]
    fn push(&mut self, px: u32, py: u32) {
        self.coords.push((px, py));
        self.min_x = self.min_x.min(px);
        self.min_y = self.min_y.min(py);
        self.max_x = self.max_x.max(px);
        self.max_y = self.max_y.max(py);
    }

    fn merge(mut self, mut other: Self) -> Self {
        if other.coords.is_empty() {
            return self;
        }
        if self.coords.is_empty() {
            return other;
        }
        self.coords.append(&mut other.coords);
        self.min_x = self.min_x.min(other.min_x);
        self.min_y = self.min_y.min(other.min_y);
        self.max_x = self.max_x.max(other.max_x);
        self.max_y = self.max_y.max(other.max_y);
        self
    }
}

struct PreprocessedFrame {
    gray_full: GrayImage,
    cleaned_half: Option<GrayImage>,
    red_scan: RedLaserScan,
}

/// Fused single-pass parallel RGB preprocessor:
/// - Converts RGB to full-resolution BT.601 grayscale (`gray_full`) for crisp QR fiducial crops
/// - Detects red laser pixels (`red_scan`) in the same memory sweep
/// - Simultaneously builds a `2x2` box-averaged, red-masked half-scale image (`cleaned_half`)
///   for L2-cache-resident bullseye contour detection on frames `>= 960x540`
#[allow(clippy::indexing_slicing, clippy::too_many_lines)]
fn preprocess_rgb_frame(rgb: &RgbImage, timings: &mut CvStageTimingsMs) -> PreprocessedFrame {
    let t_start = Instant::now();
    let (width, height) = rgb.dimensions();
    let wu = width as usize;
    let hu = height as usize;
    if wu == 0 || hu == 0 {
        return PreprocessedFrame {
            gray_full: GrayImage::new(0, 0),
            cleaned_half: None,
            red_scan: RedLaserScan::empty(),
        };
    }

    let rgb_raw = rgb.as_raw();
    let mut gray_raw = vec![0_u8; wu * hu];
    let use_half = width >= 960 && height >= 540 && width >= 2 && height >= 2;

    let (cleaned_half, mut red_scan) = if use_half {
        let hw = wu / 2;
        let hh = hu / 2;
        let even_h = hh * 2;
        let even_w = hw * 2;
        let mut half_raw = vec![0_u8; hw * hh];

        let scan = gray_raw[..even_h * wu]
            .par_chunks_exact_mut(2 * wu)
            .zip(half_raw.par_chunks_exact_mut(hw))
            .zip(rgb_raw[..even_h * wu * 3].par_chunks_exact(2 * wu * 3))
            .enumerate()
            .fold(
                RedLaserScan::empty,
                |mut acc, (hy, ((gray_pair, half_row), rgb_pair))| {
                    let (g_row0, g_row1) = gray_pair.split_at_mut(wu);
                    let (r_row0, r_row1) = rgb_pair.split_at(wu * 3);
                    let y0 = (2 * hy) as u32;
                    let y1 = y0 + 1;

                    for (hx, half_out) in half_row.iter_mut().enumerate() {
                        let x0 = 2 * hx;
                        let x1 = x0 + 1;
                        let off0 = x0 * 3;
                        let off1 = x1 * 3;

                        let (r00, g00, bl00) = (r_row0[off0], r_row0[off0 + 1], r_row0[off0 + 2]);
                        let (r10, g10, bl10) = (r_row0[off1], r_row0[off1 + 1], r_row0[off1 + 2]);
                        let (r01, g01, bl01) = (r_row1[off0], r_row1[off0 + 1], r_row1[off0 + 2]);
                        let (r11, g11, bl11) = (r_row1[off1], r_row1[off1 + 1], r_row1[off1 + 2]);

                        let lum00 = bt601_luma(r00, g00, bl00);
                        let lum10 = bt601_luma(r10, g10, bl10);
                        let lum01 = bt601_luma(r01, g01, bl01);
                        let lum11 = bt601_luma(r11, g11, bl11);

                        g_row0[x0] = lum00;
                        g_row0[x1] = lum10;
                        g_row1[x0] = lum01;
                        g_row1[x1] = lum11;

                        let c00 = if is_laser_red(r00, g00, bl00) {
                            acc.push(x0 as u32, y0);
                            255_u16
                        } else {
                            u16::from(lum00)
                        };
                        let c10 = if is_laser_red(r10, g10, bl10) {
                            acc.push(x1 as u32, y0);
                            255_u16
                        } else {
                            u16::from(lum10)
                        };
                        let c01 = if is_laser_red(r01, g01, bl01) {
                            acc.push(x0 as u32, y1);
                            255_u16
                        } else {
                            u16::from(lum01)
                        };
                        let c11 = if is_laser_red(r11, g11, bl11) {
                            acc.push(x1 as u32, y1);
                            255_u16
                        } else {
                            u16::from(lum11)
                        };

                        *half_out = ((c00 + c10 + c01 + c11 + 2) >> 2) as u8;
                    }

                    if even_w < wu {
                        let last_x = even_w;
                        let base = last_x * 3;
                        let (ra, ga, ba) = (r_row0[base], r_row0[base + 1], r_row0[base + 2]);
                        g_row0[last_x] = bt601_luma(ra, ga, ba);
                        if is_laser_red(ra, ga, ba) {
                            acc.push(last_x as u32, y0);
                        }
                        let (rb, gb, bb) = (r_row1[base], r_row1[base + 1], r_row1[base + 2]);
                        g_row1[last_x] = bt601_luma(rb, gb, bb);
                        if is_laser_red(rb, gb, bb) {
                            acc.push(last_x as u32, y1);
                        }
                    }

                    acc
                },
            )
            .reduce(RedLaserScan::empty, RedLaserScan::merge);

        let half_img = GrayImage::from_raw(hw as u32, hh as u32, half_raw).unwrap_or_default();
        (Some(half_img), scan)
    } else {
        let scan = gray_raw
            .par_chunks_exact_mut(wu)
            .zip(rgb_raw.par_chunks_exact(wu * 3))
            .enumerate()
            .fold(RedLaserScan::empty, |mut acc, (py, (g_row, r_row))| {
                let y_u32 = py as u32;
                let (rgb_triples, _) = r_row.as_chunks::<3>();
                for (px, (dst, &[r, g, b])) in g_row.iter_mut().zip(rgb_triples).enumerate() {
                    *dst = bt601_luma(r, g, b);
                    if is_laser_red(r, g, b) {
                        acc.push(px as u32, y_u32);
                    }
                }
                acc
            })
            .reduce(RedLaserScan::empty, RedLaserScan::merge);

        (None, scan)
    };

    // Handle trailing row on odd-height HD frames if `use_half` was taken
    if use_half && !hu.is_multiple_of(2) {
        let last_y = hu - 1;
        let g_row = &mut gray_raw[last_y * wu..(last_y + 1) * wu];
        let r_row = &rgb_raw[last_y * wu * 3..(last_y + 1) * wu * 3];
        let (rgb_triples, _) = r_row.as_chunks::<3>();
        for (px, (dst, &[r, g, b])) in g_row.iter_mut().zip(rgb_triples).enumerate() {
            *dst = bt601_luma(r, g, b);
            if is_laser_red(r, g, b) {
                red_scan.push(px as u32, last_y as u32);
            }
        }
    }

    timings.grayscale = elapsed_ms(t_start);

    PreprocessedFrame {
        gray_full: GrayImage::from_raw(width, height, gray_raw).unwrap_or_default(),
        cleaned_half,
        red_scan,
    }
}

/// Builds a full-resolution red-masked grayscale image from `gray_full` and `red_coords`
/// (only invoked for `< 960x540` frames or when half-scale bullseye detection falls back).
fn build_full_res_cleaned_gray(
    gray_full: &GrayImage,
    red_coords: &[(u32, u32)],
    clean_gray_ms: &mut f64,
) -> GrayImage {
    let t_clean = Instant::now();
    let mut cleaned = gray_full.clone();
    for &(rx, ry) in red_coords {
        cleaned.put_pixel(rx, ry, Luma([255_u8]));
    }
    *clean_gray_ms += elapsed_ms(t_clean);
    cleaned
}

/// Builds a binary dark-stroke foreground mask using a flat `u32` integral image and parallel
/// row-slice local adaptive thresholding (zero `u64` L2-thrashing or `get_pixel` bounds checks).
#[allow(clippy::indexing_slicing)]
fn build_dark_stroke_mask_u32(
    cleaned_gray: &GrayImage,
    integral_ms: &mut f64,
    adaptive_thresh_ms: &mut f64,
) -> GrayImage {
    let (width, height) = cleaned_gray.dimensions();
    let wu = width as usize;
    let hu = height as usize;
    if wu == 0 || hu == 0 {
        return GrayImage::new(0, 0);
    }

    let t_int = Instant::now();
    let gray_bytes = cleaned_gray.as_raw();
    let stride = wu + 1;
    let mut integral = vec![0_u32; stride * (hu + 1)];

    for py in 0..hu {
        let (head, tail) = integral.split_at_mut((py + 1) * stride);
        let prev_row = &head[py * stride..(py + 1) * stride];
        let curr_row = &mut tail[..stride];
        let src_row = &gray_bytes[py * wu..(py + 1) * wu];
        let mut row_sum = 0_u32;
        for px in 0..wu {
            row_sum = row_sum.wrapping_add(u32::from(src_row[px]));
            curr_row[px + 1] = prev_row[px + 1].wrapping_add(row_sum);
        }
    }
    *integral_ms += elapsed_ms(t_int);

    let t_thr = Instant::now();
    let radius = ((width.min(height) / 28).max(6)) as usize;
    let contrast_margin = 20_u32;
    let mut mask_raw = vec![0_u8; wu * hu];

    mask_raw
        .par_chunks_exact_mut(wu)
        .enumerate()
        .for_each(|(py, dst_row)| {
            let top = py.saturating_sub(radius);
            let bottom = (py + radius).min(hu - 1);
            let h_span = (bottom - top + 1) as u32;
            let row_top = &integral[top * stride..(top + 1) * stride];
            let row_bot = &integral[(bottom + 1) * stride..(bottom + 2) * stride];
            let src_row = &gray_bytes[py * wu..(py + 1) * wu];

            if wu > 2 * radius + 2 {
                let left_end = radius;
                let right_start = wu - radius;

                for px in 0..left_end {
                    let r1 = px + radius + 1;
                    let count = h_span * (r1 as u32);
                    let sum = row_bot[r1]
                        .wrapping_add(row_top[0])
                        .wrapping_sub(row_bot[0])
                        .wrapping_sub(row_top[r1]);
                    if (u32::from(src_row[px]) + contrast_margin) * count < sum {
                        dst_row[px] = 255_u8;
                    }
                }

                let full_w = (2 * radius + 1) as u32;
                let interior_count = h_span * full_w;
                for px in left_end..right_start {
                    let left = px - radius;
                    let r1 = px + radius + 1;
                    let sum = row_bot[r1]
                        .wrapping_add(row_top[left])
                        .wrapping_sub(row_bot[left])
                        .wrapping_sub(row_top[r1]);
                    if (u32::from(src_row[px]) + contrast_margin) * interior_count < sum {
                        dst_row[px] = 255_u8;
                    }
                }

                for px in right_start..wu {
                    let left = px - radius;
                    let count = h_span * ((wu - left) as u32);
                    let sum = row_bot[wu]
                        .wrapping_add(row_top[left])
                        .wrapping_sub(row_bot[left])
                        .wrapping_sub(row_top[wu]);
                    if (u32::from(src_row[px]) + contrast_margin) * count < sum {
                        dst_row[px] = 255_u8;
                    }
                }
            } else {
                for px in 0..wu {
                    let left = px.saturating_sub(radius);
                    let r1 = (px + radius).min(wu - 1) + 1;
                    let count = h_span * ((r1 - left) as u32);
                    let sum = row_bot[r1]
                        .wrapping_add(row_top[left])
                        .wrapping_sub(row_bot[left])
                        .wrapping_sub(row_top[r1]);
                    if (u32::from(src_row[px]) + contrast_margin) * count < sum {
                        dst_row[px] = 255_u8;
                    }
                }
            }
        });
    *adaptive_thresh_ms += elapsed_ms(t_thr);

    GrayImage::from_raw(width, height, mask_raw).unwrap_or_default()
}

#[derive(Default)]
struct BullseyeBranchTimings {
    clean_gray: f64,
    integral: f64,
    adaptive_thresh: f64,
    contours: f64,
    fit_ellipses: f64,
    cluster: f64,
    laser_cc: f64,
}

/// Extracts and clusters concentric ellipses from a single-scale `cleaned_gray` image, scaling
/// detected ellipses into full-frame pixel coordinates (`coord_scale = 2.0, coord_bias = 0.5` for half-scale).
fn detect_bullseye_at_scale(
    cleaned_gray: &GrayImage,
    coord_scale: f64,
    coord_bias: f64,
    bt: &mut BullseyeBranchTimings,
) -> Option<(Point2<f32>, Vec<FittedEllipse>)> {
    let (w, h) = cleaned_gray.dimensions();
    if w == 0 || h == 0 {
        return None;
    }

    let mask = build_dark_stroke_mask_u32(cleaned_gray, &mut bt.integral, &mut bt.adaptive_thresh);

    let t_contours = Instant::now();
    let contours = find_contours::<i32>(&mask);
    bt.contours += elapsed_ms(t_contours);

    let t_fit = Instant::now();
    let mut ellipses: Vec<FittedEllipse> = Vec::new();
    for contour in &contours {
        if matches!(contour.border_type, BorderType::Outer | BorderType::Hole)
            && let Some(mut el) = fit_contour_ellipse(&contour.points, w, h)
        {
            el.center_x = el.center_x.mul_add(coord_scale, coord_bias);
            el.center_y = el.center_y.mul_add(coord_scale, coord_bias);
            el.semi_major *= coord_scale;
            el.semi_minor *= coord_scale;
            ellipses.push(el);
        }
    }
    bt.fit_ellipses += elapsed_ms(t_fit);

    let t_cluster = Instant::now();
    if ellipses.len() < 2 {
        bt.cluster += elapsed_ms(t_cluster);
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
    bt.cluster += elapsed_ms(t_cluster);

    best_cluster.map(|(_, pt, rings)| (pt, rings))
}

/// Primary target detector: tries L2-resident half-scale (`640x360`) contour detection first on HD
/// frames and transparently falls back to full resolution if `< 2` concentric rings are found.
fn detect_bullseye_concentric_from_prep(
    prep: &PreprocessedFrame,
    bt: &mut BullseyeBranchTimings,
) -> Option<(Point2<f32>, Vec<FittedEllipse>)> {
    if let Some(ref half) = prep.cleaned_half
        && let Some(found) = detect_bullseye_at_scale(half, 2.0, 0.5, bt)
    {
        return Some(found);
    }

    let cleaned_full =
        build_full_res_cleaned_gray(&prep.gray_full, &prep.red_scan.coords, &mut bt.clean_gray);
    detect_bullseye_at_scale(&cleaned_full, 1.0, 0.0, bt)
}

/// Fast integer pixel-centered `2x` bilinear grayscale upscaler (`(9, 3, 3, 1) >> 4`),
/// matching `FilterType::Triangle` isotropically without floating-point resampling overhead.
#[allow(clippy::indexing_slicing)]
fn upscale_gray_2x_bilinear(src: &GrayImage) -> GrayImage {
    let (w, h) = src.dimensions();
    let wu = w as usize;
    let hu = h as usize;
    if wu == 0 || hu == 0 {
        return GrayImage::new(0, 0);
    }
    let dw = wu * 2;
    let dh = hu * 2;
    let src_raw = src.as_raw();
    let mut dst_raw = vec![0_u8; dw * dh];

    let fill_row_pair = |py: usize, out_pair: &mut [u8]| {
        let ym = py.saturating_sub(1);
        let yp = (py + 1).min(hu - 1);
        let r_prev = &src_raw[ym * wu..(ym + 1) * wu];
        let r_curr = &src_raw[py * wu..(py + 1) * wu];
        let r_next = &src_raw[yp * wu..(yp + 1) * wu];
        let (out_top, out_bot) = out_pair.split_at_mut(dw);

        for px in 0..wu {
            let xm = px.saturating_sub(1);
            let xp = (px + 1).min(wu - 1);

            let c_m = u16::from(r_curr[xm]);
            let c_0 = u16::from(r_curr[px]);
            let c_p = u16::from(r_curr[xp]);

            let t_m = 3 * c_m + u16::from(r_prev[xm]);
            let t_0 = 3 * c_0 + u16::from(r_prev[px]);
            let t_p = 3 * c_p + u16::from(r_prev[xp]);

            let b_m = 3 * c_m + u16::from(r_next[xm]);
            let b_0 = 3 * c_0 + u16::from(r_next[px]);
            let b_p = 3 * c_p + u16::from(r_next[xp]);

            out_top[2 * px] = ((3 * t_0 + t_m + 8) >> 4) as u8;
            out_top[2 * px + 1] = ((3 * t_0 + t_p + 8) >> 4) as u8;
            out_bot[2 * px] = ((3 * b_0 + b_m + 8) >> 4) as u8;
            out_bot[2 * px + 1] = ((3 * b_0 + b_p + 8) >> 4) as u8;
        }
    };

    if wu * hu >= 160_000 {
        dst_raw
            .par_chunks_exact_mut(2 * dw)
            .enumerate()
            .for_each(|(py, out_pair)| fill_row_pair(py, out_pair));
    } else {
        for (py, out_pair) in dst_raw.chunks_exact_mut(2 * dw).enumerate() {
            fill_row_pair(py, out_pair);
        }
    }

    GrayImage::from_raw((dw as u32).max(1), (dh as u32).max(1), dst_raw).unwrap_or_default()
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

#[derive(Debug, Clone, Copy)]
struct TrackedQrBox {
    center: Point2<f32>,
    size_px: f32,
}

impl TrackedQrBox {
    fn from_detection(qr: &QrFiducialDetection) -> Self {
        let [c0, c1, _, c3] = qr.corners;
        let top_w = (c1.0 - c0.0).hypot(c1.1 - c0.1);
        let left_h = (c3.0 - c0.0).hypot(c3.1 - c0.1);
        Self {
            center: qr.qr_center,
            size_px: top_w.max(left_h).max(16.0),
        }
    }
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

/// Scale-aware QR crop detector: when expected QR pixel width `< 95 px`, runs `2x` integer
/// bilinear upscale **first** — both skipping doomed `1x` scans at 2m range and giving `0.5 px`
/// corner precision (vs `1.0 px` integer quantization in `rqrr::Grid::bounds`) for planar homography.
fn detect_qr_in_crop_scale_aware(
    gray: &GrayImage,
    x0: u32,
    y0: u32,
    crop_w: u32,
    crop_h: u32,
    est_qr_size_px: f32,
) -> (Option<QrFiducialDetection>, f64, f64) {
    if crop_w < 24 || crop_h < 24 {
        return (None, 0.0, 0.0);
    }

    let ox = f64::from(x0);
    let oy = f64::from(y0);
    let sub = image::imageops::crop_imm(gray, x0, y0, crop_w, crop_h).to_image();

    if est_qr_size_px >= 95.0 {
        let t1 = Instant::now();
        let found_1x = detect_qr_with_transform(sub.clone(), ox, oy, 1.0);
        let ms_1x = elapsed_ms(t1);
        if found_1x.is_some() {
            return (found_1x, ms_1x, 0.0);
        }

        let t2 = Instant::now();
        let upscaled = upscale_gray_2x_bilinear(&sub);
        let found_2x = detect_qr_with_transform(upscaled, ox - 0.25, oy - 0.25, 0.5);
        let ms_2x = elapsed_ms(t2);
        (found_2x, ms_1x, ms_2x)
    } else {
        let t2 = Instant::now();
        let upscaled = upscale_gray_2x_bilinear(&sub);
        let found_2x = detect_qr_with_transform(upscaled, ox - 0.25, oy - 0.25, 0.5);
        let ms_2x = elapsed_ms(t2);
        if found_2x.is_some() {
            return (found_2x, 0.0, ms_2x);
        }

        let t1 = Instant::now();
        let found_1x = detect_qr_with_transform(sub, ox, oy, 1.0);
        let ms_1x = elapsed_ms(t1);
        (found_1x, ms_1x, ms_2x)
    }
}

/// Searches a compact tracking window centered on the previous frame's QR code concurrently
/// with bullseye contour extraction.
fn detect_qr_tracked_roi(
    gray: &GrayImage,
    tracked: TrackedQrBox,
) -> (Option<QrFiducialDetection>, f64, f64) {
    let (w, h) = gray.dimensions();
    let half_span = (tracked.size_px * 1.85).clamp(85.0, 190.0);
    let x0 = (tracked.center.x - half_span).floor().max(0.0) as u32;
    let y0 = (tracked.center.y - half_span).floor().max(0.0) as u32;
    let x1 = ((tracked.center.x + half_span).ceil().max(0.0) as u32).min(w);
    let y1 = ((tracked.center.y + half_span).ceil().max(0.0) as u32).min(h);
    let crop_w = x1.saturating_sub(x0);
    let crop_h = y1.saturating_sub(y0);

    detect_qr_in_crop_scale_aware(gray, x0, y0, crop_w, crop_h, tracked.size_px)
}

/// Fallback QR fiducial search when no prior tracked QR box was available (or after a large slew):
/// tries a tight upper-right ROI relative to `bullseye_hint`, then full-frame `1x` (and throttled `2x`).
fn detect_qr_fallback_timed(
    gray: &GrayImage,
    bullseye_hint: Option<(Point2<f32>, f64)>,
    blind_miss_streak: u32,
    timings: &mut CvStageTimingsMs,
) -> Option<QrFiducialDetection> {
    let (w, h) = gray.dimensions();

    if let Some((hint, outer_radius)) = bullseye_hint {
        let r = outer_radius.clamp(40.0, 260.0);
        let x0 = (f64::from(hint.x) - 0.20 * r).floor().max(0.0) as u32;
        let y0 = (f64::from(hint.y) - 2.45 * r).floor().max(0.0) as u32;
        let x1 = ((f64::from(hint.x) + 2.45 * r).ceil().max(0.0) as u32).min(w);
        let y1 = ((f64::from(hint.y) + 0.20 * r).ceil().max(0.0) as u32).min(h);
        let crop_w = x1.saturating_sub(x0);
        let crop_h = y1.saturating_sub(y0);
        let est_qr_size = (r * 0.55) as f32;

        let (found_roi, ms_1x, ms_2x) =
            detect_qr_in_crop_scale_aware(gray, x0, y0, crop_w, crop_h, est_qr_size);
        timings.qr_roi_1x += ms_1x;
        timings.qr_roi_2x += ms_2x;
        if found_roi.is_some() {
            return found_roi;
        }
    }

    let t_full1 = Instant::now();
    let found_full1 = detect_qr_with_transform(gray.clone(), 0.0, 0.0, 1.0);
    timings.qr_full_1x += elapsed_ms(t_full1);
    if found_full1.is_some() {
        return found_full1;
    }

    let allow_blind_2x = blind_miss_streak == 0 || blind_miss_streak.is_multiple_of(15);
    if bullseye_hint.is_none() && allow_blind_2x && w <= 1600 && h <= 1200 {
        let t_full2 = Instant::now();
        let upscaled = upscale_gray_2x_bilinear(gray);
        let found_full2 = detect_qr_with_transform(upscaled, -0.25, -0.25, 0.5);
        timings.qr_full_2x += elapsed_ms(t_full2);
        if found_full2.is_some() {
            return found_full2;
        }
    }

    None
}

/// Combined target detection state holding online-refined QR-to-bullseye local offset
/// and temporal QR ROI tracking state.
pub struct TargetDetector {
    qr_local_bullseye: (f64, f64),
    has_calibrated_offset: bool,
    last_qr_box: Option<TrackedQrBox>,
    blind_miss_streak: u32,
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
            last_qr_box: None,
            blind_miss_streak: 0,
        }
    }

    /// Runs primary concentric bullseye detection and supplementary/backup QR fiducial detection.
    pub fn detect(&mut self, rgb: &RgbImage) -> TargetDetectionResult {
        let mut dummy = CvStageTimingsMs::default();
        self.detect_timed(rgb, &mut dummy)
    }

    pub fn detect_timed(
        &mut self,
        rgb: &RgbImage,
        timings: &mut CvStageTimingsMs,
    ) -> TargetDetectionResult {
        self.detect_frame_timed(rgb, timings).0
    }

    /// Runs the complete single-frame CV pipeline (bullseye, QR fiducial confirmation/backup, and
    /// red laser spot centroid) sharing a single fused parallel RGB pass and concurrent `rayon::join`
    /// branches across CPU cores.
    #[allow(clippy::too_many_lines)]
    pub fn detect_frame_timed(
        &mut self,
        rgb: &RgbImage,
        timings: &mut CvStageTimingsMs,
    ) -> (TargetDetectionResult, Option<Point2<f32>>) {
        let (w, h) = rgb.dimensions();
        let prep = preprocess_rgb_frame(rgb, timings);
        let tracked_hint = self.last_qr_box;

        let ((bullseye_match, laser_pt, bt), (tracked_qr_opt, roi1_ms, roi2_ms)) = rayon::join(
            || {
                let mut branch_t = BullseyeBranchTimings::default();
                let bullseye = detect_bullseye_concentric_from_prep(&prep, &mut branch_t);
                let laser = laser_centroid_from_scan(&prep.red_scan, &mut branch_t.laser_cc);
                (bullseye, laser, branch_t)
            },
            || {
                tracked_hint.map_or((None, 0.0, 0.0), |tracked| {
                    detect_qr_tracked_roi(&prep.gray_full, tracked)
                })
            },
        );

        timings.clean_gray = bt.clean_gray;
        timings.integral = bt.integral;
        timings.adaptive_thresh = bt.adaptive_thresh;
        timings.contours = bt.contours;
        timings.fit_ellipses = bt.fit_ellipses;
        timings.cluster = bt.cluster;
        timings.laser_cc = bt.laser_cc;
        timings.qr_roi_1x = roi1_ms;
        timings.qr_roi_2x = roi2_ms;

        let qr_opt = if tracked_qr_opt.is_some() {
            tracked_qr_opt
        } else {
            let qr_hint = bullseye_match.as_ref().map(|(center, rings)| {
                let max_r = rings.iter().map(|r| r.semi_major).fold(60.0_f64, f64::max);
                (*center, max_r)
            });
            detect_qr_fallback_timed(&prep.gray_full, qr_hint, self.blind_miss_streak, timings)
        };

        if let Some(ref qr) = qr_opt {
            self.last_qr_box = Some(TrackedQrBox::from_detection(qr));
            self.blind_miss_streak = 0;
        } else {
            self.last_qr_box = None;
            if bullseye_match.is_none() {
                self.blind_miss_streak = self.blind_miss_streak.saturating_add(1);
            } else {
                self.blind_miss_streak = 0;
            }
        }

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
        (result, laser_pt)
    }
}

fn laser_centroid_from_scan(scan: &RedLaserScan, laser_cc_ms: &mut f64) -> Option<Point2<f32>> {
    if scan.coords.len() < 2 {
        return None;
    }

    let t_cc = Instant::now();
    let roi_w = scan.max_x - scan.min_x + 1;
    let roi_h = scan.max_y - scan.min_y + 1;
    let mut mask = GrayImage::new(roi_w, roi_h);
    for &(rx, ry) in &scan.coords {
        mask.put_pixel(rx - scan.min_x, ry - scan.min_y, Luma([255_u8]));
    }

    let labels = connected_components(&mask, Connectivity::Eight, Luma([0_u8]));
    let mut sums: HashMap<u32, (f64, f64, u64)> = HashMap::new();

    for (lx, ly, lbl) in labels.enumerate_pixels() {
        let id = lbl.0[0];
        if id == 0 {
            continue;
        }
        let entry = sums.entry(id).or_insert((0.0, 0.0, 0));
        entry.0 += f64::from(lx + scan.min_x);
        entry.1 += f64::from(ly + scan.min_y);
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
    *laser_cc_ms += elapsed_ms(t_cc);
    res
}

#[must_use]
pub fn detect_laser_spot(rgb: &RgbImage) -> Option<Point2<f32>> {
    let (width, height) = rgb.dimensions();
    if width == 0 || height == 0 {
        return None;
    }

    let mut scan = RedLaserScan::empty();
    for (px_x, px_y, px) in rgb.enumerate_pixels() {
        let [red, green, blue] = px.0;
        if is_laser_red(red, green, blue) {
            scan.push(px_x, px_y);
        }
    }

    let mut cc_ms = 0.0;
    laser_centroid_from_scan(&scan, &mut cc_ms)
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
                    let (det, laser_pt) = detector.detect_frame_timed(rgb, &mut timings);
                    let laser = laser_pt.map(to_protocol_point);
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

    #[test]
    fn half_scale_bullseye_matches_full_scale_and_tracks_qr_roi_across_frames() {
        let mut target_rgb = load_target_image("").expect("embedded target.png should load");
        ensure_decodable_mock_fiducial_qr(&mut target_rgb);

        let mut detector = TargetDetector::new();
        let unwarped = detector.detect(&target_rgb);
        let unwarped_center = unwarped.target.expect("unwarped bullseye");

        let mut prev_x = -0.30_f64;
        for step in 0..4 {
            let pose = WallTargetPose {
                x_m: prev_x,
                y_m: -0.22,
                wall_distance_m: 2.0,
                card_size_m: 0.95,
                wall_yaw_rad: 0.18,
                wall_pitch_rad: 0.16,
                camera_roll_rad: 0.04,
            };
            prev_x += 0.08;

            let (mut frame, truth_px) = render_planar_wall_frame(
                &target_rgb,
                1280,
                720,
                100.0,
                &pose,
                (f64::from(unwarped_center.x), f64::from(unwarped_center.y)),
            );
            draw_filled_circle_mut(&mut frame, (600 + step * 10, 310), 4, Rgb([255, 0, 0]));

            let mut timings = super::CvStageTimingsMs::default();
            let (det, laser) = detector.detect_frame_timed(&frame, &mut timings);
            let center = det
                .target
                .expect("half-scale bullseye should detect target");
            assert!(
                det.qr_confirmed,
                "QR confirmation should stay locked on step {step}"
            );
            assert!(
                laser.is_some(),
                "fused laser scan should detect spot on step {step}"
            );

            let full_bt_img = super::build_full_res_cleaned_gray(
                &image::imageops::grayscale(&frame),
                &[],
                &mut 0.0,
            );
            let mut bt_dummy = super::BullseyeBranchTimings::default();
            let (full_center, _) =
                super::detect_bullseye_at_scale(&full_bt_img, 1.0, 0.0, &mut bt_dummy)
                    .expect("full-scale bullseye reference");
            let scale_diff = (center.x - full_center.x).hypot(center.y - full_center.y);
            assert!(
                scale_diff < 1.0,
                "half-scale center {center:?} diverged from full-scale {full_center:?} by {scale_diff:.3}px"
            );
            let truth_err = (center.x - truth_px.0).hypot(center.y - truth_px.1);
            assert!(truth_err < 5.0);
        }
    }
}
