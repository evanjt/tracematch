//! # Geographic Utilities
//!
//! Core geographic computation utilities for GPS track analysis.
//!
//! This module provides fundamental geographic operations used throughout the route matching
//! library. All functions are designed to be efficient and accurate for GPS trajectory data.
//!
//! ## Overview
//!
//! | Function | Description |
//! |----------|-------------|
//! | [`haversine_distance`] | Great-circle distance between two GPS points |
//! | [`distance_to_segment`] | Distance from a point to a segment, on a flat projection |
//! | [`compute_bounds`] | Bounding box of a GPS track |
//!
//! ## Example
//!
//! ```rust
//! use tracematch::{GpsPoint, geo_utils};
//!
//! let track = vec![
//!     GpsPoint::new(51.5074, -0.1278),  // London
//!     GpsPoint::new(51.5080, -0.1290),
//!     GpsPoint::new(51.5090, -0.1300),
//! ];
//!
//! // Get bounding box
//! let bounds = geo_utils::compute_bounds(&track);
//! println!("Bounds: {:.4}N to {:.4}N", bounds.min_lat, bounds.max_lat);
//!
//! // Distance between two points
//! let dist = geo_utils::haversine_distance(&track[0], &track[2]);
//! println!("Start to end: {:.0}m", dist);
//! ```
//!
//! ## Algorithm Notes
//!
//! ### Haversine Formula
//!
//! The haversine formula calculates the great-circle distance between two points on a sphere.
//! It's the standard method for GPS distance calculation, accurate to within 0.3% for most
//! practical applications.
//!
//! Reference: [Haversine formula (Wikipedia)](https://en.wikipedia.org/wiki/Haversine_formula)
//!
//! ### Coordinate System
//!
//! All functions expect WGS84 coordinates (latitude/longitude in degrees), which is the
//! standard used by GPS receivers and mapping services.

use crate::{Bounds, GpsPoint, TrackView};
use geo::{Distance, Haversine, Point};

// =============================================================================
// Distance Functions
// =============================================================================

/// Calculate the great-circle distance between two GPS points using the Haversine formula.
///
/// Returns the distance in meters along the Earth's surface (assuming a spherical Earth
/// with radius 6,371 km).
///
/// # Arguments
///
/// * `p1` - First GPS point
/// * `p2` - Second GPS point
///
/// # Returns
///
/// Distance in meters between the two points.
///
/// # Example
///
/// ```rust
/// use tracematch::{GpsPoint, geo_utils};
///
/// let london = GpsPoint::new(51.5074, -0.1278);
/// let paris = GpsPoint::new(48.8566, 2.3522);
///
/// let distance = geo_utils::haversine_distance(&london, &paris);
/// assert!((distance - 343_560.0).abs() < 1000.0); // ~344 km
/// ```
///
/// # Performance
///
/// This function is O(1) and involves trigonometric operations. For comparing distances
/// where exact values aren't needed, consider using squared Euclidean distance on
/// projected coordinates for better performance.
#[inline]
pub fn haversine_distance(p1: &GpsPoint, p2: &GpsPoint) -> f64 {
    let point1 = Point::new(p1.longitude, p1.latitude);
    let point2 = Point::new(p2.longitude, p2.latitude);
    Haversine::distance(point1, point2)
}

/// Metres from `point` to the segment `a`-`b`, on a local flat projection
/// centred on `point`.
///
/// Degrees are scaled at 111 km of latitude, so the result runs about 0.2 %
/// short of [`haversine_distance`] over the same points. The nearest point is
/// clamped to the segment's ends, and a zero-length segment measures to its
/// single vertex.
pub fn distance_to_segment(point: &GpsPoint, a: &GpsPoint, b: &GpsPoint) -> f64 {
    const METRES_PER_DEGREE: f64 = 111_000.0;
    let lng_scale = point.latitude.to_radians().cos() * METRES_PER_DEGREE;
    let to_xy = |p: &GpsPoint| {
        (
            (p.longitude - point.longitude) * lng_scale,
            (p.latitude - point.latitude) * METRES_PER_DEGREE,
        )
    };
    let (ax, ay) = to_xy(a);
    let (bx, by) = to_xy(b);
    let (dx, dy) = (bx - ax, by - ay);
    let len_sq = dx * dx + dy * dy;
    let t = if len_sq > 0.0 {
        (-(ax * dx + ay * dy) / len_sq).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let (cx, cy) = (ax + t * dx, ay + t * dy);
    (cx * cx + cy * cy).sqrt()
}

/// Which of two equally near segments a projection reports.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LineTie {
    /// The first segment along the line.
    Earliest,
    /// The segment giving the least distance along, however late it comes.
    LowestAlong,
}

/// The nearest point of `line` to `at`: its distance from `at` and how far
/// along the line it lies, both in metres. `None` for a line under two points.
///
/// Planar within each segment, which is exact enough over the few hundred
/// metres a segment spans. Nearness is compared in degrees, so equal gaps tie
/// exactly, and `tie` says which of them wins.
pub fn project_onto_line(line: &[GpsPoint], at: &GpsPoint, tie: LineTie) -> Option<(f64, f64)> {
    const METRES_PER_DEGREE: f64 = 111_194.9;
    let mut travelled = 0.0;
    let mut best: Option<(f64, f64)> = None;
    for pair in line.windows(2) {
        let (a, b) = (&pair[0], &pair[1]);
        let lon_scale = a.latitude.to_radians().cos().abs().max(0.01);
        let (dx, dy) = (
            (b.longitude - a.longitude) * lon_scale,
            b.latitude - a.latitude,
        );
        let (tx, ty) = (
            (at.longitude - a.longitude) * lon_scale,
            at.latitude - a.latitude,
        );
        let length_sq = dx * dx + dy * dy;
        let fraction = if length_sq > 0.0 {
            ((tx * dx + ty * dy) / length_sq).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let gap_sq = (tx - fraction * dx).powi(2) + (ty - fraction * dy).powi(2);
        let length = haversine_distance(a, b);
        let along = travelled + fraction * length;
        let wins = best.is_none_or(|(gap, best_along)| {
            gap_sq < gap || (tie == LineTie::LowestAlong && gap_sq == gap && along < best_along)
        });
        if wins {
            best = Some((gap_sq, along));
        }
        travelled += length;
    }
    best.map(|(gap_sq, along)| (gap_sq.sqrt() * METRES_PER_DEGREE, along))
}

// =============================================================================
// Bounding Box Functions
// =============================================================================

/// Compute the bounding box of a GPS track.
///
/// Returns a [`Bounds`] struct containing the minimum and maximum latitude/longitude
/// values that enclose all points in the track.
///
/// # Arguments
///
/// * `points` - Slice of GPS points
///
/// # Returns
///
/// A [`Bounds`] struct with the bounding box coordinates. For empty input,
/// returns a bounds with MIN/MAX values that will fail any overlap check.
///
/// # Example
///
/// ```rust
/// use tracematch::{GpsPoint, geo_utils};
///
/// let track = vec![
///     GpsPoint::new(51.5000, -0.1300),
///     GpsPoint::new(51.5100, -0.1200),
///     GpsPoint::new(51.5050, -0.1250),
/// ];
///
/// let bounds = geo_utils::compute_bounds(&track);
/// assert_eq!(bounds.min_lat, 51.5000);
/// assert_eq!(bounds.max_lat, 51.5100);
/// assert_eq!(bounds.min_lng, -0.1300);
/// assert_eq!(bounds.max_lng, -0.1200);
/// ```
pub fn compute_bounds<'a>(points: impl Into<TrackView<'a>>) -> Bounds {
    Bounds::from_points(points).unwrap_or(Bounds {
        min_lat: f64::MAX,
        max_lat: f64::MIN,
        min_lng: f64::MAX,
        max_lng: f64::MIN,
    })
}

// =============================================================================
// Elevation Utilities
// =============================================================================

/// A climb must clear this before it counts towards elevation gain,
/// filtering barometric and GPS noise between real rises.
pub const ELEVATION_GAIN_HYSTERESIS_M: f64 = 3.0;

/// Elevation gain (m), loss (m) and net grade (%) of one real track slice.
///
/// Returns `None` unless at least 90% of the points carry elevation.
/// Elevations are conditioned by a 3-point mean, gain accumulates only
/// when a rise clears [`ELEVATION_GAIN_HYSTERESIS_M`] above the last
/// anchor and loss when a fall clears it, and grade is the net elevation change over the track's
/// horizontal distance.
pub fn elevation_stats(points: &[GpsPoint]) -> Option<(f64, f64, f64)> {
    if points.len() < 2 {
        return None;
    }
    let carrying = points.iter().filter(|p| p.elevation.is_some()).count();
    if (carrying as f64) < 0.9 * points.len() as f64 {
        return None;
    }

    let elevs: Vec<f64> = points.iter().filter_map(|p| p.elevation).collect();
    let n = elevs.len();
    let smoothed: Vec<f64> = (0..n)
        .map(|i| {
            let lo = i.saturating_sub(1);
            let hi = (i + 1).min(n - 1);
            elevs[lo..=hi].iter().sum::<f64>() / (hi - lo + 1) as f64
        })
        .collect();

    let (mut gain, mut loss) = (0.0, 0.0);
    let mut anchor = smoothed[0];
    for &e in &smoothed[1..] {
        let delta = e - anchor;
        if delta >= ELEVATION_GAIN_HYSTERESIS_M {
            gain += delta;
            anchor = e;
        } else if delta <= -ELEVATION_GAIN_HYSTERESIS_M {
            loss -= delta;
            anchor = e;
        }
    }

    let mut total_dist = 0.0;
    for w in points.windows(2) {
        total_dist += haversine_distance(&w[0], &w[1]);
    }
    if total_dist < 1.0 {
        return Some((gain, loss, 0.0));
    }
    let first = points.iter().find_map(|p| p.elevation)?;
    let last = points.iter().rev().find_map(|p| p.elevation)?;
    let grade = ((last - first) / total_dist) * 100.0;

    Some((gain, loss, grade))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn track(elevations: &[Option<f64>]) -> Vec<GpsPoint> {
        // Points ~11 m apart along a meridian at synthetic coordinates.
        elevations
            .iter()
            .enumerate()
            .map(|(i, e)| GpsPoint {
                latitude: 47.0 + i as f64 * 0.0001,
                longitude: 8.0,
                elevation: *e,
            })
            .collect()
    }

    #[test]
    fn flat_track_reports_zero_gain_and_grade() {
        let pts = track(&[Some(500.0); 20]);
        let (gain, _, grade) = elevation_stats(&pts).unwrap();
        assert_eq!(gain, 0.0);
        assert_eq!(grade, 0.0);
    }

    #[test]
    fn single_climb_reports_rise_and_positive_grade() {
        let elevs: Vec<Option<f64>> = (0..21).map(|i| Some(400.0 + i as f64 * 5.0)).collect();
        let pts = track(&elevs);
        let (gain, _, grade) = elevation_stats(&pts).unwrap();
        // Smoothing halves the first and last steps; the middle rise survives.
        assert!((gain - 95.0).abs() < 5.0, "gain {gain}");
        assert!(grade > 4.0, "grade {grade}");
    }

    #[test]
    fn hysteresis_ignores_noise_on_a_climb() {
        // A steady 50 m rise carrying +-1 m sawtooth noise: hysteresis keeps
        // the oscillations from inflating the gain past the true rise.
        let elevs: Vec<Option<f64>> = (0..51)
            .map(|i| {
                let noise = if i % 2 == 0 { 1.0 } else { -1.0 };
                Some(300.0 + i as f64 + noise)
            })
            .collect();
        let pts = track(&elevs);
        let (gain, _, _) = elevation_stats(&pts).unwrap();
        assert!((40.0..=55.0).contains(&gain), "gain {gain}");
    }

    #[test]
    fn descent_reports_zero_gain_and_negative_grade() {
        let elevs: Vec<Option<f64>> = (0..21).map(|i| Some(600.0 - i as f64 * 5.0)).collect();
        let pts = track(&elevs);
        let (gain, _, grade) = elevation_stats(&pts).unwrap();
        assert_eq!(gain, 0.0);
        assert!(grade < -4.0, "grade {grade}");
    }

    #[test]
    fn descent_reports_loss_and_climb_reports_none() {
        let down: Vec<Option<f64>> = (0..21).map(|i| Some(600.0 - i as f64 * 5.0)).collect();
        let (_, loss, _) = elevation_stats(&track(&down)).unwrap();
        assert!((loss - 95.0).abs() < 5.0, "loss {loss}");
        let up: Vec<Option<f64>> = (0..21).map(|i| Some(400.0 + i as f64 * 5.0)).collect();
        let (_, loss, _) = elevation_stats(&track(&up)).unwrap();
        assert_eq!(loss, 0.0);
    }

    #[test]
    fn sparse_elevation_below_floor_is_none() {
        let elevs: Vec<Option<f64>> = (0..20)
            .map(|i| if i % 2 == 0 { Some(500.0) } else { None })
            .collect();
        assert!(elevation_stats(&track(&elevs)).is_none());
    }

    #[test]
    fn ninety_percent_coverage_passes_the_floor() {
        let mut elevs: Vec<Option<f64>> = (0..20).map(|i| Some(500.0 + i as f64)).collect();
        elevs[3] = None;
        elevs[11] = None;
        assert!(elevation_stats(&track(&elevs)).is_some());
    }

    #[test]
    fn short_track_is_none() {
        assert!(elevation_stats(&track(&[Some(500.0)])).is_none());
        assert!(elevation_stats(&[]).is_none());
    }

    #[test]
    fn segment_distance_beside_the_middle_is_the_perpendicular() {
        // The segment runs east-west at 47 N, about 75 m long, and the point
        // sits 0.0001 degrees (about 11 m) north of its middle.
        let a = GpsPoint::new(47.0, 7.999);
        let b = GpsPoint::new(47.0, 8.001);
        let p = GpsPoint::new(47.0001, 8.0);
        let d = distance_to_segment(&p, &a, &b);
        assert!((d - 11.1).abs() < 0.1, "distance {d}");
    }

    #[test]
    fn segment_distance_on_the_segment_is_zero() {
        let a = GpsPoint::new(47.0, 7.999);
        let b = GpsPoint::new(47.0, 8.001);
        let p = GpsPoint::new(47.0, 8.0);
        let d = distance_to_segment(&p, &a, &b);
        assert!(d.abs() < 1e-6, "distance {d}");
    }

    #[test]
    fn segment_distance_past_the_far_end_clamps_to_that_end() {
        let a = GpsPoint::new(47.0, 7.999);
        let b = GpsPoint::new(47.0, 8.001);
        let p = GpsPoint::new(47.0001, 8.002);
        let d = distance_to_segment(&p, &a, &b);
        let expected = haversine_distance(&p, &b);
        assert!(
            (d - expected).abs() < expected * 0.005,
            "distance {d} expected {expected}"
        );
    }

    #[test]
    fn segment_distance_past_the_near_end_clamps_to_that_end() {
        let a = GpsPoint::new(47.0, 7.999);
        let b = GpsPoint::new(47.0, 8.001);
        let p = GpsPoint::new(47.0001, 7.996);
        let d = distance_to_segment(&p, &a, &b);
        let expected = haversine_distance(&p, &a);
        assert!(
            (d - expected).abs() < expected * 0.005,
            "distance {d} expected {expected}"
        );
    }

    #[test]
    fn segment_distance_of_zero_length_is_the_distance_to_the_point() {
        let a = GpsPoint::new(47.0, 8.001);
        let p = GpsPoint::new(47.0, 8.0);
        let d = distance_to_segment(&p, &a, &a);
        let expected = haversine_distance(&p, &a);
        assert!(d.is_finite(), "distance {d}");
        assert!(
            (d - expected).abs() < expected * 0.005,
            "distance {d} expected {expected}"
        );
    }
}
