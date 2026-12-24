//! Route matching algorithms using Average Minimum Distance (AMD).
//!
//! This module provides the core route comparison functionality:
//! - AMD-based route comparison
//! - Route resampling for fair comparison
//! - Direction detection (same vs reverse)

use crate::geo_utils::haversine_distance;
use crate::{Direction, GpsPoint, MatchConfig, MatchResult, RouteSignature, TrackView};
use rstar::{AABB, PointDistance, RTree, RTreeObject};

/// Match percentage below which a match is labelled `Direction::Partial`
/// instead of taking its endpoint direction.
pub const PARTIAL_MATCH_PERCENTAGE: f64 = 70.0;

/// Compare two routes and return a match result using Average Minimum Distance (AMD).
///
/// AMD is robust to GPS noise and doesn't require point ordering.
/// For each point in route1, we find the minimum distance to any point in route2,
/// then average all those distances.
///
/// Returns `None` if the routes don't meet the minimum match threshold.
///
/// # Example
/// ```
/// use tracematch::{GpsPoint, RouteSignature, MatchConfig};
/// use tracematch::matching::compare_routes;
///
/// let points1 = vec![
///     GpsPoint::new(51.5074, -0.1278),
///     GpsPoint::new(51.5090, -0.1300),
/// ];
/// let points2 = points1.clone();
///
/// let sig1 = RouteSignature::from_points("a", &points1, &MatchConfig::default()).unwrap();
/// let sig2 = RouteSignature::from_points("b", &points2, &MatchConfig::default()).unwrap();
///
/// let result = compare_routes(&sig1, &sig2, &MatchConfig::default());
/// assert!(result.is_some());
/// ```
pub fn compare_routes(
    sig1: &RouteSignature,
    sig2: &RouteSignature,
    config: &MatchConfig,
) -> Option<MatchResult> {
    let prep1 = prepare_route(sig1, config);
    let prep2 = prepare_route(sig2, config);
    compare_prepared_routes(sig1, &prep1, sig2, &prep2, config)
}

#[cfg(test)]
thread_local! {
    /// Resamples run on this thread, so a test can count the work a call does.
    pub(crate) static RESAMPLE_CALLS: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

/// Resample a route for comparison using the configured strategy.
///
/// If `resample_spacing_meters > 0`, uses distance-proportional resampling
/// for consistent granularity regardless of route length.
/// Otherwise, falls back to fixed `resample_count`.
///
/// # Arguments
/// * `points` - The route points to resample
/// * `total_distance` - Total route distance in meters
/// * `config` - Match configuration with resampling parameters
pub fn resample_for_comparison(
    points: &[GpsPoint],
    total_distance: f64,
    config: &MatchConfig,
) -> Vec<GpsPoint> {
    #[cfg(test)]
    RESAMPLE_CALLS.with(|c| c.set(c.get() + 1));
    let target_count = if config.resample_spacing_meters > 0.0 {
        // Distance-proportional: aim for one point per spacing_meters
        let count_from_distance = (total_distance / config.resample_spacing_meters).ceil() as u32;

        // Clamp to min/max bounds
        count_from_distance.clamp(config.min_resample_points, config.max_resample_points) as usize
    } else {
        // Legacy: fixed count
        config.resample_count as usize
    };

    resample_route(TrackView::from(points), target_count)
}

/// Per-point `(lat, lng, cos lat)` in radians, the cache the nearest-vertex
/// scan reads.
pub(crate) fn trig_points(points: &[GpsPoint]) -> Vec<(f64, f64, f64)> {
    points
        .iter()
        .map(|p| {
            let lat = p.latitude.to_radians();
            (lat, p.longitude.to_radians(), lat.cos())
        })
        .collect()
}

/// One direction of Average Minimum Distance: the mean over `a` of the
/// distance to the nearest vertex of `b`. Empty input is `f64::INFINITY`.
///
/// The haversine distance is monotone in its half-chord term, so the scan
/// compares that cheap term and the full formula runs once per source point.
/// The first vertex wins a tie, and the value equals the plain minimum over
/// every haversine distance.
pub(crate) fn amd_directed(
    a: &[GpsPoint],
    a_trig: &[(f64, f64, f64)],
    b: &[GpsPoint],
    b_trig: &[(f64, f64, f64)],
) -> f64 {
    if a.is_empty() || b.is_empty() {
        return f64::INFINITY;
    }
    let total: f64 = a
        .iter()
        .zip(a_trig)
        .map(|(p1, &(lat1, lng1, cos1))| {
            let mut best_term = f64::INFINITY;
            let mut best_j = 0usize;
            for (j, &(lat2, lng2, cos2)) in b_trig.iter().enumerate() {
                let sdlat = ((lat2 - lat1) * 0.5).sin();
                let sdlng = ((lng2 - lng1) * 0.5).sin();
                let term = sdlat * sdlat + cos1 * cos2 * sdlng * sdlng;
                if term < best_term {
                    best_term = term;
                    best_j = j;
                }
            }
            haversine_distance(p1, &b[best_j])
        })
        .sum();
    total / a.len() as f64
}

/// Average Minimum Distance from route1 to route2.
///
/// For each point in route1, find the nearest vertex of route2. Return the
/// average of these distances, or infinity when either route is empty.
pub fn average_min_distance(route1: &[GpsPoint], route2: &[GpsPoint]) -> f64 {
    amd_directed(route1, &trig_points(route1), route2, &trig_points(route2))
}

const METRES_PER_DEGREE: f64 = 111_195.0;

/// A line segment of a resampled route, in a local planar frame in metres.
#[derive(Debug, Clone, Copy)]
pub(crate) struct RTreeSegment {
    a: [f64; 2],
    b: [f64; 2],
}

impl RTreeSegment {
    fn closest_distance_2(&self, p: &[f64; 2]) -> f64 {
        let dx = self.b[0] - self.a[0];
        let dy = self.b[1] - self.a[1];
        let len_2 = dx * dx + dy * dy;
        let t = if len_2 > 0.0 {
            (((p[0] - self.a[0]) * dx + (p[1] - self.a[1]) * dy) / len_2).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let cx = self.a[0] + t * dx - p[0];
        let cy = self.a[1] + t * dy - p[1];
        cx * cx + cy * cy
    }
}

impl RTreeObject for RTreeSegment {
    type Envelope = AABB<[f64; 2]>;
    fn envelope(&self) -> Self::Envelope {
        AABB::from_corners(self.a, self.b)
    }
}

impl PointDistance for RTreeSegment {
    fn distance_2(&self, point: &[f64; 2]) -> f64 {
        self.closest_distance_2(point)
    }
}

/// The segments of a resampled route, indexed for nearest-point queries.
pub(crate) struct SegmentIndex {
    tree: RTree<RTreeSegment>,
    origin_lat: f64,
    lon_scale: f64,
}

impl SegmentIndex {
    fn project(&self, p: &GpsPoint) -> [f64; 2] {
        [
            p.longitude * self.lon_scale,
            (p.latitude - self.origin_lat) * METRES_PER_DEGREE,
        ]
    }
}

/// Index the segments between consecutive points, so a query measures to the
/// nearest point on the line and not to the nearest vertex. A single point is
/// indexed as a zero-length segment.
pub(crate) fn build_segment_index(points: &[GpsPoint]) -> SegmentIndex {
    let origin_lat = points.first().map_or(0.0, |p| p.latitude);
    let lon_scale = origin_lat.to_radians().cos() * METRES_PER_DEGREE;
    let mut index = SegmentIndex {
        tree: RTree::new(),
        origin_lat,
        lon_scale,
    };
    let projected: Vec<[f64; 2]> = points.iter().map(|p| index.project(p)).collect();
    let segments: Vec<RTreeSegment> = match projected.as_slice() {
        [] => Vec::new(),
        [only] => vec![RTreeSegment { a: *only, b: *only }],
        _ => projected
            .windows(2)
            .map(|w| RTreeSegment { a: w[0], b: w[1] })
            .collect(),
    };
    index.tree = RTree::bulk_load(segments);
    index
}

/// R-tree accelerated AMD: O(n log m) instead of O(n×m), measured to the
/// nearest point on the other route's line. It gives up once the average must
/// exceed `cap`. Distances are never negative, so the running sum only grows: past
/// `cap * route.len()` the final average is past `cap`, and `None` is returned.
/// Otherwise the value is the full average, summed in route order.
pub(crate) fn average_min_distance_capped(
    route: &[GpsPoint],
    index: &SegmentIndex,
    cap: f64,
) -> Option<f64> {
    if route.is_empty() || index.tree.size() == 0 {
        return Some(f64::INFINITY);
    }
    let limit = cap * route.len() as f64;
    let mut total = 0.0;
    for p in route {
        let query = index.project(p);
        let nearest = index.tree.nearest_neighbor(&query).unwrap();
        total += nearest.closest_distance_2(&query).sqrt();
        if total > limit {
            return None;
        }
    }
    Some(total / route.len() as f64)
}

/// Precomputed resample + R-tree for a route, reused across N pairwise
/// comparisons during grouping.
///
/// Building one R-tree per pair (as `compare_routes` does inline) is
/// pathologically slow in WASM: 426 routes → 91k pairs → 182k R-tree
/// builds and 182k Vec allocations for the resampled points. With a
/// prepared cache the work drops to 426 builds + 91k cheap lookups.
pub struct PreparedRoute {
    pub resampled: Vec<GpsPoint>,
    pub(crate) tree: SegmentIndex,
}

/// Build a `PreparedRoute` from a signature for repeated comparison.
pub fn prepare_route(sig: &RouteSignature, config: &MatchConfig) -> PreparedRoute {
    let resampled = resample_for_comparison(&sig.points, sig.total_distance, config);
    let tree = build_segment_index(&resampled);
    #[cfg(feature = "counters")]
    prepared_counter::born();
    PreparedRoute { resampled, tree }
}

#[cfg(feature = "counters")]
impl Drop for PreparedRoute {
    fn drop(&mut self) {
        prepared_counter::died();
    }
}

/// How many [`PreparedRoute`]s are alive, and the most that were at once since
/// the peak was last reset, which a residency gate reads in place of an
/// allocator.
#[cfg(feature = "counters")]
mod prepared_counter {
    use std::sync::atomic::{AtomicUsize, Ordering};

    static LIVE: AtomicUsize = AtomicUsize::new(0);
    static PEAK: AtomicUsize = AtomicUsize::new(0);

    pub(super) fn born() {
        let now = LIVE.fetch_add(1, Ordering::SeqCst) + 1;
        PEAK.fetch_max(now, Ordering::SeqCst);
    }

    pub(super) fn died() {
        LIVE.fetch_sub(1, Ordering::SeqCst);
    }

    pub fn peak() -> usize {
        PEAK.load(Ordering::SeqCst)
    }

    pub fn reset_peak() {
        PEAK.store(LIVE.load(Ordering::SeqCst), Ordering::SeqCst);
    }
}

/// The most prepared routes alive at once since [`reset_prepared_peak`].
#[cfg(feature = "counters")]
pub fn prepared_peak() -> usize {
    prepared_counter::peak()
}

/// Start a new reading of [`prepared_peak`] from what is alive now.
#[cfg(feature = "counters")]
pub fn reset_prepared_peak() {
    prepared_counter::reset_peak()
}

/// Calls made to [`compare_prepared_routes`] since the process started, which
/// a gate reads in place of a clock.
#[cfg(feature = "counters")]
static COMPARE_PREPARED_CALLS: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);

/// Current value of the [`compare_prepared_routes`] call counter.
#[cfg(feature = "counters")]
#[doc(hidden)]
pub fn compare_prepared_calls() -> u64 {
    COMPARE_PREPARED_CALLS.load(std::sync::atomic::Ordering::Relaxed)
}

/// Compare two routes using precomputed `PreparedRoute` data.
///
/// Same semantics as [`compare_routes`] but avoids rebuilding the
/// resample + R-tree on every call. Use this when comparing the same
/// signature against many others (e.g. inside `group_signatures`).
pub fn compare_prepared_routes(
    sig1: &RouteSignature,
    prep1: &PreparedRoute,
    sig2: &RouteSignature,
    prep2: &PreparedRoute,
    config: &MatchConfig,
) -> Option<MatchResult> {
    #[cfg(feature = "counters")]
    COMPARE_PREPARED_CALLS.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    let distance_ratio = if sig1.total_distance > sig2.total_distance {
        sig2.total_distance / sig1.total_distance
    } else {
        sig1.total_distance / sig2.total_distance
    };
    if distance_ratio < MIN_LENGTH_RATIO {
        return None;
    }

    // The match percentage falls below the minimum once the mean of the two
    // averages passes `amd_limit`; the margin keeps rounding from ever
    // rejecting a pair the exact percentage check below would accept.
    let amd_limit = config.perfect_threshold
        + (1.0 - config.min_match_percentage / 100.0)
            * (config.zero_threshold - config.perfect_threshold);
    let pair_cap = if config.min_match_percentage > 0.0 {
        2.0 * amd_limit * (1.0 + 1e-9) + 1e-9
    } else {
        f64::INFINITY
    };
    let amd_1_to_2 = average_min_distance_capped(&prep1.resampled, &prep2.tree, pair_cap)?;
    let amd_2_to_1 =
        average_min_distance_capped(&prep2.resampled, &prep1.tree, pair_cap - amd_1_to_2)?;
    let avg_amd = (amd_1_to_2 + amd_2_to_1) / 2.0;

    let match_percentage =
        amd_to_percentage(avg_amd, config.perfect_threshold, config.zero_threshold);
    if match_percentage < config.min_match_percentage {
        return None;
    }

    let direction = determine_direction_by_endpoints(sig1, sig2, config.endpoint_threshold);
    let final_direction = if match_percentage >= PARTIAL_MATCH_PERCENTAGE {
        direction
    } else {
        Direction::Partial
    };

    Some(MatchResult {
        activity_id_1: sig1.activity_id.clone(),
        activity_id_2: sig2.activity_id.clone(),
        match_percentage,
        direction: final_direction,
        amd: avg_amd,
    })
}

/// Shorter route length over longer below which two routes never match.
pub const MIN_LENGTH_RATIO: f64 = 0.5;

/// Convert AMD to a match percentage using thresholds.
///
/// - AMD <= perfect_threshold → 100% match
/// - AMD >= zero_threshold → 0% match
/// - Linear interpolation between
pub fn amd_to_percentage(amd: f64, perfect_threshold: f64, zero_threshold: f64) -> f64 {
    if amd <= perfect_threshold {
        return 100.0;
    }
    if amd >= zero_threshold {
        return 0.0;
    }

    // Linear interpolation
    100.0 * (1.0 - (amd - perfect_threshold) / (zero_threshold - perfect_threshold))
}

/// Resample a route to have exactly n points, evenly spaced by distance.
pub fn resample_route<'a>(points: impl Into<TrackView<'a>>, target_count: usize) -> Vec<GpsPoint> {
    let points = points.into();
    if points.len() < 2 {
        return points.to_vec();
    }
    // Calculate total distance
    let total_dist = calculate_route_distance(points);
    if total_dist == 0.0 {
        return points.slice(..target_count.min(points.len())).to_vec();
    }

    let step_dist = total_dist / (target_count - 1) as f64;
    let mut resampled: Vec<GpsPoint> = vec![points.at(0)];

    let mut accumulated = 0.0;
    let mut next_threshold = step_dist;
    let mut prev_point = points.at(0);

    for curr in points.iter().skip(1) {
        let seg_dist = haversine_distance(&prev_point, &curr);

        // Duplicate points contribute no distance; interpolating across them
        // would divide by zero and seed the output with NaN.
        if seg_dist < 1e-9 {
            prev_point = curr;
            continue;
        }

        while accumulated + seg_dist >= next_threshold && resampled.len() < target_count - 1 {
            // Interpolate point at the threshold distance
            let ratio = (next_threshold - accumulated) / seg_dist;
            let new_lat = prev_point.latitude + ratio * (curr.latitude - prev_point.latitude);
            let new_lng = prev_point.longitude + ratio * (curr.longitude - prev_point.longitude);
            resampled.push(GpsPoint::new(new_lat, new_lng));
            next_threshold += step_dist;
        }

        accumulated += seg_dist;
        prev_point = curr;
    }

    // Always include the last point
    if resampled.len() < target_count {
        resampled.push(points.last().unwrap());
    }

    resampled
}

/// Calculate the total distance of a route in meters.
pub fn calculate_route_distance<'a>(points: impl Into<TrackView<'a>>) -> f64 {
    points
        .into()
        .pairs()
        .map(|[a, b]| haversine_distance(&a, &b))
        .sum()
}

/// Determine direction using endpoint comparison.
///
/// Returns `Direction::Same` if sig2 starts near sig1's start,
/// `Direction::Reverse` if near sig1's end.
pub fn determine_direction_by_endpoints(
    sig1: &RouteSignature,
    sig2: &RouteSignature,
    loop_threshold: f64,
) -> Direction {
    let start1 = &sig1.start_point;
    let end1 = &sig1.end_point;
    let start2 = &sig2.start_point;
    let end2 = &sig2.end_point;

    // Check if either route is a loop (start ≈ end)
    let sig1_is_loop = haversine_distance(start1, end1) < loop_threshold;
    let sig2_is_loop = haversine_distance(start2, end2) < loop_threshold;

    // If both are loops, direction is meaningless
    if sig1_is_loop && sig2_is_loop {
        return Direction::Same;
    }

    // Score for same direction: start2→start1 + end2→end1
    let same_score = haversine_distance(start2, start1) + haversine_distance(end2, end1);
    // Score for reverse direction: start2→end1 + end2→start1
    let reverse_score = haversine_distance(start2, end1) + haversine_distance(end2, start1);

    // Require a significant difference (100m) to call it 'reverse'
    let min_direction_diff = 100.0;

    if reverse_score < same_score - min_direction_diff {
        Direction::Reverse
    } else {
        Direction::Same
    }
}

/// Calculate fine-grained match percentage using checkpoint sampling.
///
/// This is more accurate than pure AMD for detecting localized divergences,
/// while remaining efficient O(k) for mobile devices.
///
/// The function samples 9 evenly spaced checkpoints along both routes BY DISTANCE
/// (not by array index) and compares the geographic distance at each checkpoint.
/// Middle positions (30-70%) are weighted more heavily since divergences typically
/// occur in the middle of routes that share start/end points.
///
/// # Returns
/// - 100% if all checkpoints are within `perfect_threshold`
/// - Lower percentages when checkpoints diverge significantly
///
/// # Arguments
/// * `route1` - First route points
/// * `route2` - Second route points (typically the representative/reference)
/// * `config` - Match configuration with thresholds
pub fn calculate_checkpoint_match(
    route1: &[GpsPoint],
    route2: &[GpsPoint],
    config: &MatchConfig,
) -> f64 {
    if route1.len() < 2 || route2.len() < 2 {
        return 0.0;
    }

    // Calculate cumulative distances for both routes
    let dist1 = cumulative_distances(route1);
    let dist2 = cumulative_distances(route2);

    let total_dist1 = *dist1.last().unwrap_or(&0.0);
    let total_dist2 = *dist2.last().unwrap_or(&0.0);

    if total_dist1 < 1.0 || total_dist2 < 1.0 {
        return 0.0;
    }

    // 9 evenly spaced checkpoints by distance (efficient: O(9) comparisons)
    let positions: [f64; 9] = [0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9];

    let mut total_score = 0.0;
    let mut weight_sum = 0.0;

    for pos in positions {
        // Find point at this percentage of DISTANCE along each route
        let target_dist1 = total_dist1 * pos;
        let target_dist2 = total_dist2 * pos;

        let p1 = point_at_distance(route1, &dist1, target_dist1);
        let p2 = point_at_distance(route2, &dist2, target_dist2);

        let dist = haversine_distance(&p1, &p2);

        // Weight middle positions more heavily (they're more likely to diverge)
        // This catches the "same start/end but different middle" pattern
        let weight = if (0.3..=0.7).contains(&pos) { 1.5 } else { 1.0 };

        // Convert distance to score (0-100 per checkpoint)
        let score = amd_to_percentage(dist, config.perfect_threshold, config.zero_threshold);

        total_score += score * weight;
        weight_sum += weight;
    }

    total_score / weight_sum
}

/// Calculate cumulative distances along a route.
/// Returns a vector where `dist[i]` is the distance from start to point i.
pub fn cumulative_distances<'a>(points: impl Into<TrackView<'a>>) -> Vec<f64> {
    let points = points.into();
    let mut distances = Vec::with_capacity(points.len());
    distances.push(0.0);

    for i in 1..points.len() {
        let prev_dist = distances[i - 1];
        let segment_dist = haversine_distance(&points.at(i - 1), &points.at(i));
        distances.push(prev_dist + segment_dist);
    }

    distances
}

/// Find the point at a specific distance along the route.
/// Interpolates between points if the exact distance falls between two points.
pub(crate) fn point_at_distance(
    points: &[GpsPoint],
    cumulative: &[f64],
    target_dist: f64,
) -> GpsPoint {
    if points.is_empty() {
        return GpsPoint::new(0.0, 0.0);
    }
    if target_dist <= 0.0 {
        return points[0];
    }

    let total_dist = *cumulative.last().unwrap_or(&0.0);
    if target_dist >= total_dist {
        return *points.last().unwrap();
    }

    // Binary search for the segment containing target_dist
    let idx = match cumulative.binary_search_by(|d| {
        d.partial_cmp(&target_dist)
            .unwrap_or(std::cmp::Ordering::Equal)
    }) {
        Ok(i) => return points[i], // Exact match
        Err(i) => i.saturating_sub(1),
    };

    if idx >= points.len() - 1 {
        return *points.last().unwrap();
    }

    // Interpolate between points[idx] and points[idx+1]
    let seg_start_dist = cumulative[idx];
    let seg_end_dist = cumulative[idx + 1];
    let seg_length = seg_end_dist - seg_start_dist;

    if seg_length < 0.001 {
        return points[idx];
    }

    let ratio = (target_dist - seg_start_dist) / seg_length;
    let p1 = &points[idx];
    let p2 = &points[idx + 1];

    GpsPoint::new(
        p1.latitude + ratio * (p2.latitude - p1.latitude),
        p1.longitude + ratio * (p2.longitude - p1.longitude),
    )
}

#[cfg(test)]
mod comparison_tests {
    use super::*;

    fn plain_amd(a: &[GpsPoint], b: &[GpsPoint]) -> f64 {
        let total: f64 = a
            .iter()
            .map(|p| {
                b.iter()
                    .map(|q| crate::geo_utils::haversine_distance(p, q))
                    .fold(f64::INFINITY, f64::min)
            })
            .sum();
        total / a.len() as f64
    }

    #[test]
    fn average_min_distance_is_bitwise_the_plain_scan() {
        let wiggle = |n: usize, k: f64| -> Vec<GpsPoint> {
            (0..n)
                .map(|i| {
                    let t = i as f64;
                    GpsPoint::new(
                        47.0 + t * 0.0004 + (t * k).sin() * 1e-4,
                        8.0 + (t * k).cos() * 2e-4,
                    )
                })
                .collect()
        };
        // Repeated vertices tie on distance, so the first nearest must win the same way.
        let mut tied = wiggle(40, 0.7);
        tied.extend(wiggle(40, 0.7));
        for (a, b) in [
            (wiggle(50, 0.3), wiggle(50, 0.9)),
            (tied.clone(), wiggle(30, 0.5)),
        ] {
            assert_eq!(
                average_min_distance(&a, &b).to_bits(),
                plain_amd(&a, &b).to_bits()
            );
            assert_eq!(
                average_min_distance(&b, &a).to_bits(),
                plain_amd(&b, &a).to_bits()
            );
        }
    }

    #[test]
    fn average_min_distance_empty_is_infinite_both_ways() {
        let pts = [GpsPoint::new(47.0, 8.0)];
        assert_eq!(average_min_distance(&[], &pts), f64::INFINITY);
        assert_eq!(average_min_distance(&pts, &[]), f64::INFINITY);
    }

    #[test]
    fn length_ratio_floor_is_one_value() {
        assert!(crate::grouping::distance_ratio_ok(
            MIN_LENGTH_RATIO * 1000.0,
            1000.0
        ));
        assert!(!crate::grouping::distance_ratio_ok(
            MIN_LENGTH_RATIO * 1000.0 - 1.0,
            1000.0
        ));
    }

    #[test]
    fn inline_and_prepared_comparison_agree() {
        let cfg = MatchConfig::default();
        let pts = |n: usize, off: f64| -> Vec<GpsPoint> {
            (0..n)
                .map(|i| GpsPoint::new(47.0 + i as f64 * 0.0005, 8.0 + off))
                .collect()
        };
        for off in [0.0, 0.0003, 0.0006, 0.0009] {
            let a = RouteSignature::from_points("a", &pts(60, 0.0), &cfg).unwrap();
            let b = RouteSignature::from_points("b", &pts(60, off), &cfg).unwrap();
            let inline = compare_routes(&a, &b, &cfg);
            let (pa, pb) = (prepare_route(&a, &cfg), prepare_route(&b, &cfg));
            let prepared = compare_prepared_routes(&a, &pa, &b, &pb, &cfg);
            assert_eq!(
                inline.map(|m| (m.match_percentage, m.direction)),
                prepared.map(|m| (m.match_percentage, m.direction))
            );
        }
    }

    #[test]
    fn directed_scan_matches_plain_haversine_scan_on_ties() {
        let plain = |a: &[GpsPoint], b: &[GpsPoint]| -> f64 {
            let total: f64 = a
                .iter()
                .map(|p| {
                    b.iter()
                        .map(|q| haversine_distance(p, q))
                        .fold(f64::INFINITY, f64::min)
                })
                .sum();
            total / a.len() as f64
        };
        let a: Vec<GpsPoint> = (0..40)
            .map(|i| GpsPoint::new(64.1 + i as f64 * 0.0003, -21.9 + (i % 3) as f64 * 0.0002))
            .collect();
        // Duplicate vertices and a mirrored pair make exact ties.
        let mut b: Vec<GpsPoint> = (0..40)
            .map(|i| GpsPoint::new(64.1 + i as f64 * 0.0003, -21.9 + 0.0004))
            .collect();
        b.push(b[5]);
        b.push(GpsPoint::new(64.1003, -21.9 - 0.0004));
        b.push(GpsPoint::new(64.1003, -21.9 + 0.0004));
        assert_eq!(
            average_min_distance(&a, &b).to_bits(),
            plain(&a, &b).to_bits()
        );
        assert_eq!(
            average_min_distance(&b, &a).to_bits(),
            plain(&b, &a).to_bits()
        );
        assert_eq!(average_min_distance(&[], &b), f64::INFINITY);
        assert_eq!(average_min_distance(&a, &[]), f64::INFINITY);
    }
}
