//! Activity portion computation for pace comparison.

use super::rtree::{PointIndex, build_rtree};
use super::unified::LineMatcher;
use super::{SectionConfig, SectionPortion};
use crate::geo_utils::{compute_bounds, haversine_distance};
use crate::matching::{calculate_route_distance, cumulative_distances};
use crate::{Direction, GpsPoint, TrackView};
#[cfg(feature = "parallel")]
use rayon::prelude::*;

/// Every traversal of a section, by every activity that runs its line.
///
/// Membership follows the drawn line, not the cluster that discovered it.
/// Discovery groups ground by shared traffic, so where routes fan out the
/// same stretch is split across nodes and a track can run the line without
/// belonging to the node it came from. Counting from the cluster loses
/// those traversals; counting from the line asks everyone. The matcher is
/// [`LineMatcher`]: a pass must run the entire line within
/// [`GROUND_TOL_M`](super::GROUND_TOL_M) of it, so a brush, a parallel
/// path or a pass over part of the line never counts.
pub fn compute_activity_portions(
    representative_polyline: &[GpsPoint],
    all_tracks: &std::collections::HashMap<&str, TrackView>,
    config: &SectionConfig,
) -> Vec<SectionPortion> {
    let candidates = portion_candidates(representative_polyline, all_tracks, config);
    compute_portions_over(representative_polyline, all_tracks, &candidates, config)
}

/// Raw bounding box of a track, `(lat0, lat1, lng0, lng1)`.
pub(crate) fn track_bounds<'a>(track: impl Into<TrackView<'a>>) -> (f64, f64, f64, f64) {
    let b = compute_bounds(track);
    (b.min_lat, b.max_lat, b.min_lng, b.max_lng)
}

/// [`portion_candidates`] with each track's box known up front: a track
/// whose box misses the padded line box has no point inside it, so only
/// the tracks that might qualify pay the point scan. Same set, same order.
pub(crate) fn portion_candidates_bounded<'a>(
    representative_polyline: &[GpsPoint],
    all_tracks: &std::collections::HashMap<&'a str, TrackView>,
    bounds_of: &std::collections::HashMap<&'a str, (f64, f64, f64, f64)>,
    config: &SectionConfig,
) -> Vec<&'a str> {
    let bounds = polyline_bounds(representative_polyline, config.proximity_threshold);
    let mut candidates: Vec<&str> = all_tracks
        .iter()
        .filter(|(id, t)| {
            let overlaps = bounds_of.get(*id).is_none_or(|b| {
                b.1 >= bounds.0 && b.0 <= bounds.1 && b.3 >= bounds.2 && b.2 <= bounds.3
            });
            overlaps && intersects_bounds(**t, &bounds)
        })
        .map(|(id, _)| *id)
        .collect();
    candidates.sort_unstable();
    candidates
}

/// The passes each named track makes over a line, one vector per id in
/// the order given, so a caller can keep them per track and assemble the
/// same list [`compute_portions_over`] would return.
pub(crate) fn portions_per_track(
    representative_polyline: &[GpsPoint],
    all_tracks: &std::collections::HashMap<&str, TrackView>,
    ids: &[&str],
    config: &SectionConfig,
) -> Vec<Vec<SectionPortion>> {
    let matcher = LineMatcher::new(TrackView::from(representative_polyline), config);
    let ref_tree = build_rtree(representative_polyline);
    let compute_for_activity = |activity_id: &&str| -> Vec<SectionPortion> {
        all_tracks
            .get(*activity_id)
            .map(|track| {
                passes_of(
                    &matcher,
                    &ref_tree,
                    representative_polyline,
                    activity_id,
                    *track,
                )
            })
            .unwrap_or_default()
    };

    #[cfg(feature = "parallel")]
    {
        ids.par_iter().map(compute_for_activity).collect()
    }

    #[cfg(not(feature = "parallel"))]
    {
        ids.iter().map(compute_for_activity).collect()
    }
}

/// Track ids whose extent reaches the polyline's padded bounds, sorted. The
/// complete input population of [`compute_portions_over`]: a track outside
/// the padded bounds can contribute no portion.
pub(crate) fn portion_candidates<'a>(
    representative_polyline: &[GpsPoint],
    all_tracks: &std::collections::HashMap<&'a str, TrackView>,
    config: &SectionConfig,
) -> Vec<&'a str> {
    let bounds = polyline_bounds(representative_polyline, config.proximity_threshold);
    // Sorted so iteration order is stable across runs (HashMap iteration
    // is randomized, which propagated into section detection output
    // non-determinism).
    let mut candidates: Vec<&str> = all_tracks
        .iter()
        .filter(|(_, t)| intersects_bounds(**t, &bounds))
        .map(|(id, _)| *id)
        .collect();
    candidates.sort_unstable();
    candidates
}

/// Every qualifying pass one track makes over a section line, as the
/// detector counts them. The engine's attach, rematch and reference paths
/// count with this, so a lap counts once, a brush never, and a stored row
/// agrees with what a fresh detect over the same pool would write.
pub fn track_portions<'t>(
    activity_id: &str,
    track: impl Into<TrackView<'t>>,
    line: &[GpsPoint],
    config: &SectionConfig,
) -> Vec<SectionPortion> {
    match PreparedLine::new(line, config) {
        Some(prepared) => prepared.portions(activity_id, track),
        None => Vec::new(),
    }
}

/// One section line, with the matcher and the index a pass is counted
/// against built once.
///
/// [`track_portions`] builds both per call, which a fold over a section's
/// tracks pays for on every member. The counting is the same either way:
/// this is the same matcher, the same R-tree and the same padded bounds,
/// held rather than rebuilt.
pub struct PreparedLine<'a> {
    line: &'a [GpsPoint],
    bounds: (f64, f64, f64, f64),
    matcher: LineMatcher,
    ref_tree: PointIndex,
}

impl<'a> PreparedLine<'a> {
    /// `None` for a line too short to match against.
    pub fn new(line: &'a [GpsPoint], config: &SectionConfig) -> Option<Self> {
        Self::with_lateral_tolerance(line, config, 0.0)
    }

    /// As [`Self::new`], counting a pass that runs up to `lateral_m` metres
    /// beyond [`GROUND_TOL_M`](super::GROUND_TOL_M) beside the line.
    pub fn with_lateral_tolerance(
        line: &'a [GpsPoint],
        config: &SectionConfig,
        lateral_m: f64,
    ) -> Option<Self> {
        if line.len() < 2 {
            return None;
        }
        Some(Self {
            line,
            // Never narrower than the matcher's tolerance, so the box
            // refuses no ride the matcher would count.
            bounds: polyline_bounds(
                line,
                config
                    .proximity_threshold
                    .max(super::GROUND_TOL_M + lateral_m.max(0.0)),
            ),
            matcher: LineMatcher::with_lateral_tolerance(TrackView::from(line), config, lateral_m),
            ref_tree: build_rtree(line),
        })
    }

    /// Every qualifying pass `track` makes over the line.
    pub fn portions<'t>(
        &self,
        activity_id: &str,
        track: impl Into<TrackView<'t>>,
    ) -> Vec<SectionPortion> {
        let track = track.into();
        if track.len() < 2 || !intersects_bounds(track, &self.bounds) {
            return Vec::new();
        }
        passes_of(&self.matcher, &self.ref_tree, self.line, activity_id, track)
    }
}

/// The cell a pass is looked for in: the matcher finds candidate passes
/// in the line's cells, which the proximity setting scales, and judges
/// each on the ground within [`GROUND_TOL_M`](super::GROUND_TOL_M).
pub fn line_match_cell_m(config: &SectionConfig) -> f64 {
    super::unified::cluster_cell_size(config)
}

fn passes_of(
    matcher: &LineMatcher,
    ref_tree: &PointIndex,
    line: &[GpsPoint],
    activity_id: &str,
    track: TrackView,
) -> Vec<SectionPortion> {
    matcher
        .passes(track)
        .into_iter()
        .map(|(s, e)| SectionPortion {
            activity_id: activity_id.to_string(),
            start_index: s as u32,
            end_index: e as u32,
            distance_meters: calculate_route_distance(track.slice(s..e)),
            direction: detect_direction_robust(track.slice(s..e), line.into(), ref_tree),
        })
        .collect()
}

/// Qualifying passes of the candidate tracks over the polyline.
pub(crate) fn compute_portions_over(
    representative_polyline: &[GpsPoint],
    all_tracks: &std::collections::HashMap<&str, TrackView>,
    candidates: &[&str],
    config: &SectionConfig,
) -> Vec<SectionPortion> {
    let matcher = LineMatcher::new(TrackView::from(representative_polyline), config);
    let ref_tree = build_rtree(representative_polyline);
    let compute_for_activity = |activity_id: &&str| -> Vec<SectionPortion> {
        all_tracks
            .get(*activity_id)
            .map(|track| {
                passes_of(
                    &matcher,
                    &ref_tree,
                    representative_polyline,
                    activity_id,
                    *track,
                )
            })
            .unwrap_or_default()
    };

    #[cfg(feature = "parallel")]
    {
        candidates
            .par_iter()
            .flat_map(compute_for_activity)
            .collect()
    }

    #[cfg(not(feature = "parallel"))]
    {
        candidates.iter().flat_map(compute_for_activity).collect()
    }
}

/// Polyline extent grown by `pad` metres, as (min_lat, max_lat, min_lng, max_lng).
fn polyline_bounds(line: &[GpsPoint], pad: f64) -> (f64, f64, f64, f64) {
    let b = compute_bounds(line);
    let d_lat = pad / 111_132.0;
    let d_lng = pad / (111_320.0 * b.min_lat.to_radians().cos()).max(1.0);
    (
        b.min_lat - d_lat,
        b.max_lat + d_lat,
        b.min_lng - d_lng,
        b.max_lng + d_lng,
    )
}

/// Whether any point of `track` falls inside `bounds`. Cheap pre-filter so
/// a section is only matched against tracks that could reach it.
fn intersects_bounds(track: TrackView, bounds: &(f64, f64, f64, f64)) -> bool {
    track.iter().any(|p| {
        p.latitude >= bounds.0
            && p.latitude <= bounds.1
            && p.longitude >= bounds.2
            && p.longitude <= bounds.3
    })
}

/// A contiguous run of track points that overlaps with the reference
struct OverlapRun {
    start_idx: usize,
    end_idx: usize,
    distance: f64,
}

/// Find ALL portions of a track that overlap with a reference polyline.
/// Returns all qualifying traversals (for out-and-back, track laps, etc.).
/// Each traversal is returned with (start_index, end_index, direction).
/// Uses a default gap tolerance of 3 points for GPS noise.
pub fn find_all_track_portions<'t>(
    track: impl Into<TrackView<'t>>,
    reference: &[GpsPoint],
    threshold: f64,
) -> Vec<(usize, usize, Direction)> {
    find_all_track_portions_with_gap(track, reference, threshold, super::TRACK_GAP_POINTS)
}

/// Like `find_all_track_portions`, but with a configurable gap tolerance.
/// A lower `max_gap` (e.g. 1) produces stricter matching, useful when changing
/// a section's reference activity to avoid including parallel roads.
pub fn find_all_track_portions_with_gap<'t>(
    track: impl Into<TrackView<'t>>,
    reference: &[GpsPoint],
    threshold: f64,
    max_gap: usize,
) -> Vec<(usize, usize, Direction)> {
    let track = track.into();
    if track.is_empty() || reference.is_empty() {
        return Vec::new();
    }

    let ref_tree = build_rtree(reference);
    let ref_length = calculate_route_distance(reference);
    portions_against(
        track,
        reference.into(),
        &ref_tree,
        ref_length,
        threshold,
        max_gap,
        |_| false,
    )
}

/// [`find_all_track_portions_with_gap`] against a reference whose tree and
/// length the caller already holds, so a line matched against many tracks
/// builds them once. `far` names points the caller has proven lie further
/// than `threshold` from every reference point: they skip the nearest query,
/// and a wrong `true` would change the result.
pub(crate) fn portions_against(
    track: TrackView,
    reference: TrackView,
    ref_tree: &PointIndex,
    ref_length: f64,
    threshold: f64,
    max_gap: usize,
    far: impl Fn(&GpsPoint) -> bool,
) -> Vec<(usize, usize, Direction)> {
    if track.is_empty() || reference.is_empty() {
        return Vec::new();
    }

    // Find all contiguous overlapping runs
    let mut runs: Vec<OverlapRun> = Vec::new();
    let mut current_start: Option<usize> = None;
    let mut gap_count = 0;

    for (i, point) in track.iter().enumerate() {
        let query = [point.latitude, point.longitude];

        let is_near = !far(&point)
            && ref_tree
                .nearest(&query)
                .map(|(_, distance)| distance <= threshold)
                .unwrap_or(false);

        if is_near {
            if current_start.is_none() {
                current_start = Some(i);
            }
            gap_count = 0;
        } else if current_start.is_some() {
            gap_count += 1;
            if gap_count > max_gap {
                // End this run
                let start = current_start.unwrap();
                // Exclusive end: one past the last near point, as for the final run.
                let end = i - gap_count + 1;
                if end > start {
                    let distance = calculate_route_distance(track.slice(start..end));
                    runs.push(OverlapRun {
                        start_idx: start,
                        end_idx: end,
                        distance,
                    });
                }
                current_start = None;
                gap_count = 0;
            }
        }
    }

    // Handle final run
    if let Some(start) = current_start {
        let end = track.len() - gap_count.min(track.len() - start - 1);
        if end > start {
            let distance = calculate_route_distance(track.slice(start..end));
            runs.push(OverlapRun {
                start_idx: start,
                end_idx: end,
                distance,
            });
        }
    }

    if runs.is_empty() {
        return Vec::new();
    }

    let min_distance = ref_length * 0.5;
    let mut results: Vec<(usize, usize, Direction)> = Vec::new();

    for run in &runs {
        // Try to split into individual laps (handles out-and-back, loops)
        let laps = split_run_into_laps(track, run, reference, ref_tree, ref_length);
        if !laps.is_empty() {
            results.extend(laps);
        } else if run.distance >= min_distance {
            // Fallback: single traversal (original behaviour)
            let direction = detect_direction_robust(
                track.slice(run.start_idx..run.end_idx),
                reference,
                ref_tree,
            );
            results.push((run.start_idx, run.end_idx, direction));
        }
    }

    // Sort by start index (time order)
    results.sort_by_key(|r| r.0);

    results
}

/// Detect direction by sampling multiple points along the track and checking
/// their positions on the reference polyline. More robust than just comparing endpoints.
pub(crate) fn detect_direction_robust(
    track_portion: TrackView,
    reference: TrackView,
    ref_tree: &PointIndex,
) -> Direction {
    if track_portion.len() < 3 || reference.len() < 3 {
        return Direction::Same;
    }

    // Sample 5 points along the track portion
    let sample_count = 5.min(track_portion.len());
    let step = track_portion.len() / sample_count;

    let mut ref_indices: Vec<usize> = Vec::with_capacity(sample_count);

    for i in 0..sample_count {
        let track_idx = (i * step).min(track_portion.len() - 1);
        let point = track_portion.at(track_idx);
        let query = [point.latitude, point.longitude];

        if let Some((nearest, _)) = ref_tree.nearest(&query) {
            ref_indices.push(nearest);
        }
    }

    if ref_indices.len() < 2 {
        return Direction::Same;
    }

    // A pass whose ends sit well apart on the line travels the way they say,
    // whatever turns it makes between them (a hairpin can sample as many
    // forward steps as backward ones). Ends close together, as on a loop,
    // fall through to the vote below.
    if let (Some(first), Some(last)) = (track_portion.first(), track_portion.last())
        && let (Some((a, _)), Some((b, _))) = (
            ref_tree.nearest(&[first.latitude, first.longitude]),
            ref_tree.nearest(&[last.latitude, last.longitude]),
        )
        && a.abs_diff(b) >= reference.len() / 4
    {
        return if b < a {
            Direction::Reverse
        } else {
            Direction::Same
        };
    }

    // Count how many times consecutive samples go forward vs backward on the reference
    let mut forward_count = 0;
    let mut backward_count = 0;

    for i in 1..ref_indices.len() {
        let prev_idx = ref_indices[i - 1];
        let curr_idx = ref_indices[i];

        if curr_idx > prev_idx {
            forward_count += 1;
        } else if curr_idx < prev_idx {
            backward_count += 1;
        }
        // Equal indices don't count (could be same point, noise)
    }

    if backward_count > forward_count {
        Direction::Reverse
    } else {
        Direction::Same
    }
}

// ---------------------------------------------------------------------------
// Lap splitting: detect individual passes within a contiguous overlap run
// ---------------------------------------------------------------------------

/// Apply a 5-point moving median to smooth a sequence of reference indices.
fn moving_median(values: &[usize], window: usize) -> Vec<usize> {
    let half = window / 2;
    values
        .iter()
        .enumerate()
        .map(|(i, _)| {
            let start = i.saturating_sub(half);
            let end = (i + half + 1).min(values.len());
            let mut buf: Vec<usize> = values[start..end].to_vec();
            buf.sort_unstable();
            buf[buf.len() / 2]
        })
        .collect()
}

/// Split a contiguous overlap run into individual laps.
/// Handles both linear sections (out-and-back) and loop sections (ovals/tracks).
/// Returns empty if no multi-lap pattern is detected (caller should fall back).
fn split_run_into_laps(
    track: TrackView,
    run: &OverlapRun,
    reference: TrackView,
    ref_tree: &PointIndex,
    ref_length: f64,
) -> Vec<(usize, usize, Direction)> {
    let run_len = run.end_idx - run.start_idx;
    if run_len < 10 || reference.len() < 5 {
        return Vec::new();
    }

    // 1. Map each track point in run to nearest reference index
    let ref_indices: Vec<usize> = (run.start_idx..run.end_idx)
        .map(|i| {
            let point = track.at(i);
            let query = [point.latitude, point.longitude];
            ref_tree
                .nearest(&query)
                .map(|(index, _)| index)
                .unwrap_or(0)
        })
        .collect();

    // 2. Smooth with 5-point moving median
    let smoothed = moving_median(&ref_indices, 5);

    // 3. Determine if reference is a loop (start ≈ end within 100m)
    let is_loop = reference.len() >= 10
        && haversine_distance(&reference.at(0), &reference.at(reference.len() - 1)) < 100.0;

    // 4. Find lap boundary positions within the smoothed array
    let boundary_positions = if is_loop {
        find_loop_boundaries(&smoothed, reference, ref_length)
    } else {
        find_linear_turning_points(&smoothed, reference.len())
    };

    // No boundaries = single pass (or couldn't detect laps)
    if boundary_positions.is_empty() {
        return Vec::new();
    }

    // 5. Build sub-ranges from boundary positions
    let min_distance = ref_length * 0.5;
    let mut results = Vec::new();

    let mut split_points = Vec::with_capacity(boundary_positions.len() + 2);
    split_points.push(0usize);
    split_points.extend_from_slice(&boundary_positions);
    split_points.push(run_len);

    for window in split_points.windows(2) {
        let local_start = window[0];
        let local_end = window[1];

        if local_end <= local_start + 3 {
            continue;
        }

        let track_start = run.start_idx + local_start;
        let track_end = run.start_idx + local_end;

        let distance = calculate_route_distance(track.slice(track_start..track_end));
        if distance >= min_distance {
            let direction =
                detect_direction_robust(track.slice(track_start..track_end), reference, ref_tree);
            results.push((track_start, track_end, direction));
        }
    }

    results
}

/// Find turning points in a reference index sequence for a linear (non-loop) section.
/// Detects peaks and valleys where the runner reverses direction.
/// Returns positions within the smoothed array where laps change direction.
fn find_linear_turning_points(smoothed: &[usize], ref_len: usize) -> Vec<usize> {
    if smoothed.len() < 10 || ref_len < 5 {
        return Vec::new();
    }

    // Minimum index change to consider a direction reversal significant
    let min_change = ((ref_len as f64) * 0.3) as usize;
    let min_change = min_change.max(3);

    // Determine initial trend from first significant movement
    let mut searching_for_peak = true;
    for val in smoothed.iter().skip(1) {
        let diff = *val as i64 - smoothed[0] as i64;
        if diff > min_change as i64 / 3 {
            searching_for_peak = true;
            break;
        } else if diff < -(min_change as i64 / 3) {
            searching_for_peak = false;
            break;
        }
    }

    let mut turns = Vec::new();
    let mut best_val = smoothed[0];
    let mut best_pos = 0usize;

    for (i, &val) in smoothed.iter().enumerate().skip(1) {
        if searching_for_peak {
            // Rising, track the running maximum
            if val > best_val {
                best_val = val;
                best_pos = i;
            }
            // Fallen significantly from peak → direction reversed
            if best_val > val && best_val - val >= min_change {
                turns.push(best_pos);
                searching_for_peak = false;
                best_val = val;
                best_pos = i;
            }
        } else {
            // Falling, track the running minimum
            if val < best_val {
                best_val = val;
                best_pos = i;
            }
            // Risen significantly from valley → direction reversed
            if val > best_val && val - best_val >= min_change {
                turns.push(best_pos);
                searching_for_peak = true;
                best_val = val;
                best_pos = i;
            }
        }
    }

    turns
}

/// Find lap boundaries for a loop section based on cumulative arc distance.
/// Returns positions within the smoothed array where new laps start.
fn find_loop_boundaries(smoothed: &[usize], reference: TrackView, ref_length: f64) -> Vec<usize> {
    if smoothed.len() < 5 || reference.len() < 3 {
        return Vec::new();
    }

    // Precompute cumulative distances along reference
    let cum_dist = cumulative_distances(reference);

    let total_dist = *cum_dist.last().unwrap_or(&0.0);
    if total_dist < 1.0 {
        return Vec::new();
    }

    let lap_threshold = ref_length * 0.8;
    let mut accumulated = 0.0;
    let mut boundaries = Vec::new();
    let max_ref_idx = reference.len() - 1;

    for i in 1..smoothed.len() {
        let idx_prev = smoothed[i - 1].min(max_ref_idx);
        let idx_curr = smoothed[i].min(max_ref_idx);

        let diff = (cum_dist[idx_curr] - cum_dist[idx_prev]).abs();
        // For a loop: shortest arc handles wrap-around
        let arc = diff.min(total_dist - diff);

        accumulated += arc;

        if accumulated >= lap_threshold {
            boundaries.push(i);
            accumulated -= lap_threshold; // carry over excess
        }
    }

    boundaries
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Create a linear section reference (~500m north-south at 45°N)
    fn make_linear_reference(num_points: usize) -> Vec<GpsPoint> {
        // 0.0045 degrees latitude ≈ 500m
        let length_degrees = 0.0045;
        (0..num_points)
            .map(|i| {
                GpsPoint::new(
                    45.0 + (i as f64 / (num_points - 1) as f64) * length_degrees,
                    7.0,
                )
            })
            .collect()
    }

    /// A pass that starts at the far end, runs to the near end and turns back
    /// up the line to a third of the way travels against the line, even
    /// though as many of its samples move forward as backward.
    #[test]
    fn a_hairpin_pass_is_flagged_by_its_net_travel() {
        let reference = make_linear_reference(50);
        let at = |frac: f64| {
            let idx = (frac * (reference.len() - 1) as f64).round() as usize;
            reference[idx]
        };
        let mut track = Vec::new();
        for i in 0..8 {
            track.push(at(1.0 - i as f64 / 7.0));
        }
        for i in 1..=12 {
            track.push(at(0.3 * i as f64 / 12.0));
        }
        let tree = build_rtree(&reference);
        assert_eq!(
            detect_direction_robust(TrackView::from(&track), TrackView::from(&reference), &tree),
            Direction::Reverse
        );
    }

    /// Create a track that goes forward/reverse over the reference for `passes` passes
    fn make_out_and_back_track(
        reference: &[GpsPoint],
        passes: usize,
        points_per_pass: usize,
    ) -> Vec<GpsPoint> {
        let mut track = Vec::new();
        for pass in 0..passes {
            let forward = pass % 2 == 0;
            for i in 0..points_per_pass {
                let frac = i as f64 / (points_per_pass - 1) as f64;
                let ref_frac = if forward { frac } else { 1.0 - frac };
                let ref_idx = (ref_frac * (reference.len() - 1) as f64).round() as usize;
                let ref_point = &reference[ref_idx.min(reference.len() - 1)];
                track.push(GpsPoint::new(
                    ref_point.latitude + 0.000005 * (pass as f64), // tiny offset
                    ref_point.longitude,
                ));
            }
        }
        track
    }

    /// Create a circular loop reference (~400m circumference at 45°N)
    fn make_loop_reference(num_points: usize) -> Vec<GpsPoint> {
        // radius in degrees: circumference = 2πr, want 400m → r ≈ 63.7m ≈ 0.000573°
        let radius_deg = 0.000573;
        let center_lat = 45.0;
        let center_lng = 7.0;
        let mut points: Vec<GpsPoint> = (0..num_points)
            .map(|i| {
                let angle = 2.0 * std::f64::consts::PI * (i as f64) / (num_points as f64);
                GpsPoint::new(
                    center_lat + radius_deg * angle.cos(),
                    center_lng + radius_deg * angle.sin(),
                )
            })
            .collect();
        // Close the loop: last point ≈ first point
        if let Some(first) = points.first() {
            points.push(GpsPoint::new(first.latitude, first.longitude));
        }
        points
    }

    /// Create a track that goes around a loop multiple times
    fn make_loop_track(
        reference: &[GpsPoint],
        laps: usize,
        points_per_lap: usize,
    ) -> Vec<GpsPoint> {
        let ref_len = reference.len() - 1; // exclude the closing duplicate
        let mut track = Vec::new();
        for lap in 0..laps {
            for i in 0..points_per_lap {
                let frac = i as f64 / points_per_lap as f64;
                let ref_idx = (frac * ref_len as f64).round() as usize;
                let ref_point = &reference[ref_idx.min(ref_len)];
                track.push(GpsPoint::new(
                    ref_point.latitude + 0.000002 * (lap as f64),
                    ref_point.longitude,
                ));
            }
        }
        track
    }

    #[test]
    fn test_linear_out_and_back() {
        let reference = make_linear_reference(50);
        let track = make_out_and_back_track(&reference, 2, 80);

        let results = find_all_track_portions(&track, &reference, 50.0);

        assert_eq!(
            results.len(),
            2,
            "Expected 2 traversals (1 forward, 1 reverse), got {}",
            results.len()
        );
        assert_eq!(results[0].2, Direction::Same);
        assert_eq!(results[1].2, Direction::Reverse);
    }

    #[test]
    fn test_linear_multi_pass() {
        let reference = make_linear_reference(50);
        let track = make_out_and_back_track(&reference, 5, 80);

        let results = find_all_track_portions(&track, &reference, 50.0);

        assert_eq!(
            results.len(),
            5,
            "Expected 5 traversals, got {}",
            results.len()
        );
        let forward_count = results.iter().filter(|r| r.2 == Direction::Same).count();
        let reverse_count = results.iter().filter(|r| r.2 == Direction::Reverse).count();
        assert_eq!(forward_count, 3, "Expected 3 forward passes");
        assert_eq!(reverse_count, 2, "Expected 2 reverse passes");
    }

    #[test]
    fn test_loop_three_laps() {
        let reference = make_loop_reference(50);
        let track = make_loop_track(&reference, 3, 80);

        let results = find_all_track_portions(&track, &reference, 50.0);

        assert!(
            results.len() >= 2,
            "Expected at least 2 laps for 3 circuits, got {}",
            results.len()
        );
        assert!(
            results.len() <= 4,
            "Expected at most 4 laps for 3 circuits, got {}",
            results.len()
        );
    }

    #[test]
    fn test_single_pass_unchanged() {
        let reference = make_linear_reference(50);
        let track = make_out_and_back_track(&reference, 1, 80);

        let results = find_all_track_portions(&track, &reference, 50.0);

        assert_eq!(results.len(), 1, "Single pass should produce 1 result");
        assert_eq!(results[0].2, Direction::Same);
    }

    #[test]
    fn test_gps_noise_no_false_splits() {
        let reference = make_linear_reference(50);
        // Single forward pass with GPS jitter
        let mut track = make_out_and_back_track(&reference, 1, 80);
        // Add jitter: every 5th point gets a small lat offset
        for (i, point) in track.iter_mut().enumerate() {
            if i % 5 == 0 {
                point.latitude += 0.00002; // ~2m jitter
            }
        }

        let results = find_all_track_portions(&track, &reference, 50.0);

        assert_eq!(
            results.len(),
            1,
            "GPS noise should not cause false splits, got {} results",
            results.len()
        );
    }

    /// Scenario: a fold counts one section's line against many tracks, and
    /// built a matcher and an R-tree for each of them.
    /// Expected behaviour: a line prepared once counts every track exactly as
    /// `track_portions` does, including the short line and the far track.
    #[test]
    fn a_prepared_line_counts_what_track_portions_counts() {
        let config = SectionConfig::default();
        let reference = make_linear_reference(60);
        let tracks: Vec<(&str, Vec<GpsPoint>)> = vec![
            ("out-and-back", make_out_and_back_track(&reference, 2, 80)),
            ("one-pass", make_out_and_back_track(&reference, 1, 80)),
            ("too-short", vec![reference[0]]),
            (
                "elsewhere",
                make_linear_reference(40)
                    .iter()
                    .map(|p| GpsPoint::new(p.latitude + 1.0, p.longitude + 1.0))
                    .collect(),
            ),
        ];

        let shape = |ps: Vec<SectionPortion>| -> Vec<(String, u32, u32, i64, Direction)> {
            ps.into_iter()
                .map(|p| {
                    (
                        p.activity_id,
                        p.start_index,
                        p.end_index,
                        p.distance_meters.to_bits() as i64,
                        p.direction,
                    )
                })
                .collect()
        };
        let line = PreparedLine::new(&reference, &config).expect("a 60-point line prepares");
        for (id, track) in &tracks {
            assert_eq!(
                shape(line.portions(id, track)),
                shape(track_portions(id, track, &reference, &config)),
                "{id} counts the same either way"
            );
        }

        assert!(PreparedLine::new(&reference[..1], &config).is_none());
        assert!(track_portions("a", &tracks[0].1, &reference[..1], &config).is_empty());
    }

    /// Scenario: a ride runs parallel to a straight line, offset east by a
    /// whole number of metres, and the line is matched with an explicit
    /// lateral tolerance.
    /// Expected behaviour: the verdict only widens as the tolerance grows,
    /// every offset inside the tolerance (less one cell of grid rounding)
    /// counts, every offset beyond it (by a cell) does not, and the same
    /// offset gets the same verdict wherever the line sits in the grid.
    #[test]
    fn lateral_tolerance_widens_the_verdict_monotonically_whatever_the_alignment() {
        let config = SectionConfig::default();
        let cell = line_match_cell_m(&config);
        let m_per_deg_lat = 111_320.0;
        let lat0: f64 = 46.2;
        let m_per_deg_lon = m_per_deg_lat * lat0.to_radians().cos();
        let build = |east_m: f64, align_m: f64| -> Vec<GpsPoint> {
            (0..=110)
                .map(|i| {
                    GpsPoint::new(
                        lat0 + (i as f64 * 20.0) / m_per_deg_lat,
                        7.3 + (east_m + align_m) / m_per_deg_lon,
                    )
                })
                .collect()
        };
        let passes = |tol: f64, offset: f64, align: f64| -> bool {
            let line = build(0.0, align);
            let ride = build(offset, align);
            let prepared = PreparedLine::with_lateral_tolerance(&line, &config, tol)
                .expect("a 111-point line prepares");
            !prepared.portions("ride", &ride).is_empty()
        };

        let alignments = [0.0, cell * 0.25, cell * 0.5, cell * 0.75];
        let tolerances = [0.0, 100.0, 200.0, 300.0, 400.0];
        for &align in &alignments {
            for offset in (0..=400).step_by(20).map(|o| o as f64) {
                let mut seen = false;
                for &tol in &tolerances {
                    let now = passes(tol, offset, align);
                    assert!(
                        now || !seen,
                        "offset {offset} at alignment {align} passed at a smaller tolerance and not at {tol}"
                    );
                    seen |= now;
                    if offset + cell <= tol {
                        assert!(
                            now,
                            "offset {offset} sits inside tolerance {tol} at alignment {align}"
                        );
                    }
                    if offset >= tol + 2.0 * cell {
                        assert!(
                            !now,
                            "offset {offset} sits beyond tolerance {tol} at alignment {align}"
                        );
                    }
                }
            }
        }
    }

    /// Points every 10 m along `bearing_deg` from the origin, from `from_m`
    /// to `to_m` of arc, `offset_m` to the right of the bearing.
    fn bearing_line(bearing_deg: f64, from_m: f64, to_m: f64, offset_m: f64) -> Vec<GpsPoint> {
        let (lat0, lng0) = (46.2_f64, 7.3_f64);
        let m_lat = 111_320.0;
        let m_lng = m_lat * lat0.to_radians().cos();
        let (sin, cos) = bearing_deg.to_radians().sin_cos();
        let steps = ((to_m - from_m) / 10.0).round() as i64;
        (0..=steps)
            .map(|k| {
                let along = from_m + (to_m - from_m) * k as f64 / steps as f64;
                let north = along * cos - offset_m * sin;
                let east = along * sin + offset_m * cos;
                GpsPoint::new(lat0 + north / m_lat, lng0 + east / m_lng)
            })
            .collect()
    }

    /// Scenario: a ride runs the far bank of a river, parallel to a section
    /// line and 60 to 100 m off it, the whole way along.
    /// Expected behaviour: no traversal, whatever the bearing, since every
    /// point lies beyond `GROUND_TOL_M` of the line.
    #[test]
    fn a_parallel_path_off_the_line_is_no_traversal() {
        let config = SectionConfig::default();
        for bearing in [0.0, 37.0, 90.0, 141.0, 233.0] {
            let line = bearing_line(bearing, 0.0, 1200.0, 0.0);
            for offset in [60.0, 80.0, 100.0] {
                for side in [1.0, -1.0] {
                    let ride = bearing_line(bearing, -300.0, 1500.0, side * offset);
                    let passes = track_portions("bank", &ride, &line, &config);
                    assert!(
                        passes.is_empty(),
                        "a ride {offset} m off a line at bearing {bearing} counted {passes:?}"
                    );
                }
            }
        }
    }

    /// Scenario: a section's line is turned end for end to face the way most
    /// of its passes ride, and rides beside it are matched against it again.
    /// Expected behaviour: a ride counts the same passes against the line
    /// read either way, wherever it sits beside the line and whatever the
    /// line's heading, so turning a line never adds or drops a member.
    #[test]
    fn a_line_read_backwards_counts_the_same_passes() {
        let config = SectionConfig::default();
        let m_per_deg_lat = 111_320.0;
        let lat0: f64 = 47.37;
        let m_per_deg_lon = m_per_deg_lat * lat0.to_radians().cos();
        let build = |north_m: f64, east_m: f64, offset_m: f64| -> Vec<GpsPoint> {
            (0..=120)
                .map(|i| {
                    let f = i as f64 / 120.0;
                    GpsPoint::new(
                        lat0 + f * north_m / m_per_deg_lat,
                        8.55 + (f * east_m + offset_m) / m_per_deg_lon,
                    )
                })
                .collect()
        };
        let headings = [(2400.0, 0.0), (2400.0, 900.0), (1500.0, 1300.0)];
        for &(north, east) in &headings {
            let line = build(north, east, 0.0);
            let mut turned = line.clone();
            turned.reverse();
            let drawn = PreparedLine::new(&line, &config).expect("a 121-point line prepares");
            let turned = PreparedLine::new(&turned, &config).expect("a 121-point line prepares");
            for offset in 0..=80 {
                let ride = build(north, east, offset as f64);
                let spans = |l: &PreparedLine| -> Vec<(u32, u32)> {
                    l.portions("ride", &ride)
                        .iter()
                        .map(|p| (p.start_index, p.end_index))
                        .collect()
                };
                assert_eq!(
                    spans(&drawn),
                    spans(&turned),
                    "a ride {offset} m east of a line heading {north} m north and {east} m east"
                );
            }
        }
    }

    /// Scenario: a line of 20 m points up a 190 m leg, then one 170 m run
    /// bending east to its far end. A ride runs about 50 m beside
    /// the leg and cuts the corner. The station 10 m short of the bend lies
    /// 50.2 m from the ride and the bend itself 49.9 m, so whether the line
    /// keeps the first depends on which end it is read from.
    /// Expected behaviour: the same passes whichever way the line is stored.
    #[test]
    fn a_bent_line_counts_the_same_passes_turned_end_for_end() {
        let config = SectionConfig::default();
        let (lat0, lng0) = (46.2_f64, 7.3_f64);
        let m_lat = 111_320.0;
        let m_lng = m_lat * lat0.to_radians().cos();
        let from_metres = |pts: &[(f64, f64)]| -> Vec<GpsPoint> {
            pts.iter()
                .map(|&(n, e)| GpsPoint::new(lat0 + n / m_lat, lng0 + e / m_lng))
                .collect()
        };
        let mut line: Vec<(f64, f64)> = (0..=9).map(|k| (k as f64 * 20.0, 0.0)).collect();
        line.push((190.0, 0.0));
        line.push((297.0, 130.0));
        let line = from_metres(&line);
        let turned: Vec<GpsPoint> = line.iter().rev().copied().collect();
        let ride = from_metres(&[
            (40.0, -26.0),
            (158.0, 51.0),
            (217.0, 49.0),
            (307.0, 39.0),
            (297.0, 128.0),
        ]);
        let drawn = track_portions("drawn", &ride, &line, &config).len();
        let back = track_portions("turned", &ride, &turned, &config).len();
        assert_eq!(
            drawn, back,
            "stored as drawn {drawn}, turned end for end {back}"
        );
    }

    /// Scenario: a ride runs a 1.2 km line end to end and carries on along
    /// the same road for another 80% of its length, half before and half
    /// after.
    /// Expected behaviour: one traversal, cut at the points nearest the
    /// line's two ends, so its distance is the section's and not the ride's.
    #[test]
    fn a_pass_overrunning_the_line_is_cut_to_its_ends() {
        let config = SectionConfig::default();
        let line = bearing_line(20.0, 0.0, 1200.0, 0.0);
        let ride = bearing_line(20.0, -480.0, 1680.0, 0.0);
        let passes = track_portions("long", &ride, &line, &config);
        assert_eq!(passes.len(), 1, "one traversal, got {passes:?}");
        let p = &passes[0];
        assert!(
            (p.distance_meters - 1200.0).abs() <= 10.0,
            "the traversal is the line's length, got {} m",
            p.distance_meters
        );
        let (s, e) = (p.start_index as usize, p.end_index as usize);
        assert!(haversine_distance(&ride[s], &line[0]) <= 10.0);
        assert!(haversine_distance(&ride[e - 1], &line[line.len() - 1]) <= 10.0);

        let reverse: Vec<GpsPoint> = ride.iter().rev().copied().collect();
        let back = track_portions("long-back", &reverse, &line, &config);
        assert_eq!(back.len(), 1, "one reverse traversal, got {back:?}");
        assert!((back[0].distance_meters - 1200.0).abs() <= 10.0);
        assert_eq!(back[0].direction, Direction::Reverse);
    }

    /// Scenario: a ride runs the first half of a line cleanly, on it, and
    /// turns off; another runs the last 60% of it.
    /// Expected behaviour: neither is a traversal, since a pass counts only
    /// when it covers the entire section.
    #[test]
    fn a_clean_pass_over_part_of_the_line_is_no_traversal() {
        let config = SectionConfig::default();
        let line = bearing_line(110.0, 0.0, 1200.0, 0.0);
        let first_half = bearing_line(110.0, -200.0, 600.0, 0.0);
        let last_part = bearing_line(110.0, 480.0, 1400.0, 0.0);
        assert!(track_portions("half", &first_half, &line, &config).is_empty());
        assert!(track_portions("part", &last_part, &line, &config).is_empty());
    }

    /// Scenario: GPS at a section's ends: one ride starts 30 m into the
    /// line, another stops 30 m short of its end.
    /// Expected behaviour: both count, since each line end lies within
    /// `GROUND_TOL_M` of the ride; one that starts 120 m in does not.
    #[test]
    fn a_pass_starting_short_of_an_end_still_counts() {
        let config = SectionConfig::default();
        let line = bearing_line(300.0, 0.0, 1200.0, 0.0);
        let late_start = bearing_line(300.0, 30.0, 1400.0, 0.0);
        let early_stop = bearing_line(300.0, -200.0, 1170.0, 0.0);
        let too_late = bearing_line(300.0, 120.0, 1400.0, 0.0);
        assert_eq!(track_portions("late", &late_start, &line, &config).len(), 1);
        assert_eq!(
            track_portions("early", &early_stop, &line, &config).len(),
            1
        );
        assert!(track_portions("too-late", &too_late, &line, &config).is_empty());
    }

    /// Scenario: a ride runs a line up and back three times, turning at
    /// each of its ends with no ground beyond them.
    /// Expected behaviour: six traversals, one per leg, each from end to
    /// end, since a return leg reaches the end it turned at.
    #[test]
    fn a_return_from_a_turn_at_the_line_end_counts() {
        let config = SectionConfig::default();
        let line = bearing_line(0.0, 0.0, 800.0, 0.0);
        let back: Vec<GpsPoint> = line.iter().rev().copied().collect();
        let ride: Vec<GpsPoint> = (0..6)
            .flat_map(|leg| {
                if leg % 2 == 0 {
                    line.clone()
                } else {
                    back.clone()
                }
            })
            .collect();
        let passes = track_portions("repeats", &ride, &line, &config);
        assert_eq!(passes.len(), 6, "{passes:?}");
        for p in &passes {
            assert!((p.distance_meters - 800.0).abs() <= 10.0, "{p:?}");
        }
    }

    #[test]
    fn test_moving_median() {
        // Basic smoothing test
        let values = vec![0, 1, 5, 2, 3, 4, 8, 5, 6];
        let result = moving_median(&values, 5);
        // Middle values should be smoothed; the spike at index 2 (5) should be reduced
        assert_eq!(result[0], 1); // median of [0, 1, 5] = 1
        assert!(result[2] <= 3); // spike at 5 smoothed down
    }

    #[test]
    fn test_linear_turning_points() {
        // Simulate forward then reverse: indices go 0→49 then 49→0
        let mut smoothed = Vec::new();
        for i in 0..50 {
            smoothed.push(i);
        }
        for i in (0..50).rev() {
            smoothed.push(i);
        }

        let turns = find_linear_turning_points(&smoothed, 50);

        assert_eq!(
            turns.len(),
            1,
            "Expected 1 turning point, got {}",
            turns.len()
        );
        // Turning point should be near index 49 (the peak)
        assert!(
            turns[0] >= 45 && turns[0] <= 55,
            "Turning point at {} should be near the peak",
            turns[0]
        );
    }

    /// A track that follows the reference for `near` points, then leaves it.
    fn track_then_far(reference: &[GpsPoint], far: usize) -> Vec<GpsPoint> {
        let mut track: Vec<GpsPoint> = reference.to_vec();
        for k in 0..far {
            track.push(GpsPoint::new(45.01 + k as f64 * 0.0001, 7.01));
        }
        track
    }

    #[test]
    fn run_end_is_exclusive_whether_it_closes_mid_track_or_at_the_end() {
        let reference = make_linear_reference(10);
        let at_end =
            find_all_track_portions_with_gap(&track_then_far(&reference, 0), &reference, 30.0, 3);
        let mid_track =
            find_all_track_portions_with_gap(&track_then_far(&reference, 6), &reference, 30.0, 3);
        assert_eq!(at_end.len(), 1);
        assert_eq!((at_end[0].0, at_end[0].1), (0, 10));
        assert_eq!(mid_track.len(), 1);
        assert_eq!((mid_track[0].0, mid_track[0].1), (0, 10));
    }

    #[test]
    fn run_end_includes_last_near_point_for_a_gap_within_tolerance_at_the_end() {
        let reference = make_linear_reference(10);
        let trailing =
            find_all_track_portions_with_gap(&track_then_far(&reference, 2), &reference, 30.0, 3);
        assert_eq!((trailing[0].0, trailing[0].1), (0, 10));
    }
}
