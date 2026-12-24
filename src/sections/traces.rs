//! Activity trace extraction from GPS tracks.

#[cfg(feature = "parallel")]
use rayon::prelude::*;

use super::consensus::TraceKey;
use super::rtree::{PointIndex, build_rtree};
use crate::geo_utils::compute_bounds;
use crate::{GpsPoint, TrackView};

/// Distance threshold for considering a point "on" the section (meters)
const TRACE_PROXIMITY_THRESHOLD: f64 = 50.0;

/// Minimum points to consider a valid overlap trace
const MIN_TRACE_POINTS: usize = 3;

/// Extract every pass a GPS track makes over a section, in track order.
/// An out-and-back route yields two passes, a three-lap interval three.
/// Uses R-tree for efficient O(log n) proximity lookups.
/// Tolerates small gaps (up to 3 points) due to GPS noise.
pub fn extract_activity_passes<'t>(
    track: impl Into<TrackView<'t>>,
    section_polyline: &[GpsPoint],
    polyline_tree: &PointIndex,
) -> Vec<Vec<GpsPoint>> {
    let track = track.into();
    extract_activity_pass_ranges(track, section_polyline, polyline_tree)
        .into_iter()
        .map(|range| track.slice(range).to_vec())
        .collect()
}

/// The passes of [`extract_activity_passes`] as index ranges into `track`.
/// A pass is a contiguous run of its track, so a caller that only reads one
/// borrows the slice instead of copying it.
pub fn extract_activity_pass_ranges<'t>(
    track: impl Into<TrackView<'t>>,
    section_polyline: &[GpsPoint],
    polyline_tree: &PointIndex,
) -> Vec<std::ops::Range<usize>> {
    let track = track.into();
    if track.len() < MIN_TRACE_POINTS || section_polyline.len() < 2 {
        return Vec::new();
    }

    let threshold_m = TRACE_PROXIMITY_THRESHOLD * 1.2;
    let latitude_pad = threshold_m / 111_000.0;
    let longitude_pad =
        threshold_m / (111_000.0 * section_polyline[0].latitude.to_radians().cos().abs()).max(1.0);

    // Degree-space bounding box of the polyline, padded by the threshold at
    // the latitude the index projects with. The near-predicate below is that
    // projected distance in metres, so a track point outside this box cannot
    // be near any polyline point: four comparisons answer most points of a
    // long track without touching the R-tree.
    let bb = compute_bounds(section_polyline);
    let (lat0, lat1, lng0, lng1) = (
        bb.min_lat - latitude_pad,
        bb.max_lat + latitude_pad,
        bb.min_lng - longitude_pad,
        bb.max_lng + longitude_pad,
    );

    // Find ALL contiguous sequences of points near the section
    let mut sequences: Vec<std::ops::Range<usize>> = Vec::new();
    // Track index where the current sequence began, if one is open.
    let mut start: Option<usize> = None;
    let mut gap_count = 0;
    // One past the current sequence's last near point.
    let mut near_end = 0;
    const MAX_GAP: usize = super::TRACK_GAP_POINTS;

    for (i, point) in track.iter().enumerate() {
        let query = [point.latitude, point.longitude];

        // Use R-tree for O(log n) nearest neighbor lookup
        let is_near = point.latitude >= lat0
            && point.latitude <= lat1
            && point.longitude >= lng0
            && point.longitude <= lng1
            && polyline_tree
                .nearest(&query)
                .is_some_and(|(_, distance)| distance <= threshold_m);

        if is_near {
            gap_count = 0;
            start.get_or_insert(i);
            near_end = i + 1;
        } else {
            gap_count += 1;
            // Small gaps inside an open sequence stay in its range. A longer
            // one ends it at its last near point; the trailing gap points
            // are not part of the pass.
            if gap_count > MAX_GAP {
                if let Some(first) = start.take()
                    && near_end - first >= MIN_TRACE_POINTS
                {
                    sequences.push(first..near_end);
                }
                gap_count = 0;
                near_end = 0;
            }
        }
    }

    if let Some(first) = start
        && near_end - first >= MIN_TRACE_POINTS
    {
        sequences.push(first..near_end);
    }

    sequences
}

/// The single pass that best represents a track's run over a section:
/// the longest. Map rendering wants one line, because a LineString over
/// several passes draws a closing straight line between them.
pub fn extract_activity_trace<'t>(
    track: impl Into<TrackView<'t>>,
    section_polyline: &[GpsPoint],
    polyline_tree: &PointIndex,
) -> Vec<GpsPoint> {
    extract_activity_passes(track.into(), section_polyline, polyline_tree)
        .into_iter()
        .max_by_key(|seq| seq.len())
        .unwrap_or_default()
}

/// Extract every pass over a section for all its activities.
///
/// Returns `((activity_id, pass index), overlapping GPS points)` in
/// `activity_ids` order, passes in track order, and activities with no
/// overlap are dropped. The order is part of the contract: the consensus
/// accumulator folds these sequentially, so a caller that received a map
/// would fold in hash order and produce a different line on every run.
/// The pass index is what keeps a lapped activity's traversals distinct.
pub fn extract_all_activity_traces(
    activity_ids: &[String],
    section_polyline: &[GpsPoint],
    track_map: &std::collections::HashMap<&str, TrackView>,
) -> Vec<(TraceKey, Vec<GpsPoint>)> {
    let polyline_tree = build_rtree(section_polyline);

    // `filter_map` + `collect` into a `Vec` concatenates rayon's per-thread
    // buffers left to right, so this stays parallel and stays in source order.
    #[cfg(feature = "parallel")]
    let traces: Vec<(TraceKey, Vec<GpsPoint>)> = activity_ids
        .par_iter()
        .flat_map_iter(|activity_id| {
            passes_for(activity_id, section_polyline, &polyline_tree, track_map).into_iter()
        })
        .collect();

    #[cfg(not(feature = "parallel"))]
    let traces: Vec<(TraceKey, Vec<GpsPoint>)> = activity_ids
        .iter()
        .flat_map(|activity_id| {
            passes_for(activity_id, section_polyline, &polyline_tree, track_map)
        })
        .collect();

    traces
}

/// [`extract_all_activity_traces`] with each pass borrowed from its track.
/// Same order and keys, and no point is copied.
pub fn extract_all_activity_pass_slices<'a>(
    activity_ids: &[String],
    section_polyline: &[GpsPoint],
    track_map: &std::collections::HashMap<&str, TrackView<'a>>,
) -> Vec<(TraceKey, TrackView<'a>)> {
    let polyline_tree = build_rtree(section_polyline);
    let slices_for = |activity_id: &String| -> Vec<(TraceKey, TrackView<'a>)> {
        let Some(&track) = track_map.get(activity_id.as_str()) else {
            return Vec::new();
        };
        extract_activity_pass_ranges(track, section_polyline, &polyline_tree)
            .into_iter()
            .filter(|range| !range.is_empty())
            .enumerate()
            .map(|(i, range)| ((activity_id.clone(), i as u32), track.slice(range)))
            .collect()
    };

    #[cfg(feature = "parallel")]
    let slices = activity_ids
        .par_iter()
        .flat_map_iter(|id| slices_for(id).into_iter())
        .collect();

    #[cfg(not(feature = "parallel"))]
    let slices = activity_ids.iter().flat_map(slices_for).collect();

    slices
}

fn passes_for(
    activity_id: &str,
    section_polyline: &[GpsPoint],
    polyline_tree: &PointIndex,
    track_map: &std::collections::HashMap<&str, TrackView>,
) -> Vec<(TraceKey, Vec<GpsPoint>)> {
    let Some(&track) = track_map.get(activity_id) else {
        return Vec::new();
    };
    extract_activity_passes(track, section_polyline, polyline_tree)
        .into_iter()
        .filter(|pass| !pass.is_empty())
        .enumerate()
        .map(|(i, pass)| ((activity_id.to_string(), i as u32), pass))
        .collect()
}

/// Collapse per-pass traces to one line per activity, the longest pass.
/// For callers that draw a single line and cannot show laps separately.
pub fn longest_pass_per_activity(
    traces: Vec<(TraceKey, Vec<GpsPoint>)>,
) -> Vec<(String, Vec<GpsPoint>)> {
    let mut best: Vec<(String, Vec<GpsPoint>)> = Vec::new();
    for ((activity_id, _), pass) in traces {
        match best.iter_mut().find(|(id, _)| *id == activity_id) {
            Some((_, held)) if held.len() < pass.len() => *held = pass,
            Some(_) => {}
            None => best.push((activity_id, pass)),
        }
    }
    best
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sections::rtree::build_rtree;

    fn line(from: f64, to: f64) -> Vec<GpsPoint> {
        let step = if to >= from { 0.0001 } else { -0.0001 };
        let count = ((to - from) / step).round() as i64;
        (0..=count)
            .map(|i| GpsPoint {
                latitude: from + step * i as f64,
                longitude: 7.0,
                elevation: None,
            })
            .collect()
    }

    #[test]
    fn an_out_and_back_track_contributes_two_passes() {
        let section = line(46.0, 46.005);
        let mut track = line(46.0, 46.006);
        track.extend(line(46.006, 45.999));
        let tree = build_rtree(&section);

        let passes = extract_activity_passes(&track, &section, &tree);
        assert_eq!(passes.len(), 2, "an out and back crosses the section twice");

        let track_map = std::collections::HashMap::from([("act", TrackView::from(&track))]);
        let traces = extract_all_activity_traces(&["act".to_string()], &section, &track_map);
        assert_eq!(
            traces.iter().map(|(key, _)| key.1).collect::<Vec<_>>(),
            vec![0, 1],
            "the passes must be keyed by a zero-based index"
        );
        assert_eq!(
            longest_pass_per_activity(traces).len(),
            1,
            "the collapse adapter serves callers that draw a single line"
        );
    }

    #[test]
    fn borrowed_passes_are_the_copied_passes() {
        let section = line(46.0, 46.005);
        let mut track = line(45.99, 46.006);
        track.extend(line(46.006, 45.999));
        track.extend(line(46.001, 46.004));
        let track_map = std::collections::HashMap::from([("act", TrackView::from(&track))]);
        let ids = ["act".to_string(), "missing".to_string()];

        let copied = extract_all_activity_traces(&ids, &section, &track_map);
        let borrowed = extract_all_activity_pass_slices(&ids, &section, &track_map);

        assert!(copied.len() >= 2);
        assert_eq!(copied.len(), borrowed.len());
        for ((copy_key, copy), (borrow_key, borrow)) in copied.iter().zip(&borrowed) {
            assert_eq!(copy_key, borrow_key);
            assert_eq!(*copy, borrow.to_vec());
        }
    }

    fn near_section(p: &GpsPoint, section: &[GpsPoint]) -> bool {
        section.iter().any(|s| {
            let dlat = (s.latitude - p.latitude) * 111_000.0;
            let dlng = (s.longitude - p.longitude) * 111_000.0 * 0.7;
            (dlat * dlat + dlng * dlng).sqrt() <= TRACE_PROXIMITY_THRESHOLD * 1.2
        })
    }

    #[test]
    fn a_pass_ends_at_its_last_near_point() {
        let section = line(46.0, 46.005);
        let track = line(46.0, 46.012);
        let tree = build_rtree(&section);

        let passes = extract_activity_passes(&track, &section, &tree);
        assert_eq!(passes.len(), 1);
        let last = passes[0].last().unwrap();
        assert!(
            near_section(last, &section),
            "the pass must not carry off-section points past the section's end"
        );
    }

    #[test]
    fn trailing_off_points_do_not_make_a_short_run_a_pass() {
        let section = line(46.0, 46.005);
        let mut track = line(45.98, 45.99);
        track.extend(line(46.0, 46.0).into_iter().take(1));
        track.extend(line(46.02, 46.022));
        let tree = build_rtree(&section);

        assert!(extract_activity_passes(&track, &section, &tree).is_empty());
    }

    #[test]
    fn a_short_gap_inside_a_pass_keeps_its_points() {
        let section = line(46.0, 46.005);
        let mut track = line(46.0, 46.002);
        track.push(GpsPoint {
            latitude: 46.0021,
            longitude: 7.01,
            elevation: None,
        });
        track.push(GpsPoint {
            latitude: 46.0022,
            longitude: 7.01,
            elevation: None,
        });
        track.extend(line(46.0023, 46.005));
        let tree = build_rtree(&section);

        let passes = extract_activity_passes(&track, &section, &tree);
        assert_eq!(passes.len(), 1);
        assert_eq!(passes[0].len(), track.len());
    }

    #[test]
    fn a_single_pass_track_still_yields_one_trace() {
        let section = line(46.0, 46.005);
        let track = line(45.999, 46.006);
        let tree = build_rtree(&section);
        assert_eq!(extract_activity_passes(&track, &section, &tree).len(), 1);
    }
}
