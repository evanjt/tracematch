#![allow(clippy::type_complexity)]
//! How closely a set of passes agrees with a reference line.
//!
//! For each reference point, every trace's nearest point within the
//! proximity threshold is an observation. The measurements are the mean
//! distance of those observations from the reference (`average_spread`),
//! how many traces observed each point (`point_density`), and a confidence
//! built from both.
//!
//! The polyline these functions also return is a centroid weighted by
//! 1 / (distance + 1e-6), so a trace lying on the reference outweighs every
//! other trace by about a million to one and the centroid is the reference
//! to within float drift. A section's line is never taken from it: it is
//! the medoid's own slice, and [`super::process_cluster_with`] measures the other
//! passes against that slice, leaving the medoid's own pass out.
//!
//! [`compute_consensus_polyline`] walks every trace's R-tree for every
//! reference point, so the cost is O(T × P log P) where T = traces and
//! P = reference points.

use super::rtree::build_rtree_at;
use crate::GpsPoint;
use crate::track::AsTrackView;
#[cfg(feature = "parallel")]
use rayon::prelude::*;

/// Result of consensus computation including confidence metrics
pub struct ConsensusResult {
    /// The weighted centroid of the observations, which collapses onto any
    /// trace that lies on the reference; never a section's line
    pub polyline: Vec<GpsPoint>,
    /// Confidence score (0.0-1.0)
    pub confidence: f64,
    /// Number of tracks that contributed
    pub observation_count: u32,
    /// Mean distance of the observations from the reference (metres)
    pub average_spread: f64,
    /// Per-point observation count (how many tracks contributed to each point)
    pub point_density: Vec<u32>,
}

/// Measure how closely `all_traces` agree with `reference`: spread, per-point
/// density and confidence. The returned polyline is the weighted centroid the
/// module doc describes, and no section line is taken from it.
///
/// The passes are measured one at a time, each with an index of its own that
/// is dropped before the next is built, so the heap holds one pass's index
/// rather than every pass's. Each reference point's sums are added in pass
/// order, so the result is the same bits whatever the pool.
pub fn compute_consensus_polyline<T>(
    reference: &[GpsPoint],
    all_traces: &[T],
    proximity_threshold: f64,
) -> ConsensusResult
where
    T: AsTrackView + Sync,
{
    if reference.is_empty() || all_traces.is_empty() {
        return ConsensusResult {
            polyline: reference.to_vec(),
            confidence: 0.0,
            observation_count: 0,
            average_spread: 0.0,
            point_density: vec![0; reference.len()],
        };
    }

    let reference_latitude = reference[0].latitude;
    let epsilon = 0.000001; // Small constant to avoid division by zero

    // One reference point's running sums over the passes measured so far.
    #[derive(Clone, Default)]
    struct Accumulator {
        weighted_lat: f64,
        weighted_lng: f64,
        weighted_elev: f64,
        total_weight: f64,
        elev_weight: f64,
        distance_sum: f64,
        observation_count: u32,
    }

    struct PointResult {
        point: GpsPoint,
        density: u32,
        spread_sum: f64,
        observations: u32,
    }

    let mut accumulators = vec![Accumulator::default(); reference.len()];

    for trace in all_traces {
        let trace = trace.as_view();
        let tree = build_rtree_at(trace, reference_latitude);
        let add_pass = |(acc, ref_point): (&mut Accumulator, &GpsPoint)| {
            let ref_coords = [ref_point.latitude, ref_point.longitude];
            if let Some((nearest_index, dist_meters)) = tree.nearest(&ref_coords)
                && dist_meters <= proximity_threshold
            {
                let trace_point = trace.at(nearest_index);
                let weight = 1.0 / (dist_meters + epsilon);

                acc.weighted_lat += trace_point.latitude * weight;
                acc.weighted_lng += trace_point.longitude * weight;
                acc.total_weight += weight;
                acc.distance_sum += dist_meters;
                acc.observation_count += 1;

                if let Some(elev) = trace_point.elevation {
                    acc.weighted_elev += elev * weight;
                    acc.elev_weight += weight;
                }
            }
        };

        #[cfg(feature = "parallel")]
        accumulators
            .par_iter_mut()
            .zip(reference.par_iter())
            .for_each(add_pass);

        #[cfg(not(feature = "parallel"))]
        accumulators
            .iter_mut()
            .zip(reference.iter())
            .for_each(add_pass);
    }

    let to_result = |(acc, ref_point): (&Accumulator, &GpsPoint)| -> PointResult {
        if acc.total_weight > 0.0 {
            let consensus_elev = if acc.elev_weight > 0.0 {
                Some(acc.weighted_elev / acc.elev_weight)
            } else {
                ref_point.elevation
            };
            PointResult {
                point: GpsPoint {
                    latitude: acc.weighted_lat / acc.total_weight,
                    longitude: acc.weighted_lng / acc.total_weight,
                    elevation: consensus_elev,
                },
                density: acc.observation_count,
                spread_sum: acc.distance_sum / acc.observation_count as f64,
                observations: acc.observation_count,
            }
        } else {
            PointResult {
                point: *ref_point,
                density: 0,
                spread_sum: 0.0,
                observations: 0,
            }
        }
    };
    let point_results: Vec<PointResult> = accumulators
        .iter()
        .zip(reference.iter())
        .map(to_result)
        .collect();

    // Reduce results
    let mut consensus_points = Vec::with_capacity(reference.len());
    let mut point_density = Vec::with_capacity(reference.len());
    let mut total_spread = 0.0;
    let mut total_point_observations = 0u32;
    let mut observed_points = 0usize;

    for result in point_results {
        consensus_points.push(result.point);
        point_density.push(result.density);
        total_spread += result.spread_sum;
        total_point_observations += result.observations;
        if result.observations > 0 {
            observed_points += 1;
        }
    }

    // Compute overall metrics
    let observation_count = all_traces.len() as u32;
    let average_spread = if total_point_observations > 0 {
        total_spread / (observed_points as f64)
    } else {
        proximity_threshold // Default to max threshold if no observations
    };

    // Confidence based on observation count and spread
    // More observations + tighter spread = higher confidence
    let obs_factor = (observation_count as f64).min(10.0) / 10.0; // Saturates at 10 observations
    let spread_factor = 1.0 - (average_spread / proximity_threshold).min(1.0); // Lower spread = higher factor
    let confidence = (obs_factor * 0.5 + spread_factor * 0.5).clamp(0.0, 1.0);

    ConsensusResult {
        polyline: consensus_points,
        confidence,
        observation_count,
        average_spread,
        point_density,
    }
}

/// One traversal: the activity and its zero-based pass over the section.
pub type TraceKey = (String, u32);

#[cfg(test)]
mod tests {
    use super::*;

    fn point(latitude: f64, longitude: f64) -> GpsPoint {
        GpsPoint {
            latitude,
            longitude,
            elevation: None,
        }
    }

    /// Reference points 1.1 km apart, so each trace point has one nearest neighbour.
    fn reference() -> Vec<GpsPoint> {
        (0..4).map(|i| point(46.0 + i as f64 * 0.01, 6.0)).collect()
    }

    /// 0.0005 degrees of latitude is about 55.6 m; 0.00036 is about 40 m.
    const OFFSET_40_M: f64 = 0.00036;

    #[test]
    fn spread_is_the_mean_over_observed_reference_points_only() {
        let reference = reference();
        let trace = vec![
            point(46.0 + OFFSET_40_M, 6.0),
            point(46.01 + OFFSET_40_M, 6.0),
        ];

        let result = compute_consensus_polyline(&reference, &[trace], 100.0);

        assert_eq!(result.point_density, vec![1, 1, 0, 0]);
        assert!(
            (result.average_spread - 40.0).abs() < 0.5,
            "spread {} should be the 40 m mean of the two observed points",
            result.average_spread
        );
    }

    #[test]
    fn spread_is_the_threshold_when_no_point_was_observed() {
        let reference = reference();
        let trace = vec![point(47.0, 7.0)];

        let result = compute_consensus_polyline(&reference, &[trace], 100.0);

        assert_eq!(result.point_density, vec![0, 0, 0, 0]);
        assert_eq!(result.average_spread, 100.0);
    }
}
