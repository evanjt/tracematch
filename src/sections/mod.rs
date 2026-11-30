//! # Section Detection
//!
//! Detects frequently travelled sections from full GPS tracks. The detector
//! is the Unified cut in `unified.rs`: every track of a sport is rasterised
//! into a coverage grid of ~100 m cells, adjacent cells with near-identical
//! traffic are joined into corridor stretches, and a boundary between two
//! stretches survives only where the diverging branch is itself a section.
//! A section's polyline is the medoid activity's own points, never an average
//! of several tracks. The module doc of `unified.rs` states each rule and the
//! function that applies it.

mod consensus;
mod fasthash;
mod grid;
mod identity;
pub mod interestingness;
mod medoid;
mod naming;
mod overlap;
mod portions;
mod rtree;
mod traces;
mod unified;

use crate::GpsPoint;
use crate::matching::calculate_route_distance;
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, HashSet};

// Re-export internal utilities for use across submodules
pub(crate) use consensus::compute_consensus_polyline;
pub use consensus::{ConsensusResult, TraceKey};
pub use interestingness::{
    Candidate as RankCandidate, Enrichment, Member as RankMember, Outing as RankOuting,
    RankFeatures, SectionClass, Traversal as RankTraversal, enrich, max_sustained_grade, rank,
    rank_features, score_features,
};
pub(crate) use medoid::{
    MedoidCtx, MedoidFresh, MedoidMemo, compute_stability, select_medoid_with,
};
pub use overlap::{FullTrackOverlap, OverlapCluster};
pub(crate) use portions::compute_activity_portions;
pub use portions::{
    PreparedLine, find_all_track_portions, find_all_track_portions_with_gap, line_match_cell_m,
    track_portions,
};
pub use rtree::{IndexedPoint, build_rtree};
pub use traces::{
    extract_activity_passes, extract_activity_trace, extract_all_activity_traces,
    longest_pass_per_activity,
};
// Assign-once identity + hysteresis: pure decision layer over the churny
// batch catalogue. tracematch decides which candidate inherits which prior id;
// the engine owns the id strings and the persistence.
pub use identity::{
    ANCHOR_CELL_M, CARRY_COVERAGE, CandidateFate, CandidateResolution, CandidateSection, DEFAULT_K,
    Decision, GROUND_TOL_M, HysteresisParams, HysteresisState, IdentityParams, IdentityPlan,
    PendingChange, PriorSection, RECUT_AGREEMENT, RetireReason, Retirement, StepOutcome,
    earth_cell, identity_plans_run, mutual_overlap, plan_identity, plan_identity_tuned,
    section_heart, shares_ground,
};
// Named-corridor resolution scoring: the pure layer decides
// which visible section carries a name; the engine owns intent storage and
// SQL.
pub use naming::{
    CORE_FLOOR_M, CORE_TRIM_FRAC, COVERAGE_TIE, DIRECTION_TOL_DEG, NamedCandidate, NamedScore,
    OFFSET_CEILING_M, PART_FLOOR, coverage_and_offset, score_named_candidate, select_candidate,
    split_direction, trim_core,
};

#[cfg(feature = "counters")]
#[doc(hidden)]
pub use unified::FoldWork;
pub use unified::{
    BoundaryReason, BoundaryRecord, CLUSTER_GAP_M, ClusterFootprint, Detection, FoldStopped,
    IncrementalResult, POOLED_SPORT, SectionEvidenceCache, SectionGeometryChange,
    SectionMergedAway, SectionUpdatePolicy, Tunables, bbox_of, clamped_divergence,
    cluster_cell_size, clusters_touched_by, confirmed_lift_spans_tuned, detect_sections,
    detect_sections_dated, detect_sections_explained, detect_sections_incremental,
    detect_sections_incremental_cached_with_policy, detect_sections_incremental_dated,
    detect_sections_incremental_observed, detect_sections_tuned, lift_spans, lift_spans_tuned,
    pool_for_fold, required_visits_for_length, same_traffic_share, self_pass_penalty,
};

/// Scale name for multi-scale section detection
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
#[derive(Default)]
pub enum ScaleName {
    Short,
    #[default]
    Medium,
    Long,
    ExtraLong,
    UltraLong,
    Optimized,
}

impl ScaleName {
    pub fn as_str(&self) -> &'static str {
        match self {
            ScaleName::Short => "short",
            ScaleName::Medium => "medium",
            ScaleName::Long => "long",
            ScaleName::ExtraLong => "extra_long",
            ScaleName::UltraLong => "ultra_long",
            ScaleName::Optimized => "optimized",
        }
    }
}

impl std::fmt::Display for ScaleName {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.as_str())
    }
}

impl std::str::FromStr for ScaleName {
    type Err = ();
    fn from_str(s: &str) -> std::result::Result<Self, Self::Err> {
        match s.to_lowercase().as_str() {
            "short" => Ok(ScaleName::Short),
            "medium" => Ok(ScaleName::Medium),
            "long" => Ok(ScaleName::Long),
            "extra_long" | "extralong" => Ok(ScaleName::ExtraLong),
            "ultra_long" | "ultralong" => Ok(ScaleName::UltraLong),
            "optimized" => Ok(ScaleName::Optimized),
            _ => Ok(ScaleName::Medium),
        }
    }
}

/// Configuration for section detection
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct SectionConfig {
    /// Maximum distance between tracks to consider overlapping (meters)
    pub proximity_threshold: f64,
    /// Minimum overlap length to consider a section (meters)
    pub min_section_length: f64,
    /// Maximum section length (meters) - prevents sections from becoming full routes
    pub max_section_length: f64,
    /// Minimum number of activities that must share an overlap
    pub min_activities: u32,
    /// Fraction of outgoing traffic an exit must carry to count as
    /// "significant" for divergence-point detection. Default 0.15 (15%).
    #[serde(default = "default_divergence_threshold")]
    pub divergence_threshold: f64,
    /// Detect over one pool rather than one per sport, so a road two
    /// sports share carries the traversals of both. The
    /// sport label is derived from the traversals after the cut.
    #[serde(default = "default_pool_sports")]
    pub pool_sports: bool,
}

fn default_divergence_threshold() -> f64 {
    0.15
}
fn default_pool_sports() -> bool {
    true
}

impl Default for SectionConfig {
    fn default() -> Self {
        Self {
            // Tuned for consumer fitness data: GPS noise is higher than research-grade tracks
            // and per-user activity counts are sparse, so defaults are deliberately permissive.
            // Override via SectionConfig { ..Default::default() } for stricter scenarios.
            proximity_threshold: 200.0,
            min_section_length: 150.0,
            max_section_length: 200_000.0,
            min_activities: 2,
            divergence_threshold: default_divergence_threshold(),
            pool_sports: default_pool_sports(),
        }
    }
}

/// Each activity's portion of a section (for pace comparison)
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct SectionPortion {
    /// Activity ID
    #[serde(alias = "activity_id")]
    pub activity_id: String,
    /// Start index into the activity's FULL GPS track
    #[serde(alias = "start_index")]
    pub start_index: u32,
    /// End index into the activity's FULL GPS track
    #[serde(alias = "end_index")]
    pub end_index: u32,
    /// Distance of this portion in meters
    #[serde(alias = "distance_meters")]
    pub distance_meters: f64,
    /// Direction relative to representative
    pub direction: crate::Direction,
}

/// A frequently-traveled section with adaptive consensus representation
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct FrequentSection {
    /// Unique section ID
    pub id: String,
    /// Custom name (user-defined, None if not set)
    pub name: Option<String>,
    /// Sport type ("Run", "Ride", etc.)
    #[serde(alias = "sport_type")]
    pub sport_type: String,
    /// The section's line: the medoid activity's own points, never an
    /// average of several tracks
    pub polyline: Vec<GpsPoint>,
    /// Which activity provided the initial representative polyline (medoid)
    #[serde(alias = "representative_activity_id")]
    pub representative_activity_id: String,
    /// Half-open range into the representative's track that `polyline` was
    /// sliced from. `None` for an averaged line, which is a slice of nothing.
    #[serde(default, alias = "representative_range")]
    pub representative_range: Option<(u32, u32)>,
    /// Whether `polyline` reads `representative_range` backwards, which it
    /// does when the line was turned to face the way most passes ride.
    #[serde(default)]
    pub representative_reversed: bool,
    /// All activity IDs that traverse this section
    #[serde(alias = "activity_ids")]
    pub activity_ids: Vec<String>,
    /// Each activity's portion (start/end indices, distance, direction)
    #[serde(alias = "activity_portions")]
    pub activity_portions: Vec<SectionPortion>,
    /// Number of times traversed
    #[serde(alias = "visit_count")]
    pub visit_count: u32,
    /// Section length in meters
    #[serde(alias = "distance_meters")]
    pub distance_meters: f64,
    /// Pre-computed GPS traces for each activity's overlapping portion
    /// Key is activity ID, value is the GPS points within proximity of section
    #[serde(alias = "activity_traces")]
    pub activity_traces: HashMap<String, Vec<GpsPoint>>,
    /// Confidence score (0.0-1.0) from how many other passes observed the
    /// line and how tightly they lie on it
    pub confidence: f64,
    /// Number of passes measured against the line, the medoid's own excluded
    #[serde(alias = "observation_count")]
    pub observation_count: u32,
    /// Mean distance (metres) of the other passes from the line
    /// Lower spread = more consistent track alignment
    #[serde(alias = "average_spread")]
    pub average_spread: f64,
    /// Per-point observation density (how many other passes reach each point)
    /// Used for detecting high-traffic portions that should become separate sections
    #[serde(alias = "point_density")]
    pub point_density: Vec<u32>,
    /// Scale at which this section was detected
    pub scale: Option<ScaleName>,

    /// Whether this section was user-defined (prevents automatic updates)
    #[serde(alias = "is_user_defined")]
    pub is_user_defined: bool,

    /// How well the representative pass aligns with the weighted centroid of
    /// the other passes (0.0-1.0). 1.0 = perfect alignment, 0.0 = maximum
    /// deviation. Computed as
    /// 1.0 - (amd_to_centroid / proximity_threshold).clamp(0.0, 1.0)
    #[serde(default)]
    pub stability: f64,

    /// Elevation gain (m) over the representative slice, hysteresis
    /// accumulated; None when the slice lacks elevation coverage.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub elevation_gain_m: Option<f64>,

    /// Net grade (%) over the representative slice; None with
    /// `elevation_gain_m`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub avg_grade_percent: Option<f64>,

    /// Profile and shape off the emitted slice: loss, steepest sustained
    /// grade, straightness, class and the lift flag. The gain and net
    /// grade above are the same numbers, kept where older readers look.
    #[serde(default)]
    pub enrichment: interestingness::Enrichment,

    /// Ranking features and score within the catalogue this section was
    /// last ranked in; None until a rank has run.
    #[serde(default)]
    pub rank: Option<interestingness::RankFeatures>,

    /// Number of times this section has been recalibrated
    #[serde(default = "default_version")]
    pub version: u32,

    /// ISO timestamp of last recalibration (reference change or consensus update)
    #[serde(alias = "updated_at")]
    pub updated_at: Option<String>,

    /// ISO timestamp when section was created
    #[serde(alias = "created_at")]
    pub created_at: Option<String>,
}

fn default_version() -> u32 {
    1
}

/// The label of a section no activity in `sport_types` traverses.
pub(crate) const UNKNOWN_SPORT: &str = "Unknown";

/// Consecutive off-line points a trace tolerates before it breaks: GPS
/// noise, not a departure. Shared by every track-against-line scan so the
/// unit (points, never metres) cannot drift between them.
pub const TRACK_GAP_POINTS: usize = 3;

/// Pick the most-common sport among the given activities.
///
/// Sections can contain activities from multiple sports (e.g., a road
/// traversed by both cyclists and runners). The section's `sport_type`
/// field carries the dominant one for display; the UI reads
/// `activity_ids` to render per-sport filter chips.
pub fn dominant_sport(activity_ids: &[String], sport_types: &HashMap<String, String>) -> String {
    let mut counts: HashMap<&str, u32> = HashMap::new();
    for id in activity_ids {
        if let Some(s) = sport_types.get(id) {
            *counts.entry(s.as_str()).or_insert(0) += 1;
        }
    }
    // Ties resolve on the sport name, so the label never depends on map order.
    counts
        .into_iter()
        .max_by(|a, b| a.1.cmp(&b.1).then_with(|| b.0.cmp(a.0)))
        .map(|(s, _)| s.to_string())
        .unwrap_or_else(|| UNKNOWN_SPORT.to_string())
}

/// Turn one overlap cluster into a section, picking the medoid through a memo (see
/// [`MedoidMemo`]), the pair scores it computed left in `fresh`.
/// `count_portions` false leaves `activity_portions` empty and
/// `visit_count` at the outing count, for a caller that replaces both.
#[allow(clippy::too_many_arguments)]
pub(crate) fn process_cluster_with(
    idx: usize,
    cluster: OverlapCluster,
    sport_type: &str,
    track_map: &HashMap<&str, &[GpsPoint]>,
    config: &SectionConfig,
    scale_name: Option<ScaleName>,
    medoid: Option<MedoidCtx<'_>>,
    fresh: &mut MedoidFresh,
    count_portions: bool,
) -> Option<FrequentSection> {
    // Select medoid - an ACTUAL GPS trace (resolved from track_map via index ranges)
    let (representative_id, representative_polyline) =
        select_medoid_with(&cluster, track_map, medoid, fresh);

    if representative_polyline.is_empty() {
        return None;
    }

    let distance_meters = calculate_route_distance(&representative_polyline);

    // Filter by max length - sections shouldn't be whole routes
    if distance_meters > config.max_section_length {
        return None;
    }

    // A valid LineString needs at least 2 points, and a section a minimum length
    if representative_polyline.len() < 2 || distance_meters < config.min_section_length {
        return None;
    }

    // Compute activity portions for pace comparison
    let activity_portions = if count_portions {
        compute_activity_portions(&representative_polyline, track_map, config)
    } else {
        Vec::new()
    };

    // The line is the medoid's own slice, never an average of the passes.
    // The other passes only measure how tightly the ground agrees with it:
    // the medoid's own pass sits at zero distance from every point of its
    // slice, so it is left out of the measurement rather than counted as a
    // perfect observation. Sorted, since the measurement reads the passes in
    // order and `HashSet` iteration is randomised.
    let activity_id_vec: Vec<String> = {
        let mut v: Vec<String> = cluster.activity_ids.iter().cloned().collect();
        v.sort();
        v
    };
    let reference_points: HashSet<(u64, u64)> = representative_polyline
        .iter()
        .map(|p| (p.latitude.to_bits(), p.longitude.to_bits()))
        .collect();
    let other_passes: Vec<Vec<GpsPoint>> =
        extract_all_activity_traces(&activity_id_vec, &representative_polyline, track_map)
            .into_iter()
            .filter(|((id, _), pass)| {
                *id != representative_id
                    || !pass.iter().any(|p| {
                        reference_points.contains(&(p.latitude.to_bits(), p.longitude.to_bits()))
                    })
            })
            .map(|(_, pass)| pass)
            .collect();

    let agreement = compute_consensus_polyline(
        &representative_polyline,
        &other_passes,
        config.proximity_threshold,
    );

    // Count activity_ids before moving
    let activity_count = cluster.activity_ids.len();

    // A visit is a pass over the ground, not an outing. `activity_portions`
    // holds every traversal and is what the junction table stores. Support
    // is judged separately, on outings and calendar days.
    let visit_count = if activity_portions.is_empty() {
        activity_count as u32
    } else {
        activity_portions.len() as u32
    };

    // Stability of the chosen pass against the other passes' weighted
    // centroid. The line is that pass's own slice, so measuring it against
    // the line would read 1.0 by construction.
    // With no observation anywhere the centroid is the reference copied, which
    // would read as perfect agreement.
    let stability = if agreement.point_density.iter().any(|&d| d > 0) {
        compute_stability(
            &representative_polyline,
            &agreement.polyline,
            config.proximity_threshold,
        )
    } else {
        0.0
    };

    Some(FrequentSection {
        id: format!("sec_{}_{}", sport_type.to_lowercase(), idx),
        name: None,
        sport_type: sport_type.to_string(),
        polyline: representative_polyline,
        representative_activity_id: representative_id,
        representative_range: None,
        representative_reversed: false,
        // The section's POPULATION, from discovery. Rule 8 leans on it:
        // two lines on the same ground are duplicates only when the same
        // users travel both, so the other bank of a river stays its own
        // corridor. Traversals of the line live in `activity_portions` and
        // are a wider set.
        activity_ids: {
            let mut ids: Vec<String> = cluster.activity_ids.into_iter().collect();
            ids.sort();
            ids
        },
        activity_portions,
        visit_count,
        distance_meters,
        // Lazy activity_traces: empty during detection, populated on-demand
        activity_traces: HashMap::new(),
        confidence: agreement.confidence,
        observation_count: agreement.observation_count,
        average_spread: agreement.average_spread,
        point_density: agreement.point_density,
        scale: scale_name,
        is_user_defined: false,
        stability,
        elevation_gain_m: None,
        avg_grade_percent: None,
        version: 1,
        updated_at: None,
        created_at: None,
        enrichment: Default::default(),
        rank: None,
    })
}

#[cfg(test)]
mod dominant_sport_tests {
    use super::*;

    fn sport_map(pairs: &[(&str, &str)]) -> HashMap<String, String> {
        pairs
            .iter()
            .map(|(id, sport)| (id.to_string(), sport.to_string()))
            .collect()
    }

    #[test]
    fn two_way_tie_resolves_on_sport_name_regardless_of_input_order() {
        let sport_types =
            sport_map(&[("a1", "Run"), ("a2", "Ride"), ("a3", "Run"), ("a4", "Ride")]);

        let orderings = [
            ["a1", "a2", "a3", "a4"],
            ["a2", "a1", "a4", "a3"],
            ["a4", "a3", "a2", "a1"],
            ["a3", "a1", "a2", "a4"],
        ];

        for order in orderings {
            let ids: Vec<String> = order.iter().map(|s| s.to_string()).collect();
            assert_eq!(dominant_sport(&ids, &sport_types), "Ride");
        }
    }

    /// Every sport ties on count, so a map-order winner would land on the
    /// alphabetically-first name only by chance, in each of these sets.
    #[test]
    fn wide_ties_always_resolve_on_the_first_sport_name() {
        let sport_sets: [&[&str]; 4] = [
            &[
                "AlpineSki",
                "EBikeRide",
                "Hike",
                "Ride",
                "Rowing",
                "Run",
                "Swim",
                "VirtualRide",
                "Walk",
                "Workout",
            ],
            &[
                "Badminton",
                "Canoeing",
                "Elliptical",
                "GravelRide",
                "IceSkate",
                "Kayaking",
                "MountainBikeRide",
                "NordicSki",
                "Snowboard",
                "TrailRun",
            ],
            &[
                "Handcycle",
                "InlineSkate",
                "Kitesurf",
                "RockClimbing",
                "Sail",
                "Skateboard",
                "Snowshoe",
                "StandUpPaddling",
                "Surfing",
                "Velomobile",
            ],
            &[
                "Crossfit",
                "Golf",
                "Pilates",
                "Racquetball",
                "Soccer",
                "Squash",
                "TableTennis",
                "Tennis",
                "WeightTraining",
                "Yoga",
            ],
        ];

        for sports in sport_sets {
            let mut sorted: Vec<&str> = sports.to_vec();
            sorted.sort_unstable();
            let expected = sorted[0].to_string();

            let mut sport_types = HashMap::new();
            let mut ids = Vec::new();
            for (i, sport) in sports.iter().enumerate() {
                for visit in 0..2 {
                    let id = format!("a{i}-{visit}");
                    sport_types.insert(id.clone(), sport.to_string());
                    ids.push(id);
                }
            }

            assert_eq!(dominant_sport(&ids, &sport_types), expected);
            ids.reverse();
            assert_eq!(dominant_sport(&ids, &sport_types), expected);
        }
    }

    #[test]
    fn majority_sport_wins() {
        let sport_types = sport_map(&[("a1", "Ride"), ("a2", "Run"), ("a3", "Run")]);
        let ids: Vec<String> = ["a1", "a2", "a3"].iter().map(|s| s.to_string()).collect();
        assert_eq!(dominant_sport(&ids, &sport_types), "Run");
    }

    #[test]
    fn unknown_when_no_sports_are_known() {
        assert_eq!(dominant_sport(&[], &HashMap::new()), "Unknown");
    }
}

#[cfg(test)]
mod process_cluster_tests {
    use super::*;

    fn process_cluster(
        idx: usize,
        cluster: OverlapCluster,
        sport_type: &str,
        track_map: &HashMap<&str, &[GpsPoint]>,
        config: &SectionConfig,
        scale_name: Option<ScaleName>,
    ) -> Option<FrequentSection> {
        process_cluster_with(
            idx,
            cluster,
            sport_type,
            track_map,
            config,
            scale_name,
            None,
            &mut MedoidFresh::default(),
            true,
        )
    }

    const METRE_DEG: f64 = 1.0 / 111_000.0;

    /// A straight eastward line of 150 points, ~1.1 km, shifted north by
    /// `north_m` metres.
    fn line(north_m: f64) -> Vec<GpsPoint> {
        (0..150)
            .map(|i| {
                GpsPoint::with_elevation(46.5 + north_m * METRE_DEG, 6.6 + (i as f64) * 1e-4, 400.0)
            })
            .collect()
    }

    /// The reference pass plus one pass 10 m either side of it.
    #[test]
    fn line_is_the_medoid_slice_and_spread_skips_its_own_pass() {
        let middle = line(0.0);
        let north = line(10.0);
        let south = line(-10.0);
        let track_map: HashMap<&str, &[GpsPoint]> = [
            ("middle", middle.as_slice()),
            ("north", north.as_slice()),
            ("south", south.as_slice()),
        ]
        .into_iter()
        .collect();

        let full = (0, middle.len());
        let cluster = OverlapCluster {
            overlaps: ["north", "south"]
                .iter()
                .map(|other| FullTrackOverlap {
                    activity_a: "middle".to_string(),
                    activity_b: other.to_string(),
                    range_a: full,
                    range_b: full,
                })
                .collect(),
            activity_ids: ["middle", "north", "south"]
                .iter()
                .map(|s| s.to_string())
                .collect::<HashSet<_>>(),
        };

        let section = process_cluster(
            0,
            cluster,
            "Ride",
            &track_map,
            &SectionConfig::default(),
            None,
        )
        .expect("the cluster yields a section");

        assert_eq!(section.representative_activity_id, "middle");
        assert!(
            section.polyline == middle,
            "the line is the medoid's own slice"
        );
        assert!(
            (section.average_spread - 10.0).abs() < 1e-6,
            "spread is the mean over the other passes, got {}",
            section.average_spread
        );
    }

    /// A return leg 1 km north of the laps, westward, so each lap is its
    /// own pass over the ground.
    fn return_leg() -> Vec<GpsPoint> {
        (0..150)
            .rev()
            .map(|i| {
                GpsPoint::with_elevation(46.5 + 1000.0 * METRE_DEG, 6.6 + (i as f64) * 1e-4, 400.0)
            })
            .collect()
    }

    fn run(cluster: OverlapCluster, track_map: &HashMap<&str, &[GpsPoint]>) -> FrequentSection {
        process_cluster(
            0,
            cluster,
            "Ride",
            track_map,
            &SectionConfig::default(),
            None,
        )
        .expect("the cluster yields a section")
    }

    /// Scenario: one activity laps the same ground three times, 40 m north,
    /// on the line, and 40 m south. The anchor shape names lap 1 in
    /// `activity_a` of every overlap and the later laps in `activity_b`, and
    /// the middle lap is the most typical pass.
    /// Expected behaviour: stability describes the middle lap, which sits in
    /// the centre of the other two, and not lap 1, which sits 40 m off it.
    #[test]
    fn stability_is_measured_on_the_lap_chosen_as_medoid() {
        let lap_len = 150;
        let mut track = line(40.0);
        track.extend(return_leg());
        track.extend(line(0.0));
        track.extend(return_leg());
        track.extend(line(-40.0));
        let track_map: HashMap<&str, &[GpsPoint]> =
            [("laps", track.as_slice())].into_iter().collect();

        let lap = |n: usize| (2 * n * lap_len, 2 * n * lap_len + lap_len);
        let cluster = OverlapCluster {
            overlaps: [1, 2]
                .iter()
                .map(|&n| FullTrackOverlap {
                    activity_a: "laps".to_string(),
                    activity_b: "laps".to_string(),
                    range_a: lap(0),
                    range_b: lap(n),
                })
                .collect(),
            activity_ids: ["laps".to_string()].into_iter().collect(),
        };

        let section = run(cluster, &track_map);

        assert!(
            section.polyline == line(0.0),
            "the middle lap is the medoid"
        );
        assert!(
            section.stability > 0.99,
            "the medoid sits between the other laps, got {}",
            section.stability
        );
    }

    /// Scenario: the medoid is the second pass of an activity that is not the
    /// anchor. The anchor rides 40 m north; the other activity passes 40 m
    /// south and then on the line.
    /// Expected behaviour: stability is the same whichever order the overlaps
    /// arrive in, since it describes the chosen pass and not the first
    /// overlap that names its activity.
    #[test]
    fn stability_follows_the_medoid_pass_not_overlap_order() {
        let lap_len = 150;
        let anchor = line(40.0);
        let third = line(20.0);
        let mut two_pass = line(-40.0);
        two_pass.extend(return_leg());
        two_pass.extend(line(0.0));
        let track_map: HashMap<&str, &[GpsPoint]> = [
            ("anchor", anchor.as_slice()),
            ("third", third.as_slice()),
            ("two_pass", two_pass.as_slice()),
        ]
        .into_iter()
        .collect();

        let full = (0, lap_len);
        let overlaps = vec![
            FullTrackOverlap {
                activity_a: "anchor".to_string(),
                activity_b: "two_pass".to_string(),
                range_a: full,
                range_b: (0, lap_len),
            },
            FullTrackOverlap {
                activity_a: "anchor".to_string(),
                activity_b: "two_pass".to_string(),
                range_a: full,
                range_b: (2 * lap_len, 3 * lap_len),
            },
            FullTrackOverlap {
                activity_a: "anchor".to_string(),
                activity_b: "third".to_string(),
                range_a: full,
                range_b: full,
            },
        ];
        let ids: HashSet<String> = ["anchor", "third", "two_pass"]
            .iter()
            .map(|s| s.to_string())
            .collect();

        let forward = run(
            OverlapCluster {
                overlaps: overlaps.clone(),
                activity_ids: ids.clone(),
            },
            &track_map,
        );
        let mut reversed_overlaps = overlaps;
        reversed_overlaps.reverse();
        let reversed = run(
            OverlapCluster {
                overlaps: reversed_overlaps,
                activity_ids: ids,
            },
            &track_map,
        );

        assert!(
            forward.polyline == line(0.0),
            "the on-line pass is the medoid"
        );
        assert!(
            reversed.polyline == line(0.0),
            "the on-line pass is the medoid"
        );
        assert_eq!(forward.stability.to_bits(), reversed.stability.to_bits());
        assert!(
            forward.stability > 0.9,
            "the medoid sits inside the other passes, got {}",
            forward.stability
        );
    }
}
