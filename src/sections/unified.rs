//! Unified section detection.
//!
//! One rule defines a section: **a maximal corridor stretch of
//! near-constant traffic composition.**
//!
//! 1. **Evidence, coverage grid.** Rasterise every track of a sport
//!    into ~100 m cells, recording the unique track set per cell and how
//!    many times each track passes through it (pass class 1 / 2 / 3+,
//!    elevation-aware so switchback legs never inflate the count).
//! 2. **Traffic partition.** Union adjacent hot cells whose track sets
//!    are mutually near-identical (both containments ≥ `1 − divergence`,
//!    with one-track slack for GPS wobble) AND whose shared tracks agree
//!    on pass class. Lateral cell braiding on one road collapses into
//!    one component; a fork splits it; so does a change in usage, a
//!    lollipop mouth (stem covered twice, loop once), an oval entrance
//!    (stem twice, oval many), the point where an out-and-back's shared
//!    ground meets a one-way variant. Composition is *who* passes and
//!    *how often*.
//! 3. **Only visible boundaries survive.** A boundary between two
//!    components survives only where the diverging branch is itself a
//!    section: it must take a significant share of the through traffic
//!    AND carry enough activities to stand alone. A cut whose branch
//!    never surfaces is invisible on the map, the corridor would stop
//!    for no reason the athlete can see. Merging can promote a branch,
//!    so this runs to a fixed point. Pass-class boundaries are exempt:
//!    a turnaround or loop mouth is a visible reason to end a section
//!    even with no third corridor there. So is a terminus: where as many
//!    activities start or stop as a branch would need to collect, the
//!    population changes and the section ends with it. Sections are disjoint by
//!    construction, no post-hoc overlap removal or splitting needed.
//! 4. **Support rule.** Adaptive visit floor by length and corpus size
//!    (`required_visits_for_length`), plus min-length.
//! 5. **Geometry, one real trace.** Each contributing activity's
//!    portion is reduced to a single pass (see [`simple_pass_range`]);
//!    `process_cluster_with` picks the medoid, takes its actual points as the
//!    polyline, and measures the other passes against them for the
//!    metadata (confidence, spread, point density). A
//!    section is always ground someone really covered, never an average
//!    and never stitched from several activities. The drawn range is
//!    the longest stretch of that pass the support floor of
//!    contributors runs end to end ([`ContributorReach::floor_stretch`]),
//!    and the ground beyond it re-enters the queue to be drawn from its
//!    own riders. A pass the floor runs no stretch of hands the line to
//!    the next clean pass that it does, then to the longest fold-free
//!    stretch of a folded one, and only when none qualifies is the
//!    candidate dropped.
//! 6. **Selection backoff.** Candidates are emitted best-first (most
//!    real usage represented) and ground already represented by an
//!    accepted polyline is never re-emitted: a candidate wholly within
//!    a cell's width of the accepted catalogue backs off, and a partly
//!    represented one is trimmed to its longest unrepresented run,
//!    standing only if that remnant still qualifies on its own
//!    ([`probe_mask`], [`unrepresented_runs`]). Nothing is merged and
//!    nothing synthetic is created, braid-lane twins simply lose to
//!    the better line, and their traversals still match it.
//!    Under-representing beats scattering near-duplicates. "Too close"
//!    needs no new constant: it is one cell (braid width, proximity/2),
//!    and deliberately planimetric, plan cells are atomic in the
//!    partition, so stacked ground never surfaces as a separate
//!    candidate here, and cross-day absolute elevation comparison is
//!    barometric drift, not signal. Geometry against polylines, not
//!    cell blobs: a loop or variant beside a corridor swings wide of
//!    the winner's line and keeps its own distinct shape.
//! 7. **Chain-coherent references.** Sections that tile one physical
//!    line (endpoints within two cells) prefer geometry cut from ONE
//!    covering activity ([`unify_chain_references`]): a fork-cut chain
//!    renders as consecutive ranges of a single real trace, joints
//!    meeting on a shared trace point instead of splices from
//!    different days. Boundaries, visits, and evidence are untouched -
//!    only the reference pick is coordinated, and never across ground
//!    no single pass actually connected.
//! 8. **Lift exclusion.** Spans a track was carried rather than
//!    travelled are excluded before they can raise a candidate
//!    ([`confirmed_lift_spans_tuned`]): sustained climb against no
//!    effort, confirmed across tracks so a single odd ascent cannot
//!    veto real ground. Elevation is required to raise a candidate at
//!    all, so this is inert on a track carrying none.
//! 9. **Reasons as data.** Every surviving boundary and every backed-off
//!    candidate records why, as a [`BoundaryRecord`] rather than a log
//!    line, so the decision is inspectable after the fact.
//!
//! Rule to function, in the order the pipeline runs them:
//!
//! | Rule | Function |
//! |------|----------|
//! | 1 evidence grid | [`build_coverage_grid`], whose build ([`build_coverage_grid_from`]) drops lift ground with [`lift_spans_tuned`] and restores confirmed ground with [`rescue_confirmed`] |
//! | 2 traffic partition | [`partition_supernodes`] (per sport or pooled via [`partition_pooled`]) |
//! | 3 visible boundaries | [`merge_non_fork_boundaries`], explained by [`explain_boundaries`] |
//! | 4 support | [`has_support`] and [`required_visits_for_length`] |
//! | 5 one real trace | [`simple_pass_range`] per member, [`render_leaf`] for the line |
//! | 6 selection backoff | the candidate loop in [`detect_for_cluster_with_grid`] |
//! | 7 chain-coherent references | [`unify_chain_references`] |
//! | 8 lift exclusion | [`lift_spans_tuned`], confirmed across tracks by [`confirmed_lift_spans_tuned`] |
//! | 9 reasons as data | [`BoundaryRecord`], filled by [`explain_boundaries`] |
//! | passes and membership | [`LineMatcher`] through [`super::portions::track_portions`] |
//!
//! The source keeps the older physical order (lift functions first, the
//! grid after); the table is the map.

use super::fasthash::{FastMap, FastSet};
use super::grid::{CellGrid, bresenham_cells, bresenham_iter, bridges, runs_in_cells};
use super::identity::{
    GROUND_TOL_M, IdentityPlan, RECUT_AGREEMENT, RetireReason, mutual_overlap, shares_ground,
};
use super::overlap::{FullTrackOverlap, OverlapCluster};
use super::{
    FrequentSection, MedoidCtx, MedoidFresh, MedoidMemo, SectionConfig, SectionPortion,
    process_cluster_with,
};
use crate::GpsPoint;
use crate::union_find::UnionFind;
use log::info;
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, HashSet};
use std::ops::ControlFlow;

/// Metres to a degree of latitude on the flat plane the detector measures in.
/// Derived as the mean WGS84 meridional degree length, 111132.954 m, rounded down.
const M_PER_DEG_LAT: f64 = 111_132.0;

/// Metres to a degree of longitude at the equator, scaled by the cosine of the latitude.
/// Derived as the WGS84 equatorial circumference, 40075017 m, over 360 (111319.49 m), rounded to the nearest ten.
const M_PER_DEG_LNG_EQUATOR: f64 = 111_320.0;

type Cell = (i32, i32);

/// Cell-keyed map and set on the fixed-seed hasher. No result is read in
/// iteration order, so the hasher is free to be the cheaper one.
type CellMap<V> = FastMap<Cell, V>;
type CellSet = FastSet<Cell>;

/// A set of track numbers on the same hasher.
type TrackSet = FastSet<u32>;

/// Points of a candidate's portions hashed at 25 m, `(track, lat, lng)`
/// per cell, the index the end clips and loop agreement read.
type PointIndex = CellMap<Vec<(u32, f64, f64)>>;

/// Deterministic digest of a line's exact coordinates and length, the
/// identity a memo keys geometry by across folds.
fn line_digest(line: &[GpsPoint], distance_meters: f64) -> u64 {
    use std::hash::{Hash, Hasher};
    let mut h = std::collections::hash_map::DefaultHasher::new();
    line.len().hash(&mut h);
    distance_meters.to_bits().hash(&mut h);
    for p in line {
        p.latitude.to_bits().hash(&mut h);
        p.longitude.to_bits().hash(&mut h);
    }
    h.finish()
}

/// Key of one contributor's support cells for one component.
#[derive(Clone, PartialEq, Eq, Hash, Serialize, Deserialize)]
struct SupportKey {
    track: u32,
    cells: u32,
    keep: Vec<(usize, usize)>,
    pass_min_bits: u64,
    ref_lat_bits: u64,
    cell_size_bits: u64,
}

/// Key of one end clip of one rendered pass: the candidate's portion set
/// (through the render key digest), the pass, and which clip.
#[derive(Clone, PartialEq, Eq, Hash, Serialize, Deserialize)]
struct ClipKey {
    render: u64,
    track: u32,
    start: usize,
    end: usize,
    min_tracks: u32,
}

/// Key of one pass's floor stretch: the candidate's portion set (through
/// the render key digest), the days its contributors ran on, the pass,
/// the opportunity count the floor scales with, and the two config
/// values it reads.
#[derive(Clone, PartialEq, Eq, Hash)]
struct FloorKey {
    render: u64,
    days: u64,
    track: u32,
    start: usize,
    end: usize,
    corpus: usize,
    min_activities: u32,
    min_len_bits: u64,
}

/// Key of one pass's self-pass penalty: the pass and the two distances
/// the penalty reads.
#[derive(Clone, PartialEq, Eq, Hash, Serialize, Deserialize)]
struct PenKey {
    track: u32,
    start: usize,
    end: usize,
    near_bits: u64,
    gap_bits: u64,
}

/// The interned number of a track id, minted on first sight.
fn track_num(leaves: &mut LeafMemos, id: &str) -> u32 {
    if let Some(&n) = leaves.track_ids.get(id) {
        return n;
    }
    let next = leaves.track_ids.len() as u32;
    leaves.track_ids.insert(id.to_string(), next);
    next
}

/// Key of one chain-reference decision: which cut of one track, if any,
/// a line adopts as its reference.
#[derive(Clone, PartialEq, Eq, Hash, Serialize, Deserialize)]
struct UnifyKey {
    line: u64,
    track: u32,
    start: usize,
    end: usize,
    cell_size_bits: u64,
    divergence_bits: u64,
}

/// Phase timers for the lab, compiled only under the `profile` feature:
/// one `PROFILE <phase> <micros>` line per measured stretch on stderr.
macro_rules! phase {
    ($label:expr, $since:expr) => {
        #[cfg(feature = "profile")]
        {
            eprintln!("PROFILE {} {}", $label, $since.elapsed().as_micros());
        }
        #[cfg(not(feature = "profile"))]
        {
            let _ = &$since;
        }
    };
}

/// One contributing activity's single-pass portion through a component:
/// (track index, start point, end point, metres).
type Portion = (usize, usize, usize, f64);

/// A candidate waiting for selection: its supernode index (`usize::MAX`
/// for salvaged ground), the supernode, its portions, its score, and the
/// indices of the boundary records that shaped it, which name the section
/// it becomes if it is emitted.
type Queued = (usize, Supernode, Vec<Portion>, f64, Vec<usize>);

/// Pass class: how many times one track passes through one cell.
/// Saturates at 3, an oval lapped 4 or 12 times reads the same.
/// Derived: three passes already separate a repeated loop from a single
/// out and back, and counting higher only re-labels the same ground.
const PASS_CLASS_MAX: u8 = 3;

/// One explained decision: why a cut between two adjacent components
/// survived, or why a candidate corridor was not emitted. Every
/// boundary has a visible reason; these records carry that reason as
/// data, in place of log lines.
#[derive(Clone, Debug, serde::Serialize)]
pub struct BoundaryRecord {
    pub latitude: f64,
    pub longitude: f64,
    /// The catalogue ids of the sections this record is about, sorted.
    /// A cut names the sections on its two sides that survived; a record
    /// that shaped one section (a trim, a support cut it stands beside, a
    /// pass end, a seam clip) names that section; a candidate that was
    /// not emitted names none, since it has no section. The coordinate
    /// says where the decision was taken, and is no key: it is measured
    /// on the evidence grid before the drawn line's ends move.
    pub section_ids: Vec<String>,
    pub reason: BoundaryReason,
}

/// The mechanism behind a [`BoundaryRecord`], with the numbers that
/// decided it. The decisions themselves live in
/// `merge_non_fork_boundaries` and the selection backoff; records
/// only report them.
#[derive(Clone, Debug, serde::Serialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum BoundaryReason {
    /// Most shared traffic crosses the join at a different pass class:
    /// a turnaround, a lollipop mouth, an oval entrance.
    UsageChange { shared: u32, mismatched: u32 },
    /// The departing traffic is collected by a section-worthy third
    /// corridor that physically meets the join.
    Fork {
        through: u32,
        needed: f64,
        branch_leavers: u32,
        /// The departing activities the branch collected, so a change at
        /// this join can name what was around it.
        branch_activity_ids: Vec<String>,
    },
    /// The candidate's own geometry already runs within a cell of the
    /// accepted catalogue: represented by the better line, not emitted.
    Backoff {
        represented: u32,
        probed: u32,
        score_metres: f64,
    },
    /// Part of the candidate ran within a cell of the accepted
    /// catalogue and was cut away; the section stands on the remnant.
    Trim {
        kept_metres: f64,
        dropped_metres: f64,
    },
    /// No contributing pass through the ground is a single traversal:
    /// a junction where every visit mills, or a lone spin with no clean
    /// line. The candidate backs off; its evidence stays and can
    /// re-emerge, like any backoff.
    NoSinglePass { best_penalty: f64, portions: u32 },
    /// A stretch of the candidate's ground was traversed by fewer of
    /// its own contributors than the support floor: a one-off spur
    /// welded to a busy corridor through the traffic gradient at their
    /// junction. The stretch is cut; the section stands on the
    /// supported remnant.
    LowSupport { floor: u32, dropped_cells: u32 },
    /// The join-local traffic halves: most of the thick side's users
    /// never reach the thin side, and their departure is the visible
    /// reason the section ends, a braid mouth rejoining wide, a
    /// popular stopping point, a corridor shedding most of its traffic
    /// at once. Rule 9's majority usage change measured as volume,
    /// where [`BoundaryReason::UsageChange`] measures it as pass class.
    TrafficCliff { thin: u32, thick: u32 },
    /// A significant share of the traffic starts or ends at the join:
    /// the activities on one side only whose own track begins or stops
    /// within its cells reach rule 3's bar, `max(divergence * through,
    /// min_activities)`, with both sides section-worthy. The ground
    /// beyond is a different population, so the section ends where
    /// they join or leave.
    Terminus {
        through: u32,
        needed: f64,
        ending: u32,
    },
    /// The redraw onto one real pass admitted fewer of the candidate's
    /// contributors than the floor that created it: the drawn line's
    /// own population is under `min_activities`, or no stretch of the
    /// pass is run end to end by as many occasions as its length needs,
    /// so what the section shows is not repeated ground. `kept` is the
    /// most that ran a stretch whole and `floor` what that stretch
    /// needed. The section is dropped and its cells go back to the
    /// orphan pool. `representative` and `range` name the pass the
    /// line was drawn from, the activity and the half-open range of its
    /// track, so the record ties to the candidate it judged. Distinct from
    /// [`BoundaryReason::LowSupport`], which cuts a thin stretch and
    /// keeps the section on the remnant.
    ///
    /// The same record names a pass left undrawn at the end of the fold:
    /// a section's riders ran a pass a section's length beyond its drawn
    /// line, enough of them to stand on their own, and a section's worth
    /// of that pass lies on the section's ground that no accepted line
    /// represents. Then `kept` meets `floor`, the pass is named by
    /// `representative` and `range`, and no section carries the record.
    /// A stretch of a section's riders' passes a section's length long, on
    /// that section's ground and further than the ground tolerance from
    /// every accepted line, is named the same way when enough riders ran
    /// it whole: the backoff reads it as represented by a line within a
    /// cell of it, so it never becomes a candidate.
    DrawnPopulation {
        kept: u32,
        floor: u32,
        representative: String,
        range: (u32, u32),
    },
    /// The section's one real pass ended here but its corridor's
    /// ground runs on. The ground beyond re-entered the candidate
    /// queue on its own merits; this record marks the seam between a
    /// section and the next link of its chain.
    PassEnd { requeued_cells: u32 },
    /// The seam pass clipped an overrunning end of this section's drawn
    /// line back to where it meets a busier neighbour. Display only: the
    /// counts were taken against the line before the clip, so this is
    /// the record of how far the line the user sees differs from the
    /// line the population was measured on.
    SeamClip {
        clipped_metres: f64,
        kept_metres: f64,
    },
    /// The redraw onto one real pass found no contributor whose pass
    /// covers the drawn line, so the candidate was dropped and its cells
    /// went back to the orphan pool. The contributors are real; what is
    /// missing is a traversal of the line the section would have shown.
    DrawnEmpty { contributors: u32 },
    /// Ground the orphan pool could not place: a remainder under the
    /// section length floor, run by at least `min_activities` riders. It
    /// was left over after the lines around it were accepted, so nothing
    /// is drawn over it and the record is the only trace of the riders'
    /// ground. `riders` is the distinct tracks that ran it.
    ShortRemainder { cells: u32, riders: u32 },
}

/// A detection outcome that carries its explanations.
pub struct Detection {
    pub sections: Vec<FrequentSection>,
    pub boundaries: Vec<BoundaryRecord>,
}

/// The detector's free constants, each documented with its meaning and
/// the evidence behind its default. Production always runs
/// [`Tunables::DEFAULT`]; [`detect_sections_tuned`] exists so
/// the validation lab can sweep each value one at a time and verify the
/// defaults sit on plateaus rather than on peaks fitted to one
/// athlete's corpus (plateau tables: unified-lab REPORT.md, A1).
///
/// Serialises camelCase with every field defaulted, so a caller can send
/// only the knobs it wants to move and the rest stay on `DEFAULT`. The
/// website's settings panel relies on that.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
#[serde(default, rename_all = "camelCase")]
pub struct Tunables {
    /// A re-arrival only counts as a new pass after this many distinct
    /// fine-cell events away: a wiggly line re-clipping a cell corner
    /// is one pass, a lap or a return leg is not. Must exceed the
    /// couple of events a wobbled line spends around one corner while
    /// staying far below a lap's event count. Plateau: catalogue
    /// byte-stable across 3-8 on both corpora.
    pub pass_away_cells: usize,
    /// Elevation separation that makes ground a different level.
    /// Re-arrivals beyond it are switchback legs stacked vertically
    /// (new ground, never a repeat pass); the single-pass cut uses the
    /// same tolerance to keep hairpin climbs uncut. Sits between GPS
    /// elevation noise (under ~10 m) and the vertical gap of stacked
    /// switchback legs (20-40 m on the validation corpora). Plateau:
    /// 10-25 m within a few points on every metric, both corpora.
    pub ele_level_tol_m: f64,
    /// Passes are counted on a subgrid this many times finer than the
    /// partition grid. Corridor cells must be coarse so lateral GPS
    /// braiding stays one corridor, but at that size a small loop's
    /// laps re-touch each cell within the away-gap and are invisible.
    /// Counting on the fine grid and aggregating each track's
    /// fine-cell classes to the partition cell by mode answers both
    /// questions at their natural scale. A resolution, not a free
    /// knob: fine cells are cell/3 ≈ 33 m at default proximity,
    /// between GPS braid noise (subgrid 4 over-cuts, stability −12
    /// points on the city corpus) and small-feature scale (subgrid 2
    /// under-resolves laps there, over-fragments the full corpus).
    /// 3 is the value that behaves on both corpora.
    pub pass_subgrid: f64,
    /// Single-pass cut: a re-entry only counts against ground last
    /// touched more than this many cell events ago, so wobbling along
    /// a cell boundary never looks like a return. Derived as
    /// `pass_window + 1`: no event inside the decision window can arm
    /// its own trigger. Plateau: 4-10 moves the catalogue ≤4% on both
    /// corpora.
    pub dwell_events: usize,
    /// Single-pass cut: how many recent cell events are inspected...
    /// Swept with `pass_needed`: 2-of-4 through 4-of-6 is byte-flat on
    /// both corpora.
    pub pass_window: usize,
    /// ...and how many of them must be re-entries before the portion
    /// is cut where the re-covering began. A majority-of-recent rule;
    /// the swept combinations (2-of-4 through 4-of-6) are flat on both
    /// corpora.
    pub pass_needed: usize,
    /// Single-pass cut: neighbourhood reach in fine cells. Reach, not
    /// cell coarseness, supplies the lateral tolerance for GPS
    /// braiding, so small features still produce enough events to be
    /// seen. One fine cell ≈ braid width (proximity/6); the minimum
    /// that absorbs braid. Reach 2 triples the lateral reach and costs
    /// 16-18% of catalogue ground on both corpora.
    pub reach: i32,
    /// Lift exclusion: window length over which ascent and
    /// straightness must be sustained. The climb-convention sustain
    /// scale (a climb, not a spike). Calibrated, with measured failure
    /// on each side: at 200 m merged spans absorb approach wobble and
    /// a cable car reads human (the 82% section resurfaces) while the
    /// steep-walk anchor is excluded; at 400 m the steep-walk anchor
    /// is lost on both corpora. Residual risk is why the velocity veto
    /// below is the robust signal wherever per-point time exists.
    pub lift_span_m: f64,
    /// Lift exclusion: minimum sustained ascent grade for a window.
    /// Measured chairlifts climb at 17-34%; steep walked ground
    /// overlaps the same range, which is why grade alone never
    /// classifies (straightness and jitter do). Working band measured
    /// at 0.18-0.26; at 0.30 the floor exceeds real lift grades and
    /// cable-car ground resurfaces. 0.18 was probed against 0.22: it
    /// flags 29 more spans (mostly real 18-21% lift rides) but its
    /// only catalogue effect is losing a real winding piste section
    /// to collateral span growth, and a straightness-by-grade scan
    /// shows the 0.22 catalogue holds no lift-like section anyway.
    /// The floor only marks ascending ground; lift lines are only
    /// ever ascended, and their sub-floor evidence forms no section.
    pub lift_min_grade: f64,
    /// Lift exclusion: minimum chord/arc straightness, for qualifying
    /// windows and for the descent-retrace rescue path. Measured lift
    /// windows: median 0.996; self-powered steep ground: median 0.73,
    /// p90 0.894. Calibrated between them: at 0.96 spans merge wobbly
    /// connectors and dilute the glide signature, at 0.985 spans trim
    /// to straight cores that dodge the jitter veto; both lose the
    /// steep-walk anchor on both corpora.
    pub lift_min_straight: f64,
    /// Lift exclusion: raw arc over smoothed arc at and above which a
    /// span moves like a human. Cabins glide (measured median 1.02,
    /// p95 1.065); every walked steep-straight climb measured, across
    /// four countries, sits at 1.053 or higher. Deliberately the
    /// highest safe value: 1.065+ starts eating real climbs on both
    /// corpora, while the cable-car gate holds all the way down to
    /// 1.02. Device-sensitive; when per-point time exists the velocity
    /// veto below is the robust signal and jitter is only the fallback
    /// for time-less tracks.
    pub jitter_human_min: f64,
    /// Lift exclusion, velocity veto: median ground speed below which a
    /// timed span is moving at human climbing pace. Every measured
    /// human span among the geometry candidates walks at 0.40-0.63 m/s;
    /// carried spans ride at 4.7-5.8 m/s and chairlifts are engineered
    /// for 2-5 m/s line speed. 1.5 m/s (5.4 km/h on >=22% ground) is
    /// above any sustainable walking pace on that grade yet under every
    /// carried system; any value in 0.7-4.6 separates the measured
    /// corpora. Paired with `lift_min_climb_mh` because elite uphill
    /// racers can reach carried GROUND speeds on moderate grades while
    /// their vertical rate stays human.
    pub lift_min_speed_ms: f64,
    /// Lift exclusion, velocity veto: vertical rate below which a timed
    /// span climbs like a human. The all-time human ceiling is the
    /// Vertical Kilometre record, ~2,190 m/h sustained for under half an
    /// hour (Fully, 2025); recreational steep hiking runs 300-900 m/h.
    /// Measured candidates: human spans 317-566 m/h, carried spans
    /// 4,400-13,900 m/h. 1,500 m/h sits 2.6x above the measured human
    /// envelope and 2.9x under the measured carried envelope. A span is
    /// declassified as human only when BOTH this and the speed floor
    /// say human; either signal alone at carried levels keeps the span.
    pub lift_min_climb_mh: f64,
    /// Lift exclusion: matching tolerance when hunting a straight
    /// descent along a lift candidate's own line (the rescue for
    /// stairs and fall-line paths that people also walk down).
    /// Plateau: 40-80 m byte-flat on both corpora.
    pub descent_match_m: f64,
    /// Geographic clustering: tracks whose bounding boxes come within
    /// this gap share one cluster, and each cluster projects onto its
    /// own reference latitude. Correctness only needs clusters farther
    /// apart than a couple of grid cells (evidence never interacts
    /// beyond ~2 x 100 m); the value sits far above that so a region's
    /// outings share one stable plane, and far below continent spacing
    /// so hemispheres never share one (a single global plane sized
    /// a 38°S corpus's east-west cells ~14% wrong against a 46°N-heavy
    /// mean, and let ground on another continent move every cell
    /// boundary at home). Within a cluster the residual scale error is
    /// tan(lat) x half-span: under 1% out to ~60 km half-spans at
    /// mid-latitudes. Swept 10-200 km: single-region corpora are
    /// byte-flat across the whole range; on the two-continent corpus
    /// the partition itself moves with the gap, which re-buckets
    /// marginal ground while core one-to-one stability stays flat at
    /// 76-80%. Derivation-anchored, never plateau-fitted: any partition
    /// change re-cuts marginals by the same mechanism that makes local
    /// projection necessary in the first place.
    pub cluster_gap_m: f64,
    /// Single-pass render guard: the largest share of a
    /// representative's points that may revisit its own earlier ground
    /// (see [`self_pass_penalty`]) before the render rejects it. The
    /// default render (longest portion, or the medoid) stands when it
    /// sits under this floor; above it, the cleanest contributing pass
    /// is rendered instead, and a candidate with no pass under the
    /// floor backs off as a junction blob. Wide margin on the review
    /// corpora: kept single passes and clean laps measure <= 0.14, a
    /// mid-line spin 0.34, a directionless junction 0.60. The plateau
    /// sweep is done; these values sit in its flat middle.
    pub self_pass_max: f64,
    /// Clean-render bar: the default render (longest portion, or the
    /// medoid) keeps its stability privilege only while essentially
    /// fold-free, under this share of revisiting points. Between here
    /// and [`Tunables::self_pass_max`] a legal but visibly folded
    /// default is displaced by the cleanest contributing pass (the
    /// penalty's blind band: a knot 100-200 m along-trace is charged
    /// by [`self_pass_penalty`] but too tight for the dwell cut).
    /// Sits above the clean-line noise floor (straight passes measure
    /// < 0.02). Measured at the clean plateau edge: 0.08 readmits a
    /// dirty 64 % grade render, 0.05 takes Buller's default from 24 %
    /// self-overlap to 5 %.
    pub self_pass_clean: f64,
    /// Majority-render bar: the longest contiguous stretch of a
    /// rendered line allowed on minority ground (supported by fewer
    /// than half the section's own contributing portions) before the
    /// render prefers a majority-faithful portion instead. The
    /// coverage ring's lane-width capture can thread one contributor's
    /// braid variant through a candidate; the drawn line is the
    /// section's public face and must be where the majority went. A
    /// sustained run marks a variant walk; scattered single samples (a
    /// staircase jog, an end taper) never trip it. Three samples at
    /// the 20 m step, mirroring `minority_end_clip`'s sustained-run
    /// floor. Calibrated on the city corpus's braid (a 1939 m section drawn by
    /// a diverter): share bars cannot tell a braid walk from a
    /// staircase jog, both 6-11 % of the line, a contiguous 60 m run
    /// can.
    pub minority_run_m: f64,
    /// Occasion span floor, in hours. Support counts distinct calendar
    /// DAYS, and, when every visit is dated, additionally requires
    /// the days to stretch beyond one stay: ground visited only within
    /// this window was one trip to a place, not repetition, however
    /// many recordings the trip produced (`occasion_support`). A gap
    /// threshold cannot draw this line (a two-day trip and two commute
    /// days are both ~24 h apart; pairwise separation halves a daily
    /// commuter's support); the span can, a stay is compact, routine
    /// stretches over weeks. One week; sweep 72-336 beside the other
    /// floors. Tracks with no known start count as their own day and
    /// waive the span, so dateless corpora keep activity counting.
    /// Calibrated on both corpora against the two designs it replaced:
    /// a 48 h chain folded a daily walker's 19 months into one
    /// occasion, pairwise separation halved a commuter's support; the
    /// span keeps every commuter and retires only one-stay ground.
    pub occasion_span_h: f64,
    /// Projection latitude quantisation, in degrees. A cluster's
    /// `ref_lat` snaps to the nearest multiple, so the metre projection
    /// is a step function of the activity set: a routine add leaves
    /// every cell boundary in place, which is what makes per-track and
    /// per-cluster leaves cacheable at all. Derivation-anchored, like
    /// `cluster_gap_m`: the snap moves the projection latitude at most
    /// half a band, an east-west scale error of tan(lat) x half-band -
    /// about 0.15% at 60 degrees, an order under the 1% budget that
    /// sized `cluster_gap_m`. When a mean does cross a band edge the
    /// cluster re-projects once and the hysteresis layer absorbs the
    /// re-cut like any other evidence shift.
    pub ref_lat_quant_deg: f64,
    /// Longest gap between consecutive fixes the coverage grid bridges
    /// with a straight line, in metres. A fix lost underground comes
    /// back on the far side of a tunnel, and the tunnel is that line;
    /// past it the gap is a bogus or missing fix (a (0, 0) first sample,
    /// a jump across the antimeridian), and bridging it fabricates a
    /// corridor and allocates every cell along it. A longer gap reseeds
    /// as a skipped lift stretch does. Derivation-anchored: the longest
    /// road tunnel in service runs 24.5 km, so 25 km keeps every
    /// tunnel bridged and bounds one bridge at 25 km of cells, 250 at
    /// the 100 m partition cell.
    pub bridge_max_m: f64,
}

impl Tunables {
    pub const DEFAULT: Tunables = Tunables {
        pass_away_cells: 5,
        ele_level_tol_m: 15.0,
        pass_subgrid: 3.0,
        dwell_events: 6,
        pass_window: 5,
        pass_needed: 3,
        reach: 1,
        lift_span_m: 300.0,
        lift_min_grade: 0.22,
        lift_min_straight: 0.975,
        jitter_human_min: 1.05,
        lift_min_speed_ms: 1.5,
        lift_min_climb_mh: 1500.0,
        descent_match_m: 60.0,
        cluster_gap_m: 50_000.0,
        self_pass_max: 0.25,
        self_pass_clean: 0.05,
        occasion_span_h: 168.0,
        minority_run_m: 60.0,
        ref_lat_quant_deg: 0.1,
        bridge_max_m: 25_000.0,
    };
}

impl Default for Tunables {
    fn default() -> Self {
        Self::DEFAULT
    }
}

/// Per-sport coverage grid: unique tracks per cell, plus each track's
/// pass class per cell.
struct CoverageGrid {
    grid: CellGrid,
    ref_lat: f64,
    cell_tracks: CellMap<TrackSet>,
    /// The tracks that begin or stop in each cell, per kept stretch of
    /// the track: a lift cut is not a terminus, so only the track's
    /// first and last kept points count.
    cell_ends: CellMap<TrackSet>,
    /// [`opportunity`] by component cells, for this grid's lifetime: the
    /// same component is asked several times per cut.
    opportunity: std::sync::Mutex<HashMap<Vec<Cell>, usize>>,
    /// [`section_worthiness`] by component cells, for this grid's
    /// lifetime: the fixed point re-asks about components a merge left
    /// as they were.
    worthiness: std::sync::Mutex<HashMap<Vec<Cell>, bool>>,
    /// Track ids in grid order, so a later fold over a longer list with
    /// the same prefix can add only the new tracks.
    track_ids: Vec<String>,
    /// Identity of the cell maps: kept across an incremental fold, fresh
    /// on a rebuild, so a count derived from them knows whether the tracks
    /// it saw still sit in the same cells.
    generation: u64,
    cell_passes: CellMap<FastMap<u32, u8>>,
    /// Per track, the index ranges that remain once lift-carried spans
    /// are removed. Geometry cuts walk these ranges and nothing else, so
    /// a portion can never bridge across excluded ground that happens to
    /// touch the component at both ends (base station and summit do).
    keep: Vec<Vec<(usize, usize)>>,
}

impl Clone for CoverageGrid {
    fn clone(&self) -> Self {
        Self {
            grid: self.grid,
            ref_lat: self.ref_lat,
            cell_tracks: self.cell_tracks.clone(),
            cell_ends: self.cell_ends.clone(),
            opportunity: std::sync::Mutex::new(HashMap::new()),
            worthiness: std::sync::Mutex::new(HashMap::new()),
            track_ids: self.track_ids.clone(),
            generation: self.generation,
            cell_passes: self.cell_passes.clone(),
            keep: self.keep.clone(),
        }
    }
}

/// Per-track scratch while counting passes through one cell.
struct PassScratch {
    last_seq: usize,
    /// (elevation level, passes at that level). Most fine cells only
    /// ever see one level, so the first lives inline and `rest` stays
    /// unallocated; `first` then `rest` is insertion order.
    first: (Option<f64>, u8),
    rest: Vec<(Option<f64>, u8)>,
}

/// Ineligible ground: lift-carried spans (cable cars, chairlifts,
/// funiculars) detected from geometry alone.
///
/// The separator is straightness at window scale, not grade: measured
/// on the validation corpora, lift windows at climbing grades run
/// station-to-station straight (median chord/arc 0.996) while
/// self-powered steep ground winds (median 0.73, p90 0.894). Grade
/// alone cannot separate: typical chairlifts climb at 17-34%, inside
/// the steep-hiking range. A window qualifies when it sustains at
/// least `LIFT_MIN_GRADE` ascent over `LIFT_SPAN_M` while staying
/// straighter than `LIFT_MIN_STRAIGHT`; overlapping qualifying windows
/// merge into spans. A span then grows out along its own line for as
/// long as the cable signature holds without it, because a lift is one
/// structure between two stations and the grade floor's job is to find
/// the line, not to bound it: a cableway crossing a shoulder traverses
/// at near-constant height, so grade sees the steep run either side and
/// never the level stretch between them (see the extension below).
/// A span must then survive three vetoes: real net
/// rise (guards barometric drift), low micro-jitter, and human-paced
/// movement wherever per-point time exists. Jitter is the raw arc over
/// the smoothed arc: a cabin glides (measured lift median 1.02, p95
/// 1.065) while a walker on steep ground wobbles (every walked
/// steep-straight climb measured, across four countries, sits at 1.053
/// or higher, and bootpack ascents inside snowboard days land in the
/// same band). Jitter depends on device sampling, so when `seconds`
/// are supplied the velocity veto decides instead: a span whose median
/// windowed ground speed AND vertical rate both sit at human climbing
/// levels was walked, whatever its geometry says (measured envelopes
/// on the constants in [`Tunables`]). Marked spans contribute no
/// evidence to the coverage grid, so lift ground never becomes a
/// section and never bridges the runs it connects. A descending lift
/// ride is geometrically indistinguishable from a steep descent and is
/// never marked; descent ground keeps its evidence.
pub fn lift_spans(pts: &[GpsPoint], seconds: Option<&[f64]>) -> Vec<(usize, usize)> {
    lift_spans_tuned(pts, seconds, &Tunables::DEFAULT)
}

/// [`lift_spans`] with explicit [`Tunables`], for the lab's sweeps.
/// `seconds` is the per-point time offset parallel to `pts`; `None` (or
/// a length mismatch) leaves the velocity veto out and geometry decides
/// alone.
pub fn lift_spans_tuned(
    pts: &[GpsPoint],
    seconds: Option<&[f64]>,
    tun: &Tunables,
) -> Vec<(usize, usize)> {
    let seconds = seconds.filter(|s| s.len() == pts.len());
    let n = pts.len();
    if n < 3 || pts.iter().filter(|p| p.elevation.is_some()).count() < 2 {
        return Vec::new();
    }
    // All window geometry runs on a lightly smoothed track: slow lifts
    // sample GPS jitter comparable to the point spacing, which inflates
    // the raw arc and hides the line's straightness. Smoothing at ±2
    // points is far below a switchback's wavelength, so winding ground
    // stays winding.
    let sp: Vec<GpsPoint> = (0..n)
        .map(|i| {
            let lo = i.saturating_sub(2);
            let hi = (i + 2).min(n - 1);
            let c = (hi - lo + 1) as f64;
            GpsPoint::new(
                pts[lo..=hi].iter().map(|p| p.latitude).sum::<f64>() / c,
                pts[lo..=hi].iter().map(|p| p.longitude).sum::<f64>() / c,
            )
        })
        .collect();
    let cum = crate::matching::cumulative_distances(&sp);
    let cum_raw = crate::matching::cumulative_distances(pts);
    // Light smoothing so one elevation spike cannot fake a grade.
    let smooth: Vec<Option<f64>> = (0..n)
        .map(|i| {
            let lo = i.saturating_sub(1);
            let hi = (i + 1).min(n - 1);
            let (mut s, mut c) = (0.0, 0u32);
            for p in &pts[lo..=hi] {
                if let Some(e) = p.elevation {
                    s += e;
                    c += 1;
                }
            }
            if c > 0 { Some(s / f64::from(c)) } else { None }
        })
        .collect();

    let mut marked = vec![false; n];
    let mut j = 0usize;
    for i in 0..n {
        if j < i {
            j = i;
        }
        while j + 1 < n && cum[j] - cum[i] < tun.lift_span_m {
            j += 1;
        }
        let run = cum[j] - cum[i];
        if run < tun.lift_span_m {
            break;
        }
        let (Some(a), Some(b)) = (smooth[i], smooth[j]) else {
            continue;
        };
        if (b - a) / run < tun.lift_min_grade {
            continue;
        }
        let chord = crate::geo_utils::haversine_distance(&sp[i], &sp[j]);
        if chord / run < tun.lift_min_straight {
            continue;
        }
        for m in &mut marked[i..=j] {
            *m = true;
        }
    }

    // Cable continuity. Grade finds a lift line; it cannot bound one. A
    // cableway is a single straight structure between two stations, and
    // where it crosses a shoulder it traverses at near-constant height
    // for a long stretch. The steep runs either side qualify, the level
    // traverse between them never can, and the gap left behind stays
    // eligible ground and becomes a section. So a seeded span grows
    // along its own line while the cable signature holds, minus grade:
    // near-straight at the seed's own window scale, colinear with the
    // seed's bearing, and, where the track is timed, still riding in the
    // speed band the seed itself measured, because line speed does not
    // change between the steep and level stretches. Someone leaving the
    // top station under their own power breaks the speed band at once
    // and drifts out of the corridor. The seed stays strict, so ground
    // that never qualified is still never marked on its own.
    let runs: Vec<(usize, usize)> = {
        let mut r = Vec::new();
        let mut start: Option<usize> = None;
        for (i, &m) in marked.iter().enumerate() {
            match (m, start) {
                (true, None) => start = Some(i),
                (false, Some(s)) => {
                    r.push((s, i - 1));
                    start = None;
                }
                _ => {}
            }
        }
        if let Some(s) = start {
            r.push((s, n - 1));
        }
        r
    };
    // Corridor half-width for the colinearity test, read off the
    // straightness bar instead of fitted: a window that detours `h` off
    // its line and back over `lift_span_m` measures chord/arc =
    // 1/sqrt(1 + 4h²/L²), so the widest excursion a qualifying window can
    // already hide is exactly the corridor an extension may wander in.
    let corridor = 0.5 * tun.lift_span_m * (tun.lift_min_straight.powi(-2) - 1.0).sqrt();
    // Speed is sampled over the same fixed-distance windows the velocity
    // veto uses, so the band and the veto see the same cadence.
    let speed_win = tun.lift_span_m / 10.0;
    let window_speed = |k: usize, secs: &[f64]| {
        let mut w = k;
        while w > 0 && cum_raw[k] - cum_raw[w] < speed_win {
            w -= 1;
        }
        let dt = secs[k] - secs[w];
        (cum_raw[k] - cum_raw[w] >= speed_win && dt > 0.0).then(|| (cum_raw[k] - cum_raw[w]) / dt)
    };
    // Straightness is judged at the seed's own window scale: the line
    // still has to look like the thing that qualified.
    let window_straight = |lo: usize, hi: usize| {
        let arc = cum[hi] - cum[lo];
        arc >= tun.lift_span_m
            && crate::geo_utils::haversine_distance(&sp[lo], &sp[hi]) / arc >= tun.lift_min_straight
    };
    for (s, e) in runs {
        // Local metre frame on the seed's own bearing, for the distance
        // of a candidate point off the cable's line.
        let m_lat = M_PER_DEG_LAT;
        let m_lng = M_PER_DEG_LNG_EQUATOR * sp[s].latitude.to_radians().cos();
        let xy = |k: usize| {
            (
                (sp[k].longitude - sp[s].longitude) * m_lng,
                (sp[k].latitude - sp[s].latitude) * m_lat,
            )
        };
        let (bx, by) = xy(e);
        let bearing_len = bx.hypot(by);
        let off_line = |k: usize| {
            let (px, py) = xy(k);
            if bearing_len > 0.0 {
                ((bx * py - by * px) / bearing_len).abs()
            } else {
                0.0
            }
        };
        // The seed's own speed band, when the track is timed. Read off
        // the deciles rather than the extremes: a qualifying window can
        // overrun a station by up to its own length, so a seed's last
        // samples may already be someone skiing away, and one such
        // sample would otherwise widen the band enough to admit the
        // whole run-out. Fewer than three samples is no band at all
        // (the velocity veto's own convention) and geometry decides.
        let band = seconds.and_then(|secs| {
            let mut v: Vec<f64> = (s..=e).filter_map(|k| window_speed(k, secs)).collect();
            if v.len() < 3 {
                return None;
            }
            v.sort_unstable_by(f64::total_cmp);
            Some((v[v.len() / 10], v[v.len() - 1 - v.len() / 10]))
        });
        // Speed band when the track is timed, jitter otherwise: the same
        // split the velocity veto already makes, for the same reason.
        // Either way it is the carried/self-powered character that
        // decides, since the grade that seeded the span is gone.
        let holds = |k: usize, lo: usize, hi: usize| {
            if !window_straight(lo, hi) || off_line(k) > corridor {
                return false;
            }
            match (band, seconds) {
                (Some((lo_s, hi_s)), Some(secs)) => {
                    window_speed(k, secs).is_none_or(|v| v >= lo_s && v <= hi_s)
                }
                _ => {
                    (cum_raw[hi] - cum_raw[lo]) / (cum[hi] - cum[lo]).max(1.0)
                        < tun.jitter_human_min
                }
            }
        };
        // One window out of signature is a tower, a gust, or a loading
        // halt; `lift_span_m` of it is the end of the ride. The span
        // falls back to the last point that still held.
        let mut far = e;
        let mut lo = s;
        let mut k = e;
        while k + 1 < n {
            k += 1;
            while lo + 1 < k && cum[k] - cum[lo + 1] >= tun.lift_span_m {
                lo += 1;
            }
            if holds(k, lo, k) {
                far = k;
            } else if cum[k] - cum[far] >= tun.lift_span_m {
                break;
            }
        }
        let mut near = s;
        let mut hi = e;
        let mut k = s;
        while k > 0 {
            k -= 1;
            while hi > k + 1 && cum[hi - 1] - cum[k] >= tun.lift_span_m {
                hi -= 1;
            }
            if holds(k, k, hi) {
                near = k;
            } else if cum[near] - cum[k] >= tun.lift_span_m {
                break;
            }
        }
        for m in &mut marked[near..=far] {
            *m = true;
        }
    }

    let mut spans = Vec::new();
    let mut push_span = |s: usize, e: usize| {
        let rise = match (smooth[e], smooth[s]) {
            (Some(top), Some(bot)) => top - bot,
            _ => 0.0,
        };
        if rise < tun.lift_span_m * tun.lift_min_grade * 0.5 {
            return;
        }
        // Velocity veto when the track is timed, jitter otherwise.
        // Speed is sampled over fixed-distance windows and judged by
        // median, so a mid-ride halt occupies one window instead of
        // dragging the whole estimate; the vertical rate spans the full
        // duration. Windows are lift_span_m/10: coarse enough to absorb
        // point cadence, fine enough for several samples per span.
        if let Some(secs) = seconds {
            let dur = secs[e] - secs[s];
            let win = tun.lift_span_m / 10.0;
            let mut speeds: Vec<f64> = Vec::new();
            let (mut d0, mut t0) = (cum_raw[s], secs[s]);
            for i in s + 1..=e {
                if cum_raw[i] - d0 >= win {
                    let dt = secs[i] - t0;
                    if dt > 0.0 {
                        speeds.push((cum_raw[i] - d0) / dt);
                    }
                    d0 = cum_raw[i];
                    t0 = secs[i];
                }
            }
            if dur > 0.0 && speeds.len() >= 3 {
                speeds.sort_unstable_by(f64::total_cmp);
                let human_speed = speeds[speeds.len() / 2] < tun.lift_min_speed_ms;
                let human_climb = rise / dur * 3600.0 < tun.lift_min_climb_mh;
                if !(human_speed && human_climb) {
                    spans.push((s, e));
                }
                return;
            }
        }
        let smooth_arc = (cum[e] - cum[s]).max(1.0);
        let jitter = (cum_raw[e] - cum_raw[s]) / smooth_arc;
        if jitter < tun.jitter_human_min {
            spans.push((s, e));
        }
    };
    let mut start: Option<usize> = None;
    for (i, &m) in marked.iter().enumerate() {
        match (m, start) {
            (true, None) => start = Some(i),
            (false, Some(s)) => {
                push_span(s, i - 1);
                start = None;
            }
            _ => {}
        }
    }
    if let Some(s) = start {
        push_span(s, n - 1);
    }
    spans
}

/// Corpus confirmation for lift candidates: carried ground is ground
/// nobody ever comes straight down under their own power.
///
/// A steep straight walked climb (vineyard stairs, a fall-line path) is
/// geometrically identical to a chairlift line, but its climbers retrace
/// it downhill, near-straight, on the same or another outing. A lift
/// line is only ever descended by riders weaving under it, whose own
/// paths are anything but straight. A candidate span is therefore
/// rescued when any track descends most of its rise along its line with
/// a near-straight path of its own.
///
/// `seconds` holds each track's per-point time offsets, parallel to
/// `tracks`; pass `&[]` (or an empty slice per untimed track) where time
/// is unavailable. [`Tunables`] is explicit, for the lab's sweeps.
pub fn confirmed_lift_spans_tuned(
    tracks: &[(&str, &[GpsPoint])],
    seconds: &[&[f64]],
    tun: &Tunables,
) -> Vec<Vec<(usize, usize)>> {
    let candidates: Vec<Vec<(usize, usize)>> = tracks
        .iter()
        .enumerate()
        .map(|(i, (_, pts))| lift_spans_tuned(pts, seconds.get(i).copied(), tun))
        .collect();
    rescue_confirmed(candidates, tracks, tun, &mut LeafMemos::default())
}

/// The cross-track half of [`confirmed_lift_spans_tuned`]: drop any candidate
/// span some track descends straight (lift lines are never descended). Split
/// from the per-track candidate scan so the incremental path can reuse cached
/// candidates while recomputing the rescue over the current membership.
fn rescue_confirmed(
    candidates: Vec<Vec<(usize, usize)>>,
    tracks: &[(&str, &[GpsPoint])],
    tun: &Tunables,
    leaves: &mut LeafMemos,
) -> Vec<Vec<(usize, usize)>> {
    // Before the boxes, not after: on a library with no elevation anywhere no
    // track carries a candidate, and the pass owes nothing at all.
    if candidates.iter().all(|c| c.is_empty()) {
        return candidates;
    }

    // A box is a pure function of the track's points, on the same contract as
    // every other leaf: immutable per id, and the holder drops the whole cache
    // when a track's GPS changes. Without the memo a warm add that touches one
    // cluster re-walks every point of every track in it, which is the half of
    // the veto that stayed invisible while the corpus was flat.
    let bboxes: Vec<Bbox> = tracks
        .iter()
        .map(|(id, pts)| {
            // Look up before inserting, as `track_num` does: the entry API
            // would allocate an owned key on every hit.
            if let Some(bb) = leaves.track_bounds.get(*id) {
                return *bb;
            }
            let bb = super::portions::track_bounds(pts);
            leaves.track_bounds.insert((*id).to_string(), bb);
            bb
        })
        .collect();
    let nums: Vec<u32> = tracks.iter().map(|(id, _)| track_num(leaves, id)).collect();
    let present: TrackSet = nums.iter().copied().collect();

    // A span's verdict is `any` over a pure pairwise test, so a rebuild owes
    // the matcher only the members the span has not met: a rescuer still in
    // the membership settles it, and a member already tested and found not
    // to descend it stays that way.
    candidates
        .iter()
        .enumerate()
        .map(|(ti, spans)| {
            let pts = tracks[ti].1;
            spans
                .iter()
                .copied()
                .filter(|&(s, e)| {
                    let Some(line) = LiftLine::new(&pts[s..=e], tun) else {
                        return true;
                    };
                    let verdict = leaves.rescues.entry((nums[ti], s, e)).or_default();
                    if verdict.rescuer.is_some_and(|r| present.contains(&r)) {
                        return false;
                    }
                    verdict.rescuer = None;
                    for (oi, (_, op)) in tracks.iter().enumerate() {
                        let other = nums[oi];
                        if !line.reaches(&bboxes[oi])
                            || verdict.cleared.binary_search(&other).is_ok()
                        {
                            continue;
                        }
                        #[cfg(feature = "counters")]
                        {
                            leaves.rescue_matches += 1;
                        }
                        if line.descended_by(op, tun) {
                            verdict.rescuer = Some(other);
                            return false;
                        }
                        let at = verdict.cleared.binary_search(&other).unwrap_err();
                        verdict.cleared.insert(at, other);
                    }
                    true
                })
                .collect()
        })
        .collect()
}

/// One lift candidate span, as the rescue reads it: its points, its rise, and
/// the box a descender has to come within.
struct LiftLine<'a> {
    line: &'a [GpsPoint],
    rise: f64,
    lat: (f64, f64),
    lng: (f64, f64),
    pad_lat: f64,
    pad_lng: f64,
    // The line's tree and length, built on its first match rather than once
    // per candidate descender. Lazy, so a span settled by its memo or reached
    // by no track builds nothing.
    index: std::cell::OnceCell<(super::rtree::PointIndex, f64)>,
    // Whether a point past `pad_lng` is provably beyond the match distance.
    // Under the cosine floor the pad no longer scales with the tree's own
    // longitude metres, so the shortcut only holds on latitude there.
    lng_rejects: bool,
    // Whether the 2x pad swamps the rounding of the tree's projected metres.
    // Below a metre, or on a line past valid coordinates, it need not, so the
    // prefilter stays off and every point takes the nearest query.
    prefilter: bool,
}

impl<'a> LiftLine<'a> {
    /// `None` where either end has no elevation, which leaves the span carried.
    fn new(line: &'a [GpsPoint], tun: &Tunables) -> Option<Self> {
        let top = line.last()?.elevation?;
        let bot = line.first()?.elevation?;
        let bb = crate::geo_utils::compute_bounds(line);
        let pad_lat = tun.descent_match_m / 111_000.0 * 2.0;
        let cos = line[0].latitude.to_radians().cos().abs();
        let pad_lng = pad_lat / cos.max(0.01);
        Some(Self {
            line,
            rise: top - bot,
            lat: (bb.min_lat, bb.max_lat),
            lng: (bb.min_lng, bb.max_lng),
            pad_lat,
            pad_lng,
            index: std::cell::OnceCell::new(),
            lng_rejects: cos >= 0.01,
            prefilter: tun.descent_match_m >= 1.0 && line.iter().all(GpsPoint::is_valid),
        })
    }

    /// Whether a track with this box comes within the pad of the line.
    fn reaches(&self, bb: &Bbox) -> bool {
        !(bb.0 > self.lat.1 + self.pad_lat
            || bb.1 < self.lat.0 - self.pad_lat
            || bb.2 > self.lng.1 + self.pad_lng
            || bb.3 < self.lng.0 - self.pad_lng)
    }

    /// Whether `op` comes down most of the line's rise along it, near-straight.
    fn descended_by(&self, op: &[GpsPoint], tun: &Tunables) -> bool {
        // The pads are twice the match distance, so a point outside the padded
        // box sits more than that distance from every line point in the
        // tree's own metres, and its nearest query could only say "far".
        // An invalid track point keeps its query, so a panic there stays.
        let far = |p: &GpsPoint| {
            self.prefilter
                && p.is_valid()
                && (p.latitude < self.lat.0 - self.pad_lat
                    || p.latitude > self.lat.1 + self.pad_lat
                    || (self.lng_rejects
                        && (p.longitude < self.lng.0 - self.pad_lng
                            || p.longitude > self.lng.1 + self.pad_lng)))
        };
        // An empty track has no portions, and the base returns before it
        // builds a tree that a non-finite line point would panic in.
        if op.is_empty() {
            return false;
        }
        let (tree, length) = self.index.get_or_init(|| {
            (
                super::rtree::build_rtree(self.line),
                crate::matching::calculate_route_distance(self.line),
            )
        });
        super::portions::portions_against(
            op,
            self.line,
            tree,
            *length,
            tun.descent_match_m,
            super::TRACK_GAP_POINTS,
            far,
        )
        .into_iter()
        .any(|(ps, pe, _)| {
            // The portion end is exclusive; the last point on the line is the one before it.
            let pe = pe.min(op.len()) - 1;
            if pe <= ps + 2 {
                return false;
            }
            let (Some(a), Some(b)) = (op[ps].elevation, op[pe].elevation) else {
                return false;
            };
            if b - a > -self.rise * 0.5 {
                return false;
            }
            let seg = &op[ps..=pe];
            let arc = crate::matching::calculate_route_distance(seg);
            let chord = crate::geo_utils::haversine_distance(&seg[0], &seg[seg.len() - 1]);
            arc > 1.0 && chord / arc >= tun.lift_min_straight
        })
    }
}

/// How far, in cells, a covering trace may sit from the cut it replaces.
/// Derived: half a cell, so a trace that stays within the cell the cut
/// occupies still covers it and one a whole cell away does not.
const COVER_TOLERANCE_CELLS: f64 = 0.5;

/// How far, in cells, a carried section's ends or length must move before
/// the fold reports a geometry change: one evidence cell, so sub-cell
/// jitter in the reference trace never reads as a re-cut.
/// Derived: one cell, the grid's own resolution, so nothing finer than the
/// grid can be told apart.
pub const CHANGED_CELLS: f64 = 1.0;

/// The coverage grid's cell, in metres, for a given proximity. The batch
/// `detect_for_cluster` and the cached fold must agree on this exactly, so
/// it lives in one place.
///
/// Half the proximity, floored at 50 m and capped at 150 m. The floor is what
/// keeps the grid from exploding on a small proximity, so it is not free to
/// move: a 5 m cell is a different cost curve, not a finer answer.
///
/// Public because the lab sweeps proximity and has to draw the same grid the
/// detector does. A second copy of this expression there would flatten a sweep
/// twice and report two clamped values as one finding.
pub fn cluster_cell_size(config: &SectionConfig) -> f64 {
    (config.proximity_threshold * 0.5).clamp(50.0, 150.0)
}

/// The divergence the detector actually uses, clamped to the range it is
/// defined over.
///
/// Exactly today's slider range, so every value outside it is discarded here.
/// Public for the same reason as [`cluster_cell_size`]: the lab has to ask
/// rather than restate.
pub fn clamped_divergence(config: &SectionConfig) -> f64 {
    config.divergence_threshold.clamp(0.05, 0.5)
}

/// The coverage share two tracks must share to count as the same traffic.
pub fn same_traffic_share(config: &SectionConfig) -> f64 {
    1.0 - clamped_divergence(config)
}

fn build_coverage_grid(
    tracks: &[(&str, &[GpsPoint])],
    seconds: &[&[f64]],
    cell_size_m: f64,
    tun: &Tunables,
    leaves: &mut LeafMemos,
) -> CoverageGrid {
    build_coverage_grid_from(None, tracks, seconds, cell_size_m, tun, leaves)
}

/// [`build_coverage_grid`] that folds only the tracks a previous grid has
/// not seen, when that grid was built over a prefix of the same tracks in
/// the same order, on the same projection, with the same keep ranges for
/// each of them. Cell sets are unions, so folding the rest onto the old
/// maps is the same grid a full build would make; anything else rebuilds.
fn build_coverage_grid_from(
    prev: Option<CoverageGrid>,
    tracks: &[(&str, &[GpsPoint])],
    seconds: &[&[f64]],
    cell_size_m: f64,
    tun: &Tunables,
    leaves: &mut LeafMemos,
) -> CoverageGrid {
    let ref_lat: f64 = {
        // Summed in sorted order: float addition is not permutation
        // stable, and the catalogue must not depend on arrival order
        // even at the last bit of a cell boundary.
        let mut lats: Vec<f64> = tracks
            .iter()
            .flat_map(|(_, pts)| pts.iter().step_by(50).map(|p| p.latitude))
            .collect();
        lats.sort_unstable_by(f64::total_cmp);
        if lats.is_empty() {
            0.0
        } else {
            // Snap to the quantisation lattice so the projection is a step
            // function of the activity set (see `Tunables::ref_lat_quant_deg`).
            let mean = lats.iter().sum::<f64>() / lats.len() as f64;
            (mean / tun.ref_lat_quant_deg).round() * tun.ref_lat_quant_deg
        }
    };
    let grid = CellGrid::new(cell_size_m, ref_lat);

    let fine = CellGrid::new(cell_size_m / tun.pass_subgrid, ref_lat);

    // Candidate spans come from the memo (pure per track); the cross-track
    // rescue is recomputed over the present membership, so a late straight
    // descender still clears a span whose candidates were cached earlier.
    let candidates: Vec<Vec<(usize, usize)>> = tracks
        .iter()
        .enumerate()
        .map(|(i, (id, pts))| {
            // The filter `lift_spans_tuned` applies to its own argument,
            // hoisted so the key describes the stream the call will read
            // rather than the one it was handed.
            let secs = seconds
                .get(i)
                .copied()
                .filter(|s: &&[f64]| s.len() == pts.len());
            let stream = secs.map(<[f64]>::len);
            match leaves.lift_candidates.get(*id) {
                Some((scanned, spans)) if *scanned == stream => spans.clone(),
                _ => {
                    let spans = lift_spans_tuned(pts, secs, tun);
                    leaves
                        .lift_candidates
                        .insert((*id).to_string(), (stream, spans.clone()));
                    spans
                }
            }
        })
        .collect();
    let lift = rescue_confirmed(candidates, tracks, tun, leaves);
    let keep: Vec<Vec<(usize, usize)>> = tracks
        .iter()
        .enumerate()
        .map(|(t_idx, (_, pts))| {
            let mut k: Vec<(usize, usize)> = Vec::new();
            let mut cursor = 0usize;
            for &(s, e) in &lift[t_idx] {
                if s > cursor {
                    k.push((cursor, s - 1));
                }
                cursor = e + 1;
            }
            if cursor < pts.len() {
                k.push((cursor, pts.len() - 1));
            }
            k
        })
        .collect();

    let track_ids: Vec<String> = tracks.iter().map(|(id, _)| (*id).to_string()).collect();
    static GENERATIONS: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(1);
    let (mut cell_tracks, mut cell_ends, mut cell_passes, from, generation) = match prev {
        Some(p)
            if p.ref_lat.to_bits() == ref_lat.to_bits()
                && p.grid.cell_size_m.to_bits() == cell_size_m.to_bits()
                && p.track_ids.len() <= tracks.len()
                && p.track_ids[..] == track_ids[..p.track_ids.len()]
                && p.keep[..] == keep[..p.keep.len()] =>
        {
            let from = p.track_ids.len();
            (
                p.cell_tracks,
                p.cell_ends,
                p.cell_passes,
                from,
                p.generation,
            )
        }
        _ => (
            Default::default(),
            Default::default(),
            Default::default(),
            0,
            GENERATIONS.fetch_add(1, std::sync::atomic::Ordering::Relaxed),
        ),
    };
    for (t_idx, (_, pts)) in tracks.iter().enumerate().skip(from) {
        fold_track_into_grid(
            &grid,
            &fine,
            &mut cell_tracks,
            &mut cell_ends,
            &mut cell_passes,
            t_idx as u32,
            pts,
            &keep[t_idx],
            tun,
        );
    }

    CoverageGrid {
        grid,
        ref_lat,
        cell_tracks,
        cell_ends,
        opportunity: std::sync::Mutex::new(HashMap::new()),
        worthiness: std::sync::Mutex::new(HashMap::new()),
        track_ids,
        generation,
        cell_passes,
        keep,
    }
}

/// Accumulate one track's coverage into the grid maps: its unique-cell
/// visits (`cell_tracks`) and its per-cell pass class (`cell_passes`).
/// The per-track step of [`build_coverage_grid`].
///
/// `t` is the track's index in the cluster's track ordering (the `u32`
/// the grid keys everything by); `keep_t` is its lift-excluded keep
/// ranges. `grid` and `fine` are the partition and sub-cell grids, both
/// derived from the cluster's cell size and reference latitude.
#[allow(clippy::too_many_arguments)]
fn fold_track_into_grid(
    grid: &CellGrid,
    fine: &CellGrid,
    cell_tracks: &mut CellMap<TrackSet>,
    cell_ends: &mut CellMap<TrackSet>,
    cell_passes: &mut CellMap<FastMap<u32, u8>>,
    t: u32,
    pts: &[GpsPoint],
    keep_t: &[(usize, usize)],
    tun: &Tunables,
) {
    if pts.is_empty() {
        return;
    }

    // Fine-cell pass counting; each fine cell remembers the
    // partition cell it first appeared in.
    let mut scratch: CellMap<(Cell, PassScratch)> = Default::default();
    let mut fine_seq = 0usize;
    let mut visit_fine = |fc: Cell, pc: Cell, ele: Option<f64>, seq: usize| match scratch.entry(fc)
    {
        std::collections::hash_map::Entry::Occupied(mut e) => {
            let (_, sc) = e.get_mut();
            if seq - sc.last_seq > tun.pass_away_cells {
                match std::iter::once(&mut sc.first)
                    .chain(sc.rest.iter_mut())
                    .find(|(lvl, _)| same_elevation_level(*lvl, ele, tun.ele_level_tol_m))
                {
                    Some((_, n)) => *n = (*n + 1).min(PASS_CLASS_MAX),
                    None => sc.rest.push((ele, 1)),
                }
            }
            sc.last_seq = seq;
        }
        std::collections::hash_map::Entry::Vacant(e) => {
            e.insert((
                pc,
                PassScratch {
                    last_seq: seq,
                    first: (ele, 1),
                    rest: Vec::new(),
                },
            ));
        }
    };

    if let (Some(&(first, _)), Some(&(_, last))) = (keep_t.first(), keep_t.last()) {
        for p in [&pts[first], &pts[last]] {
            let c = grid.cell_of(p.latitude, p.longitude);
            cell_ends.entry(c).or_default().insert(t);
        }
    }

    // Lift-carried stretches contribute nothing; each remaining
    // stretch walks with a fresh cell seed so no evidence bridges
    // across the skipped ground.
    for (r_idx, &(rs, re)) in keep_t.iter().enumerate() {
        if r_idx > 0 {
            // A skipped lift stretch always counts as "away".
            fine_seq += tun.pass_away_cells + 1;
        }
        let seg = &pts[rs..=re];
        let mut prev = grid.cell_of(seg[0].latitude, seg[0].longitude);
        let mut prev_fine = fine.cell_of(seg[0].latitude, seg[0].longitude);
        cell_tracks.entry(prev).or_default().insert(t);
        visit_fine(prev_fine, prev, seg[0].elevation, fine_seq);
        for w in seg.windows(2) {
            let b = grid.cell_of(w[1].latitude, w[1].longitude);
            if !bridges(grid, &w[0], &w[1], tun.bridge_max_m) {
                // A jump no line can stand for reseeds like a lift
                // stretch: nothing between, and the far side is away.
                fine_seq += tun.pass_away_cells + 1;
                prev = b;
                prev_fine = fine.cell_of(w[1].latitude, w[1].longitude);
                cell_tracks.entry(prev).or_default().insert(t);
                visit_fine(prev_fine, prev, w[1].elevation, fine_seq);
                continue;
            }
            if b != prev {
                // Bresenham covers GPS gaps that skip cells.
                for c in bresenham_iter(prev, b).skip(1) {
                    cell_tracks.entry(c).or_default().insert(t);
                }
                prev = b;
            }
            let bf = fine.cell_of(w[1].latitude, w[1].longitude);
            if bf != prev_fine {
                for fc in bresenham_iter(prev_fine, bf).skip(1) {
                    fine_seq += 1;
                    visit_fine(fc, prev, w[1].elevation, fine_seq);
                }
                prev_fine = bf;
            }
        }
    }

    // Aggregate: a partition cell's class for this track is the mode
    // of its fine-cell classes (ties to the lower class), so one
    // double-clipped fine cell can't relabel a whole corridor cell.
    let mut per_cell: CellMap<[u32; PASS_CLASS_MAX as usize]> = Default::default();
    // Counts per cell, and addition does not care about arrival order.
    #[allow(clippy::iter_over_hash_type)]
    for (_, (pc, sc)) in scratch {
        let class = sc.rest.iter().map(|&(_, n)| n).fold(sc.first.1, u8::max);
        per_cell.entry(pc).or_default()[(class - 1) as usize] += 1;
    }
    // Each cell's mode is computed and stored independently of the others.
    #[allow(clippy::iter_over_hash_type)]
    for (pc, counts) in per_cell {
        let mode = counts
            .iter()
            .enumerate()
            .max_by_key(|(i, n)| (**n, std::cmp::Reverse(*i)))
            .map(|(i, _)| i as u8 + 1)
            .unwrap_or(1);
        cell_passes.entry(pc).or_default().insert(t, mode);
    }
}

/// Near-identical traffic test: mutual containment ≥ `same_traffic`,
/// with one-track absolute slack so low-traffic corridors don't
/// fragment on a single wobbled GPS trace.
fn same_traffic_sets(a: &TrackSet, b: &TrackSet, same_traffic: f64) -> bool {
    if a.is_empty() || b.is_empty() {
        return false;
    }
    let inter = a.intersection(b).count();
    let max_missing = (a.len() - inter).max(b.len() - inter);
    if max_missing <= 1 {
        return true;
    }
    let mutual = (inter as f64 / a.len() as f64).min(inter as f64 / b.len() as f64);
    mutual >= same_traffic
}

/// Shared tracks must pass through both cells equally often. Each track
/// is compared against itself across the two cells, so a corpus mixing
/// through-runners (1 pass) with out-and-backers (2) stays one corridor
///, a boundary appears only where many tracks' own count changes at
/// the same place: a common turnaround, a lollipop mouth, an oval
/// entrance. Tolerates a divergence share of disagreeing tracks with
/// one-track slack, mirroring [`same_traffic_sets`].
fn pass_classes_agree(coverage: &CoverageGrid, a: Cell, b: Cell, divergence: f64) -> bool {
    let (Some(pa), Some(pb)) = (coverage.cell_passes.get(&a), coverage.cell_passes.get(&b)) else {
        return true;
    };
    let mut shared = 0usize;
    let mut mismatch = 0usize;
    // Both bodies only advance counters.
    #[allow(clippy::iter_over_hash_type)]
    for (t, ca) in pa {
        if let Some(cb) = pb.get(t) {
            shared += 1;
            if ca != cb {
                mismatch += 1;
            }
        }
    }
    shared == 0 || mismatch as f64 <= (divergence * shared as f64).max(1.0)
}

/// Reduce a portion to a **simple pass**: cut where the track starts
/// re-covering ground it already covered, so the polyline is a simple
/// path or a single closed loop and never retraces itself.
///
/// Walks the fine cell stream asking, at each cell change: am I within
/// one neighbouring cell of ground I covered more than a few events
/// ago, at my elevation level? When such re-entries dominate the recent
/// events (3 of the last 5), the portion is cut where the re-covering
/// began. The neighbourhood reach, not cell coarseness, supplies the
/// lateral tolerance for GPS braiding, so small features (a village
/// loop spans only a couple of coarse cells) still produce enough
/// events to be seen.
///
/// Guards: each cell keeps one entry per elevation level, so stacked
/// switchback legs (20–40 m apart vertically) never match each other
/// and a hairpin climb is never cut, while a descent matches its own
/// level and is. Levels refresh on every touch, so resting or wobbling
/// on a cell boundary never looks like a return.
///
/// Loops need no special case. Pass-class partitioning already splits
/// an approach stem from the loop it feeds, so a portion through a loop
/// component starts on the loop itself: a lapped oval cuts at the start
/// of lap two (one closed revolution) and a loop route only re-enters
/// covered ground back at its closing point.
///
/// The first pass only. [`simple_pass_ranges`] yields every one.
fn simple_pass_range(
    pts: &[GpsPoint],
    fine: &CellGrid,
    tun: &Tunables,
    visited: &mut CellMap<PassLevels>,
) -> (usize, usize) {
    if pts.len() < 4 {
        return (0, pts.len());
    }

    visited.clear();
    visited.reserve(pts.len());
    let mut prev_cell: Option<Cell> = None;
    let mut evt = 0usize;
    // Point index of each re-entry among the last pass_window cell events.
    let mut recent: std::collections::VecDeque<Option<usize>> =
        std::collections::VecDeque::with_capacity(tun.pass_window + 1);

    let same_level =
        |a: Option<f64>, b: Option<f64>| same_elevation_level(a, b, tun.ele_level_tol_m);

    for (i, p) in pts.iter().enumerate() {
        let c = fine.cell_of(p.latitude, p.longitude);
        if prev_cell == Some(c) {
            continue;
        }
        prev_cell = Some(c);
        evt += 1;

        let mut reentry = false;
        'scan: for dy in -tun.reach..=tun.reach {
            for dx in -tun.reach..=tun.reach {
                if let Some(levels) = visited.get(&(c.0 + dy, c.1 + dx))
                    && levels.iter().any(|&(last, ele)| {
                        evt - last > tun.dwell_events && same_level(ele, p.elevation)
                    })
                {
                    reentry = true;
                    break 'scan;
                }
            }
        }

        recent.push_back(reentry.then_some(i));
        if recent.len() > tun.pass_window {
            recent.pop_front();
        }
        if recent.iter().flatten().count() >= tun.pass_needed {
            let cut = recent.iter().flatten().next().copied().unwrap_or(i);
            return (0, cut);
        }

        match visited.entry(c) {
            std::collections::hash_map::Entry::Vacant(v) => {
                v.insert(PassLevels {
                    first: (evt, p.elevation),
                    more: Vec::new(),
                });
            }
            std::collections::hash_map::Entry::Occupied(mut o) => {
                o.get_mut().touch(evt, p.elevation, same_level);
            }
        }
    }

    (0, pts.len())
}

/// One fine cell's (last-touch event, elevation) entry per level, in the
/// order the levels were first seen. Most cells only ever hold one level,
/// so the first sits inline and the rest allocate only when they appear.
struct PassLevels {
    first: (usize, Option<f64>),
    more: Vec<(usize, Option<f64>)>,
}

impl PassLevels {
    fn iter(&self) -> impl Iterator<Item = &(usize, Option<f64>)> {
        std::iter::once(&self.first).chain(&self.more)
    }

    /// Refresh the first level matching `ele`, in first-seen order, or add one.
    fn touch(
        &mut self,
        evt: usize,
        ele: Option<f64>,
        same_level: impl Fn(Option<f64>, Option<f64>) -> bool,
    ) {
        if same_level(self.first.1, ele) {
            self.first.0 = evt;
            return;
        }
        match self.more.iter_mut().find(|(_, e)| same_level(*e, ele)) {
            Some(level) => level.0 = evt,
            None => self.more.push((evt, ele)),
        }
    }
}

/// Every simple pass in a stretch, resuming after each cut.
///
/// A resumed stretch is its own traversal only when it re-covers the
/// majority of the previous pass: laps, out-and-back returns and the leg
/// after an interval rep do, a false cut at a sharp corner does not and
/// is rejoined. Covering is judged on the ground, a point of the previous
/// pass within [`GROUND_TOL_M`] of the resumed stretch, so a return on the
/// far side of a road is as much a return as one on the same line. Majority
/// is rule 9's bar, so this needs no constant.
fn simple_pass_ranges(pts: &[GpsPoint], fine: &CellGrid, tun: &Tunables) -> Vec<(usize, usize)> {
    let ref_lat = pts.iter().map(|p| p.latitude).fold(f64::MIN, f64::max);
    let mut out: Vec<(usize, usize)> = Vec::new();
    // One map across resumes, so each resume reuses the last one's buckets.
    let mut visited = CellMap::default();
    // The previous pass's points by cell, kept in step with `out`'s last
    // range: extended when a cut is rejoined, rebuilt when one counts.
    let mut prev_points = PassPoints::new(ref_lat, GROUND_TOL_M);
    let mut candidates: Vec<u32> = Vec::new();
    let mut base = 0usize;
    while base + 1 < pts.len() {
        let (s, e) = simple_pass_range(&pts[base..], fine, tun, &mut visited);
        // A cut at the very start would not advance; treat it as the end
        // of usable ground rather than looping on it.
        if e <= s + 1 {
            break;
        }
        let next = (base + s, base + e);
        match out.last_mut() {
            Some(prev) => {
                let reach = RunReach::new(&pts[next.0..next.1], ref_lat, GROUND_TOL_M);
                prev_points.candidates(&reach, &mut candidates);
                if covers_majority(pts, prev.1 - prev.0, &candidates, &reach) {
                    out.push(next);
                    prev_points.reset(pts, next.0..next.1);
                } else {
                    prev_points.extend(pts, prev.1..next.1);
                    prev.1 = next.1;
                }
            }
            None => {
                out.push(next);
                prev_points.reset(pts, next.0..next.1);
            }
        }
        base += e;
    }
    out
}

/// A pass's points bucketed on the cell [`SegmentIndex`] searches, so the
/// points a run can cover are found without visiting the rest.
struct PassPoints {
    cell_m: f64,
    m_lat: f64,
    m_lng: f64,
    grid: CellMap<Vec<u32>>,
    /// Cells already gathered by the current [`PassPoints::candidates`] call.
    seen: CellMap<()>,
}

impl PassPoints {
    fn new(ref_lat: f64, cell_m: f64) -> Self {
        PassPoints {
            cell_m,
            m_lat: M_PER_DEG_LAT,
            m_lng: M_PER_DEG_LNG_EQUATOR * ref_lat.to_radians().cos(),
            grid: Default::default(),
            seen: Default::default(),
        }
    }

    fn reset(&mut self, pts: &[GpsPoint], range: std::ops::Range<usize>) {
        for v in self.grid.values_mut() {
            v.clear();
        }
        self.extend(pts, range);
    }

    fn extend(&mut self, pts: &[GpsPoint], range: std::ops::Range<usize>) {
        for i in range {
            // The same projection and floor as `SegmentIndex::cell_of`.
            let cell = (
                (pts[i].latitude * self.m_lat / self.cell_m).floor() as i32,
                (pts[i].longitude * self.m_lng / self.cell_m).floor() as i32,
            );
            self.grid.entry(cell).or_default().push(i as u32);
        }
    }

    /// Every point whose cell lies within the search's reach of one of the
    /// run's cells, in no particular order. Any other point is a certain
    /// miss for [`SegmentIndex::near`], which reads no further.
    fn candidates(&mut self, reach: &RunReach, out: &mut Vec<u32>) {
        out.clear();
        self.seen.clear();
        for &(cy, cx) in reach.index.grid.keys() {
            for (dy, dx) in NEAR_CELLS {
                let cell = (cy + dy, cx + dx);
                if self.seen.insert(cell, ()).is_some() {
                    continue;
                }
                if let Some(v) = self.grid.get(&cell) {
                    out.extend_from_slice(v);
                }
            }
        }
    }
}

/// Whether the run behind `candidates`, the only points of the previous
/// pass it can reach, covers at least half of the pass's `len` points.
/// Stops probing once the count is settled either way, since each probe is
/// a grid search.
fn covers_majority(pts: &[GpsPoint], len: usize, candidates: &[u32], reach: &RunReach) -> bool {
    if 2 * candidates.len() < len {
        return false;
    }
    let mut covered = 0usize;
    for (k, &i) in candidates.iter().enumerate() {
        if 2 * covered >= len {
            return true;
        }
        if 2 * (covered + (candidates.len() - k)) < len {
            return false;
        }
        #[cfg(feature = "counters")]
        COVERS_PROBES.with(|n| n.set(n.get() + 1));
        if reach.near(&pts[i as usize]) {
            covered += 1;
        }
    }
    2 * covered >= len
}

/// A maximal same-traffic stretch of corridor.
struct Supernode {
    cells: Vec<Cell>,
    tracks: TrackSet,
}

/// Partition hot cells into same-traffic components.
fn partition_supernodes(
    hot_cells: &[Cell],
    coverage: &CoverageGrid,
    same_traffic: f64,
) -> Vec<Supernode> {
    partition_by(
        hot_cells,
        coverage,
        |a, b| same_traffic_sets(a, b, same_traffic),
        |coverage, a, b| pass_classes_agree(coverage, a, b, 1.0 - same_traffic),
    )
}

/// Reassemble pooled orphan ground at through-traffic granularity:
/// adjacent cells union when the thinner side's traffic is carried by
/// the thicker side (containment ≥ the same-traffic anchor). The
/// strict MUTUAL containment of [`partition_supernodes`] is right for
/// first-pass supernodes, it keeps a 3-track street out of a 5-track
/// street's node, but it re-shreds salvaged junction ground on the
/// same junction cells that killed it: crossing paths inflate one
/// cell's set and mutuality fails there forever, while the through
/// traffic runs contained through the junction. One-sided containment
/// follows the through traffic; a dishonest glue (a quiet stub riding
/// a busy corridor's containment) cannot RENDER, rule B displaces any
/// pass walking sustained minority ground and the remainder re-queue
/// re-separates what the render disowns, so honesty is policed where
/// it binds, at the line.
fn partition_pooled(
    hot_cells: &[Cell],
    coverage: &CoverageGrid,
    same_traffic: f64,
) -> Vec<Supernode> {
    partition_by(
        hot_cells,
        coverage,
        |a, b| {
            if a.is_empty() || b.is_empty() {
                return false;
            }
            let inter = a.intersection(b).count();
            let thin = a.len().min(b.len());
            inter as f64 / thin as f64 >= same_traffic
        },
        // A minority of the shared tracks turning back where the rest run
        // straight on is a fold at the end of the ground the majority runs
        // whole, not a change of use, so a pooled join tolerates it.
        |coverage, a, b| {
            let shared = coverage
                .cell_passes
                .get(&a)
                .zip(coverage.cell_passes.get(&b));
            pass_classes_agree(coverage, a, b, 1.0 - same_traffic)
                || shared.is_some_and(|(pa, pb)| {
                    let (mut same, mut changed) = (0usize, 0usize);
                    #[allow(clippy::iter_over_hash_type)]
                    for (t, ca) in pa {
                        if let Some(cb) = pb.get(t) {
                            if ca == cb {
                                same += 1;
                            } else {
                                changed += 1;
                            }
                        }
                    }
                    same >= 2 * changed
                })
        },
    )
}

fn partition_by(
    hot_cells: &[Cell],
    coverage: &CoverageGrid,
    join: impl Fn(&TrackSet, &TrackSet) -> bool,
    classes_agree: impl Fn(&CoverageGrid, Cell, Cell) -> bool,
) -> Vec<Supernode> {
    let index_of: CellMap<usize> = hot_cells.iter().enumerate().map(|(i, c)| (*c, i)).collect();
    let mut uf: UnionFind<usize> = UnionFind::with_capacity(hot_cells.len());

    for (i, cell) in hot_cells.iter().enumerate() {
        uf.make_set(i);
        let my_tracks = &coverage.cell_tracks[cell];
        for dy in -1..=1i32 {
            for dx in -1..=1i32 {
                if dy == 0 && dx == 0 {
                    continue;
                }
                let n = (cell.0 + dy, cell.1 + dx);
                if let Some(&j) = index_of.get(&n)
                    && j > i
                    && join(my_tracks, &coverage.cell_tracks[&n])
                    && classes_agree(coverage, *cell, n)
                {
                    uf.union(&i, &j);
                }
            }
        }
    }

    let mut by_root: HashMap<usize, Vec<Cell>> = HashMap::new();
    for (i, cell) in hot_cells.iter().enumerate() {
        by_root.entry(uf.find(&i)).or_default().push(*cell);
    }

    let mut supernodes: Vec<Supernode> = by_root
        .into_values()
        .map(|mut cells| {
            cells.sort_unstable();
            let mut tracks: TrackSet = Default::default();
            for c in &cells {
                tracks.extend(coverage.cell_tracks[c].iter().copied());
            }
            Supernode { cells, tracks }
        })
        .collect();
    // Deterministic output order: section ids and geojson must be stable
    // across runs (HashMap iteration is randomised).
    supernodes.sort_by_key(|s| s.cells[0]);
    supernodes
}

/// Rebuild components from a union-find over component indices.
fn regroup(supernodes: Vec<Supernode>, uf: &mut UnionFind<usize>) -> Vec<Supernode> {
    let mut grouped: HashMap<usize, Supernode> = HashMap::new();
    for (i, s) in supernodes.into_iter().enumerate() {
        let entry = grouped.entry(uf.find(&i)).or_insert_with(|| Supernode {
            cells: Vec::new(),
            tracks: Default::default(),
        });
        entry.cells.extend(s.cells);
        entry.tracks.extend(s.tracks);
    }
    let mut merged: Vec<Supernode> = grouped.into_values().collect();
    for s in &mut merged {
        s.cells.sort_unstable();
    }
    merged.sort_by_key(|s| s.cells[0]);
    merged
}

fn cell_owners(supernodes: &[Supernode]) -> CellMap<usize> {
    supernodes
        .iter()
        .enumerate()
        .flat_map(|(i, s)| s.cells.iter().map(move |c| (*c, i)))
        .collect()
}

/// Adjacent cell pairs along each component pair's shared boundary,
/// stored as (cell in lower-index component, cell in higher-index one).
fn pair_boundaries(
    supernodes: &[Supernode],
    owner: &CellMap<usize>,
) -> HashMap<(usize, usize), Vec<(Cell, Cell)>> {
    let mut boundary: HashMap<(usize, usize), Vec<(Cell, Cell)>> = HashMap::new();
    for (i, s) in supernodes.iter().enumerate() {
        for c in &s.cells {
            for dy in -1..=1i32 {
                for dx in -1..=1i32 {
                    let n = (c.0 + dy, c.1 + dx);
                    if let Some(&j) = owner.get(&n)
                        && j != i
                    {
                        let (key, pair) = if i < j {
                            ((i, j), (*c, n))
                        } else {
                            ((j, i), (n, *c))
                        };
                        boundary.entry(key).or_default().push(pair);
                    }
                }
            }
        }
    }
    boundary
}

/// Per-track pass-class comparison across a join: (shared, mismatched)
/// aggregated over every adjacent cell pair on it.
fn join_usage_mismatch(pairs: &[(Cell, Cell)], coverage: &CoverageGrid) -> (usize, usize) {
    let mut shared = 0usize;
    let mut mismatch = 0usize;
    for &(ca, cb) in pairs {
        let (Some(pa), Some(pb)) = (coverage.cell_passes.get(&ca), coverage.cell_passes.get(&cb))
        else {
            continue;
        };
        // Both bodies only advance counters.
        #[allow(clippy::iter_over_hash_type)]
        for (t, ka) in pa {
            if let Some(kb) = pb.get(t) {
                shared += 1;
                if ka != kb {
                    mismatch += 1;
                }
            }
        }
    }
    (shared, mismatch)
}

/// A pass-class boundary counts only when the change is the experience
/// of MOST of the traffic at the join, a turnaround or loop mouth for
/// its users. A minority's turnaround (walkers turning back on a
/// corridor runners continue along) must not cut the majority's through
/// corridor.
fn is_usage_boundary(shared: usize, mismatch: usize) -> bool {
    shared > 0 && mismatch as f64 > (0.5 * shared as f64).max(1.0)
}

/// Join-local traffic on each side: the union of tracks over the
/// boundary-touching cells. The join is a cliff when the thin side
/// carries less than half the thick side's traffic, the majority's
/// experience of the ground ends there (rule 9's majority usage
/// change, measured as volume), even when the leavers' alternative is
/// not visible at the join: a braid mouth rejoining wide, unique
/// dispersal exits, activities simply ending. The majority bar mirrors
/// [`is_usage_boundary`]; the one-track absolute slack mirrors
/// [`same_traffic_sets`] so tiny corridors never fragment. Gradual
/// attrition (traffic shed one track at a time along the corridor)
/// never trips it, each join's local sets stay within the slack.
fn traffic_cliff(pairs: &[(Cell, Cell)], coverage: &CoverageGrid) -> Option<(u32, u32)> {
    let mut la: TrackSet = Default::default();
    let mut lb: TrackSet = Default::default();
    for &(ca, cb) in pairs {
        if let Some(t) = coverage.cell_tracks.get(&ca) {
            la.extend(t.iter().copied());
        }
        if let Some(t) = coverage.cell_tracks.get(&cb) {
            lb.extend(t.iter().copied());
        }
    }
    let (thin, thick) = if la.len() <= lb.len() {
        (la.len(), lb.len())
    } else {
        (lb.len(), la.len())
    };
    (thick - thin > 1 && 2 * thin < thick).then_some((thin as u32, thick as u32))
}

/// The departing traffic collected by the best section-worthy third
/// corridor at the join, when any collects enough to make the fork
/// real.
///
/// The test is on the LEAVERS: testing the through traffic instead
/// would let a collinear continuation of the same corridor justify the
/// cut, it shares the through traffic by definition, and chain
/// fragments would hold each other apart forever. The branch must
/// physically meet the join (direct adjacency only: a corridor two
/// cells away, reached by a stub too short to be a section, must not
/// arbitrate a cut it never visibly touches) and must carry enough
/// activities to be a section in its own right, on a corridor used by
/// three activities, one turning off is noise.
#[allow(clippy::too_many_arguments)]
fn branch_collecting_leavers(
    a: usize,
    b: usize,
    supernodes: &[Supernode],
    owner: &CellMap<usize>,
    pairs: &[(Cell, Cell)],
    section_worthy: &[bool],
    leavers: &TrackSet,
    needed: f64,
) -> Option<Vec<u32>> {
    let mut third: HashSet<usize> = HashSet::new();
    for &(ca, cb) in pairs {
        for c in [ca, cb] {
            for dy in -1..=1i32 {
                for dx in -1..=1i32 {
                    if let Some(&o) = owner.get(&(c.0 + dy, c.1 + dx))
                        && o != a
                        && o != b
                        && section_worthy[o]
                    {
                        third.insert(o);
                    }
                }
            }
        }
    }
    // The branch that collects the most leavers, its members sorted; ties
    // break on the smaller member list so the answer is order-free.
    third
        .iter()
        .map(|&o| {
            let mut ids: Vec<u32> = supernodes[o]
                .tracks
                .intersection(leavers)
                .copied()
                .collect();
            ids.sort_unstable();
            ids
        })
        .filter(|ids| ids.len() as f64 >= needed)
        .max_by(|x, y| x.len().cmp(&y.len()).then_with(|| y.cmp(x)))
}

/// The tracks on one side of a join only whose own track begins or
/// stops within its cells, when they reach rule 3's bar: the activities starting or
/// ending here are a significant share of the traffic, so the ground
/// on either side belongs to different populations. Gradual attrition
/// never reaches `needed`: one track ending per join is below
/// `min_activities`.
fn terminus_at_join(
    pairs: &[(Cell, Cell)],
    coverage: &CoverageGrid,
    leavers: &TrackSet,
    needed: f64,
) -> Option<u32> {
    let mut ending: TrackSet = Default::default();
    for &(ca, cb) in pairs {
        for c in [ca, cb] {
            if let Some(t) = coverage.cell_ends.get(&c) {
                ending.extend(t.intersection(leavers).copied());
            }
        }
    }
    (ending.len() as f64 >= needed).then_some(ending.len() as u32)
}

/// Explain the boundaries that survived the merge fixed point: re-run
/// the keep tests read-only on the final components and record the
/// mechanism and the numbers for each. Decisions are made in
/// [`merge_non_fork_boundaries`]; this pass only reports them.
///
/// Returns each record's index in `records` with the cells on both sides
/// of its join, so the caller can name the sections those cells end up in
/// once selection has emitted them.
fn explain_boundaries(
    supernodes: &[Supernode],
    tracks: &[(&str, &[GpsPoint])],
    coverage: &CoverageGrid,
    divergence: f64,
    min_activities: u32,
    section_worthy: &[bool],
    records: &mut Vec<BoundaryRecord>,
) -> Vec<(usize, Vec<Cell>)> {
    let owner = cell_owners(supernodes);
    let boundary = pair_boundaries(supernodes, &owner);
    let mut joins: Vec<(usize, usize)> = boundary.keys().copied().collect();
    joins.sort_unstable();
    let mut sides = Vec::new();
    for (a, b) in joins {
        let pairs = &boundary[&(a, b)];
        let Some(reason) = explain_join(
            a,
            b,
            pairs,
            supernodes,
            &owner,
            tracks,
            coverage,
            divergence,
            min_activities,
            section_worthy,
        ) else {
            continue;
        };
        let (latitude, longitude) = coverage.grid.centre_of(pairs[0].0);
        sides.push((
            records.len(),
            pairs.iter().flat_map(|&(ca, cb)| [ca, cb]).collect(),
        ));
        records.push(BoundaryRecord {
            latitude,
            longitude,
            section_ids: Vec::new(),
            reason,
        });
    }
    sides
}

/// The reason one join was kept, when one of the keep tests holds there.
#[allow(clippy::too_many_arguments)]
fn explain_join(
    a: usize,
    b: usize,
    pairs: &[(Cell, Cell)],
    supernodes: &[Supernode],
    owner: &CellMap<usize>,
    tracks: &[(&str, &[GpsPoint])],
    coverage: &CoverageGrid,
    divergence: f64,
    min_activities: u32,
    section_worthy: &[bool],
) -> Option<BoundaryReason> {
    let (shared, mismatch) = join_usage_mismatch(pairs, coverage);
    if is_usage_boundary(shared, mismatch) {
        return Some(BoundaryReason::UsageChange {
            shared: shared as u32,
            mismatched: mismatch as u32,
        });
    }
    if let Some((thin, thick)) = traffic_cliff(pairs, coverage) {
        return Some(BoundaryReason::TrafficCliff { thin, thick });
    }
    if !section_worthy[a] || !section_worthy[b] {
        return None;
    }
    let through: TrackSet = supernodes[a]
        .tracks
        .intersection(&supernodes[b].tracks)
        .copied()
        .collect();
    if through.is_empty() {
        return None;
    }
    let leavers: TrackSet = supernodes[a]
        .tracks
        .symmetric_difference(&supernodes[b].tracks)
        .copied()
        .collect();
    let needed = (divergence * through.len() as f64).max(min_activities as f64);
    if let Some(collected) = branch_collecting_leavers(
        a,
        b,
        supernodes,
        owner,
        pairs,
        section_worthy,
        &leavers,
        needed,
    ) {
        return Some(BoundaryReason::Fork {
            through: through.len() as u32,
            needed,
            branch_leavers: collected.len() as u32,
            branch_activity_ids: collected
                .iter()
                .map(|&t| tracks[t as usize].0.to_string())
                .collect(),
        });
    }
    terminus_at_join(pairs, coverage, &leavers, needed).map(|ending| BoundaryReason::Terminus {
        through: through.len() as u32,
        needed,
        ending,
    })
}

/// Merge component pairs whose boundary is not a genuine fork.
///
/// A composition change only deserves to end a section when the athlete
/// can see why it ends there. Three reasons qualify: the departing
/// traffic had somewhere else to go (a fork with a section-worthy third
/// corridor), the way the ground is used changes (a pass-class
/// boundary, a turnaround, a lollipop mouth, an oval entrance), or a
/// significant share of the traffic starts or ends at the join (leavers
/// whose own tracks stop there, counted against the fork's bar). Where
/// two components simply meet end-to-end with none, the cut is
/// attrition (activities starting, stopping, or drifting in and out)
/// and the two are one continuous stretch.
fn merge_non_fork_boundaries(
    supernodes: Vec<Supernode>,
    coverage: &CoverageGrid,
    divergence: f64,
    min_activities: u32,
    section_worthy: &[bool],
) -> Vec<Supernode> {
    let owner = cell_owners(&supernodes);
    let boundary = pair_boundaries(&supernodes, &owner);
    let mut joins: Vec<(usize, usize)> = boundary.keys().copied().collect();
    joins.sort_unstable();

    let mut uf: UnionFind<usize> = UnionFind::with_capacity(supernodes.len());
    for i in 0..supernodes.len() {
        uf.make_set(i);
    }
    // Non-section fragments and their adjacent components, for
    // directed absorption after the pairwise decisions.
    let mut frag_neighbours: HashMap<usize, Vec<usize>> = HashMap::new();

    for (a, b) in joins {
        let pairs = &boundary[&(a, b)];
        let (shared, mismatch) = join_usage_mismatch(pairs, coverage);
        if is_usage_boundary(shared, mismatch) {
            continue;
        }
        // A majority usage change is a boundary in its own right: the
        // join neither merges nor lets a fragment absorb across it, or
        // the thin side's ground would wear the thick side's counts.
        if traffic_cliff(pairs, coverage).is_some() {
            continue;
        }

        // Traffic that actually continues through the join, and the
        // traffic that leaves at it.
        let through: TrackSet = supernodes[a]
            .tracks
            .intersection(&supernodes[b].tracks)
            .copied()
            .collect();
        if through.is_empty() {
            continue;
        }
        // Fork arbitration is only meaningful between two components
        // that will both be sections. A fragment that cannot be one is
        // handled by directed absorption below, its under-sampled
        // composition must not fake a fork (a one-cell sliver shares
        // few tracks with its own corridor, so every through runner
        // looks like a leaver).
        if !section_worthy[a] || !section_worthy[b] {
            if !section_worthy[a] {
                frag_neighbours.entry(a).or_default().push(b);
            }
            if !section_worthy[b] {
                frag_neighbours.entry(b).or_default().push(a);
            }
            continue;
        }
        let leavers: TrackSet = supernodes[a]
            .tracks
            .symmetric_difference(&supernodes[b].tracks)
            .copied()
            .collect();
        let needed = (divergence * through.len() as f64).max(min_activities as f64);
        let forked = branch_collecting_leavers(
            a,
            b,
            &supernodes,
            &owner,
            pairs,
            section_worthy,
            &leavers,
            needed,
        )
        .is_some();
        if !forked && terminus_at_join(pairs, coverage, &leavers, needed).is_none() {
            uf.union(&a, &b);
        }
    }

    // Directed absorption: each fragment joins the ONE section-worthy
    // neighbour sharing most of its traffic. One neighbour only, a
    // junction apron touches every arm, and absorbing it into all of
    // them would fuse the junction itself. Pass-class-separated
    // neighbours never appear here (gated above), so a lollipop stem
    // still cannot fall into its loop.
    let mut frags: Vec<usize> = frag_neighbours.keys().copied().collect();
    frags.sort_unstable();
    for f in frags {
        let mut ns = frag_neighbours[&f].clone();
        ns.sort_unstable();
        ns.dedup();
        let best = ns
            .iter()
            .filter(|&&n| section_worthy[n])
            .map(|&n| {
                (
                    supernodes[f]
                        .tracks
                        .intersection(&supernodes[n].tracks)
                        .count(),
                    std::cmp::Reverse(n),
                )
            })
            .max()
            .filter(|&(shared_tracks, _)| shared_tracks > 0);
        if let Some((_, std::cmp::Reverse(n))) = best {
            uf.union(&f, &n);
        }
    }

    regroup(supernodes, &mut uf)
}

/// Fraction of a line's points that revisit ground it has already
/// travelled: a point within `near` metres of an earlier point first
/// reached at least `gap` arc-metres back, with the opening `gap`
/// metres exempt so a closed loop's join is not charged as a revisit.
///
/// A clean line or a single lap scores ~0; a mid-line spin or a
/// directionless junction blob scores high. This enforces the
/// single-pass rule on the rendered representative: the cell-event cut
/// in `portions_for` and `simple_pass_range` misses a spin too tight to
/// dwell between re-entries, so the render guards against it with this.
/// O(n): earlier points enter a `near`-sized spatial hash on a `gap`
/// arc-lag, and the opening `gap` never enters, so a query only meets
/// eligible earlier ground.
pub fn self_pass_penalty(pts: &[GpsPoint], near: f64, gap: f64) -> f64 {
    if pts.is_empty() {
        return 0.0;
    }
    let marks = self_pass_marks(pts, near, gap);
    marks.iter().filter(|&&m| m).count() as f64 / pts.len() as f64
}

/// Per-point revisit marks behind [`self_pass_penalty`]: `true` on the
/// LATER visitor, so a folded line's clean opening stays unmarked and
/// the clean-stretch clip can keep it.
fn self_pass_marks(pts: &[GpsPoint], near: f64, gap: f64) -> Vec<bool> {
    let mut marks = vec![false; pts.len()];
    if pts.len() < 3 {
        return marks;
    }
    let m_lat = M_PER_DEG_LAT;
    let m_lng = M_PER_DEG_LNG_EQUATOR * pts[0].latitude.to_radians().cos();
    let xy: Vec<(f64, f64)> = pts
        .iter()
        .map(|p| (p.latitude * m_lat, p.longitude * m_lng))
        .collect();
    let mut cum = vec![0.0f64; pts.len()];
    for i in 1..pts.len() {
        let (dx, dy) = (xy[i].0 - xy[i - 1].0, xy[i].1 - xy[i - 1].1);
        cum[i] = cum[i - 1] + (dx * dx + dy * dy).sqrt();
    }
    if cum[pts.len() - 1] < gap {
        return marks;
    }
    let near2 = near * near;
    let key = |x: f64, y: f64| ((x / near).floor() as i32, (y / near).floor() as i32);
    let mut grid: CellMap<Vec<(f64, f64)>> = Default::default();
    let mut lag = 0usize;
    for i in 0..pts.len() {
        while lag < i && cum[i] - cum[lag] >= gap {
            if cum[lag] >= gap {
                let (x, y) = xy[lag];
                grid.entry(key(x, y)).or_default().push((x, y));
            }
            lag += 1;
        }
        let (x, y) = xy[i];
        let (cx, cy) = key(x, y);
        let revisit = (-1..=1).any(|dx| {
            (-1..=1).any(|dy| {
                grid.get(&(cx + dx, cy + dy)).is_some_and(|b| {
                    b.iter()
                        .any(|&(ex, ey)| (x - ex).powi(2) + (y - ey).powi(2) < near2)
                })
            })
        });
        if revisit {
            marks[i] = true;
        }
    }
    marks
}

/// Share of a CLOSED line (endpoints within `CLOSE_FRAC` of its length)
/// that runs back over its own ground in the opposite direction: a
/// forward-and-reverse. Only closed lines are scored, so a switchback
/// climb (which climbs away, endpoints far apart) is never charged for
/// its antiparallel hairpin legs, and a clean loop scores ~0 (its
/// ground is travelled once, same sense). Antiparallel pairs must also
/// sit at least `gap` apart ALONG the line: a hairpin-tight corner's
/// two legs are antiparallel within `near` but only a corner's arc
/// apart, the corner's own shape, not a retrace, while an
/// out-and-back's pairs sit a full out-leg apart. Complements
/// [`self_pass_penalty`], which needs an arc gap and so misses the
/// short spurs of an out-and-back that returns to its start.
fn out_and_back_penalty(pts: &[GpsPoint], near: f64, gap: f64) -> f64 {
    if pts.is_empty() {
        return 0.0;
    }
    let marks = out_and_back_marks(pts, near, gap);
    marks.iter().filter(|&&m| m).count() as f64 / pts.len() as f64
}

/// Per-point retrace marks behind [`out_and_back_penalty`]. Both
/// directions of a retraced stretch are marked, the ground genuinely
/// has no single clean pass through it.
fn out_and_back_marks(pts: &[GpsPoint], near: f64, gap: f64) -> Vec<bool> {
    // Derived: a fifth of the retrace gap, so two samples count as the same
    // ground only when well inside the distance that defines a retrace.
    const CLOSE_FRAC: f64 = 0.2;
    let mut marks = vec![false; pts.len()];
    if pts.len() < 5 {
        return marks;
    }
    let m_lat = M_PER_DEG_LAT;
    let m_lng = M_PER_DEG_LNG_EQUATOR * pts[0].latitude.to_radians().cos();
    let xy: Vec<(f64, f64)> = pts
        .iter()
        .map(|p| (p.latitude * m_lat, p.longitude * m_lng))
        .collect();
    let mut cum = vec![0.0f64; pts.len()];
    for i in 1..pts.len() {
        let (dx, dy) = (xy[i].0 - xy[i - 1].0, xy[i].1 - xy[i - 1].1);
        cum[i] = cum[i - 1] + (dx * dx + dy * dy).sqrt();
    }
    let total = cum[pts.len() - 1];
    let last = xy[xy.len() - 1];
    let end = ((last.0 - xy[0].0).powi(2) + (last.1 - xy[0].1).powi(2)).sqrt();
    // Lines under 2×gap sit in the self-pass arc exemptions' blind
    // band, so this test is their only fold judge: a hill-sprint
    // hairpin drifts at the turn and its endpoints sit a quarter of
    // its length apart, over the base gate. Longer lines keep the
    // strict gate, a winding through-corridor may coil past itself
    // without being a retrace.
    let close_frac = if total < 2.0 * gap {
        1.5 * CLOSE_FRAC
    } else {
        CLOSE_FRAC
    };
    if total <= 0.0 || end > close_frac * total {
        return marks;
    }
    let hdg = |i: usize| {
        let a = xy[i.saturating_sub(1)];
        let b = xy[(i + 1).min(xy.len() - 1)];
        let (dx, dy) = (b.0 - a.0, b.1 - a.1);
        let n = (dx * dx + dy * dy).sqrt().max(1e-9);
        (dx / n, dy / n)
    };
    let hd: Vec<(f64, f64)> = (0..xy.len()).map(hdg).collect();
    let near2 = near * near;
    let key = |x: f64, y: f64| ((x / near).floor() as i32, (y / near).floor() as i32);
    let mut grid: CellMap<Vec<usize>> = Default::default();
    for (i, &(x, y)) in xy.iter().enumerate() {
        grid.entry(key(x, y)).or_default().push(i);
    }
    for (i, &(x, y)) in xy.iter().enumerate() {
        let (cx, cy) = key(x, y);
        let anti = (-1..=1).any(|dx| {
            (-1..=1).any(|dy| {
                grid.get(&(cx + dx, cy + dy)).is_some_and(|b| {
                    b.iter().any(|&j| {
                        (cum[i] - cum[j]).abs() >= gap
                            && (x - xy[j].0).powi(2) + (y - xy[j].1).powi(2) < near2
                            && hd[i].0 * hd[j].0 + hd[i].1 * hd[j].1 < -0.5
                    })
                })
            })
        });
        if anti {
            marks[i] = true;
        }
    }
    marks
}

/// A pass that terminates by closing onto its own interior is a loop
/// plus an arrival (or departure) stem: the LOOP is the honest face of
/// lapped ground, and the stem is through-ground the closure disowns.
///
/// The end may be extended along the SAME trace by up to `max_ext_m`
/// to complete the revolution: the pass cutter cuts where re-covering
/// BEGINS, which at a small loop's mouth is a breath before the
/// closure point, so the cut pass ends a few dozen metres short of
/// closing. The extension keeps the render one contiguous real range.
///
/// Returns the loop as a half-open track range when a closure exists
/// and something meaningful changes: a clean closed loop closes onto
/// its own start (nothing to trim, no extension), and a
/// forward-and-reverse ends beside its opening metres (stem under the
/// floor of twice `near`); both return `None`.
fn closing_loop_range(
    track: &[GpsPoint],
    rs: usize,
    re: usize,
    near: f64,
    gap: f64,
    max_ext_m: f64,
) -> Option<(usize, usize)> {
    let n = re - rs;
    if n < 5 {
        return None;
    }
    let m_lat = M_PER_DEG_LAT;
    let m_lng = M_PER_DEG_LNG_EQUATOR * track[rs].latitude.to_radians().cos();
    // Extend the frame past the cut while the extension stays short.
    let mut ext_re = re;
    let mut ext_m = 0.0;
    while ext_re < track.len() && ext_m < max_ext_m {
        ext_m += crate::geo_utils::haversine_distance(&track[ext_re - 1], &track[ext_re]);
        ext_re += 1;
    }
    let pts = &track[rs..ext_re];
    let xy: Vec<(f64, f64)> = pts
        .iter()
        .map(|p| (p.latitude * m_lat, p.longitude * m_lng))
        .collect();
    let mut cum = vec![0.0f64; pts.len()];
    for i in 1..pts.len() {
        let (dx, dy) = (xy[i].0 - xy[i - 1].0, xy[i].1 - xy[i - 1].1);
        cum[i] = cum[i - 1] + (dx * dx + dy * dy).sqrt();
    }
    let min_stem = 2.0 * near;
    let near2 = near * near;
    let d2 = |a: (f64, f64), b: (f64, f64)| (a.0 - b.0).powi(2) + (a.1 - b.1).powi(2);
    // Earliest end (never before the original cut) that closes onto
    // the latest possible interior point of the ORIGINAL pass.
    for end_k in n - 1..pts.len() {
        let mut start_at: Option<usize> = None;
        for j in 0..n - 1 {
            if cum[end_k] - cum[j] >= gap && d2(xy[end_k], xy[j]) < near2 {
                start_at = Some(j);
            }
        }
        if let Some(j) = start_at {
            let meaningful = cum[j] >= min_stem || end_k > n - 1;
            let kept = cum[end_k] - cum[j];
            // The revolution must live in the PASS: the extension may
            // complete a trimmed ring but never supply most of the
            // loop, or any route that later wanders back near a pass
            // end would fabricate a lap from post-pass travel.
            let ext_m = cum[end_k] - cum[n - 1].min(cum[end_k]);
            if meaningful && kept >= gap && 2.0 * ext_m <= kept {
                return Some((rs + j, rs + end_k + 1));
            }
            return None;
        }
    }
    // No end closure: a loop first, then a departure stem, the start
    // is revisited later, and the loop before the stem is the face.
    let total = cum[n - 1];
    for j in (1..n).rev() {
        if cum[j] >= gap && d2(xy[0], xy[j]) < near2 {
            if total - cum[j] >= min_stem {
                return Some((rs, rs + j + 1));
            }
            return None;
        }
    }
    None
}

/// The longest fold-free stretch of a line: the maximal contiguous run
/// of points carrying neither a self-pass revisit mark nor a retrace
/// mark, as a half-open index range. A clean line returns the whole
/// range.
fn longest_clean_range(pts: &[GpsPoint], near: f64, gap: f64) -> (usize, usize) {
    if pts.is_empty() {
        return (0, 0);
    }
    let sp = self_pass_marks(pts, near, gap);
    let oab = out_and_back_marks(pts, near, gap);
    let mut best = (0usize, 0usize);
    let mut best_m = -1.0f64;
    let mut run = 0usize;
    let mut run_m = 0.0f64;
    for i in 0..pts.len() {
        if sp[i] || oab[i] {
            run = i + 1;
            run_m = 0.0;
            continue;
        }
        if i > run {
            run_m += crate::geo_utils::haversine_distance(&pts[i - 1], &pts[i]);
        }
        if run_m > best_m {
            best_m = run_m;
            best = (run, i + 1);
        }
    }
    best
}

/// Every contributing track's single-pass portion through a component.
///
/// The run is found on the dilated cell set (jitter tolerance mid-run),
/// trimmed back to core cells so neighbouring sections don't annex each
/// other's halo, then reduced to a simple pass.
fn portions_for(
    node: &Supernode,
    coverage: &CoverageGrid,
    sport_tracks: &[(&str, &[GpsPoint])],
    config: &SectionConfig,
    cell_size: f64,
    tun: &Tunables,
) -> Vec<Portion> {
    let core: CellSet = node.cells.iter().copied().collect();
    let mut cell_set: CellSet =
        FastSet::with_capacity_and_hasher(node.cells.len() * 9, Default::default());
    for c in &node.cells {
        for dy in -1..=1i32 {
            for dx in -1..=1i32 {
                cell_set.insert((c.0 + dy, c.1 + dx));
            }
        }
    }

    let pass_grid = CellGrid::new(cell_size / tun.pass_subgrid, coverage.ref_lat);
    // Canonical portion order: by activity id, never by arrival index.
    // The anchor and every tie-break downstream inherit this order, so
    // the catalogue stays a pure function of the activity set.
    let mut t_indices: Vec<u32> = node.tracks.iter().copied().collect();
    t_indices.sort_unstable_by(|&a, &b| {
        sport_tracks[a as usize]
            .0
            .cmp(sport_tracks[b as usize].0)
            .then(a.cmp(&b))
    });

    let mut portions: Vec<Portion> = Vec::new();
    for &t_idx in &t_indices {
        let pts = sport_tracks[t_idx as usize].1;
        for (s, e, dist) in track_portions(
            pts,
            &coverage.keep[t_idx as usize],
            &core,
            &cell_set,
            &coverage.grid,
            &pass_grid,
            cell_size,
            config,
            tun,
        ) {
            portions.push((t_idx as usize, s, e, dist));
        }
    }
    portions
}

/// One track's passes over one supernode's ground: the per-track half of
/// [`portions_for`], independent of every other track.
///
/// A crossing is a traversal, so both separators are walked: each return
/// to the cell set is its own run, each re-covering within a run its own
/// pass.
#[allow(clippy::too_many_arguments)]
fn track_portions(
    pts: &[GpsPoint],
    keep: &[(usize, usize)],
    core: &CellSet,
    cell_set: &CellSet,
    grid: &CellGrid,
    pass_grid: &CellGrid,
    cell_size: f64,
    config: &SectionConfig,
    tun: &Tunables,
) -> Vec<(usize, usize, f64)> {
    let mut out: Vec<(usize, usize, f64)> = Vec::new();
    // Walk each lift-free range on its own: excluded ground is not
    // usable geometry even when the component touches both of its
    // ends (a base station and a summit do exactly that).
    for &(rs, re) in keep {
        for (run_s, run_e, _) in runs_in_cells(&pts[rs..=re], cell_set, grid) {
            let mut s = rs + run_s;
            let mut e = rs + run_e;
            while s < e && !core.contains(&grid.cell_of(pts[s].latitude, pts[s].longitude)) {
                s += 1;
            }
            while e > s && !core.contains(&grid.cell_of(pts[e - 1].latitude, pts[e - 1].longitude))
            {
                e -= 1;
            }
            if e <= s + 1 {
                continue;
            }
            let limit = e;
            for (ps, pe) in simple_pass_ranges(&pts[s..e], pass_grid, tun) {
                let start = s + ps;
                let end = s + pe;
                if end <= start + 1 {
                    continue;
                }
                if let Some(p) = finish_pass(pts, start, end, limit, cell_size, config) {
                    out.push(p);
                }
            }
        }
    }
    out
}

/// Close and measure one pass. `None` unless it stands alone as
/// section-length ground.
fn finish_pass(
    pts: &[GpsPoint],
    s: usize,
    end: usize,
    limit: usize,
    cell_size: f64,
    config: &SectionConfig,
) -> Option<(usize, usize, f64)> {
    {
        let mut e = end;
        let mut dist = crate::matching::calculate_route_distance(&pts[s..e]);
        // Closure snap: the cut lands on a coarse cell boundary, which
        // can stop a loop up to a cell short of actually closing. If
        // the pass already nearly closes, slide the end forward (within
        // ~1.5 cells of travel) to the true closest-return point. An
        // out-and-back's cut sits at the turnaround, nowhere near its
        // start, so this touches loops only.
        let gap = crate::geo_utils::haversine_distance(&pts[e - 1], &pts[s]);
        if gap < 2.0 * cell_size && dist > 4.0 * cell_size {
            let mut best = gap;
            let mut best_e = e;
            let mut travelled = 0.0;
            let mut j = e;
            while j < limit && travelled < 1.5 * cell_size {
                travelled += crate::geo_utils::haversine_distance(&pts[j - 1], &pts[j]);
                let d = crate::geo_utils::haversine_distance(&pts[j], &pts[s]);
                if d < best {
                    best = d;
                    best_e = j + 1;
                }
                j += 1;
            }
            if best_e > e {
                e = best_e;
                dist = crate::matching::calculate_route_distance(&pts[s..e]);
            }
        }
        if dist >= config.min_section_length && dist <= config.max_section_length {
            Some((s, e, dist))
        } else {
            None
        }
    }
}

/// Pass matcher for a section's drawn line: the same cell-run and
/// single-pass machinery detection uses, held to the line.
///
/// A pass counts only when it covers the entire line on the ground. Each
/// single pass is cut to its runs of points within the tolerance of the
/// line, [`GROUND_TOL_M`] plus any lateral tolerance, bridging
/// [`TRACK_GAP_POINTS`](super::TRACK_GAP_POINTS) points beyond it. A run
/// counts when every station of the line lies within that same tolerance
/// of it: it reaches both ends, so GPS that starts or stops up to one
/// tolerance short of an end still counts, and it runs between them. The
/// run is then trimmed to its points nearest the line's two ends. A
/// parallel path beyond the tolerance, a brush, and a clean pass over part
/// of the line never count; a lap, a return leg, and an interval rep each
/// count once.
pub(super) struct LineMatcher {
    grid: CellGrid,
    pass_grid: CellGrid,
    /// The line's cells grown by the lateral tolerance and one ring of
    /// jitter: where a candidate pass is looked for.
    dilated: CellSet,
    /// The line's segments, asked whether a pass point is on the ground.
    line_index: SegmentIndex,
    /// The tolerance a pass runs within, and the cell of `line_index`.
    tol_m: f64,
    stations: Vec<GpsPoint>,
    first: GpsPoint,
    last: GpsPoint,
    ref_lat: f64,
}

/// `cells` and every cell within `rings` cells of one, square rings.
fn grow_cells(cells: &CellSet, rings: i32) -> CellSet {
    let side = (2 * rings + 1) as usize;
    let mut grown: CellSet =
        FastSet::with_capacity_and_hasher(cells.len() * side * side, Default::default());
    // Builds a set, so only membership survives.
    #[allow(clippy::iter_over_hash_type)]
    for c in cells {
        for dy in -rings..=rings {
            for dx in -rings..=rings {
                grown.insert((c.0 + dy, c.1 + dx));
            }
        }
    }
    grown
}

impl LineMatcher {
    pub(super) fn new(line: &[GpsPoint], config: &SectionConfig) -> Self {
        Self::with_lateral_tolerance(line, config, 0.0)
    }

    /// `lateral_m` is how far beyond [`GROUND_TOL_M`] a pass may run from
    /// the line and still count. Zero is the detection bar.
    pub(super) fn with_lateral_tolerance(
        line: &[GpsPoint],
        config: &SectionConfig,
        lateral_m: f64,
    ) -> Self {
        // A line turned end for end is the same ground, so nothing here may
        // read which end comes first: the projection takes the higher latitude
        // of the two ends, and each segment's cells are walked from the same
        // end.
        let cell_size = cluster_cell_size(config);
        let ref_lat = match (line.first(), line.last()) {
            (Some(a), Some(b)) => a.latitude.max(b.latitude),
            _ => 0.0,
        };
        let grid = CellGrid::new(cell_size, ref_lat);
        let mut core: CellSet = Default::default();
        for w in line.windows(2) {
            let a = grid.cell_of(w[0].latitude, w[0].longitude);
            let b = grid.cell_of(w[1].latitude, w[1].longitude);
            if bridges(&grid, &w[0], &w[1], Tunables::DEFAULT.bridge_max_m) {
                core.extend(bresenham_cells(a.min(b), a.max(b)));
            } else {
                core.extend([a, b]);
            }
        }
        let tol_m = GROUND_TOL_M + lateral_m.max(0.0);
        // The candidate search reaches past the tolerance by one ring of
        // jitter, as portions_for grants, so the cut below decides.
        let dilated = grow_cells(&core, (tol_m / cell_size).ceil() as i32 + 1);
        let pass_grid = CellGrid::new(cell_size / Tunables::DEFAULT.pass_subgrid, ref_lat);
        let (_, station_ix) = line_stations(line);
        let origin = GpsPoint::new(0.0, 0.0);
        Self {
            grid,
            pass_grid,
            dilated,
            line_index: SegmentIndex::new(line, ref_lat, tol_m),
            tol_m,
            stations: station_ix.iter().map(|&k| line[k]).collect(),
            first: line.first().copied().unwrap_or(origin),
            last: line.last().copied().unwrap_or(origin),
            ref_lat,
        }
    }

    /// Every qualifying pass of `track` over the line, as exclusive
    /// index ranges in track order.
    pub(super) fn passes(&self, track: &[GpsPoint]) -> Vec<(usize, usize)> {
        let tun = &Tunables::DEFAULT;
        let mut out = Vec::new();
        if self.stations.is_empty() {
            return out;
        }
        let closed = crate::geo_utils::haversine_distance(&self.first, &self.last) <= GROUND_TOL_M;
        for (run_s, run_e, _) in runs_in_cells(track, &self.dilated, &self.grid) {
            // The look-back and the remainder search revisit the same points,
            // and every range they search lies inside this run.
            let mut near = NearMemo::new(run_s, run_e);
            // The splitter cuts a turnaround once the return has re-entered
            // ground the pass already covered, a few points past the turn.
            // A pass straight after a counted one starts where that one was
            // trimmed, so a return from a turn at the line's end still
            // reaches that end.
            let mut counted_to: Option<(usize, usize)> = None;
            // Where the ranges since the last counted pass began. The
            // splitter may cut a stretch that runs the line whole a few
            // points after it re-entered the ground, leaving its first
            // part at the tail of the range before; that range counted
            // nothing, so the next one looks back to where they began.
            let mut uncounted_from: Option<usize> = None;
            for (ps, pe) in simple_pass_ranges(&track[run_s..run_e], &self.pass_grid, tun) {
                let (start, end) = (run_s + ps, run_s + pe);
                let from = match counted_to {
                    Some((cut, trimmed)) if cut == start => trimmed.min(start),
                    _ => uncounted_from.unwrap_or(start),
                };
                counted_to = None;
                let found = self.passes_within(track, from, end, false, closed, &mut near);
                let counted = !found.is_empty();
                if let Some(&(_, last_end)) = found.last() {
                    counted_to = Some((end, last_end));
                }
                out.extend(found);
                uncounted_from = if counted {
                    None
                } else {
                    Some(from.min(uncounted_from.unwrap_or(start)))
                };
            }
        }
        out
    }

    /// Every pass of `track[start..end]` over the line, in track order. A
    /// ground run that covers the line may hold several traversals when
    /// the splitter made no cut between them: it is trimmed to the pass
    /// nearest the line's ends, and the stretches ahead of and behind that
    /// pass are searched the same way until one covers nothing.
    fn passes_within(
        &self,
        track: &[GpsPoint],
        start: usize,
        end: usize,
        remainder: bool,
        closed: bool,
        near: &mut NearMemo,
    ) -> Vec<(usize, usize)> {
        let mut out = Vec::new();
        for (s, e) in self.ground_runs(track, start, end, near) {
            if !self.covers_line(&track[s..e]) {
                continue;
            }
            let (a, b) = self.nearest_ends(track, s, e);
            // A run nearest both ends at one point only approaches the line:
            // a wide tolerance lets it cover a short line from one end. A
            // closed line's ends are one place, so any run qualifies and a
            // lap keeps the run it came with.
            if closed || a != b {
                let pass = if closed {
                    (s, e)
                } else {
                    (a.min(b), a.max(b) + 1)
                };
                // A stretch set aside by a trim counts only when it comes
                // within the ground tolerance of both of the line's ends: a
                // wide lateral tolerance lets part of a leg cover the whole
                // line.
                if remainder && !self.ends_within_tolerance(track, pass) {
                    continue;
                }
                out.extend(self.passes_within(track, s, pass.0, true, closed, near));
                out.push(pass);
                out.extend(self.passes_within(track, pass.1, e, true, closed, near));
            }
        }
        out
    }

    /// Whether the points of `track[pass.0..pass.1]` nearest the line's
    /// first and last points each lie within [`GROUND_TOL_M`] of them.
    fn ends_within_tolerance(&self, track: &[GpsPoint], pass: (usize, usize)) -> bool {
        let reach = |target: &GpsPoint| {
            track[pass.0..pass.1]
                .iter()
                .map(|p| crate::geo_utils::haversine_distance(p, target))
                .fold(f64::INFINITY, f64::min)
                <= GROUND_TOL_M
        };
        reach(&self.first) && reach(&self.last)
    }

    /// The runs of `track[start..end]` within the tolerance of the line.
    fn ground_runs(
        &self,
        track: &[GpsPoint],
        start: usize,
        end: usize,
        near: &mut NearMemo,
    ) -> Vec<(usize, usize)> {
        ground_runs_by(end - start, |i| {
            near.get(start + i, || self.line_index.near(&track[start + i]))
        })
        .into_iter()
        .map(|(s, e)| (start + s, start + e))
        .collect()
    }

    /// Whether every station of the line lies within the tolerance of the
    /// run, so the run reaches both ends and runs between them. A tolerance
    /// wider than the line makes this vacuous, since one point near the
    /// line then covers it: [`Self::nearest_ends`] is the guard.
    fn covers_line(&self, run: &[GpsPoint]) -> bool {
        let reach = RunReach::new(run, self.ref_lat, self.tol_m);
        self.stations.iter().all(|p| reach.near(p))
    }

    /// The points of `track[s..e]` nearest the line's first and last
    /// points, the earliest on a tie. Each distance is taken once.
    fn nearest_ends(&self, track: &[GpsPoint], s: usize, e: usize) -> (usize, usize) {
        let (mut a, mut b) = (s, s);
        let (mut da, mut db) = (f64::INFINITY, f64::INFINITY);
        for (i, p) in track.iter().enumerate().take(e).skip(s) {
            let d = crate::geo_utils::haversine_distance(p, &self.first);
            if i == s || d.total_cmp(&da).is_lt() {
                (a, da) = (i, d);
            }
            let d = crate::geo_utils::haversine_distance(p, &self.last);
            if i == s || d.total_cmp(&db).is_lt() {
                (b, db) = (i, d);
            }
        }
        (a, b)
    }
}

/// Whether each point of one candidate run lies on a line's ground, asked
/// at most once per point.
struct NearMemo {
    base: usize,
    marks: Vec<Option<bool>>,
}

impl NearMemo {
    fn new(start: usize, end: usize) -> Self {
        Self {
            base: start,
            marks: vec![None; end - start],
        }
    }

    fn get(&mut self, i: usize, near: impl FnOnce() -> bool) -> bool {
        *self.marks[i - self.base].get_or_insert_with(near)
    }
}

/// [`portions_for`] through the per-track leaf memo: the node's cell set
/// is interned once, then each member track hits on its own complete
/// fingerprint or computes via the same [`track_portions`] the direct path
/// uses. Observationally identical to [`portions_for`] (the warm/cold
/// certificate pins it); on saturated ground a new activity leaves every
/// existing member's entry valid and pays only for its own cut.
#[allow(clippy::too_many_arguments)]
fn portions_for_memo(
    leaves: &mut LeafMemos,
    node: &Supernode,
    coverage: &CoverageGrid,
    sport_tracks: &[(&str, &[GpsPoint])],
    config: &SectionConfig,
    cell_size: f64,
    tun: &Tunables,
) -> Vec<Portion> {
    // A fully warm node never reads its cell sets, so they wait for the
    // first track that misses `node_portions`.
    let mut sets: Option<(CellSet, CellSet)> = None;
    let pass_grid = CellGrid::new(cell_size / tun.pass_subgrid, coverage.ref_lat);

    let mut t_indices: Vec<u32> = node.tracks.iter().copied().collect();
    t_indices.sort_unstable_by(|&a, &b| {
        sport_tracks[a as usize]
            .0
            .cmp(sport_tracks[b as usize].0)
            .then(a.cmp(&b))
    });
    let mut cells_sorted = node.cells.clone();
    cells_sorted.sort_unstable();
    let node_id = leaves.node_sets.id(cells_sorted);

    // Pass 1 does every lookup and intern in track order. Writes wait for
    // pass 3, so a key an earlier track will insert resolves through the
    // pending maps exactly as the serial lookup would have hit it.
    let mut portions: Vec<Portion> = Vec::new();
    let mut steps: Vec<PortionStep> = Vec::new();
    let mut misses: Vec<(Option<TrackPortionKey>, u32)> = Vec::new();
    let mut pending_node: HashMap<TrackPortionKey, usize> = HashMap::new();
    let mut pending_key: HashMap<TrackPortionKey, usize> = HashMap::new();
    #[cfg(feature = "profile")]
    let (mut pfm_pairs, mut pfm_miss, mut pfm_l2) = (0usize, 0usize, 0usize);
    #[cfg(feature = "profile")]
    let t_pfm = web_time::Instant::now();
    for &t_idx in &t_indices {
        let (id, pts) = sport_tracks[t_idx as usize];
        let tn = track_num(leaves, id);
        #[cfg(feature = "profile")]
        {
            pfm_pairs += 1;
        }
        let node_key = TrackPortionKey {
            track: tn,
            cells: node_id,
            keep: coverage.keep[t_idx as usize].clone(),
            ref_lat_bits: coverage.ref_lat.to_bits(),
            cell_size_bits: cell_size.to_bits(),
            min_len_bits: config.min_section_length.to_bits(),
            max_len_bits: config.max_section_length.to_bits(),
        };
        if let Some(hit) = leaves.node_portions.get(&node_key) {
            if steps.is_empty() {
                for &(ps, pe, dist) in hit {
                    portions.push((t_idx as usize, ps, pe, dist));
                }
            } else {
                steps.push(PortionStep::Ready(t_idx, hit.clone()));
            }
            continue;
        }
        if let Some(&earlier) = pending_node.get(&node_key) {
            steps.push(PortionStep::Same(t_idx, earlier));
            continue;
        }
        #[cfg(feature = "profile")]
        {
            pfm_l2 += 1;
        }
        let (core, cell_set) = sets.get_or_insert_with(|| node_cell_sets(node));
        let local: Vec<(Cell, bool)> = {
            let footprint = leaves
                .footprints
                .entry(FootprintKey {
                    track: tn,
                    ref_lat_bits: coverage.ref_lat.to_bits(),
                    cell_size_bits: cell_size.to_bits(),
                })
                .or_insert_with(|| track_footprint(pts, &coverage.grid));
            footprint
                .iter()
                .filter(|c| cell_set.contains(c))
                .map(|c| (*c, core.contains(c)))
                .collect()
        };
        let cells_id = leaves.cell_sets.id(local);
        let key = TrackPortionKey {
            track: tn,
            cells: cells_id,
            keep: coverage.keep[t_idx as usize].clone(),
            ref_lat_bits: coverage.ref_lat.to_bits(),
            cell_size_bits: cell_size.to_bits(),
            min_len_bits: config.min_section_length.to_bits(),
            max_len_bits: config.max_section_length.to_bits(),
        };
        let cut = if let Some(hit) = leaves.track_portions.get(&key) {
            PortionCut::Hit(hit.clone())
        } else if let Some(&m) = pending_key.get(&key) {
            PortionCut::Miss(m, false)
        } else {
            #[cfg(feature = "profile")]
            {
                pfm_miss += 1;
            }
            let m = misses.len();
            pending_key.insert(key.clone(), m);
            misses.push((Some(key), t_idx));
            PortionCut::Miss(m, true)
        };
        pending_node.insert(node_key.clone(), steps.len());
        steps.push(PortionStep::Cut(t_idx, node_key, cut));
    }

    // Pass 2: each miss is pure in its own track, so they run side by side.
    let fresh: Vec<Vec<(usize, usize, f64)>> = match &sets {
        Some((core, cell_set)) if !misses.is_empty() => {
            let cut_one = |&(_, t_idx): &(Option<TrackPortionKey>, u32)| {
                track_portions(
                    sport_tracks[t_idx as usize].1,
                    &coverage.keep[t_idx as usize],
                    core,
                    cell_set,
                    &coverage.grid,
                    &pass_grid,
                    cell_size,
                    config,
                    tun,
                )
            };
            #[cfg(feature = "parallel")]
            {
                use rayon::prelude::*;
                if misses.len() >= PORTION_MISS_PAR_MIN {
                    misses.par_iter().map(cut_one).collect()
                } else {
                    misses.iter().map(cut_one).collect()
                }
            }
            #[cfg(not(feature = "parallel"))]
            {
                misses.iter().map(cut_one).collect()
            }
        }
        _ => Vec::new(),
    };

    // Pass 3 writes the memos and the portions in the serial order.
    let mut resolved: Vec<Vec<(usize, usize, f64)>> = Vec::with_capacity(steps.len());
    for step in steps {
        let (t_idx, cuts) = match step {
            PortionStep::Ready(t_idx, cuts) => (t_idx, cuts),
            PortionStep::Same(t_idx, earlier) => (t_idx, resolved[earlier].clone()),
            PortionStep::Cut(t_idx, node_key, cut) => {
                let cuts = match cut {
                    PortionCut::Hit(cuts) => cuts,
                    PortionCut::Miss(m, first) => {
                        if first {
                            let key = misses[m].0.take().expect("miss key taken once");
                            leaves.track_portions.insert(key, fresh[m].clone());
                        }
                        fresh[m].clone()
                    }
                };
                leaves.node_portions.insert(node_key, cuts.clone());
                (t_idx, cuts)
            }
        };
        for &(ps, pe, dist) in &cuts {
            portions.push((t_idx as usize, ps, pe, dist));
        }
        resolved.push(cuts);
    }
    #[cfg(feature = "profile")]
    {
        eprintln!("PROFILE pfm_calls 1");
        eprintln!("PROFILE pfm_pairs {pfm_pairs}");
        eprintln!("PROFILE pfm_l2 {pfm_l2}");
        eprintln!("PROFILE pfm_miss {pfm_miss}");
        eprintln!("PROFILE pfm_us {}", t_pfm.elapsed().as_micros());
    }
    portions
}

/// Below this many misses a node cuts its tracks inline: the rayon
/// fan-out costs more than it saves.
#[cfg(feature = "parallel")]
const PORTION_MISS_PAR_MIN: usize = 4;

/// One track's place in [`portions_for_memo`]'s serial order, held until
/// the deferred cuts are in.
enum PortionStep {
    Ready(u32, Vec<(usize, usize, f64)>),
    /// The same node key as an earlier step, which the serial walk would
    /// have found already inserted.
    Same(u32, usize),
    Cut(u32, TrackPortionKey, PortionCut),
}

enum PortionCut {
    Hit(Vec<(usize, usize, f64)>),
    /// An index into the misses, and whether this step is the one that
    /// inserts it into `track_portions`.
    Miss(usize, bool),
}

/// A node's core cells and the same cells dilated by one in every
/// direction, the ground a crossing may wander over.
fn node_cell_sets(node: &Supernode) -> (CellSet, CellSet) {
    let core: CellSet = node.cells.iter().copied().collect();
    let mut cell_set: CellSet =
        FastSet::with_capacity_and_hasher(node.cells.len() * 9, Default::default());
    for c in &node.cells {
        for dy in -1..=1i32 {
            for dx in -1..=1i32 {
                cell_set.insert((c.0 + dy, c.1 + dx));
            }
        }
    }
    (core, cell_set)
}

/// The sorted distinct cells a track's points fall in. Consecutive points
/// mostly share a cell, so skipping repeats keeps the scratch small, and
/// the memo keeps it for the cache's life, so it is held at its length.
fn track_footprint(pts: &[GpsPoint], grid: &CellGrid) -> Vec<Cell> {
    let mut cells: Vec<Cell> = Vec::new();
    for p in pts {
        let c = grid.cell_of(p.latitude, p.longitude);
        if cells.last() != Some(&c) {
            cells.push(c);
        }
    }
    cells.sort_unstable();
    cells.dedup();
    cells.shrink_to_fit();
    cells
}

/// Tracks passing within ~2 cells of the component: the population
/// that had the opportunity to traverse it. Support floors scale with
/// opportunity, not global corpus size, a trail only reachable by the
/// few who go there is not held to the whole corpus's bar, while busy
/// town ground is.
fn opportunity(leaves: &mut LeafMemos, node: &Supernode, coverage: &CoverageGrid) -> usize {
    let mut cells = node.cells.clone();
    cells.sort_unstable();
    if let Some(hit) = coverage
        .opportunity
        .lock()
        .unwrap_or_else(|e| e.into_inner())
        .get(&cells)
    {
        return *hit;
    }
    let set_id = leaves.node_sets.id(cells.clone());
    let total = coverage.track_ids.len();
    // Neighbourhoods overlap heavily along a corridor; each cell is read
    // once, the union is the same.
    let mut seen: CellSet =
        FastSet::with_capacity_and_hasher(node.cells.len() * 25, Default::default());
    for c in &node.cells {
        for dy in -2..=2i32 {
            for dx in -2..=2i32 {
                seen.insert((c.0 + dy, c.1 + dx));
            }
        }
    }
    let n = match leaves.opportunities.get(&set_id) {
        // The grid folded new tracks onto the same cell maps: the tracks
        // already counted sit where they sat, so only the newcomers can
        // join the neighbourhood.
        Some(&(generation, counted, n))
            if generation == coverage.generation && counted <= total =>
        {
            let joined = (counted..total)
                .filter(|&t| {
                    let t = t as u32;
                    seen.iter().any(|c| {
                        coverage
                            .cell_tracks
                            .get(c)
                            .is_some_and(|ts| ts.contains(&t))
                    })
                })
                .count();
            n + joined
        }
        _ => {
            let tracks: TrackSet = seen
                .iter()
                .filter_map(|c| coverage.cell_tracks.get(c))
                .flat_map(|ts| ts.iter().copied())
                .collect();
            tracks.len()
        }
    };
    leaves
        .opportunities
        .insert(set_id, (coverage.generation, total, n));
    coverage
        .opportunity
        .lock()
        .unwrap_or_else(|e| e.into_inner())
        .insert(cells, n);
    n
}

/// Support test: enough activities traverse this stretch for it to be a
/// section, with the visit floor scaling by length and opportunity.
/// Occasion support for a set of portions: the count of distinct
/// calendar DAYS among known starts (plus one per track with no known
/// start), and the span between the earliest and latest known start.
/// Together they answer the support question: ground is repeated when
/// it is visited on enough separate days AND those days stretch beyond
/// one stay ([`Tunables::occasion_span_h`]). Day counting alone cannot
/// tell a two-day trip from two commute days; the span can, a trip is
/// compact, routine stretches over weeks.
fn occasion_support(portions: &[Portion], epochs: &[Option<i64>]) -> (usize, Option<i64>, usize) {
    let mut days: HashSet<i64> = HashSet::with_capacity(portions.len());
    let mut undated_tracks: HashSet<usize> = HashSet::new();
    let (mut lo, mut hi) = (i64::MAX, i64::MIN);
    for &(t, ..) in portions {
        match epochs[t] {
            Some(e) => {
                days.insert(e.div_euclid(86_400));
                lo = lo.min(e);
                hi = hi.max(e);
            }
            None => {
                undated_tracks.insert(t);
            }
        }
    }
    let undated = undated_tracks.len();
    let span = (days.len() >= 2).then(|| hi - lo);
    (undated + days.len(), span, undated)
}

/// Distinct support days for one cell's contributing track ids: known
/// starts count by calendar day, unknown starts each count alone. The
/// span requirement binds at the candidate level, not per cell.
fn cell_support_days(epochs: &[Option<i64>]) -> usize {
    let mut days: HashSet<i64> = HashSet::with_capacity(epochs.len());
    let mut undated = 0usize;
    for e in epochs {
        match e {
            Some(e) => {
                days.insert(e.div_euclid(86_400));
            }
            None => undated += 1,
        }
    }
    undated + days.len()
}

/// Visits a stretch must be seen on to be a section: the length tier
/// of the portions' median distance, scaled by the opportunity.
fn required_for_portions(portions: &[Portion], fallback_len: f64, corpus: usize) -> usize {
    let mut lens: Vec<f64> = portions.iter().map(|p| p.3).collect();
    lens.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let median_len = lens.get(lens.len() / 2).copied().unwrap_or(fallback_len);
    required_visits_for_length(median_len, corpus) as usize
}

fn has_support(
    portions: &[Portion],
    fallback_len: f64,
    config: &SectionConfig,
    corpus: usize,
    epochs: &[Option<i64>],
    span_s: i64,
) -> bool {
    let required = required_for_portions(portions, fallback_len, corpus);
    has_support_at(portions, required, config, epochs, span_s)
}

/// The support test against a visit floor already derived, so a caller
/// that must hold a population to the floor that created its section
/// can pass that number instead of re-deriving it from distances
/// measured along a different line.
fn has_support_at(
    portions: &[Portion],
    required: usize,
    config: &SectionConfig,
    epochs: &[Option<i64>],
    span_s: i64,
) -> bool {
    let (days, span, undated) = occasion_support(portions, epochs);
    if days < required.max(config.min_activities as usize) {
        return false;
    }
    // The span binds only when every contributing visit is dated: a
    // fully-known history that fits inside one stay is one visit to
    // the place, however many days it filled. Any unknown start
    // restores the classic activity-counting benefit of the doubt.
    match span {
        Some(s) if undated == 0 => s >= span_s,
        _ => true,
    }
}

/// The maximal runs of `points` on the ground, as `on_ground` judges it,
/// bridging up to [`TRACK_GAP_POINTS`](super::TRACK_GAP_POINTS) points off
/// it, each ending at its last point on the ground. A run of one point is
/// no run.
fn ground_runs(points: &[GpsPoint], on_ground: impl Fn(&GpsPoint) -> bool) -> Vec<(usize, usize)> {
    ground_runs_by(points.len(), |i| on_ground(&points[i]))
}

/// [`ground_runs`] over `len` points, each judged by its index.
fn ground_runs_by(len: usize, mut on_ground: impl FnMut(usize) -> bool) -> Vec<(usize, usize)> {
    let mut runs = Vec::new();
    let mut open: Option<usize> = None;
    let mut last_near = 0;
    for i in 0..len {
        if on_ground(i) {
            if open.is_none() {
                open = Some(i);
            }
            last_near = i;
        } else if let Some(s) = open
            && i - last_near > super::TRACK_GAP_POINTS
        {
            runs.push((s, last_near + 1));
            open = None;
        }
    }
    if let Some(s) = open {
        runs.push((s, last_near + 1));
    }
    runs.retain(|&(s, e)| e >= s + 2);
    runs
}

/// One ground run, asked which of a line's stations lie within `tol_m` of
/// it. A run that covers every station of a stretch runs that stretch
/// whole: the one test [`LineMatcher`] counts a pass by and
/// [`ContributorReach::floor_stretch`] finds the drawn stretch by, so the
/// floor never draws a line its own recount empties.
struct RunReach {
    index: SegmentIndex,
    /// The run's extent grown by the tolerance, so a station beyond it is
    /// refused without a grid lookup.
    lat: (f64, f64),
    lng: (f64, f64),
}

impl RunReach {
    fn new(run: &[GpsPoint], ref_lat: f64, tol_m: f64) -> Self {
        let d_lat = tol_m / M_PER_DEG_LAT;
        let d_lng = tol_m / (M_PER_DEG_LNG_EQUATOR * ref_lat.to_radians().cos()).max(1.0);
        let bb = crate::geo_utils::compute_bounds(run);
        RunReach {
            index: SegmentIndex::new(run, ref_lat, tol_m),
            lat: (bb.min_lat - d_lat, bb.max_lat + d_lat),
            lng: (bb.min_lng - d_lng, bb.max_lng + d_lng),
        }
    }

    fn near(&self, p: &GpsPoint) -> bool {
        (self.lat.0..=self.lat.1).contains(&p.latitude)
            && (self.lng.0..=self.lng.1).contains(&p.longitude)
            && self.index.near(p)
    }
}

/// Minimum arc between the stations a line is checked at. Derived from
/// `GROUND_TOL_M` as a fifth of it, so a run's ends land within about a
/// fifth of the tolerance a pass may stray, and each station is a distance
/// check against a grid rather than every line point.
const STATION_M: f64 = GROUND_TOL_M / 5.0;

/// Whether a rendered line is a duplicate of ground already accepted: it
/// touches that ground and adds less unrepresented travel than a section
/// needs. A line shorter than twice the minimum owes only the larger
/// share of itself, so a short line that is mostly its own ground is not
/// a duplicate because one end meets a neighbour.
fn render_is_duplicate(touches_accepted: bool, fresh_m: f64, render_m: f64, min_len: f64) -> bool {
    touches_accepted && fresh_m < min_len.min(render_m / 2.0)
}

/// Whether [`line_stations`] walks `line` from its last point. The walk
/// starts at the end whose point sorts higher by (latitude, longitude), so
/// a line and the same line turned end for end walk the same ground. Where
/// the two ends are one point, the first pair of points that differ decides.
fn walks_from_last(line: &[GpsPoint]) -> bool {
    let key = |p: &GpsPoint| (p.latitude, p.longitude);
    line.iter().rev().map(key).gt(line.iter().map(key))
}

/// The arc of `line` at each point, measured from the walk's start, and its
/// stations: indices at least [`STATION_M`] of arc apart, the last point
/// always kept, so a stretch's ends are real points. The walk runs from the
/// canonical end ([`walks_from_last`]), so the stations are the same points
/// whichever way the line is stored. The indices come back in ascending
/// order, and the arc between two of them is the magnitude of the
/// difference of their entries in `cum`. A line runs whole when every
/// station is within the tolerance of the run, which is the one test
/// [`ContributorReach::floor_stretch`] and [`LineMatcher`] share.
fn line_stations(line: &[GpsPoint]) -> (Vec<f64>, Vec<usize>) {
    let mut walk: Vec<usize> = (0..line.len()).collect();
    if walks_from_last(line) {
        walk.reverse();
    }
    let mut cum = vec![0.0; line.len()];
    let mut stations: Vec<usize> = Vec::new();
    let mut kept_at = 0.0;
    for (w, &k) in walk.iter().enumerate() {
        if w > 0 {
            let prev = walk[w - 1];
            cum[k] = cum[prev] + crate::geo_utils::haversine_distance(&line[prev], &line[k]);
        }
        if stations.is_empty() || w + 1 == walk.len() || cum[k] - kept_at >= STATION_M {
            stations.push(k);
            kept_at = cum[k];
        }
    }
    stations.sort_unstable();
    (cum, stations)
}

/// Whether two elevations are one level of the ground: within `tol_m` of
/// each other, or either one unknown, since a fix with no elevation cannot be
/// told from the level it is compared with. Ground re-arrived at beyond the
/// tolerance is stacked above or below, a switchback's next leg, and is never
/// a repeat of the ground below it.
fn same_elevation_level(a: Option<f64>, b: Option<f64>, tol_m: f64) -> bool {
    match (a, b) {
        (Some(a), Some(b)) => (a - b).abs() < tol_m,
        _ => true,
    }
}

/// The index of the point where `line` turns back over ground it has
/// already travelled, or `None` when it never does.
///
/// A line turns back when a station of it lies within [`GROUND_TOL_M`] of an
/// earlier station that is more than twice that far behind it along the
/// line, and the two head opposite ways. The arc gap leaves a corner alone,
/// whose two sides are close but only a corner's arc apart, and the heading
/// leaves a lap alone, which passes its own ground the same way. The turn is
/// the point of the line between the first such pair that lies farthest from
/// the earlier station, a hairpin's apex. "Earlier" is along the walk of
/// [`line_stations`], so a line and the same line turned end for end turn at
/// the same ground.
fn hairpin_turn(line: &[GpsPoint]) -> Option<usize> {
    // Derived: three stations either side, [`STATION_M`] of arc each, so a
    // heading reads about 60 m of line, past a fix's jitter and under the
    // tolerance a hairpin's legs must lie within.
    const HEADING_SPAN: usize = 3;
    if line.len() < 3 {
        return None;
    }
    let (cum, mut stations) = line_stations(line);
    // Walked from the canonical end, so "earlier" is the same ground
    // whichever way the line is stored.
    if walks_from_last(line) {
        stations.reverse();
    }
    let m_lat = M_PER_DEG_LAT;
    let m_lng = M_PER_DEG_LNG_EQUATOR * line[0].latitude.to_radians().cos();
    let xy = |k: usize| (line[k].latitude * m_lat, line[k].longitude * m_lng);
    let heading = |p: usize| {
        let a = xy(stations[p.saturating_sub(HEADING_SPAN)]);
        let b = xy(stations[(p + HEADING_SPAN).min(stations.len() - 1)]);
        let (dx, dy) = (b.0 - a.0, b.1 - a.1);
        let n = dx.hypot(dy).max(1e-9);
        (dx / n, dy / n)
    };
    let cell = |(x, y): (f64, f64)| {
        (
            (x / GROUND_TOL_M).floor() as i32,
            (y / GROUND_TOL_M).floor() as i32,
        )
    };
    let mut grid: CellMap<Vec<usize>> = Default::default();
    for (p, &k) in stations.iter().enumerate() {
        let (x, y) = xy(k);
        let h = heading(p);
        let (cx, cy) = cell((x, y));
        let back = (-1..=1)
            .flat_map(|dx| (-1..=1).map(move |dy| (cx + dx, cy + dy)))
            .filter_map(|c| grid.get(&c))
            .flatten()
            .copied()
            .filter(|&q| {
                let kq = stations[q];
                let (qx, qy) = xy(kq);
                let hq = heading(q);
                (cum[k] - cum[kq]).abs() > 2.0 * GROUND_TOL_M
                    && (x - qx).hypot(y - qy) < GROUND_TOL_M
                    && h.0 * hq.0 + h.1 * hq.1 < -0.5
            })
            .min();
        if let Some(q) = back {
            let (lo, hi) = (stations[q].min(k), stations[q].max(k));
            let from = xy(stations[q]);
            let reach = |t: usize| (xy(t).0 - from.0).hypot(xy(t).1 - from.1);
            let apex = (lo..=hi).fold(lo, |best, t| if reach(t) > reach(best) { t } else { best });
            return (apex > 0 && apex + 1 < line.len()).then_some(apex);
        }
        grid.entry((cx, cy)).or_default().push(p);
    }
    None
}

/// The share of a hairpin's shorter leg that its longer leg must run over for
/// the turn to be an out-and-back, and its return to be dropped as a pass of
/// the other: three quarters. Derived from the shares measured on a corpus of
/// 1,201 activities: the shorter legs of the turns the cut meets are run over
/// by under 0.35 (a return that rejoins its own ground for a stretch, and
/// switchback legs) or by over 0.85 (a return over the outbound), apart from
/// eight legs under 170 m between. A leg run over less than this is mostly
/// ground the line travels once, and dropping it would drop that ground from
/// the section.
const RETURN_SHARE: f64 = 0.75;

/// Whether `short` runs back over `long`: more than [`RETURN_SHARE`] of its
/// length lies within [`GROUND_TOL_M`] of a point of `long` at the same
/// elevation level ([`same_elevation_level`]). The legs of a switchback climb
/// lie within the tolerance of each other in plan and are stacked, so each
/// leg is new ground and not a return.
fn runs_back_over(short: &[GpsPoint], long: &[GpsPoint]) -> bool {
    let Some(first) = long.first() else {
        return false;
    };
    let tol_m = Tunables::DEFAULT.ele_level_tol_m;
    let m_lat = M_PER_DEG_LAT;
    let m_lng = M_PER_DEG_LNG_EQUATOR * first.latitude.to_radians().cos();
    let xy = |p: &GpsPoint| (p.latitude * m_lat, p.longitude * m_lng);
    let cell = |(x, y): (f64, f64)| {
        (
            (x / GROUND_TOL_M).floor() as i32,
            (y / GROUND_TOL_M).floor() as i32,
        )
    };
    let mut grid: CellMap<Vec<&GpsPoint>> = Default::default();
    for p in long {
        grid.entry(cell(xy(p))).or_default().push(p);
    }
    let covered = |p: &GpsPoint| {
        let (x, y) = xy(p);
        let (cx, cy) = cell((x, y));
        (-1..=1)
            .flat_map(|dx| (-1..=1).map(move |dy| (cx + dx, cy + dy)))
            .filter_map(|c| grid.get(&c))
            .flatten()
            .any(|q| {
                let (qx, qy) = xy(q);
                (x - qx).hypot(y - qy) < GROUND_TOL_M
                    && same_elevation_level(q.elevation, p.elevation, tol_m)
            })
    };
    let (mut total, mut over) = (0.0, 0.0);
    for w in short.windows(2) {
        let step = crate::geo_utils::haversine_distance(&w[0], &w[1]);
        total += step;
        if covered(&w[1]) {
            over += step;
        }
    }
    over > RETURN_SHARE * total
}

/// The range of `line` that draws one leg of every hairpin in it, as a
/// half-open index range. Each turn ([`hairpin_turn`]) cuts the line in two
/// and the longer leg stays, so a line drawn over both legs of an
/// out-and-back is drawn over one, and the other leg is a reverse pass of
/// it. Equal legs keep the one that holds the line's canonical start
/// ([`walks_from_last`]), so the choice does not depend on how the line is
/// stored. A turn whose shorter leg does not run back over the longer
/// ([`runs_back_over`]) is no out-and-back and leaves the line whole, as does
/// a line that never turns back.
fn single_leg(line: &[GpsPoint]) -> (usize, usize) {
    let (mut s, mut e) = (0, line.len());
    while let Some(t) = hairpin_turn(&line[s..e]) {
        let t = s + t;
        let (first, second) = (&line[s..=t], &line[t..e]);
        let keep_first = match crate::matching::calculate_route_distance(first)
            .partial_cmp(&crate::matching::calculate_route_distance(second))
        {
            Some(std::cmp::Ordering::Greater) => true,
            Some(std::cmp::Ordering::Less) => false,
            _ => !walks_from_last(&line[s..e]),
        };
        let (kept, dropped) = if keep_first {
            (first, second)
        } else {
            (second, first)
        };
        if !runs_back_over(dropped, kept) {
            break;
        }
        if keep_first {
            e = t + 1;
        } else {
            s = t;
        }
    }
    (s, e)
}

/// What a section is drawn over for a pass, by [`one_leg_of_pass`].
#[derive(Debug, PartialEq)]
enum PassLeg {
    /// The pass never turns back on itself and is drawn whole.
    Whole,
    /// The absolute half-open range of one leg of each hairpin.
    Leg(usize, usize),
    /// The pass turns back and its leg is under `min_section_length`, so
    /// nothing of it is drawn: the whole pass would be a folded line.
    UnderFloor,
}

/// The part of `track[range]` a section is drawn over when that pass turns
/// back on itself: one leg of each hairpin ([`single_leg`]), as an absolute
/// half-open range of `track`, [`PassLeg::Whole`] when the pass never turns
/// back, or [`PassLeg::UnderFloor`] when the leg is under
/// `min_section_length`.
///
/// The turn's apex is where the leg begins on the ground, but the pass
/// counter ([`LineMatcher`]) begins the pass that leaves a turn where the
/// walk re-enters ground it left some cells earlier, which falls past the
/// apex. A leg that starts at the apex then reaches back before its own
/// walk's pass, and the walk it was cut from does not count it. The leg
/// starts where that pass starts when the apex would not be counted.
fn one_leg_of_pass(
    track: &[GpsPoint],
    (rs, re): (usize, usize),
    config: &SectionConfig,
) -> PassLeg {
    let seg = &track[rs..re];
    let (ls, le) = single_leg(seg);
    if (ls, le) == (0, seg.len()) {
        return PassLeg::Whole;
    }
    let (ls, le) = (rs + ls, rs + le);
    let ls = counted_leg_start(track, (ls, le), config);
    if crate::matching::calculate_route_distance(&track[ls..le]) >= config.min_section_length {
        PassLeg::Leg(ls, le)
    } else {
        PassLeg::UnderFloor
    }
}

/// Where `leg` of `track` starts, as the first index at or after `leg.0`
/// that the walk counts the leg from: `leg.0` when the walk's own pass over
/// the leg is counted, else the start of the simple pass that holds the
/// leg's last point, when the leg from there is counted.
fn counted_leg_start(track: &[GpsPoint], leg: (usize, usize), config: &SectionConfig) -> usize {
    let counted = |from: usize| {
        LineMatcher::new(&track[from..leg.1], config)
            .passes(track)
            .iter()
            .any(|&(s, e)| s < leg.1 && e > from)
    };
    if counted(leg.0) {
        return leg.0;
    }
    let matcher = LineMatcher::new(&track[leg.0..leg.1], config);
    let last = leg.1 - 1;
    for (run_s, run_e, _) in runs_in_cells(track, &matcher.dilated, &matcher.grid) {
        if !(run_s..run_e).contains(&last) {
            continue;
        }
        let passes =
            simple_pass_ranges(&track[run_s..run_e], &matcher.pass_grid, &Tunables::DEFAULT);
        if let Some(from) = passes
            .iter()
            .map(|&(s, e)| (run_s + s, run_s + e))
            .find(|&(s, e)| (s..e).contains(&last))
            .map(|(s, _)| s)
            && from > leg.0
            && counted(from)
        {
            return from;
        }
    }
    leg.0
}

/// Relative band around a squared tolerance inside which
/// [`SegmentIndex::near`] asks `hypot`. Derived from the rounding of the
/// two: a squared distance carries a few units in the last place, about
/// 1e-15, and `hypot` under one, so outside this band they cannot disagree.
const SQ_BAND: f64 = 1e-9;

/// The 5 by 5 block [`SegmentIndex::near`] reads, as (row, column)
/// offsets: the centre cell, then the ring around it, then the outer ring.
const NEAR_CELLS: [(i32, i32); 25] = near_cells();

const fn near_cells() -> [(i32, i32); 25] {
    let mut out = [(0, 0); 25];
    let mut n = 0;
    let mut ring = 0;
    while ring <= 2 {
        let mut dy: i32 = -2;
        while dy <= 2 {
            let mut dx: i32 = -2;
            while dx <= 2 {
                let r = if dy.abs() > dx.abs() {
                    dy.abs()
                } else {
                    dx.abs()
                };
                if r == ring {
                    out[n] = (dy, dx);
                    n += 1;
                }
                dx += 1;
            }
            dy += 1;
        }
        ring += 1;
    }
    out
}

#[cfg(feature = "counters")]
thread_local! {
    /// Segments [`SegmentIndex::near`] has measured on this thread, which a
    /// test reads in place of a clock.
    static NEAR_SEGMENT_TESTS: std::cell::Cell<u64> = const { std::cell::Cell::new(0) };
    /// Points [`covers_majority`] has asked a resumed stretch about on this
    /// thread.
    static COVERS_PROBES: std::cell::Cell<u64> = const { std::cell::Cell::new(0) };
}

/// A polyline's segments in local metres, indexed on a grid whose cell is
/// the tolerance it is asked about, so whether a point lies within that
/// tolerance of the polyline reads at most two rings of cells.
struct SegmentIndex {
    cell_m: f64,
    /// `cell_m` squared, shrunk and grown by [`SQ_BAND`]: a squared
    /// distance below the first is near and one above the second is not.
    inside_sq: f64,
    outside_sq: f64,
    m_lat: f64,
    m_lng: f64,
    segments: Vec<((f64, f64), (f64, f64))>,
    grid: CellMap<Vec<u32>>,
}

impl SegmentIndex {
    fn new(points: &[GpsPoint], ref_lat: f64, cell_m: f64) -> Self {
        let mut index = SegmentIndex {
            cell_m,
            inside_sq: cell_m * cell_m * (1.0 - SQ_BAND),
            outside_sq: cell_m * cell_m * (1.0 + SQ_BAND),
            m_lat: M_PER_DEG_LAT,
            m_lng: M_PER_DEG_LNG_EQUATOR * ref_lat.to_radians().cos(),
            segments: Vec::with_capacity(points.len().saturating_sub(1)),
            grid: Default::default(),
        };
        let pairs: Vec<(GpsPoint, GpsPoint)> = match points {
            [p] => vec![(*p, *p)],
            _ => points.windows(2).map(|w| (w[0], w[1])).collect(),
        };
        // Sampled at half a cell along each segment, so a point within the
        // tolerance of a segment finds it two cells out at most.
        for (a, b) in pairs {
            let (a, b) = (index.xy(&a), index.xy(&b));
            let i = index.segments.len() as u32;
            index.segments.push((a, b));
            let len = f64::hypot(b.0 - a.0, b.1 - a.1);
            let steps = (len / (cell_m / 2.0)).ceil().max(1.0) as usize;
            let mut last: Option<Cell> = None;
            for k in 0..=steps {
                let f = k as f64 / steps as f64;
                let c = index.cell_of((a.0 + (b.0 - a.0) * f, a.1 + (b.1 - a.1) * f));
                if last != Some(c) {
                    let v = index.grid.entry(c).or_default();
                    if v.last() != Some(&i) {
                        v.push(i);
                    }
                    last = Some(c);
                }
            }
        }
        index
    }

    fn xy(&self, p: &GpsPoint) -> (f64, f64) {
        (p.longitude * self.m_lng, p.latitude * self.m_lat)
    }

    fn cell_of(&self, (x, y): (f64, f64)) -> Cell {
        (
            (y / self.cell_m).floor() as i32,
            (x / self.cell_m).floor() as i32,
        )
    }

    /// Whether `p` lies within the index's cell of the polyline.
    ///
    /// Only whether any segment is near is answered, so the cells are read
    /// from the point's own outwards: a point on the polyline meets a near
    /// segment in its own cell, and the outer ring, which can hold one only
    /// at the very edge of the tolerance, is read last.
    fn near(&self, p: &GpsPoint) -> bool {
        let q = self.xy(p);
        let c = self.cell_of(q);
        for (dy, dx) in NEAR_CELLS {
            let Some(v) = self.grid.get(&(c.0 + dy, c.1 + dx)) else {
                continue;
            };
            for &i in v {
                #[cfg(feature = "counters")]
                NEAR_SEGMENT_TESTS.with(|n| n.set(n.get() + 1));
                let (a, b) = self.segments[i as usize];
                let (sx, sy) = (b.0 - a.0, b.1 - a.1);
                let l2 = sx * sx + sy * sy;
                let f = if l2 > 0.0 {
                    (((q.0 - a.0) * sx + (q.1 - a.1) * sy) / l2).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                let (ex, ey) = (q.0 - (a.0 + sx * f), q.1 - (a.1 + sy * f));
                // The square settles all but a hair's breadth either side of
                // the tolerance, far wider than its rounding, and `hypot`
                // judges that band, so every answer is the one it gives.
                let d2 = ex * ex + ey * ey;
                if d2 < self.inside_sq
                    || (d2 <= self.outside_sq && f64::hypot(ex, ey) <= self.cell_m)
                {
                    return true;
                }
            }
        }
        false
    }
}

/// What [`ContributorReach::floor_stretch`] found: the stretch, or the
/// most occasions that ran any stretch whole and the floor that stretch
/// faced.
type FloorStretch = Result<(usize, usize), (u32, u32)>;

/// Every contributing portion, so a drawn line can ask which
/// contributors run which of its stretches end to end. Built once per
/// candidate and read for every pass it considers.
struct ContributorReach<'a> {
    /// Each portion's track index and points.
    portions: Vec<(usize, &'a [GpsPoint])>,
    ref_lat: f64,
}

impl<'a> ContributorReach<'a> {
    fn new(portions: &[Portion], sport_tracks: &[(&str, &'a [GpsPoint])], ref_lat: f64) -> Self {
        ContributorReach {
            portions: portions
                .iter()
                .map(|&(t, s, e, _)| (t, &sport_tracks[t].1[s..e]))
                .collect(),
            ref_lat,
        }
    }

    /// The longest stretch of `line` the support floor runs whole.
    ///
    /// `Ok((a, b))` is the longest inclusive index range of `line` that
    /// enough contributors run end to end: one ground run of a
    /// contributor's portion, its points within [`GROUND_TOL_M`] of the
    /// line as [`LineMatcher`] cuts them, comes within [`GROUND_TOL_M`] of
    /// every station of the stretch, so it reaches both ends and runs
    /// between them. A portion that only crosses the line, however often,
    /// runs none of it. Enough is rule 4's
    /// floor, [`required_visits_for_length`] of the stretch's length
    /// against `corpus` and never under `min_activities`, counted by
    /// occasion as [`has_support`] counts it. A stretch under
    /// `min_section_length` never qualifies. When none does, the error
    /// carries the most occasions that ran a stretch of at least
    /// `min_section_length` whole, and the floor that stretch faced.
    fn floor_stretch(
        &self,
        line: &[GpsPoint],
        epochs: &[Option<i64>],
        corpus: usize,
        config: &SectionConfig,
    ) -> FloorStretch {
        let (cum, stations) = line_stations(line);
        if stations.len() < 2 {
            return Err((0, config.min_activities));
        }
        let station_points: Vec<GpsPoint> = stations.iter().map(|&k| line[k]).collect();
        let on_line = SegmentIndex::new(line, self.ref_lat, GROUND_TOL_M);

        // Each contributor's maximal runs of stations covered by one of
        // its ground runs.
        let mut runs: Vec<(usize, usize, usize)> = Vec::new();
        for &(t, points) in &self.portions {
            for (s, e) in ground_runs(points, |p| on_line.near(p)) {
                let reach = RunReach::new(&points[s..e], self.ref_lat, GROUND_TOL_M);
                let mask = station_points.iter().map(|p| reach.near(p));
                let mut start = None;
                for (si, m) in mask.chain(std::iter::once(false)).enumerate() {
                    match (m, start) {
                        (true, None) => start = Some(si),
                        (false, Some(a)) => {
                            runs.push((a, si - 1, t));
                            start = None;
                        }
                        _ => {}
                    }
                }
            }
        }

        // The best stretch starts where some run starts: for any set of
        // contributors the stretch they all run is the latest start to
        // the earliest end. From each start, the runs covering it are
        // taken longest-reaching first, so each step is the longest
        // stretch that many runs share.
        let occasion = |t: usize| match epochs[t] {
            Some(e) => (true, e.div_euclid(86_400)),
            None => (false, t as i64),
        };
        let mut starts: Vec<usize> = runs.iter().map(|r| r.0).collect();
        starts.sort_unstable();
        starts.dedup();
        let mut best: Option<(f64, usize, usize)> = None;
        let mut most: (u32, u32) = (0, config.min_activities);
        for &a in &starts {
            let mut reach: Vec<(usize, usize)> = runs
                .iter()
                .filter(|r| r.0 <= a && r.1 >= a)
                .map(|r| (r.1, r.2))
                .collect();
            reach.sort_unstable_by(|x, y| y.cmp(x));
            let mut occasions: HashSet<(bool, i64)> = HashSet::new();
            for &(b, t) in &reach {
                occasions.insert(occasion(t));
                let len = (cum[stations[b]] - cum[stations[a]]).abs();
                if len < config.min_section_length {
                    break;
                }
                let floor = required_visits_for_length(len, corpus).max(config.min_activities);
                let n = occasions.len() as u32;
                if n >= floor {
                    if best.is_none_or(|(l, ..)| len > l) {
                        best = Some((len, stations[a], stations[b]));
                    }
                } else if n > most.0 {
                    most = (n, floor);
                }
            }
        }
        best.map(|(_, a, b)| (a, b)).ok_or(most)
    }
}

/// A fine-resolution spatial index of every contributing portion's
/// points, keyed on a `cell_m` grid and carrying the track index and
/// coordinates. Built once per candidate so the representative choice
/// can ask, at metre resolution, how many distinct contributors run
/// near any point of a rendered line, a question the coarse coverage
/// grid (cell = proximity/2) cannot answer, because its one-ring
/// tolerance leaks a junction's through-traffic onto a branch that
/// diverges from it.
fn portion_point_index(
    portions: &[Portion],
    sport_tracks: &[(&str, &[GpsPoint])],
    ref_lat: f64,
    cell_m: f64,
) -> CellMap<Vec<(u32, f64, f64)>> {
    let m_lng = M_PER_DEG_LNG_EQUATOR * ref_lat.to_radians().cos();
    let mut idx: CellMap<Vec<(u32, f64, f64)>> = Default::default();
    for &(t, s, e, _) in portions {
        for p in &sport_tracks[t].1[s..e] {
            let c = (
                (p.latitude * M_PER_DEG_LAT / cell_m).floor() as i32,
                (p.longitude * m_lng / cell_m).floor() as i32,
            );
            idx.entry(c)
                .or_default()
                .push((t as u32, p.latitude, p.longitude));
        }
    }
    idx
}

/// Longest contiguous run (metres) of a line's ~20 m samples on
/// minority ground: supported by fewer than half of `contributors`
/// distinct portions within `near_m` at metre resolution. A braid
/// variant captured by the coverage ring's lane width, or a private
/// tail, reads as a sustained run; a staircase jog or an end taper
/// reads as scattered single samples. The render choice prefers lines
/// without a sustained minority run, the drawn line is the section's
/// public face and must be where the majority went (rule 9's majority
/// principle applied to the DISPLAY).
///
/// `samples` are [`run_samples`] of the line and `support` each sample's
/// distinct-track count ([`support_at`]), so a caller that already holds
/// the counts reads the run without scanning the index again.
fn minority_run_m(
    line: &[GpsPoint],
    samples: &[(f64, usize)],
    support: &[u32],
    contributors: usize,
) -> f64 {
    if line.len() < 2 || contributors < 3 {
        return 0.0;
    }
    let mut longest = 0.0f64;
    let mut run_start: Option<f64> = None;
    for (&(acc, _), &sup) in samples.iter().zip(support) {
        if 2 * (sup as usize) < contributors {
            let start = *run_start.get_or_insert(acc);
            longest = longest.max(acc - start + RUN_STEP_M);
        } else {
            run_start = None;
        }
    }
    longest
}

/// Spacing of the samples [`minority_run_m`] reads. Derived: well under
/// the smallest cell (50 m), so a run is never stepped over between two
/// samples.
const RUN_STEP_M: f64 = 20.0;

/// The ~20 m samples of a line [`minority_run_m`] reads: the distance
/// along the line and the point index of each.
fn run_samples(line: &[GpsPoint], ref_lat: f64) -> Vec<(f64, usize)> {
    let m_lat = M_PER_DEG_LAT;
    let m_lng = M_PER_DEG_LNG_EQUATOR * ref_lat.to_radians().cos();
    let mut out = Vec::new();
    let mut acc = 0.0;
    let mut last = -RUN_STEP_M;
    for (i, p) in line.iter().enumerate() {
        if i > 0 {
            let (dx, dy) = (
                (p.latitude - line[i - 1].latitude) * m_lat,
                (p.longitude - line[i - 1].longitude) * m_lng,
            );
            acc += (dx * dx + dy * dy).sqrt();
        }
        if acc - last < RUN_STEP_M {
            continue;
        }
        last = acc;
        out.push((acc, i));
    }
    out
}

/// Marks which tracks a query has already counted. A generation bump clears
/// it in O(1), so a caller reuses one across many queries instead of
/// allocating a set per sample.
#[derive(Default)]
struct TrackStamp {
    marks: Vec<u32>,
    generation: u32,
}

impl TrackStamp {
    fn begin(&mut self) {
        self.generation = self.generation.wrapping_add(1);
        if self.generation == 0 {
            self.marks.fill(0);
            self.generation = 1;
        }
    }

    fn seen(&self, t: u32) -> bool {
        self.marks.get(t as usize) == Some(&self.generation)
    }

    fn mark(&mut self, t: u32) {
        let t = t as usize;
        if t >= self.marks.len() {
            self.marks.resize(t + 1, 0);
        }
        self.marks[t] = self.generation;
    }
}

/// Distinct tracks of `index` with a point within `near_m` of `p`, adding
/// the point-distance tests made to `tests`.
fn support_at(
    p: &GpsPoint,
    index: &CellMap<Vec<(u32, f64, f64)>>,
    ref_lat: f64,
    near_m: f64,
    cell_m: f64,
    stamp: &mut TrackStamp,
    tests: &mut usize,
) -> u32 {
    let m_lat = M_PER_DEG_LAT;
    let m_lng = M_PER_DEG_LNG_EQUATOR * ref_lat.to_radians().cos();
    let reach = (near_m / cell_m).ceil() as i32;
    let (px, py) = (p.latitude * m_lat, p.longitude * m_lng);
    let c = (
        (p.latitude * m_lat / cell_m).floor() as i32,
        (p.longitude * m_lng / cell_m).floor() as i32,
    );
    stamp.begin();
    let mut count = 0u32;
    for dy in -reach..=reach {
        for dx in -reach..=reach {
            if let Some(v) = index.get(&(c.0 + dy, c.1 + dx)) {
                // The work counter keeps every point of the bucket, so it
                // does not move when counted tracks skip their distance test.
                *tests += v.len();
                for &(t, lat, lng) in v {
                    if stamp.seen(t) {
                        continue;
                    }
                    if ((lat * m_lat - px).powi(2) + (lng * m_lng - py).powi(2)).sqrt() < near_m {
                        stamp.mark(t);
                        count += 1;
                    }
                }
            }
        }
    }
    count
}

/// The point-index range of a rendered line that keeps only its
/// commonly-traversed body, clipping a minority branch behind a cliff
/// at either end. The line is sampled every ~20 m; each sample's
/// support is the count of distinct contributors within `near_m`
/// (metre resolution, so a junction's through-traffic that diverges
/// from a branch does not prop the branch up the way the coarse
/// coverage grid's one-ring tolerance would). An end run is clipped
/// only when it is a genuine BRANCH, not a taper or a low-traffic
/// continuation:
///   * short, under `BRANCH_MAX_M` and a third of the line, so a
///     section with a genuinely lower-traffic half or a long tapering
///     end (uneven but legitimate support) is left whole;
///   * under half the line's median support, sustained past a lone
///     staggered-ending sample; and
///   * behind a cliff, the body sample adjoining the run carries at
///     least double it, so a gradual taper (which never doubles across
///     one step) is not read as a branch.
///
/// The drop is a wrong-way turn at a junction that most of the
/// section's traffic skips; it leaves the DISPLAY only. The extent,
/// counts, and occupied footprint keep the full portion.
fn minority_end_clip(
    line: &[GpsPoint],
    index: &CellMap<Vec<(u32, f64, f64)>>,
    ref_lat: f64,
    near_m: f64,
    cell_m: f64,
) -> (usize, usize) {
    // Derived: step is under the smallest cell (50 m). A run is three steps,
    // 60 m, past one cell of GPS scatter. A branch is capped at 300 m, a
    // wrong-way turn and not a second section, and the median floor of 8
    // keeps thin support from being read as a majority to compare against.
    const STEP_M: f64 = 20.0;
    const MIN_RUN: usize = 3;
    const BRANCH_MAX_M: f64 = 300.0;
    const MIN_MEDIAN: u32 = 8;
    if line.len() < 6 {
        return (0, line.len());
    }
    let m_lat = M_PER_DEG_LAT;
    let m_lng = M_PER_DEG_LNG_EQUATOR * ref_lat.to_radians().cos();
    let reach = (near_m / cell_m).ceil() as i32;
    let mut samples: Vec<(usize, u32)> = Vec::new();
    let mut stamp = TrackStamp::default();
    let mut acc = 0.0;
    let mut last = -STEP_M;
    for (i, p) in line.iter().enumerate() {
        if i > 0 {
            acc += crate::geo_utils::haversine_distance(&line[i - 1], p);
        }
        if acc - last < STEP_M && i + 1 < line.len() {
            continue;
        }
        last = acc;
        let c = (
            (p.latitude * m_lat / cell_m).floor() as i32,
            (p.longitude * m_lng / cell_m).floor() as i32,
        );
        stamp.begin();
        let mut near = 0u32;
        for dy in -reach..=reach {
            for dx in -reach..=reach {
                if let Some(v) = index.get(&(c.0 + dy, c.1 + dx)) {
                    for &(t, la, ln) in v {
                        if stamp.seen(t) {
                            continue;
                        }
                        if f64::hypot((p.latitude - la) * m_lat, (p.longitude - ln) * m_lng)
                            < near_m
                        {
                            stamp.mark(t);
                            near += 1;
                        }
                    }
                }
            }
        }
        samples.push((i, near));
    }
    let n = samples.len();
    if n < 2 * MIN_RUN + 1 {
        return (0, line.len());
    }
    let mut sorted: Vec<u32> = samples.iter().map(|s| s.1).collect();
    sorted.sort_unstable();
    let median = sorted[sorted.len() / 2];
    if median < MIN_MEDIAN {
        return (0, line.len());
    }
    let max_run = (BRANCH_MAX_M / STEP_M) as usize;
    let frac_cap = n / 3;
    let minor = |k: usize| samples[k].1 * 2 < median;
    let mut lead = 0;
    while lead < n && minor(lead) {
        lead += 1;
    }
    let mut trail = 0;
    while trail < n && minor(n - 1 - trail) {
        trail += 1;
    }
    // A run is a clipped branch only if it is short, sustained, and its
    // highest sample is at most half the body sample abutting it (the
    // cliff): a gradual taper never doubles across one step, so it is
    // left whole.
    let lead_run_max = (0..lead).map(|k| samples[k].1).max().unwrap_or(0);
    let trail_run_max = (0..trail).map(|k| samples[n - 1 - k].1).max().unwrap_or(0);
    let lead_ok = lead >= MIN_RUN
        && lead <= max_run
        && lead <= frac_cap
        && lead < n
        && samples[lead].1 >= 2 * lead_run_max.max(1);
    let trail_ok = trail >= MIN_RUN
        && trail <= max_run
        && trail <= frac_cap
        && lead + trail < n
        && samples[n - 1 - trail].1 >= 2 * trail_run_max.max(1);
    let start = if lead_ok { samples[lead].0 } else { 0 };
    let end = if trail_ok {
        samples[n - trail].0
    } else {
        line.len()
    };
    (start.min(end.saturating_sub(2)), end)
}

/// Clip a render's ends back to supported ground: a SUSTAINED end run
/// whose metre-resolution support among the section's own contributors
/// is below `min_tracks` extends over ground that can never be hot, a
/// one-walker overshoot past the usage change, kept only because the
/// node's boundary cell is coarser than the change. End of support is
/// a visible boundary (rule 9). The run must be sustained (`MIN_RUN`
/// samples, as in [`minority_end_clip`]): a sample or two of thin end
/// taper is receiver-noise staggering of where contributors start and
/// stop, and clipping it would make each sport bucket's render end
/// drift by its own stagger, enough to push the identity carry off a
/// row another bucket minted on the same ground. Display-only,
/// ends-only: mid-line support is rule B's business.
fn support_end_clip(
    line: &[GpsPoint],
    index: &CellMap<Vec<(u32, f64, f64)>>,
    ref_lat: f64,
    near_m: f64,
    cell_m: f64,
    min_tracks: u32,
) -> (usize, usize) {
    // Derived: under the smallest cell (50 m), as in the minority clip.
    const STEP_M: f64 = 20.0;
    if line.len() < 6 {
        return (0, line.len());
    }
    let m_lat = M_PER_DEG_LAT;
    let m_lng = M_PER_DEG_LNG_EQUATOR * ref_lat.to_radians().cos();
    let reach = (near_m / cell_m).ceil() as i32;
    let mut samples: Vec<(usize, u32)> = Vec::new();
    let mut stamp = TrackStamp::default();
    let mut acc = 0.0;
    let mut last = -STEP_M;
    for (i, p) in line.iter().enumerate() {
        if i > 0 {
            acc += crate::geo_utils::haversine_distance(&line[i - 1], p);
        }
        if acc - last < STEP_M && i + 1 < line.len() {
            continue;
        }
        last = acc;
        let c = (
            (p.latitude * m_lat / cell_m).floor() as i32,
            (p.longitude * m_lng / cell_m).floor() as i32,
        );
        stamp.begin();
        let mut near = 0u32;
        for dy in -reach..=reach {
            for dx in -reach..=reach {
                if let Some(v) = index.get(&(c.0 + dy, c.1 + dx)) {
                    for &(t, la, ln) in v {
                        if stamp.seen(t) {
                            continue;
                        }
                        if f64::hypot((p.latitude - la) * m_lat, (p.longitude - ln) * m_lng)
                            < near_m
                        {
                            stamp.mark(t);
                            near += 1;
                        }
                    }
                }
            }
        }
        samples.push((i, near));
    }
    let n = samples.len();
    if n < 3 {
        return (0, line.len());
    }
    let mut lead = 0;
    while lead < n && samples[lead].1 < min_tracks {
        lead += 1;
    }
    if lead >= n {
        return (0, line.len());
    }
    let mut trail = 0;
    while trail < n - lead && samples[n - 1 - trail].1 < min_tracks {
        trail += 1;
    }
    // Derived: three samples, the same run length as the minority clip.
    const MIN_RUN: usize = 3;
    if lead < MIN_RUN {
        lead = 0;
    }
    if trail < MIN_RUN {
        trail = 0;
    }
    let start = if lead > 0 {
        samples[lead.min(n - 1)].0
    } else {
        0
    };
    let end = if trail > 0 {
        samples[n - trail].0
    } else {
        line.len()
    };
    (start.min(end.saturating_sub(2)), end)
}

/// Distinct contributors with a qualifying pass over each cell of a
/// candidate's ground, one ring of tolerance so a co-traveller a braid
/// row over still lends the lane support. A pass is a maximal stretch
/// of a contributor's track inside the candidate's cell set at least
/// `pass_min_m` long in arc: a corner clip or a crossing lends no support,
/// while every lap and fragment of a genuine traversal does, a
/// contributor whose selected single pass is a fragment of its outing
/// must not read as absent from the rest of its loop. Ground a
/// contributor covers elsewhere in its outing, outside this candidate,
/// supports nothing: that is what lets a stranger-hot spur read as the
/// one-rider ground it is. Cost is one linear walk per contributor.
#[allow(clippy::too_many_arguments)]
fn candidate_support(
    leaves: &mut LeafMemos,
    portions: &[Portion],
    cell_set: &CellSet,
    coverage: &CoverageGrid,
    sport_tracks: &[(&str, &[GpsPoint])],
    pass_min_m: f64,
    epochs: &[Option<i64>],
) -> CellMap<u32> {
    let contributors: HashSet<usize> = portions.iter().map(|p| p.0).collect();
    let mut set_sorted: Vec<Cell> = cell_set.iter().copied().collect();
    set_sorted.sort_unstable();
    let set_id = leaves.node_sets.id(set_sorted);
    // Cell bounding box: most of a contributor's outing is nowhere near
    // the candidate, and four compares are far cheaper than a set probe.
    let (mut y0, mut y1, mut x0, mut x1) = (i32::MAX, i32::MIN, i32::MAX, i32::MIN);
    // A bounding box over min and max, which is commutative.
    #[allow(clippy::iter_over_hash_type)]
    for c in cell_set {
        y0 = y0.min(c.0);
        y1 = y1.max(c.0);
        x0 = x0.min(c.1);
        x1 = x1.max(c.1);
    }
    let mut cell_tracks_local: CellMap<Vec<Option<i64>>> = Default::default();
    // Contributors in id order so each cell's list, and therefore its day
    // count's tie behaviour, never depends on hash order.
    let mut contributors: Vec<usize> = contributors.into_iter().collect();
    contributors
        .sort_unstable_by(|&a, &b| sport_tracks[a].0.cmp(sport_tracks[b].0).then(a.cmp(&b)));
    for &t in &contributors {
        let key = SupportKey {
            track: track_num(leaves, sport_tracks[t].0),
            cells: set_id,
            keep: coverage.keep[t].clone(),
            pass_min_bits: pass_min_m.to_bits(),
            ref_lat_bits: coverage.ref_lat.to_bits(),
            cell_size_bits: coverage.grid.cell_size_m.to_bits(),
        };
        let dilated: Vec<Cell> = match leaves.support_cells.get(&key) {
            Some(hit) => hit.clone(),
            None => {
                let pts = sport_tracks[t].1;
                let mut touched: CellSet = Default::default();
                for &(rs, re) in &coverage.keep[t] {
                    let seg = &pts[rs..=re];
                    let mut run_cells: Vec<Cell> = Vec::new();
                    let mut run_m = 0.0_f64;
                    let mut in_run = false;
                    for (i, p) in seg.iter().enumerate() {
                        let c = coverage.grid.cell_of(p.latitude, p.longitude);
                        if c.0 >= y0 && c.0 <= y1 && c.1 >= x0 && c.1 <= x1 && cell_set.contains(&c)
                        {
                            if in_run {
                                run_m += crate::geo_utils::haversine_distance(&seg[i - 1], p);
                            }
                            in_run = true;
                            if run_cells.last() != Some(&c) {
                                run_cells.push(c);
                            }
                        } else {
                            if in_run && run_m >= pass_min_m {
                                touched.extend(run_cells.iter().copied());
                            }
                            run_cells.clear();
                            run_m = 0.0;
                            in_run = false;
                        }
                    }
                    if in_run && run_m >= pass_min_m {
                        touched.extend(run_cells.iter().copied());
                    }
                }
                let mut dilated: Vec<Cell> = touched
                    .iter()
                    .flat_map(|c| {
                        (-1..=1i32)
                            .flat_map(move |dy| (-1..=1i32).map(move |dx| (c.0 + dy, c.1 + dx)))
                    })
                    .collect();
                dilated.sort_unstable();
                dilated.dedup();
                leaves.support_cells.insert(key, dilated.clone());
                dilated
            }
        };
        for c in dilated {
            cell_tracks_local.entry(c).or_default().push(epochs[t]);
        }
    }
    cell_tracks_local
        .into_iter()
        .map(|(c, es)| (c, cell_support_days(&es) as u32))
        .collect()
}

/// Which components would survive as sections on their own evidence.
#[allow(clippy::too_many_arguments)]
fn section_worthiness(
    supernodes: &[Supernode],
    coverage: &CoverageGrid,
    sport_tracks: &[(&str, &[GpsPoint])],
    config: &SectionConfig,
    cell_size: f64,
    tun: &Tunables,
    leaves: &mut LeafMemos,
    epochs: &[Option<i64>],
) -> Vec<bool> {
    supernodes
        .iter()
        .map(|n| {
            let mut cells = n.cells.clone();
            cells.sort_unstable();
            if let Some(&hit) = coverage
                .worthiness
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .get(&cells)
            {
                return hit;
            }
            let portions =
                portions_for_memo(leaves, n, coverage, sport_tracks, config, cell_size, tun);
            let worthy = has_support(
                &portions,
                n.cells.len() as f64 * cell_size,
                config,
                opportunity(leaves, n, coverage),
                epochs,
                (tun.occasion_span_h * 3600.0) as i64,
            );
            coverage
                .worthiness
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .insert(cells, worthy);
            worthy
        })
        .collect()
}

/// Geographic clusters of one sport's tracks: connected components of
/// bounding boxes padded by half [`Tunables::cluster_gap_m`], so any
/// pair that could ever share evidence lands together while far-apart
/// regions each get their own projection plane. The partition is a pure
/// function of the activity set (box connectivity ignores input order)
/// and clusters are ordered by their south-west corner, so section
/// numbering stays deterministic. A track spanning two regions bridges
/// them into one cluster by construction.
fn geo_clusters(tracks: &[(&str, &[GpsPoint])], gap_m: f64) -> Vec<Vec<usize>> {
    let boxes: Vec<Option<(f64, f64, f64, f64)>> = tracks
        .iter()
        .map(|(_, pts)| {
            if pts.is_empty() {
                return None;
            }
            Some(super::portions::track_bounds(pts))
        })
        .collect();
    let pad_lat = gap_m * 0.5 / M_PER_DEG_LAT;
    let padded: Vec<Option<(f64, f64, f64, f64)>> = boxes
        .iter()
        .map(|b| {
            b.map(|(lat0, lat1, lng0, lng1)| {
                let mid = ((lat0 + lat1) * 0.5).to_radians();
                let pad_lng = gap_m * 0.5 / (M_PER_DEG_LNG_EQUATOR * mid.cos().abs().max(0.01));
                (
                    lat0 - pad_lat,
                    lat1 + pad_lat,
                    lng0 - pad_lng,
                    lng1 + pad_lng,
                )
            })
        })
        .collect();

    let mut uf: crate::union_find::UnionFind<usize> = crate::union_find::UnionFind::new();
    for i in 0..tracks.len() {
        uf.make_set(i);
    }
    for (i, a) in padded.iter().enumerate() {
        let Some(a) = a else { continue };
        for (j, b) in padded.iter().enumerate().skip(i + 1) {
            let Some(b) = b else { continue };
            if a.0 <= b.1 && b.0 <= a.1 && a.2 <= b.3 && b.2 <= a.3 {
                uf.union(&i, &j);
            }
        }
    }

    let mut by_root: HashMap<usize, Vec<usize>> = HashMap::new();
    for (i, b) in boxes.iter().enumerate() {
        if b.is_some() {
            by_root.entry(uf.find(&i)).or_default().push(i);
        }
    }
    let mut keyed: Vec<((f64, f64), Vec<usize>)> = by_root
        .into_values()
        .map(|members| {
            let mut sw = (f64::MAX, f64::MAX);
            for &i in &members {
                let bb = boxes[i].expect("cluster members have boxes");
                sw.0 = sw.0.min(bb.0);
                sw.1 = sw.1.min(bb.2);
            }
            (sw, members)
        })
        .collect();
    keyed.sort_by(|a, b| {
        a.0.0
            .total_cmp(&b.0.0)
            .then(a.0.1.total_cmp(&b.0.1))
            .then_with(|| a.1.first().cmp(&b.1.first()))
    });
    keyed.into_iter().map(|(_, members)| members).collect()
}

/// Per-point representation mask for the selection backoff: a probe
/// point is represented when accepted geometry runs within a cell's
/// width in plan. Deliberately planimetric: plan cells are atomic in
/// the partition, so truly stacked ground (a balcony path directly
/// over a road) shares its cells and never surfaces as a separate
/// candidate here, while comparing absolute elevations across
/// activities recorded on different days is barometric-drift noise
/// that makes every trim decision flicker.
/// Every bar a would-be candidate must clear before it may compete for
/// a render: whole-candidate support, per-cell support pruning, and the
/// post-prune gates. One implementation shared by the supernode sweep
/// and by remainder re-queue, so ground a render could not draw faces
/// exactly the bars a fresh candidate does.
#[allow(clippy::too_many_arguments)]
fn qualify_candidate(
    leaves: &mut LeafMemos,
    node: Supernode,
    mut portions: Vec<Portion>,
    coverage: &CoverageGrid,
    sport_tracks: &[(&str, &[GpsPoint])],
    config: &SectionConfig,
    cell_size: f64,
    tun: &Tunables,
    epochs: &[Option<i64>],
    span_s: i64,
    records: &mut Vec<BoundaryRecord>,
) -> Option<(Supernode, Vec<Portion>, f64)> {
    let approx_len = node.cells.len() as f64 * cell_size;
    if portions.is_empty()
        || !has_support(
            &portions,
            approx_len,
            config,
            opportunity(leaves, &node, coverage),
            epochs,
            span_s,
        )
    {
        return None;
    }

    // Pre-trim score: ordering must not depend on the trim below,
    // or a trimmed candidate sinks in the backoff queue and every
    // later candidate's represented-ground trim reshuffles. The
    // trim corrects a candidate's extent, never its priority.
    let score: f64 = portions.iter().map(|p| p.3).sum();

    // Support binds along the length, not just in total (rule 5): a
    // stretch of a candidate's ground traversed by fewer of its OWN
    // contributors than the floor is not this section's ground,
    // however hot stranger traffic made its cells. Without this, a
    // near-private spur welds onto a busy corridor through the
    // traffic gradient at their junction (adjacent thin cells always
    // pass the one-missing-track rule), inherits the corridor's
    // visit count, and can be rendered. The floor is the same bar
    // the whole section must meet in [`has_support`], fixed from
    // the pre-trim portions: recomputing it as portions shorten
    // would ratchet the length tier stricter each round and spiral
    // a legitimate short section to death. A qualifying pass must
    // cover two cells of arc, scaled down for candidates shorter
    // than that so a genuine pass over a short section still
    // counts. Cells and portions only ever shrink, so the loop
    // terminates.
    let mut lens: Vec<f64> = portions.iter().map(|p| p.3).collect();
    lens.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let median_len = lens[lens.len() / 2];
    let required =
        required_visits_for_length(median_len, opportunity(leaves, &node, coverage)) as usize;
    let floor = required.max(config.min_activities as usize) as u32;
    let pass_min_m = (2.0 * cell_size).min(0.5 * median_len);
    let mut node = node;
    loop {
        let cell_set: CellSet = node
            .cells
            .iter()
            .flat_map(|c| {
                (-1..=1i32).flat_map(move |dy| (-1..=1i32).map(move |dx| (c.0 + dy, c.1 + dx)))
            })
            .collect();
        let support = candidate_support(
            leaves,
            &portions,
            &cell_set,
            coverage,
            sport_tracks,
            pass_min_m,
            epochs,
        );
        let kept: Vec<Cell> = node
            .cells
            .iter()
            .copied()
            .filter(|c| support.get(c).copied().unwrap_or(0) >= floor)
            .collect();
        if kept.len() == node.cells.len() {
            break;
        }
        let kept_set: CellSet = kept.iter().copied().collect();
        let dropped: Vec<Cell> = node
            .cells
            .iter()
            .copied()
            .filter(|c| !kept_set.contains(c))
            .collect();
        let (lat, lng) = dropped.iter().fold((0.0, 0.0), |(la, ln), c| {
            let (cla, cln) = coverage.grid.centre_of(*c);
            (la + cla, ln + cln)
        });
        records.push(BoundaryRecord {
            latitude: lat / dropped.len() as f64,
            longitude: lng / dropped.len() as f64,
            section_ids: Vec::new(),
            reason: BoundaryReason::LowSupport {
                floor,
                dropped_cells: dropped.len() as u32,
            },
        });
        if kept.is_empty() {
            portions.clear();
            break;
        }
        node.cells = kept;
        portions = portions_for(&node, coverage, sport_tracks, config, cell_size, tun);
        if portions.is_empty() {
            break;
        }
    }
    let approx_len = node.cells.len() as f64 * cell_size;
    if portions.is_empty()
        || approx_len < config.min_section_length
        || !has_support(
            &portions,
            approx_len,
            config,
            opportunity(leaves, &node, coverage),
            epochs,
            span_s,
        )
    {
        return None;
    }
    Some((node, portions, score))
}

/// Whether an accepted section's traffic carries the candidate's:
/// containment of the candidate's set at the same-traffic bar. A braid
/// twin or chain neighbour shares the users whose ground it claims; a
/// distinct population's parallel path, the other bank of a river a
/// lane's width away in plan, does not, and a line its users never
/// run cannot represent their corridor.
fn shares_traffic(cand: &TrackSet, acc: &TrackSet, bar: f64) -> bool {
    if cand.is_empty() {
        return true;
    }
    let inter = cand.iter().filter(|t| acc.contains(t)).count();
    inter as f64 >= bar * cand.len() as f64
}

/// Ground the candidate's own tracks LAP (a class-3 pass) is
/// revolutions: an accepted through-line a braid width away may carry
/// the same users' approaches, but it cannot represent their laps.
/// Lapped ground is represented only by lapped ground, an accepted
/// ring on the same revolutions still dedups a second ring.
#[allow(clippy::too_many_arguments)]
fn probe_mask(
    probe: &[GpsPoint],
    accepted: &CellMap<Vec<(GpsPoint, u32)>>,
    acc_tracks: &[TrackSet],
    cand: &TrackSet,
    lapped_at: &dyn Fn(&GpsPoint) -> bool,
    same_traffic: f64,
    grid: &CellGrid,
    cell_size: f64,
) -> Vec<bool> {
    // The traffic test depends only on the accepted section, so one
    // answer per section serves every probe point: 0 unknown, 1 no, 2 yes.
    let mut share = vec![0u8; acc_tracks.len()];
    let mut shares = |ai: usize| {
        if share[ai] == 0 {
            share[ai] = 1 + shares_traffic(cand, &acc_tracks[ai], same_traffic) as u8;
        }
        share[ai] == 2
    };
    let mut mask = Vec::with_capacity(probe.len());
    for p in probe {
        let c = grid.cell_of(p.latitude, p.longitude);
        let mut p_lapped = None;
        let mut hit = false;
        'cells: for dy in -1..=1i32 {
            for dx in -1..=1i32 {
                let Some(v) = accepted.get(&(c.0 + dy, c.1 + dx)) else {
                    continue;
                };
                let lapped = *p_lapped.get_or_insert_with(|| lapped_at(p));
                for (q, ai) in v {
                    // Negated `>=` so a NaN distance counts as near,
                    // as it always has here.
                    #[allow(clippy::neg_cmp_op_on_partial_ord)]
                    let near = || !(crate::geo_utils::haversine_distance(p, q) >= cell_size);
                    let found = if lapped {
                        // Revolutions dedup geometrically: two
                        // populations cannot lap two distinct
                        // rings in one footprint, so an era
                        // split must not draw the ring twice.
                        near() && lapped_at(q)
                    } else {
                        // The cached traffic answer goes first: it
                        // skips the distance for a section whose
                        // users differ, and both tests are pure.
                        shares(*ai as usize) && near()
                    };
                    if found {
                        hit = true;
                        break 'cells;
                    }
                }
            }
        }
        mask.push(hit);
    }
    mask
}

impl AcceptedGround<'_> {
    /// Whether ground at `centre`, ridden by `traffic`, is already
    /// drawn: an accepted point sharing that traffic lies within
    /// `cell_size` of it. This is the distance and traffic test
    /// `probe_mask` applies to a probe point, so the render, the
    /// re-queue of a node's leftover cells and the orphan pool all
    /// answer "is this ground represented" alike.
    fn represents(&self, centre: &GpsPoint, traffic: &TrackSet) -> bool {
        let c = self.grid.cell_of(centre.latitude, centre.longitude);
        (-1..=1i32).any(|dy| {
            (-1..=1i32).any(|dx| {
                self.points.get(&(c.0 + dy, c.1 + dx)).is_some_and(|v| {
                    v.iter().any(|(q, ai)| {
                        crate::geo_utils::haversine_distance(centre, q) < self.cell_size
                            && shares_traffic(
                                traffic,
                                &self.tracks[*ai as usize],
                                self.same_traffic,
                            )
                    })
                })
            })
        })
    }

    /// Whether a coverage cell's ground is already drawn, tested at the
    /// cell's centre against the traffic recorded on it.
    fn represents_cell(
        &self,
        cell: Cell,
        cell_grid: &CellGrid,
        cell_tracks: &CellMap<TrackSet>,
    ) -> bool {
        let (latitude, longitude) = cell_grid.centre_of(cell);
        let centre = GpsPoint {
            latitude,
            longitude,
            elevation: None,
        };
        let no_traffic = TrackSet::default();
        self.represents(&centre, cell_tracks.get(&cell).unwrap_or(&no_traffic))
    }
}

/// The record for a pooled remainder dropped under the section length
/// floor, or `None` when too few riders ran it to be a section's worth.
fn short_remainder_record(
    cells: &[Cell],
    riders: &TrackSet,
    grid: &CellGrid,
    config: &SectionConfig,
) -> Option<BoundaryRecord> {
    if cells.is_empty() || riders.len() < config.min_activities as usize {
        return None;
    }
    let (lat, lng) = cells.iter().fold((0.0, 0.0), |(la, ln), c| {
        let (cla, cln) = grid.centre_of(*c);
        (la + cla, ln + cln)
    });
    Some(BoundaryRecord {
        latitude: lat / cells.len() as f64,
        longitude: lng / cells.len() as f64,
        section_ids: Vec::new(),
        reason: BoundaryReason::ShortRemainder {
            cells: cells.len() as u32,
            riders: riders.len() as u32,
        },
    })
}

/// The cells of a drawn node whose ground no accepted line represents:
/// the ground that re-enters the queue as a remainder, in cell order.
/// The cells under the drawn line and their eight neighbours leave
/// whoever rode them, so at least the node's own cells under the line
/// always go and every re-queue shrinks. Any other cell leaves only
/// when an accepted line sharing its traffic lies within a cell size of
/// its centre.
fn leftover_cells(
    cells: &[Cell],
    polyline: &[GpsPoint],
    cell_grid: &CellGrid,
    cell_tracks: &CellMap<TrackSet>,
    ground: &AcceptedGround,
) -> Vec<Cell> {
    let beside_line = cells_beside_line(polyline, cell_grid);
    let mut free: Vec<Cell> = cells
        .iter()
        .copied()
        .filter(|c| !beside_line.contains(c))
        .filter(|c| !ground.represents_cell(*c, cell_grid, cell_tracks))
        .collect();
    free.sort_unstable();
    free
}

/// The cells under a drawn line and their eight neighbours: the ring
/// that leaves whoever rode it when the node re-queues its leftover.
fn cells_beside_line(polyline: &[GpsPoint], cell_grid: &CellGrid) -> CellSet {
    let mut beside_line: CellSet = Default::default();
    for p in polyline {
        let c = cell_grid.cell_of(p.latitude, p.longitude);
        for dy in -1..=1i32 {
            for dx in -1..=1i32 {
                beside_line.insert((c.0 + dy, c.1 + dx));
            }
        }
    }
    beside_line
}

/// The ring cells a pooled remainder under the length floor takes in:
/// held cells beside one of its cells whose riders and the remainder's
/// are the same traffic, each sharing the bar of the other. A stretch run
/// whole can be cut by a drawn line's ring into a half the ring dropped
/// and a half the pool kept, each under the floor alone. The join stops at
/// cells adjacent to the remainder and never chains, so the ring rule
/// that frees ground beside a drawn line still holds for every other cell.
fn ring_join(
    remainder: &Supernode,
    held: &CellSet,
    cell_tracks: &CellMap<TrackSet>,
    same_traffic: f64,
) -> Vec<Cell> {
    let mut joined: Vec<Cell> = held
        .iter()
        .copied()
        .filter(|h| {
            let adjacent = remainder
                .cells
                .iter()
                .any(|c| (c.0 - h.0).abs() <= 1 && (c.1 - h.1).abs() <= 1);
            adjacent
                && cell_tracks.get(h).is_some_and(|t| {
                    !t.is_empty()
                        && shares_traffic(t, &remainder.tracks, same_traffic)
                        && shares_traffic(&remainder.tracks, t, same_traffic)
                })
        })
        .collect();
    joined.sort_unstable();
    joined
}

/// Maximal unrepresented runs of a probe, as half-open index ranges.
/// Represented islands shorter than `bridge_m` of travel are absorbed
/// into the surrounding run: crossing the accepted line is incidental
/// contact, not duplication.
fn unrepresented_runs(mask: &[bool], cum: &[f64], bridge_m: f64) -> Vec<(usize, usize)> {
    let mut runs: Vec<(usize, usize)> = Vec::new();
    let mut i = 0usize;
    while i < mask.len() {
        if mask[i] {
            i += 1;
            continue;
        }
        let s = i;
        while i < mask.len() && !mask[i] {
            i += 1;
        }
        match runs.last_mut() {
            Some(last) if cum[s] - cum[last.1 - 1] < bridge_m => last.1 = i,
            _ => runs.push((s, i)),
        }
    }
    runs
}

/// Every qualifying pass any track makes over `polyline`, as the detector
/// counts a section's population: the one cut both the draw step and the
/// chain alignment take after a line is settled. Each track's passes are pure
/// per track and kept under the render's key, so a newcomer pays for its own
/// cut and every earlier entry stands.
fn drawn_population(
    polyline: &[GpsPoint],
    render: (u32, usize, usize),
    track_map: &HashMap<&str, &[GpsPoint]>,
    bounds_of: &HashMap<&str, (f64, f64, f64, f64)>,
    config: &SectionConfig,
    cell_size: f64,
    leaves: &mut LeafMemos,
) -> Vec<SectionPortion> {
    let candidates =
        super::portions::portion_candidates_bounded(polyline, track_map, bounds_of, config);
    let dkey = DrawnKey {
        render,
        proximity_bits: config.proximity_threshold.to_bits(),
        cell_size_bits: cell_size.to_bits(),
    };
    let per_track = leaves.drawn.entry(dkey).or_default();
    let missing: Vec<&str> = candidates
        .iter()
        .copied()
        .filter(|id| !per_track.contains_key(*id))
        .collect();
    if !missing.is_empty() {
        let fresh = super::portions::portions_per_track(polyline, track_map, &missing, config);
        for (id, ports) in missing.iter().zip(fresh) {
            per_track.insert((*id).to_string(), ports);
        }
    }
    candidates
        .iter()
        .flat_map(|id| per_track[*id].iter().cloned())
        .collect()
}

/// The record of a section whose drawn population sits under the floor that
/// created it, or `None` when it holds. One judge for the redraw in the
/// draw step and the recount after the chain alignment, so a line re-cut
/// later cannot ship with fewer members than the floor it was drawn to.
fn under_creating_floor(
    section: &FrequentSection,
    creating_required: usize,
    track_index: &HashMap<&str, usize>,
    config: &SectionConfig,
    epochs: &[Option<i64>],
    span_s: i64,
) -> Option<BoundaryRecord> {
    let drawn: Vec<Portion> = section
        .activity_portions
        .iter()
        .filter_map(|p| {
            track_index.get(p.activity_id.as_str()).map(|&t| {
                (
                    t,
                    p.start_index as usize,
                    p.end_index as usize,
                    p.distance_meters,
                )
            })
        })
        .collect();
    if has_support_at(&drawn, creating_required, config, epochs, span_s) {
        return None;
    }
    let mid = section.polyline[section.polyline.len() / 2];
    Some(BoundaryRecord {
        latitude: mid.latitude,
        longitude: mid.longitude,
        section_ids: Vec::new(),
        reason: BoundaryReason::DrawnPopulation {
            kept: occasion_support(&drawn, epochs).0 as u32,
            floor: creating_required.max(config.min_activities as usize) as u32,
            representative: section.representative_activity_id.clone(),
            range: section.representative_range.unwrap_or_default(),
        },
    })
}

/// The lines accepted so far, as the backoff probe reads them: their
/// points indexed by backoff cell, each with its line's index into
/// `tracks`, and the traffic share and reach `probe_mask` applies.
struct AcceptedGround<'a> {
    points: &'a CellMap<Vec<(GpsPoint, u32)>>,
    tracks: &'a [TrackSet],
    grid: &'a CellGrid,
    same_traffic: f64,
    cell_size: f64,
}

/// What an emitted section's node held: the drawn line's length, the node's
/// portions and cells, the tracks that ran it and the opportunity it was
/// judged on.
struct EmittedNode<'a> {
    line_m: f64,
    portions: &'a [Portion],
    cells: &'a CellSet,
    tracks: &'a TrackSet,
    opportunity: usize,
}

/// A pass the detector left undrawn, named so a reader can tie it to the
/// record: the pass, a point on it, and the population that ran it whole.
struct UndrawnPass {
    pass: Portion,
    at: GpsPoint,
    kept: u32,
    floor: u32,
}

/// The longest pass a section's riders ran beyond its drawn line, when
/// those riders alone would stand as a section and a section's worth of
/// the pass lies on the node's ground that no accepted line represents.
/// The node drew one real pass, so ground its riders ran further than that
/// line is a section candidate of its own; when it is neither drawn nor
/// recorded the athlete sees a ridden-whole line vanish with no trace.
/// `None` when the drawn line is the longest pass or the further ground is
/// drawn.
fn undrawn_long_pass(
    node: &EmittedNode,
    accepted: &AcceptedGround,
    cell_grid: &CellGrid,
    sport_tracks: &[(&str, &[GpsPoint])],
    config: &SectionConfig,
    epochs: &[Option<i64>],
    span_s: i64,
) -> Option<UndrawnPass> {
    let min_len = config.min_section_length;
    let EmittedNode {
        line_m,
        portions,
        cells,
        tracks: node_tracks,
        opportunity,
    } = *node;
    let mut riders: Vec<Portion> = portions
        .iter()
        .copied()
        .filter(|p| p.3 >= line_m + min_len)
        .collect();
    if riders.is_empty() || !has_support(&riders, line_m, config, opportunity, epochs, span_s) {
        return None;
    }
    riders.sort_by(|a, b| {
        b.3.partial_cmp(&a.3)
            .unwrap_or(std::cmp::Ordering::Equal)
            .then(a.0.cmp(&b.0))
            .then(a.1.cmp(&b.1))
    });
    let floor =
        required_for_portions(&riders, line_m, opportunity).max(config.min_activities as usize);
    let kept = occasion_support(&riders, epochs).0;
    let not_lapped = |_: &GpsPoint| false;
    riders.into_iter().find_map(|pass| {
        let (t, s, e, _) = pass;
        let line = &sport_tracks[t].1[s..e];
        let mask = probe_mask(
            line,
            accepted.points,
            accepted.tracks,
            node_tracks,
            &not_lapped,
            accepted.same_traffic,
            accepted.grid,
            accepted.cell_size,
        );
        let on_node = |p: &GpsPoint| cells.contains(&cell_grid.cell_of(p.latitude, p.longitude));
        let fresh_m: f64 = line
            .windows(2)
            .enumerate()
            .filter(|(k, w)| !mask[*k] && !mask[k + 1] && on_node(&w[0]) && on_node(&w[1]))
            .map(|(_, w)| crate::geo_utils::haversine_distance(&w[0], &w[1]))
            .sum();
        (fresh_m >= min_len).then(|| UndrawnPass {
            pass,
            at: line[line.len() / 2],
            kept: u32::try_from(kept).unwrap_or(u32::MAX),
            floor: u32::try_from(floor).unwrap_or(u32::MAX),
        })
    })
}

/// The longest stretch of a section's riders' passes, on the section's
/// ground, that lies further than the ground tolerance from every accepted
/// line, when enough riders ran it whole to stand on their own. A line
/// drawn within a cell of this ground, run by traffic that shares the
/// section's, represents it to the backoff, so the stretch is never a
/// candidate and, without this, leaves no trace. `None` when no stretch a
/// section's length is off every line, or too few riders run it whole.
#[allow(clippy::too_many_arguments)]
fn stranded_stretch(
    node: &EmittedNode,
    lines: &[RunReach],
    cell_grid: &CellGrid,
    sport_tracks: &[(&str, &[GpsPoint])],
    ref_lat: f64,
    config: &SectionConfig,
    epochs: &[Option<i64>],
    span_s: i64,
) -> Option<UndrawnPass> {
    let on_node = |p: &GpsPoint| {
        node.cells
            .contains(&cell_grid.cell_of(p.latitude, p.longitude))
    };
    let mut stretches: Vec<Portion> = Vec::new();
    for &(t, s, e, _) in node.portions {
        let pts = &sport_tracks[t].1[s..e];
        for (a, b) in ground_runs_by(pts.len(), |i| {
            on_node(&pts[i]) && !lines.iter().any(|l| l.near(&pts[i]))
        }) {
            let metres: f64 = pts[a..b]
                .windows(2)
                .map(|w| crate::geo_utils::haversine_distance(&w[0], &w[1]))
                .sum();
            if metres >= config.min_section_length {
                stretches.push((t, s + a, s + b, metres));
            }
        }
    }
    stretches.sort_by(|a, b| {
        b.3.partial_cmp(&a.3)
            .unwrap_or(std::cmp::Ordering::Equal)
            .then(a.0.cmp(&b.0))
            .then(a.1.cmp(&b.1))
    });
    let pass = *stretches.first()?;
    let line = &sport_tracks[pass.0].1[pass.1..pass.2];
    let whole: Vec<Portion> = stretches
        .iter()
        .copied()
        .filter(|&(t, s, e, _)| {
            let reach = RunReach::new(&sport_tracks[t].1[s..e], ref_lat, GROUND_TOL_M);
            let near = line.iter().filter(|p| reach.near(p)).count();
            near as f64 >= 0.9 * line.len() as f64
        })
        .collect();
    if !has_support(&whole, pass.3, config, node.opportunity, epochs, span_s) {
        return None;
    }
    let floor =
        required_for_portions(&whole, pass.3, node.opportunity).max(config.min_activities as usize);
    Some(UndrawnPass {
        pass,
        at: line[line.len() / 2],
        kept: u32::try_from(occasion_support(&whole, epochs).0).unwrap_or(u32::MAX),
        floor: u32::try_from(floor).unwrap_or(u32::MAX),
    })
}

/// What a section's line was before the chain alignment re-cut it, so a
/// recount that finds nothing on the new line can put the old one back.
struct Realigned {
    section: usize,
    render_track: usize,
    polyline: Vec<GpsPoint>,
    distance_meters: f64,
    representative_activity_id: String,
    representative_range: Option<(u32, u32)>,
}

/// Rule 5 corollary: sections that tile one physical line prefer
/// geometry cut from ONE covering activity, so a chain renders as
/// consecutive ranges of a single real trace and its joints meet on a
/// shared trace point instead of splices from different days.
/// Boundaries, visits, evidence, and, critically, each member's SPAN
/// are untouched: the covering trace is cut where the member's own
/// medoid extent projects onto it, so only the source of the pixels
/// changes and jackknife extent stability is preserved (re-deriving
/// spans from the cover's portions sheared extents and cost ~20 points
/// of core persistence when probed). Assignment is a deterministic
/// greedy cover: the activity with a portion in the most
/// still-unassigned members wins (ties: most metres it already
/// represents, most portion metres, then activity id), so a Y-joint
/// unifies each limb pair that a real pass actually connects and never
/// invents a through-line no one rode.
fn unify_chain_references(
    sections: &mut [FrequentSection],
    portions: &[Vec<Portion>],
    sport_tracks: &[(&str, &[GpsPoint])],
    cell_size: f64,
    divergence: f64,
    tun: &Tunables,
    leaves: &mut LeafMemos,
) -> Vec<Realigned> {
    let n = sections.len();
    if n < 2 {
        return Vec::new();
    }
    let t_u = web_time::Instant::now();
    let line_digests: Vec<u64> = sections
        .iter()
        .map(|s| line_digest(&s.polyline, s.distance_meters))
        .collect();
    let link_tol = 2.0 * cell_size;
    let ends: Vec<Option<[GpsPoint; 2]>> = sections
        .iter()
        .map(|s| match (s.polyline.first(), s.polyline.last()) {
            (Some(a), Some(b)) => Some([*a, *b]),
            _ => None,
        })
        .collect();

    let mut uf: UnionFind<usize> = UnionFind::with_capacity(n);
    for i in 0..n {
        uf.make_set(i);
    }
    let mut links: Vec<(usize, usize)> = Vec::new();
    for (i, ea) in ends.iter().enumerate() {
        let Some(ea) = ea else { continue };
        for (j, eb) in ends.iter().enumerate().skip(i + 1) {
            let Some(eb) = eb else { continue };
            let close = ea.iter().any(|a| {
                eb.iter()
                    .any(|b| crate::geo_utils::haversine_distance(a, b) <= link_tol)
            });
            if close {
                links.push((i, j));
                uf.union(&i, &j);
            }
        }
    }
    phase!("u_links", t_u);
    if links.is_empty() {
        return Vec::new();
    }
    let mut components: Vec<Vec<usize>> = uf.groups().into_values().collect();
    components.sort();

    // member → (track index, start, end) once a covering activity wins it
    let mut chosen: HashMap<usize, (usize, usize, usize)> = HashMap::new();
    for members in &components {
        if members.len() < 2 {
            continue;
        }
        let mut cand: HashMap<usize, Vec<usize>> = HashMap::new();
        for &m in members {
            for &(t, ..) in &portions[m] {
                cand.entry(t).or_default().push(m);
            }
        }
        let mut ts: Vec<usize> = cand.keys().copied().collect();
        ts.sort_by(|&a, &b| sport_tracks[a].0.cmp(sport_tracks[b].0));
        let mut unassigned: HashSet<usize> = members.iter().copied().collect();
        let mut banned: HashSet<usize> = HashSet::new();
        loop {
            let mut pick: Option<(usize, f64, f64, usize)> = None;
            for &t in &ts {
                if banned.contains(&t) {
                    continue;
                }
                let ms: Vec<usize> = cand[&t]
                    .iter()
                    .copied()
                    .filter(|m| unassigned.contains(m))
                    .collect();
                if ms.len() < 2 {
                    continue;
                }
                let rep_m: f64 = ms
                    .iter()
                    .filter(|&&m| sections[m].representative_activity_id == sport_tracks[t].0)
                    .map(|&m| sections[m].distance_meters)
                    .sum();
                let tot_m: f64 = ms
                    .iter()
                    .map(|&m| {
                        portions[m]
                            .iter()
                            .filter(|p| p.0 == t)
                            .map(|p| p.3)
                            .sum::<f64>()
                    })
                    .sum();
                let better = match pick {
                    None => true,
                    Some((c, r, tm, _)) => {
                        ms.len() > c || (ms.len() == c && (rep_m > r || (rep_m == r && tot_m > tm)))
                    }
                };
                if better {
                    pick = Some((ms.len(), rep_m, tot_m, t));
                }
            }
            let Some((_, _, _, t)) = pick else { break };
            // Extent-preserving re-cut: the member keeps the span its
            // medoid machinery chose (that span is what jackknife
            // stability rests on); only the source trace changes.
            // Project the current polyline's ends onto t's portion and
            // cut there. The cover must run the member's own line, not
            // a braid twin or a shortcut through the same corridor:
            // both ends and the whole body must sit within
            // COVER_TOLERANCE_CELLS of the cut, or the member keeps its
            // own reference.
            let half = COVER_TOLERANCE_CELLS * cell_size;
            let mut assigned_any = false;
            for &m in &cand[&t] {
                if !unassigned.contains(&m) {
                    continue;
                }
                let Some(&(_, s, e, _)) = portions[m].iter().find(|p| p.0 == t) else {
                    continue;
                };
                let ukey = UnifyKey {
                    line: line_digests[m],
                    track: track_num(leaves, sport_tracks[t].0),
                    start: s,
                    end: e,
                    cell_size_bits: cell_size.to_bits(),
                    divergence_bits: divergence.to_bits(),
                };
                if let Some(hit) = leaves.unify.get(&ukey) {
                    if let Some((lo, hi)) = *hit {
                        chosen.insert(m, (t, lo, hi));
                        unassigned.remove(&m);
                        assigned_any = true;
                    }
                    continue;
                }
                let decision = (|| {
                    let pts = sport_tracks[t].1;
                    let g = &sections[m].polyline;
                    let (Some(gf), Some(gl)) = (g.first(), g.last()) else {
                        return None;
                    };
                    let nearest = |target: &GpsPoint| -> (usize, f64) {
                        let mut best = (s, f64::INFINITY);
                        for (k, p) in pts.iter().enumerate().take(e).skip(s) {
                            let d = crate::geo_utils::haversine_distance(p, target);
                            if d < best.1 {
                                best = (k, d);
                            }
                        }
                        best
                    };
                    let (i0, d0) = nearest(gf);
                    let (i1, d1) = nearest(gl);
                    if d0 > half || d1 > half {
                        return None;
                    }
                    let (lo, hi) = if i0 <= i1 { (i0, i1) } else { (i1, i0) };
                    if hi < lo + 1 {
                        return None;
                    }
                    let cut = &pts[lo..=hi];
                    let off_line = g
                        .iter()
                        .step_by(3)
                        .filter(|p| {
                            !cut.iter()
                                .any(|q| crate::geo_utils::haversine_distance(p, q) < half)
                        })
                        .count();
                    if off_line * 20 > g.len().div_ceil(3) {
                        return None;
                    }
                    // A shallow shortcut can hide inside the lateral
                    // envelope (a hairpin bulge adds path without leaving
                    // it); the cut must also match the member's length
                    // within the divergence share.
                    let cut_m = crate::matching::calculate_route_distance(cut);
                    if (cut_m - sections[m].distance_meters).abs()
                        > divergence * sections[m].distance_meters
                    {
                        return None;
                    }
                    // A closed member must stay closed: within the length
                    // share a cover can still re-cut a revolution into an
                    // arc, and an unrolled ring is not a reference swap.
                    let member_gap = crate::geo_utils::haversine_distance(gf, gl);
                    if member_gap <= 0.2 * sections[m].distance_meters {
                        let cut_gap = crate::geo_utils::haversine_distance(
                            cut.first().unwrap(),
                            cut.last().unwrap(),
                        );
                        if cut_gap > (0.2 * cut_m).max(2.0 * half) {
                            return None;
                        }
                    }
                    // A cover must not be dirtier than the line it
                    // replaces: the shared trace can spin inside the
                    // member's extent where the member's own render was
                    // fold-free, and a tight fold hides inside both the
                    // lateral envelope and the length share.
                    let pen_near = cell_size * 0.2;
                    let cut_pen = self_pass_penalty(cut, pen_near, cell_size)
                        .max(out_and_back_penalty(cut, pen_near, cell_size));
                    let own_pen = self_pass_penalty(g, pen_near, cell_size)
                        .max(out_and_back_penalty(g, pen_near, cell_size));
                    if cut_pen > own_pen.max(tun.self_pass_clean) {
                        return None;
                    }
                    Some((lo, hi + 1))
                })();
                leaves.unify.insert(ukey, decision);
                if let Some((lo, hi)) = decision {
                    chosen.insert(m, (t, lo, hi));
                    unassigned.remove(&m);
                    assigned_any = true;
                }
            }
            if !assigned_any {
                banned.insert(t);
            }
        }
    }
    if chosen.is_empty() {
        return Vec::new();
    }

    // Joint snap: linked pairs now cut from the same trace meet at a
    // shared trace point. A gap wider than the link tolerance is real
    // unrepresented ground and stays open. A CLOSED member meets
    // nobody, its joint is its own closure, and snapping a ring to a
    // neighbour's midpoint unrolls the revolution every adoption
    // guard preserved.
    let closed = |m: usize| {
        let g = &sections[m].polyline;
        match (g.first(), g.last()) {
            (Some(a), Some(b)) => {
                crate::geo_utils::haversine_distance(a, b)
                    <= 0.2 * sections[m].distance_meters.max(1.0)
            }
            _ => false,
        }
    };
    for &(i, j) in &links {
        let (Some(&(ti, si, ei)), Some(&(tj, sj, ej))) = (chosen.get(&i), chosen.get(&j)) else {
            continue;
        };
        if ti != tj {
            continue;
        }
        let pts = sport_tracks[ti].1;
        let (ma, sa, ea, mb, sb, eb) = if si <= sj {
            (i, si, ei, j, sj, ej)
        } else {
            (j, sj, ej, i, si, ei)
        };
        if ea < sb {
            let gap_m: f64 = (ea..=sb)
                .map(|k| crate::geo_utils::haversine_distance(&pts[k - 1], &pts[k]))
                .sum();
            if gap_m > link_tol {
                continue;
            }
        }
        let mid = (ea + sb) / 2;
        if mid <= sa || mid + 2 > eb {
            continue;
        }
        // A closed member may snap only at its own closure: a
        // lollipop head's mouth IS its joint, but re-cutting a ring at
        // a neighbour's midpoint unrolls the revolution every
        // adoption guard preserved.
        let keeps_closure = |m: usize, s: usize, e: usize| {
            if !closed(m) {
                return true;
            }
            let seg = &pts[s..e];
            let eg = crate::geo_utils::haversine_distance(&seg[0], &seg[seg.len() - 1]);
            eg <= (0.2 * crate::matching::calculate_route_distance(seg)).max(cell_size)
        };
        if !keeps_closure(ma, sa, mid + 1) || !keeps_closure(mb, mid, eb) {
            continue;
        }
        chosen.insert(ma, (ti, sa, mid + 1));
        chosen.insert(mb, (ti, mid, eb));
    }

    // Each iteration writes one section, keyed by the member it came from.
    let mut realigned = Vec::new();
    #[allow(clippy::iter_over_hash_type)]
    for (&m, &(t, s, e)) in &chosen {
        let pts = sport_tracks[t].1;
        let e = e.min(pts.len());
        if e < s + 2 {
            continue;
        }
        realigned.push(Realigned {
            section: m,
            render_track: t,
            polyline: std::mem::take(&mut sections[m].polyline),
            distance_meters: sections[m].distance_meters,
            representative_activity_id: std::mem::take(&mut sections[m].representative_activity_id),
            representative_range: sections[m].representative_range,
        });
        sections[m].polyline = pts[s..e].to_vec();
        sections[m].distance_meters = crate::matching::calculate_route_distance(&pts[s..e]);
        sections[m].representative_activity_id = sport_tracks[t].0.to_string();
        sections[m].representative_range = Some((s as u32, e as u32));
    }
    realigned.sort_by_key(|r| r.section);
    realigned
}

/// Detect sections for one sport's tracks via the unified pipeline.
///
/// Tracks split into geographic clusters first and the pipeline runs
/// per cluster on the cluster's own reference latitude. One global
/// plane sizes east-west cells by cos(reference)/cos(local), ~14%
/// wrong for a corpus spanning both hemispheres, and lets ground
/// on another continent shift every cell boundary at home; local
/// projection removes both, and makes each region's catalogue
/// independent of the rest of the corpus.
#[allow(clippy::too_many_arguments)]
fn detect_for_sport(
    sport: &str,
    sport_tracks: &[(&str, &[GpsPoint])],
    sport_seconds: &[&[f64]],
    config: &SectionConfig,
    tun: &Tunables,
    section_idx: &mut usize,
    records: &mut Vec<BoundaryRecord>,
    starts: &HashMap<String, i64>,
) -> Vec<FrequentSection> {
    if sport_tracks.len() < config.min_activities as usize {
        return Vec::new();
    }
    let mut sections = Vec::new();
    for cluster in geo_clusters(sport_tracks, tun.cluster_gap_m) {
        let c_tracks: Vec<(&str, &[GpsPoint])> = cluster.iter().map(|&i| sport_tracks[i]).collect();
        let c_seconds: Vec<&[f64]> = cluster
            .iter()
            .map(|&i| sport_seconds.get(i).copied().unwrap_or(&[]))
            .collect();
        sections.extend(detect_for_cluster(
            sport,
            &c_tracks,
            &c_seconds,
            config,
            tun,
            section_idx,
            records,
            starts,
        ));
    }
    sections
}

/// One geographic cluster's pipeline: coverage grid → same-traffic
/// supernodes → fixed point → candidates → selection backoff.
///
/// The body past the grid is [`detect_for_cluster_with_grid`], shared
/// verbatim with the cached incremental
/// ([`detect_sections_incremental_cached_with_policy`]) so a touched cluster's
/// recompute is byte-identical to the batch's.
#[allow(clippy::too_many_arguments)]
fn detect_for_cluster(
    sport: &str,
    sport_tracks: &[(&str, &[GpsPoint])],
    sport_seconds: &[&[f64]],
    config: &SectionConfig,
    tun: &Tunables,
    section_idx: &mut usize,
    records: &mut Vec<BoundaryRecord>,
    starts: &HashMap<String, i64>,
) -> Vec<FrequentSection> {
    if sport_tracks.len() < config.min_activities as usize {
        return Vec::new();
    }
    let cell_size = cluster_cell_size(config);
    let mut leaves = LeafMemos::default();
    let coverage = build_coverage_grid(sport_tracks, sport_seconds, cell_size, tun, &mut leaves);
    detect_for_cluster_with_grid(
        sport,
        sport_tracks,
        &coverage,
        cell_size,
        config,
        tun,
        section_idx,
        records,
        &mut leaves,
        starts,
        &HashSet::new(),
    )
}

/// The discovery half of [`detect_for_cluster`], run against an
/// already-built [`CoverageGrid`]. A pure function of `(coverage,
/// sport_tracks)`: given the same grid and the same track ordering it
/// emits byte-identical sections. Both the batch and the cached
/// incremental build the grid ([`build_coverage_grid`]) then call this, so
/// a touched cluster's recompute matches the batch exactly.
#[allow(clippy::too_many_arguments)]
/// The memo keys of one candidate: the sorted portion set plus the config
/// bits each leaf reads. One constructor so the warm-up pass and the
/// selection loop can never disagree on a key.
fn candidate_keys(
    portions: &[Portion],
    track_nums: &[u32],
    sport: &str,
    config: &SectionConfig,
    ref_lat: f64,
    cell_size: f64,
) -> (ConsensusKey, RenderKey) {
    let rkey = render_key(portions, track_nums, ref_lat, cell_size);
    (
        ConsensusKey {
            portions: rkey.portions.clone(),
            sport: sport.to_string(),
            proximity_bits: config.proximity_threshold.to_bits(),
            min_activities: config.min_activities,
            max_len_bits: config.max_section_length.to_bits(),
        },
        rkey,
    )
}

/// The render memo key of a portion set, as [`candidate_keys`] forms it.
fn render_key(portions: &[Portion], track_nums: &[u32], ref_lat: f64, cell_size: f64) -> RenderKey {
    let mut sp: Vec<(u32, usize, usize)> = portions
        .iter()
        .map(|&(t, ps, pe, _)| (track_nums[t], ps, pe))
        .collect();
    sp.sort_unstable();
    RenderKey {
        portions: sp,
        ref_lat_bits: ref_lat.to_bits(),
        cell_size_bits: cell_size.to_bits(),
    }
}

/// The consensus leaf of one candidate: synthesise the anchor-paired
/// cluster and run [`process_cluster_with`], id left blank exactly as the memo
/// stores it. Pure in the portion set, so many candidates can compute
/// concurrently. The medoid reads its pair scores from `medoid` and leaves
/// the ones it computed in `fresh`.
fn consensus_leaf(
    portions: &[Portion],
    sport: &str,
    sport_tracks: &[(&str, &[GpsPoint])],
    track_map: &HashMap<&str, &[GpsPoint]>,
    config: &SectionConfig,
    medoid: MedoidCtx<'_>,
    fresh: &mut MedoidFresh,
) -> Option<FrequentSection> {
    let anchor = portions[0];
    let anchor_id = sport_tracks[anchor.0].0.to_string();
    let anchor_range = (anchor.1, anchor.2);

    let mut overlaps: Vec<FullTrackOverlap> = Vec::with_capacity(portions.len());
    let mut activity_ids: HashSet<String> = HashSet::with_capacity(portions.len());
    activity_ids.insert(anchor_id.clone());
    for &(t_idx, s, e, _) in portions.iter().skip(1) {
        let other_id = sport_tracks[t_idx].0.to_string();
        activity_ids.insert(other_id.clone());
        overlaps.push(FullTrackOverlap {
            activity_a: anchor_id.clone(),
            activity_b: other_id,
            range_a: anchor_range,
            range_b: (s, e),
        });
    }
    if overlaps.is_empty() {
        overlaps.push(FullTrackOverlap {
            activity_a: anchor_id.clone(),
            activity_b: anchor_id,
            range_a: anchor_range,
            range_b: anchor_range,
        });
    }

    let cluster = OverlapCluster {
        overlaps,
        activity_ids,
    };
    process_cluster_with(
        0,
        cluster,
        sport,
        track_map,
        config,
        None,
        Some(medoid),
        fresh,
        // The redraw rebuilds the population over the drawn line and
        // overwrites both fields, so counting passes here is dead work.
        false,
    )
    .map(|mut sec| {
        sec.id = String::new();
        sec
    })
}

/// Remember the penalties a render computed, keyed by pass.
fn keep_pens(leaves: &mut LeafMemos, rows: &[(String, usize, usize, f64, f64)], cell_size: f64) {
    let near = cell_size * 0.2;
    let gap = cell_size;
    for (id, s, e, pen, _) in rows {
        let key = PenKey {
            track: track_num(leaves, id),
            start: *s,
            end: *e,
            near_bits: near.to_bits(),
            gap_bits: gap.to_bits(),
        };
        leaves.pens.entry(key).or_insert(*pen);
    }
}

/// One render leaf's output: the memo rows, the per-sample support of
/// every pass it read, and the point-distance tests it made.
struct RenderLeaf {
    rows: Vec<(String, usize, usize, f64, f64)>,
    support: PassSupport,
    /// Read only by the work counters.
    #[cfg_attr(not(feature = "counters"), allow(dead_code))]
    tests: usize,
}

/// The render leaf of one candidate: pass penalties and minority runs as
/// memo rows, in portion order. Pure in the portion set; the per-portion
/// map fans out so even a single heavy candidate uses the machine.
///
/// A sample's support is the size of a set of tracks, so when `supports`
/// holds the counts of the parent, this candidate less the portions of the
/// tracks `routed` names, an old pass's count only rises by the routed
/// tracks within reach of it, found through an index over their portions
/// alone. Only the routed passes scan the whole index. Without the parent
/// every pass scans it, with the same result.
#[allow(clippy::too_many_arguments)]
fn render_leaf(
    portions: &[Portion],
    sport_tracks: &[(&str, &[GpsPoint])],
    track_nums: &[u32],
    pens: &HashMap<PenKey, f64>,
    supports: &SupportMemo,
    routed: &[bool],
    ref_lat: f64,
    cell_size: f64,
) -> RenderLeaf {
    let near = cell_size * 0.2;
    let gap = cell_size;
    let (old, new): (Vec<Portion>, Vec<Portion>) = portions
        .iter()
        .partition(|p| !routed.get(p.0).copied().unwrap_or(false));
    let parent = (!old.is_empty())
        .then(|| supports.get(&render_key(&old, track_nums, ref_lat, cell_size)))
        .flatten();
    let fine = portion_point_index(
        if parent.is_some() { &new } else { portions },
        sport_tracks,
        ref_lat,
        25.0,
    );
    // With a parent, `fine` holds the routed portions only, and the index
    // over every portion is built for the first pass that needs it.
    let whole: std::sync::OnceLock<PointIndex> = std::sync::OnceLock::new();
    let all = || match parent {
        None => &fine,
        Some(_) => whole.get_or_init(|| portion_point_index(portions, sport_tracks, ref_lat, 25.0)),
    };
    // Distinct tracks, matching the index. Route choice is per outing: an
    // athlete lapping ground ten times is still one contributor to where
    // the line goes.
    let distinct = portions.iter().map(|p| p.0).collect::<HashSet<_>>().len();
    let leaf = |&(t, s, e, _): &Portion| {
        let seg = &sport_tracks[t].1[s..e];
        let key = PenKey {
            track: track_nums[t],
            start: s,
            end: e,
            near_bits: near.to_bits(),
            gap_bits: gap.to_bits(),
        };
        let pen = match pens.get(&key) {
            Some(&p) => p,
            None => self_pass_penalty(seg, near, gap).max(out_and_back_penalty(seg, near, gap)),
        };
        let samples = run_samples(seg, ref_lat);
        let mut tests = 0usize;
        let mut stamp = TrackStamp::default();
        let known = parent
            .and_then(|par| par.get(&(track_nums[t], s, e)))
            .filter(|c| c.len() == samples.len());
        let support: Vec<u32> = match known {
            Some(base) => samples
                .iter()
                .zip(base)
                .map(|(&(_, i), &b)| {
                    b + support_at(&seg[i], &fine, ref_lat, 25.0, 25.0, &mut stamp, &mut tests)
                })
                .collect(),
            None => {
                let all = all();
                samples
                    .iter()
                    .map(|&(_, i)| {
                        support_at(&seg[i], all, ref_lat, 25.0, 25.0, &mut stamp, &mut tests)
                    })
                    .collect()
            }
        };
        let run = minority_run_m(seg, &samples, &support, distinct);
        (
            (sport_tracks[t].0.to_string(), s, e, pen, run),
            ((track_nums[t], s, e), support),
            tests,
        )
    };
    #[cfg(feature = "parallel")]
    let out: Vec<_> = {
        use rayon::prelude::*;
        portions.par_iter().map(leaf).collect()
    };
    #[cfg(not(feature = "parallel"))]
    let out: Vec<_> = portions.iter().map(leaf).collect();
    let tests = out.iter().map(|o| o.2).sum();
    let (rows, support) = out.into_iter().map(|(r, s, _)| (r, s)).unzip();
    RenderLeaf {
        rows,
        support,
        tests,
    }
}

/// Keep what a render miss computed: its penalties, its rows and its
/// per-sample support, and count its point-distance tests.
fn keep_render(leaves: &mut LeafMemos, rkey: RenderKey, leaf: RenderLeaf, cell_size: f64) {
    keep_pens(leaves, &leaf.rows, cell_size);
    #[cfg(feature = "counters")]
    {
        leaves.render_tests += leaf.tests;
    }
    leaves.supports.keep(rkey.clone(), leaf.support);
    leaves.render.entry(rkey).or_insert(leaf.rows);
}

#[allow(clippy::too_many_arguments)]
fn detect_for_cluster_with_grid(
    sport: &str,
    sport_tracks: &[(&str, &[GpsPoint])],
    coverage: &CoverageGrid,
    cell_size: f64,
    config: &SectionConfig,
    tun: &Tunables,
    section_idx: &mut usize,
    records: &mut Vec<BoundaryRecord>,
    leaves: &mut LeafMemos,
    starts: &HashMap<String, i64>,
    routed: &HashSet<&str>,
) -> Vec<FrequentSection> {
    let cluster_first_record = records.len();
    // Start epochs by track index: every support test reads these
    // instead of hashing an id per portion.
    let epochs: Vec<Option<i64>> = sport_tracks
        .iter()
        .map(|(id, _)| starts.get(*id).copied())
        .collect();
    // Hot cells: adaptive floor, never an absolute constant.
    let hot_min = (config.min_activities as usize).max(2);
    let mut hot_cells: Vec<Cell> = coverage
        .cell_tracks
        .iter()
        .filter(|(_, ts)| ts.len() >= hot_min)
        .map(|(c, _)| *c)
        .collect();
    hot_cells.sort_unstable();

    if hot_cells.is_empty() {
        return Vec::new();
    }

    let divergence = clamped_divergence(config);
    let span_s = (tun.occasion_span_h * 3600.0) as i64;
    let same_traffic = same_traffic_share(config);

    let t_partition = web_time::Instant::now();
    let mut supernodes = partition_supernodes(&hot_cells, coverage, same_traffic);
    phase!("partition", t_partition);
    let t_worthy = web_time::Instant::now();

    // Two rules applied to a fixed point:
    //  * a component that cannot be a section is not a barrier, absorb it
    //  * a boundary only survives where the diverging branch is itself a
    //    section. A cut whose branch never surfaces is invisible on the
    //    map: the corridor stops for no reason the athlete can see.
    // Absorbing and merging can promote a component, so iterate.
    let mut worthy = section_worthiness(
        &supernodes,
        coverage,
        sport_tracks,
        config,
        cell_size,
        tun,
        leaves,
        &epochs,
    );
    for _ in 0..5 {
        let before = supernodes.len();
        supernodes = merge_non_fork_boundaries(
            supernodes,
            coverage,
            divergence,
            config.min_activities,
            &worthy,
        );
        if supernodes.len() == before {
            // Nothing merged, so `worthy` still describes exactly these
            // components; the explanation pass below reuses it.
            break;
        }
        worthy = section_worthiness(
            &supernodes,
            coverage,
            sport_tracks,
            config,
            cell_size,
            tun,
            leaves,
            &epochs,
        );
    }

    // Every boundary that survived explains itself, as data.
    let cut_sides = explain_boundaries(
        &supernodes,
        sport_tracks,
        coverage,
        divergence,
        config.min_activities,
        &worthy,
        records,
    );

    let track_map: HashMap<&str, &[GpsPoint]> =
        sport_tracks.iter().map(|(id, pts)| (*id, *pts)).collect();
    let track_index: HashMap<&str, usize> = sport_tracks
        .iter()
        .enumerate()
        .map(|(t, (id, _))| (*id, t))
        .collect();
    let track_nums: Vec<u32> = sport_tracks
        .iter()
        .map(|(id, _)| track_num(leaves, id))
        .collect();
    let num_of: HashMap<&str, u32> = sport_tracks
        .iter()
        .zip(&track_nums)
        .map(|((id, _), &n)| (*id, n))
        .collect();
    // Which tracks the fold routed this call, by track index: a render miss
    // drops their portions to find the candidate it grew from.
    let routed_t: Vec<bool> = sport_tracks
        .iter()
        .map(|(id, _)| routed.contains(id))
        .collect();
    let bounds_of: HashMap<&str, (f64, f64, f64, f64)> = sport_tracks
        .iter()
        .map(|(id, pts)| {
            let b = *leaves
                .track_bounds
                .entry((*id).to_string())
                .or_insert_with(|| super::portions::track_bounds(pts));
            (*id, b)
        })
        .collect();
    let mut sections: Vec<FrequentSection> = Vec::new();

    // Candidates that could stand as sections, scored by the real usage
    // they represent (total portion metres).
    //
    // Ground whose candidate dies, under the length floor, at
    // qualification, or backed off during selection, is not discarded:
    // its cells pool in `orphaned` and re-enter the queue once the
    // first pass drains. The strict same-traffic partition shreds a
    // corridor at every junction cell whose track set a crossing path
    // inflates, and the shreds die one by one while the through
    // traffic they carry is real. The pool re-partitions at
    // through-traffic granularity so junction shreds reassemble, then
    // every pooled candidate faces the same floors, probes, and
    // backoff as any other, one retry per cell, so the salvage
    // terminates.
    let mut orphaned: std::collections::BTreeSet<Cell> = std::collections::BTreeSet::new();
    phase!("worthiness", t_worthy);
    let t_portions = web_time::Instant::now();
    let mut candidates: Vec<Queued> = Vec::new();
    for (n_idx, node) in supernodes.iter().enumerate() {
        // Rough length from core cell count (cells are ~square).
        let approx_len = node.cells.len() as f64 * cell_size;
        if approx_len < config.min_section_length {
            orphaned.extend(node.cells.iter().copied());
            continue;
        }

        let portions =
            portions_for_memo(leaves, node, coverage, sport_tracks, config, cell_size, tun);
        let owned = Supernode {
            cells: node.cells.clone(),
            tracks: node.tracks.clone(),
        };
        let first_record = records.len();
        if let Some(qualified) = qualify_candidate(
            leaves,
            owned,
            portions,
            coverage,
            sport_tracks,
            config,
            cell_size,
            tun,
            &epochs,
            span_s,
            records,
        ) {
            let (node, portions, score) = qualified;
            let shaped = (first_record..records.len()).collect();
            candidates.push((n_idx, node, portions, score, shaped));
        } else {
            orphaned.extend(node.cells.iter().copied());
        }
    }
    candidates.sort_by(|a, b| {
        b.3.partial_cmp(&a.3)
            .unwrap_or(std::cmp::Ordering::Equal)
            .then(a.0.cmp(&b.0))
    });

    // The selection loop below is inherently serial (occupation order), but
    // its expensive leaves, consensus and the render penalties/runs, are
    // pure per candidate. Warm the memos for the whole initial list
    // concurrently, inserting in candidate order; the loop then mostly
    // hits, and trimmed or salvaged variants still compute inline on their
    // own portion sets.
    #[cfg(feature = "parallel")]
    {
        use rayon::prelude::*;
        phase!("portions", t_portions);
        let t_leaves = web_time::Instant::now();
        let leaves_ro: &LeafMemos = leaves;
        #[cfg(feature = "profile")]
        let miss_us = std::sync::atomic::AtomicU64::new(0);
        let computed: Vec<_> = candidates
            .par_iter()
            .map(|(_, _, portions, _, _)| {
                #[cfg(feature = "profile")]
                let t_miss = web_time::Instant::now();
                let (ckey, rkey) = candidate_keys(
                    portions,
                    &track_nums,
                    sport,
                    config,
                    coverage.ref_lat,
                    cell_size,
                );
                let mut fresh = MedoidFresh::default();
                let cons = (!leaves_ro.consensus.contains_key(&ckey)).then(|| {
                    let medoid = MedoidCtx {
                        memo: &leaves_ro.medoid,
                        nums: &num_of,
                    };
                    consensus_leaf(
                        portions,
                        sport,
                        sport_tracks,
                        &track_map,
                        config,
                        medoid,
                        &mut fresh,
                    )
                });
                let rows = (!leaves_ro.render.contains_key(&rkey)).then(|| {
                    render_leaf(
                        portions,
                        sport_tracks,
                        &track_nums,
                        &leaves_ro.pens,
                        &leaves_ro.supports,
                        &routed_t,
                        coverage.ref_lat,
                        cell_size,
                    )
                });
                #[cfg(feature = "profile")]
                if cons.is_some() || rows.is_some() {
                    miss_us.fetch_add(
                        t_miss.elapsed().as_micros() as u64,
                        std::sync::atomic::Ordering::Relaxed,
                    );
                }
                (ckey, cons, rkey, rows, fresh)
            })
            .collect();
        #[cfg(feature = "profile")]
        eprintln!(
            "PROFILE leaves_miss_us {}",
            miss_us.load(std::sync::atomic::Ordering::Relaxed)
        );
        #[cfg(feature = "profile")]
        {
            let cons_miss = computed.iter().filter(|c| c.1.is_some()).count();
            let render_miss = computed.iter().filter(|c| c.3.is_some()).count();
            eprintln!("PROFILE cons_miss {cons_miss}");
            eprintln!("PROFILE render_miss {render_miss}");
            eprintln!("PROFILE candidates {}", computed.len());
        }
        for (ckey, cons, rkey, rows, fresh) in computed {
            leaves.medoid.absorb(fresh);
            if let Some(c) = cons {
                leaves.consensus.entry(ckey).or_insert(c);
            }
            match rows {
                Some(r) => keep_render(leaves, rkey, r, cell_size),
                None => leaves.supports.carry(&rkey),
            }
        }
        phase!("leaves", t_leaves);
    }

    let t_backoff = web_time::Instant::now();
    #[cfg(feature = "profile")]
    let mut lap_acc = [0u128; 9];
    #[cfg(feature = "profile")]
    let mut lap = web_time::Instant::now();
    macro_rules! lap {
        ($i:expr) => {
            #[cfg(feature = "profile")]
            {
                lap_acc[$i] += lap.elapsed().as_micros();
                lap = web_time::Instant::now();
            }
        };
    }
    let backoff_grid = CellGrid::new(cell_size, coverage.ref_lat);
    let mut accepted_pts: CellMap<Vec<(GpsPoint, u32)>> = Default::default();
    let mut acc_tracks: Vec<TrackSet> = Vec::new();
    let mut emitted_portions: Vec<Vec<Portion>> = Vec::new();
    let mut queue: std::collections::VecDeque<Queued> = candidates.into_iter().collect();
    // The cells each emitted section was selected on, beside `sections`:
    // what a cut's two sides are matched against once selection is done.
    let mut emitted_cells: Vec<CellSet> = Vec::new();
    // The visit floor each emitted section was created under, indexed like
    // `sections`.
    let mut creating_floors: Vec<usize> = Vec::new();
    // The opportunity each emitted section's node was judged on, indexed
    // like `sections`.
    let mut emitted_opportunity: Vec<usize> = Vec::new();
    let mut pooled_ever: CellSet = Default::default();
    // Cells the ring of a drawn line kept out of its node's re-queue.
    let mut ring_held: CellSet = Default::default();
    loop {
        lap!(4);
        let Some((mark, node, portions, score, shaped)) = queue.pop_front() else {
            // The pass drained: pool the orphaned ground and retry it.
            // Cells already retried once are dropped, so the salvage
            // strictly shrinks and terminates. A cell beside an
            // accepted line stays: a short stretch the same riders run
            // whole is judged as a remainder, and the selection backoff
            // trims whatever the line already draws.
            let pool: Vec<Cell> = orphaned
                .iter()
                .copied()
                .filter(|c| !pooled_ever.contains(c))
                .collect();
            orphaned.clear();
            if pool.is_empty() {
                break;
            }
            pooled_ever.extend(pool.iter().copied());
            for mut remainder in partition_pooled(&pool, coverage, same_traffic) {
                if (remainder.cells.len() as f64) * cell_size < config.min_section_length {
                    let joined =
                        ring_join(&remainder, &ring_held, &coverage.cell_tracks, same_traffic);
                    if ((remainder.cells.len() + joined.len()) as f64) * cell_size
                        >= config.min_section_length
                    {
                        for c in &joined {
                            ring_held.remove(c);
                            remainder
                                .tracks
                                .extend(coverage.cell_tracks[c].iter().copied());
                        }
                        remainder.cells.extend(joined);
                        remainder.cells.sort_unstable();
                    }
                }
                if (remainder.cells.len() as f64) * cell_size < config.min_section_length {
                    records.extend(short_remainder_record(
                        &remainder.cells,
                        &remainder.tracks,
                        &coverage.grid,
                        config,
                    ));
                    continue;
                }
                let rem_portions = portions_for_memo(
                    leaves,
                    &remainder,
                    coverage,
                    sport_tracks,
                    config,
                    cell_size,
                    tun,
                );
                let first_record = records.len();
                let Some((rem_node, rem_portions, rem_score)) = qualify_candidate(
                    leaves,
                    remainder,
                    rem_portions,
                    coverage,
                    sport_tracks,
                    config,
                    cell_size,
                    tun,
                    &epochs,
                    span_s,
                    records,
                ) else {
                    continue;
                };
                let shaped = (first_record..records.len()).collect();
                queue.push_back((usize::MAX, rem_node, rem_portions, rem_score, shaped));
            }
            if queue.is_empty() {
                break;
            }
            continue;
        };
        let iteration_first_record = records.len();
        // Selection backoff (rule 6): ground already represented by an
        // accepted polyline is never re-emitted. The probe walks the
        // candidate's best portion; representation means accepted
        // geometry within a cell's width (braid width, proximity/2) in
        // plan at the same elevation level, a balcony path above an
        // accepted road is distinct ground, not a duplicate. A wholly
        // represented candidate backs off; a partly represented one is
        // trimmed to its longest unrepresented run and stands only if
        // the remnant still qualifies on its own. Geometry against
        // polylines, not cell blobs: a braid twin hugs the winner
        // point for point, while a loop or variant beside a corridor
        // swings wide of it and keeps its own distinct shape.
        let Some(&(pt_idx, ps, pe, _)) = portions
            .iter()
            .max_by(|a, b| a.3.partial_cmp(&b.3).unwrap_or(std::cmp::Ordering::Equal))
        else {
            continue;
        };
        let probe = &sport_tracks[pt_idx].1[ps..pe];
        let own_lapped = |p: &GpsPoint| {
            let c = coverage.grid.cell_of(p.latitude, p.longitude);
            coverage
                .cell_passes
                .get(&c)
                .is_some_and(|m| m.iter().any(|(t, &cl)| cl >= 3 && node.tracks.contains(t)))
        };
        let mut mask = probe_mask(
            probe,
            &accepted_pts,
            &acc_tracks,
            &node.tracks,
            &own_lapped,
            same_traffic,
            &backoff_grid,
            cell_size,
        );
        // The mouth of a lapped feature blends stem and lap ground, so
        // its cells read single-pass while the revolutions start a
        // step away along the SAME pass: a masked point within one
        // cell's arc of the candidate's own lapped ground is the way
        // in and out of its revolutions, not represented corridor.
        // Arc reach, never plan reach, a separate stem candidate a
        // ring away gains nothing.
        if mask.iter().any(|&m| m) {
            let strict: Vec<bool> = probe.iter().map(own_lapped).collect();
            if strict.iter().any(|&s| s) {
                let mut cum2 = Vec::with_capacity(probe.len());
                let mut acc2 = 0.0;
                cum2.push(0.0);
                for w in probe.windows(2) {
                    acc2 += crate::geo_utils::haversine_distance(&w[0], &w[1]);
                    cum2.push(acc2);
                }
                let mut near_strict = vec![f64::INFINITY; probe.len()];
                let mut last = f64::NEG_INFINITY;
                for i in 0..probe.len() {
                    if strict[i] {
                        last = cum2[i];
                    }
                    near_strict[i] = cum2[i] - last;
                }
                let mut nxt = f64::INFINITY;
                for i in (0..probe.len()).rev() {
                    if strict[i] {
                        nxt = cum2[i];
                    }
                    near_strict[i] = near_strict[i].min(nxt - cum2[i]);
                }
                for i in 0..mask.len() {
                    if mask[i] && !strict[i] && near_strict[i] <= cell_size {
                        mask[i] = false;
                    }
                }
            }
        }
        let near = mask.iter().filter(|&&m| m).count();
        // The visit floor the portions being drawn cleared to exist, fixed
        // here: the redraw measures its own distances along another line,
        // and re-deriving from those would let the floor move with it.
        let (portions, approx_len, was_trimmed, creating_required) = if near == 0 {
            let required = required_for_portions(
                &portions,
                node.cells.len() as f64 * cell_size,
                opportunity(leaves, &node, coverage),
            );
            (
                portions,
                node.cells.len() as f64 * cell_size,
                false,
                required,
            )
        } else {
            let mut cum = Vec::with_capacity(probe.len());
            let mut acc = 0.0;
            cum.push(0.0);
            for w in probe.windows(2) {
                acc += crate::geo_utils::haversine_distance(&w[0], &w[1]);
                cum.push(acc);
            }
            let runs = unrepresented_runs(&mask, &cum, cell_size);
            let kept = runs
                .iter()
                .copied()
                .max_by(|&(s0, e0), &(s1, e1)| {
                    (cum[e0 - 1] - cum[s0])
                        .partial_cmp(&(cum[e1 - 1] - cum[s1]))
                        .unwrap_or(std::cmp::Ordering::Equal)
                })
                .filter(|&(s, e)| cum[e - 1] - cum[s] >= config.min_section_length);
            let Some((rs, re)) = kept else {
                let mid = probe[probe.len() / 2];
                records.push(BoundaryRecord {
                    latitude: mid.latitude,
                    longitude: mid.longitude,
                    section_ids: Vec::new(),
                    reason: BoundaryReason::Backoff {
                        represented: near as u32,
                        probed: mask.len() as u32,
                        score_metres: score,
                    },
                });
                orphaned.extend(node.cells.iter().copied());
                continue;
            };
            if re - rs == probe.len() {
                let required = required_for_portions(
                    &portions,
                    node.cells.len() as f64 * cell_size,
                    opportunity(leaves, &node, coverage),
                );
                (
                    portions,
                    node.cells.len() as f64 * cell_size,
                    false,
                    required,
                )
            } else {
                // One ring of dilation keeps the corridor's full lane
                // width: the probe is a single track's line, and
                // co-travellers one braid row over must not fall out of
                // the reduced core (that collapses their portions and
                // kills support for ground that was never represented).
                let kept_cells: CellSet = probe[rs..re]
                    .iter()
                    .flat_map(|p| {
                        let c = coverage.grid.cell_of(p.latitude, p.longitude);
                        (-1..=1i32)
                            .flat_map(move |dy| (-1..=1i32).map(move |dx| (c.0 + dy, c.1 + dx)))
                    })
                    .collect();
                let reduced = Supernode {
                    cells: node
                        .cells
                        .iter()
                        .copied()
                        .filter(|c| kept_cells.contains(c))
                        .collect(),
                    tracks: node.tracks.clone(),
                };
                let approx = reduced.cells.len() as f64 * cell_size;
                let trimmed = portions_for_memo(
                    leaves,
                    &reduced,
                    coverage,
                    sport_tracks,
                    config,
                    cell_size,
                    tun,
                );
                let required = required_for_portions(
                    &trimmed,
                    approx,
                    opportunity(leaves, &reduced, coverage),
                );
                if reduced.cells.is_empty()
                    || trimmed.is_empty()
                    || !has_support_at(&trimmed, required, config, &epochs, span_s)
                {
                    let mid = probe[probe.len() / 2];
                    records.push(BoundaryRecord {
                        latitude: mid.latitude,
                        longitude: mid.longitude,
                        section_ids: Vec::new(),
                        reason: BoundaryReason::Backoff {
                            represented: near as u32,
                            probed: mask.len() as u32,
                            score_metres: score,
                        },
                    });
                    orphaned.extend(node.cells.iter().copied());
                    continue;
                }
                let kept_m = cum[re - 1] - cum[rs];
                for cut in [(rs > 0).then_some(rs), (re < probe.len()).then_some(re - 1)]
                    .into_iter()
                    .flatten()
                {
                    records.push(BoundaryRecord {
                        latitude: probe[cut].latitude,
                        longitude: probe[cut].longitude,
                        section_ids: Vec::new(),
                        reason: BoundaryReason::Trim {
                            kept_metres: kept_m,
                            dropped_metres: acc - kept_m,
                        },
                    });
                }
                (trimmed, approx, true, required)
            }
        };

        lap!(0);
        let (ckey, rkey) = candidate_keys(
            &portions,
            &track_nums,
            sport,
            config,
            coverage.ref_lat,
            cell_size,
        );
        let rkey_digest = {
            use std::hash::{Hash, Hasher};
            let mut h = std::collections::hash_map::DefaultHasher::new();
            rkey.hash(&mut h);
            h.finish()
        };
        let processed = match leaves.consensus.get(&ckey).cloned() {
            Some(hit) => hit,
            None => {
                let mut scored = MedoidFresh::default();
                let medoid = MedoidCtx {
                    memo: &leaves.medoid,
                    nums: &num_of,
                };
                let fresh = consensus_leaf(
                    &portions,
                    sport,
                    sport_tracks,
                    &track_map,
                    config,
                    medoid,
                    &mut scored,
                );
                leaves.medoid.absorb(scored);
                leaves.consensus.insert(ckey, fresh.clone());
                fresh
            }
        }
        .map(|mut sec| {
            sec.id = format!("sec_{}_{}", sport.to_lowercase(), *section_idx);
            sec
        });
        if let Some(mut section) = processed {
            // The polyline must be a real trace, never a synthetic
            // average: replace the consensus geometry with a real
            // activity's actual portion. Consensus results stay as
            // metadata (confidence, spread, density). The app's
            // reference-activity model (set reference, trim/extend)
            // builds on exactly this guarantee.
            //
            // Rule 6 binds on the render: a section's line is ONE real
            // single pass. portions_for cuts laps and returns by cell
            // events, but a spin too tight to dwell between re-entries
            // slips through, a forward-and-reverse returns over its own
            // ground, and a junction where every visit mills has no
            // single traversal at all. The default render (longest
            // portion when trimmed, else the medoid: remnant portions
            // mix full coverers with corner clips, and the medoid's
            // average-minimum-distance has a subset bias, a short
            // central fragment is near every longer trace) stands when
            // it is a single pass; above the floor the cleanest
            // contributing pass is rendered instead, and a candidate
            // with no single pass backs off as a blob. Longest is the
            // stable pick under jackknife (median and closest-to-remnant
            // were probed and both jitter); visits still count everyone.
            let near = cell_size * 0.2;
            let gap = cell_size;
            // The point index over every portion is only built when an end
            // clip below is not already known for this candidate and pass.
            let mut fine_lazy: Option<PointIndex> = None;
            // Pass penalties and minority runs are pure functions of the
            // portion set, so an unchanged candidate replays them from the
            // memo instead of re-walking every pass on every fold. Values
            // sit per (activity, range) triple: a hit is independent of the
            // live portion order.
            lap!(1);
            let cached: Option<(Vec<f64>, Vec<f64>)> = leaves.render.get(&rkey).and_then(|hit| {
                let by_portion: HashMap<(&str, usize, usize), (f64, f64)> = hit
                    .iter()
                    .map(|&(ref id, ps, pe, p, r)| ((id.as_str(), ps, pe), (p, r)))
                    .collect();
                portions
                    .iter()
                    .map(|&(t, ps, pe, _)| by_portion.get(&(sport_tracks[t].0, ps, pe)).copied())
                    .collect::<Option<Vec<(f64, f64)>>>()
                    .map(|v| v.into_iter().unzip())
            });
            let (pens, runs): (Vec<f64>, Vec<f64>) = match cached {
                Some(hit) => {
                    leaves.supports.carry(&rkey);
                    hit
                }
                None => {
                    let leaf = render_leaf(
                        &portions,
                        sport_tracks,
                        &track_nums,
                        &leaves.pens,
                        &leaves.supports,
                        &routed_t,
                        coverage.ref_lat,
                        cell_size,
                    );
                    let out = leaf.rows.iter().map(|&(_, _, _, p, r)| (p, r)).unzip();
                    leaves.render.remove(&rkey);
                    keep_render(leaves, rkey, leaf, cell_size);
                    out
                }
            };
            lap!(5);
            let default_i = if was_trimmed {
                (0..portions.len()).max_by(|&a, &b| {
                    portions[a]
                        .3
                        .partial_cmp(&portions[b].3)
                        .unwrap_or(std::cmp::Ordering::Equal)
                })
            } else {
                let dkey = (
                    rkey_digest,
                    line_digest(&section.polyline, section.distance_meters),
                );
                if let Some(hit) = leaves.defaults.get(&dkey) {
                    *hit
                } else {
                    // The medoid activity's BEST pass, never its first: a
                    // lapped session opens with the warm-up entry, and the
                    // stability privilege must sit on the pass that
                    // represents the ground. Faithful then cleanest as in
                    // the displacement chain; the tie-break is nearness to
                    // the consensus, not length, a lap session's entry and
                    // exit passes carry approach ground and are always its
                    // longest.
                    let rep_amd: HashMap<usize, f64> = (0..portions.len())
                        .filter(|&i| {
                            sport_tracks[portions[i].0].0 == section.representative_activity_id
                        })
                        .map(|i| {
                            let (t, s, e, _) = portions[i];
                            (
                                i,
                                super::medoid::average_min_distance(
                                    &sport_tracks[t].1[s..e],
                                    &section.polyline,
                                ),
                            )
                        })
                        .collect();
                    // The final index tie-break keeps the ordering total, so the
                    // HashMap's iteration order never decides a tied pick.
                    let pick = rep_amd.keys().copied().min_by(|&a, &b| {
                        runs[a]
                            .partial_cmp(&runs[b])
                            .unwrap_or(std::cmp::Ordering::Equal)
                            .then(
                                pens[a]
                                    .partial_cmp(&pens[b])
                                    .unwrap_or(std::cmp::Ordering::Equal),
                            )
                            .then(
                                rep_amd[&a]
                                    .partial_cmp(&rep_amd[&b])
                                    .unwrap_or(std::cmp::Ordering::Equal),
                            )
                            .then(a.cmp(&b))
                    });
                    leaves.defaults.insert(dkey, pick);
                    pick
                }
            };
            // A section OCCUPIES its represented ground (the default,
            // longest-or-medoid portion) for the trim of later candidates,
            // independent of which cleaner strand it DISPLAYS. Filling the
            // trim grid from a shorter rendered strand instead lets a
            // neighbour re-expand into the freed ground and inherit its
            // milling: that is how a junction's noise migrated into an
            // innocent neighbour when the junction re-rendered short.
            lap!(6);
            let footprint: Vec<GpsPoint> = default_i
                .map(|di| {
                    let (t, s, e, _) = portions[di];
                    sport_tracks[t].1[s..e].to_vec()
                })
                .unwrap_or_else(|| section.polyline.clone());
            // The default render (longest/medoid) keeps its stability
            // privilege only while essentially clean AND on majority
            // ground. Otherwise the render falls to the best legal
            // pass: majority-faithful first, then cleanest, then
            // longest, a visibly folded or minority-walking default
            // must not be the section's public face. A candidate whose
            // every pass is over the fold floor backs off as a blob.
            lap!(7);
            let faithful = |i: usize| runs[i] < tun.minority_run_m;
            let legal = |i: usize| pens[i] <= tun.self_pass_max;
            // A faithful default under the clean bar keeps its
            // stability privilege. Otherwise the render falls to the
            // legal pass with the shortest sustained minority run,
            // cleanest then longest among ties: a variant-walking or
            // silent-ground-bridging line must not be the section's
            // public face when a truer one exists. A candidate with no
            // legal pass at all backs off as a blob.
            let chosen = match default_i {
                Some(d) if legal(d) && faithful(d) && pens[d] <= tun.self_pass_clean => Some(d),
                _ => (0..portions.len()).filter(|&i| legal(i)).min_by(|&a, &b| {
                    runs[a]
                        .partial_cmp(&runs[b])
                        .unwrap_or(std::cmp::Ordering::Equal)
                        .then(
                            pens[a]
                                .partial_cmp(&pens[b])
                                .unwrap_or(std::cmp::Ordering::Equal),
                        )
                        .then(
                            portions[b]
                                .3
                                .partial_cmp(&portions[a].3)
                                .unwrap_or(std::cmp::Ordering::Equal),
                        )
                }),
            };
            lap!(8);
            let Some(i) = chosen else {
                // No pass is a single traversal: the candidate backs off,
                // but its footprint still occupies the ground so a
                // neighbour cannot re-expand into a junction with no line.
                let ai = acc_tracks.len() as u32;
                acc_tracks.push(portions.iter().map(|p| p.0 as u32).collect());
                for p in footprint.iter().step_by(3) {
                    accepted_pts
                        .entry(backoff_grid.cell_of(p.latitude, p.longitude))
                        .or_default()
                        .push((*p, ai));
                }
                let best = pens.iter().copied().fold(1.0_f64, f64::min);
                let mid = section.polyline[section.polyline.len() / 2];
                records.push(BoundaryRecord {
                    latitude: mid.latitude,
                    longitude: mid.longitude,
                    section_ids: Vec::new(),
                    reason: BoundaryReason::NoSinglePass {
                        best_penalty: best,
                        portions: portions.len() as u32,
                    },
                });
                continue;
            };
            let (t_idx, s, e, dist) = portions[i];
            // Trim a minority end-branch off the DISPLAY: a stretch at
            // one end that most of the section's own traffic skips (a
            // wrong-way turn at a junction) reads thin at metre
            // resolution while the body stays busy. The drawn line is
            // still one real single pass, a sub-range of the same
            // trace, and the extent, counts, and occupied footprint
            // below keep the full portion, so nothing downstream shifts.
            let (cs, ce) = {
                let key = ClipKey {
                    render: rkey_digest,
                    track: track_nums[t_idx],
                    start: s,
                    end: e,
                    min_tracks: 0,
                };
                match leaves.end_clips.get(&key) {
                    Some(&hit) => hit,
                    None => {
                        let fine = fine_lazy.get_or_insert_with(|| {
                            portion_point_index(&portions, sport_tracks, coverage.ref_lat, 25.0)
                        });
                        let v = minority_end_clip(
                            &sport_tracks[t_idx].1[s..e],
                            fine,
                            coverage.ref_lat,
                            25.0,
                            25.0,
                        );
                        leaves.end_clips.insert(key, v);
                        v
                    }
                }
            };
            let (rs, re) = if cs > 0 || ce < e - s {
                let kept = &sport_tracks[t_idx].1[s + cs..s + ce];
                if crate::matching::calculate_route_distance(kept) >= config.min_section_length {
                    (s + cs, s + ce)
                } else {
                    (s, e)
                }
            } else {
                (s, e)
            };
            // A RE-QUEUED candidate's drawn ends must sit on supported
            // ground: its node was assembled from freed cells and
            // salvage pools, so its portions carry ring bleed past the
            // real usage change, a one-walker overshoot that survives
            // the clips above only because the node's boundary cell is
            // coarser than the change. First-pass candidates keep
            // their renders untouched: their extents came through the
            // boundary machinery, and their long-reviewed lines must
            // not drift with a display rule aimed at salvage bleed.
            let (rs, re) = if mark == usize::MAX {
                let seg = &sport_tracks[t_idx].1[rs..re];
                let (us, ue) = {
                    let key = ClipKey {
                        render: rkey_digest,
                        track: track_nums[t_idx],
                        start: rs,
                        end: re,
                        min_tracks: config.min_activities.max(1),
                    };
                    match leaves.end_clips.get(&key) {
                        Some(&hit) => hit,
                        None => {
                            let fine = fine_lazy.get_or_insert_with(|| {
                                portion_point_index(&portions, sport_tracks, coverage.ref_lat, 25.0)
                            });
                            let v = support_end_clip(
                                seg,
                                fine,
                                coverage.ref_lat,
                                25.0,
                                25.0,
                                config.min_activities,
                            );
                            leaves.end_clips.insert(key, v);
                            v
                        }
                    }
                };
                if (us, ue) != (0, seg.len())
                    && crate::matching::calculate_route_distance(&seg[us..ue])
                        < config.min_section_length
                {
                    // A salvaged candidate whose supported core falls
                    // under the length floor has no honest line: it
                    // backs off instead of rendering a stub.
                    let mid = seg[seg.len() / 2];
                    records.push(BoundaryRecord {
                        latitude: mid.latitude,
                        longitude: mid.longitude,
                        section_ids: Vec::new(),
                        reason: BoundaryReason::LowSupport {
                            floor: config.min_activities,
                            dropped_cells: node.cells.len() as u32,
                        },
                    });
                    orphaned.extend(node.cells.iter().copied());
                    continue;
                }
                (rs + us, rs + ue.min(seg.len()))
            } else {
                (rs, re)
            };
            // A pass that terminates by closing onto its own interior
            // renders the LOOP: lapped ground's honest face is the
            // revolution, and the stem it was reached by re-enters the
            // queue with the rest of the undrawn ground below. Only
            // LAPPED ground reads this way, the loop's cells must
            // carry a class-3 pass from somebody's revolutions
            // (class 2 is any out-and-back; a corridor travelled
            // there-and-home must not read as a circuit). A winding
            // corridor that merely coils back within a lane's width of
            // itself is single-passed everywhere and keeps its full
            // render.
            let lapped = |t: usize, ls: usize, le: usize| {
                let track = sport_tracks[t].1;
                let mut loop_cells: Vec<Cell> = track[ls..le]
                    .iter()
                    .map(|p| coverage.grid.cell_of(p.latitude, p.longitude))
                    .collect();
                loop_cells.dedup();
                loop_cells.sort_unstable();
                loop_cells.dedup();
                let multi = loop_cells
                    .iter()
                    .filter(|c| {
                        coverage
                            .cell_passes
                            .get(c)
                            .is_some_and(|m| m.values().any(|&cl| cl >= 3))
                    })
                    .count();
                2 * multi >= loop_cells.len()
            };
            // Mean nearest-neighbour distance from a loop's sampled
            // points to OTHER contributors' portion points: how well
            // this revolution agrees with everyone else's laps.
            // Distances beyond the fine index's reach read as far.
            let loop_agreement = |fine: &PointIndex, t: usize, ls: usize, le: usize| -> f64 {
                // Derived: the step is under the smallest cell (50 m) and far
                // is one and a half of it, past which a point has no neighbour.
                const STEP_M: f64 = 20.0;
                const FAR_M: f64 = 75.0;
                let m_lat = M_PER_DEG_LAT;
                let m_lng = M_PER_DEG_LNG_EQUATOR * coverage.ref_lat.to_radians().cos();
                let pts = &sport_tracks[t].1[ls..le];
                let mut tot = 0.0;
                let mut n = 0usize;
                let mut acc = 0.0;
                let mut last = -STEP_M;
                // A squared distance past this bound has a true distance
                // above best by far more than hypot's error, so hypot could
                // never win the strict compare and is skipped. Once best
                // squared nears the subnormal range the margin rounds away,
                // so there every candidate runs hypot as before.
                let prefilter_bound = |b: f64| {
                    if b < 1e-100 {
                        f64::INFINITY
                    } else {
                        b * b * (1.0 + 1e-9)
                    }
                };
                for (k, p) in pts.iter().enumerate() {
                    if k > 0 {
                        acc += crate::geo_utils::haversine_distance(&pts[k - 1], p);
                    }
                    if acc - last < STEP_M && k + 1 < pts.len() {
                        continue;
                    }
                    last = acc;
                    let c = (
                        (p.latitude * m_lat / 25.0).floor() as i32,
                        (p.longitude * m_lng / 25.0).floor() as i32,
                    );
                    let mut best = FAR_M;
                    let mut best2_hi = prefilter_bound(best);
                    for dy in -1..=1i32 {
                        for dx in -1..=1i32 {
                            if let Some(v) = fine.get(&(c.0 + dy, c.1 + dx)) {
                                for &(tt, la, ln) in v {
                                    if tt as usize == t {
                                        continue;
                                    }
                                    let ex = (p.latitude - la) * m_lat;
                                    let ey = (p.longitude - ln) * m_lng;
                                    if ex * ex + ey * ey > best2_hi {
                                        continue;
                                    }
                                    let d = f64::hypot(ex, ey);
                                    if d < best {
                                        best = d;
                                        best2_hi = prefilter_bound(best);
                                    }
                                }
                            }
                        }
                    }
                    tot += best;
                    n += 1;
                }
                if n == 0 {
                    f64::INFINITY
                } else {
                    tot / n as f64
                }
            };
            let clip_key = |t: usize, ls: usize, le: usize| ClipKey {
                render: rkey_digest,
                track: track_nums[t],
                start: ls,
                end: le,
                min_tracks: u32::MAX,
            };
            macro_rules! agreement {
                ($t:expr, $ls:expr, $le:expr) => {{
                    let key = clip_key($t, $ls, $le);
                    match leaves.agreements.get(&key) {
                        Some(&v) => v,
                        None => {
                            let fine = fine_lazy.get_or_insert_with(|| {
                                portion_point_index(&portions, sport_tracks, coverage.ref_lat, 25.0)
                            });
                            let v = loop_agreement(fine, $t, $ls, $le);
                            leaves.agreements.insert(key, v);
                            v
                        }
                    }
                }};
            }
            let (t_idx, rs, re) = {
                let track = sport_tracks[t_idx].1;
                // The extension bound only matters once a genuine
                // closure exists and the lapped gate holds, so it can
                // afford a partial arc: a trim at the mouth can leave
                // barely half a small ring, and completing the
                // revolution retraces the candidate's own lapped
                // ground.
                match closing_loop_range(track, rs, re, near, gap, 4.0 * cell_size) {
                    Some((ls, le))
                        if crate::matching::calculate_route_distance(&track[ls..le])
                            >= config.min_section_length
                            && lapped(t_idx, ls, le) =>
                    {
                        // The chosen pass's revolution keeps its
                        // privilege while it agrees with the other
                        // laps at metre resolution. An outlier lap -
                        // one that weaves off the circuit in bursts
                        // too short for the sustained-minority bar -
                        // is displaced by the legal pass whose
                        // revolution agrees best.
                        let mut pick = (t_idx, rs, re, ls, le, agreement!(t_idx, ls, le));
                        if pick.5 > 25.0 {
                            let mut legal_loops = Vec::new();
                            for (j, &(tj, sj, ej, _)) in portions.iter().enumerate() {
                                if j == i || !legal(j) {
                                    continue;
                                }
                                let Some((ls2, le2)) = closing_loop_range(
                                    sport_tracks[tj].1,
                                    sj,
                                    ej,
                                    near,
                                    gap,
                                    4.0 * cell_size,
                                ) else {
                                    continue;
                                };
                                if crate::matching::calculate_route_distance(
                                    &sport_tracks[tj].1[ls2..le2],
                                ) < config.min_section_length
                                    || !lapped(tj, ls2, le2)
                                {
                                    continue;
                                }
                                legal_loops.push((tj, sj, ej, ls2, le2));
                            }
                            // Each agreement is independent of the pick, so the
                            // memo misses score in parallel and the pick still
                            // runs in portion order.
                            let misses: Vec<(usize, usize, usize)> = legal_loops
                                .iter()
                                .map(|&(tj, _, _, ls2, le2)| (tj, ls2, le2))
                                .filter(|&(tj, ls2, le2)| {
                                    !leaves.agreements.contains_key(&clip_key(tj, ls2, le2))
                                })
                                .collect();
                            if !misses.is_empty() {
                                let fine = fine_lazy.get_or_insert_with(|| {
                                    portion_point_index(
                                        &portions,
                                        sport_tracks,
                                        coverage.ref_lat,
                                        25.0,
                                    )
                                });
                                let fine = &*fine;
                                #[cfg(feature = "parallel")]
                                let scores: Vec<f64> = {
                                    use rayon::prelude::*;
                                    misses
                                        .par_iter()
                                        .map(|&(tj, ls2, le2)| loop_agreement(fine, tj, ls2, le2))
                                        .collect()
                                };
                                #[cfg(not(feature = "parallel"))]
                                let scores: Vec<f64> = misses
                                    .iter()
                                    .map(|&(tj, ls2, le2)| loop_agreement(fine, tj, ls2, le2))
                                    .collect();
                                for (&(tj, ls2, le2), v) in misses.iter().zip(scores) {
                                    leaves.agreements.insert(clip_key(tj, ls2, le2), v);
                                }
                            }
                            for (tj, sj, ej, ls2, le2) in legal_loops {
                                let sc = agreement!(tj, ls2, le2);
                                if sc + 1e-9 < pick.5 {
                                    pick = (tj, sj, ej, ls2, le2, sc);
                                }
                            }
                        }
                        let (tw, fs, fe, ls, le, _) = pick;
                        let wtrack = sport_tracks[tw].1;
                        let kept_m = crate::matching::calculate_route_distance(&wtrack[ls..le]);
                        let full_m = crate::matching::calculate_route_distance(&wtrack[fs..fe]);
                        for cut in [(ls > fs).then_some(ls), (le < fe).then_some(le - 1)]
                            .into_iter()
                            .flatten()
                        {
                            records.push(BoundaryRecord {
                                latitude: wtrack[cut].latitude,
                                longitude: wtrack[cut].longitude,
                                section_ids: Vec::new(),
                                reason: BoundaryReason::Trim {
                                    kept_metres: kept_m,
                                    dropped_metres: (full_m - kept_m).max(0.0),
                                },
                            });
                        }
                        (tw, ls, le)
                    }
                    _ => (t_idx, rs, re),
                }
            };
            // When even the chosen pass folds (no clean pass exists in
            // the whole candidate), the DISPLAY keeps its longest
            // fold-free stretch rather than drawing the knot: interval
            // reps over a corridor render as the corridor, not the
            // reps. Judged on the final clipped line's OWN score, the
            // clips above change the denominator, and a long portion
            // under the clean bar can hide a knot that dominates its
            // clipped sub-range. Display-only, like the clips above:
            // the extent, counts, and occupied footprint keep the full
            // portion, and the undrawn ground re-enters the queue on
            // its own merits below.
            let (rs, re) = {
                let seg = &sport_tracks[t_idx].1[rs..re];
                let seg_pen =
                    self_pass_penalty(seg, near, gap).max(out_and_back_penalty(seg, near, gap));
                if seg_pen <= tun.self_pass_clean {
                    (rs, re)
                } else {
                    let (fs, fe) = longest_clean_range(seg, near, gap);
                    let kept_m = crate::matching::calculate_route_distance(&seg[fs..fe]);
                    if (fs, fe) != (0, seg.len()) && kept_m >= config.min_section_length {
                        let full_m = crate::matching::calculate_route_distance(seg);
                        for cut in [(fs > 0).then_some(fs), (fe < seg.len()).then_some(fe - 1)]
                            .into_iter()
                            .flatten()
                        {
                            records.push(BoundaryRecord {
                                latitude: seg[cut].latitude,
                                longitude: seg[cut].longitude,
                                section_ids: Vec::new(),
                                reason: BoundaryReason::Trim {
                                    kept_metres: kept_m,
                                    dropped_metres: full_m - kept_m,
                                },
                            });
                        }
                        (rs + fs, rs + fe)
                    } else {
                        (rs, re)
                    }
                }
            };
            // The line is drawn only over the stretch the support floor
            // of contributors runs end to end. A pass longer than anyone
            // else's ride would show ground only its own outing covers
            // whole, so it is cut to that stretch, and the ground beyond
            // goes back into the queue below to be drawn from its own
            // riders. Unlike the clips above this is not display only:
            // the population is recounted on the cut line.
            let (t_idx, rs, re) = {
                let corpus = opportunity(leaves, &node, coverage);
                // Occasions are counted by day, and a date can reach an
                // activity after its track did.
                let days = {
                    use std::hash::{Hash, Hasher};
                    let mut h = std::collections::hash_map::DefaultHasher::new();
                    for &(t, ..) in &portions {
                        epochs[t].map(|e| e.div_euclid(86_400)).hash(&mut h);
                    }
                    h.finish()
                };
                let mut reach: Option<ContributorReach> = None;
                let mut stretch = |leaves: &mut LeafMemos, t: usize, s: usize, e: usize| {
                    let key = FloorKey {
                        render: rkey_digest,
                        days,
                        track: track_nums[t],
                        start: s,
                        end: e,
                        corpus,
                        min_activities: config.min_activities,
                        min_len_bits: config.min_section_length.to_bits(),
                    };
                    if let Some(&hit) = leaves.floor_stretches.get(&key) {
                        return hit;
                    }
                    let found = reach
                        .get_or_insert_with(|| {
                            ContributorReach::new(&portions, sport_tracks, coverage.ref_lat)
                        })
                        .floor_stretch(&sport_tracks[t].1[s..e], &epochs, corpus, config);
                    leaves.floor_stretches.insert(key, found);
                    found
                };
                // A picked pass the floor does not run (a short strand off
                // the shared line) hands the line to the next clean pass in
                // the pick's own order that the floor does run, so the
                // ground its riders share is drawn rather than orphaned
                // with the strand. After the clean passes, every other pass
                // offers its longest fold-free stretch, longest first, as a
                // folded pick's display does above: riders whose every pass
                // laps or doubles back still share a single traversal.
                let found = match stretch(leaves, t_idx, rs, re) {
                    Ok((a, b)) => Ok((t_idx, rs + a, rs + b + 1)),
                    Err(most) => {
                        let clean = |j: usize| legal(j) && pens[j] <= tun.self_pass_clean;
                        let mut order: Vec<usize> =
                            (0..portions.len()).filter(|&j| clean(j)).collect();
                        order.sort_by(|&a, &b| {
                            runs[a]
                                .partial_cmp(&runs[b])
                                .unwrap_or(std::cmp::Ordering::Equal)
                                .then(
                                    pens[a]
                                        .partial_cmp(&pens[b])
                                        .unwrap_or(std::cmp::Ordering::Equal),
                                )
                                .then(
                                    portions[b]
                                        .3
                                        .partial_cmp(&portions[a].3)
                                        .unwrap_or(std::cmp::Ordering::Equal),
                                )
                                .then(a.cmp(&b))
                        });
                        let mut folded: Vec<(usize, usize, usize, f64)> = (0..portions.len())
                            .filter(|&j| !clean(j))
                            .filter_map(|j| {
                                let (tj, sj, ej, _) = portions[j];
                                let (cs, ce) =
                                    longest_clean_range(&sport_tracks[tj].1[sj..ej], near, gap);
                                let m = crate::matching::calculate_route_distance(
                                    &sport_tracks[tj].1[sj + cs..sj + ce],
                                );
                                (m >= config.min_section_length).then_some((j, sj + cs, sj + ce, m))
                            })
                            .collect();
                        folded.sort_by(|a, b| {
                            b.3.partial_cmp(&a.3)
                                .unwrap_or(std::cmp::Ordering::Equal)
                                .then(a.0.cmp(&b.0))
                        });
                        order
                            .into_iter()
                            .map(|j| (portions[j].0, portions[j].1, portions[j].2))
                            .chain(
                                folded
                                    .into_iter()
                                    .map(|(j, fs, fe, _)| (portions[j].0, fs, fe)),
                            )
                            .find_map(|(tj, sj, ej)| {
                                let (a, b) = stretch(leaves, tj, sj, ej).ok()?;
                                Some((tj, sj + a, sj + b + 1))
                            })
                            .ok_or(most)
                    }
                };
                let pass = &sport_tracks[t_idx].1[rs..re];
                match found {
                    Ok((tf, fs, fe)) => {
                        if (tf, fs, fe) != (t_idx, rs, re) {
                            let line = &sport_tracks[tf].1;
                            let kept_m = crate::matching::calculate_route_distance(&line[fs..fe]);
                            let full_m = crate::matching::calculate_route_distance(pass);
                            let cuts = if tf == t_idx {
                                [(fs > rs).then_some(fs), (fe < re).then_some(fe - 1)]
                            } else {
                                [Some(fs), Some(fe - 1)]
                            };
                            for cut in cuts.into_iter().flatten() {
                                records.push(BoundaryRecord {
                                    latitude: line[cut].latitude,
                                    longitude: line[cut].longitude,
                                    section_ids: Vec::new(),
                                    reason: BoundaryReason::Trim {
                                        kept_metres: kept_m,
                                        dropped_metres: (full_m - kept_m).max(0.0),
                                    },
                                });
                            }
                        }
                        (tf, fs, fe)
                    }
                    Err((kept, floor)) => {
                        let mid = pass[pass.len() / 2];
                        records.push(BoundaryRecord {
                            latitude: mid.latitude,
                            longitude: mid.longitude,
                            section_ids: Vec::new(),
                            reason: BoundaryReason::DrawnPopulation {
                                kept,
                                floor,
                                representative: sport_tracks[t_idx].0.to_string(),
                                range: (rs as u32, re as u32),
                            },
                        });
                        orphaned.extend(node.cells.iter().copied());
                        continue;
                    }
                }
            };
            // A line drawn over both legs of an out-and-back is drawn over
            // one: the return leg re-covers the outbound within the ground
            // tolerance, so it is a pass of the same section of its own and
            // the population counts it as one. The leg's own length must
            // still clear the section floor.
            //
            // A pass whose leg is under the floor hands the line to the next
            // pass of the node whose own leg, or whole length, clears it: the
            // ground its other riders share is drawn rather than orphaned
            // with the one folded pass.
            let (t_idx, rs, re, leg) = {
                let mut chosen = (t_idx, rs, re);
                let mut leg = one_leg_of_pass(sport_tracks[t_idx].1, (rs, re), config);
                if leg == PassLeg::UnderFloor {
                    for (j, &(tj, sj, ej, _)) in portions.iter().enumerate() {
                        if !legal(j) {
                            continue;
                        }
                        let other = one_leg_of_pass(sport_tracks[tj].1, (sj, ej), config);
                        if other != PassLeg::UnderFloor {
                            chosen = (tj, sj, ej);
                            leg = other;
                            break;
                        }
                    }
                }
                (chosen.0, chosen.1, chosen.2, leg)
            };
            let (t_idx, rs, re) = {
                let track = sport_tracks[t_idx].1;
                match leg {
                    PassLeg::UnderFloor => {
                        let mid = track[rs..re][(re - rs) / 2];
                        records.push(BoundaryRecord {
                            latitude: mid.latitude,
                            longitude: mid.longitude,
                            section_ids: Vec::new(),
                            reason: BoundaryReason::DrawnPopulation {
                                kept: 0,
                                floor: config.min_activities,
                                representative: sport_tracks[t_idx].0.to_string(),
                                range: (rs as u32, re as u32),
                            },
                        });
                        orphaned.extend(node.cells.iter().copied());
                        continue;
                    }
                    PassLeg::Leg(ls, le) => {
                        let seg = &track[rs..re];
                        let kept_m = crate::matching::calculate_route_distance(&track[ls..le]);
                        let full_m = crate::matching::calculate_route_distance(seg);
                        for cut in [(ls > rs).then_some(ls), (le < re).then_some(le - 1)]
                            .into_iter()
                            .flatten()
                        {
                            records.push(BoundaryRecord {
                                latitude: track[cut].latitude,
                                longitude: track[cut].longitude,
                                section_ids: Vec::new(),
                                reason: BoundaryReason::Trim {
                                    kept_metres: kept_m,
                                    dropped_metres: full_m - kept_m,
                                },
                            });
                        }
                        (t_idx, ls, le)
                    }
                    PassLeg::Whole => (t_idx, rs, re),
                }
            };
            // Backoff binds on the RENDER, not only on the probe: the
            // probe walked one portion, but the trim's reduced node and
            // the faithfulness/fold displacement can hand the render to
            // a DIFFERENT pass, one that sweeps the ring straight back
            // over accepted ground. A line adding less than a section's
            // worth of unrepresented travel is a duplicate of what is
            // already drawn, whatever its probe said.
            let render = &sport_tracks[t_idx].1[rs..re];
            let own_lapped = |p: &GpsPoint| {
                let c = coverage.grid.cell_of(p.latitude, p.longitude);
                coverage
                    .cell_passes
                    .get(&c)
                    .is_some_and(|m| m.iter().any(|(t, &cl)| cl >= 3 && node.tracks.contains(t)))
            };
            let render_mask = probe_mask(
                render,
                &accepted_pts,
                &acc_tracks,
                &node.tracks,
                &own_lapped,
                same_traffic,
                &backoff_grid,
                cell_size,
            );
            let render_m: f64 = render
                .windows(2)
                .map(|w| crate::geo_utils::haversine_distance(&w[0], &w[1]))
                .sum();
            let fresh_m: f64 = render
                .windows(2)
                .enumerate()
                .filter(|(k, _)| !render_mask[*k] && !render_mask[k + 1])
                .map(|(_, w)| crate::geo_utils::haversine_distance(&w[0], &w[1]))
                .sum();
            if render_is_duplicate(
                render_mask.iter().any(|&m| m),
                fresh_m,
                render_m,
                config.min_section_length,
            ) {
                let mid = render[render.len() / 2];
                records.push(BoundaryRecord {
                    latitude: mid.latitude,
                    longitude: mid.longitude,
                    section_ids: Vec::new(),
                    reason: BoundaryReason::Backoff {
                        represented: render_mask.iter().filter(|&&m| m).count() as u32,
                        probed: render_mask.len() as u32,
                        score_metres: score,
                    },
                });
                orphaned.extend(node.cells.iter().copied());
                continue;
            }
            section.polyline = sport_tracks[t_idx].1[rs..re].to_vec();
            section.distance_meters = if (t_idx, rs, re) == (portions[i].0, s, e) {
                dist
            } else {
                crate::matching::calculate_route_distance(&section.polyline)
            };
            section.representative_activity_id = sport_tracks[t_idx].0.to_string();
            section.representative_range = Some((rs as u32, re as u32));
            // Counts and junctions follow the line drawn HERE. The
            // medoid line they were first computed against is a
            // selection artefact: a pass-weighted medoid shifts with
            // new laps, and the count must not move when the visible
            // line does not.
            //
            // `reconcile_seam_overruns` shortens this line again much
            // later and does NOT recount, deliberately and like the
            // clips above: the extent, counts and occupied footprint
            // keep the full portion, because the traffic on the ground
            // did not change when the display did. A contributor whose
            // coverage sat entirely in the clipped tail still counts,
            // and the floors are applied above the seam pass against
            // the line drawn here. So this is where the population is
            // decided, and nothing below re-decides it.
            lap!(2);
            let drawn_portions = drawn_population(
                &section.polyline,
                (track_nums[t_idx], rs, re),
                &track_map,
                &bounds_of,
                config,
                cell_size,
                leaves,
            );
            lap!(3);
            if !drawn_portions.is_empty() {
                section.visit_count = drawn_portions.len() as u32;
                // One population: a cluster contributor with no qualifying
                // pass over the drawn line is not a member of what the
                // section shows, and a non-contributor whose pass does
                // qualify is.
                let mut ids: Vec<String> = drawn_portions
                    .iter()
                    .map(|p| p.activity_id.clone())
                    .collect::<HashSet<_>>()
                    .into_iter()
                    .collect();
                ids.sort();
                section.activity_ids = ids;
                section.activity_portions = drawn_portions;
            } else {
                let mid = section.polyline[section.polyline.len() / 2];
                records.push(BoundaryRecord {
                    latitude: mid.latitude,
                    longitude: mid.longitude,
                    section_ids: Vec::new(),
                    reason: BoundaryReason::DrawnEmpty {
                        contributors: section.activity_ids.len() as u32,
                    },
                });
                // Nothing traverses the line that would be drawn, so
                // there is nothing to show. Keeping the pre-redraw
                // portions would ship a section whose members ran a
                // consensus average no one of them covers.
                orphaned.extend(node.cells.iter().copied());
                continue;
            }
            // The floor the candidate cleared was measured on the
            // pre-redraw evidence. The redraw swaps the consensus
            // geometry for one real pass and rebuilds the population
            // under a different admission rule, so the survivors can
            // sit under the floor that created the section. Hold them
            // to that floor, in the days it counted, before the section
            // claims its ground, or a section nobody will see still
            // pushes its neighbours off.
            if let Some(record) = under_creating_floor(
                &section,
                creating_required,
                &track_index,
                config,
                &epochs,
                span_s,
            ) {
                records.push(record);
                orphaned.extend(node.cells.iter().copied());
                continue;
            }
            info!(
                "[Unified]   node cell0={:?} cells={} approx_len={:.0} portions={} → {} len={:.0} visits={}",
                node.cells[0],
                node.cells.len(),
                approx_len,
                portions.len(),
                section.id,
                section.distance_meters,
                section.visit_count,
            );
            *section_idx += 1;
            // The candidate stands: every record that shaped it, in this
            // pass or while it qualified, names it. A record pushed this
            // pass by a candidate that backed off never reaches here.
            for r in shaped
                .iter()
                .copied()
                .chain(iteration_first_record..records.len())
            {
                records[r].section_ids.push(section.id.clone());
            }
            // Occupy the ground of the line the section actually SHOWS,
            // not the default portion's. The default can run wide of
            // the render (a trimmed candidate's longest pass walks
            // every ring-captured excursion, and rules B and D displace
            // unfaithful or folded defaults), and ground occupied by a
            // line nobody sees pinches real neighbours into backing off
            // with nothing drawn in their place. The old default-line
            // occupation guarded a junction re-rendering short and
            // bleeding its milling into a re-expanding neighbour; the
            // faithfulness and fold guards on every render now police
            // that directly.
            // A section's population is its CONTRIBUTORS, not its node's
            // cell union: a walking loop whose cells graze the oval must
            // not claim to carry the runners lapping inside it.
            let ai = acc_tracks.len() as u32;
            acc_tracks.push(portions.iter().map(|p| p.0 as u32).collect());
            for p in section.polyline.iter().step_by(3) {
                accepted_pts
                    .entry(backoff_grid.cell_of(p.latitude, p.longitude))
                    .or_default()
                    .push((*p, ai));
            }
            // Rule 6 draws ONE real pass, so a corridor no one crosses
            // end to end can never be drawn by a single section, and
            // this node may own far more ground than its line reaches
            // (a displaced default, or a valley whose longest pass
            // spans a third of it). That ground re-enters the queue on
            // its own merits: same floors, backoff against everything
            // accepted. Cells beside the drawn line, or whose centre lies
            // within a cell of accepted geometry sharing their traffic,
            // are dropped rather than re-queued (they would only back
            // off), so every re-queue shrinks and the loop terminates.
            let beside = cells_beside_line(&section.polyline, &coverage.grid);
            ring_held.extend(node.cells.iter().copied().filter(|c| beside.contains(c)));
            let free = leftover_cells(
                &node.cells,
                &section.polyline,
                &coverage.grid,
                &coverage.cell_tracks,
                &AcceptedGround {
                    points: &accepted_pts,
                    tracks: &acc_tracks,
                    grid: &backoff_grid,
                    same_traffic,
                    cell_size,
                },
            );
            if (free.len() as f64) * cell_size >= config.min_section_length {
                // The freed ground is re-partitioned the same way all
                // ground is, same-traffic supernodes, never by bare
                // adjacency: a corner gluing a 3-track street to a
                // 5-track street would otherwise pool their traffic
                // into one node and borrow a longer piece's softer
                // floor.
                for remainder in partition_supernodes(&free, coverage, same_traffic) {
                    if (remainder.cells.len() as f64) * cell_size < config.min_section_length {
                        orphaned.extend(remainder.cells.iter().copied());
                        continue;
                    }
                    let rem_portions = portions_for_memo(
                        leaves,
                        &remainder,
                        coverage,
                        sport_tracks,
                        config,
                        cell_size,
                        tun,
                    );
                    let rem_cells = remainder.cells.clone();
                    let first_record = records.len();
                    let Some((rem_node, rem_portions, rem_score)) = qualify_candidate(
                        leaves,
                        remainder,
                        rem_portions,
                        coverage,
                        sport_tracks,
                        config,
                        cell_size,
                        tun,
                        &epochs,
                        span_s,
                        records,
                    ) else {
                        orphaned.extend(rem_cells);
                        continue;
                    };
                    // Each cell's distance is computed once, not on every
                    // comparison it takes part in.
                    let (seam_lat, seam_lng) = rem_node
                        .cells
                        .iter()
                        .map(|&c| {
                            let (la, ln) = coverage.grid.centre_of(c);
                            let p = GpsPoint {
                                latitude: la,
                                longitude: ln,
                                elevation: None,
                            };
                            let d = section
                                .polyline
                                .iter()
                                .step_by(5)
                                .map(|q| crate::geo_utils::haversine_distance(&p, q))
                                .fold(f64::INFINITY, f64::min);
                            (d, (la, ln))
                        })
                        .min_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal))
                        .map(|(_, centre)| centre)
                        .unwrap_or((section.polyline[0].latitude, section.polyline[0].longitude));
                    // The seam's far side is the remainder's section, if it
                    // is emitted: the record rides with it to be named then.
                    let mut shaped: Vec<usize> = (first_record..records.len()).collect();
                    shaped.push(records.len());
                    records.push(BoundaryRecord {
                        latitude: seam_lat,
                        longitude: seam_lng,
                        section_ids: vec![section.id.clone()],
                        reason: BoundaryReason::PassEnd {
                            requeued_cells: rem_node.cells.len() as u32,
                        },
                    });
                    queue.push_back((usize::MAX, rem_node, rem_portions, rem_score, shaped));
                }
            }
            emitted_cells.push(node.cells.iter().copied().collect());
            creating_floors.push(creating_required);
            emitted_opportunity.push(opportunity(leaves, &node, coverage));
            sections.push(section);
            emitted_portions.push(portions);
        }
    }

    let accepted = AcceptedGround {
        points: &accepted_pts,
        tracks: &acc_tracks,
        grid: &backoff_grid,
        same_traffic,
        cell_size,
    };
    let drawn_lines: Vec<RunReach> = sections
        .iter()
        .map(|s| RunReach::new(&s.polyline, coverage.ref_lat, GROUND_TOL_M))
        .collect();
    let mut named: HashSet<(usize, usize, usize)> = HashSet::new();
    for (i, section) in sections.iter().enumerate() {
        let node = EmittedNode {
            line_m: section.distance_meters,
            portions: &emitted_portions[i],
            cells: &emitted_cells[i],
            tracks: &acc_tracks[i],
            opportunity: emitted_opportunity[i],
        };
        let Some(drop) = undrawn_long_pass(
            &node,
            &accepted,
            &coverage.grid,
            sport_tracks,
            config,
            &epochs,
            span_s,
        )
        .or_else(|| {
            stranded_stretch(
                &node,
                &drawn_lines,
                &coverage.grid,
                sport_tracks,
                coverage.ref_lat,
                config,
                &epochs,
                span_s,
            )
        }) else {
            continue;
        };
        if !named.insert((drop.pass.0, drop.pass.1, drop.pass.2)) {
            continue;
        }
        records.push(BoundaryRecord {
            latitude: drop.at.latitude,
            longitude: drop.at.longitude,
            section_ids: Vec::new(),
            reason: BoundaryReason::DrawnPopulation {
                kept: drop.kept,
                floor: drop.floor,
                representative: sport_tracks[drop.pass.0].0.to_string(),
                range: (
                    u32::try_from(drop.pass.1).unwrap_or(u32::MAX),
                    u32::try_from(drop.pass.2).unwrap_or(u32::MAX),
                ),
            },
        });
    }

    phase!("select", t_portions);
    phase!("backoff", t_backoff);
    #[cfg(feature = "profile")]
    {
        for (i, name) in [
            "b_probe",
            "b_consensus",
            "b_render",
            "b_drawn",
            "b_tail",
            "b_render_hit",
            "b_default",
            "b_footprint",
            "b_faithful",
        ]
        .iter()
        .enumerate()
        {
            eprintln!("PROFILE {name} {}", lap_acc[i]);
        }
    }
    let t_chains = web_time::Instant::now();
    let realigned = unify_chain_references(
        &mut sections,
        &emitted_portions,
        sport_tracks,
        cell_size,
        divergence,
        tun,
        leaves,
    );
    // The alignment re-cut these lines after their members were counted, so
    // the population is decided again on the line now shown: members, rows
    // and visits belong to the line the athlete sees. A line nothing runs
    // keeps the one it was counted on.
    let mut dropped: Vec<usize> = Vec::new();
    for r in realigned {
        let s = &mut sections[r.section];
        let (rs, re) = s
            .representative_range
            .map_or((0, 0), |(a, b)| (a as usize, b as usize));
        let portions = drawn_population(
            &s.polyline,
            (track_nums[r.render_track], rs, re),
            &track_map,
            &bounds_of,
            config,
            cell_size,
            leaves,
        );
        if portions.is_empty() {
            s.polyline = r.polyline;
            s.distance_meters = r.distance_meters;
            s.representative_activity_id = r.representative_activity_id;
            s.representative_range = r.representative_range;
            continue;
        }
        let mut ids: Vec<String> = portions
            .iter()
            .map(|p| p.activity_id.clone())
            .collect::<HashSet<_>>()
            .into_iter()
            .collect();
        ids.sort();
        s.visit_count = portions.len() as u32;
        s.activity_ids = ids;
        s.activity_portions = portions;
        // The recount can leave fewer members than the floor the section
        // was created under, as the draw step's does. Its cells cannot
        // rejoin the orphan pool this late, so the record is the trace and
        // the line is not emitted.
        if let Some(record) = under_creating_floor(
            s,
            creating_floors[r.section],
            &track_index,
            config,
            &epochs,
            span_s,
        ) {
            records.push(record);
            dropped.push(r.section);
        }
    }
    if !dropped.is_empty() {
        let gone: HashSet<String> = dropped.iter().map(|&i| sections[i].id.clone()).collect();
        for r in &mut records[cluster_first_record..] {
            r.section_ids.retain(|id| !gone.contains(id));
        }
        let mut at = 0;
        sections.retain(|_| {
            at += 1;
            !dropped.contains(&(at - 1))
        });
        at = 0;
        emitted_cells.retain(|_| {
            at += 1;
            !dropped.contains(&(at - 1))
        });
    }
    phase!("unify", t_chains);
    let t_seam = web_time::Instant::now();
    reconcile_seam_overruns(
        &mut sections,
        coverage.ref_lat,
        config.min_section_length,
        records,
    );
    name_cut_sides(&sections, &emitted_cells, &cut_sides, records);
    for r in &mut records[cluster_first_record..] {
        r.section_ids.sort();
        r.section_ids.dedup();
    }
    phase!("seam", t_seam);
    phase!("chains", t_chains);
    let t_enrich = web_time::Instant::now();

    // Profile and shape off each section's own emitted slice, after every
    // reslice has settled; never averaged across tracks. The lift flag is
    // the verdict the grid reached on that slice's own pass, timed and
    // confirmed across tracks, never a second untimed reading of the line.
    let track_at: HashMap<&str, usize> = sport_tracks
        .iter()
        .enumerate()
        .map(|(i, (id, _))| (*id, i))
        .collect();
    for s in sections.iter_mut() {
        let is_lift = match (
            s.representative_range,
            track_at.get(s.representative_activity_id.as_str()),
        ) {
            (Some(range), Some(&t)) => on_lift_ground(range, &coverage.keep[t]),
            _ => false,
        };
        enrich_section(s, is_lift);
    }
    phase!("enrich", t_enrich);

    // Direction is measured here, against the line as finally drawn and with
    // every member's track at hand. The chain and seam passes re-slice lines
    // without recutting their portions, and the cached fold reuses these
    // sections where it holds no tracks to measure them again.
    let track_map: HashMap<&str, (&[GpsPoint], &[f64])> = sport_tracks
        .iter()
        .map(|&(id, pts)| (id, (pts, &[][..])))
        .collect();
    reorient_portion_flags(&mut sections, &track_map, config, &mut leaves.passes);
    orient_to_majority(&mut sections);

    sections
}

/// Whether the half-open `range` of a track is lift ground: at least
/// [`LIFT_SHARE`](super::interestingness::LIFT_SHARE) of its points fall
/// outside `keep`, the track's inclusive ranges left once confirmed lift
/// spans are removed.
fn on_lift_ground((start, end): (u32, u32), keep: &[(usize, usize)]) -> bool {
    let (start, end) = (start as usize, end as usize);
    if end <= start {
        return false;
    }
    let kept: usize = keep
        .iter()
        .map(|&(s, e)| (e + 1).min(end).saturating_sub(s.max(start)))
        .sum();
    let lifted = (end - start).saturating_sub(kept);
    lifted as f64 >= super::interestingness::LIFT_SHARE * (end - start) as f64
}

/// Name, on each cut [`explain_boundaries`] recorded, the emitted sections
/// on its two sides: those selected on a cell of the join. A side whose
/// candidate was dropped names nothing, so a cut between two dropped
/// candidates names no section. `cut_sides` holds each record's index
/// with its join's cells, `emitted_cells` each section's selection cells.
fn name_cut_sides(
    sections: &[FrequentSection],
    emitted_cells: &[CellSet],
    cut_sides: &[(usize, Vec<Cell>)],
    records: &mut [BoundaryRecord],
) {
    for (r, cells) in cut_sides {
        let ids = &mut records[*r].section_ids;
        for (section, own) in sections.iter().zip(emitted_cells) {
            if cells.iter().any(|c| own.contains(c)) {
                ids.push(section.id.clone());
            }
        }
    }
}

/// Chain neighbours must MEET, not double-draw: when one line's end
/// runs sustained alongside another accepted line, two renderings of
/// the same trail from different real activities, a GPS-drift lane
/// apart, the quieter line's overrunning end clips back to the meet
/// point and the busier line keeps the shared stretch. Ends only,
/// display only, and only within the drift scale: genuinely parallel
/// streets sit wider than [`SEAM_TOL_M`] and are never touched.
///
/// Derived: the tolerance is half the smallest cell (50 m), a lane of
/// consumer GPS drift. The run is a little over two tolerances, so a single
/// crossing never reads as running alongside.
const SEAM_TOL_M: f64 = 25.0;
/// Derived: a little over two [`SEAM_TOL_M`], as above.
const SEAM_RUN_M: f64 = 60.0;

fn reconcile_seam_overruns(
    sections: &mut [FrequentSection],
    ref_lat: f64,
    min_len: f64,
    records: &mut Vec<BoundaryRecord>,
) {
    if sections.len() < 2 {
        return;
    }
    let m_lat = M_PER_DEG_LAT;
    let m_lng = M_PER_DEG_LNG_EQUATOR * ref_lat.to_radians().cos();
    let key = |p: &GpsPoint| {
        (
            (p.latitude * m_lat / SEAM_TOL_M).floor() as i32,
            (p.longitude * m_lng / SEAM_TOL_M).floor() as i32,
        )
    };
    // Rank: the busier line owns shared ground; ties to the longer,
    // then the earlier id, so the outcome is deterministic.
    let rank = |s: &FrequentSection| (s.visit_count, s.distance_meters.round() as i64);
    let ranks: Vec<(u32, i64)> = sections.iter().map(rank).collect();
    // One grid of every line's points, tagged by line and point index. A
    // clip earlier in the pass shrinks that line's kept range, so a later
    // line sees exactly the points the clipped line still has.
    // Projected point, its line and its index along that line.
    type SeamEntry = (f64, f64, usize, usize);
    let mut grid: CellMap<Vec<SeamEntry>> = Default::default();
    for (j, s) in sections.iter().enumerate() {
        for (k, p) in s.polyline.iter().enumerate() {
            grid.entry(key(p))
                .or_default()
                .push((p.latitude * m_lat, p.longitude * m_lng, j, k));
        }
    }
    let mut kept_range: Vec<(usize, usize)> =
        sections.iter().map(|s| (0, s.polyline.len())).collect();
    let tol2 = SEAM_TOL_M * SEAM_TOL_M;
    for i in 0..sections.len() {
        let my_rank = ranks[i];
        let my_id = sections[i].id.as_str();
        // Foreign geometry that outranks section i.
        let beats = |j: usize| {
            j != i
                && match ranks[j].cmp(&my_rank) {
                    std::cmp::Ordering::Greater => true,
                    std::cmp::Ordering::Less => false,
                    std::cmp::Ordering::Equal => sections[j].id.as_str() < my_id,
                }
        };
        if !(0..sections.len()).any(|j| beats(j) && kept_range[j].1 > kept_range[j].0) {
            continue;
        }
        let near = |p: &GpsPoint| {
            let (x, y) = (p.latitude * m_lat, p.longitude * m_lng);
            let c = key(p);
            (-1..=1i32).any(|dy| {
                (-1..=1i32).any(|dx| {
                    grid.get(&(c.0 + dy, c.1 + dx)).is_some_and(|v| {
                        v.iter().any(|&(ex, ey, j, k)| {
                            beats(j)
                                && k >= kept_range[j].0
                                && k < kept_range[j].1
                                && (x - ex).powi(2) + (y - ey).powi(2) < tol2
                        })
                    })
                })
            })
        };
        let line = &sections[i].polyline;
        let n = line.len();
        let mut cum = vec![0.0f64; n];
        for k in 1..n {
            cum[k] = cum[k - 1] + crate::geo_utils::haversine_distance(&line[k - 1], &line[k]);
        }
        let total = cum[n - 1];
        // A closed line has no overrunning end to reconcile: a lapped
        // ring hugging the busier path around its own ground is a
        // revolution, not a double-draw.
        let endgap = crate::geo_utils::haversine_distance(&line[0], &line[n - 1]);
        if endgap <= (0.2 * total).max(2.0 * SEAM_TOL_M) {
            continue;
        }
        // Leading overrun: the prefix run of near points, sustained and
        // confined to the first half of the line.
        let mut lead = 0usize;
        while lead < n && near(&line[lead]) {
            lead += 1;
        }
        let lead_ok =
            lead > 0 && lead < n && cum[lead - 1] >= SEAM_RUN_M && cum[lead] < 0.5 * total;
        let mut trail = 0usize;
        while trail < n && near(&line[n - 1 - trail]) {
            trail += 1;
        }
        let trail_ok = trail > 0
            && trail < n
            && total - cum[n - trail] >= SEAM_RUN_M
            && total - cum[n - 1 - trail] < 0.5 * total;
        let s = if lead_ok { lead } else { 0 };
        let e = if trail_ok { n - trail } else { n };
        if s == 0 && e == n {
            continue;
        }
        if e <= s + 1 {
            continue;
        }
        let kept = &sections[i].polyline[s..e];
        let kept_m = crate::matching::calculate_route_distance(kept);
        if kept_m < min_len {
            continue;
        }
        kept_range[i] = (s, e);
        // Recorded at the meet the clip snapped to, the lead's if both
        // ends clipped, with the whole clip in one record.
        let meet = if s > 0 { line[s] } else { line[e - 1] };
        records.push(BoundaryRecord {
            latitude: meet.latitude,
            longitude: meet.longitude,
            section_ids: vec![sections[i].id.clone()],
            reason: BoundaryReason::SeamClip {
                clipped_metres: (total - kept_m).max(0.0),
                kept_metres: kept_m,
            },
        });
        sections[i].polyline = kept.to_vec();
        sections[i].distance_meters = kept_m;
        // The clip is relative to the line, so the range shifts with it.
        sections[i].representative_range = sections[i]
            .representative_range
            .map(|(start, _)| (start + s as u32, start + e as u32));
    }
}

/// Detect sections using the unified pipeline: coverage grid →
/// same-traffic supernodes → medoid + consensus geometry.
///
/// `seconds` carries each track's per-point time offsets, parallel to
/// `tracks`; it feeds only the lift velocity veto. Pass `&[]` when time
/// streams are unavailable and the lift rule rests on geometry alone.
pub fn detect_sections(
    tracks: &[(String, Vec<GpsPoint>)],
    seconds: &[&[f64]],
    sport_types: &HashMap<String, String>,
    config: &SectionConfig,
) -> Vec<FrequentSection> {
    detect_sections_tuned(tracks, seconds, sport_types, config, &Tunables::DEFAULT)
}

/// [`detect_sections`] with explicit [`Tunables`]. The
/// validation lab's plateau sweeps run through here; production never
/// passes anything but [`Tunables::DEFAULT`].
pub fn detect_sections_tuned(
    tracks: &[(String, Vec<GpsPoint>)],
    seconds: &[&[f64]],
    sport_types: &HashMap<String, String>,
    config: &SectionConfig,
    tun: &Tunables,
) -> Vec<FrequentSection> {
    detect_sections_explained(tracks, seconds, sport_types, config, tun).sections
}

/// [`detect_sections`] carrying its boundary records beside the
/// sections: why each surviving cut exists and which candidates backed
/// off, with the numbers that decided it.
pub fn detect_sections_explained(
    tracks: &[(String, Vec<GpsPoint>)],
    seconds: &[&[f64]],
    sport_types: &HashMap<String, String>,
    config: &SectionConfig,
    tun: &Tunables,
) -> Detection {
    detect_sections_dated(tracks, seconds, sport_types, &HashMap::new(), config, tun)
}

/// [`detect_sections_explained`] with per-activity start times.
/// Starts chaining within [`Tunables::occasion_span_h`] form one
/// OCCASION, and every support floor counts occasions instead of
/// activities: a multi-day trip's files are one visit to their ground.
/// Ids absent from `start_epochs` each count as their own occasion, so
/// a dateless call is exactly the classic entry.
pub fn detect_sections_dated(
    tracks: &[(String, Vec<GpsPoint>)],
    seconds: &[&[f64]],
    sport_types: &HashMap<String, String>,
    start_epochs: &HashMap<String, i64>,
    config: &SectionConfig,
    tun: &Tunables,
) -> Detection {
    if config.pool_sports {
        let pooled = pooled_sports(tracks);
        let mut out = detect_by_sport(tracks, seconds, &pooled, start_epochs, config, tun);
        relabel_sports(&mut out.sections, sport_types);
        return out;
    }
    detect_by_sport(tracks, seconds, sport_types, start_epochs, config, tun)
}

/// The sport every track carries under [`SectionConfig::pool_sports`],
/// and the id prefix of every pooled section.
pub const POOLED_SPORT: &str = "All";

/// Label every track with [`POOLED_SPORT`], collapsing the partition to
/// one bucket.
fn pooled_sports(tracks: &[(String, Vec<GpsPoint>)]) -> HashMap<String, String> {
    tracks
        .iter()
        .map(|(id, _)| (id.clone(), POOLED_SPORT.to_string()))
        .collect()
}

/// Replace [`POOLED_SPORT`] with the sport a section's own traversals
/// carry. A section with no mapped activity keeps the placeholder.
fn relabel_sports(sections: &mut [FrequentSection], sport_types: &HashMap<String, String>) {
    for s in sections.iter_mut() {
        if s.activity_ids.iter().any(|id| sport_types.contains_key(id)) {
            s.sport_type = super::dominant_sport(&s.activity_ids, sport_types);
        }
    }
}

fn detect_by_sport(
    tracks: &[(String, Vec<GpsPoint>)],
    seconds: &[&[f64]],
    sport_types: &HashMap<String, String>,
    start_epochs: &HashMap<String, i64>,
    config: &SectionConfig,
    tun: &Tunables,
) -> Detection {
    const NO_TIME: &[f64] = &[];
    // Partition tracks per sport; sections never span sports.
    type SportTracks<'a> = (Vec<(&'a str, &'a [GpsPoint])>, Vec<&'a [f64]>);
    let mut by_sport: HashMap<&str, SportTracks> = HashMap::new();
    for (i, (id, pts)) in tracks.iter().enumerate() {
        let sport = sport_types.get(id).map(|s| s.as_str()).unwrap_or("Unknown");
        let entry = by_sport.entry(sport).or_default();
        entry.0.push((id.as_str(), pts.as_slice()));
        entry.1.push(seconds.get(i).copied().unwrap_or(NO_TIME));
    }

    let mut sport_names: Vec<&str> = by_sport.keys().copied().collect();
    sport_names.sort_unstable();

    let mut all_sections: Vec<FrequentSection> = Vec::new();
    let mut boundaries: Vec<BoundaryRecord> = Vec::new();
    for sport in sport_names {
        let (sport_tracks, sport_seconds) = &by_sport[sport];
        let mut idx = 0usize;
        let sections = detect_for_sport(
            sport,
            sport_tracks,
            sport_seconds,
            config,
            tun,
            &mut idx,
            &mut boundaries,
            start_epochs,
        );
        all_sections.extend(sections);
    }

    info!(
        "[Unified] {} sections, {} boundary records",
        all_sections.len(),
        boundaries.len()
    );
    Detection {
        sections: all_sections,
        boundaries,
    }
}

/// The outcome of folding one activity into an existing catalogue: the
/// full converged catalogue plus the delta a persistence layer applies.
///
/// The batch catalogue is legitimately NON-MONOTONE, sections dissolve
/// and reform as evidence accumulates (measured: section count walks a
/// path like `.. 3, 3, 2, 2, 3 ..` over a growing pool, never a
/// superset of an earlier step). So an incremental that only ever ADDED
/// would drift away from the batch. `dissolved` is how a fold retires
/// ground that no longer qualifies; `added` is genuinely new ground.
/// Damping this churn into a stable, believable view (assign-once
/// identity, hysteresis) is the engine layer's job, not the detector's:
/// this layer converges to the churny truth, the layer above presents it
/// calmly.
pub struct IncrementalResult {
    /// The catalogue after the fold. Under the default policy this is the
    /// fresh detection verbatim (order and ids included), so it converges
    /// to [`detect_sections`] over `pool` exactly, order-free by
    /// construction. Under a pinning policy, frozen sections are emitted
    /// after the fresh ones; nothing downstream may read meaning into
    /// catalogue position.
    pub catalogue: Vec<FrequentSection>,
    /// Catalogue sections whose ground no prior section carried: the
    /// sections this fold surfaced. A split loser (new cut on ground a
    /// prior partly covered, where a sibling inherited the prior) counts
    /// as added, from the caller's side it is a new list entry.
    pub added: Vec<FrequentSection>,
    /// Prior sections whose ground decisively left the catalogue (the
    /// non-monotone case). Ground that survived under another id is in
    /// `merged`, not here.
    pub dissolved: Vec<FrequentSection>,
    /// Prior sections whose ground survives inside another surviving
    /// section: the id left the list, the corridor did not.
    pub merged: Vec<SectionMergedAway>,
    /// Prior sections that survived on the same ground but are now drawn
    /// with a materially different extent. Neither an add nor a dissolve,
    /// and invisible to a caller that only diffs those two. A fold that
    /// re-cuts a trunk because a junction appeared reports the trunk here
    /// and the new branches in `added`.
    pub changed: Vec<SectionGeometryChange>,
    /// Re-cuts the policy held back: the evidence preferred `current`,
    /// but `previous` is pinned or frozen so the catalogue keeps it. The
    /// delta stays observable while the geometry stays still, a frozen
    /// caller can see drift accumulating instead of discovering it as one
    /// burst at unfreeze.
    pub held: Vec<SectionGeometryChange>,
    /// Every surviving prior id and the catalogue id now covering its
    /// ground, `(prior_id, catalogue_id)`. Batch ids are positional and
    /// renumber freely between folds, so a caller holding the previous
    /// result re-keys through this map. Id-stable presentation with
    /// debounce is the identity layer's job ([`crate::sections::HysteresisState`]); this
    /// map is the raw, undamped fact of one fold. Id-stable presentation
    /// with debounce is the identity layer's job
    /// ([`super::identity::HysteresisState`]).
    pub carried: Vec<(String, String)>,
    /// The boundary records of every cluster this fold recomputed. A fork
    /// record names the activities its branch collected, which is what a
    /// change at that join can say was around it, and the sections on its
    /// sides by their ids in `catalogue`. Clusters the fold left alone
    /// contribute nothing: no change, nothing to attribute.
    pub boundaries: Vec<BoundaryRecord>,
}

/// A prior section whose ground merged into another surviving section.
#[derive(Clone, Debug)]
pub struct SectionMergedAway {
    /// The section as the caller held it.
    pub previous: FrequentSection,
    /// The PRIOR id whose successor absorbed this ground; chase it
    /// through `carried` for the catalogue id.
    pub into_id: String,
}

/// A section that survived a fold on the same ground with different
/// geometry. Carries both extents so a caller can decide whether the
/// move is worth showing, and the magnitudes so it does not have to
/// recompute them.
///
/// "Materially different" is an absolute one-evidence-cell test
/// (`cluster_cell_size`) on endpoint shift or length delta: did the
/// drawn line move perceptibly. The identity layer's
/// [`RECUT_AGREEMENT`] asks a
/// different, proportional question (is this re-cut material relative to
/// the extent, worth debouncing); the two thresholds are deliberately
/// not unified.
#[derive(Clone, Debug)]
pub struct SectionGeometryChange {
    /// The section as the caller held it before this fold.
    pub previous: FrequentSection,
    /// The same ground as the fold now cuts it.
    pub current: FrequentSection,
    /// The larger of the two endpoint shifts, in metres, taking the
    /// better of the two orientations.
    pub endpoint_shift_m: f64,
    /// Signed length change in metres: positive means the section grew.
    pub length_delta_m: f64,
}

/// What a fold is allowed to do to geometry the caller already holds.
///
/// Pure input. The DECISION to pin a section is durable user intent and
/// belongs to the caller; the CONSEQUENCE of a pin, which ground a
/// fresh cut may still claim once a pinned corridor is spoken for, is
/// detection maths and belongs here, beside the selection backoff it
/// mirrors. Policy never alters discovery or the evidence cache, only
/// emission: the raw evidence stays a pure function of the activity set.
#[derive(Clone, Debug, Default)]
pub struct SectionUpdatePolicy {
    /// Ids of prior sections whose geometry must survive the fold. A
    /// pinned section keeps its polyline, id, and name, is never
    /// dissolved even if its ground lost support, and claims its
    /// corridor: a fresh cut sharing ground with it is withheld (reported
    /// in `held`) rather than emitted beside it, per the
    /// never-merge-near-duplicates rule. Its traversal evidence keeps
    /// growing, new members are grafted append-only with portions
    /// recomputed against the FROZEN polyline, while the consensus
    /// fields stay frozen with the geometry they describe. Note the
    /// corridor consequence: a pinned trunk owns its full corridor, so
    /// junction re-cuts along it stay withheld until unpinned.
    pub pinned_ids: Vec<String>,
    /// Freeze every surviving section's geometry, not just the pinned
    /// ones: the catalogue's drawn lines hold still. Unlike a pin this
    /// does NOT freeze existence, ground that decisively lost support
    /// still dissolves (a dissolve removes, it does not redraw), and
    /// genuinely new ground still lands in `added`. Withheld re-cuts are
    /// reported in `held`, so drift stays observable. Default false:
    /// geometry follows the evidence.
    pub freeze_all_geometry: bool,
}

/// Fold one activity into an existing Unified catalogue, order-free and
/// converging to the [`detect_sections`] batch over the same
/// pool.
///
/// `pool` is the FULL accumulated pool INCLUDING the just-added activity;
/// `existing` is the catalogue before it. The result carries the new
/// catalogue plus the add/dissolve delta a persistence layer applies.
///
/// # Convergence, not accumulation
///
/// Detection is already per-(sport, geo-cluster): the batch is a union
/// over geographically disjoint clusters of `detect_for_cluster`, and
/// each cluster's catalogue is a pure function of that cluster's activity
/// SET (proven order-free, canonical portion order, sorted grid
/// accumulation). So the correct incremental only needs to re-run
/// discovery for the cluster(s) the new activity touches, reuse untouched
/// clusters verbatim, and it converges to the batch by construction. The
/// dissolve set falls out naturally: a touched cluster's fresh discovery
/// replaces its prior sections wholesale.
///
/// # This is the NAIVE-CORRECT baseline
///
/// The body re-batches the WHOLE pool on every call: correct by
/// construction (the batch IS the convergence target) but O(N) per add,
/// O(N^2) over a drip. It exists to green the convergence contract
/// (`gate_unified_incremental_converges_to_batch`) and to hand the engine
/// layer a passing baseline to optimise UNDER. The optimisation, a
/// persisted per-cluster evidence grid folded in O(cluster) per add -
/// keeps this delta contract ([`IncrementalResult`]) unchanged;
/// only the body and an added evidence-cache handle change.
pub fn detect_sections_incremental(
    existing: &[FrequentSection],
    pool: &[(String, Vec<GpsPoint>)],
    seconds: &[&[f64]],
    sport_types: &HashMap<String, String>,
    config: &SectionConfig,
) -> IncrementalResult {
    let Detection {
        sections: fresh,
        boundaries,
    } = detect_sections_explained(pool, seconds, sport_types, config, &Tunables::DEFAULT);
    let lookup: HashMap<&str, (&[GpsPoint], &[f64])> = pool
        .iter()
        .enumerate()
        .map(|(i, (id, pts))| {
            let secs: &[f64] = seconds.get(i).copied().unwrap_or(&[]);
            (id.as_str(), (pts.as_slice(), secs))
        })
        .collect();
    resolve_fold(
        fresh,
        boundaries,
        existing,
        &SectionUpdatePolicy::default(),
        config,
        &lookup,
        ResolveMemos {
            coverage: &mut HashMap::new(),
            passes: &mut PassMemo::default(),
        },
    )
}

/// The larger of two sections' endpoint shifts, taking the better of the
/// two orientations: a section carries a direction, the ground does not.
fn endpoint_shift_m(a: &FrequentSection, b: &FrequentSection) -> f64 {
    let (Some(a0), Some(a1), Some(b0), Some(b1)) = (
        a.polyline.first(),
        a.polyline.last(),
        b.polyline.first(),
        b.polyline.last(),
    ) else {
        return f64::INFINITY;
    };
    let dist = crate::geo_utils::haversine_distance;
    let forward = dist(a0, b0).max(dist(a1, b1));
    let reversed = dist(a0, b1).max(dist(a1, b0));
    forward.min(reversed)
}

/// Pair each dissolved prior with a minted candidate on the same ground,
/// writing the pairing into `carrier` and returning the prior indices it
/// rescued from retirement.
///
/// The mutual-best round leaves a pair unconfirmed when a neighbour the
/// candidate contains out-nominates the prior that actually holds its
/// ground, which pooled detection reaches often (one bucket cuts both a
/// long corridor and the shorter one inside it). Pairing what the round
/// left over keeps identity a fixpoint, so refolding an unchanged pool
/// carries every id instead of dissolving and re-minting one. A pair must
/// agree to within [`RECUT_AGREEMENT`], so a split loser still mints.
/// Priors run in catalogue order, each taking its highest-overlap free
/// candidate, ties by index.
fn pair_leftovers(
    plan: &IdentityPlan,
    existing: &[FrequentSection],
    fresh: &[FrequentSection],
    index_of: &HashMap<&str, usize>,
    carrier: &mut [Option<usize>],
) -> HashSet<usize> {
    let mut rescued = HashSet::new();
    for r in &plan.retired {
        if !matches!(r.reason, RetireReason::Dissolved) {
            continue;
        }
        let Some(&pi) = index_of.get(r.id.as_str()) else {
            continue;
        };
        let prior = &existing[pi];
        let mut best: Option<(usize, f64)> = None;
        for (j, cand) in fresh.iter().enumerate() {
            if carrier[j].is_some() {
                continue;
            }
            let overlap = mutual_overlap(&prior.polyline, &cand.polyline);
            if overlap >= RECUT_AGREEMENT && best.is_none_or(|(_, b)| overlap > b) {
                best = Some((j, overlap));
            }
        }
        if let Some((j, _)) = best {
            carrier[j] = Some(pi);
            rescued.insert(pi);
        }
    }
    rescued
}

/// Which activity tracks the resolve step actually reads.
///
/// `reorient_portion_flags` and `graft_frozen` both take the caller's whole
/// pool and both skip an id the map does not hold, so neither says what it
/// needs and the caller has no choice but to hand over everything. What they
/// genuinely read is the activities the fold routed this call, plus the members
/// of the clusters it recomputed: a portion belonging to any other activity sits
/// in a section the fold did not touch, and its direction was settled by the
/// call that did touch it.
///
/// Stated as a function so the loader has something to ask. Nothing else can
/// tell it which tracks to decode.
pub(crate) fn tracks_the_resolve_reads<'a>(
    new_activity_ids: &[&'a str],
    recomputed_members: impl Iterator<Item = &'a str>,
) -> std::collections::BTreeSet<&'a str> {
    let mut wanted: std::collections::BTreeSet<&str> = new_activity_ids.iter().copied().collect();
    wanted.extend(recomputed_members);
    wanted
}

/// Measure every portion's direction against the line its section emits.
///
/// A carried or frozen section keeps its prior polyline while its portions were
/// cut on the candidate's, and the two can run opposite ways. The flag is what
/// the laps, the bests, `has_reverse_runs` and the athlete's direction toggle
/// all read, so it is measured last, against the line the app draws, and by the
/// method a fresh count over that line uses: the direction of the pass the row
/// holds, as [`PreparedLine::portions`](super::portions::PreparedLine::portions)
/// gives it. A row no pass overlaps is read with the same direction rule over
/// its own range.
pub(crate) fn reorient_portion_flags(
    sections: &mut [FrequentSection],
    tracks: &HashMap<&str, (&[GpsPoint], &[f64])>,
    config: &SectionConfig,
    memo: &mut PassMemo,
) {
    for section in sections.iter_mut() {
        if section.polyline.len() < 3 || section.activity_portions.is_empty() {
            continue;
        }
        let key = PassKey::of(&section.polyline, config);
        let per_track = memo.line(key);
        let mut pending: Vec<&str> = Vec::new();
        let mut seen: HashSet<&str> = HashSet::new();
        for portion in &section.activity_portions {
            let id = portion.activity_id.as_str();
            let Some(&(track, _)) = tracks.get(id) else {
                continue;
            };
            let start = portion.start_index as usize;
            if (portion.end_index as usize).min(track.len()) < start + 3 {
                continue;
            }
            if !per_track.contains_key(id) && seen.insert(id) {
                pending.push(id);
            }
        }
        let fresh = pass_misses(&section.polyline, &pending, tracks, config);
        for (id, passes) in pending.iter().zip(fresh) {
            per_track.insert((*id).to_string(), passes);
        }
        let counted = pending.len();
        let mut tree = None;
        for portion in &mut section.activity_portions {
            let Some((track, _)) = tracks.get(portion.activity_id.as_str()) else {
                continue;
            };
            let start = portion.start_index as usize;
            let end = (portion.end_index as usize).min(track.len());
            if end < start + 3 {
                continue;
            }
            let fresh = &per_track[portion.activity_id.as_str()];
            let overlap = |p: &crate::SectionPortion| {
                (end.min(p.end_index as usize)).saturating_sub(start.max(p.start_index as usize))
            };
            portion.direction = match fresh.iter().max_by_key(|p| overlap(p)) {
                Some(pass) if overlap(pass) > 0 => pass.direction,
                _ => super::portions::detect_direction_robust(
                    &track[start..end],
                    &section.polyline,
                    tree.get_or_insert_with(|| super::rtree::build_rtree(&section.polyline)),
                ),
            };
        }
        memo.count(counted);
    }
}

/// The passes each of `ids` makes over `line`, in the order of `ids`. Each
/// track is counted whole inside one task, so the result does not depend on
/// how the work is split.
fn pass_misses(
    line: &[GpsPoint],
    ids: &[&str],
    tracks: &HashMap<&str, (&[GpsPoint], &[f64])>,
    config: &SectionConfig,
) -> Vec<Vec<SectionPortion>> {
    if ids.is_empty() {
        return Vec::new();
    }
    let Some(prepared) = super::portions::PreparedLine::new(line, config) else {
        return vec![Vec::new(); ids.len()];
    };
    let count = |id: &&str| prepared.portions(id, tracks[*id].0);
    #[cfg(feature = "parallel")]
    if ids.len() > 1 {
        use rayon::prelude::*;
        return ids.par_iter().map(count).collect();
    }
    ids.iter().map(count).collect()
}

/// What the resolve step keeps between folds: the coverage verdicts the
/// identity plan reads and the passes the direction read counts.
struct ResolveMemos<'a> {
    coverage: &'a mut HashMap<(u64, u64), (f64, f64)>,
    passes: &'a mut PassMemo,
}

/// A section line's exact points and the matcher setting its passes were
/// counted under: the identity a pass count over that line is pure in.
#[derive(Clone, PartialEq, Eq, Hash)]
pub(crate) struct PassKey {
    proximity_bits: u64,
    points: Vec<(u64, u64)>,
}

impl PassKey {
    fn of(line: &[GpsPoint], config: &SectionConfig) -> Self {
        Self {
            proximity_bits: config.proximity_threshold.to_bits(),
            points: line
                .iter()
                .map(|p| (p.latitude.to_bits(), p.longitude.to_bits()))
                .collect(),
        }
    }
}

/// Every qualifying pass a track makes over a section line, held per line and
/// track so a fold that leaves a line where it was does not count the same
/// tracks over it again. A pass count is pure in the line and the track, and a
/// track's points are immutable per id, so a hit is exact. Held for two folds,
/// as [`SupportMemo`] is, so its size follows the lines the last two folds
/// emitted. Per process: a restart counts each line once more.
#[derive(Clone, Default)]
pub(crate) struct PassMemo {
    this_fold: HashMap<PassKey, HashMap<String, Vec<SectionPortion>>>,
    last_fold: HashMap<PassKey, HashMap<String, Vec<SectionPortion>>>,
    /// Tracks counted over a line, read only by the work counters.
    #[cfg_attr(not(feature = "counters"), allow(dead_code))]
    counted: usize,
}

impl PassMemo {
    fn line(&mut self, key: PassKey) -> &mut HashMap<String, Vec<SectionPortion>> {
        if !self.this_fold.contains_key(&key) {
            let carried = self.last_fold.remove(&key).unwrap_or_default();
            self.this_fold.insert(key.clone(), carried);
        }
        self.this_fold.get_mut(&key).expect("inserted above")
    }

    fn count(&mut self, tracks: usize) {
        self.counted += tracks;
    }

    fn next_fold(&mut self) {
        self.last_fold = std::mem::take(&mut self.this_fold);
    }
}

/// The share of a section's portions that must ride against its line before
/// the line turns to face them. Derived from a sweep of 0.5 to 0.8 over the
/// private corpus (283 sections) and over GeoLife one person at a time (727
/// sections). The rule: the lowest share at which no section ridden 40 to 60 % against turns.
/// At 0.55 four private and 26 GeoLife sections of that kind turn, at 0.5 49
/// and 122. From 0.6 none do. Raising it only leaves fewer lines turned (50 at
/// 0.6, 25 at 0.7 and 12 at 0.8 on the private corpus), so the lowest share
/// that passes is kept.
const MAJORITY_FLIP_SHARE: f64 = 0.6;

/// How many more portions must ride against a section's line than with it
/// before the line turns. The same sweep measured that at
/// [`MAJORITY_FLIP_SHARE`] a lead of 0 and a lead of 1 turn the same sections
/// (50 private, 103 GeoLife), so only a lead of 2 or more changes anything. The rule: the lowest lead that stops a section
/// turning on a margin of one portion, such as 3 against 2, where one more
/// ride either way decides it. That is 14 private and 28 GeoLife sections. A
/// lead of 3 or 4 holds back a further 6 to 8 private sections without that
/// reason, so 2 is kept. A fold one activity at a time ended on the same line
/// as a single batch for every section, at the share and lead above and at
/// 0.5 with a lead of 0.
const MAJORITY_FLIP_LEAD: usize = 2;

/// Profile and shape off a section's own emitted line, in the order it runs.
fn enrich_section(section: &mut FrequentSection, is_lift: bool) {
    let mut e = super::interestingness::enrich(&section.polyline, section.distance_meters);
    e.is_lift = is_lift;
    section.elevation_gain_m = e.elevation_gain_m;
    section.avg_grade_percent = e.avg_grade_percent;
    section.enrichment = e;
}

/// Turn a section's line end for end, with everything that reads its order:
/// the per-point density, each portion's direction and the profile.
///
/// `representative_range` still names the slice of the representative's track
/// the line was cut from, and `representative_reversed` says the line reads it
/// backwards.
fn reverse_line(section: &mut FrequentSection) {
    section.polyline.reverse();
    section.representative_reversed = !section.representative_reversed;
    section.point_density.reverse();
    for portion in section.activity_portions.iter_mut() {
        portion.direction = match portion.direction {
            crate::Direction::Same => crate::Direction::Reverse,
            crate::Direction::Reverse => crate::Direction::Same,
            crate::Direction::Partial => crate::Direction::Partial,
        };
    }
    let is_lift = section.enrichment.is_lift;
    enrich_section(section, is_lift);
}

/// Turn each section's line to face the way most of its portions ride.
///
/// The line's first point is where the app puts the start, and a portion's
/// flag is measured against the line, so a line left in its representative's
/// order labels the majority reverse and starts them at their finish. A line
/// turns only when [`MAJORITY_FLIP_SHARE`] of its portions ride against it
/// and they outnumber the rest by [`MAJORITY_FLIP_LEAD`]. Reads the flags
/// [`reorient_portion_flags`] measured against the current line.
fn orient_to_majority(sections: &mut [FrequentSection]) {
    for section in sections.iter_mut() {
        if section.is_user_defined || section.polyline.len() < 2 {
            continue;
        }
        let total = section.activity_portions.len();
        let against = section
            .activity_portions
            .iter()
            .filter(|p| p.direction.is_reverse_like())
            .count();
        let with = section
            .activity_portions
            .iter()
            .filter(|p| p.direction.is_forward_like())
            .count();
        if total > 0
            && against as f64 >= MAJORITY_FLIP_SHARE * total as f64
            && against >= with + MAJORITY_FLIP_LEAD
        {
            reverse_line(section);
        }
    }
}

/// Turn a freshly detected catalogue plus the caller's prior one into the
/// fold outcome, honouring `policy`.
///
/// Pairing is delegated to the identity layer's [`super::identity::plan_identity`]: one
/// notion of "same section" across the crate, permutation-stable, split
/// and merge aware. From the plan: a carried candidate is the prior's
/// successor (a `changed` entry when the geometry moved by more than one
/// evidence cell), a minted candidate is `added`, a retired prior is
/// `dissolved` or `merged` by its retirement reason.
///
/// Policy applies AFTER pairing, on emission only. A frozen prior
/// (pinned, or everything under `freeze_all_geometry`) keeps its
/// geometry: its fresh partner is withheld into `held` and its evidence
/// grafted append-only. A withheld corridor is spoken for, any other
/// candidate sharing ground with a frozen emission backs off: a minted
/// one is dropped into `held`; a carried one hands back its prior
/// verbatim (frozen by adjacency, one pass, no cascade). Only an
/// explicit pin also freezes existence; under `freeze_all_geometry` an
/// unpaired prior still dissolves.
///
/// With the default policy nothing is frozen, so the emitted catalogue
/// is exactly the fresh one in its original order and ids. The
/// batch-parity gates depend on that: the policy is an addition to this
/// layer, never a detour around it.
fn resolve_fold(
    fresh: Vec<FrequentSection>,
    mut boundaries: Vec<BoundaryRecord>,
    existing: &[FrequentSection],
    policy: &SectionUpdatePolicy,
    config: &SectionConfig,
    tracks: &HashMap<&str, (&[GpsPoint], &[f64])>,
    memos: ResolveMemos<'_>,
) -> IncrementalResult {
    use super::identity::{CandidateSection, IdentityParams, PriorSection, plan_identity_memo};

    // The identity plan pairs priors to candidates. Seniority (merge
    // inheritance) is the caller's list order: earlier is more senior.
    let priors: Vec<PriorSection> = existing
        .iter()
        .enumerate()
        .map(|(i, s)| PriorSection {
            id: s.id.clone(),
            polyline: s.polyline.clone(),
            first_seen: i as u64,
            visit_count: s.visit_count,
        })
        .collect();
    let candidates: Vec<CandidateSection> =
        fresh.iter().map(CandidateSection::from_section).collect();
    let t_plan = web_time::Instant::now();
    let plan = plan_identity_memo(
        &priors,
        &candidates,
        &IdentityParams::default(),
        memos.coverage,
    );
    phase!("r_plan", t_plan);

    let index_of: HashMap<&str, usize> = existing
        .iter()
        .enumerate()
        .map(|(i, s)| (s.id.as_str(), i))
        .collect();
    let explicit_pin: HashSet<&str> = policy.pinned_ids.iter().map(|s| s.as_str()).collect();
    let frozen_prior = |id: &str| policy.freeze_all_geometry || explicit_pin.contains(id);

    let move_threshold = CHANGED_CELLS * cluster_cell_size(config);
    let change = |prev: &FrequentSection, cur: &FrequentSection| SectionGeometryChange {
        previous: prev.clone(),
        current: cur.clone(),
        endpoint_shift_m: endpoint_shift_m(prev, cur),
        length_delta_m: crate::matching::calculate_route_distance(&cur.polyline)
            - crate::matching::calculate_route_distance(&prev.polyline),
    };
    let moved = |prev: &FrequentSection, cur: &FrequentSection| {
        let length_delta = crate::matching::calculate_route_distance(&cur.polyline)
            - crate::matching::calculate_route_distance(&prev.polyline);
        endpoint_shift_m(prev, cur) > move_threshold || length_delta.abs() > move_threshold
    };

    // Per-candidate carrier from the plan, then each prior's fate.
    let mut carrier: Vec<Option<usize>> = plan
        .decisions
        .iter()
        .map(|d| d.carried_id().and_then(|id| index_of.get(id).copied()))
        .collect();
    let t_left = web_time::Instant::now();
    let rescued = pair_leftovers(&plan, existing, &fresh, &index_of, &mut carrier);
    phase!("r_leftovers", t_left);

    let mut changed = Vec::new();
    let mut held = Vec::new();
    let mut dissolved = Vec::new();
    let mut merged = Vec::new();
    let mut carried = Vec::new();
    // Frozen emissions, in existing order; reserved before candidates land.
    let mut frozen_out: Vec<FrequentSection> = Vec::new();
    // Candidate fate: emit as-is, replaced by its prior, or withheld.
    let mut suppressed = vec![false; fresh.len()];

    // What each fresh id is called in the catalogue: its own id, a renumbered
    // one, the frozen prior that stands in its place, or nothing when it was
    // withheld. The boundary records are renamed through it.
    let mut emitted_as: HashMap<String, String> = HashMap::new();

    for (j, cand) in fresh.iter().enumerate() {
        let Some(pi) = carrier[j] else { continue };
        let prior = &existing[pi];
        if frozen_prior(&prior.id) {
            suppressed[j] = true;
            emitted_as.insert(cand.id.clone(), prior.id.clone());
            if moved(prior, cand) {
                held.push(change(prior, cand));
            }
            frozen_out.push(graft_frozen(prior, cand, tracks, config));
            carried.push((prior.id.clone(), prior.id.clone()));
        }
    }
    for r in &plan.retired {
        let Some(&pi) = index_of.get(r.id.as_str()) else {
            continue;
        };
        if rescued.contains(&pi) {
            continue;
        }
        let prior = &existing[pi];
        match &r.reason {
            _ if explicit_pin.contains(prior.id.as_str()) => {
                // A pin freezes existence: no partner to graft from, the
                // section simply survives untouched.
                frozen_out.push(prior.clone());
                carried.push((prior.id.clone(), prior.id.clone()));
            }
            RetireReason::Dissolved => dissolved.push(prior.clone()),
            RetireReason::MergedInto { id } => merged.push(SectionMergedAway {
                previous: prior.clone(),
                into_id: id.clone(),
            }),
        }
    }

    // Frozen corridors are spoken for: any candidate sharing ground with a
    // frozen emission backs off. A carried candidate hands back its prior
    // verbatim (frozen by adjacency); a minted one is dropped. One pass -
    // adjacency freezes do not themselves claim further ground.
    let claims: Vec<&FrequentSection> = frozen_out.iter().collect();
    let mut adjacency_out: Vec<FrequentSection> = Vec::new();
    for (j, cand) in fresh.iter().enumerate() {
        if suppressed[j] {
            continue;
        }
        if claims
            .iter()
            .any(|fz| shares_ground(&fz.polyline, &cand.polyline))
        {
            suppressed[j] = true;
            match carrier[j] {
                Some(pi) => {
                    let prior = &existing[pi];
                    emitted_as.insert(cand.id.clone(), prior.id.clone());
                    held.push(change(prior, cand));
                    adjacency_out.push(prior.clone());
                    carried.push((prior.id.clone(), prior.id.clone()));
                }
                None => {
                    // Report the withheld cut against the claiming section.
                    let fz = claims
                        .iter()
                        .find(|fz| shares_ground(&fz.polyline, &cand.polyline))
                        .expect("a claim matched above");
                    held.push(change(fz, cand));
                }
            }
        }
    }
    frozen_out.extend(adjacency_out);

    // Emit the surviving candidates in fresh order, renumbering any id a
    // frozen emission already holds (deterministic given the inputs).
    let reserved: HashSet<String> = frozen_out.iter().map(|s| s.id.clone()).collect();
    let mut catalogue: Vec<FrequentSection> = Vec::with_capacity(fresh.len());
    let mut added = Vec::new();
    for (j, mut cand) in fresh.into_iter().enumerate() {
        if suppressed[j] {
            continue;
        }
        let fresh_id = cand.id.clone();
        if reserved.contains(&cand.id) {
            cand.id = disambiguate_id(&cand.id, &reserved, &catalogue);
        }
        emitted_as.insert(fresh_id, cand.id.clone());
        match carrier[j] {
            Some(pi) => {
                let prior = &existing[pi];
                if moved(prior, &cand) {
                    changed.push(change(prior, &cand));
                }
                carried.push((prior.id.clone(), cand.id.clone()));
            }
            None => {
                added.push(cand.clone());
            }
        }
        catalogue.push(cand);
    }
    // A frozen line holds its geometry, its direction included, so its flags
    // are measured against it and it is never turned.
    reorient_portion_flags(&mut frozen_out, tracks, config, memos.passes);
    catalogue.extend(frozen_out);
    for r in &mut boundaries {
        let mut ids: Vec<String> = r
            .section_ids
            .iter()
            .filter_map(|id| emitted_as.get(id).cloned())
            .collect();
        ids.sort();
        ids.dedup();
        r.section_ids = ids;
    }

    IncrementalResult {
        catalogue,
        added,
        dissolved,
        merged,
        changed,
        held,
        carried,
        boundaries,
    }
}

/// A frozen section with its fresh partner's evidence grafted on,
/// append-only: members the frozen section has not seen are added with
/// portions recomputed against the FROZEN polyline (the partner's
/// portions index a different extent), `visit_count` rises with each
/// qualifying pass, and nothing is ever removed. Geometry, id, name, and
/// the consensus fields stay exactly as held, they describe the frozen
/// polyline. A partner member whose track shows no qualifying portion
/// against the frozen line is skipped: evidence must be attributable to
/// the extent it is counted against.
fn graft_frozen(
    prior: &FrequentSection,
    partner: &FrequentSection,
    tracks: &HashMap<&str, (&[GpsPoint], &[f64])>,
    config: &SectionConfig,
) -> FrequentSection {
    let mut out = prior.clone();
    for aid in &partner.activity_ids {
        if out.activity_ids.iter().any(|x| x == aid) {
            continue;
        }
        let Some(&(pts, _)) = tracks.get(aid.as_str()) else {
            continue;
        };
        let portions = super::portions::track_portions(aid, pts, &out.polyline, config);
        if portions.is_empty() {
            continue;
        }
        out.activity_ids.push(aid.clone());
        out.visit_count += portions.len() as u32;
        out.activity_portions.extend(portions);
    }
    out
}

/// A deterministic replacement id for a candidate whose fresh positional
/// id collides with a frozen emission: the original id with the smallest
/// `_f<n>` suffix not already in use.
fn disambiguate_id(id: &str, reserved: &HashSet<String>, emitted: &[FrequentSection]) -> String {
    let mut n = 1usize;
    loop {
        let candidate = format!("{id}_f{n}");
        if !reserved.contains(&candidate) && !emitted.iter().any(|s| s.id == candidate) {
            return candidate;
        }
        n += 1;
    }
}

// ============================================================================
// Cached cluster-recompute incremental (the O(touched-cluster) fast path)
// ============================================================================
//
// The naive [`detect_sections_incremental`] above re-batches the WHOLE
// pool on every add. This path holds the per-(sport, cluster) catalogue across
// calls and re-runs detection ONLY for the cluster(s) a new activity touches,
// reusing every untouched cluster verbatim. Detection is already partitioned
// per geo-cluster and each cluster is an order-free pure function of its set
// ([`detect_for_cluster`]), so the touched cluster is recomputed from its
// current tracks and the catalogue equals the batch by construction, the same
// per-cluster decomposition, minus the clusters the add did not reach.
//
// The touched cluster is recomputed with a FRESH reference latitude (a plain
// [`build_coverage_grid`] over its members), so it is byte-identical to what the
// batch computes for that cluster. An earlier design froze the reference
// latitude and folded the grid in place; measurement retired it, the grid build
// is ~3% of a cluster's detect cost (discovery dominates), so the fold saved
// almost nothing, while a frozen projection drifts against the batch's and, far
// from the meridian, the longitude scale amplifies that drift enough to flip
// marginal sections. Always recomputing the touched cluster is exact and only
// marginally dearer. The win is not re-touching the OTHER clusters.

/// On-disk layout version of [`SectionEvidenceCache`]. Bump when the stored
/// per-cluster shape changes so a persisted blob from an older build is
/// recognised as stale and the engine cold-rebatches instead of trusting it.
// 4: the lift-candidate memo is keyed by track and stream, not track alone,
// so a cache written before that carries entries a timed fold must not read.
// 5: an interned cell-set number is never reissued after a sweep, so a cache
// written before that can hold entries filed under a number that now names
// another set.
const EVIDENCE_CACHE_VERSION: u32 = 5;

/// The work a cache's folds have done, counted rather than timed.
#[cfg(feature = "counters")]
#[doc(hidden)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct FoldWork {
    /// Clusters recomputed.
    pub recomputes: usize,
    /// Member tracks fed to those recomputes.
    pub members: usize,
    /// Matcher calls the descent rescue made.
    pub rescue_matches: usize,
    /// Point-distance tests the render's minority runs made.
    pub render_tests: usize,
    /// Member tracks whose passes were counted over an emitted line to read
    /// their rows' direction.
    pub direction_tracks: usize,
}

/// Persisted per-(sport, geo-cluster) evidence backing
/// [`detect_sections_incremental_cached_with_policy`]. The engine holds one across
/// folds and (in a later phase) persists it as a blob; this layer only defines
/// the type and keeps it warm in memory.
///
/// Per cluster it stores the member set with per-member bounding boxes (for
/// routing a new activity and detecting a bridge) and the cluster's last-emitted
/// catalogue, reused verbatim whenever an add does not touch that cluster. No
/// grid is persisted: a touched cluster is rebuilt from the pool on demand.
/// `version` guards the blob: a decode that finds a different version must
/// discard and cold-rebatch.
#[derive(Clone, Serialize, Deserialize)]
pub struct SectionEvidenceCache {
    version: u32,
    /// One bucket per sport; each holds that sport's geographically disjoint
    /// clusters. Sport is a bucketing key here only, never part of a section's
    /// identity (that is the engine's concern).
    sports: HashMap<String, Vec<ClusterEvidence>>,
    /// Memoised pure leaves of the per-cluster pipeline (see [`LeafMemos`]).
    #[serde(default)]
    leaves: LeafMemos,
}

/// Memoised pure leaves of the per-cluster pipeline, carried in the evidence
/// cache so a routine add pays only for the ground it touched. Every entry is
/// a pure function of its key; track data is immutable per id (the engine
/// drops the whole cache when a track's GPS changes) and the tunables are
/// fixed for a cache's lifetime. A track's time stream is held to that same
/// contract, but it is fetched separately and arrives after the points, so the
/// one leaf that reads it keys on whether it had one and not on
/// the id alone. Entries for supernode shapes that stop
/// occurring linger until the cache is dropped: the population is bounded by
/// the distinct configurations the evidence has actually taken, and the
/// engine-level cache invalidation is the reset.
#[derive(Clone, Default, Serialize, Deserialize)]
struct LeafMemos {
    /// Per-track lift candidate spans ([`lift_spans_tuned`]), stamped with the
    /// stream the scan read (see [`LiftMemo`]). The cross-track descent rescue
    /// is decided per rebuild over the present membership, from `rescues`.
    lift_candidates: LiftMemo,
    /// Per lift candidate span, what the cross-track descent rescue has found
    /// so far (see [`RescueVerdict`]), keyed by the interned track and the
    /// span. Each pairwise test is pure in the two tracks' points, so a fold
    /// that adds one ride tests the old spans against the newcomer only.
    #[serde(default)]
    rescues: RescueMemo,
    /// Interned supernode cell sets: full-equality mapping from the sorted
    /// cell list to a stable small id, so per-track keys stay exact without
    /// hashing the whole cell list per track. Cleared together with
    /// `track_portions`, whose keys it numbers.
    /// Not persisted, like `track_portions`: a key whose intern table is
    /// gone names nothing.
    #[serde(skip)]
    cell_sets: Interned<Vec<(Cell, bool)>>,
    /// Per-track footprint: the sorted distinct grid cells a track's points
    /// fall in, keyed by track and grid. A track's cut through a component
    /// reads the component only where the track is, so the memo key below
    /// is the component's cells inside this footprint (core-flagged), not
    /// the whole component: a newcomer that extends the ground leaves
    /// every entry it never crosses standing.
    footprints: HashMap<FootprintKey, Vec<Cell>>,
    /// Interned whole-component cell lists and the per-track cuts keyed
    /// by them: the first lookup for a track in a component the last fold
    /// already cut. A component the newcomer changed misses here and falls
    /// through to the footprint key, whose entries the change left intact.
    node_sets: Interned<Vec<Cell>>,
    node_portions: HashMap<TrackPortionKey, Vec<(usize, usize, f64)>>,
    /// Ground coverage between two lines by digest, both directions: the
    /// identity plan's pairwise cost, unchanged for every pair of lines
    /// the fold left as they were.
    coverage: HashMap<(u64, u64), (f64, f64)>,
    /// Chain-reference decisions by line, track and cut.
    unify: HashMap<UnifyKey, Option<(usize, usize)>>,
    /// Track ids interned to small numbers, append-only for the cache's
    /// life, so every key below names a track without a string.
    track_ids: HashMap<String, u32>,
    /// The representative pick per (render, line): which pass of the
    /// medoid activity the section draws.
    defaults: HashMap<(u64, u64), Option<usize>>,
    /// Per contributor and component, the cells its qualifying runs lend
    /// support to: the walk over its whole track, done once.
    /// Not persisted: a memo whose rebuild after a restart costs under a
    /// tenth of a warm add's budget stays in memory for the process only.
    #[serde(skip)]
    support_cells: HashMap<SupportKey, Vec<Cell>>,
    /// End clips of rendered passes, minority (`min_tracks` 0) and support.
    end_clips: HashMap<ClipKey, (usize, usize)>,
    /// Loop agreement of one pass with the candidate's other passes
    /// (`min_tracks` is the `u32::MAX` marker).
    agreements: HashMap<ClipKey, f64>,
    /// Self-pass penalty per pass: pure in the pass, so a render over a
    /// grown candidate recomputes only the minority runs.
    pens: HashMap<PenKey, f64>,
    /// [`opportunity`] per component under one grid generation: the
    /// count and how many tracks it had seen, so an incremental fold adds
    /// only the tracks the grid gained. Per process: generations are.
    #[serde(skip)]
    opportunities: HashMap<u32, (u64, usize, usize)>,
    /// The stretch of a rendered pass the support floor runs whole
    /// ([`ContributorReach::floor_stretch`]), or the most that ran any
    /// stretch of it.
    /// Per process, like `opportunities`, whose count is in the key.
    #[serde(skip)]
    floor_stretches: HashMap<FloorKey, FloorStretch>,
    /// Per-track [`track_portions`] results keyed by (activity id, interned
    /// cell set, lift-free keep ranges, projection, length bounds). Portions
    /// are computed per track independently, so on saturated ground a new
    /// activity leaves every existing track's entry valid and pays only for
    /// its own cut.
    /// Read only where `node_portions` misses.
    /// Not persisted: a memo whose rebuild after a restart costs under a
    /// tenth of a warm add's budget stays in memory for the process only.
    #[serde(skip)]
    track_portions: HashMap<TrackPortionKey, Vec<(usize, usize, f64)>>,
    /// [`process_cluster_with`] results keyed by the candidate's portion set,
    /// including refusals. The id is rewritten on every hit exactly as a
    /// miss would mint it, so numbering never depends on the cache.
    consensus: HashMap<ConsensusKey, Option<FrequentSection>>,
    /// The consensus medoid's pair scores, keyed by interned pass, so a
    /// consensus over a grown candidate scores only the pairs its
    /// comparison rule names for the first time.
    #[serde(default)]
    medoid: MedoidMemo,
    /// The render stage's expensive pure leaves, pass penalties and
    /// minority runs, keyed by the candidate's portion set, one
    /// `(activity, start, end, penalty, run)` row per portion.
    #[allow(clippy::type_complexity)]
    render: HashMap<RenderKey, Vec<(String, usize, usize, f64, f64)>>,
    /// Per-sample support of the passes the last fold and this one
    /// rendered, the parent counts a grown candidate's render raises
    /// instead of recounting (see [`render_leaf`]). Per process: a restart
    /// only falls back to the full scan.
    #[serde(skip)]
    supports: SupportMemo,
    /// Passes of each member track over a section's emitted line, the count
    /// [`reorient_portion_flags`] reads each row's direction from. Per process.
    #[serde(skip)]
    passes: PassMemo,
    /// Drawn-line recounts ([`super::portions::compute_portions_over`]) with the intersecting
    /// track ids they were computed over. Replayed while that population is
    /// unchanged: a track outside the line's padded bounds contributes
    /// nothing, so a distant new activity cannot change the count.
    drawn: HashMap<DrawnKey, HashMap<String, Vec<SectionPortion>>>,
    /// Per-track raw bounding box, pure per track: the pre-filter that
    /// spares a drawn line the point scan of every track in the cluster, and
    /// the gate [`rescue_confirmed`] runs its cross-track descent search
    /// behind.
    track_bounds: BoundsMemo,
    /// Clusters recomputed and member tracks fed to them over the cache's
    /// life, so a test can assert the scaling claim by work done rather than
    /// by wall-clock time. Built only with the `counters` feature.
    #[cfg(feature = "counters")]
    #[serde(skip)]
    recompute_work: (usize, usize),
    /// Matcher calls the descent rescue has made over the cache's life, the
    /// work counter for its memo. Built only with the `counters` feature.
    #[cfg(feature = "counters")]
    #[serde(skip)]
    rescue_matches: usize,
    /// Point-distance tests the render's minority runs have made over the
    /// cache's life, the work counter for [`LeafMemos::supports`]. Built
    /// only with the `counters` feature.
    #[cfg(feature = "counters")]
    #[serde(skip)]
    render_tests: usize,
}

/// What the descent rescue knows about one lift candidate span: the member
/// that came down it straight, if one has, and the sorted members tested and
/// found not to. The verdict stands while its rescuer is among the members
/// being rebuilt; otherwise the span is tested against every present member
/// outside `cleared`, which is the cold verdict because the test is pure per
/// pair.
#[derive(Clone, Default, Serialize, Deserialize)]
struct RescueVerdict {
    rescuer: Option<u32>,
    cleared: Vec<u32>,
}

/// Rescue verdicts by (interned track, span start, span end).
type RescueMemo = HashMap<(u32, usize, usize), RescueVerdict>;

/// Per-track lift candidate spans, each stamped with the stream it was
/// scanned from: the length where one covered every point, `None` where none
/// did, which is the state [`lift_spans_tuned`] reduces a ragged one to
/// itself. A track whose stamp disagrees is rescanned and replaces its entry,
/// so the memo holds one row per track rather than one per stream it has seen.
///
/// Every other leaf here keys on the activity id alone, because a track's
/// points are immutable per id and the holder drops the whole cache when they
/// change. A stream is held to that same contract but does not arrive with the
/// points: the ingest fetches streams in a second pass over the activities that
/// landed, and an upgraded install backfills them later still. Without the
/// stamp, the first fold after a stream arrives is answered from the untimed
/// verdict, and the cache that holds it outlives the process. The stamp is a
/// length and not a digest of the values because hashing every stream on every
/// rebuild costs more than the scan it saves, and because a stream that is
/// rewritten in place without dropping the cache would break this leaf exactly
/// as rewriting a track's points breaks the others.
type LiftMemo = HashMap<String, (Option<usize>, Vec<(usize, usize)>)>;

/// Keys interned to small numbers for a memo to file entries under.
///
/// A number is never handed out twice for the cache's life, sweeps included.
/// A sweep clears the table, and any memo that kept an entry under an old
/// number would otherwise read it for whichever set took that number next.
#[derive(Clone, Serialize, Deserialize)]
#[serde(bound(
    serialize = "K: Serialize",
    deserialize = "K: Deserialize<'de> + Eq + std::hash::Hash"
))]
struct Interned<K> {
    ids: HashMap<K, u32>,
    next: u32,
}

impl<K> Default for Interned<K> {
    fn default() -> Self {
        Self {
            ids: HashMap::new(),
            next: 0,
        }
    }
}

impl<K: Eq + std::hash::Hash> Interned<K> {
    /// The key's number, minted on first sight.
    fn id(&mut self, key: K) -> u32 {
        let next = &mut self.next;
        *self.ids.entry(key).or_insert_with(|| {
            let id = *next;
            *next += 1;
            id
        })
    }

    fn len(&self) -> usize {
        self.ids.len()
    }

    /// Forget every key, keeping the count so no number is reissued.
    fn clear(&mut self) {
        self.ids.clear();
    }
}

/// A raw bounding box: `(min_lat, max_lat, min_lng, max_lng)`, the same tuple
/// [`super::portions::track_bounds`] returns.
type Bbox = (f64, f64, f64, f64);

/// Per-track raw bounding box by activity id.
type BoundsMemo = HashMap<String, Bbox>;

/// Complete input fingerprint of one [`track_portions`] call: the activity,
/// the supernode's interned cell set, the track's lift-free keep ranges,
/// the projection, and the config fields the cut reads.
#[derive(Clone, PartialEq, Eq, Hash, Serialize, Deserialize)]
struct FootprintKey {
    track: u32,
    ref_lat_bits: u64,
    cell_size_bits: u64,
}

#[derive(Clone, PartialEq, Eq, Hash, Serialize, Deserialize)]
struct TrackPortionKey {
    track: u32,
    cells: u32,
    keep: Vec<(usize, usize)>,
    ref_lat_bits: u64,
    cell_size_bits: u64,
    min_len_bits: u64,
    max_len_bits: u64,
}

/// Memory bounds for the leaf memos, in entries. Blunt and exact: tripping
/// a cap clears the affected maps whole (one cold rebuild re-warms them),
/// never evicts selectively. An intern table clears with the maps keyed by
/// its numbers, whose entries no lookup can reach again.
const MEMO_CELL_SETS_CAP: usize = 20_000;
const MEMO_TRACK_PORTIONS_CAP: usize = 200_000;
const MEMO_CONSENSUS_CAP: usize = 10_000;
/// Medoid pair scores, 16 bytes a pair before the passes they name, so
/// about 4 MB at the cap.
const MEMO_MEDOID_PAIRS_CAP: usize = 200_000;
const MEMO_RENDER_CAP: usize = 10_000;
const MEMO_DRAWN_CAP: usize = 10_000;
const MEMO_COVERAGE_CAP: usize = 200_000;
const MEMO_UNIFY_CAP: usize = 200_000;
/// Member ids held across every rescue verdict's `cleared` list, 4 bytes each.
const MEMO_RESCUE_IDS_CAP: usize = 4_000_000;

/// Complete input fingerprint of one [`process_cluster_with`] call: the portion
/// set (activity id + range), the sport label baked into the id and the
/// section, and the config fields the consensus path reads.
#[derive(Clone, PartialEq, Eq, Hash, Serialize, Deserialize)]
struct ConsensusKey {
    portions: Vec<(u32, usize, usize)>,
    sport: String,
    proximity_bits: u64,
    min_activities: u32,
    max_len_bits: u64,
}

/// Complete input fingerprint of the render stage's pure leaves for one
/// candidate: the portion set plus the geometry constants the penalties and
/// minority runs read.
#[derive(Clone, PartialEq, Eq, Hash, Serialize, Deserialize)]
struct RenderKey {
    portions: Vec<(u32, usize, usize)>,
    ref_lat_bits: u64,
    cell_size_bits: u64,
}

/// Per-sample distinct-track support of each pass one render read, keyed
/// by the interned track and the pass's range.
type PassSupport = HashMap<(u32, usize, usize), Vec<u32>>;

/// The pass support of the candidates rendered in this fold and the last,
/// so its size is bounded by two folds' candidates. Every entry is pure in
/// its key, so a hit from either fold is exact.
#[derive(Clone, Default)]
struct SupportMemo {
    this_fold: HashMap<RenderKey, PassSupport>,
    last_fold: HashMap<RenderKey, PassSupport>,
}

impl SupportMemo {
    fn get(&self, key: &RenderKey) -> Option<&PassSupport> {
        self.this_fold.get(key).or_else(|| self.last_fold.get(key))
    }

    fn keep(&mut self, key: RenderKey, support: PassSupport) {
        if self.this_fold.len() < MEMO_RENDER_CAP {
            self.this_fold.insert(key, support);
        }
    }

    /// Carry a candidate the render memo answered into this fold, so a ride
    /// that grows it next fold still finds its parent.
    fn carry(&mut self, key: &RenderKey) {
        if !self.this_fold.contains_key(key)
            && let Some(v) = self.last_fold.remove(key)
        {
            self.keep(key.clone(), v);
        }
    }

    fn next_fold(&mut self) {
        self.last_fold = std::mem::take(&mut self.this_fold);
    }
}

/// Fingerprint of one drawn-line recount: the rendered pass's identity plus
/// the geometry constants the matcher reads. The value carries the sorted
/// intersecting-track population the result was computed over, so a hit is
/// declared only when that population is unchanged.
#[derive(Clone, PartialEq, Eq, Hash, Serialize, Deserialize)]
struct DrawnKey {
    render: (u32, usize, usize),
    proximity_bits: u64,
    cell_size_bits: u64,
}

impl Default for SectionEvidenceCache {
    fn default() -> Self {
        Self {
            version: EVIDENCE_CACHE_VERSION,
            sports: HashMap::new(),
            leaves: LeafMemos::default(),
        }
    }
}

impl SectionEvidenceCache {
    /// A fresh, empty cache at the current layout version.
    pub fn new() -> Self {
        Self::default()
    }

    /// True when the blob's layout matches this build. A mismatch means the
    /// persisted grid cannot be trusted and the caller should cold-rebatch.
    pub fn is_current(&self) -> bool {
        self.version == EVIDENCE_CACHE_VERSION
    }

    /// Clusters whose membership changed since they were last cut: the
    /// work a fold over this cache still owes, zero after a completed fold.
    pub fn dirty_clusters(&self) -> usize {
        self.sports
            .values()
            .map(|cs| cs.iter().filter(|c| c.dirty).count())
            .sum()
    }

    /// Member ids of the clusters recomputed since the last resolve step: what
    /// a fold's resolve reads beside the ids it routed. A checkpoint carries
    /// the mark, so a resumed fold reads the clusters its interrupted run cut.
    #[doc(hidden)]
    pub fn resolve_pending_members(&self) -> Vec<String> {
        let mut sports: Vec<&String> = self.sports.keys().collect();
        sports.sort_unstable();
        sports
            .into_iter()
            .flat_map(|s| self.sports[s].iter())
            .filter(|c| c.awaiting_resolve)
            .flat_map(|c| c.member_ids.iter().cloned())
            .collect()
    }

    /// The cache without its memos or grids: what a checkpoint persists
    /// mid-fold, small enough to write after every cluster. A fold resumed
    /// from it cuts exactly the clusters still marked dirty and rebuilds the
    /// memos as it goes.
    pub fn checkpoint(&self) -> SectionEvidenceCache {
        SectionEvidenceCache {
            version: self.version,
            sports: self
                .sports
                .iter()
                .map(|(sport, clusters)| {
                    (
                        sport.clone(),
                        clusters
                            .iter()
                            .map(|c| ClusterEvidence {
                                member_ids: c.member_ids.clone(),
                                member_bboxes: c.member_bboxes.clone(),
                                union_bbox: c.union_bbox,
                                ref_lat: c.ref_lat,
                                sections: c.sections.clone(),
                                grid: None,
                                dirty: c.dirty,
                                awaiting_resolve: c.awaiting_resolve,
                            })
                            .collect(),
                    )
                })
                .collect(),
            leaves: LeafMemos::default(),
        }
    }

    /// Every work counter the folds into this cache have advanced, read
    /// together so a gate compares counts rather than clocks.
    #[cfg(feature = "counters")]
    #[doc(hidden)]
    pub fn fold_work(&self) -> FoldWork {
        let l = &self.leaves;
        FoldWork {
            recomputes: l.recompute_work.0,
            members: l.recompute_work.1,
            rescue_matches: l.rescue_matches,
            render_tests: l.render_tests,
            direction_tracks: l.passes.counted,
        }
    }

    /// `(clusters recomputed, member tracks they held)` summed over every fold
    /// into this cache, for the cost gates.
    #[cfg(feature = "counters")]
    #[doc(hidden)]
    pub fn recompute_work(&self) -> (usize, usize) {
        let w = self.fold_work();
        (w.recomputes, w.members)
    }

    /// Point-distance tests the render's minority runs made over every fold
    /// into this cache, for the cost gates.
    #[cfg(feature = "counters")]
    #[doc(hidden)]
    pub fn render_tests(&self) -> usize {
        self.fold_work().render_tests
    }

    /// Entry count of each leaf memo a persist could carry, by field name,
    /// for the tests that pin which of them it does.
    #[cfg(feature = "synthetic")]
    #[doc(hidden)]
    pub fn memo_counts(&self) -> std::collections::BTreeMap<&'static str, usize> {
        let l = &self.leaves;
        [
            ("lift_candidates", l.lift_candidates.len()),
            ("rescues", l.rescues.len()),
            ("cell_sets", l.cell_sets.len()),
            ("footprints", l.footprints.len()),
            ("node_sets", l.node_sets.len()),
            ("node_portions", l.node_portions.len()),
            ("coverage", l.coverage.len()),
            ("unify", l.unify.len()),
            ("track_ids", l.track_ids.len()),
            ("defaults", l.defaults.len()),
            ("support_cells", l.support_cells.len()),
            ("end_clips", l.end_clips.len()),
            ("agreements", l.agreements.len()),
            ("pens", l.pens.len()),
            ("track_portions", l.track_portions.len()),
            ("consensus", l.consensus.len()),
            ("render", l.render.len()),
            ("drawn", l.drawn.len()),
            ("track_bounds", l.track_bounds.len()),
        ]
        .into_iter()
        .collect()
    }

    /// The cache as a build that also persisted the memos a restart rebuilds
    /// cheaply wrote it, for the tests that open a row such a build left.
    #[cfg(feature = "synthetic")]
    #[doc(hidden)]
    pub fn with_rebuildable_memos(&self) -> impl Serialize + '_ {
        #[derive(Serialize)]
        struct Cache<'a> {
            version: u32,
            sports: &'a HashMap<String, Vec<ClusterEvidence>>,
            leaves: Leaves<'a>,
        }
        #[derive(Serialize)]
        struct Leaves<'a> {
            #[serde(flatten)]
            persisted: &'a LeafMemos,
            cell_sets: &'a Interned<Vec<(Cell, bool)>>,
            track_portions: &'a HashMap<TrackPortionKey, Vec<(usize, usize, f64)>>,
            support_cells: &'a HashMap<SupportKey, Vec<Cell>>,
        }
        Cache {
            version: self.version,
            sports: &self.sports,
            leaves: Leaves {
                persisted: &self.leaves,
                cell_sets: &self.leaves.cell_sets,
                track_portions: &self.leaves.track_portions,
                support_cells: &self.leaves.support_cells,
            },
        }
    }

    /// Per-cluster `(sport, members, ref_lat, sections)` snapshot, for tests
    /// and diagnostics.
    #[doc(hidden)]
    pub fn debug_summary(&self) -> Vec<(String, usize, f64, usize)> {
        let mut sports: Vec<&String> = self.sports.keys().collect();
        sports.sort_unstable();
        let mut out = Vec::new();
        for s in sports {
            for c in &self.sports[s] {
                out.push((s.clone(), c.member_ids.len(), c.ref_lat, c.sections.len()));
            }
        }
        out
    }
}

/// One geographic cluster's evidence within a sport.
#[derive(Clone, Serialize, Deserialize)]
struct ClusterEvidence {
    /// Member activity ids in arrival order (also the track ordering a rebuild
    /// keys the grid by). Grows by append; a bridge concatenates the merged
    /// clusters' members.
    member_ids: Vec<String>,
    /// Per-member raw bbox `(lat0, lat1, lng0, lng1)`, parallel to `member_ids`.
    /// The routing/bridge relation pads these exactly as [`geo_clusters`] does.
    member_bboxes: Vec<(f64, f64, f64, f64)>,
    /// Union of the member bboxes: a routing pre-filter so a new activity far
    /// from this cluster is rejected in O(1) instead of scanning every member.
    union_bbox: (f64, f64, f64, f64),
    /// The reference latitude of the last rebuild (the batch's set-mean over the
    /// members). Informational; a rebuild recomputes it.
    ref_lat: f64,
    /// The cluster's last-emitted sections, reused verbatim whenever an add does
    /// not touch this cluster.
    sections: Vec<FrequentSection>,
    /// The coverage grid of the last rebuild, so the next one folds only the
    /// members it has not seen. In memory only: a loaded cache rebuilds it.
    #[serde(skip)]
    grid: Option<CoverageGrid>,
    /// Set whenever the membership changed this call (an add or a bridge merge)
    /// so the recompute pass rebuilds this cluster exactly ONCE over its FINAL
    /// membership, not once per new activity. Transient (never persisted): the
    /// recompute pass clears it before the call returns.
    #[serde(default)]
    dirty: bool,
    /// Set when the cluster is recomputed and cleared once the resolve step has
    /// read its members. Persisted in a checkpoint, so a fold resumed after an
    /// interruption still knows which clusters its earlier run cut; a cache
    /// written before the field existed reads as none awaiting.
    #[serde(default)]
    awaiting_resolve: bool,
}

impl ClusterEvidence {
    fn empty() -> Self {
        Self {
            member_ids: Vec::new(),
            member_bboxes: Vec::new(),
            union_bbox: (f64::MAX, f64::MIN, f64::MAX, f64::MIN),
            ref_lat: 0.0,
            sections: Vec::new(),
            grid: None,
            dirty: false,
            awaiting_resolve: false,
        }
    }

    /// Add a member, keeping the union bbox current and marking the cluster for
    /// recompute.
    fn push_member(&mut self, id: &str, bbox: (f64, f64, f64, f64)) {
        self.member_ids.push(id.to_string());
        self.member_bboxes.push(bbox);
        let u = &mut self.union_bbox;
        u.0 = u.0.min(bbox.0);
        u.1 = u.1.max(bbox.1);
        u.2 = u.2.min(bbox.2);
        u.3 = u.3.max(bbox.3);
        self.dirty = true;
    }

    /// South-west corner `(min lat, min lng)` over member boxes, the key
    /// [`geo_clusters`] sorts clusters by. Used to order clusters (and thus
    /// section ids) exactly as the batch does.
    fn sw_corner(&self) -> (f64, f64) {
        let mut sw = (f64::MAX, f64::MAX);
        for b in &self.member_bboxes {
            sw.0 = sw.0.min(b.0);
            sw.1 = sw.1.min(b.2);
        }
        sw
    }
}

/// Fold new activities into an existing Unified catalogue using the persisted
/// per-cluster evidence in `cache`. Order-free and equal to the
/// [`detect_sections`] batch over `pool` (same per-cluster
/// decomposition), so it converges at >= 0.95 ground overlap with identical
/// section count.
///
/// `pool` is the full accumulated pool (the new activities included) and is the
/// source of truth for every touched cluster's tracks; `new_activity_ids` names
/// the just-arrived entries, so only the clusters they touch are recomputed.
/// The delta ([`IncrementalResult`]) is computed against `existing`
/// exactly as the naive baseline does (ground overlap), so the two agree.
///
/// The cache is mutated in place: a touched cluster is rebuilt fresh from its
/// members and re-detected; untouched clusters keep their stored sections. A new
/// activity that bridges two clusters merges them and rebuilds the union (the
/// one genuinely global event, bounded by the merged size). The add cost is
/// therefore O(touched cluster), not O(whole pool) as the naive re-batch is.
///
/// `policy` controls what the fold may do to geometry the caller already
/// holds. Discovery is unchanged, pins never alter which ground the
/// evidence supports, only which cut is emitted for ground already spoken
/// for, so the catalogue under `SectionUpdatePolicy::default()` is the one
/// the batch-parity gates measure.
#[allow(clippy::too_many_arguments)]
pub fn detect_sections_incremental_cached_with_policy(
    cache: &mut SectionEvidenceCache,
    existing: &[FrequentSection],
    pool: &[(String, Vec<GpsPoint>)],
    new_activity_ids: &[&str],
    seconds: &[&[f64]],
    sport_types: &HashMap<String, String>,
    config: &SectionConfig,
    policy: &SectionUpdatePolicy,
) -> IncrementalResult {
    detect_sections_incremental_dated(
        cache,
        existing,
        pool,
        new_activity_ids,
        seconds,
        sport_types,
        &HashMap::new(),
        config,
        policy,
    )
}

/// [`detect_sections_incremental_cached_with_policy`] with
/// per-activity start times: the incremental twin of
/// [`detect_sections_dated`], so drip and batch count occasions
/// identically and the parity gates keep holding under dated corpora.
#[allow(clippy::too_many_arguments)]
pub fn detect_sections_incremental_dated(
    cache: &mut SectionEvidenceCache,
    existing: &[FrequentSection],
    pool: &[(String, Vec<GpsPoint>)],
    new_activity_ids: &[&str],
    seconds: &[&[f64]],
    sport_types: &HashMap<String, String>,
    start_epochs: &HashMap<String, i64>,
    config: &SectionConfig,
    policy: &SectionUpdatePolicy,
) -> IncrementalResult {
    match detect_sections_incremental_observed(
        cache,
        existing,
        pool,
        new_activity_ids,
        seconds,
        sport_types,
        start_epochs,
        config,
        policy,
        &mut |_, _, _| ControlFlow::Continue(()),
    ) {
        Ok(result) => result,
        Err(_) => unreachable!("an observer that never breaks cannot stop the fold"),
    }
}

/// A fold ended by its observer before every dirty cluster was cut.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FoldStopped {
    /// Clusters cut before the stop.
    pub done: usize,
    /// Dirty clusters the fold started with.
    pub total: usize,
}

/// [`detect_sections_incremental_dated`] that reports after each
/// cluster it cuts: `(done, total, cache)`, the cache as it stands with
/// that cluster clean. A caller persisting [`SectionEvidenceCache::checkpoint`]
/// there can resume a killed fold with no new activities and cut only
/// what is left.
///
/// `observe` returns [`ControlFlow::Break`] to stop the fold at that
/// boundary: no further cluster is cut, the catalogue is not assembled or
/// resolved, and the call returns [`FoldStopped`]. The cache stays as `observe`
/// last saw it, every cut cluster clean and the rest dirty, so
/// [`SectionEvidenceCache::checkpoint`] resumes from it. A fold whose observer
/// never breaks is unchanged.
#[allow(clippy::too_many_arguments)]
pub fn detect_sections_incremental_observed(
    cache: &mut SectionEvidenceCache,
    existing: &[FrequentSection],
    pool: &[(String, Vec<GpsPoint>)],
    new_activity_ids: &[&str],
    seconds: &[&[f64]],
    sport_types: &HashMap<String, String>,
    start_epochs: &HashMap<String, i64>,
    config: &SectionConfig,
    policy: &SectionUpdatePolicy,
    observe: &mut dyn FnMut(usize, usize, &SectionEvidenceCache) -> ControlFlow<()>,
) -> Result<IncrementalResult, FoldStopped> {
    if config.pool_sports {
        let pooled = pooled_sports(pool);
        let mut out = fold_by_sport(
            cache,
            existing,
            pool,
            new_activity_ids,
            seconds,
            &pooled,
            start_epochs,
            config,
            policy,
            observe,
        )?;
        relabel_sports(&mut out.catalogue, sport_types);
        relabel_sports(&mut out.added, sport_types);
        // `previous` on every delta, and every dissolved prior, came from
        // the caller already labelled.
        for c in out.changed.iter_mut().chain(out.held.iter_mut()) {
            relabel_sports(std::slice::from_mut(&mut c.current), sport_types);
        }
        return Ok(out);
    }
    fold_by_sport(
        cache,
        existing,
        pool,
        new_activity_ids,
        seconds,
        sport_types,
        start_epochs,
        config,
        policy,
        observe,
    )
}

#[allow(clippy::too_many_arguments)]
fn fold_by_sport(
    cache: &mut SectionEvidenceCache,
    existing: &[FrequentSection],
    pool: &[(String, Vec<GpsPoint>)],
    new_activity_ids: &[&str],
    seconds: &[&[f64]],
    sport_types: &HashMap<String, String>,
    start_epochs: &HashMap<String, i64>,
    config: &SectionConfig,
    policy: &SectionUpdatePolicy,
    observe: &mut dyn FnMut(usize, usize, &SectionEvidenceCache) -> ControlFlow<()>,
) -> Result<IncrementalResult, FoldStopped> {
    let tun = Tunables::DEFAULT;
    let cell_size = cluster_cell_size(config);

    // Pool lookup: id → (points, seconds). Empty slice when a stream is absent,
    // mirroring how the batch reads a missing `seconds` entry.
    let lookup: HashMap<&str, (&[GpsPoint], &[f64])> = pool
        .iter()
        .enumerate()
        .map(|(i, (id, pts))| {
            let secs: &[f64] = seconds.get(i).copied().unwrap_or(&[]);
            (id.as_str(), (pts.as_slice(), secs))
        })
        .collect();

    // Phase 1, ROUTE every new activity into its sport's clusters, marking each
    // touched cluster dirty. Routing stays per-id and ordered because routing a
    // later activity can bridge clusters an earlier one just formed. NO detection
    // runs here: only membership + bridges are updated.
    for &new_id in new_activity_ids {
        let Some((new_pts, _)) = lookup.get(new_id).copied() else {
            continue; // a named new id not present in the pool: nothing to route
        };
        let sport = sport_types
            .get(new_id)
            .map(|s| s.as_str())
            .unwrap_or("Unknown");
        route_only(cache, sport, new_id, new_pts, &tun);
    }

    // Phase 2, RECOMPUTE each touched cluster exactly ONCE, over its FINAL
    // membership. This is what makes a cold cache or a bulk window-expand O(sum
    // of touched clusters) = O(N), not the O(N²) of recomputing per new activity.
    // Recompute-once over the final membership equals the batch's per-cluster
    // detect, so `cached == batch` is preserved (the oracle guards it).
    let leaves = &mut cache.leaves;
    // Blunt cap sweeps: a full clear costs one cold rebuild and keeps every
    // hit exact. The intern table and its dependent keys clear together.
    if leaves.cell_sets.len() > MEMO_CELL_SETS_CAP
        || leaves.track_portions.len() > MEMO_TRACK_PORTIONS_CAP
    {
        leaves.cell_sets.clear();
        leaves.track_portions.clear();
        leaves.node_sets.clear();
        leaves.node_portions.clear();
        leaves.support_cells.clear();
        leaves.opportunities.clear();
    }
    if leaves.coverage.len() > MEMO_COVERAGE_CAP {
        leaves.coverage.clear();
    }
    if leaves.unify.len() > MEMO_UNIFY_CAP {
        leaves.unify.clear();
    }
    if leaves.support_cells.len() > MEMO_TRACK_PORTIONS_CAP {
        leaves.support_cells.clear();
    }
    if leaves.end_clips.len() > MEMO_UNIFY_CAP {
        leaves.end_clips.clear();
    }
    if leaves.agreements.len() > MEMO_UNIFY_CAP {
        leaves.agreements.clear();
    }
    if leaves.pens.len() > MEMO_TRACK_PORTIONS_CAP {
        leaves.pens.clear();
    }
    if leaves.consensus.len() > MEMO_CONSENSUS_CAP {
        leaves.consensus.clear();
    }
    leaves.medoid.sweep(MEMO_MEDOID_PAIRS_CAP);
    if leaves.render.len() > MEMO_RENDER_CAP {
        leaves.render.clear();
    }
    if leaves.drawn.len() > MEMO_DRAWN_CAP {
        leaves.drawn.clear();
    }
    leaves.supports.next_fold();
    leaves.passes.next_fold();
    let routed: HashSet<&str> = new_activity_ids.iter().copied().collect();
    if leaves
        .rescues
        .values()
        .map(|v| v.cleared.len() + 1)
        .sum::<usize>()
        > MEMO_RESCUE_IDS_CAP
    {
        leaves.rescues.clear();
    }
    // Each cluster is recomputed on its own. Boundary records are gathered
    // per sport in name order so the fold's report is order-free, each with
    // the cluster that cut it, whose section ids the assembly renumbers.
    let mut cut_records: Vec<((String, usize), Vec<BoundaryRecord>)> = Vec::new();
    let mut sport_names: Vec<String> = cache.sports.keys().cloned().collect();
    sport_names.sort_unstable();
    let total = cache.dirty_clusters();
    let mut done = 0usize;
    // Which clusters this call actually recomputed, since `dirty` is cleared as
    // each one finishes and the resolve step below needs to know afterwards.
    let mut recomputed: Vec<(String, usize)> = Vec::new();
    for sport in &sport_names {
        let n = cache.sports[sport].len();
        for ci in 0..n {
            if !cache.sports[sport][ci].dirty {
                continue;
            }
            recomputed.push((sport.clone(), ci));
            let records = recompute_cluster(
                &mut cache.sports.get_mut(sport).expect("sport just listed")[ci],
                sport,
                &lookup,
                config,
                cell_size,
                &tun,
                &mut cache.leaves,
                start_epochs,
                &routed,
            );
            cut_records.push(((sport.clone(), ci), records));
            let cluster = &mut cache.sports.get_mut(sport).expect("sport just listed")[ci];
            cluster.dirty = false;
            cluster.awaiting_resolve = true;
            done += 1;
            if observe(done, total, &*cache).is_break() {
                return Err(FoldStopped { done, total });
            }
        }
    }

    // Assemble the catalogue from every cluster, renumbering section ids
    // per-sport in SW-corner cluster order so they match the batch's scheme,
    // then resolve it against what the caller holds. The pairing inside
    // `resolve_fold` is bbox-gated, so the delta cost tracks the CHANGED
    // ground rather than the whole (growing) catalogue.
    let t_assemble = web_time::Instant::now();
    let (assembled, renamed) = assemble_catalogue(cache);
    let boundaries = cut_records
        .into_iter()
        .flat_map(|(cluster, mut records)| {
            let ids = renamed.get(&cluster);
            for r in &mut records {
                r.section_ids = r
                    .section_ids
                    .iter()
                    .filter_map(|id| ids?.get(id).cloned())
                    .collect();
            }
            records
        })
        .collect();
    phase!("assemble", t_assemble);
    // The resolve step reads the members of every cluster recomputed since the
    // last resolve, not only this call's: a fold resumed from a checkpoint finds
    // the clusters it cut before the checkpoint already clean, and `dirty` no
    // longer names them, so the mark that outlives the checkpoint does.
    // Built against the pool rather than filtered out of `lookup`, so a loader
    // that decodes on demand has a set to decode and not a map to shrink.
    let wanted = tracks_the_resolve_reads(
        new_activity_ids,
        sport_names
            .iter()
            .flat_map(|sport| cache.sports[sport].iter())
            .filter(|c| c.awaiting_resolve)
            .flat_map(|c| c.member_ids.iter().map(String::as_str)),
    );
    if std::env::var("TRACEMATCH_RESOLVE_SET_REPORT").is_ok() {
        eprintln!(
            "resolve set: {} of pool {} ({} clusters recomputed)",
            wanted.len(),
            pool.len(),
            recomputed.len()
        );
    }
    let resolve_tracks: HashMap<&str, (&[GpsPoint], &[f64])> = pool
        .iter()
        .enumerate()
        .filter(|(_, (id, _))| wanted.contains(id.as_str()))
        .map(|(i, (id, pts))| {
            let secs: &[f64] = seconds.get(i).copied().unwrap_or(&[]);
            (id.as_str(), (pts.as_slice(), secs))
        })
        .collect();
    let t_resolve = web_time::Instant::now();
    let out = resolve_fold(
        assembled,
        boundaries,
        existing,
        policy,
        config,
        &resolve_tracks,
        ResolveMemos {
            coverage: &mut cache.leaves.coverage,
            passes: &mut cache.leaves.passes,
        },
    );
    phase!("resolve", t_resolve);
    // Clearing a flag on every cluster does not depend on the order they are visited in.
    #[allow(clippy::iter_over_hash_type)]
    for clusters in cache.sports.values_mut() {
        for c in clusters.iter_mut() {
            c.awaiting_resolve = false;
        }
    }
    Ok(out)
}

/// Pad a raw bbox by half `gap_m`, exactly as [`geo_clusters`] does (longitude
/// scaled by the box's own mid-latitude cosine).
fn pad_bbox(bb: (f64, f64, f64, f64), gap_m: f64) -> (f64, f64, f64, f64) {
    let pad_lat = gap_m * 0.5 / M_PER_DEG_LAT;
    let mid = ((bb.0 + bb.1) * 0.5).to_radians();
    let pad_lng = gap_m * 0.5 / (M_PER_DEG_LNG_EQUATOR * mid.cos().abs().max(0.01));
    (
        bb.0 - pad_lat,
        bb.1 + pad_lat,
        bb.2 - pad_lng,
        bb.3 + pad_lng,
    )
}

/// Two padded boxes overlap: the [`geo_clusters`] union relation.
fn boxes_overlap(a: (f64, f64, f64, f64), b: (f64, f64, f64, f64)) -> bool {
    a.0 <= b.1 && b.0 <= a.1 && a.2 <= b.3 && b.2 <= a.3
}

/// Route a new activity into the cache's clusters (Phase 1): append it to the
/// single cluster it touches, seed a new singleton if it touches none, or bridge
/// (merge) the clusters it connects. Marks every touched cluster dirty and does
/// NOT recompute, the recompute pass does that once, after all routing.
/// The bboxes the routing relation compares, per cluster, and nothing else.
///
/// A caller that wants to know what routing WOULD do, before deciding which
/// tracks to load, needs these three fields and no track but the new one. It
/// must not clone the cache to get them: a cluster also carries its
/// last-emitted [`FrequentSection`]s with their polylines, so a clone copies the
/// whole catalogue to read three numbers.
pub struct ClusterFootprint {
    /// Member activity ids in arrival order, the set a recompute will read.
    pub member_ids: Vec<String>,
    /// Per-member raw bbox, parallel to `member_ids`.
    pub member_bboxes: Vec<(f64, f64, f64, f64)>,
    /// Union of the member bboxes, the O(1) pre-filter.
    pub union_bbox: (f64, f64, f64, f64),
}

/// Which clusters an activity's bbox routes into, decided and nothing changed.
///
/// This is the whole of `route_only`'s decision, lifted so it can be asked
/// rather than only done. The indices are into `clusters`, in ascending order:
/// none means a fresh cluster, one means a join, more than one means a bridge
/// that will merge them all.
///
/// **The `clusters` slice has to be the sport bucket the fold will use.** Under
/// [`SectionConfig::pool_sports`], which is the default, every track is
/// relabelled [`POOLED_SPORT`] before the cache is touched, so a caller that
/// looks up the activity's own sport finds an empty bucket, is told "a fresh
/// cluster", and concludes a detect needs one track when it needs the library.
/// That is an answer wrong in the direction that makes `recompute_cluster`'s
/// `lookup[id.as_str()]` panic.
pub fn clusters_touched_by(
    clusters: &[ClusterFootprint],
    new_bbox: (f64, f64, f64, f64),
    gap_m: f64,
) -> Vec<usize> {
    let new_padded = pad_bbox(new_bbox, gap_m);
    clusters
        .iter()
        .enumerate()
        .filter(|(_, c)| {
            // Union-bbox pre-filter rejects a far cluster in O(1); only a cluster
            // the activity might actually join pays the per-member scan.
            boxes_overlap(new_padded, pad_bbox(c.union_bbox, gap_m))
                && c.member_bboxes
                    .iter()
                    .any(|&m| boxes_overlap(new_padded, pad_bbox(m, gap_m)))
        })
        .map(|(i, _)| i)
        .collect()
}

/// The bbox of a track, for a caller planning a route without a cache.
pub fn bbox_of(points: &[GpsPoint]) -> (f64, f64, f64, f64) {
    super::portions::track_bounds(points)
}

/// The cluster gap the fold routes with, so a caller planning a pool pads the
/// same way rather than guessing.
pub const CLUSTER_GAP_M: f64 = Tunables::DEFAULT.cluster_gap_m;

/// The activities a fold has to be given, decided from the cache's footprints
/// before a single track is read.
///
/// Phase one routes on the new ids alone, phase two recomputes only a dirty
/// cluster and reads only that cluster's own `member_ids`, and phase three
/// tolerates an id it cannot find. So the honest pool is the new ids plus every
/// member of every cluster they route into, and everything else in the library
/// is a track loaded and decoded for nothing.
///
/// Answering **short** is the failure that matters: `recompute_cluster` indexes
/// its members with a hard lookup, so a member left out is a panic rather than
/// a worse catalogue. Each new id is routed independently and the results
/// unioned, which is a safe superset: a cluster a new id creates holds only
/// that id, and a bridge routes into every cluster it bridges.
///
/// An empty `clusters` is a cold cache, where the answer is the new ids, which
/// on a cold cache is the whole pool. That is the shape that makes a restart
/// self-heal.
pub fn pool_for_fold(
    clusters: &[ClusterFootprint],
    new: &[(String, Bbox)],
) -> std::collections::BTreeSet<String> {
    // Ordered, not hashed: a detection input is ordered so the output cannot
    // depend on which way a hash happened to fall.
    let mut pool: std::collections::BTreeSet<String> = std::collections::BTreeSet::new();
    for (id, bbox) in new {
        pool.insert(id.clone());
        for index in clusters_touched_by(clusters, *bbox, CLUSTER_GAP_M) {
            pool.extend(clusters[index].member_ids.iter().cloned());
        }
    }
    pool
}

impl SectionEvidenceCache {
    /// The routing footprints of one sport bucket, in cluster order.
    ///
    /// Empty for a sport the cache has never seen, which is the honest answer:
    /// the first activity of a sport routes into a cluster that does not exist
    /// yet. Pass [`POOLED_SPORT`] under `pool_sports`.
    pub fn cluster_footprints(&self, sport: &str) -> Vec<ClusterFootprint> {
        self.sports
            .get(sport)
            .map(|clusters| {
                clusters
                    .iter()
                    .map(|c| ClusterFootprint {
                        member_ids: c.member_ids.clone(),
                        member_bboxes: c.member_bboxes.clone(),
                        union_bbox: c.union_bbox,
                    })
                    .collect()
            })
            .unwrap_or_default()
    }
}

fn route_only(
    cache: &mut SectionEvidenceCache,
    sport: &str,
    new_id: &str,
    new_pts: &[GpsPoint],
    tun: &Tunables,
) {
    let gap = tun.cluster_gap_m;
    let new_bbox = super::portions::track_bounds(new_pts);

    let clusters = cache.sports.entry(sport.to_string()).or_default();
    // The decision is `clusters_touched_by` and nothing else, so a caller that
    // asks it beforehand gets exactly what happens here.
    let footprints: Vec<ClusterFootprint> = clusters
        .iter()
        .map(|c| ClusterFootprint {
            member_ids: Vec::new(),
            member_bboxes: c.member_bboxes.clone(),
            union_bbox: c.union_bbox,
        })
        .collect();
    let touched = clusters_touched_by(&footprints, new_bbox, gap);

    match touched.as_slice() {
        [] => {
            let mut c = ClusterEvidence::empty();
            c.push_member(new_id, new_bbox);
            clusters.push(c);
        }
        [i] => {
            clusters[*i].push_member(new_id, new_bbox);
        }
        _ => bridge_only(clusters, &touched, new_id, new_bbox),
    }
}

/// Merge every cluster a bridging activity touches, plus the activity itself,
/// into one cluster (marked dirty). The connected-component result matches the
/// batch's [`geo_clusters`] union-find. Bounded by the merged size, and rare (a
/// genuinely new connecting route). The recompute pass rebuilds the union once.
fn bridge_only(
    clusters: &mut Vec<ClusterEvidence>,
    touched: &[usize],
    new_id: &str,
    new_bbox: (f64, f64, f64, f64),
) {
    // Remove touched clusters high-index first so earlier indices stay valid,
    // then restore ascending order so members keep their arrival sequence.
    let mut desc = touched.to_vec();
    desc.sort_unstable_by(|a, b| b.cmp(a));
    let mut removed: Vec<ClusterEvidence> = desc.iter().map(|&i| clusters.remove(i)).collect();
    removed.reverse();

    let mut merged = ClusterEvidence::empty();
    for c in removed {
        for (id, bbox) in c.member_ids.iter().zip(&c.member_bboxes) {
            merged.push_member(id, *bbox);
        }
    }
    merged.push_member(new_id, new_bbox);
    clusters.push(merged);
}

/// Rebuild one cluster's coverage grid over its current members and re-run
/// detection, storing the fresh catalogue. This is exactly the batch's
/// per-cluster computation ([`build_coverage_grid`] +
/// [`detect_for_cluster_with_grid`]), so the cluster's sections equal what the
/// batch would emit for it. Below `min_activities` the cluster emits nothing,
/// matching the batch's per-cluster gate.
#[allow(clippy::too_many_arguments)]
fn recompute_cluster(
    cluster: &mut ClusterEvidence,
    sport: &str,
    lookup: &HashMap<&str, (&[GpsPoint], &[f64])>,
    config: &SectionConfig,
    cell_size: f64,
    tun: &Tunables,
    leaves: &mut LeafMemos,
    starts: &HashMap<String, i64>,
    routed: &HashSet<&str>,
) -> Vec<BoundaryRecord> {
    #[cfg(feature = "counters")]
    {
        leaves.recompute_work.0 += 1;
        leaves.recompute_work.1 += cluster.member_ids.len();
    }
    if cluster.member_ids.len() < config.min_activities as usize {
        cluster.sections.clear();
        return Vec::new();
    }

    let members = std::mem::take(&mut cluster.member_ids);
    let sport_tracks: Vec<(&str, &[GpsPoint])> = members
        .iter()
        .map(|id| (id.as_str(), lookup[id.as_str()].0))
        .collect();
    let sport_seconds: Vec<&[f64]> = members.iter().map(|id| lookup[id.as_str()].1).collect();

    let t_grid = web_time::Instant::now();
    let coverage = build_coverage_grid_from(
        cluster.grid.take(),
        &sport_tracks,
        &sport_seconds,
        cell_size,
        tun,
        leaves,
    );
    phase!("grid", t_grid);
    let ref_lat = coverage.ref_lat;
    let mut idx = 0usize;
    let mut records = Vec::new();
    let t_detect = web_time::Instant::now();
    let sections = detect_for_cluster_with_grid(
        sport,
        &sport_tracks,
        &coverage,
        cell_size,
        config,
        tun,
        &mut idx,
        &mut records,
        leaves,
        starts,
        routed,
    );

    phase!("detect", t_detect);
    cluster.member_ids = members;
    cluster.ref_lat = ref_lat;
    cluster.sections = sections;
    cluster.grid = Some(coverage);
    records
}

/// Each (sport, cluster index) with the catalogue id of every section id its
/// own cut minted.
type AssembledIds = HashMap<(String, usize), HashMap<String, String>>;

/// Concatenate every cluster's sections into the full catalogue, renumbering
/// ids per sport in SW-corner cluster order so a cached catalogue carries the
/// same `sec_<sport>_<n>` ids the batch would assign for the same ground.
/// Returns the renumbering beside it, so a record naming a section by the
/// id its cluster's cut gave it can be named by the catalogue's.
fn assemble_catalogue(cache: &SectionEvidenceCache) -> (Vec<FrequentSection>, AssembledIds) {
    let mut out = Vec::new();
    let mut renamed: AssembledIds = HashMap::new();
    let mut sports: Vec<&String> = cache.sports.keys().collect();
    sports.sort_unstable();
    for sport in sports {
        let clusters = &cache.sports[sport];
        let mut order: Vec<usize> = (0..clusters.len()).collect();
        order.sort_by(|&a, &b| {
            let sa = clusters[a].sw_corner();
            let sb = clusters[b].sw_corner();
            sa.0.total_cmp(&sb.0).then(sa.1.total_cmp(&sb.1))
        });
        let mut idx = 0usize;
        let lower = sport.to_lowercase();
        for &ci in &order {
            let ids = renamed.entry((sport.clone(), ci)).or_default();
            for s in &clusters[ci].sections {
                let mut s = s.clone();
                let id = format!("sec_{lower}_{idx}");
                ids.insert(std::mem::replace(&mut s.id, id.clone()), id);
                idx += 1;
                out.push(s);
            }
        }
    }
    (out, renamed)
}

/// Minimum visits required based on section length and dataset size.
/// Shorter sections need more visits. Larger datasets use slightly higher
/// thresholds to avoid drowning in noise, but the bonus is intentionally
/// modest so a user with 500 activities doesn't have all their valid
/// sections filtered away.
pub fn required_visits_for_length(distance_meters: f64, total_activities: usize) -> u32 {
    // Softened from the 43a39da bonus of (0 / +1 / +2): the +2 tier was
    // filtering out genuine sections for users with many activities. The
    // base thresholds (2-6) already encode noise rejection per length tier.
    let bonus: u32 = match total_activities {
        0..=200 => 0,
        _ => 1,
    };

    let base = match distance_meters {
        d if d < 200.0 => 6,
        d if d < 400.0 => 4,
        d if d < 800.0 => 3,
        _ => 2,
    };

    base + bonus
}

/// Scenario: the fold resolves a catalogue in which most sections belong to
/// clusters it did not touch, and the tracks behind those sections are not
/// decoded.
///
/// Expected behaviour: the set the resolve step asks for is exactly the
/// activities routed this call plus the members of the clusters recomputed, and a
/// portion whose track is not in it keeps the direction an earlier call settled
/// rather than losing it.
/// Scenario: a loader has to decide which tracks to read before the fold routes,
/// so it asks the routing relation what it would do.
///
/// Expected behaviour: the answer it gets is exactly what routing then does, for
/// a join, a fresh cluster and a bridge, and the sport bucket it asks about is
/// the one the fold will use.
#[cfg(test)]
mod planning_a_route {
    use super::*;

    fn track(lat: f64, lng: f64) -> Vec<GpsPoint> {
        (0..20)
            .map(|i| GpsPoint::new(lat + f64::from(i) * 0.0005, lng))
            .collect()
    }

    /// Far enough apart that a 50 km pad cannot bridge them.
    const HOME: (f64, f64) = (46.0, 7.0);
    const AWAY: (f64, f64) = (49.0, 7.0);

    fn routed(ids: &[(&str, (f64, f64))]) -> SectionEvidenceCache {
        let mut cache = SectionEvidenceCache::new();
        let tun = Tunables::DEFAULT;
        for (id, (lat, lng)) in ids {
            route_only(&mut cache, POOLED_SPORT, id, &track(*lat, *lng), &tun);
        }
        cache
    }

    fn plan(cache: &SectionEvidenceCache, at: (f64, f64)) -> Vec<usize> {
        clusters_touched_by(
            &cache.cluster_footprints(POOLED_SPORT),
            bbox_of(&track(at.0, at.1)),
            Tunables::DEFAULT.cluster_gap_m,
        )
    }

    #[test]
    fn a_repeat_of_a_known_route_plans_the_cluster_it_will_join() {
        let cache = routed(&[("a1", HOME), ("a2", HOME), ("a3", AWAY)]);

        let planned = plan(&cache, HOME);

        assert_eq!(planned.len(), 1, "one cluster, not both: {planned:?}");
        let footprints = cache.cluster_footprints(POOLED_SPORT);
        assert_eq!(
            footprints[planned[0]].member_ids,
            vec!["a1".to_string(), "a2".to_string()],
            "the plan names the members a recompute will read"
        );
    }

    #[test]
    fn a_ride_in_new_country_plans_no_cluster_at_all() {
        let cache = routed(&[("a1", HOME), ("a2", HOME)]);

        assert!(
            plan(&cache, AWAY).is_empty(),
            "a fresh cluster reads no existing track"
        );
    }

    #[test]
    fn a_bridging_ride_plans_every_cluster_it_will_merge() {
        let cache = routed(&[("a1", HOME), ("a2", AWAY)]);

        // A track spanning both areas overlaps each of them.
        let spanning: Vec<GpsPoint> = (0..200)
            .map(|i| GpsPoint::new(HOME.0 + f64::from(i) * 0.02, 7.0))
            .collect();
        let planned = clusters_touched_by(
            &cache.cluster_footprints(POOLED_SPORT),
            bbox_of(&spanning),
            Tunables::DEFAULT.cluster_gap_m,
        );

        assert_eq!(planned.len(), 2, "a bridge reads both sides: {planned:?}");
    }

    #[test]
    fn the_plan_is_what_routing_then_does() {
        let mut cache = routed(&[("a1", HOME), ("a2", HOME), ("a3", AWAY)]);
        // `dirty` is sticky until a recompute clears it, so every cluster these
        // routes created still carries it. Settle them the way the recompute pass
        // does, or this reads every cluster as touched. A loader planning a load
        // must take the plan's own indices for the same reason: `dirty` on a cache
        // that has not been recomputed says nothing about this call.
        for clusters in cache.sports.values_mut() {
            for c in clusters.iter_mut() {
                c.dirty = false;
            }
        }
        let planned = plan(&cache, HOME);
        let expected: Vec<String> = cache.cluster_footprints(POOLED_SPORT)[planned[0]]
            .member_ids
            .clone();

        route_only(
            &mut cache,
            POOLED_SPORT,
            "a4",
            &track(HOME.0, HOME.1),
            &Tunables::DEFAULT,
        );

        let dirty: Vec<Vec<String>> = cache.sports[POOLED_SPORT]
            .iter()
            .filter(|c| c.dirty)
            .map(|c| {
                c.member_ids
                    .iter()
                    .filter(|id| id.as_str() != "a4")
                    .cloned()
                    .collect()
            })
            .collect();

        assert_eq!(
            dirty,
            vec![expected],
            "exactly the cluster the plan named went dirty"
        );
    }

    /// The mistake that reports a plan of one track against a whole library. A
    /// pooled cache has no bucket under a real sport name, so asking about one
    /// says "fresh cluster" and a loader that believes it starves
    /// `recompute_cluster`, which hard-indexes its members.
    #[test]
    fn asking_about_the_wrong_sport_bucket_under_pooling_reads_as_a_fresh_cluster() {
        let cache = routed(&[("a1", HOME), ("a2", HOME)]);

        assert!(
            cache.cluster_footprints("Ride").is_empty(),
            "a pooled cache holds nothing under a real sport name"
        );
        assert!(
            !cache.cluster_footprints(POOLED_SPORT).is_empty(),
            "and everything under the pooled one"
        );
        assert!(
            SectionConfig::default().pool_sports,
            "pooling is the default"
        );
    }
}

#[cfg(test)]
mod resolve_track_requirement {
    use super::*;

    /// The one section shape this module needs, spelled out because
    /// `FrequentSection` has no `Default` and the fields the test cares about are
    /// the polyline and the portions.
    fn section_for_direction_test(
        polyline: Vec<GpsPoint>,
        portions: Vec<SectionPortion>,
    ) -> FrequentSection {
        let distance_meters = crate::matching::calculate_route_distance(&polyline);
        FrequentSection {
            id: "sec".to_string(),
            name: None,
            sport_type: "All".to_string(),
            polyline,
            representative_activity_id: "absent".to_string(),
            representative_range: None,
            representative_reversed: false,
            activity_ids: vec!["absent".to_string()],
            activity_portions: portions,
            visit_count: 1,
            distance_meters,
            activity_traces: HashMap::new(),
            confidence: 1.0,
            observation_count: 1,
            average_spread: 0.0,
            point_density: Vec::new(),
            scale: None,
            is_user_defined: false,
            stability: 1.0,
            elevation_gain_m: None,
            avg_grade_percent: None,
            version: 1,
            updated_at: None,
            created_at: None,
            enrichment: Default::default(),
            rank: None,
        }
    }

    #[test]
    fn the_set_is_the_routed_ids_plus_the_recomputed_members() {
        let wanted = tracks_the_resolve_reads(&["a9"], ["a1", "a2", "a9"].into_iter());

        assert_eq!(
            wanted.iter().copied().collect::<Vec<_>>(),
            vec!["a1", "a2", "a9"],
            "the new id is in it once, not twice"
        );
    }

    #[test]
    fn a_routed_id_with_no_cluster_yet_is_still_asked_for() {
        // The first activity of a new sport routes into a cluster too small to
        // recompute, so it appears in no member list and the resolve still needs
        // its track.
        let wanted = tracks_the_resolve_reads(&["a9"], std::iter::empty());

        assert!(wanted.contains("a9"));
        assert_eq!(wanted.len(), 1);
    }

    #[test]
    fn nothing_routed_and_nothing_recomputed_asks_for_nothing() {
        assert!(tracks_the_resolve_reads(&[], std::iter::empty()).is_empty());
    }

    /// The property the narrowing rests on: an absent track leaves the portion's
    /// stored direction alone. If this ever became a reset to `Same`, narrowing
    /// the set would silently reorient every untouched section.
    #[test]
    fn an_absent_track_leaves_the_stored_direction_alone() {
        let polyline: Vec<GpsPoint> = (0..40)
            .map(|i| GpsPoint::new(46.0 + f64::from(i) * 0.0005, 7.0))
            .collect();
        let mut sections = vec![section_for_direction_test(
            polyline,
            vec![SectionPortion {
                activity_id: "absent".to_string(),
                start_index: 0,
                end_index: 30,
                distance_meters: 800.0,
                direction: crate::Direction::Reverse,
            }],
        )];

        reorient_portion_flags(
            &mut sections,
            &HashMap::new(),
            &SectionConfig::default(),
            &mut PassMemo::default(),
        );

        assert_eq!(
            sections[0].activity_portions[0].direction,
            crate::Direction::Reverse,
            "an absent track must not reset the direction"
        );
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn a_short_line_mostly_its_own_ground_is_not_a_backoff_duplicate() {
        // 184 m line, 40 m of it on accepted ground, 144 m fresh.
        assert!(!render_is_duplicate(true, 144.0, 184.0, 150.0));
    }

    #[test]
    fn a_short_line_mostly_represented_is_a_backoff_duplicate() {
        assert!(render_is_duplicate(true, 60.0, 184.0, 150.0));
    }

    #[test]
    fn a_long_line_is_held_to_the_fixed_minimum() {
        assert!(render_is_duplicate(true, 149.0, 900.0, 150.0));
        assert!(!render_is_duplicate(true, 150.0, 900.0, 150.0));
    }

    #[test]
    fn a_line_touching_nothing_is_never_a_duplicate() {
        assert!(!render_is_duplicate(false, 0.0, 184.0, 150.0));
    }

    use super::*;

    fn winding_line(points: usize) -> Vec<GpsPoint> {
        let (mut lat, mut lng, mut heading) = (46.2_f64, 7.35_f64, 0.3_f64);
        let mut s = 7_u64;
        (0..points)
            .map(|_| {
                s = s
                    .wrapping_mul(6364136223846793005)
                    .wrapping_add(1442695040888963407);
                heading += ((s >> 33) as f64 / f64::from(u32::MAX) - 0.5) * 0.3;
                lat += 8.0 * heading.cos() / M_PER_DEG_LAT;
                lng += 8.0 * heading.sin() / (M_PER_DEG_LNG_EQUATOR * lat.to_radians().cos());
                GpsPoint::new(lat, lng)
            })
            .collect()
    }

    /// Whether `q` lies within `cell_m` of any segment, measuring every one.
    fn near_by_every_segment(index: &SegmentIndex, q: (f64, f64)) -> bool {
        index.segments.iter().any(|&(a, b)| {
            let (sx, sy) = (b.0 - a.0, b.1 - a.1);
            let l2 = sx * sx + sy * sy;
            let f = if l2 > 0.0 {
                (((q.0 - a.0) * sx + (q.1 - a.1) * sy) / l2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            f64::hypot(q.0 - (a.0 + sx * f), q.1 - (a.1 + sy * f)) <= index.cell_m
        })
    }

    /// Scenario: points on a winding line, beside it, and at, just inside and
    /// just outside the tolerance from it.
    ///
    /// Expected behaviour: the index answers exactly as measuring every
    /// segment does, the edge of the tolerance included.
    #[test]
    fn segment_index_near_matches_measuring_every_segment() {
        let line = winding_line(400);
        let tol = 12.0;
        let index = SegmentIndex::new(&line, line[0].latitude, tol);
        let mut checked = 0;
        for w in line.windows(2) {
            let (a, b) = (index.xy(&w[0]), index.xy(&w[1]));
            let (mx, my) = ((a.0 + b.0) / 2.0, (a.1 + b.1) / 2.0);
            let len = f64::hypot(b.0 - a.0, b.1 - a.1);
            let (nx, ny) = (-(b.1 - a.1) / len, (b.0 - a.0) / len);
            for d in [
                0.0,
                3.0,
                tol * (1.0 - 1e-12),
                tol,
                tol * (1.0 + 1e-12),
                tol * 1.5,
                tol * 2.5,
            ] {
                for side in [-1.0, 1.0] {
                    let q = (mx + side * d * nx, my + side * d * ny);
                    let p = GpsPoint::new(q.1 / index.m_lat, q.0 / index.m_lng);
                    let q = index.xy(&p);
                    assert_eq!(
                        index.near(&p),
                        near_by_every_segment(&index, q),
                        "offset {d} m"
                    );
                    checked += 1;
                }
            }
        }
        assert!(checked > 5000);
    }

    /// Scenario: a ride that runs the line, each point within a metre of it.
    ///
    /// Expected behaviour: each point settles in its own cell, so the index
    /// measures a handful of segments for it, not the whole block's.
    #[cfg(feature = "counters")]
    #[test]
    fn a_point_on_the_line_settles_in_its_own_cell() {
        let line = winding_line(2000);
        let index = SegmentIndex::new(&line, line[0].latitude, 12.0);
        NEAR_SEGMENT_TESTS.with(|n| n.set(0));
        for p in &line {
            assert!(index.near(p));
        }
        let per_point = NEAR_SEGMENT_TESTS.with(std::cell::Cell::get) as f64 / line.len() as f64;
        assert!(per_point < 10.0, "{per_point:.1} segments measured a point");
    }

    /// The splitter as it ran when every point of the previous pass was
    /// probed for each resumed stretch.
    fn simple_pass_ranges_by_full_probe(
        pts: &[GpsPoint],
        fine: &CellGrid,
        tun: &Tunables,
    ) -> Vec<(usize, usize)> {
        let ref_lat = pts.iter().map(|p| p.latitude).fold(f64::MIN, f64::max);
        let mut out: Vec<(usize, usize)> = Vec::new();
        let mut visited = CellMap::default();
        let mut base = 0usize;
        while base + 1 < pts.len() {
            let (s, e) = simple_pass_range(&pts[base..], fine, tun, &mut visited);
            if e <= s + 1 {
                break;
            }
            let next = (base + s, base + e);
            match out.last_mut() {
                Some(prev) => {
                    let reach = RunReach::new(&pts[next.0..next.1], ref_lat, GROUND_TOL_M);
                    let prev_pts = &pts[prev.0..prev.1];
                    let covered = prev_pts.iter().filter(|p| reach.near(p)).count();
                    if 2 * covered >= prev_pts.len() {
                        out.push(next);
                    } else {
                        prev.1 = next.1;
                    }
                }
                None => out.push(next),
            }
            base += e;
        }
        out
    }

    /// A long ride of straight legs with a short sharp spur every few
    /// hundred metres, which the splitter cuts and rejoins, plus a return
    /// leg now and then that it keeps.
    fn ride_with_false_cuts(spurs: usize, seed: u64) -> Vec<GpsPoint> {
        let mut state = seed
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        let mut next = move |n: u64| {
            state = state
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            (state >> 33) % n
        };
        let (mut x, mut y) = (0.0_f64, 0.0_f64);
        let mut corners = vec![(x, y)];
        for k in 0..spurs {
            let leg = 150.0 + next(200) as f64;
            let rise = (next(60) as f64) - 30.0;
            x += leg;
            y += rise;
            corners.push((x, y));
            let spur = 20.0 + next(40) as f64;
            corners.push((x + spur, y + 15.0));
            corners.push((x + 5.0, y + 2.0));
            if k % 25 == 24 {
                // A return along the ground just ridden.
                let back = corners[corners.len() - 40.min(corners.len() - 1)];
                corners.push((back.0, back.1 + 8.0));
                corners.push((x + 5.0, y + 8.0));
            }
        }
        sampled(&corners)
    }

    /// Scenario: rides with many cuts the splitter rejoins and some it
    /// keeps.
    /// Expected behaviour: probing only the previous pass's points that a
    /// resumed stretch can reach leaves every range as probing them all did.
    #[test]
    fn candidate_probing_keeps_every_range() {
        let line = sampled(&[(0.0, 0.0), (500.0, 0.0)]);
        let matcher = LineMatcher::new(&line, &SectionConfig::default());
        let mut kept = 0;
        let mut rejoined = 0;
        for seed in 0..12 {
            let track = ride_with_false_cuts(60 + 10 * seed as usize, seed);
            let got = simple_pass_ranges(&track, &matcher.pass_grid, &Tunables::DEFAULT);
            let want =
                simple_pass_ranges_by_full_probe(&track, &matcher.pass_grid, &Tunables::DEFAULT);
            assert_eq!(got, want, "seed {seed}");
            kept += got.len();
            rejoined += 1;
        }
        assert!(kept > 12 && rejoined == 12);
    }

    /// Scenario: a long ride that the splitter cuts many times and rejoins.
    /// Expected behaviour: the work to settle the cuts follows the stretches
    /// that can be covered, not the growing pass, so it stays near the
    /// ride's point count.
    #[cfg(feature = "counters")]
    #[test]
    fn covering_work_does_not_grow_with_the_pass() {
        let line = sampled(&[(0.0, 0.0), (500.0, 0.0)]);
        let matcher = LineMatcher::new(&line, &SectionConfig::default());
        let track = ride_with_false_cuts(600, 7);
        COVERS_PROBES.with(|n| n.set(0));
        let got = simple_pass_ranges(&track, &matcher.pass_grid, &Tunables::DEFAULT);
        let probes = COVERS_PROBES.with(std::cell::Cell::get);
        eprintln!(
            "points {} ranges {} probes {probes}",
            track.len(),
            got.len()
        );
        assert!(
            probes < track.len() as u64,
            "{probes} probes for {} points",
            track.len()
        );
    }

    #[test]
    fn node_cell_sets_iterate_in_a_fixed_order() {
        let node = Supernode {
            cells: (0..30).flat_map(|y| (0..30).map(move |x| (y, x))).collect(),
            tracks: Default::default(),
        };
        let order = |n: &Supernode| node_cell_sets(n).1.into_iter().collect::<Vec<_>>();
        assert_eq!(order(&node), order(&node));
    }

    /// Folds one track over its whole length on the default grids at
    /// `ref_lat`, returning the coarse and pass maps it filled.
    #[allow(clippy::type_complexity)]
    fn fold_one(pts: &[GpsPoint], ref_lat: f64) -> (CellMap<TrackSet>, CellMap<FastMap<u32, u8>>) {
        let tun = Tunables::DEFAULT;
        let grid = CellGrid::new(100.0, ref_lat);
        let fine = CellGrid::new(100.0 / tun.pass_subgrid, ref_lat);
        let mut cell_tracks = Default::default();
        let mut cell_passes = Default::default();
        fold_track_into_grid(
            &grid,
            &fine,
            &mut cell_tracks,
            &mut Default::default(),
            &mut cell_passes,
            0,
            pts,
            &[(0, pts.len() - 1)],
            &tun,
        );
        (cell_tracks, cell_passes)
    }

    /// A point `east_m` east and `north_m` north of a fixed origin.
    fn at_m(east_m: f64, north_m: f64) -> GpsPoint {
        let lat0 = 46.5_f64;
        GpsPoint::new(
            lat0 + north_m / 111_132.0,
            6.6 + east_m / (111_320.0 * lat0.to_radians().cos()),
        )
    }

    /// A path through `corners`, sampled every 10 m.
    fn sampled(corners: &[(f64, f64)]) -> Vec<GpsPoint> {
        let mut out = vec![at_m(corners[0].0, corners[0].1)];
        for w in corners.windows(2) {
            let ((x0, y0), (x1, y1)) = (w[0], w[1]);
            let steps = (f64::hypot(x1 - x0, y1 - y0) / 10.0).ceil().max(1.0) as usize;
            for k in 1..=steps {
                let f = k as f64 / steps as f64;
                out.push(at_m(x0 + (x1 - x0) * f, y0 + (y1 - y0) * f));
            }
        }
        out
    }

    /// Scenario: a 1 km line, and three outings on three days that weave
    /// across it every 80 m, 150 m to either side, so every point of the
    /// line lies within the ground tolerance of each outing somewhere, and
    /// three more that ride the line end to end.
    /// Expected behaviour: the weavers run no stretch of the line whole and
    /// the floor finds none; the riders run all of it and the floor finds
    /// the whole line, the same verdict the pass matcher gives each.
    #[test]
    fn an_outing_weaving_across_a_line_runs_no_stretch_of_it() {
        let line = sampled(&[(0.0, 0.0), (1000.0, 0.0)]);
        let weave = |phase: f64| {
            let corners: Vec<(f64, f64)> = (0..=13)
                .map(|k| {
                    let side = if k % 2 == 0 { -150.0 } else { 150.0 };
                    (-40.0 + phase + 80.0 * k as f64, side)
                })
                .collect();
            sampled(&corners)
        };
        let weavers = [weave(0.0), weave(20.0), weave(40.0)];
        let riders = [
            sampled(&[(-100.0, 5.0), (1100.0, 5.0)]),
            sampled(&[(-100.0, -5.0), (1100.0, -5.0)]),
            sampled(&[(1100.0, 0.0), (-100.0, 0.0)]),
        ];
        let config = SectionConfig::default();
        let matcher = LineMatcher::new(&line, &config);
        let reach_of = |tracks: &[Vec<GpsPoint>]| {
            let named: Vec<(&str, &[GpsPoint])> =
                tracks.iter().map(|t| ("outing", t.as_slice())).collect();
            let portions: Vec<Portion> = tracks
                .iter()
                .enumerate()
                .map(|(t, pts)| (t, 0, pts.len(), 0.0))
                .collect();
            let epochs: Vec<Option<i64>> =
                (0..tracks.len()).map(|t| Some(t as i64 * 86_400)).collect();
            ContributorReach::new(&portions, &named, 46.5).floor_stretch(
                &line,
                &epochs,
                tracks.len(),
                &config,
            )
        };

        for w in &weavers {
            assert!(matcher.passes(w).is_empty(), "a weaver counted as a pass");
        }
        let found = reach_of(&weavers);
        assert!(
            found.is_err(),
            "the floor drew {found:?} that no weaver runs"
        );

        for r in &riders {
            assert_eq!(matcher.passes(r).len(), 1, "a rider did not count");
        }
        assert_eq!(reach_of(&riders), Ok((0, line.len() - 1)));
    }

    /// Scenario: a 700 m line, and a track that runs it end to end, turns
    /// 20 m past the end and runs it back 8 m to one side, once or five
    /// times over.
    /// Expected behaviour: each leg is a pass of its own, the outbound
    /// `Same` and the return reverse, so n reps count 2n passes.
    #[test]
    fn an_out_and_back_counts_each_leg_as_a_pass() {
        let line = sampled(&[(0.0, 0.0), (700.0, 0.0)]);
        let matcher = LineMatcher::new(&line, &SectionConfig::default());
        let reps = |n: usize| {
            let mut corners = vec![(-30.0, 0.0)];
            for _ in 0..n {
                corners.extend([(720.0, 0.0), (720.0, 40.0), (-20.0, 40.0), (-20.0, 0.0)]);
            }
            sampled(&corners)
        };
        let one = reps(1);
        let passes = matcher.passes(&one);
        assert_eq!(passes.len(), 2, "passes {passes:?}");
        assert!(passes[0].1 <= passes[1].0 + 1, "legs overlap {passes:?}");
        assert_eq!(matcher.passes(&reps(5)).len(), 10);
    }

    /// Scenario: a 198 m line, and a track that rides it end to end, comes
    /// back 30 m to one side of it, and rides it end to end again, the
    /// return and the second ride held in one range by the splitter.
    /// Expected behaviour: three passes, the middle one the return leg, so
    /// the ride after a return does not swallow it.
    #[test]
    fn a_return_leg_held_with_the_ride_after_it_is_a_pass() {
        let line = sampled(&[(0.0, 0.0), (198.0, 0.0)]);
        let matcher = LineMatcher::new(&line, &SectionConfig::default());
        let track = sampled(&[
            (-20.0, 0.0),
            (220.0, 0.0),
            (220.0, 30.0),
            (-20.0, 30.0),
            (-20.0, 0.0),
            (220.0, 0.0),
        ]);
        let cuts = simple_pass_ranges(&track, &matcher.pass_grid, &Tunables::DEFAULT);
        let passes = matcher.passes(&track);
        assert_eq!(cuts.len(), 2, "the splitter left {cuts:?}");
        assert_eq!(passes.len(), 3, "passes {passes:?} of cuts {cuts:?}");
        assert!(
            passes.windows(2).all(|w| w[0].1 <= w[1].0 + 1),
            "passes overlap {passes:?}"
        );
    }

    /// Scenario: a 540 m line, and a track that rides the corridor for
    /// 300 m, leaves it by 60 m for 100 m, rejoins at the start and runs
    /// the whole line to the far end.
    /// Expected behaviour: the run that covers the line whole is one pass,
    /// whether or not the approach before it was.
    #[test]
    fn a_whole_run_after_a_partial_approach_is_a_pass() {
        let line = sampled(&[(0.0, 0.0), (540.0, 0.0)]);
        let matcher = LineMatcher::new(&line, &SectionConfig::default());
        let track = sampled(&[
            (0.0, 0.0),
            (300.0, 0.0),
            (300.0, 60.0),
            (200.0, 60.0),
            (0.0, 0.0),
            (540.0, 0.0),
        ]);
        let passes = matcher.passes(&track);
        assert_eq!(passes.len(), 1, "passes {passes:?}");
        let (s, e) = passes[0];
        assert!(
            track[s..e]
                .iter()
                .any(|p| crate::geo_utils::haversine_distance(p, &line[line.len() - 1]) < 10.0),
            "the pass {passes:?} does not reach the far end"
        );
    }

    /// Scenario: a 540 m line, and walks that run it end to end but turn
    /// back inside it: one 60 m before the line's end, retracing 200 m and
    /// going on to the end; one 140 m before it, retracing 300 m. The pass
    /// splitter cuts each at its turns, so no range of either runs the
    /// line whole.
    /// Expected behaviour: each walk is one pass, and it reaches the line's
    /// far end.
    #[test]
    fn a_walk_cut_inside_the_line_is_a_pass_where_it_runs_the_line_whole() {
        let line = sampled(&[(0.0, 0.0), (540.0, 0.0)]);
        let matcher = LineMatcher::new(&line, &SectionConfig::default());
        let far_end = |track: &[GpsPoint], (s, e): (usize, usize)| {
            track[s..e]
                .iter()
                .any(|p| crate::geo_utils::haversine_distance(p, &line[line.len() - 1]) < 25.0)
        };
        let walks = [
            (
                "turns short of the end",
                vec![
                    (-30.0, 0.0),
                    (480.0, 0.0),
                    (480.0, 8.0),
                    (280.0, 8.0),
                    (280.0, 0.0),
                    (570.0, 0.0),
                ],
            ),
            (
                "turns back twice over",
                vec![
                    (-30.0, 0.0),
                    (400.0, 0.0),
                    (400.0, 8.0),
                    (100.0, 8.0),
                    (100.0, 0.0),
                    (570.0, 0.0),
                ],
            ),
        ];
        for (name, corners) in walks {
            let track = sampled(&corners);
            let cuts = simple_pass_ranges(&track, &matcher.pass_grid, &Tunables::DEFAULT);
            let passes = matcher.passes(&track);
            assert!(cuts.len() > 1, "{name}: the splitter left {cuts:?} whole");
            assert_eq!(
                passes.len(),
                1,
                "{name}: passes {passes:?} of cuts {cuts:?}"
            );
            assert!(
                far_end(&track, passes[0]),
                "{name}: pass {passes:?} stops short"
            );
        }
    }

    /// Scenario: a 200 m line, and a track that runs it Reverse, turns
    /// within 20 m of the end without leaving the corridor, and runs it
    /// Same.
    /// Expected behaviour: two passes.
    #[test]
    fn a_turn_inside_the_corridor_yields_both_legs() {
        let line = sampled(&[(0.0, 0.0), (200.0, 0.0)]);
        let matcher = LineMatcher::new(&line, &SectionConfig::default());
        let track = sampled(&[(220.0, 0.0), (-15.0, 0.0), (220.0, 0.0)]);
        let passes = matcher.passes(&track);
        assert_eq!(passes.len(), 2, "passes {passes:?}");
    }

    /// Scenario: five walks, each 200 m out along a path, a turn, and 200 m
    /// back 20 m to one side of it.
    /// Expected behaviour: the detector draws one leg of the hairpin, not
    /// both, so each walk passes the section twice, the outbound leg `Same`
    /// and the return `Reverse`, and the line is about one leg long.
    #[test]
    fn a_section_over_an_out_and_back_is_drawn_over_one_leg() {
        let walk = sampled(&[(0.0, 0.0), (200.0, 0.0), (200.0, 20.0), (0.0, 20.0)]);
        let tracks: Vec<(String, Vec<GpsPoint>)> =
            (0..5).map(|k| (format!("walk{k}"), walk.clone())).collect();
        let sections = detect_sections(&tracks, &[], &HashMap::new(), &SectionConfig::default());

        assert_eq!(
            sections.len(),
            1,
            "sections {:?}",
            sections
                .iter()
                .map(|s| s.distance_meters)
                .collect::<Vec<_>>()
        );
        let section = &sections[0];
        assert!(
            (150.0..=260.0).contains(&section.distance_meters),
            "the line is {:.0} m, a leg is 200 m and the hairpin 420 m",
            section.distance_meters
        );
        let same = section
            .activity_portions
            .iter()
            .filter(|p| p.direction == crate::Direction::Same)
            .count();
        let reverse = section
            .activity_portions
            .iter()
            .filter(|p| p.direction == crate::Direction::Reverse)
            .count();
        assert_eq!((same, reverse), (5, 5));
        assert_eq!(section.visit_count, 10);
    }

    /// Scenario: five walks, each 100 to 140 m out along a path, a turn, and
    /// the same back 20 m to one side of it, so each leg is under the section
    /// floor and the whole walk is over it.
    /// Expected behaviour: no section is drawn over the folded walk, so none
    /// of the sections turns back on itself.
    #[test]
    fn an_out_and_back_with_legs_under_the_floor_draws_no_folded_section() {
        for leg in [100.0, 120.0, 140.0] {
            let walk = sampled(&[(0.0, 0.0), (leg, 0.0), (leg, 20.0), (0.0, 20.0)]);
            let tracks: Vec<(String, Vec<GpsPoint>)> =
                (0..5).map(|k| (format!("walk{k}"), walk.clone())).collect();
            let sections =
                detect_sections(&tracks, &[], &HashMap::new(), &SectionConfig::default());
            let folded: Vec<_> = sections
                .iter()
                .filter(|s| hairpin_turn(&s.polyline).is_some())
                .map(|s| (s.distance_meters, s.visit_count))
                .collect();
            assert!(
                folded.is_empty(),
                "{leg} m legs: folded sections {folded:?}"
            );
        }
    }

    /// Scenario: eight walks out 140 m and back 20 m to one side, whose legs
    /// are under the section floor, and four straight rides over the same
    /// ground that are over it.
    /// Expected behaviour: the ground is drawn from a straight ride rather than
    /// orphaned with the folded walks, and no drawn section turns back on itself.
    #[test]
    fn straight_rides_keep_ground_shared_with_folded_walks() {
        let walk = sampled(&[(0.0, 0.0), (140.0, 0.0), (140.0, 20.0), (0.0, 20.0)]);
        let ride = sampled(&[(0.0, 10.0), (300.0, 10.0)]);
        let mut tracks: Vec<(String, Vec<GpsPoint>)> =
            (0..8).map(|k| (format!("walk{k}"), walk.clone())).collect();
        tracks.extend((0..4).map(|k| (format!("ride{k}"), ride.clone())));
        let sections = detect_sections(&tracks, &[], &HashMap::new(), &SectionConfig::default());
        let folded: Vec<_> = sections
            .iter()
            .filter(|s| hairpin_turn(&s.polyline).is_some())
            .map(|s| s.distance_meters)
            .collect();
        assert!(folded.is_empty(), "folded sections {folded:?}");
        assert!(
            sections.iter().any(|s| s.distance_meters >= 150.0),
            "no section drawn over the shared ground: {:?}",
            sections
                .iter()
                .map(|s| s.distance_meters)
                .collect::<Vec<_>>()
        );
    }

    /// Scenario: a hairpin line, 200 m out and 200 m back 20 m aside, the
    /// same line turned end for end, a corner, a lap and a straight line.
    /// Expected behaviour: only the hairpin turns back, at its apex, and the
    /// leg kept is the same ground whichever way the line is stored.
    #[test]
    fn a_line_turns_back_only_over_ground_it_has_travelled() {
        let hairpin = sampled(&[(0.0, 0.0), (200.0, 0.0), (200.0, 20.0), (-20.0, 20.0)]);
        let apex = hairpin_turn(&hairpin).expect("the hairpin turns back");
        let x = (hairpin[apex].longitude - 6.6) * 111_320.0 * 46.5_f64.to_radians().cos();
        assert!((150.0..=250.0).contains(&x), "the turn is at {x:.0} m east");

        let (s, e) = single_leg(&hairpin);
        let kept = crate::matching::calculate_route_distance(&hairpin[s..e]);
        assert!((200.0..=240.0).contains(&kept), "kept {kept:.0} m");

        let mut turned = hairpin.clone();
        turned.reverse();
        let (ts, te) = single_leg(&turned);
        let mut a: Vec<_> = hairpin[s..e]
            .iter()
            .map(|p| (p.latitude, p.longitude))
            .collect();
        let mut b: Vec<_> = turned[ts..te]
            .iter()
            .map(|p| (p.latitude, p.longitude))
            .collect();
        a.sort_by(|x, y| x.partial_cmp(y).unwrap());
        b.sort_by(|x, y| x.partial_cmp(y).unwrap());
        assert_eq!(a, b, "the same leg whichever way the line is stored");

        let corner = sampled(&[(0.0, 0.0), (200.0, 0.0), (200.0, 200.0)]);
        let lap = sampled(&[
            (0.0, 0.0),
            (150.0, 0.0),
            (150.0, 150.0),
            (0.0, 150.0),
            (0.0, 0.0),
        ]);
        let straight = sampled(&[(0.0, 0.0), (400.0, 0.0)]);
        for (name, line) in [("corner", &corner), ("lap", &lap), ("line", &straight)] {
            assert_eq!(hairpin_turn(line), None, "{name} does not turn back");
            assert_eq!(single_leg(line), (0, line.len()), "{name} is kept whole");
        }
    }

    /// `corners` sampled every 10 m, with an elevation that climbs
    /// `rise_per_m` for every metre of path walked, as a climb does.
    fn sampled_climbing(corners: &[(f64, f64)], rise_per_m: f64) -> Vec<GpsPoint> {
        let flat = sampled(corners);
        let mut walked = 0.0;
        let mut out = Vec::with_capacity(flat.len());
        for (i, p) in flat.iter().enumerate() {
            if i > 0 {
                walked += crate::geo_utils::haversine_distance(&flat[i - 1], p);
            }
            out.push(GpsPoint::with_elevation(
                p.latitude,
                p.longitude,
                rise_per_m * walked,
            ));
        }
        out
    }

    /// Eight 150 m legs, 30 m apart, joined at their ends.
    fn switchback_corners() -> Vec<(f64, f64)> {
        let mut corners = vec![(0.0, 0.0)];
        for leg in 0..8 {
            let y = 30.0 * leg as f64;
            let x_far = if leg % 2 == 0 { 150.0 } else { 0.0 };
            corners.push((x_far, y));
            corners.push((x_far, y + 30.0));
        }
        corners
    }

    /// Scenario: a climb of eight 150 m legs 30 m apart in plan, rising
    /// 0.14 m for every metre walked, so a leg sits 25 m above the leg
    /// beside it, past the elevation level tolerance.
    /// Expected behaviour: the legs are stacked ground, not a return over
    /// ground already travelled, so the climb is kept whole, walked up or
    /// down.
    #[test]
    fn a_switchback_climb_is_kept_whole() {
        let climb = sampled_climbing(&switchback_corners(), 0.14);
        assert_eq!(single_leg(&climb), (0, climb.len()));
        let mut down = climb.clone();
        down.reverse();
        assert_eq!(single_leg(&down), (0, down.len()), "the climb walked down");
    }

    /// Scenario: the same climb, then a descent that runs back east along
    /// the road 30 m above its last leg for 150 m and on for 450 m more.
    /// Expected behaviour: the road rejoins a tenth of the climb's ground,
    /// so the walk is no out-and-back and neither part is dropped.
    #[test]
    fn a_descent_over_the_last_leg_of_a_climb_drops_neither() {
        let mut corners = switchback_corners();
        let top = *corners.last().unwrap();
        corners.extend([(600.0, top.1), (600.0, -150.0), (0.0, -150.0)]);
        let walk = sampled_climbing(&corners, 0.14);
        let down: Vec<GpsPoint> = {
            let mut line = walk.clone();
            let ascent = sampled(&switchback_corners()).len();
            let top_ele = line[ascent - 1].elevation.unwrap();
            let n = (line.len() - ascent) as f64;
            for (i, p) in line[ascent..].iter_mut().enumerate() {
                p.elevation = Some(top_ele * (1.0 - (i + 1) as f64 / n));
            }
            line
        };
        assert_eq!(single_leg(&down), (0, down.len()));
    }

    /// Scenario: the same eight legs with every point at one elevation, and
    /// with none.
    /// Expected behaviour: there is no level to tell the legs apart by, so
    /// the line turns back over its own ground and is cut to one leg.
    #[test]
    fn a_climb_with_one_level_or_none_is_cut_to_one_leg() {
        let corners = switchback_corners();
        for (name, line) in [
            ("one level", sampled_climbing(&corners, 0.0)),
            ("no elevation", sampled(&corners)),
        ] {
            assert_ne!(single_leg(&line), (0, line.len()), "{name}");
        }
    }

    /// Scenario: 200 m out up a hill, a turn, and 200 m back down it 20 m
    /// aside, so the walk back reads the elevations the walk out did.
    /// Expected behaviour: the return is at the level of the outbound
    /// ground, so the line is cut to one leg.
    #[test]
    fn an_out_and_back_over_one_hill_still_turns_back() {
        let mut line = sampled_climbing(&[(0.0, 0.0), (200.0, 0.0)], 0.14);
        let top = line.last().unwrap().elevation.unwrap();
        let back = sampled(&[(200.0, 20.0), (0.0, 20.0)]);
        let n = back.len() as f64;
        line.extend(back.iter().enumerate().map(|(i, p)| {
            GpsPoint::with_elevation(p.latitude, p.longitude, top * (1.0 - i as f64 / (n - 1.0)))
        }));
        assert_ne!(single_leg(&line), (0, line.len()));
    }

    /// Scenario: walks that approach a turn along 60 to 600 m of path, turn
    /// back, and walk 1.5 km away along a path 5 to 45 m aside, so the
    /// approach lies within the ground tolerance of the start of the walk
    /// away, sampled every 3, 6 and 10 m.
    /// Expected behaviour: the walk away is drawn as the section's line and
    /// the walk it was cut from counts it whole: the leg begins where the
    /// pass counter begins the pass, not at the turn's apex, which the
    /// counter places up to a few cells past the turn.
    #[test]
    fn a_line_cut_to_one_leg_is_a_pass_of_the_walk_it_was_cut_from() {
        let config = SectionConfig::default();
        for approach in [60.0, 100.0, 200.0, 300.0, 600.0] {
            for aside in [5.0, 20.0, 45.0] {
                for step in [3.0, 6.0, 10.0] {
                    let corners = [(-approach, 0.0), (0.0, 0.0), (0.0, aside), (-1500.0, aside)];
                    let mut walk = vec![at_m(corners[0].0, corners[0].1)];
                    for w in corners.windows(2) {
                        let ((x0, y0), (x1, y1)) = (w[0], w[1]);
                        let n = (f64::hypot(x1 - x0, y1 - y0) / step).ceil().max(1.0) as usize;
                        for k in 1..=n {
                            let f = k as f64 / n as f64;
                            walk.push(at_m(x0 + (x1 - x0) * f, y0 + (y1 - y0) * f));
                        }
                    }
                    let PassLeg::Leg(ls, le) = one_leg_of_pass(&walk, (0, walk.len()), &config)
                    else {
                        panic!("{approach} m approach, {aside} m aside: no leg");
                    };
                    let leg = (ls, le);
                    let passes = LineMatcher::new(&walk[leg.0..leg.1], &config).passes(&walk);
                    assert!(
                        passes.iter().any(|&(s, e)| s < leg.1 && e > leg.0),
                        "{approach} m approach, {aside} m aside, {step} m step: the leg {leg:?} of {} points is no pass of its own walk, passes {passes:?}",
                        walk.len()
                    );
                }
            }
        }
    }

    /// Scenario: a 300 m hairpin-shaped track against a 200 m one-leg line.
    /// Expected behaviour: the track passes the line twice, the outbound leg
    /// and the return, which is what the section drawn over one leg counts.
    #[test]
    fn a_hairpin_track_passes_a_one_leg_line_twice() {
        let line = sampled(&[(0.0, 0.0), (200.0, 0.0)]);
        let track = sampled(&[(0.0, 0.0), (200.0, 0.0), (200.0, 20.0), (0.0, 20.0)]);
        let prepared = super::super::portions::PreparedLine::new(&line, &SectionConfig::default())
            .expect("a line long enough to match");
        let passes = prepared.portions("walk", &track);
        assert_eq!(passes.len(), 2, "passes {passes:?}");
    }

    #[test]
    fn an_antimeridian_crossing_folds_only_the_ground_it_covers() {
        let pts = [
            GpsPoint::new(-17.0, 179.999),
            GpsPoint::new(-17.0, -179.999),
            GpsPoint::new(-17.0, -179.998),
        ];
        let (cell_tracks, cell_passes) = fold_one(&pts, -17.0);
        assert!(
            cell_tracks.len() < 10,
            "a 213 m step across 180 degrees folded {} coarse cells",
            cell_tracks.len()
        );
        assert!(cell_passes.len() < 10);
    }

    #[test]
    fn a_null_island_first_fix_draws_no_line_home() {
        let pts = [
            GpsPoint::new(0.0, 0.0),
            GpsPoint::new(46.5, 6.6),
            GpsPoint::new(46.5001, 6.6),
        ];
        let (cell_tracks, cell_passes) = fold_one(&pts, 46.5);
        assert!(
            cell_tracks.len() < 10,
            "a (0, 0) fix folded {} coarse cells",
            cell_tracks.len()
        );
        assert!(cell_passes.len() < 10);
    }

    #[test]
    fn a_tunnel_length_gap_still_bridges() {
        // 2 km due north with no fix in between, as through a tunnel.
        let pts = [GpsPoint::new(46.5, 6.6), GpsPoint::new(46.518, 6.6)];
        let (cell_tracks, _) = fold_one(&pts, 46.5);
        let grid = CellGrid::new(100.0, 46.5);
        let (a, b) = (grid.cell_of(46.5, 6.6), grid.cell_of(46.518, 6.6));
        assert_eq!(cell_tracks.len(), (b.0 - a.0 + 1) as usize);
        assert!(
            cell_tracks.contains_key(&(a.0 + 10, a.1)),
            "the middle of the gap is covered"
        );
    }

    #[test]
    fn the_bridge_cap_is_inclusive_and_counted_in_cells() {
        let grid = CellGrid::new(100.0, 46.5);
        let fix = |cell: Cell| {
            let (lat, lng) = grid.centre_of(cell);
            GpsPoint::new(lat, lng)
        };
        let home = (5_000, 6_000);
        let cap = Tunables::DEFAULT.bridge_max_m;
        let reach = (cap / 100.0) as i32;
        assert!(bridges(
            &grid,
            &fix(home),
            &fix((home.0 + reach, home.1)),
            cap
        ));
        assert!(bridges(
            &grid,
            &fix(home),
            &fix((home.0 + reach, home.1 - reach)),
            cap
        ));
        assert!(!bridges(
            &grid,
            &fix(home),
            &fix((home.0 + reach + 1, home.1)),
            cap
        ));
        assert!(!bridges(
            &grid,
            &fix(home),
            &fix((home.0, home.1 + reach + 1)),
            cap
        ));
        assert!(bridges(&grid, &fix(home), &fix(home), cap));
    }

    #[test]
    fn an_antimeridian_step_never_bridges_however_few_cells_it_spans() {
        // Near the pole a degree of longitude is a few metres of grid,
        // so the whole globe spans fewer cells than the cap.
        let grid = CellGrid::new(100.0, 89.99);
        let a = GpsPoint::new(89.99, 179.9);
        let b = GpsPoint::new(89.99, -179.9);
        let span = (grid.cell_of(a.latitude, a.longitude).1
            - grid.cell_of(b.latitude, b.longitude).1)
            .abs();
        assert!(f64::from(span) * 100.0 < Tunables::DEFAULT.bridge_max_m);
        assert!(!bridges(&grid, &a, &b, Tunables::DEFAULT.bridge_max_m));
        assert!(!bridges(&grid, &b, &a, Tunables::DEFAULT.bridge_max_m));
    }

    #[test]
    fn ground_rejoined_after_a_break_is_a_new_pass() {
        // Out and back over the same fine cells, with the far fix a
        // whole region away: the return is a second pass, as it is
        // after a skipped lift stretch.
        let home = GpsPoint::new(46.5, 6.6);
        let far = GpsPoint::new(47.5, 6.6);
        let (_, cell_passes) = fold_one(&[home, far, home], 46.5);
        let grid = CellGrid::new(100.0, 46.5);
        let class = cell_passes[&grid.cell_of(46.5, 6.6)][&0];
        assert_eq!(class, 2);
        assert_eq!(cell_passes.len(), 2, "only the two fixes are folded");
    }

    fn climb(step_deg: f64, ele_step: f64, zigzag: bool, n: usize) -> Vec<GpsPoint> {
        (0..n)
            .map(|i| {
                let lng = if zigzag {
                    // Alternate heading so the arc far exceeds the chord.
                    if i % 2 == 0 { 0.0 } else { step_deg * 1.8 }
                } else {
                    0.0
                };
                GpsPoint::with_elevation(46.0 + step_deg * i as f64, 7.0 + lng, ele_step * i as f64)
            })
            .collect()
    }

    #[test]
    fn a_pinned_requirement_does_not_follow_the_portions_median() {
        let day = 86_400;
        let epochs = [Some(0), Some(30 * day), Some(60 * day)];
        let config = SectionConfig::default();
        let span_s = 168 * 3600;
        // Three portions on three days, each 1000 m: the length tier
        // alone asks for two visits.
        let portions: Vec<Portion> =
            vec![(0, 0, 10, 1000.0), (1, 0, 10, 1000.0), (2, 0, 10, 1000.0)];
        assert!(has_support(&portions, 1000.0, &config, 10, &epochs, span_s));
        assert_eq!(required_for_portions(&portions, 1000.0, 10), 2);
        // A floor of four, fixed before the line was redrawn, is not met
        // by three days however long the redrawn portions measure.
        assert!(!has_support_at(&portions, 4, &config, &epochs, span_s));
        assert!(has_support_at(&portions, 3, &config, &epochs, span_s));
    }

    #[test]
    fn occasion_support_counts_an_undated_lapped_track_once() {
        let portions: Vec<Portion> = vec![
            (0, 0, 10, 1.0),
            (0, 20, 30, 1.0),
            (0, 40, 50, 1.0),
            (1, 0, 10, 1.0),
        ];
        let (occasions, span, undated) = occasion_support(&portions, &[None, None]);
        assert_eq!((occasions, span, undated), (2, None, 2));
    }

    #[test]
    fn occasion_support_counts_dated_laps_by_day_and_undated_by_track() {
        let day = 86_400;
        let portions: Vec<Portion> = vec![
            (0, 0, 10, 1.0),
            (0, 20, 30, 1.0),
            (1, 0, 10, 1.0),
            (2, 0, 10, 1.0),
            (2, 20, 30, 1.0),
        ];
        let epochs = [Some(5 * day), Some(9 * day), None];
        let (occasions, span, undated) = occasion_support(&portions, &epochs);
        assert_eq!((occasions, span, undated), (3, Some(4 * day), 1));
    }

    #[test]
    fn ref_lat_is_quantised_and_add_stable() {
        // Two track sets whose latitude means differ but sit inside one
        // quantisation band must project identically: the grid is a step
        // function of the activity set, so a routine add moves no cell
        // boundary. Scenario: home ground near 46.02; a new ride at 46.04.
        let a: Vec<GpsPoint> = (0..200)
            .map(|i| GpsPoint::new(46.02 + 1.0e-5 * i as f64, 7.0))
            .collect();
        let b: Vec<GpsPoint> = (0..200)
            .map(|i| GpsPoint::new(46.04 + 1.0e-5 * i as f64, 7.01))
            .collect();
        let one: Vec<(&str, &[GpsPoint])> = vec![("a", a.as_slice())];
        let two: Vec<(&str, &[GpsPoint])> = vec![("a", a.as_slice()), ("b", b.as_slice())];
        let g1 = build_coverage_grid(
            &one,
            &[],
            100.0,
            &Tunables::DEFAULT,
            &mut LeafMemos::default(),
        );
        let g2 = build_coverage_grid(
            &two,
            &[],
            100.0,
            &Tunables::DEFAULT,
            &mut LeafMemos::default(),
        );
        assert_eq!(
            g1.ref_lat, g2.ref_lat,
            "an add inside the band must not move the projection"
        );
        let bands = g1.ref_lat / Tunables::DEFAULT.ref_lat_quant_deg;
        assert!(
            (bands - bands.round()).abs() < 1e-9,
            "ref_lat {} is not on the quantisation lattice",
            g1.ref_lat
        );
    }

    /// Scenario: a sparse line, its points several cells apart at headings
    /// that are not a whole number of cells, is turned end for end.
    /// Expected behaviour: the matcher holds the same cells either way, so a
    /// pass is judged on the ground and not on which end the line starts at.
    #[test]
    fn a_turned_line_holds_the_same_cells() {
        let config = SectionConfig::default();
        let line: Vec<GpsPoint> = [
            (0.0, 0.0),
            (-600.0, -500.0),
            (-1200.0, -800.0),
            (-1300.0, -1400.0),
        ]
        .iter()
        .map(|&(north, east): &(f64, f64)| {
            GpsPoint::new(
                47.37 + north / 111_320.0,
                8.55 + east / (111_320.0 * 47.37f64.to_radians().cos()),
            )
        })
        .collect();
        let mut turned = line.clone();
        turned.reverse();

        let drawn = LineMatcher::new(&line, &config);
        let turned = LineMatcher::new(&turned, &config);

        assert_eq!(drawn.dilated, turned.dilated);
    }

    #[test]
    fn ref_lat_quantisation_error_is_negligible() {
        // Snapping the projection latitude moves it at most half a band;
        // the resulting east-west scale error must stay an order under the
        // 1% budget that sized cluster_gap_m, out to polar-circle latitudes.
        let half_band = Tunables::DEFAULT.ref_lat_quant_deg / 2.0;
        let mut lat: f64 = 0.0;
        while lat <= 66.5 {
            let snapped = (lat + half_band).to_radians().cos();
            let true_scale = lat.to_radians().cos();
            let err = (snapped / true_scale - 1.0).abs();
            // tan(66.5 deg) x half a band = 0.201%, the polar-circle worst
            // case; still five times under the 1% cluster_gap_m budget.
            assert!(
                err < 0.0025,
                "scale error {:.4} at latitude {} exceeds the bound",
                err,
                lat
            );
            lat += 0.5;
        }
    }

    #[test]
    fn leaf_memos_do_not_change_the_catalogue() {
        // Cold, warm, and re-warmed runs over the same grid and leaves must
        // be byte-identical: the memos may only ever change cost.
        let a = row(0.0, 60);
        let b = row(6.0, 60);
        let c = row(-6.0, 60);
        let d = row(3.0, 60);
        let tracks: Vec<(&str, &[GpsPoint])> = vec![("a", &a), ("b", &b), ("c", &c), ("d", &d)];
        let config = SectionConfig::default();
        let cell = cluster_cell_size(&config);
        let mut leaves = LeafMemos::default();
        let coverage = build_coverage_grid(&tracks, &[], cell, &Tunables::DEFAULT, &mut leaves);
        let run = |leaves: &mut LeafMemos| {
            let mut idx = 0usize;
            let mut records = Vec::new();
            detect_for_cluster_with_grid(
                "All",
                &tracks,
                &coverage,
                cell,
                &config,
                &Tunables::DEFAULT,
                &mut idx,
                &mut records,
                leaves,
                &HashMap::new(),
                &HashSet::new(),
            )
        };
        let cold = run(&mut leaves);
        assert!(!cold.is_empty(), "the corridor must emit a section");
        let warm = run(&mut leaves);
        let rewarm = run(&mut leaves);
        let enc = |s: &Vec<FrequentSection>| serde_json::to_string(s).unwrap();
        assert_eq!(enc(&cold), enc(&warm));
        assert_eq!(enc(&cold), enc(&rewarm));
        assert!(
            !leaves.track_portions.is_empty() && !leaves.consensus.is_empty(),
            "the warm runs must actually have consulted the memos"
        );
    }

    #[test]
    fn lift_memo_matches_fresh_computation() {
        // The memoised candidate path must be observationally identical to
        // the fresh scan: same keep ranges cold, warm, and re-warmed.
        let up = climb(9.0e-5, 5.0, false, 80);
        let flat: Vec<GpsPoint> = (0..80)
            .map(|i| GpsPoint::with_elevation(46.0 + 9.0e-5 * i as f64, 7.02, 500.0))
            .collect();
        let tracks: Vec<(&str, &[GpsPoint])> = vec![("up", up.as_slice()), ("flat", &flat)];
        let fresh = build_coverage_grid(
            &tracks,
            &[],
            100.0,
            &Tunables::DEFAULT,
            &mut LeafMemos::default(),
        );
        let mut memo = LeafMemos::default();
        let cold = build_coverage_grid(&tracks, &[], 100.0, &Tunables::DEFAULT, &mut memo);
        let warm = build_coverage_grid(&tracks, &[], 100.0, &Tunables::DEFAULT, &mut memo);
        assert_eq!(fresh.keep, cold.keep);
        assert_eq!(fresh.keep, warm.keep);
        assert!(
            memo.lift_candidates.contains_key("up") && memo.lift_candidates.contains_key("flat")
        );
    }

    #[test]
    fn a_time_stream_arriving_after_the_first_fold_is_not_answered_untimed() {
        // Streams reach the engine after the points do: the ingest fetches
        // them in a second pass, and an upgraded install backfills them later
        // still. A memo keyed by track alone answers the second fold from the
        // first fold's untimed verdict and keeps doing so for the life of the
        // cache, which outlives the process.
        let pts = climb(9.0e-5, 2.6, false, 80);
        let secs = times_at(&pts, 0.7);
        let tracks: Vec<(&str, &[GpsPoint])> = vec![("climb", pts.as_slice())];
        let timed: Vec<&[f64]> = vec![secs.as_slice()];

        let fresh_untimed = build_coverage_grid(
            &tracks,
            &[],
            100.0,
            &Tunables::DEFAULT,
            &mut LeafMemos::default(),
        );
        let fresh_timed = build_coverage_grid(
            &tracks,
            &timed,
            100.0,
            &Tunables::DEFAULT,
            &mut LeafMemos::default(),
        );
        assert_ne!(
            fresh_untimed.keep, fresh_timed.keep,
            "the fixture must disagree timed and untimed or it tests nothing: \
             steep and straight enough to be carried ground by geometry, timed \
             at hiking pace"
        );

        let mut memo = LeafMemos::default();
        build_coverage_grid(&tracks, &[], 100.0, &Tunables::DEFAULT, &mut memo);
        let warm = build_coverage_grid(&tracks, &timed, 100.0, &Tunables::DEFAULT, &mut memo);
        assert_eq!(
            warm.keep, fresh_timed.keep,
            "the stream arrived and the veto still ruled on the untimed track"
        );
    }

    #[test]
    fn a_stream_that_goes_away_is_not_answered_from_the_timed_memo() {
        // The other direction, which a corrupt or dropped row produces: a
        // fold that no longer has the stream must not keep the timed verdict.
        let pts = climb(9.0e-5, 2.6, false, 80);
        let secs = times_at(&pts, 0.7);
        let tracks: Vec<(&str, &[GpsPoint])> = vec![("climb", pts.as_slice())];
        let timed: Vec<&[f64]> = vec![secs.as_slice()];

        let fresh_untimed = build_coverage_grid(
            &tracks,
            &[],
            100.0,
            &Tunables::DEFAULT,
            &mut LeafMemos::default(),
        );
        let mut memo = LeafMemos::default();
        build_coverage_grid(&tracks, &timed, 100.0, &Tunables::DEFAULT, &mut memo);
        let warm = build_coverage_grid(&tracks, &[], 100.0, &Tunables::DEFAULT, &mut memo);
        assert_eq!(warm.keep, fresh_untimed.keep);
    }

    #[test]
    fn a_stream_that_does_not_cover_every_point_keys_as_no_stream() {
        // `lift_spans_tuned` drops a stream whose length disagrees with the
        // points, so that fold IS the untimed one and must share its entry
        // rather than mint a second.
        let pts = climb(9.0e-5, 2.6, false, 80);
        let secs = times_at(&pts, 0.7);
        let short: Vec<&[f64]> = vec![&secs[..40]];
        let tracks: Vec<(&str, &[GpsPoint])> = vec![("climb", pts.as_slice())];

        let mut memo = LeafMemos::default();
        let untimed = build_coverage_grid(&tracks, &[], 100.0, &Tunables::DEFAULT, &mut memo);
        let partial = build_coverage_grid(&tracks, &short, 100.0, &Tunables::DEFAULT, &mut memo);
        assert_eq!(untimed.keep, partial.keep);
        assert_eq!(
            memo.lift_candidates.len(),
            1,
            "a dropped stream is not a second input"
        );
    }

    #[test]
    fn repeating_a_fold_with_the_same_stream_still_hits_the_memo() {
        // The re-key must not defeat the memo it is keying: the same track
        // under the same stream is one entry, however many folds ask for it.
        let pts = climb(9.0e-5, 2.6, false, 80);
        let secs = times_at(&pts, 0.7);
        let tracks: Vec<(&str, &[GpsPoint])> = vec![("climb", pts.as_slice())];
        let timed: Vec<&[f64]> = vec![secs.as_slice()];

        let mut memo = LeafMemos::default();
        build_coverage_grid(&tracks, &timed, 100.0, &Tunables::DEFAULT, &mut memo);
        build_coverage_grid(&tracks, &timed, 100.0, &Tunables::DEFAULT, &mut memo);
        build_coverage_grid(&tracks, &timed, 100.0, &Tunables::DEFAULT, &mut memo);
        assert_eq!(memo.lift_candidates.len(), 1);
    }

    #[test]
    fn late_descender_rescue_survives_the_candidate_memo() {
        // A lift span whose candidates were cached before the rescuing
        // descent arrived must still be rescued: the rescue is recomputed
        // over the present membership, never cached with the candidates.
        let up = climb(9.0e-5, 5.0, false, 80);
        let mut down = up.clone();
        down.reverse();
        let one: Vec<(&str, &[GpsPoint])> = vec![("up", up.as_slice())];
        let both: Vec<(&str, &[GpsPoint])> = vec![("up", up.as_slice()), ("down", &down)];
        let mut memo = LeafMemos::default();
        let alone = build_coverage_grid(&one, &[], 100.0, &Tunables::DEFAULT, &mut memo);
        assert_ne!(
            alone.keep[0],
            vec![(0usize, 79usize)],
            "the straight steep ascent must be excluded while unrescued"
        );
        let rescued = build_coverage_grid(&both, &[], 100.0, &Tunables::DEFAULT, &mut memo);
        assert_eq!(
            rescued.keep[0],
            vec![(0usize, 79usize)],
            "a straight descent over the same line rescues the cached span"
        );
    }

    #[test]
    fn the_rescue_reads_its_track_boxes_from_the_memo() {
        // The cross-track rescue rebuilt a bounding box per track on every
        // fold, over the whole pool, unmemoised: a warm add that touched one
        // cluster paid a full pass over that cluster's points. The box is pure
        // per track, so it belongs in the leaves beside the candidate spans.
        //
        // Probed by poisoning: a stored box that puts the only descender in
        // another hemisphere gates it out of the rescue, so the span it would
        // have cleared stays carried ground. Fresh boxes cannot see the
        // poison, which is what makes this discriminating.
        let up = climb(9.0e-5, 5.0, false, 80);
        let mut down = up.clone();
        down.reverse();
        let both: Vec<(&str, &[GpsPoint])> = vec![("up", up.as_slice()), ("down", &down)];

        let mut leaves = LeafMemos::default();
        let rescued = build_coverage_grid(&both, &[], 100.0, &Tunables::DEFAULT, &mut leaves);
        assert_eq!(
            rescued.keep[0],
            vec![(0usize, 79usize)],
            "the fixture must rescue, or the poison below proves nothing"
        );
        assert_eq!(
            leaves.track_bounds.get("down"),
            Some(&super::super::portions::track_bounds(&down)),
            "the rescue must leave its boxes in the leaves"
        );

        let mut poisoned = LeafMemos::default();
        poisoned
            .track_bounds
            .insert("down".to_string(), (30.0, 30.1, 7.0, 7.1));
        let gated = build_coverage_grid(&both, &[], 100.0, &Tunables::DEFAULT, &mut poisoned);
        assert_ne!(
            gated.keep[0],
            vec![(0usize, 79usize)],
            "the rescue recomputed the box instead of reading the memo"
        );
    }

    #[test]
    fn the_box_memo_does_not_change_what_the_veto_decides() {
        // The memo may only ever change cost. Cold, warm and re-warmed folds
        // must match a fold that has no memo at all, on ground where the veto
        // both fires and is rescued.
        let up = climb(9.0e-5, 5.0, false, 80);
        let mut down = up.clone();
        down.reverse();
        let flat: Vec<GpsPoint> = (0..80)
            .map(|i| GpsPoint::with_elevation(46.0 + 9.0e-5 * i as f64, 7.02, 500.0))
            .collect();
        let tracks: Vec<(&str, &[GpsPoint])> = vec![
            ("up", up.as_slice()),
            ("down", down.as_slice()),
            ("flat", flat.as_slice()),
        ];

        let fresh = build_coverage_grid(
            &tracks,
            &[],
            100.0,
            &Tunables::DEFAULT,
            &mut LeafMemos::default(),
        );
        let mut leaves = LeafMemos::default();
        let cold = build_coverage_grid(&tracks, &[], 100.0, &Tunables::DEFAULT, &mut leaves);
        let warm = build_coverage_grid(&tracks, &[], 100.0, &Tunables::DEFAULT, &mut leaves);
        let rewarm = build_coverage_grid(&tracks, &[], 100.0, &Tunables::DEFAULT, &mut leaves);
        assert_eq!(fresh.keep, cold.keep);
        assert_eq!(fresh.keep, warm.keep);
        assert_eq!(fresh.keep, rewarm.keep);
        assert_eq!(
            leaves.track_bounds.len(),
            3,
            "every track in the pool must be memoised, not only the candidates"
        );
    }

    /// `n` straight steep climbs up one line, each a hair east of the last so
    /// every one comes within the descent pad of every other, starting
    /// `from` steps up the slope.
    fn climbs_up_one_line(prefix: &str, n: usize, from: usize) -> Vec<(String, Vec<GpsPoint>)> {
        (0..n)
            .map(|k| {
                let pts = (0..80)
                    .map(|i| {
                        let step = (from + i) as f64;
                        GpsPoint::with_elevation(
                            46.0 + 9.0e-5 * step,
                            7.0 + 1.0e-5 * k as f64,
                            5.0 * step,
                        )
                    })
                    .collect();
                (format!("{prefix}{k}"), pts)
            })
            .collect()
    }

    fn as_pool(tracks: &[(String, Vec<GpsPoint>)]) -> Vec<(&str, &[GpsPoint])> {
        tracks
            .iter()
            .map(|(id, pts)| (id.as_str(), pts.as_slice()))
            .collect()
    }

    fn cold_keep(tracks: &[(&str, &[GpsPoint])]) -> Vec<Vec<(usize, usize)>> {
        build_coverage_grid(
            tracks,
            &[],
            100.0,
            &Tunables::DEFAULT,
            &mut LeafMemos::default(),
        )
        .keep
    }

    #[cfg(feature = "synthetic")]
    #[test]
    fn an_added_ride_tests_old_lift_spans_against_itself_only() {
        // Scenario: twelve climbs, none ever descended, folded warm; then a
        // thirteenth climb arrives on its own.
        // Expected behaviour: the old spans are tested against the newcomer
        // alone, and the newcomer's span against every member, rather than
        // every span against every member again.
        let mut tracks = climbs_up_one_line("climb", 12, 0);
        let mut leaves = LeafMemos::default();
        let warm = build_coverage_grid(
            &as_pool(&tracks),
            &[],
            100.0,
            &Tunables::DEFAULT,
            &mut leaves,
        );
        assert_eq!(
            leaves.rescue_matches,
            12 * 12,
            "every span must reach every member, or the bound below proves nothing"
        );
        assert!(
            warm.keep.iter().all(|k| k != &vec![(0usize, 79usize)]),
            "every climb must carry an unrescued lift span"
        );

        let before = leaves.rescue_matches;
        tracks.extend(climbs_up_one_line("late", 1, 0));
        let pool = as_pool(&tracks);
        let added = build_coverage_grid(&pool, &[], 100.0, &Tunables::DEFAULT, &mut leaves);
        let new_spans = 1;
        let old_unrescued_spans = 12;
        assert!(
            leaves.rescue_matches - before <= new_spans * tracks.len() + old_unrescued_spans,
            "the add made {} rescue matcher calls",
            leaves.rescue_matches - before
        );
        assert_eq!(added.keep, cold_keep(&pool));

        let again = leaves.rescue_matches;
        build_coverage_grid(&pool, &[], 100.0, &Tunables::DEFAULT, &mut leaves);
        assert_eq!(
            leaves.rescue_matches, again,
            "a repeat rebuild owes the matcher nothing"
        );
    }

    #[test]
    fn a_late_descender_rescues_cached_spans_as_a_cold_pass_does() {
        let mut tracks = climbs_up_one_line("climb", 12, 0);
        let mut leaves = LeafMemos::default();
        build_coverage_grid(
            &as_pool(&tracks),
            &[],
            100.0,
            &Tunables::DEFAULT,
            &mut leaves,
        );

        let mut down = tracks[0].1.clone();
        down.reverse();
        tracks.push(("down".to_string(), down));
        let pool = as_pool(&tracks);
        let added = build_coverage_grid(&pool, &[], 100.0, &Tunables::DEFAULT, &mut leaves);
        assert_eq!(added.keep, cold_keep(&pool));
        assert!(
            added.keep[..12]
                .iter()
                .all(|k| k == &vec![(0usize, 79usize)]),
            "the straight descent must rescue every old climb"
        );

        // The rescuer leaves the membership: the verdict it settled must not
        // outlive it.
        let without = as_pool(&tracks[..12]);
        let dropped = build_coverage_grid(&without, &[], 100.0, &Tunables::DEFAULT, &mut leaves);
        assert_eq!(dropped.keep, cold_keep(&without));
        assert!(dropped.keep.iter().all(|k| k != &vec![(0usize, 79usize)]));
    }

    #[test]
    fn a_bridge_merging_two_warm_clusters_rescues_as_a_cold_pass_does() {
        // Two groups of climbs on one slope, one above the other, each folded
        // warm on its own; then one straight descent of the whole slope joins
        // them.
        let below = climbs_up_one_line("below", 6, 0);
        let above = climbs_up_one_line("above", 6, 80);
        let mut leaves = LeafMemos::default();
        build_coverage_grid(
            &as_pool(&below),
            &[],
            100.0,
            &Tunables::DEFAULT,
            &mut leaves,
        );
        build_coverage_grid(
            &as_pool(&above),
            &[],
            100.0,
            &Tunables::DEFAULT,
            &mut leaves,
        );

        let mut bridge: Vec<GpsPoint> = (0..160)
            .map(|i| GpsPoint::with_elevation(46.0 + 9.0e-5 * i as f64, 7.0, 5.0 * i as f64))
            .collect();
        bridge.reverse();
        let mut merged = below.clone();
        merged.extend(above.iter().cloned());
        merged.push(("bridge".to_string(), bridge));
        let pool = as_pool(&merged);
        let warm = build_coverage_grid(&pool, &[], 100.0, &Tunables::DEFAULT, &mut leaves);
        let cold = cold_keep(&pool);
        assert_eq!(warm.keep, cold);
        assert!(
            cold[..12].iter().all(|k| k == &vec![(0usize, 79usize)]),
            "the bridge must rescue both groups, or the comparison proves nothing"
        );
    }

    #[test]
    fn a_pool_with_no_candidate_anywhere_builds_no_boxes() {
        // The early exit is the reason this pass stayed invisible while the
        // corpus was flat, and it has to stay in front of the boxes: a library
        // with no elevation owes the rescue nothing, so it must not pay a pass
        // over its points to find that out.
        let a: Vec<GpsPoint> = (0..80)
            .map(|i| GpsPoint::new(46.0 + 9.0e-5 * i as f64, 7.0))
            .collect();
        let b: Vec<GpsPoint> = (0..80)
            .map(|i| GpsPoint::new(46.0 + 9.0e-5 * i as f64, 7.001))
            .collect();
        let tracks: Vec<(&str, &[GpsPoint])> = vec![("a", a.as_slice()), ("b", b.as_slice())];
        let mut leaves = LeafMemos::default();
        build_coverage_grid(&tracks, &[], 100.0, &Tunables::DEFAULT, &mut leaves);
        assert!(
            leaves.track_bounds.is_empty(),
            "a flat pool built boxes for a rescue that had nothing to rescue"
        );
    }

    #[test]
    fn straight_steep_ascent_is_lift() {
        // ~10m steps north, +5m elevation each: 50% grade, dead straight.
        let pts = climb(9.0e-5, 5.0, false, 80);
        let spans = lift_spans(&pts, None);
        assert_eq!(spans.len(), 1);
        let (s, e) = spans[0];
        assert!(
            s <= 2 && e >= 75,
            "span {}..{} should cover the ascent",
            s,
            e
        );
    }

    #[test]
    fn winding_climb_is_not_lift() {
        // Same climb rate per metre of ground but zigzagging: a trail.
        let pts = climb(9.0e-5, 5.0, true, 80);
        assert!(lift_spans(&pts, None).is_empty());
    }

    #[test]
    fn straight_steep_descent_is_not_lift() {
        let mut pts = climb(9.0e-5, 5.0, false, 80);
        pts.reverse();
        assert!(lift_spans(&pts, None).is_empty());
    }

    #[test]
    fn a_slice_mostly_outside_the_kept_ground_is_lift_ground() {
        // Points 40..=79 of a 120-point track are a confirmed lift span.
        let keep = [(0, 39), (80, 119)];
        assert!(on_lift_ground((40, 80), &keep), "wholly on the span");
        assert!(on_lift_ground((30, 80), &keep), "40 of 50 on the span");
        assert!(on_lift_ground((20, 60), &keep), "exactly half on the span");
        assert!(!on_lift_ground((10, 50), &keep), "10 of 40 on the span");
        assert!(!on_lift_ground((80, 120), &keep), "wholly kept");
        assert!(!on_lift_ground((0, 120), &[(0, 119)]), "no span at all");
        assert!(on_lift_ground((0, 10), &[]), "the whole track is a span");
        assert!(!on_lift_ground((5, 5), &keep), "an empty slice");
    }

    #[test]
    fn straight_chairlift_grade_is_lift() {
        // 26% sustained and dead straight: a typical chairlift line.
        let pts = climb(9.0e-5, 2.6, false, 80);
        assert_eq!(lift_spans(&pts, None).len(), 1);
    }

    /// A straight cableway that climbs, traverses a shoulder at
    /// near-constant height, then climbs again to its top station.
    /// Grade can only ever see the two steep stretches.
    fn cableway_over_a_shoulder() -> Vec<GpsPoint> {
        let mut ele = 0.0;
        (0..180)
            .map(|i| {
                let here = ele;
                ele += if (40..110).contains(&i) { 0.1 } else { 2.6 };
                GpsPoint::with_elevation(46.0 + 9.0e-5 * i as f64, 7.0, here)
            })
            .collect()
    }

    #[test]
    fn level_traverse_does_not_split_a_cableway() {
        // The gap between the two steep stretches is the whole defect:
        // left eligible, it becomes a straight section under the cable.
        let pts = cableway_over_a_shoulder();
        let spans = lift_spans(&pts, None);
        assert_eq!(spans.len(), 1, "the traverse must not split the line");
        let (s, e) = spans[0];
        assert!(
            s <= 2 && e >= 175,
            "span {s}..{e} should run station to station"
        );
    }

    #[test]
    fn run_out_below_the_top_station_is_not_eaten() {
        // A flat piste run-out carrying straight on down the cable's own
        // bearing. Geometry alone cannot refuse it; the rider's speed
        // leaving the station can, and does.
        let mut pts = cableway_over_a_shoulder();
        let top = pts.len();
        let ele = pts.last().unwrap().elevation.unwrap();
        pts.extend((0..80).map(|i| {
            GpsPoint::with_elevation(46.0 + 9.0e-5 * (top + i) as f64, 7.0, ele - 0.2 * i as f64)
        }));
        // Cable speed to the top station, then a skier's own pace.
        let mut secs = vec![0.0f64];
        for (i, w) in pts.windows(2).enumerate() {
            let speed = if i < top { 4.0 } else { 11.0 + (i % 5) as f64 };
            let d = crate::geo_utils::haversine_distance(&w[0], &w[1]);
            secs.push(secs.last().unwrap() + d / speed);
        }
        let spans = lift_spans(&pts, Some(&secs));
        assert_eq!(spans.len(), 1);
        let (_, e) = spans[0];
        assert!(
            e < top + 20,
            "span ran {} points past the top station into the run-out",
            e - top
        );
    }

    #[test]
    fn gentle_straight_ascent_is_not_lift() {
        // 10% sustained: an ordinary straight road climb.
        let pts = climb(9.0e-5, 1.0, false, 80);
        assert!(lift_spans(&pts, None).is_empty());
    }

    #[test]
    fn wobbling_stair_climb_is_not_lift() {
        // A walker's micro-wobble inflates the raw arc over the smoothed
        // arc; a cabin's track does not.
        let pts: Vec<GpsPoint> = (0..80)
            .map(|i| {
                let lng = 7.0 + if i % 2 == 0 { 5.0e-5 } else { -5.0e-5 };
                GpsPoint::with_elevation(46.0 + 9.0e-5 * i as f64, lng, 2.6 * i as f64)
            })
            .collect();
        assert!(lift_spans(&pts, None).is_empty());
    }

    #[test]
    fn straight_retrace_downhill_rescues_stairs() {
        // Vineyard stairs: climbed straight, walked straight back down.
        let up = climb(9.0e-5, 2.6, false, 80);
        let mut down = up.clone();
        down.reverse();
        let tracks: Vec<(&str, &[GpsPoint])> =
            vec![("up", up.as_slice()), ("down", down.as_slice())];
        let confirmed = confirmed_lift_spans_tuned(&tracks, &[], &Tunables::DEFAULT);
        assert!(confirmed.iter().all(|c| c.is_empty()));
    }

    #[test]
    fn weaving_descent_does_not_rescue_lift() {
        // Riders weave under the lift line; the line stays carried ground.
        let up = climb(9.0e-5, 2.6, false, 80);
        let down: Vec<GpsPoint> = (0..80)
            .map(|i| {
                let t = 79 - i;
                let lng = 7.0 + if i % 2 == 0 { 2.0e-4 } else { -2.0e-4 };
                GpsPoint::with_elevation(46.0 + 9.0e-5 * t as f64, lng, 2.6 * t as f64)
            })
            .collect();
        let tracks: Vec<(&str, &[GpsPoint])> =
            vec![("up", up.as_slice()), ("down", down.as_slice())];
        let confirmed = confirmed_lift_spans_tuned(&tracks, &[], &Tunables::DEFAULT);
        assert_eq!(confirmed[0].len(), 1);
    }

    /// Timestamps for `climb` geometry at a constant ground speed;
    /// steps are ~10 m apart.
    fn times_at(pts: &[GpsPoint], speed_ms: f64) -> Vec<f64> {
        let mut t = vec![0.0f64];
        for w in pts.windows(2) {
            let d = crate::geo_utils::haversine_distance(&w[0], &w[1]);
            t.push(t.last().unwrap() + d / speed_ms);
        }
        t
    }

    #[test]
    fn slow_timed_climb_is_not_lift() {
        // Straight and steep enough to be a lift by geometry, but timed
        // at hiking pace: the velocity veto keeps it human ground.
        let pts = climb(9.0e-5, 2.6, false, 80);
        let secs = times_at(&pts, 0.7);
        assert!(lift_spans(&pts, Some(&secs)).is_empty());
    }

    #[test]
    fn carried_speed_confirms_lift() {
        let pts = climb(9.0e-5, 2.6, false, 80);
        let secs = times_at(&pts, 4.0);
        assert_eq!(lift_spans(&pts, Some(&secs)).len(), 1);
    }

    #[test]
    fn far_blobs_cluster_apart_and_a_bridge_joins_them() {
        let near: Vec<GpsPoint> = (0..10)
            .map(|i| GpsPoint::new(46.0 + 1.0e-4 * i as f64, 7.0))
            .collect();
        let far: Vec<GpsPoint> = (0..10)
            .map(|i| GpsPoint::new(37.0 + 1.0e-4 * i as f64, 7.0))
            .collect();
        let tracks: Vec<(&str, &[GpsPoint])> =
            vec![("north", near.as_slice()), ("south", far.as_slice())];
        let clusters = geo_clusters(&tracks, Tunables::DEFAULT.cluster_gap_m);
        assert_eq!(clusters.len(), 2);
        assert_eq!(clusters[0], vec![1], "south-west cluster orders first");
        assert_eq!(clusters[1], vec![0]);

        let bridge: Vec<GpsPoint> = (0..=90)
            .map(|i| GpsPoint::new(37.0 + 0.1 * i as f64, 7.0))
            .collect();
        let tracks: Vec<(&str, &[GpsPoint])> = vec![
            ("north", near.as_slice()),
            ("south", far.as_slice()),
            ("bridge", bridge.as_slice()),
        ];
        assert_eq!(
            geo_clusters(&tracks, Tunables::DEFAULT.cluster_gap_m).len(),
            1,
            "a track spanning both grounds bridges them"
        );
    }

    #[test]
    fn halted_cabin_is_still_lift() {
        // A mid-ride loading halt drags the mean but occupies a single
        // distance window; the median windowed speed stays carried.
        let pts = climb(9.0e-5, 2.6, false, 80);
        let mut secs = times_at(&pts, 4.0);
        for s in secs.iter_mut().skip(40) {
            *s += 240.0;
        }
        assert_eq!(lift_spans(&pts, Some(&secs)).len(), 1);
    }

    /// A line of points heading north at ~10 m spacing, offset east.
    fn row(east_m: f64, n: usize) -> Vec<GpsPoint> {
        (0..n)
            .map(|i| GpsPoint::new(46.0 + 9.0e-5 * i as f64, 7.0 + east_m / 77_000.0))
            .collect()
    }

    fn accept(line: &[GpsPoint], grid: &CellGrid) -> CellMap<Vec<(GpsPoint, u32)>> {
        let mut map: CellMap<Vec<(GpsPoint, u32)>> = Default::default();
        for p in line {
            map.entry(grid.cell_of(p.latitude, p.longitude))
                .or_default()
                .push((*p, 0));
        }
        map
    }

    #[test]
    fn probe_beside_accepted_line_is_represented() {
        let grid = CellGrid::new(100.0, 46.0);
        let accepted = accept(&row(0.0, 100), &grid);
        let shared: Vec<TrackSet> = vec![[1u32, 2, 3].into_iter().collect()];
        let cand: TrackSet = [1u32, 2, 3].into_iter().collect();
        let mask = probe_mask(
            &row(30.0, 100),
            &accepted,
            &shared,
            &cand,
            &|_| false,
            0.5,
            &grid,
            100.0,
        );
        assert!(mask.iter().all(|&m| m), "30 m offset is braid width");
        let mask = probe_mask(
            &row(300.0, 100),
            &accepted,
            &shared,
            &cand,
            &|_| false,
            0.5,
            &grid,
            100.0,
        );
        assert!(mask.iter().all(|&m| !m), "300 m offset is distinct ground");
    }

    #[test]
    fn cell_ground_is_represented_only_within_a_cell_size_of_shared_traffic() {
        let grid = CellGrid::new(100.0, 46.0);
        let accepted = accept(&row(0.0, 100), &grid);
        let shared: Vec<TrackSet> = vec![[1u32, 2, 3].into_iter().collect()];
        let foreign: Vec<TrackSet> = vec![[7u32, 8, 9].into_iter().collect()];
        let riders: TrackSet = [1u32, 2, 3].into_iter().collect();
        let at = |east_m: f64| GpsPoint::new(46.0 + 9.0e-5 * 50.0, 7.0 + east_m / 77_000.0);
        let represents = |east_m: f64, traffic: &TrackSet, tracks: &[TrackSet]| {
            AcceptedGround {
                points: &accepted,
                tracks,
                grid: &grid,
                same_traffic: 0.5,
                cell_size: 100.0,
            }
            .represents(&at(east_m), traffic)
        };
        let line_cell = grid.cell_of(at(0.0).latitude, at(0.0).longitude);
        let far_cell = grid.cell_of(at(150.0).latitude, at(150.0).longitude);
        assert_eq!(
            (far_cell.1 - line_cell.1).abs(),
            1,
            "the 150 m case sits in the line's neighbouring backoff cell"
        );
        assert!(
            represents(60.0, &riders, &shared),
            "60 m from a shared line is drawn"
        );
        assert!(
            !represents(150.0, &riders, &shared),
            "150 m away is free, though the line is in the neighbouring backoff cell"
        );
        assert!(
            !represents(60.0, &riders, &foreign),
            "a line sharing none of the cell's traffic does not draw it"
        );
        assert!(
            represents(60.0, &TrackSet::default(), &foreign),
            "a cell with no recorded traffic is drawn by any line within reach"
        );
    }

    #[test]
    fn a_ring_cell_with_the_remainders_traffic_joins_it_before_the_floor() {
        let riders: TrackSet = (0u32..12).collect();
        let crowd: TrackSet = (0u32..42).collect();
        let few: TrackSet = (30u32..34).collect();
        let remainder = Supernode {
            cells: vec![(10, 10)],
            tracks: riders.clone(),
        };
        let cell_tracks: CellMap<TrackSet> = [
            ((10, 10), riders.clone()),
            ((10, 11), riders.clone()),
            ((10, 12), riders.clone()),
            ((11, 9), crowd),
            ((9, 10), few),
        ]
        .into_iter()
        .collect();
        let held: CellSet = [(10, 11), (10, 12), (11, 9), (9, 10), (30, 30)]
            .into_iter()
            .collect();
        let joined = ring_join(&remainder, &held, &cell_tracks, 0.5);
        assert_eq!(
            joined,
            vec![(10, 11)],
            "only an adjacent ring cell of the same traffic joins: not a \
             cell two away, a crowded one or a quiet one"
        );
        assert!(ring_join(&remainder, &CellSet::default(), &cell_tracks, 0.5).is_empty());
    }

    #[test]
    fn a_short_pooled_remainder_run_by_enough_riders_is_named() {
        let grid = CellGrid::new(100.0, 46.0);
        let config = SectionConfig::default();
        let cells: Vec<Cell> = vec![(51_312, 5_675)];
        let riders: TrackSet = (0u32..12).collect();
        let record = short_remainder_record(&cells, &riders, &grid, &config)
            .expect("12 riders ran ground the pool dropped");
        assert!(matches!(
            record.reason,
            BoundaryReason::ShortRemainder {
                cells: 1,
                riders: 12
            }
        ));
        let (lat, lng) = grid.centre_of(cells[0]);
        assert_eq!((record.latitude, record.longitude), (lat, lng));
        assert!(record.section_ids.is_empty());

        let few: TrackSet = (0u32..config.min_activities - 1).collect();
        assert!(short_remainder_record(&cells, &few, &grid, &config).is_none());
        assert!(short_remainder_record(&[], &riders, &grid, &config).is_none());
    }

    #[test]
    fn leftover_ground_is_what_no_line_within_a_cell_size_draws() {
        // A node of cells along an 800 m east-west strip, drawn over its
        // first 200 m. An accepted line of the cells' own riders runs 150
        // m north of the strip, in the neighbouring backoff row.
        let grid = CellGrid::new(100.0, 46.0);
        let at = |x: f64, y: f64| GpsPoint::new(46.0 + y / 111_320.0, 7.0 + x / 77_000.0);
        let along =
            |y: f64| -> Vec<GpsPoint> { (0..=80).map(|i| at(10.0 * f64::from(i), y)).collect() };
        let strip = along(0.0);
        let mut cells: Vec<Cell> = strip
            .iter()
            .map(|p| grid.cell_of(p.latitude, p.longitude))
            .collect::<HashSet<_>>()
            .into_iter()
            .collect();
        cells.sort_unstable();
        let riders: TrackSet = [1u32, 2, 3].into_iter().collect();
        let foreign: TrackSet = [7u32, 8, 9].into_iter().collect();
        let cell_tracks: CellMap<TrackSet> = cells.iter().map(|c| (*c, riders.clone())).collect();
        let drawn = &strip[..=20];
        let index = |lines: &[&[GpsPoint]]| {
            let mut accepted: CellMap<Vec<(GpsPoint, u32)>> = Default::default();
            for (ai, line) in lines.iter().enumerate() {
                for p in line.iter().step_by(3) {
                    accepted
                        .entry(grid.cell_of(p.latitude, p.longitude))
                        .or_default()
                        .push((*p, ai as u32));
                }
            }
            accepted
        };
        let leftover = |accepted: &CellMap<Vec<(GpsPoint, u32)>>, tracks: &[TrackSet]| {
            leftover_cells(
                &cells,
                drawn,
                &grid,
                &cell_tracks,
                &AcceptedGround {
                    points: accepted,
                    tracks,
                    grid: &grid,
                    same_traffic: 0.5,
                    cell_size: 100.0,
                },
            )
        };
        let beside_line = |c: &Cell| {
            drawn.iter().any(|p| {
                let pc = grid.cell_of(p.latitude, p.longitude);
                (pc.0 - c.0).abs() <= 1 && (pc.1 - c.1).abs() <= 1
            })
        };
        let reach = |c: &Cell, lines: &[&[GpsPoint]]| {
            let (la, ln) = grid.centre_of(*c);
            let centre = GpsPoint::new(la, ln);
            lines.iter().any(|line| {
                line.iter()
                    .step_by(3)
                    .any(|p| crate::geo_utils::haversine_distance(&centre, p) < 100.0)
            })
        };

        // A sharing line 150 m away draws nothing of the strip: the cells
        // beyond the drawn line's own neighbourhood and a cell size from
        // it are a remainder, though the line sits in the next backoff row.
        let north = along(150.0);
        let lines: [&[GpsPoint]; 2] = [drawn, &north];
        let accepted = index(&lines);
        let free = leftover(&accepted, &[riders.clone(), riders.clone()]);
        let expected: Vec<Cell> = cells
            .iter()
            .copied()
            .filter(|c| !beside_line(c) && !reach(c, &lines))
            .collect();
        assert!(
            expected.len() >= 3,
            "the strip has ground beyond the drawn line"
        );
        assert_eq!(free, expected);

        // The drawn line frees the cells beside it even when the riders it
        // was drawn for share nothing with them, which is what makes every
        // re-queue smaller than the node it came from.
        let free = leftover(&accepted, &[foreign.clone(), foreign.clone()]);
        assert!(free.len() < cells.len());
        assert!(free.iter().all(|c| !beside_line(c)));

        // A line that shares the cells' traffic and runs within a cell size
        // of them represents their ground, so nothing is left over.
        let close = along(60.0);
        let accepted = index(&[drawn, &close]);
        let free = leftover(&accepted, &[riders.clone(), riders.clone()]);
        assert!(free.is_empty(), "a sharing line 60 m away draws the strip");

        // The same line ridden by others draws none of it.
        let free = leftover(&accepted, &[riders.clone(), foreign.clone()]);
        assert_eq!(
            free,
            cells
                .iter()
                .copied()
                .filter(|c| !beside_line(c))
                .collect::<Vec<_>>(),
            "a line 60 m away that shares no traffic leaves the ground free"
        );
    }

    #[test]
    fn a_foreign_populations_line_represents_nothing() {
        // The other bank of a river sits a braid width away in plan,
        // but its users never run this side: the candidate keeps its
        // ground. Regression: the south Rhone bank (99 exclusive
        // tracks) was suffocated by the north bank's accepted line.
        let grid = CellGrid::new(100.0, 46.0);
        let accepted = accept(&row(0.0, 100), &grid);
        let foreign: Vec<TrackSet> = vec![[7u32, 8, 9].into_iter().collect()];
        let cand: TrackSet = [1u32, 2, 3, 4].into_iter().collect();
        let mask = probe_mask(
            &row(60.0, 100),
            &accepted,
            &foreign,
            &cand,
            &|_| false,
            0.5,
            &grid,
            100.0,
        );
        assert!(
            mask.iter().all(|&m| !m),
            "a line whose users never run this corridor cannot represent it"
        );
        let sharing: Vec<TrackSet> = vec![[1u32, 2, 7].into_iter().collect()];
        let mask = probe_mask(
            &row(60.0, 100),
            &accepted,
            &sharing,
            &cand,
            &|_| false,
            0.5,
            &grid,
            100.0,
        );
        assert!(
            mask.iter().all(|&m| m),
            "a line carrying half the candidate's users still represents it"
        );
    }

    #[test]
    fn crossing_islands_bridge_but_long_overlap_splits() {
        // 10 m point spacing: cum[i] = 10 * i.
        let cum: Vec<f64> = (0..40).map(|i| 10.0 * i as f64).collect();
        let mut mask = vec![false; 40];
        for m in mask.iter_mut().skip(18).take(3) {
            *m = true; // 30 m contact: an incidental crossing
        }
        let runs = unrepresented_runs(&mask, &cum, 100.0);
        assert_eq!(runs, vec![(0, 40)], "short island bridges");
        for m in mask.iter_mut().skip(18).take(15) {
            *m = true; // 150 m of real duplication
        }
        let runs = unrepresented_runs(&mask, &cum, 100.0);
        assert_eq!(runs, vec![(0, 18), (33, 40)], "long overlap splits runs");
    }

    #[test]
    fn straight_line_has_no_self_pass() {
        let pen = self_pass_penalty(&row(0.0, 100), 20.0, 100.0);
        assert!(pen < 0.02, "a single straight pass never revisits: {pen}");
    }

    #[test]
    fn out_and_back_revisits_its_outbound_leg() {
        let out = row(0.0, 60);
        let mut pts = out.clone();
        pts.extend(out.into_iter().rev().skip(1));
        let pen = self_pass_penalty(&pts, 20.0, 100.0);
        // The retracing half scores far above a single pass (~0); the
        // turnaround and the start-adjacent tail are legitimately exempt.
        assert!(
            pen > 0.3,
            "the return leg retraces the outbound ground: {pen}"
        );
    }

    #[test]
    fn closed_loop_join_is_exempt() {
        // A square circuit back to the start: each edge is fresh ground
        // ~300 m from any other, only the final vertex meets the first,
        // and the opening gap exempts that join.
        let s = 30i32;
        let (n, e) = (9.0e-5, 1.3e-4);
        let mut pts = Vec::new();
        for i in 0..s {
            pts.push(GpsPoint::new(46.0 + n * i as f64, 7.0));
        }
        for i in 0..s {
            pts.push(GpsPoint::new(46.0 + n * s as f64, 7.0 + e * i as f64));
        }
        for i in 0..s {
            pts.push(GpsPoint::new(46.0 + n * (s - i) as f64, 7.0 + e * s as f64));
        }
        for i in 0..=s {
            pts.push(GpsPoint::new(46.0, 7.0 + e * (s - i) as f64));
        }
        let pen = self_pass_penalty(&pts, 20.0, 100.0);
        assert!(pen < 0.05, "a clean loop only rejoins at the start: {pen}");
    }

    #[test]
    fn support_counts_contributor_passes_not_strangers_or_clips() {
        // Two corridor traversals (one a braid row over), one that
        // continues onto a private tail, and a perpendicular crossing.
        // Corridor ground is supported by all three traversals, tail
        // ground by its one rider alone; the crossing's corner clip
        // lends nothing, and a non-contributor lends nothing anywhere.
        let corridor = row(0.0, 60);
        let braid = row(30.0, 60);
        let with_tail = row(0.0, 120);
        let cross: Vec<GpsPoint> = (0..60)
            .map(|i| {
                GpsPoint::new(
                    46.0 + 9.0e-5 * 30.0,
                    7.0 + (i as f64 * 10.0 - 300.0) / 77_000.0,
                )
            })
            .collect();
        let tracks: Vec<(&str, &[GpsPoint])> = vec![
            ("a", corridor.as_slice()),
            ("b", braid.as_slice()),
            ("c", with_tail.as_slice()),
            ("x", cross.as_slice()),
        ];
        let coverage = build_coverage_grid(
            &tracks,
            &[],
            100.0,
            &Tunables::DEFAULT,
            &mut LeafMemos::default(),
        );
        let cell_set: CellSet = with_tail
            .iter()
            .chain(braid.iter())
            .flat_map(|p| {
                let c = coverage.grid.cell_of(p.latitude, p.longitude);
                (-1..=1i32).flat_map(move |dy| (-1..=1i32).map(move |dx| (c.0 + dy, c.1 + dx)))
            })
            .collect();
        // The crossing is deliberately NOT a contributor; c's fragment
        // status is irrelevant here, every qualifying pass counts.
        let portions: Vec<Portion> =
            vec![(0, 0, 60, 600.0), (1, 0, 60, 600.0), (2, 0, 120, 1200.0)];
        let support = candidate_support(
            &mut LeafMemos::default(),
            &portions,
            &cell_set,
            &coverage,
            &tracks,
            100.0,
            &vec![None; tracks.len()],
        );
        let mid = coverage
            .grid
            .cell_of(corridor[30].latitude, corridor[30].longitude);
        assert_eq!(support[&mid], 3, "braid row lends the lane support");
        let tail = coverage
            .grid
            .cell_of(with_tail[100].latitude, with_tail[100].longitude);
        assert_eq!(support[&tail], 1, "a tail is its one rider's alone");
    }

    #[test]
    fn a_minority_branch_behind_a_cliff_clips_but_a_taper_does_not() {
        // Twenty tracks run a 600 m body east; only two turn north for a
        // 200 m branch. The branch is short, thin, and behind a cliff, so
        // it leaves the display; a body that instead tapers gradually to
        // the same thinness keeps its full length.
        let east = |m: f64| -> Vec<GpsPoint> {
            let n = (m / 10.0) as usize;
            (0..=n)
                .map(|i| GpsPoint::new(46.0, 7.0 + i as f64 * 10.0 / 77_000.0))
                .collect()
        };
        let end_lng = 7.0 + 600.0 / 77_000.0;
        let mut branch = east(600.0);
        branch.extend((1..=20).map(|i| GpsPoint::new(46.0 + i as f64 * 10.0 / 111_132.0, end_lng)));
        let mut tracks: Vec<Vec<GpsPoint>> = (0..20).map(|_| east(600.0)).collect();
        tracks[0] = branch.clone();
        tracks[1] = branch.clone();
        let views: Vec<(&str, &[GpsPoint])> = tracks.iter().map(|t| ("", t.as_slice())).collect();
        let portions: Vec<Portion> = tracks
            .iter()
            .enumerate()
            .map(|(i, t)| (i, 0, t.len(), 0.0))
            .collect();
        let index = portion_point_index(&portions, &views, 46.0, 25.0);
        let (s, e) = minority_end_clip(&branch, &index, 46.0, 25.0, 25.0);
        let kept = crate::matching::calculate_route_distance(&branch[s..e]);
        assert_eq!(s, 0, "the busy body start is kept");
        assert!(
            (540.0..=680.0).contains(&kept),
            "the north branch is clipped back to the ~600 m body, got {kept:.0}"
        );

        // Gradual taper: twenty bodies, each 20 m shorter than the last,
        // so support falls one track per step. No cliff, kept whole.
        let taper: Vec<Vec<GpsPoint>> = (0..20).map(|i| east(600.0 - i as f64 * 20.0)).collect();
        let tviews: Vec<(&str, &[GpsPoint])> = taper.iter().map(|t| ("", t.as_slice())).collect();
        let tportions: Vec<Portion> = taper
            .iter()
            .enumerate()
            .map(|(i, t)| (i, 0, t.len(), 0.0))
            .collect();
        let tindex = portion_point_index(&tportions, &tviews, 46.0, 25.0);
        let n = taper[0].len();
        assert_eq!(
            minority_end_clip(&taper[0], &tindex, 46.0, 25.0, 25.0),
            (0, n),
            "a gradual taper is not a branch"
        );
    }

    #[test]
    fn out_and_back_scores_high_but_a_through_line_does_not() {
        // Out along a street and back over it: closed and antiparallel.
        let out = row(0.0, 50);
        let mut there_back = out.clone();
        there_back.extend(out.into_iter().rev().skip(1));
        assert!(
            out_and_back_penalty(&there_back, 20.0, 100.0) > 0.6,
            "a forward-and-reverse runs back over its own ground"
        );
        // A single straight pass ends far from its start: never scored.
        assert_eq!(out_and_back_penalty(&row(0.0, 50), 20.0, 100.0), 0.0);
    }

    #[test]
    fn tight_corner_on_a_closed_loop_is_not_an_out_and_back() {
        // A closed lap whose entry corner is hairpin-tight: the legs
        // into and out of the corner run antiparallel within `near`,
        // but only a corner's arc apart along the line, the corner's
        // own shape, not a retrace. An out-and-back's antiparallel
        // pairs sit a full out-leg apart. Regression: an
        // athletics oval charged its own entry corner 0.064, failed
        // the clean bar, and lost the closed-lap render to a
        // lap-plus-stem pass.
        let mut xy: Vec<(f64, f64)> = Vec::new();
        for i in 0..=6 {
            xy.push((5.0 * i as f64, 0.0));
        }
        for i in 1..6 {
            let a = -std::f64::consts::FRAC_PI_2 + std::f64::consts::PI * i as f64 / 6.0;
            xy.push((30.0 + 7.5 * a.cos(), 7.5 + 7.5 * a.sin()));
        }
        for i in (0..=6).rev() {
            xy.push((5.0 * i as f64, 15.0));
        }
        // Wide return arc closing the loop from (0, 15) back to (0, 0).
        let r = (55.0f64 * 55.0 + 7.5 * 7.5).sqrt();
        let a0 = (7.5f64).atan2(55.0);
        for i in 1..=72 {
            let a = a0 + (2.0 * std::f64::consts::PI - 2.0 * a0) * i as f64 / 72.0;
            xy.push((-55.0 + r * a.cos(), 7.5 + r * a.sin()));
        }
        let pts: Vec<GpsPoint> = xy
            .iter()
            .map(|&(x, y)| {
                GpsPoint::new(
                    46.0 + y / 111_132.0,
                    7.0 + x / (111_320.0 * 46.0f64.to_radians().cos()),
                )
            })
            .collect();
        assert_eq!(
            out_and_back_penalty(&pts, 20.0, 100.0),
            0.0,
            "a tight corner is the loop's own shape, not a retrace"
        );
        assert_eq!(
            self_pass_penalty(&pts, 20.0, 100.0),
            0.0,
            "a single closed lap never revisits its own ground"
        );
    }

    #[test]
    fn switchback_climb_is_not_an_out_and_back() {
        // Hairpins with antiparallel legs, but the line climbs away and
        // ends far from its start, so the closed-line gate never fires.
        let mut pts = Vec::new();
        for leg in 0..6 {
            let base = 46.0 + 6.0e-4 * leg as f64;
            let east = leg % 2 == 0;
            for i in 0..20 {
                let lng = if east {
                    7.0 + 1.3e-4 * i as f64
                } else {
                    7.0 + 1.3e-4 * (20 - i) as f64
                };
                pts.push(GpsPoint::new(base + 3.0e-5 * i as f64, lng));
            }
        }
        assert_eq!(
            out_and_back_penalty(&pts, 20.0, 100.0),
            0.0,
            "a switchback climbs away; its hairpins are not a retrace"
        );
    }

    /// Scenario: a straight line 287 m long, its points 7 m apart, stored
    /// from its south end and then turned end for end.
    /// Expected behaviour: both stored orders keep the same points as
    /// stations, since the station walk starts from the same end either way.
    #[test]
    fn line_stations_keep_the_same_points_whichever_way_a_line_is_stored() {
        let line: Vec<GpsPoint> = (0..=41)
            .map(|i| GpsPoint::new(46.0 + i as f64 * 7.0 / 111_320.0, 7.0))
            .collect();
        let turned: Vec<GpsPoint> = line.iter().rev().copied().collect();
        let kept = |l: &[GpsPoint]| -> Vec<GpsPoint> {
            let (_, stations) = line_stations(l);
            let mut points: Vec<GpsPoint> = stations.iter().map(|&k| l[k]).collect();
            points.sort_by(|a, b| a.latitude.total_cmp(&b.latitude));
            points
        };
        assert_eq!(kept(&line), kept(&turned));
    }
}

#[cfg(test)]
mod seam_tests {
    use super::*;

    fn sec(id: &str, visits: u32, pts: Vec<GpsPoint>) -> FrequentSection {
        let dist = crate::matching::calculate_route_distance(&pts);
        FrequentSection {
            id: id.to_string(),
            name: None,
            sport_type: "All".to_string(),
            polyline: pts,
            representative_activity_id: "a".to_string(),
            representative_range: None,
            representative_reversed: false,
            activity_ids: vec!["a".to_string()],
            activity_portions: Vec::new(),
            visit_count: visits,
            distance_meters: dist,
            activity_traces: HashMap::new(),
            confidence: 1.0,
            observation_count: visits,
            average_spread: 0.0,
            point_density: Vec::new(),
            scale: None,
            is_user_defined: false,
            stability: 1.0,
            elevation_gain_m: None,
            avg_grade_percent: None,
            version: 1,
            updated_at: None,
            created_at: None,
            enrichment: Default::default(),
            rank: None,
        }
    }

    fn east_line(x0: f64, x1: f64, y: f64) -> Vec<GpsPoint> {
        let m_lng = 111_320.0 * 46.0f64.to_radians().cos();
        let n = ((x1 - x0).abs() / 10.0) as usize;
        (0..=n)
            .map(|k| {
                let x = x0 + (x1 - x0) * k as f64 / n as f64;
                GpsPoint::new(46.0 + y / 111_132.0, 7.0 + x / m_lng)
            })
            .collect()
    }

    /// The clip is a display adjustment and nothing else. The traffic on the
    /// ground did not change when the line the user sees got shorter, so the
    /// population the redraw measured stands, and a contributor whose coverage
    /// sat entirely in the clipped tail still counts toward the section. A
    /// comment said so and was 300 lines from the code it described, which is
    /// how this came to be read as a bug twice.
    #[test]
    fn the_clip_moves_the_line_and_leaves_the_population_alone() {
        let busy = east_line(0.0, 1000.0, 0.0);
        let mut quiet = east_line(800.0, 1000.0, 10.0);
        quiet.extend(east_line(1010.0, 1780.0, 40.0));
        let mut sections = vec![sec("s_busy", 73, busy), sec("s_quiet", 65, quiet)];
        sections[1].activity_ids = vec!["a".to_string(), "b".to_string(), "c".to_string()];
        sections[1].activity_portions = vec![
            SectionPortion {
                activity_id: "a".to_string(),
                start_index: 0,
                end_index: 40,
                distance_meters: 400.0,
                direction: crate::Direction::Same,
            },
            SectionPortion {
                activity_id: "b".to_string(),
                start_index: 0,
                end_index: 12,
                distance_meters: 120.0,
                direction: crate::Direction::Same,
            },
        ];
        sections[1].representative_range = Some((0, 96));
        let before = sections[1].clone();

        let mut records = Vec::new();
        reconcile_seam_overruns(&mut sections, 46.0, 150.0, &mut records);

        let after = &sections[1];
        assert!(
            after.polyline.len() < before.polyline.len(),
            "the quieter line clips back to the meet"
        );
        assert!(after.distance_meters < before.distance_meters);
        assert_ne!(after.representative_range, before.representative_range);

        assert_eq!(after.visit_count, before.visit_count);
        assert_eq!(after.activity_ids, before.activity_ids);
        assert_eq!(
            after.activity_portions.len(),
            before.activity_portions.len(),
            "a contributor whose pass sat in the clipped end still counts"
        );
        assert_eq!(
            after.activity_portions[1].end_index, before.activity_portions[1].end_index,
            "the portions are the pre-clip line's and are not re-cut"
        );
    }

    #[test]
    fn an_overrunning_tail_clips_back_to_the_meet() {
        // The busier line covers x 0..1000; the quieter neighbour's
        // opening 200 m runs a GPS-drift lane (10 m) alongside it
        // before diverging east. The quieter line clips to the meet;
        // the busier keeps its full render. Regression: full
        // sec_all_146/149 double-drew ~200 m of the same trail from
        // two activities' traces.
        let busy = east_line(0.0, 1000.0, 0.0);
        let mut quiet = east_line(800.0, 1000.0, 10.0);
        quiet.extend(east_line(1010.0, 1780.0, 40.0));
        let mut sections = vec![sec("s_busy", 73, busy.clone()), sec("s_quiet", 65, quiet)];
        let mut records = Vec::new();
        reconcile_seam_overruns(&mut sections, 46.0, 150.0, &mut records);
        assert_eq!(
            sections[0].polyline.len(),
            busy.len(),
            "the busier line must keep its full render"
        );
        let [record] = records.as_slice() else {
            panic!("one clip, one record, got {}", records.len());
        };
        let BoundaryReason::SeamClip {
            clipped_metres,
            kept_metres,
        } = &record.reason
        else {
            panic!("the seam pass records a SeamClip, got {:?}", record.reason);
        };
        assert_eq!(record.section_ids, ["s_quiet"]);
        // The 200 m lane plus the 31 m jump onto the diverging leg.
        assert!(
            (225.0..=237.0).contains(clipped_metres),
            "the overrun is the clip, got {clipped_metres:.0}"
        );
        assert!(
            (kept_metres - sections[1].distance_meters).abs() < 1e-6,
            "kept metres is the line that remains"
        );
        assert!(
            (record.longitude - sections[1].polyline[0].longitude).abs() < 1e-9,
            "the record sits at the meet the line now starts from"
        );
        let q0 = &sections[1].polyline[0];
        let m_lng = 111_320.0 * 46.0f64.to_radians().cos();
        let qx = (q0.longitude - 7.0) * m_lng;
        assert!(
            qx > 990.0,
            "quieter line still starts at x {qx:.0}: the overrun did not clip to the meet"
        );
    }

    #[test]
    fn a_meeting_end_is_not_an_overrun() {
        // Chain members whose ends merely touch within tolerance for a
        // few metres must keep their renders.
        let a = east_line(0.0, 1000.0, 0.0);
        let b = east_line(990.0, 1990.0, 8.0);
        let mut sections = vec![sec("s_a", 40, a.clone()), sec("s_b", 30, b.clone())];
        let mut records = Vec::new();
        reconcile_seam_overruns(&mut sections, 46.0, 150.0, &mut records);
        assert_eq!(sections[0].polyline.len(), a.len());
        assert_eq!(sections[1].polyline.len(), b.len());
        assert!(records.is_empty(), "no clip, no record: {records:?}");
    }

    #[test]
    fn a_closed_ring_beside_a_busier_path_stays_whole() {
        // A lapped ring hugs the busier walking path around its own
        // ground: a revolution is self-justified, never an overrun.
        let m_lng = 111_320.0 * 46.0f64.to_radians().cos();
        let ring: Vec<GpsPoint> = (0..=60)
            .map(|k| {
                let a = std::f64::consts::PI * 2.0 * k as f64 / 60.0;
                GpsPoint::new(
                    46.0 + (70.0 * a.sin()) / 111_132.0,
                    7.0 + (70.0 + 70.0 * a.cos()) / m_lng,
                )
            })
            .collect();
        let path: Vec<GpsPoint> = (0..=80)
            .map(|k| {
                let a = std::f64::consts::PI * 2.0 * k as f64 / 80.0;
                GpsPoint::new(
                    46.0 + (85.0 * a.sin()) / 111_132.0,
                    7.0 + (70.0 + 85.0 * a.cos()) / m_lng,
                )
            })
            .collect();
        let ring_len = ring.len();
        let mut sections = vec![sec("s_path", 68, path), sec("s_ring", 9, ring)];
        reconcile_seam_overruns(&mut sections, 46.0, 150.0, &mut Vec::new());
        assert_eq!(
            sections[1].polyline.len(),
            ring_len,
            "the closed ring must keep its full revolution"
        );
    }

    #[test]
    fn parallel_streets_are_never_touched() {
        // Two genuinely parallel lines 40 m apart sit wider than the
        // drift scale and keep their full renders.
        let a = east_line(0.0, 1000.0, 0.0);
        let b = east_line(0.0, 1000.0, 40.0);
        let mut sections = vec![sec("s_a", 40, a.clone()), sec("s_b", 30, b.clone())];
        reconcile_seam_overruns(&mut sections, 46.0, 150.0, &mut Vec::new());
        assert_eq!(sections[0].polyline.len(), a.len());
        assert_eq!(sections[1].polyline.len(), b.len());
    }
}

#[cfg(test)]
mod cluster_order_tests {
    use super::*;

    fn track(lat: f64, lng: f64) -> Vec<GpsPoint> {
        (0..10)
            .map(|i| GpsPoint {
                latitude: lat + f64::from(i) * 0.00001,
                longitude: lng,
                elevation: None,
            })
            .collect()
    }

    /// Two clusters sharing a south-west corner must order by their lowest
    /// member index, not by whatever order the union-find map drained in.
    #[test]
    fn clusters_tied_on_a_corner_order_by_lowest_member() {
        let a = track(46.0, 7.0);
        let b = track(46.0, 7.5);
        let tracks: Vec<(&str, &[GpsPoint])> = vec![("a", &a), ("b", &b)];

        let first = geo_clusters(&tracks, 50.0);
        for _ in 0..20 {
            assert_eq!(
                geo_clusters(&tracks, 50.0),
                first,
                "the cluster order changed between runs on the same input"
            );
        }
        let lowest: Vec<Option<&usize>> = first.iter().map(|members| members.first()).collect();
        let mut sorted = lowest.clone();
        sorted.sort();
        assert_eq!(
            lowest, sorted,
            "clusters must come out in lowest-member order"
        );
    }
}

#[cfg(test)]
mod portion_flag_tests {
    use super::*;
    use crate::Direction;

    fn line_north(n: usize) -> Vec<GpsPoint> {
        (0..n)
            .map(|i| GpsPoint {
                latitude: 47.0 + i as f64 * 0.0005,
                longitude: 8.0,
                elevation: None,
            })
            .collect()
    }

    fn section_with(polyline: Vec<GpsPoint>, portions: Vec<SectionPortion>) -> FrequentSection {
        let dist = crate::matching::calculate_route_distance(&polyline);
        FrequentSection {
            id: "sec".to_string(),
            name: None,
            sport_type: "All".to_string(),
            polyline,
            representative_activity_id: "a".to_string(),
            representative_range: None,
            representative_reversed: false,
            activity_ids: vec!["a".to_string()],
            activity_portions: portions,
            visit_count: 1,
            distance_meters: dist,
            activity_traces: HashMap::new(),
            confidence: 1.0,
            observation_count: 1,
            average_spread: 0.0,
            point_density: Vec::new(),
            scale: None,
            is_user_defined: false,
            stability: 1.0,
            elevation_gain_m: None,
            avg_grade_percent: None,
            version: 1,
            updated_at: None,
            created_at: None,
            enrichment: Default::default(),
            rank: None,
        }
    }

    fn portion(start: u32, end: u32, direction: Direction) -> SectionPortion {
        SectionPortion {
            activity_id: "a".to_string(),
            start_index: start,
            end_index: end,
            distance_meters: 100.0,
            direction,
        }
    }

    /// Expected behaviour: the flag says which way the lap runs along the line
    /// the section emits, whatever line the portion was originally cut on.
    #[test]
    fn a_lap_against_the_emitted_line_reads_reverse() {
        let track = line_north(12);
        let mut against = line_north(12);
        against.reverse();
        let seconds: Vec<f64> = (0..8).map(|i| i as f64).collect();
        let tracks: HashMap<&str, (&[GpsPoint], &[f64])> =
            [("a", (track.as_slice(), seconds.as_slice()))]
                .into_iter()
                .collect();

        let mut sections = vec![
            section_with(against, vec![portion(0, 12, Direction::Same)]),
            section_with(line_north(12), vec![portion(0, 12, Direction::Reverse)]),
        ];
        reorient_portion_flags(
            &mut sections,
            &tracks,
            &SectionConfig::default(),
            &mut PassMemo::default(),
        );

        assert_eq!(
            sections[0].activity_portions[0].direction,
            Direction::Reverse
        );
        assert_eq!(sections[1].activity_portions[0].direction, Direction::Same);
    }

    /// Scenario: a row's range runs the line and carries on past its end, then
    /// comes back to the line's start along a street clear of the line, so its
    /// two ends project onto the same end of the line.
    ///
    /// Expected behaviour: the flag is the direction of the pass the row
    /// holds over the line, whatever flag the cut gave it.
    #[test]
    fn a_row_that_leaves_the_line_and_returns_reads_its_pass() {
        let up = line_north(12);
        let top = up[11];
        let back: Vec<GpsPoint> = (0..12)
            .map(|i| GpsPoint {
                latitude: top.latitude - i as f64 * 0.0005,
                longitude: 8.0 + 0.002,
                elevation: None,
            })
            .collect();
        let track: Vec<GpsPoint> = up
            .iter()
            .copied()
            .chain([GpsPoint {
                latitude: top.latitude,
                longitude: 8.001,
                elevation: None,
            }])
            .chain(back)
            .collect();
        let seconds: Vec<f64> = (0..track.len()).map(|i| i as f64).collect();
        let tracks: HashMap<&str, (&[GpsPoint], &[f64])> =
            [("a", (track.as_slice(), seconds.as_slice()))]
                .into_iter()
                .collect();

        let mut sections = vec![section_with(
            line_north(12),
            vec![portion(0, track.len() as u32, Direction::Reverse)],
        )];
        reorient_portion_flags(
            &mut sections,
            &tracks,
            &SectionConfig::default(),
            &mut PassMemo::default(),
        );

        assert_eq!(sections[0].activity_portions[0].direction, Direction::Same);
    }

    #[test]
    fn a_portion_the_pool_no_longer_holds_is_left_alone() {
        let tracks: HashMap<&str, (&[GpsPoint], &[f64])> = HashMap::new();
        let mut sections = vec![section_with(
            line_north(12),
            vec![portion(0, 12, Direction::Reverse)],
        )];
        reorient_portion_flags(
            &mut sections,
            &tracks,
            &SectionConfig::default(),
            &mut PassMemo::default(),
        );

        assert_eq!(
            sections[0].activity_portions[0].direction,
            Direction::Reverse
        );
    }

    #[test]
    fn a_portion_too_short_to_measure_keeps_its_flag() {
        let track = line_north(12);
        let seconds: Vec<f64> = (0..8).map(|i| i as f64).collect();
        let tracks: HashMap<&str, (&[GpsPoint], &[f64])> =
            [("a", (track.as_slice(), seconds.as_slice()))]
                .into_iter()
                .collect();
        let mut against = line_north(12);
        against.reverse();

        let mut sections = vec![section_with(against, vec![portion(0, 2, Direction::Same)])];
        reorient_portion_flags(
            &mut sections,
            &tracks,
            &SectionConfig::default(),
            &mut PassMemo::default(),
        );

        assert_eq!(sections[0].activity_portions[0].direction, Direction::Same);
    }

    /// An `end_index` past the track is clamped rather than panicking, which is
    /// the shape a stale carried portion carries.
    #[test]
    fn an_end_past_the_track_is_clamped() {
        let track = line_north(12);
        let seconds: Vec<f64> = (0..8).map(|i| i as f64).collect();
        let tracks: HashMap<&str, (&[GpsPoint], &[f64])> =
            [("a", (track.as_slice(), seconds.as_slice()))]
                .into_iter()
                .collect();
        let mut against = line_north(12);
        against.reverse();

        let mut sections = vec![section_with(
            against,
            vec![portion(0, 400, Direction::Same)],
        )];
        reorient_portion_flags(
            &mut sections,
            &tracks,
            &SectionConfig::default(),
            &mut PassMemo::default(),
        );

        assert_eq!(
            sections[0].activity_portions[0].direction,
            Direction::Reverse
        );
    }

    #[test]
    fn a_section_with_no_line_is_left_alone() {
        let track = line_north(12);
        let seconds: Vec<f64> = (0..8).map(|i| i as f64).collect();
        let tracks: HashMap<&str, (&[GpsPoint], &[f64])> =
            [("a", (track.as_slice(), seconds.as_slice()))]
                .into_iter()
                .collect();

        let mut sections = vec![section_with(
            line_north(2),
            vec![portion(0, 12, Direction::Same)],
        )];
        reorient_portion_flags(
            &mut sections,
            &tracks,
            &SectionConfig::default(),
            &mut PassMemo::default(),
        );

        assert_eq!(sections[0].activity_portions[0].direction, Direction::Same);
    }
}

/// Scenario: a section's line comes out in its representative's order, and
/// most of the section's laps may ride it the other way.
///
/// Expected behaviour: the line faces the way most laps ride, so they read
/// `Same` and start where they start; a section ridden about evenly both ways
/// keeps the direction it was drawn in, fold after fold.
#[cfg(test)]
mod majority_direction_tests {
    use super::*;
    use crate::Direction;

    const POINTS: usize = 40;

    /// A line running north, its elevation climbing with it.
    fn climbing_north() -> Vec<GpsPoint> {
        (0..POINTS)
            .map(|i| {
                GpsPoint::with_elevation(47.0 + i as f64 * 0.0005, 8.0, 400.0 + i as f64 * 2.0)
            })
            .collect()
    }

    fn descending_south() -> Vec<GpsPoint> {
        let mut line = climbing_north();
        line.reverse();
        line
    }

    /// One lap per id, each along the whole line: `north` of them climbing
    /// north and `south` of them descending south.
    fn laps(north: usize, south: usize) -> Vec<(String, Vec<GpsPoint>)> {
        (0..north)
            .map(|i| (format!("north{i:02}"), climbing_north()))
            .chain((0..south).map(|i| (format!("south{i:02}"), descending_south())))
            .collect()
    }

    fn lookup(laps: &[(String, Vec<GpsPoint>)]) -> HashMap<&str, (&[GpsPoint], &[f64])> {
        laps.iter()
            .map(|(id, pts)| (id.as_str(), (pts.as_slice(), &[][..])))
            .collect()
    }

    /// A section drawn along `polyline` with one portion per lap, its flags
    /// measured against the line, as a cluster's detection emits it.
    fn section(polyline: Vec<GpsPoint>, laps: &[(String, Vec<GpsPoint>)]) -> FrequentSection {
        let distance_meters = crate::matching::calculate_route_distance(&polyline);
        let mut s = FrequentSection {
            id: "sec".to_string(),
            name: None,
            sport_type: "Ride".to_string(),
            polyline,
            representative_activity_id: laps[0].0.clone(),
            representative_range: Some((0, POINTS as u32)),
            representative_reversed: false,
            activity_ids: laps.iter().map(|(id, _)| id.clone()).collect(),
            activity_portions: laps
                .iter()
                .map(|(id, _)| SectionPortion {
                    activity_id: id.clone(),
                    start_index: 0,
                    end_index: POINTS as u32,
                    distance_meters,
                    direction: Direction::Same,
                })
                .collect(),
            visit_count: laps.len() as u32,
            distance_meters,
            activity_traces: HashMap::new(),
            confidence: 1.0,
            observation_count: laps.len() as u32,
            average_spread: 0.0,
            point_density: Vec::new(),
            scale: None,
            is_user_defined: false,
            stability: 1.0,
            elevation_gain_m: None,
            avg_grade_percent: None,
            version: 1,
            updated_at: None,
            created_at: None,
            enrichment: Default::default(),
            rank: None,
        };
        enrich_section(&mut s, false);
        reorient_portion_flags(
            std::slice::from_mut(&mut s),
            &lookup(laps),
            &SectionConfig::default(),
            &mut PassMemo::default(),
        );
        s
    }

    /// The cold path's direction step: flags measured against the line, then
    /// the line turned to face the majority.
    fn orient(sections: &mut [FrequentSection], laps: &[(String, Vec<GpsPoint>)]) {
        reorient_portion_flags(
            sections,
            &lookup(laps),
            &SectionConfig::default(),
            &mut PassMemo::default(),
        );
        orient_to_majority(sections);
    }

    fn count(section: &FrequentSection, direction: Direction) -> usize {
        section
            .activity_portions
            .iter()
            .filter(|p| p.direction == direction)
            .count()
    }

    fn starts_south(section: &FrequentSection) -> bool {
        section.polyline[0].latitude < section.polyline[section.polyline.len() - 1].latitude
    }

    fn fold(
        existing: &[FrequentSection],
        fresh: FrequentSection,
        laps: &[(String, Vec<GpsPoint>)],
    ) -> FrequentSection {
        let out = resolve_fold(
            vec![fresh],
            Vec::new(),
            existing,
            &SectionUpdatePolicy::default(),
            &SectionConfig::default(),
            &lookup(laps),
            ResolveMemos {
                coverage: &mut HashMap::new(),
                passes: &mut PassMemo::default(),
            },
        );
        assert_eq!(out.catalogue.len(), 1, "the fold kept one section");
        assert_eq!(out.carried.len(), 1, "the fold carried the prior");
        out.catalogue.into_iter().next().unwrap()
    }

    #[test]
    fn a_line_most_laps_ride_against_turns_to_face_them() {
        let laps = laps(2, 8);
        let mut sections = vec![section(climbing_north(), &laps)];

        orient(&mut sections, &laps);

        assert!(
            !starts_south(&sections[0]),
            "the start sits at the north end, where 8 laps start"
        );
        assert_eq!(count(&sections[0], Direction::Same), 8);
        assert!(
            sections[0].representative_reversed,
            "the line reads its representative's slice backwards"
        );
        assert_eq!(count(&sections[0], Direction::Reverse), 2);
    }

    /// The profile is read in the order the line runs, so a turned line's
    /// climb becomes its descent.
    #[test]
    fn a_turned_line_reads_its_profile_the_way_it_now_runs() {
        let laps = laps(2, 8);
        let mut sections = vec![section(climbing_north(), &laps)];
        assert!(sections[0].elevation_gain_m.unwrap() > 50.0);

        orient(&mut sections, &laps);

        assert!(sections[0].elevation_gain_m.unwrap() < 1.0);
        assert!(sections[0].enrichment.elevation_loss_m.unwrap() > 50.0);
        assert!(sections[0].avg_grade_percent.unwrap() < 0.0);
    }

    #[test]
    fn a_line_most_laps_ride_with_stays_as_drawn() {
        let laps = laps(8, 2);
        let mut sections = vec![section(climbing_north(), &laps)];

        orient(&mut sections, &laps);

        assert!(starts_south(&sections[0]));
        assert_eq!(count(&sections[0], Direction::Same), 8);
        assert!(!sections[0].representative_reversed);
    }

    /// The bar is 60 per cent of the portions and a lead of two: both have to
    /// hold, and meeting both exactly is enough.
    #[test]
    fn the_line_turns_only_past_both_the_share_and_the_lead() {
        for (north, south, turns) in [
            (4, 6, true),
            (2, 3, false),
            (12, 13, false),
            (0, 2, true),
            (0, 1, false),
        ] {
            let laps = laps(north, south);
            let mut sections = vec![section(climbing_north(), &laps)];

            orient(&mut sections, &laps);

            assert_eq!(
                !starts_south(&sections[0]),
                turns,
                "{north} north, {south} south"
            );
        }
    }

    #[test]
    fn a_section_the_athlete_drew_is_never_turned() {
        let laps = laps(0, 10);
        let mut sections = vec![section(climbing_north(), &laps)];
        sections[0].is_user_defined = true;

        orient(&mut sections, &laps);

        assert!(starts_south(&sections[0]));
        assert_eq!(count(&sections[0], Direction::Reverse), 10);
    }

    /// A detected cut, measured and turned the way a cluster's detection
    /// leaves it before the fold sees it.
    fn cut(polyline: Vec<GpsPoint>, laps: &[(String, Vec<GpsPoint>)]) -> FrequentSection {
        let mut sections = vec![section(polyline, laps)];
        orient(&mut sections, laps);
        sections.pop().unwrap()
    }

    /// The fold carries a prior an older build drew north while 80 per cent
    /// of its laps ride south. The carried line is the fresh cut's, turned.
    #[test]
    fn a_fold_carries_the_fresh_cut_turned_to_its_majority() {
        let laps = laps(2, 8);
        let prior = section(climbing_north(), &laps);

        let out = fold(&[prior], cut(climbing_north(), &laps), &laps);

        assert!(!starts_south(&out));
        assert!(out.representative_reversed);
        assert_eq!(count(&out, Direction::Same), 8);
    }

    /// A section ridden 13 one way and 12 the other is never turned, so its
    /// line runs the way its representative rode, fold after fold, whichever
    /// way the prior ran. The direction is a function of the pool and not of
    /// the order the laps arrived in.
    #[test]
    fn a_near_even_section_keeps_its_representatives_order_across_folds() {
        let laps = laps(12, 13);
        for (drawn, south) in [(climbing_north(), false), (descending_south(), true)] {
            let prior = section(descending_south(), &laps);

            let once = fold(&[prior], cut(drawn.clone(), &laps), &laps);
            let twice = fold(
                std::slice::from_ref(&once),
                cut(drawn.clone(), &laps),
                &laps,
            );

            for out in [&once, &twice] {
                assert_eq!(!starts_south(out), south, "drawn south: {south}");
                assert!(!out.representative_reversed);
            }
        }
    }

    /// A pinned line holds its geometry, so the fold measures its laps against
    /// it and leaves it facing the way it was drawn.
    #[test]
    fn a_fold_never_turns_a_pinned_line() {
        let laps = laps(0, 10);
        let prior = section(climbing_north(), &laps);
        let out = resolve_fold(
            vec![section(climbing_north(), &laps)],
            Vec::new(),
            std::slice::from_ref(&prior),
            &SectionUpdatePolicy {
                pinned_ids: vec![prior.id.clone()],
                freeze_all_geometry: false,
            },
            &SectionConfig::default(),
            &lookup(&laps),
            ResolveMemos {
                coverage: &mut HashMap::new(),
                passes: &mut PassMemo::default(),
            },
        );

        let pinned = out
            .catalogue
            .iter()
            .find(|s| s.id == prior.id)
            .expect("the pin survives");
        assert!(starts_south(pinned));
        assert_eq!(count(pinned, Direction::Reverse), 10);
    }
}

/// Scenario: two of the five athlete-facing knobs are clamped inside the
/// detector, and the lab restated both clamps in three places of its own.
///
/// Expected behaviour: there is one answer to "what cell does this proximity
/// draw" and one to "what counts as the same traffic", and they are these.
/// Anything that needs them asks rather than restating, so a sweep past a
/// clamp is flattened once and can be reported as a clamp.
#[cfg(test)]
mod knob_clamp_tests {
    use super::*;

    fn at(proximity: f64, divergence: f64) -> SectionConfig {
        SectionConfig {
            proximity_threshold: proximity,
            divergence_threshold: divergence,
            ..SectionConfig::default()
        }
    }

    #[test]
    fn the_cell_is_half_the_proximity_between_its_floor_and_its_cap() {
        assert_eq!(cluster_cell_size(&at(200.0, 0.2)), 100.0);
        assert_eq!(cluster_cell_size(&at(240.0, 0.2)), 120.0);
    }

    #[test]
    fn the_cell_floors_at_fifty_and_caps_at_one_fifty() {
        // Everything at or below 100 m draws the same grid, and everything at
        // or above 300 m draws the same grid. That is the flattening a sweep
        // past the slider has to be able to name.
        assert_eq!(cluster_cell_size(&at(10.0, 0.2)), 50.0);
        assert_eq!(cluster_cell_size(&at(100.0, 0.2)), 50.0);
        assert_eq!(cluster_cell_size(&at(300.0, 0.2)), 150.0);
        assert_eq!(cluster_cell_size(&at(600.0, 0.2)), 150.0);
    }

    #[test]
    fn divergence_passes_through_inside_its_range() {
        assert_eq!(clamped_divergence(&at(200.0, 0.05)), 0.05);
        assert_eq!(clamped_divergence(&at(200.0, 0.25)), 0.25);
        assert_eq!(clamped_divergence(&at(200.0, 0.5)), 0.5);
    }

    #[test]
    fn divergence_clamps_to_exactly_the_slider_range() {
        assert_eq!(clamped_divergence(&at(200.0, 0.01)), 0.05);
        assert_eq!(clamped_divergence(&at(200.0, 0.8)), 0.5);
    }

    #[test]
    fn the_same_traffic_share_is_the_clamped_divergences_complement() {
        assert!((same_traffic_share(&at(200.0, 0.2)) - 0.8).abs() < 1e-12);
        // Past the clamp both ends collapse onto one share, which is what a
        // control that moves and changes nothing looks like from here.
        assert_eq!(
            same_traffic_share(&at(200.0, 0.8)),
            same_traffic_share(&at(200.0, 0.5))
        );
        assert_eq!(
            same_traffic_share(&at(200.0, 0.01)),
            same_traffic_share(&at(200.0, 0.05))
        );
    }
}

/// How much of the pool a narrowed track load would actually name, measured
/// rather than argued.
///
/// The loader reads every track in the library on every detect, and the saving
/// depends on how small the routed-plus-recomputed set is beside it. Routing
/// decides that set and mutates the cache while it does, so the plan is measured
/// here the way a loader would have to take it: on a copy, before anything is
/// loaded.
#[cfg(all(test, feature = "synthetic"))]
mod narrowed_pool_plan {
    use super::*;
    use crate::scenarios::{LifecycleConfig, LifecycleCorpus};

    /// One cluster as a plan sees it: member ids, member bboxes, union bbox.
    type SkeletonCluster = (Vec<String>, Vec<Bbox>, Bbox);

    /// What a plan needs from the cache, and nothing else.
    ///
    /// `SectionEvidenceCache` is `Clone`, but a cluster carries its last-emitted
    /// `sections` with their polylines, so cloning the whole cache to plan a load
    /// copies every polyline in the catalogue. A plan reads only the member ids
    /// and the bboxes the routing relation compares, which is this.
    struct RoutingSkeleton {
        sports: HashMap<String, Vec<SkeletonCluster>>,
    }

    impl RoutingSkeleton {
        fn of(cache: &SectionEvidenceCache) -> Self {
            let mut sports = HashMap::new();
            for (sport, clusters) in &cache.sports {
                sports.insert(
                    sport.clone(),
                    clusters
                        .iter()
                        .map(|c| (c.member_ids.clone(), c.member_bboxes.clone(), c.union_bbox))
                        .collect(),
                );
            }
            Self { sports }
        }

        fn strings(&self) -> usize {
            self.sports
                .values()
                .flat_map(|cs| cs.iter())
                .map(|(ids, _, _)| ids.len())
                .sum()
        }
    }

    /// The ids a detect would have to load if it loaded only what the fold reads:
    /// the new activities, plus every member of every cluster they touch.
    ///
    /// Taken by routing a clone for real, because the answer for the second new
    /// id depends on what the first did to the cache, bridges included.
    ///
    /// The sport key must be the one the fold used, not the activity's own.
    /// Under `pool_sports`, which is the default, every track is relabelled
    /// [`POOLED_SPORT`] before the cache is touched, so a plan that keys on the
    /// real sport finds no cluster, mints a fresh one and reports that a detect
    /// needs one track. That is a plan which is wrong in the direction that
    /// panics, and it is the first thing a loader change has to get right.
    fn plan(
        cache: &SectionEvidenceCache,
        new_ids: &[&str],
        points: &HashMap<String, Vec<GpsPoint>>,
        sport_types: &HashMap<String, String>,
        pooled: bool,
    ) -> std::collections::BTreeSet<String> {
        let mut probe = cache.clone();
        let tun = Tunables::DEFAULT;
        for &id in new_ids {
            let Some(pts) = points.get(id) else { continue };
            let sport = sport_types.get(id).map(String::as_str).unwrap_or("Unknown");
            let sport = if pooled { POOLED_SPORT } else { sport };
            route_only(&mut probe, sport, id, pts, &tun);
        }
        let mut wanted: std::collections::BTreeSet<String> =
            new_ids.iter().map(|s| s.to_string()).collect();
        for clusters in probe.sports.values() {
            for c in clusters.iter().filter(|c| c.dirty) {
                wanted.extend(c.member_ids.iter().cloned());
            }
        }
        wanted
    }

    /// The same corpus repeated in `areas` places far enough apart that routing
    /// cannot bridge them, which is an athlete with a home and some holidays.
    /// One area is the common case and is what `corpus` alone gives.
    fn corpus_in_areas(bucket_a: usize, areas: usize) -> Vec<(String, Vec<GpsPoint>, String)> {
        let base = corpus(bucket_a);
        let mut out = Vec::with_capacity(base.len() * areas);
        for area in 0..areas {
            // A degree of latitude is 111 km, far past any routing pad.
            let shift = area as f64 * 1.0;
            for (id, pts, sport) in &base {
                out.push((
                    format!("{id}_area{area}"),
                    pts.iter()
                        .map(|p| GpsPoint {
                            latitude: p.latitude + shift,
                            longitude: p.longitude,
                            elevation: p.elevation,
                        })
                        .collect(),
                    sport.clone(),
                ));
            }
        }
        out
    }

    fn corpus(bucket_a: usize) -> Vec<(String, Vec<GpsPoint>, String)> {
        LifecycleCorpus::generate(&LifecycleConfig {
            bucket_a_count: bucket_a,
            bucket_b_delta_count: 0,
            bucket_d_delta_count: 0,
            bucket_e_delta_count: 0,
            parallel_street_count: 0,
            ..LifecycleConfig::default()
        })
        .through_a()
        .into_iter()
        .map(|a| (a.id.clone(), a.gps_points.clone(), a.sport_type.clone()))
        .collect()
    }

    #[test]
    #[ignore = "folds a whole corpus per size; run it deliberately"]
    fn how_much_of_the_pool_one_more_activity_actually_needs() {
        println!("areas  pool  plan  plan_share  skeleton_member_strings");
        // The new activity is always a repeat of an existing one under a fresh
        // id, which is what an athlete riding their usual route produces. What
        // varies is how many geographically separate areas the library holds,
        // because that is what decides how much of the pool one cluster is.
        for &areas in &[1usize, 2, 4, 8] {
            measure(areas, 480 / areas);
        }
    }

    fn measure(areas: usize, size: usize) {
        {
            let all = corpus_in_areas(size, areas);
            let (last, earlier) = (&all[0], &all[1..]);
            let new_id = format!("{}_again", last.0);

            let pool: Vec<(String, Vec<GpsPoint>)> = earlier
                .iter()
                .map(|(id, pts, _)| (id.clone(), pts.clone()))
                .collect();
            let mut sport_types: HashMap<String, String> = all
                .iter()
                .map(|(id, _, sport)| (id.clone(), sport.clone()))
                .collect();
            sport_types.insert(new_id.clone(), last.2.clone());
            let mut points: HashMap<String, Vec<GpsPoint>> = all
                .iter()
                .map(|(id, pts, _)| (id.clone(), pts.clone()))
                .collect();
            points.insert(new_id.clone(), last.1.clone());
            let seconds: Vec<&[f64]> = pool.iter().map(|_| &[] as &[f64]).collect();
            let new_refs: Vec<&str> = pool.iter().map(|(id, _)| id.as_str()).collect();

            let mut cache = SectionEvidenceCache::new();
            let folded = detect_sections_incremental_observed(
                &mut cache,
                &[],
                &pool,
                &new_refs,
                &seconds,
                &sport_types,
                &HashMap::new(),
                &SectionConfig::default(),
                &SectionUpdatePolicy::default(),
                &mut |_, _, _| ControlFlow::Continue(()),
            )
            .unwrap();
            assert!(
                !folded.catalogue.is_empty(),
                "the corpus at {size} detected nothing, so the plan means nothing"
            );

            // The incremental fold that follows, which is the case the
            // narrowing is for: one more activity against a warm cache. The
            // resolve-set report is printed from inside the fold.
            let mut warm_pool = pool.clone();
            warm_pool.push((new_id.clone(), last.1.clone()));
            let warm_seconds: Vec<&[f64]> = warm_pool.iter().map(|_| &[] as &[f64]).collect();
            let _ = detect_sections_incremental_observed(
                &mut cache.clone(),
                &folded.catalogue,
                &warm_pool,
                &[new_id.as_str()],
                &warm_seconds,
                &sport_types,
                &HashMap::new(),
                &SectionConfig::default(),
                &SectionUpdatePolicy::default(),
                &mut |_, _, _| ControlFlow::Continue(()),
            );

            let wanted = plan(
                &cache,
                &[new_id.as_str()],
                &points,
                &sport_types,
                SectionConfig::default().pool_sports,
            );
            let skeleton = RoutingSkeleton::of(&cache);
            println!(
                "{areas:5}  {:4}  {:4}  {:9.1}%  {:23}",
                pool.len() + 1,
                wanted.len(),
                100.0 * wanted.len() as f64 / (pool.len() + 1) as f64,
                skeleton.strings()
            );

            assert!(
                wanted.contains(&new_id),
                "the plan must name the activity being added"
            );
        }
    }
}

/// Scenario: a cache lives long enough that its memo maps reach their caps and
/// the sweep clears the interned cell-set tables, then the next ride arrives.
///
/// Expected behaviour: the fold after the sweep cuts the catalogue a cold
/// batch cuts from the same pool. Every memo the sweep keeps must not read a
/// number the sweep hands out again for a different cell set.
#[cfg(all(test, feature = "synthetic"))]
mod a_memo_sweep {
    use super::*;
    use crate::scenarios::{LifecycleConfig, LifecycleCorpus};

    fn ground(sections: &[FrequentSection]) -> Vec<Vec<String>> {
        let mut all: Vec<Vec<String>> = sections
            .iter()
            .map(|s| {
                let mut ids = s.activity_ids.clone();
                ids.sort();
                ids
            })
            .collect();
        all.sort();
        all
    }

    /// Fill the intern table past its cap with cell sets no track lies in, so
    /// the next fold sweeps it.
    fn bring_the_sweep_forward(cache: &mut SectionEvidenceCache) {
        for i in 0..=MEMO_CELL_SETS_CAP as i32 {
            cache.leaves.cell_sets.id(vec![((i, i32::MIN), false)]);
        }
    }

    #[test]
    fn the_fold_after_a_sweep_cuts_what_a_cold_batch_cuts() {
        let corpus = LifecycleCorpus::generate(&LifecycleConfig {
            bucket_a_count: 30,
            bucket_b_delta_count: 20,
            bucket_d_delta_count: 0,
            bucket_e_delta_count: 6,
            parallel_street_count: 2,
            ..LifecycleConfig::default()
        });
        let config = SectionConfig::default();
        let policy = SectionUpdatePolicy::default();
        let sports = corpus.sport_map_through_e();
        let starts: HashMap<String, i64> = corpus
            .through_e()
            .iter()
            .map(|a| (a.id.clone(), a.start_date_unix))
            .collect();
        let all = corpus.tracks_through_e();
        let split = all.len() - corpus.bucket_e_delta.len();

        let mut pool: Vec<(String, Vec<GpsPoint>)> = all[..split].to_vec();
        let ids: Vec<&str> = pool.iter().map(|(id, _)| id.as_str()).collect();
        let mut cache = SectionEvidenceCache::new();
        let mut catalogue = detect_sections_incremental_dated(
            &mut cache,
            &[],
            &pool,
            &ids,
            &[],
            &sports,
            &starts,
            &config,
            &policy,
        )
        .catalogue;
        for (k, ride) in all[split..].iter().enumerate() {
            if k == 3 {
                bring_the_sweep_forward(&mut cache);
            }
            pool.push(ride.clone());
            catalogue = detect_sections_incremental_dated(
                &mut cache,
                &catalogue,
                &pool,
                &[ride.0.as_str()],
                &[],
                &sports,
                &starts,
                &config,
                &policy,
            )
            .catalogue;
        }

        let cold = detect_sections_dated(&pool, &[], &sports, &starts, &config, &Tunables::DEFAULT);
        assert_eq!(
            ground(&catalogue),
            ground(&cold.sections),
            "folded {} sections, cold {}",
            catalogue.len(),
            cold.sections.len()
        );
    }
}

/// Scenario: a candidate rendered last fold gains the portions of a ride
/// routed this fold, so its render memo misses on the grown portion set.
///
/// Expected behaviour: the render raises the parent's per-sample support by
/// the routed tracks alone and returns the rows a full scan returns, bit for
/// bit, at a cost that scales with the new portions rather than the square of
/// the candidate.
#[cfg(all(test, feature = "synthetic"))]
mod a_grown_render {
    use super::*;

    const LAT: f64 = 46.0;
    const CELL: f64 = 100.0;

    /// A street east from the origin, a point every 10 m, `north` metres off
    /// the centre line, with a detour `away` metres north between `from` and
    /// `to` metres along.
    fn street(len_m: f64, north: f64, detour: Option<(f64, f64, f64)>) -> Vec<GpsPoint> {
        (0..=(len_m / 10.0) as usize)
            .map(|i| {
                let x = i as f64 * 10.0;
                let off = match detour {
                    Some((from, to, away)) if x >= from && x <= to => away,
                    _ => 0.0,
                };
                GpsPoint::new(
                    LAT + (north + off) / 111_132.0,
                    7.0 + x / (111_320.0 * LAT.to_radians().cos()),
                )
            })
            .collect()
    }

    fn whole(tracks: &[Vec<GpsPoint>], ts: std::ops::Range<usize>) -> Vec<Portion> {
        ts.map(|t| (t, 0, tracks[t].len(), 0.0)).collect()
    }

    /// The child's render derived from the parent's kept support, and the
    /// same render with no support at hand.
    fn grown(
        tracks: &[Vec<GpsPoint>],
        parent: &[Portion],
        added: &[Portion],
    ) -> (RenderLeaf, RenderLeaf) {
        let views: Vec<(&str, &[GpsPoint])> =
            tracks.iter().map(|t| ("ride", t.as_slice())).collect();
        let nums: Vec<u32> = (0..tracks.len() as u32).collect();
        let none = vec![false; tracks.len()];
        let mut routed = none.clone();
        for p in added {
            routed[p.0] = true;
        }
        let mut memo = SupportMemo::default();
        let before = render_leaf(
            parent,
            &views,
            &nums,
            &HashMap::new(),
            &memo,
            &none,
            LAT,
            CELL,
        );
        memo.keep(render_key(parent, &nums, LAT, CELL), before.support);
        memo.next_fold();
        let child: Vec<Portion> = parent.iter().chain(added).copied().collect();
        let derived = render_leaf(
            &child,
            &views,
            &nums,
            &HashMap::new(),
            &memo,
            &routed,
            LAT,
            CELL,
        );
        let full = render_leaf(
            &child,
            &views,
            &nums,
            &HashMap::new(),
            &SupportMemo::default(),
            &routed,
            LAT,
            CELL,
        );
        (derived, full)
    }

    fn assert_same(derived: &RenderLeaf, full: &RenderLeaf) {
        let bits = |l: &RenderLeaf| -> Vec<(usize, usize, u64, u64)> {
            l.rows
                .iter()
                .map(|r| (r.1, r.2, r.3.to_bits(), r.4.to_bits()))
                .collect()
        };
        assert_eq!(
            bits(derived),
            bits(full),
            "derived rows differ from the full scan"
        );
        assert_eq!(
            derived.support, full.support,
            "derived support differs from the full scan"
        );
    }

    /// Four rides on one street, the last with a 200 m detour 40 m north, so
    /// the detour reads as a minority run.
    fn four_with_a_detour() -> Vec<Vec<GpsPoint>> {
        vec![
            street(1000.0, 0.0, None),
            street(1000.0, 3.0, None),
            street(1000.0, -3.0, None),
            street(1000.0, 1.5, Some((300.0, 500.0, 40.0))),
        ]
    }

    #[test]
    fn a_new_track_with_two_passes_derives_the_full_scan_rows() {
        let mut tracks = four_with_a_detour();
        let mut there_back = street(1000.0, 2.0, Some((300.0, 500.0, 40.0)));
        let turn = there_back.len();
        there_back.extend(street(1000.0, -2.0, None).into_iter().rev());
        tracks.push(there_back);
        let added = [(4, 0, turn, 0.0), (4, turn, tracks[4].len(), 0.0)];
        let (derived, full) = grown(&tracks, &whole(&tracks, 0..4), &added);
        assert!(
            full.rows.iter().any(|r| r.4 > 0.0),
            "the detour must read as a run"
        );
        assert_same(&derived, &full);
        assert!(
            derived.tests < full.tests,
            "the derived render must test fewer points"
        );
    }

    #[test]
    fn a_new_track_far_from_every_sample_derives_the_full_scan_rows() {
        let mut tracks = four_with_a_detour();
        tracks.push(street(1000.0, 500.0, None));
        let added = whole(&tracks, 4..5);
        let (derived, full) = grown(&tracks, &whole(&tracks, 0..4), &added);
        assert_same(&derived, &full);
    }

    #[test]
    fn contributors_crossing_the_floor_of_three_derive_the_full_scan_rows() {
        // Two rides render no run at all; the third lifts the candidate to
        // the floor and the detour starts to count.
        let tracks = vec![
            street(1000.0, 0.0, None),
            street(1000.0, 1.5, Some((300.0, 500.0, 40.0))),
            street(1000.0, -3.0, None),
        ];
        let (before, _) = grown(&tracks[..2], &whole(&tracks, 0..1), &whole(&tracks, 1..2));
        assert!(
            before.rows.iter().all(|r| r.4 == 0.0),
            "under the floor, no run"
        );
        let (derived, full) = grown(&tracks, &whole(&tracks, 0..2), &whole(&tracks, 2..3));
        assert!(
            full.rows.iter().any(|r| r.4 > 0.0),
            "at the floor the detour reads as a run"
        );
        assert_same(&derived, &full);
    }

    #[test]
    fn a_parent_with_no_kept_support_falls_back_to_the_full_scan() {
        let mut tracks = four_with_a_detour();
        tracks.push(street(1000.0, 2.0, None));
        let views: Vec<(&str, &[GpsPoint])> =
            tracks.iter().map(|t| ("ride", t.as_slice())).collect();
        let nums: Vec<u32> = (0..tracks.len() as u32).collect();
        let mut routed = vec![false; tracks.len()];
        routed[4] = true;
        let mut memo = SupportMemo::default();
        // Kept support for another portion set is no parent of this one.
        let other = whole(&tracks, 0..3);
        let kept = render_leaf(
            &other,
            &views,
            &nums,
            &HashMap::new(),
            &memo,
            &routed,
            LAT,
            CELL,
        );
        memo.keep(render_key(&other, &nums, LAT, CELL), kept.support);
        let child = whole(&tracks, 0..5);
        let fallen = render_leaf(
            &child,
            &views,
            &nums,
            &HashMap::new(),
            &memo,
            &routed,
            LAT,
            CELL,
        );
        let full = render_leaf(
            &child,
            &views,
            &nums,
            &HashMap::new(),
            &SupportMemo::default(),
            &routed,
            LAT,
            CELL,
        );
        assert_same(&fallen, &full);
        assert_eq!(
            fallen.tests, full.tests,
            "with no parent every pass scans the whole index"
        );
    }

    #[test]
    fn a_hundred_pass_candidate_gaining_one_pays_for_the_new_pass_only() {
        // A hundred rides on one street, each a metre or so off the next, so
        // every pass is within reach of every sample: the full scan's n².
        let mut tracks: Vec<Vec<GpsPoint>> = (0..101)
            .map(|i| street(1000.0, (i % 11) as f64 - 5.0, None))
            .collect();
        tracks[37] = street(1000.0, 1.0, Some((300.0, 500.0, 40.0)));
        let (derived, full) = grown(&tracks, &whole(&tracks, 0..100), &whole(&tracks, 100..101));
        assert_same(&derived, &full);
        // The derived render tests each old sample against the one new pass
        // and the new pass's samples against all 101, about 2/101 of the
        // full scan, which tests every sample against all 101.
        assert!(
            derived.tests * 25 < full.tests,
            "derived {} tests against the full scan's {}",
            derived.tests,
            full.tests
        );
    }

    #[test]
    fn a_fold_of_one_ride_pays_for_its_portions_not_the_candidate_square() {
        let rides: Vec<(String, Vec<GpsPoint>)> = (0..40)
            .map(|i| {
                (
                    format!("ride{i:02}"),
                    street(2000.0, (i % 9) as f64 - 4.0, None),
                )
            })
            .collect();
        let sports: HashMap<String, String> = rides
            .iter()
            .map(|(id, _)| (id.clone(), "Ride".into()))
            .collect();
        let starts: HashMap<String, i64> = rides
            .iter()
            .enumerate()
            .map(|(i, (id, _))| (id.clone(), 1_700_000_000 + i as i64 * 86_400))
            .collect();
        let config = SectionConfig::default();
        let policy = SectionUpdatePolicy::default();
        let fold = |cache: &mut SectionEvidenceCache,
                    existing: &[FrequentSection],
                    pool: &[(String, Vec<GpsPoint>)],
                    ids: &[&str]| {
            detect_sections_incremental_dated(
                cache,
                existing,
                pool,
                ids,
                &[],
                &sports,
                &starts,
                &config,
                &policy,
            )
            .catalogue
        };

        let mut warm = SectionEvidenceCache::new();
        let ids: Vec<&str> = rides[..39].iter().map(|(id, _)| id.as_str()).collect();
        let catalogue = fold(&mut warm, &[], &rides[..39], &ids);
        assert!(!catalogue.is_empty(), "the street must emit a section");
        let before = warm.render_tests();
        let folded = fold(&mut warm, &catalogue, &rides, &["ride39"]);
        let one_ride = warm.render_tests() - before;

        let mut cold = SectionEvidenceCache::new();
        let all: Vec<&str> = rides.iter().map(|(id, _)| id.as_str()).collect();
        let batch = fold(&mut cold, &[], &rides, &all);
        let enc = |s: &[FrequentSection]| serde_json::to_string(s).unwrap();
        assert_eq!(
            enc(&folded),
            enc(&batch),
            "the fold must cut what the batch cuts"
        );
        assert!(
            one_ride * 5 < cold.render_tests(),
            "one ride's render made {one_ride} tests against a cold render's {}",
            cold.render_tests()
        );
    }
}

#[cfg(test)]
mod undrawn_pass_tests {
    use super::*;

    const CELL_M: f64 = 100.0;

    /// A line due east of `steps` ten-metre steps.
    fn east_line(steps: u16) -> Vec<GpsPoint> {
        let m_lng = 111_320.0 * 46.0f64.to_radians().cos();
        (0..=steps)
            .map(|k| GpsPoint::new(46.0, 7.0 + 10.0 * f64::from(k) / m_lng))
            .collect()
    }

    /// Two riders run an 820 m line whole on two days, four more run the
    /// first 200 m of it, and a section is drawn over those 200 m. The
    /// riders are tracks 0 and 1 (long) and 2 to 5 (short).
    struct Ground {
        tracks: Vec<Vec<GpsPoint>>,
        epochs: Vec<Option<i64>>,
    }

    impl Ground {
        fn new() -> Self {
            let mut tracks = vec![east_line(82), east_line(82)];
            tracks.extend((0..4).map(|_| east_line(20)));
            let epochs = [0, 40, 10, 20, 30, 50]
                .iter()
                .map(|d| Some(d * 86_400))
                .collect();
            Ground { tracks, epochs }
        }

        fn portions(&self, long_riders: usize) -> Vec<Portion> {
            self.tracks
                .iter()
                .enumerate()
                .filter(|(t, _)| *t >= 2 || *t < long_riders)
                .map(|(t, line)| {
                    (
                        t,
                        0,
                        line.len(),
                        crate::matching::calculate_route_distance(line),
                    )
                })
                .collect()
        }

        /// The drawn line's points as the fold stores them, every third one.
        fn accepted(grid: &CellGrid, drawn: &[GpsPoint]) -> CellMap<Vec<(GpsPoint, u32)>> {
            let mut by_cell: CellMap<Vec<(GpsPoint, u32)>> = Default::default();
            for p in drawn.iter().step_by(3) {
                by_cell
                    .entry(grid.cell_of(p.latitude, p.longitude))
                    .or_default()
                    .push((*p, 0));
            }
            by_cell
        }

        fn verdict(
            &self,
            long_riders: usize,
            drawn_m: f64,
            covered_steps: u16,
        ) -> Option<UndrawnPass> {
            let grid = CellGrid::new(CELL_M, 46.0);
            let cells: CellSet = self.tracks[0]
                .iter()
                .map(|p| grid.cell_of(p.latitude, p.longitude))
                .collect();
            let accepted_points = Self::accepted(&grid, &east_line(covered_steps));
            let accepted_tracks = vec![(0..6u32).collect::<TrackSet>()];
            let accepted = AcceptedGround {
                points: &accepted_points,
                tracks: &accepted_tracks,
                grid: &grid,
                same_traffic: 0.8,
                cell_size: CELL_M,
            };
            let ids: Vec<String> = (0..6).map(|t| format!("t{t}")).collect();
            let sport_tracks: Vec<(&str, &[GpsPoint])> = self
                .tracks
                .iter()
                .zip(&ids)
                .map(|(line, id)| (id.as_str(), line.as_slice()))
                .collect();
            let portions = self.portions(long_riders);
            let node = EmittedNode {
                line_m: drawn_m,
                portions: &portions,
                cells: &cells,
                tracks: &accepted_tracks[0],
                opportunity: 0,
            };
            undrawn_long_pass(
                &node,
                &accepted,
                &grid,
                &sport_tracks,
                &SectionConfig::default(),
                &self.epochs,
                168 * 3600,
            )
        }
    }

    #[test]
    fn a_pass_two_riders_ran_whole_beyond_the_drawn_line_is_named() {
        let ground = Ground::new();
        let found = ground.verdict(2, 200.0, 20).expect("the pass is named");
        assert_eq!((found.pass.0, found.pass.1, found.pass.2), (0, 0, 83));
        assert_eq!((found.kept, found.floor), (2, 2));
        assert!(
            found.at.longitude > east_line(30)[30].longitude,
            "the record sits on the undrawn ground"
        );
    }

    #[test]
    fn one_rider_alone_does_not_make_a_section_to_name() {
        assert!(Ground::new().verdict(1, 200.0, 20).is_none());
    }

    #[test]
    fn a_line_drawn_over_the_whole_pass_leaves_nothing_to_name() {
        assert!(Ground::new().verdict(2, 820.0, 82).is_none());
    }

    #[test]
    fn ground_another_line_represents_is_not_named() {
        assert!(Ground::new().verdict(2, 200.0, 82).is_none());
    }

    #[test]
    fn a_pass_longer_by_less_than_a_section_is_not_named() {
        assert!(Ground::new().verdict(2, 700.0, 70).is_none());
    }
}
