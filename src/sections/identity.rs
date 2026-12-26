//! Assign-once identity and hysteresis over a churny section catalogue.
//!
//! The Unified batch is legitimately non-monotone: sections dissolve and reform
//! as evidence accumulates. That churn is correct, but a user watching the
//! map does not want to see it. This module is the pure decision half: it
//! matches a fresh batch catalogue against the ids already assigned, so a piece
//! of ground keeps its id across a recompute, and it low-pass filters the churn
//! so a single add can never flip the visible view while the view still
//! converges to the batch over many adds.
//!
//! Two pieces, both pure and deterministic (no HashMap iteration order, no float
//! ordering ambiguity), so the same inputs always produce byte-identical output:
//!
//! - [`plan_identity`] resolves the bipartite same-corridor graph between the
//!   prior ids and the fresh candidate grounds into carry / mint / split / merge
//!   / dissolve, matching the harness ground metric (bidirectional coverage of
//!   at least 0.6 at 50 m). tracematch emits ground; the caller supplies the
//!   opaque ids. This decides only which candidate inherits which prior id.
//! - [`HysteresisState::step`] applies a plan through a debounce: additions are
//!   immediate, but a dissolve or a re-cut only fires once the batch has
//!   pressed the change for `k` detects uninterrupted by a decisive
//!   continuation (an agreement carry, or the other change firing). The two
//!   streaks accumulate through each other's steps, so a marginal capture
//!   cannot erase absence evidence and absence cannot erase re-cut evidence.
//!   It is a debounce, not a freeze: a genuinely sustained change still
//!   applies (after `k`).
//!
//! In production the engine's (veloqrs) section registry holds a
//! [`HysteresisState`] from this module, steps it and persists its state. The
//! registry keeps its own ids beside the deterministic `s_<n>` keys minted
//! here: a content id from the sport and the heart's cell with the next free
//! ordinal, or a clock `s_<ts>__<seq>` for a section with no line. The
//! carry-forward structure is identical.

use std::cell::{Cell, RefCell};
use std::collections::{BTreeMap, HashMap};

use serde::{Deserialize, Serialize};

use crate::GpsPoint;
use crate::geo_utils::{compute_bounds, haversine_distance};
use crate::matching::calculate_route_distance;
use crate::sections::FrequentSection;

// ============================================================================
// The ground metric (mirrors the E2E harness so a carry counts toward its
// identity_retention gate) and the decisive-margin predicates.
// ============================================================================

/// Ground-match tolerance: half the ~100 m evidence cell. Two lines within this
/// of each other describe the same corridor.
pub const GROUND_TOL_M: f64 = 50.0;

/// Same-corridor gate: a majority of either polyline lies within [`GROUND_TOL_M`]
/// of the other. Identical to the harness `ground_matches`, so a carried id is
/// counted as retained by the gate it is scored against.
pub const CARRY_COVERAGE: f64 = 0.6;

/// A carried section is a material re-cut (debounced) rather than a free
/// geometry update when the two extents overlap by LESS than this. Above it the
/// extents agree to within ~15% and the new geometry is adopted immediately.
/// The 0.85 plateau is the A1-calibrated corridor-persistence tolerance, shared
/// with detection so "the engine prefers a different cut" has one definition.
pub const RECUT_AGREEMENT: f64 = 0.85;

/// Default sustained-count before a dissolve or re-cut applies. `k >= 2` is the
/// minimum that stops a single add flipping anything; `k = 3` also damps a
/// two-step flicker while a genuinely gone section still dissolves within a
/// normal backfill drip.
pub const DEFAULT_K: u8 = 3;

/// Default steps a tombstone is kept after the step that retired it. On the
/// step after that its ground is dropped, and ground re-forming later mints a
/// fresh id. A step is one arrival once a detect replays per arrival, so this
/// counts activities.
///
/// Read from veloqrs's `identity_growth_per_year` replay with expiry off: five
/// simulated years of 365 activities each, synced a week at a time, on stable
/// ground, on ground that moves every year and on stable ground losing 5 % of
/// the library a year. The oldest restore was 1,397 arrivals after its
/// retirement, on stable ground and with deletions in year 5, and 723 with
/// turnover. Restore ages are read per sync, so each is an upper bound by at
/// most one sync. 1,500 is the smallest round figure above all of them. The
/// oldest restore grew with the replay's length, 252 arrivals after one year
/// and 1,397 after five, because stable ground recurs.
pub const TOMBSTONE_HORIZON_STEPS: u64 = 1_500;

/// Share of a held section's rides a longer cut may leave off and still be that
/// section re-cut. Past it the cut is separate ground and splits off.
pub const SPLIT_SHED_SHARE: f64 = 0.2;

fn default_split_shed_share() -> f64 {
    SPLIT_SHED_SHARE
}

/// How far a carried line may run beside the held one, over the ground they
/// share, and still be adopted at once. Past it the move is a material re-cut
/// and waits `k` arrivals like any other. A fifth of [`GROUND_TOL_M`]. On the
/// private corpus one arrival at a time, adopted lines that went back within
/// five arrivals fell from 80 per 100 arrivals to 35, 53 and 65 at 5, 10 and
/// 15 m.
pub const RECUT_SIDEWAYS_M: f64 = 10.0;

/// The share of the shared ground the sideways bar is read at. A move that
/// holds over a twentieth of the line counts, one lone stray point does not.
pub const RECUT_SIDEWAYS_PERCENTILE: f64 = 0.95;

fn default_recut_sideways_m() -> f64 {
    RECUT_SIDEWAYS_M
}

/// How far an end of a carried line may lie from the held line's and still be
/// adopted at once. Past it the move is a material re-cut and waits `k`
/// arrivals. The bar the athlete is told an end move at.
/// Not yet swept at 25, 50 and 100 m: the replay needs the private corpus.
pub const RECUT_END_M: f64 = 50.0;

fn default_recut_end_m() -> f64 {
    RECUT_END_M
}

/// The farther of the two end gaps between lines `a` and `b`, the ends matched
/// in whichever direction fits, so a reversal alone moves nothing.
fn end_move_m(a: &[GpsPoint], b: &[GpsPoint]) -> f64 {
    use crate::geo_utils::haversine_distance as gap;
    let (Some(a0), Some(a1), Some(b0), Some(b1)) = (a.first(), a.last(), b.first(), b.last())
    else {
        return 0.0;
    };
    let same = gap(a0, b0).max(gap(a1, b1));
    let reversed = gap(a0, b1).max(gap(a1, b0));
    same.min(reversed)
}

fn default_tombstone_horizon_steps() -> u64 {
    TOMBSTONE_HORIZON_STEPS
}

/// Spacing of the points coverage is counted over. Well below
/// [`GROUND_TOL_M`], so a covered fraction is a fraction of the line's length
/// and not of its vertices, whatever the sampling density along it.
pub const COVERAGE_STEP_M: f64 = 5.0;

/// `line` re-sampled at equal arc-length steps of `step_m` (its first point
/// and its last are kept), by linear interpolation between vertices. A line
/// of fewer than two points, or a step that is not positive, is returned as
/// it is.
pub fn resample_by_arc(line: &[GpsPoint], step_m: f64) -> Vec<GpsPoint> {
    if line.len() < 2 || step_m <= 0.0 {
        return line.to_vec();
    }
    let mut out = vec![line[0]];
    arc_stations(line, step_m, |i, t| out.push(between(line, i, t)));
    let last = line[line.len() - 1];
    if out.last() != Some(&last) {
        out.push(last);
    }
    out
}

/// [`resample_by_arc`] with the per-point seconds carried along: the same
/// points, and beside them the time at each, interpolated as the point is.
/// Seconds that do not run parallel to `line` come back empty, which is how a
/// detect input says a track has no time stream.
pub(crate) fn resample_by_arc_timed(
    line: &[GpsPoint],
    seconds: &[u32],
    step_m: f64,
) -> (Vec<GpsPoint>, Vec<u32>) {
    if seconds.len() != line.len() {
        return (resample_by_arc(line, step_m), Vec::new());
    }
    if line.len() < 2 || step_m <= 0.0 {
        return (line.to_vec(), seconds.to_vec());
    }
    let mut points = vec![line[0]];
    let mut secs = vec![seconds[0]];
    arc_stations(line, step_m, |i, t| {
        points.push(between(line, i, t));
        let (a, b) = (f64::from(seconds[i]), f64::from(seconds[i + 1]));
        // Whole seconds are what is stored, so an interpolated one rounds back to that grid.
        secs.push((a + (b - a) * t).round() as u32);
    });
    let last = line.len() - 1;
    if points.last() != Some(&line[last]) {
        points.push(line[last]);
        secs.push(seconds[last]);
    }
    (points, secs)
}

/// How many points [`resample_by_arc`] returns for `line`, counted without
/// building them, so a caller can refuse a line before it pays for one.
pub(crate) fn resampled_len(line: &[GpsPoint], step_m: f64) -> usize {
    if line.len() < 2 || step_m <= 0.0 {
        return line.len();
    }
    let mut stations = 0;
    let mut tail = None;
    arc_stations(line, step_m, |i, t| {
        stations += 1;
        tail = Some((i, t));
    });
    let end = tail.map_or(line[0], |(i, t)| between(line, i, t));
    1 + stations + usize::from(end != line[line.len() - 1])
}

/// Walks `line` at equal arc-length steps of `step_m` and calls `at(i, t)` for
/// each station, which lies the fraction `t` of the way from `line[i]` to
/// `line[i + 1]`. The first vertex is not a station. `step_m` is positive.
fn arc_stations(line: &[GpsPoint], step_m: f64, mut at: impl FnMut(usize, f64)) {
    let mut next_at = step_m;
    let mut run = 0.0;
    for (i, w) in line.windows(2).enumerate() {
        let d = haversine_distance(&w[0], &w[1]);
        while d > 0.0 && run + d >= next_at {
            at(i, (next_at - run) / d);
            next_at += step_m;
        }
        run += d;
    }
}

/// The point the fraction `t` of the way from `line[i]` to `line[i + 1]`.
fn between(line: &[GpsPoint], i: usize, t: f64) -> GpsPoint {
    let (a, b) = (&line[i], &line[i + 1]);
    GpsPoint::new(
        a.latitude + (b.latitude - a.latitude) * t,
        a.longitude + (b.longitude - a.longitude) * t,
    )
}

/// Fraction of the length of `samples` within `tol_m` of any point on `line`
/// (`samples` is resampled by arc length first). The directional
/// half of the coverage metric. Two empty grounds are indistinguishable, so
/// both-empty is vacuously full coverage: a degenerate detector output carries
/// its held copy instead of dissolving and re-minting an id every detect. One
/// empty side against real ground is no evidence of sharing and scores 0.
pub(crate) fn coverage(samples: &[GpsPoint], line: &[GpsPoint], tol_m: f64) -> f64 {
    if samples.is_empty() && line.is_empty() {
        return 1.0;
    }
    if samples.is_empty() || line.is_empty() {
        return 0.0;
    }
    let samples = &resample_by_arc(samples, COVERAGE_STEP_M);
    let line = &resample_by_arc(line, COVERAGE_STEP_M);
    let (covered, _) = covered_within(samples, line, tol_m);
    covered as f64 / samples.len() as f64
}

thread_local! {
    static DISTANCE_EVALS: Cell<u64> = const { Cell::new(0) };
}

/// How many point-to-point distances [`covered_within`] has evaluated on
/// this thread. A work counter, so a caller can assert the scan stays
/// linear in its inputs without reading a clock.
#[cfg(test)]
pub(crate) fn coverage_distance_evals() -> u64 {
    DISTANCE_EVALS.with(Cell::get)
}

/// How many of `samples` lie within `tol_m` of some point of `line`, and the
/// sum of those samples' distances to their nearest line point. Both slices
/// are taken as they are, already resampled by the caller.
///
/// Exact accelerator: the line's points are bucketed into a degree grid whose
/// cells span at least `tol_m` in both axes, so any line point within
/// tolerance of a sample sits in the sample's 3x3 cell ring, and so does the
/// nearest one whenever it is within tolerance. The haversine predicate and
/// the minimum are unchanged, the grid only prunes candidates, so the count
/// and the sum equal the plain double scan (the oracle tests pin both) at
/// O(A + B) instead of O(A x B).
pub(crate) fn covered_within(samples: &[GpsPoint], line: &[GpsPoint], tol_m: f64) -> (usize, f64) {
    let distances = covered_distances(samples, line, tol_m);
    (distances.len(), distances.iter().sum())
}

/// The distance to the line of each sample that lies within `tol_m` of it, in
/// sample order. [`covered_within`] counts and sums these.
pub(crate) fn covered_distances(samples: &[GpsPoint], line: &[GpsPoint], tol_m: f64) -> Vec<f64> {
    let cell_lat = tol_m / 110_574.0;
    let max_abs_lat = samples
        .iter()
        .chain(line.iter())
        .map(|p| p.latitude.abs())
        .fold(0.0f64, f64::max)
        .min(85.0);
    let cell_lng = tol_m / (111_320.0 * max_abs_lat.to_radians().cos()).max(1.0);
    let key = |lat: f64, lng: f64| {
        (
            (lat / cell_lat).floor() as i64,
            (lng / cell_lng).floor() as i64,
        )
    };
    let mut grid: HashMap<(i64, i64), Vec<&GpsPoint>> = HashMap::new();
    for p in line {
        grid.entry(key(p.latitude, p.longitude))
            .or_default()
            .push(p);
    }
    let mut evals = 0u64;
    let mut distances = Vec::new();
    for s in samples {
        let (cy, cx) = key(s.latitude, s.longitude);
        let mut nearest = f64::INFINITY;
        for dy in -1..=1 {
            for dx in -1..=1 {
                if let Some(pts) = grid.get(&(cy + dy, cx + dx)) {
                    evals += pts.len() as u64;
                    for p in pts {
                        nearest = nearest.min(haversine_distance(s, p));
                    }
                }
            }
        }
        if nearest <= tol_m {
            distances.push(nearest);
        }
    }
    DISTANCE_EVALS.with(|c| c.set(c.get() + evals));
    distances
}

/// How far `line` runs beside `held` where both cover the same stretch, at
/// [`RECUT_SIDEWAYS_PERCENTILE`]. The part of `line` past either end of
/// `held` is left out: it runs off the held line's end rather than beside it,
/// and on a short section it would read an end move as a sideways one. `None`
/// when the lines share no ground.
pub(crate) fn sideways_of_held(line: &[GpsPoint], held: &[GpsPoint]) -> Option<f64> {
    let (Some(first), Some(last)) = (held.first(), held.last()) else {
        return None;
    };
    let nearest = |to: &GpsPoint| {
        line.iter()
            .enumerate()
            .min_by(|a, b| {
                haversine_distance(a.1, to)
                    .total_cmp(&haversine_distance(b.1, to))
                    .then(a.0.cmp(&b.0))
            })
            .map(|(i, _)| i)
    };
    let (Some(a), Some(b)) = (nearest(first), nearest(last)) else {
        return None;
    };
    let (lo, hi) = (a.min(b), a.max(b));
    // A loop's ends meet, so its span between them is empty: read it whole.
    let span = if hi > lo { &line[lo..=hi] } else { line };
    crate::sections::sideways_offset(span, held, RECUT_SIDEWAYS_PERCENTILE)
}

/// Whether two grounds describe the same corridor: a majority of either lies
/// within [`GROUND_TOL_M`] of the other. Tolerant to extent growth, so a cold
/// section that later grows a longer supported extent still matches its prior.
pub fn shares_ground(a: &[GpsPoint], b: &[GpsPoint]) -> bool {
    coverage(a, b, GROUND_TOL_M) >= CARRY_COVERAGE || coverage(b, a, GROUND_TOL_M) >= CARRY_COVERAGE
}

/// Side of the global cell a section's heart is quantised to for its id:
/// twice [`GROUND_TOL_M`], independent of every setting, so one library mints
/// the same id for the same cut every time. Two libraries that cut the same
/// ground seldom share a cell; [`shares_ground`] is what matches them.
pub const ANCHOR_CELL_M: f64 = 100.0;

/// The point half way along a line by arc length: where a section is, in
/// one point, for anchoring its id.
pub fn section_heart(polyline: &[GpsPoint]) -> Option<GpsPoint> {
    if polyline.is_empty() {
        return None;
    }
    let total = calculate_route_distance(polyline);
    let half = total / 2.0;
    let mut run = 0.0;
    for w in polyline.windows(2) {
        let d = crate::geo_utils::haversine_distance(&w[0], &w[1]);
        if run + d >= half {
            let t = if d > 0.0 { (half - run) / d } else { 0.0 };
            return Some(GpsPoint::new(
                w[0].latitude + (w[1].latitude - w[0].latitude) * t,
                w[0].longitude + (w[1].longitude - w[0].longitude) * t,
            ));
        }
        run += d;
    }
    polyline.last().copied()
}

/// Banded metric quantisation of a point: the latitude band is
/// [`ANCHOR_CELL_M`] tall, and within a band longitude is measured in
/// metres at the band's own latitude, so cells stay square-ish everywhere
/// and never depend on a corpus or a config.
pub fn earth_cell(p: &GpsPoint) -> (i64, i64) {
    const M_PER_DEG_LAT: f64 = 111_132.0;
    let lat_cell = (p.latitude * M_PER_DEG_LAT / ANCHOR_CELL_M).floor();
    let band_lat = lat_cell * ANCHOR_CELL_M / M_PER_DEG_LAT;
    let m_per_deg_lng = (111_320.0 * band_lat.to_radians().cos()).max(1.0);
    let lng_cell = (p.longitude * m_per_deg_lng / ANCHOR_CELL_M).floor();
    (lat_cell as i64, lng_cell as i64)
}

/// The mutual overlap of two grounds: `min(cov(a->b), cov(b->a))`. High only
/// when the two cover each other, so it separates a clean 1:1 (near 1.0) from a
/// subset piece of a split/merge (well below 1.0). Drives the split winner and
/// the re-cut margin.
pub fn mutual_overlap(a: &[GpsPoint], b: &[GpsPoint]) -> f64 {
    coverage(a, b, GROUND_TOL_M).min(coverage(b, a, GROUND_TOL_M))
}

/// A ground's bounding box padded by [`GROUND_TOL_M`] (longitude scaled by the
/// box's own mid-latitude). Two grounds within tolerance of each other must
/// have overlapping padded boxes, so this gates the pairwise coverage scan.
fn ground_bbox_padded(pts: &[GpsPoint]) -> (f64, f64, f64, f64) {
    let bb = compute_bounds(pts);
    let pad_lat = GROUND_TOL_M / 111_000.0;
    let mid = ((bb.min_lat + bb.max_lat) * 0.5).to_radians();
    let pad_lng = GROUND_TOL_M / (111_320.0 * mid.cos().abs().max(0.01));
    (
        bb.min_lat - pad_lat,
        bb.max_lat + pad_lat,
        bb.min_lng - pad_lng,
        bb.max_lng + pad_lng,
    )
}

/// Whether two padded boxes from [`ground_bbox_padded`] intersect. False means
/// no point of either ground lies within [`GROUND_TOL_M`] of the other, so
/// their coverage is 0 both ways.
fn padded_boxes_meet(a: (f64, f64, f64, f64), b: (f64, f64, f64, f64)) -> bool {
    !(a.0 > b.1 || b.0 > a.1 || a.2 > b.3 || b.2 > a.3)
}

/// South-west corner `(min lat, min lng)` of a ground, the final deterministic
/// tie-break for a split winner (two candidates equal on every prior key still
/// resolve to one, always the same one).
fn sw_corner(pts: &[GpsPoint]) -> (f64, f64) {
    let bb = compute_bounds(pts);
    (bb.min_lat, bb.min_lng)
}

// ============================================================================
// Plan inputs and output
// ============================================================================

/// A prior section carrying its assigned stable id and the tie-break metadata
/// the registry holds for it. `first_seen` is a monotonic ordinal: lower is more
/// senior, and the senior prior wins a merge.
#[derive(Clone, Debug, PartialEq)]
pub struct PriorSection {
    pub id: String,
    pub polyline: Vec<GpsPoint>,
    pub first_seen: u64,
    pub visit_count: u32,
}

/// A fresh batch section with no id yet: the detector emits ground, identity is
/// assigned here. `visit_count` feeds a split tie-break and folds into the
/// carried section immediately.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CandidateSection {
    pub polyline: Vec<GpsPoint>,
    pub visit_count: u32,
}

impl CandidateSection {
    /// Build a candidate from a detector section, dropping the throwaway
    /// positional id. The engine converts its batch the same way.
    pub fn from_section(s: &FrequentSection) -> Self {
        Self {
            polyline: s.polyline.clone(),
            visit_count: s.visit_count,
        }
    }
}

/// What happens to one candidate: it either inherits a prior id or mints a new
/// one. The three inheriting variants record WHY the id was carried, so the
/// caller and the tests can see a plain carry apart from a split winner or a
/// merge target without re-deriving the graph shape.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Decision {
    /// 1:1 carry: exactly one prior and one candidate matched, mutually best.
    Carry { id: String },
    /// This candidate is the winning piece of a prior that split into several.
    SplitInherit { id: String },
    /// This candidate is the ground several priors merged onto; it inherits the
    /// senior prior's id.
    MergeInherit { id: String },
    /// New ground: the caller mints a fresh id. `split_from` names the prior
    /// this piece was carved from when the candidate shares a prior's corridor
    /// but lost the carry to a sibling (a split loser), so the caller can
    /// record lineage; `None` for genuinely new ground. The link is a pure
    /// function of the two ground sets, emitted idempotently on every call.
    Mint { split_from: Option<String> },
}

impl Decision {
    /// The inherited id, if this candidate carried one.
    pub fn carried_id(&self) -> Option<&str> {
        match self {
            Decision::Carry { id }
            | Decision::SplitInherit { id }
            | Decision::MergeInherit { id } => Some(id),
            Decision::Mint { .. } => None,
        }
    }

    /// The prior this piece was carved from, if it is a split loser.
    pub fn split_from(&self) -> Option<&str> {
        match self {
            Decision::Mint {
                split_from: Some(id),
            } => Some(id),
            _ => None,
        }
    }
}

/// Why a prior id was retired: it either matched nothing (a dissolve) or lost a
/// merge to a senior prior (retained so a later re-split can restore it).
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum RetireReason {
    Dissolved,
    MergedInto { id: String },
}

/// A prior id no candidate carried this plan.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Retirement {
    pub id: String,
    pub reason: RetireReason,
}

/// The resolution of one detect: a decision per candidate (parallel to the
/// `next` slice) plus the priors that dropped out. A pure function of the two
/// ground sets and their metadata, so equal inputs give an equal plan.
#[derive(Clone, Debug, PartialEq)]
pub struct IdentityPlan {
    pub decisions: Vec<Decision>,
    pub retired: Vec<Retirement>,
}

// ============================================================================
// plan_identity, the bipartite carry/mint/split/merge/dissolve resolution
// ============================================================================

/// Tunables for [`plan_identity_tuned`]. The default reproduces the shipped
/// behaviour exactly; a non-zero floor is an opt-in experiment, never the
/// default.
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct IdentityParams {
    /// Minimum mutual overlap a prior needs to COMPETE for a candidate's merge
    /// nomination. At the default 0.0 every same-corridor prior competes, so
    /// seniority alone decides a merge, and a marginal one-sided edge (a short
    /// senior mostly inside a long candidate) can out-rank a dominant junior.
    /// Above 0.0 a prior below the floor cannot capture a candidate's identity
    /// by seniority, so the dominant junior wins it instead. See the
    /// marginal-capture stress scenario (`tests/inheritance_stress.rs`).
    pub merge_mutual_floor: f64,
    /// Least share of a candidate's metres a CONTAINED prior must carry to keep
    /// the containment tier, 0.3. A prior under it drops to the bare
    /// same-corridor tier, so it still competes and still carries its own
    /// ground, it just cannot take a candidate from a prior that dominates it
    /// on age alone. Where the ratio demotes every contained prior, the longest
    /// of them takes the candidate: the guard measures against the candidate,
    /// so age alone would otherwise hand it back to the shortest. 0.0 turns it
    /// off.
    pub merge_size_ratio: f64,
}

impl Default for IdentityParams {
    fn default() -> Self {
        Self {
            merge_mutual_floor: 0.0,
            merge_size_ratio: 0.3,
        }
    }
}

/// Match a fresh candidate catalogue against the prior ids with the default
/// params. See [`plan_identity_tuned`] for the resolution rule.
pub fn plan_identity(prior: &[PriorSection], next: &[CandidateSection]) -> IdentityPlan {
    plan_identity_tuned(prior, next, &IdentityParams::default())
}

/// Match a fresh candidate catalogue against the prior ids and decide which
/// candidate inherits which id.
///
/// The rule is a mutual-best pairing on the same-corridor graph. Each candidate
/// nominates a prior, an extent-agreeing 1:1 match first, else the SENIOR
/// contained or same-corridor prior (the merge rule), among the priors that
/// clear `params.merge_mutual_floor`; each prior nominates the candidate it
/// overlaps MOST (the split rule). A carry is confirmed only where the two
/// nominations agree, which yields every case the design names with the
/// correct side-specific tie-break and no HashMap-order leak. Pairing a
/// catalogue against itself is the identity map (all carries):
/// - 1:1 -> both nominate each other -> [`Decision::Carry`].
/// - split (one prior, several candidates) -> the prior nominates its best piece,
///   which alone confirms ([`Decision::SplitInherit`]); the rest mint.
/// - merge (several priors, one candidate) -> the candidate nominates the senior,
///   which alone confirms ([`Decision::MergeInherit`]); the juniors retire
///   `MergedInto` the winner.
/// - new candidate -> [`Decision::Mint`]; gone prior -> [`Retirement`]`::Dissolved`.
///
/// All tie-breaks are total, so `plan_identity_tuned(p, n, q)` is byte-identical
/// across runs and permutation-stable.
pub fn plan_identity_tuned(
    prior: &[PriorSection],
    next: &[CandidateSection],
    params: &IdentityParams,
) -> IdentityPlan {
    plan_identity_memo(prior, next, params, &mut HashMap::new())
}

/// Deterministic digest of a line's exact coordinates: the key a pairwise
/// coverage memo carries between plans.
fn line_digest(line: &[GpsPoint]) -> u64 {
    use std::hash::{Hash, Hasher};
    let mut h = std::collections::hash_map::DefaultHasher::new();
    line.len().hash(&mut h);
    for p in line {
        p.latitude.to_bits().hash(&mut h);
        p.longitude.to_bits().hash(&mut h);
    }
    h.finish()
}

thread_local! {
    static PLANS_RUN: Cell<u64> = const { Cell::new(0) };
}

#[cfg(test)]
thread_local! {
    static TOMBSTONE_OVERLAPS: Cell<u64> = const { Cell::new(0) };
}

/// How many tombstones a mint on this thread has scored by mutual overlap. A
/// work counter, so a test can assert distant graves are never scanned.
#[cfg(test)]
fn tombstone_overlaps_scored() -> u64 {
    TOMBSTONE_OVERLAPS.with(Cell::get)
}

/// How many identity plans this thread has run. A work counter, so a caller
/// can assert that an edit which should not plan against the catalogue did
/// not, without reading a clock.
pub fn identity_plans_run() -> u64 {
    PLANS_RUN.with(Cell::get)
}

/// [`plan_identity_tuned`] with a memo of pairwise ground coverage keyed
/// by line digests, `(prior, candidate) -> (prior over candidate,
/// candidate over prior)`. Coverage is a pure function of the two lines,
/// so a fold that leaves most lines as they were pays only for the pairs
/// it changed.
pub fn plan_identity_memo(
    prior: &[PriorSection],
    next: &[CandidateSection],
    params: &IdentityParams,
    memo: &mut HashMap<(u64, u64), (f64, f64)>,
) -> IdentityPlan {
    plan_identity_forbidding(prior, next, params, memo, &|_, _| false)
}

/// [`plan_identity_memo`] where `forbid(i, j)` removes the same-corridor edge
/// between prior `i` and candidate `j`: the pair share ground but must not be
/// one section. Asked once for a candidate that exactly one prior reaches, and
/// never for a prior paired with its own line.
pub fn plan_identity_forbidding(
    prior: &[PriorSection],
    next: &[CandidateSection],
    params: &IdentityParams,
    memo: &mut HashMap<(u64, u64), (f64, f64)>,
    forbid: &dyn Fn(usize, usize) -> bool,
) -> IdentityPlan {
    PLANS_RUN.with(|n| n.set(n.get() + 1));
    let np = prior.len();
    let nc = next.len();

    // Same-corridor edges and their mutual overlap, computed once. The padded
    // bounding boxes gate the O(polyline²) coverage test: two grounds can only
    // share a corridor within GROUND_TOL_M if their padded boxes overlap, so a
    // geographically distant pair costs O(1) instead of a full scan. Behaviour
    // is unchanged, a distant pair scored 0 coverage before, but the plan's
    // cost now tracks the co-located ground, not the whole catalogue.
    let p_bb: Vec<(f64, f64, f64, f64)> = prior
        .iter()
        .map(|p| ground_bbox_padded(&p.polyline))
        .collect();
    let c_bb: Vec<(f64, f64, f64, f64)> = next
        .iter()
        .map(|c| ground_bbox_padded(&c.polyline))
        .collect();
    let p_digest: Vec<u64> = prior.iter().map(|p| line_digest(&p.polyline)).collect();
    let c_digest: Vec<u64> = next.iter().map(|c| line_digest(&c.polyline)).collect();
    // Read by the size guard and by the agreement tier's tie-break.
    let guarded = params.merge_size_ratio > 0.0;
    // Metres each ground represents: the split and merge tie-breaks prefer
    // the ground carrying more support.
    let p_metres: Vec<f64> = prior
        .iter()
        .map(|p| calculate_route_distance(&p.polyline))
        .collect();
    let c_metres: Vec<f64> = next
        .iter()
        .map(|c| calculate_route_distance(&c.polyline))
        .collect();
    // How far a pair's lengths sit apart. Two lines can cover each other
    // whole at the ground tolerance and still be different sections (a
    // short line and a longer one that runs it out and back beside it), so
    // an agreement tie on overlap goes to the pair whose lengths agree, and
    // a line paired with itself always wins its own tie.
    let gap = |i: usize, j: usize| (p_metres[i] - c_metres[j]).abs();
    let mut edge = vec![vec![false; nc]; np];
    let mut mo = vec![vec![0.0_f64; nc]; np];
    let mut contained = vec![vec![false; nc]; np];
    for (i, p) in prior.iter().enumerate() {
        for (j, c) in next.iter().enumerate() {
            // An empty ground has an inverted padded box, so it would never
            // pass the gate; pair two empties directly (vacuous coverage,
            // see `coverage`) so the degenerate candidate carries its holder.
            if p.polyline.is_empty() || c.polyline.is_empty() {
                if p.polyline.is_empty() && c.polyline.is_empty() {
                    edge[i][j] = true;
                    mo[i][j] = 1.0;
                    contained[i][j] = true;
                }
                continue;
            }
            if !padded_boxes_meet(p_bb[i], c_bb[j]) {
                continue;
            }
            // The same line covers itself completely; most candidates are
            // their own prior, so this is the common pair.
            if p.polyline == c.polyline {
                edge[i][j] = true;
                mo[i][j] = 1.0;
                contained[i][j] = true;
                continue;
            }
            let (cov_pc, cov_cp) = *memo.entry((p_digest[i], c_digest[j])).or_insert_with(|| {
                (
                    coverage(&p.polyline, &c.polyline, GROUND_TOL_M),
                    coverage(&c.polyline, &p.polyline, GROUND_TOL_M),
                )
            });
            edge[i][j] = cov_pc.max(cov_cp) >= CARRY_COVERAGE;
            mo[i][j] = cov_pc.min(cov_cp);
            contained[i][j] = cov_pc >= CARRY_COVERAGE;
        }
    }
    // A pair the caller forbids is not an edge. Only a candidate a single
    // prior reaches can be forbidden: one that several reach is a merge, and
    // the merge rule settles who carries it.
    for j in 0..nc {
        let mut reach = (0..np).filter(|&i| edge[i][j]);
        let (Some(i), None) = (reach.next(), reach.next()) else {
            continue;
        };
        if prior[i].polyline != next[j].polyline && forbid(i, j) {
            edge[i][j] = false;
            mo[i][j] = 0.0;
            contained[i][j] = false;
        }
    }

    // A contained prior carrying too small a share of the candidate's metres
    // to be its successor. It keeps competing at the bare same-corridor tier,
    // so it can still carry its OWN ground, it just cannot take a candidate
    // from a prior that dominates it on age alone. A candidate of no length
    // dwarfs nothing.
    let dwarfed = |i: usize, j: usize| -> bool {
        guarded && c_metres[j] > 0.0 && p_metres[i] < params.merge_size_ratio * c_metres[j]
    };
    // A contained prior the guard has just demoted. It measures the prior
    // against the candidate, so a ratio above every contained prior demotes
    // them all into one tier where age alone would hand the candidate to the
    // shortest, which is the capture the guard exists to stop.
    let demoted = |i: usize, j: usize| -> bool { contained[i][j] && dwarfed(i, j) };

    // Each candidate nominates a prior in three tiers. First a prior whose
    // extent AGREES with the candidate (mutual overlap at or above
    // RECUT_AGREEMENT): a 1:1 match, ranked by overlap, then by how closely
    // the two lengths agree, then seniority. This tier makes the pairing
    // idempotent, a catalogue paired against itself is all carries, where
    // containment-plus-seniority let a short senior prior inside a long
    // candidate's corridor out-nominate the candidate's own exact match,
    // minting a duplicate on every converged detect. Then
    // the senior among priors CONTAINED in the candidate's corridor (the
    // genuine merge shape, a retiring prior lies inside its successor).
    // Then the senior among all same-corridor priors (the split shape, a
    // piece nominates the prior it came from). Containment before the rest
    // stops a mere one-way overlap from a senior neighbour out-nominating
    // the candidate's mutual-best prior (marginal capture). Seniority is
    // earliest first_seen, then more visits, then more metres, then smaller id.
    let cand_pick: Vec<Option<usize>> = (0..nc)
        .map(|j| {
            let tier_of = |i: usize| -> u8 {
                if mo[i][j] >= RECUT_AGREEMENT {
                    2
                } else if contained[i][j] && !dwarfed(i, j) {
                    1
                } else {
                    0
                }
            };
            let mut best: Option<usize> = None;
            for i in 0..np {
                if !(edge[i][j] && mo[i][j] >= params.merge_mutual_floor) {
                    continue;
                }
                let wins = match best {
                    None => true,
                    Some(b) => match tier_of(i).cmp(&tier_of(b)) {
                        std::cmp::Ordering::Greater => true,
                        std::cmp::Ordering::Less => false,
                        std::cmp::Ordering::Equal => {
                            if tier_of(i) == 2 && mo[i][j] != mo[b][j] {
                                mo[i][j] > mo[b][j]
                            } else if tier_of(i) == 2 && gap(i, j) != gap(b, j) {
                                gap(i, j) < gap(b, j)
                            } else if demoted(i, j) && demoted(b, j) && p_metres[i] != p_metres[b] {
                                p_metres[i] > p_metres[b]
                            } else {
                                more_senior(&prior[i], &prior[b])
                            }
                        }
                    },
                };
                if wins {
                    best = Some(i);
                }
            }
            best
        })
        .collect();

    // Each prior nominates the candidate it overlaps most. The winner takes more
    // mutual overlap, then, among agreeing candidates, the length closer to the
    // prior's, then more metres, then more visits, then a smaller SW corner,
    // then a smaller index.
    let prior_pick: Vec<Option<usize>> = (0..np)
        .map(|i| {
            let mut best: Option<usize> = None;
            for j in 0..nc {
                if !edge[i][j] {
                    continue;
                }
                let wins = match best {
                    None => true,
                    Some(b)
                        if mo[i][j] == mo[i][b]
                            && mo[i][j] >= RECUT_AGREEMENT
                            && gap(i, j) != gap(i, b) =>
                    {
                        gap(i, j) < gap(i, b)
                    }
                    Some(b) => better_candidate(mo[i][j], &next[j], mo[i][b], &next[b], j, b),
                };
                if wins {
                    best = Some(j);
                }
            }
            best
        })
        .collect();

    // A carry is confirmed where the two nominations agree. Record, per
    // candidate, the prior that carried it (for retirement reasons below).
    let mut carrier_of: Vec<Option<usize>> = vec![None; nc];
    for (i, &pick) in prior_pick.iter().enumerate() {
        if let Some(j) = pick
            && cand_pick[j] == Some(i)
        {
            carrier_of[j] = Some(i);
        }
    }

    // Second chance. A prior that lost its nominated candidate to a senior and
    // a candidate left without a carrier can still agree with each other, one
    // ground held twice over. Minting that candidate would put a second id on
    // ground and members the prior already holds, so the pair is confirmed
    // here. Priors go in seniority order and each takes its best free
    // candidate, so the pairing does not depend on input order.
    let mut by_seniority: Vec<usize> = (0..np).collect();
    by_seniority.sort_by(|&a, &b| {
        if more_senior(&prior[a], &prior[b]) {
            std::cmp::Ordering::Less
        } else if more_senior(&prior[b], &prior[a]) {
            std::cmp::Ordering::Greater
        } else {
            std::cmp::Ordering::Equal
        }
    });
    for i in by_seniority {
        if carrier_of.contains(&Some(i)) {
            continue;
        }
        let mut best: Option<usize> = None;
        for j in 0..nc {
            if carrier_of[j].is_some() || !edge[i][j] || mo[i][j] < RECUT_AGREEMENT {
                continue;
            }
            if best.is_none_or(|b| better_candidate(mo[i][j], &next[j], mo[i][b], &next[b], j, b)) {
                best = Some(j);
            }
        }
        if let Some(j) = best {
            carrier_of[j] = Some(i);
        }
    }

    // Candidate decisions. Label a confirmed carry by the graph shape around it:
    // a candidate several priors reach is a merge target; a prior reaching
    // several candidates is a split; otherwise a plain 1:1 carry.
    let decisions: Vec<Decision> = (0..nc)
        .map(|j| match carrier_of[j] {
            Some(i) => {
                let merge_degree = (0..np).filter(|&x| edge[x][j]).count();
                let split_degree = (0..nc).filter(|&y| edge[i][y]).count();
                let id = prior[i].id.clone();
                if merge_degree > 1 {
                    Decision::MergeInherit { id }
                } else if split_degree > 1 {
                    Decision::SplitInherit { id }
                } else {
                    Decision::Carry { id }
                }
            }
            None => Decision::Mint {
                // A minted candidate that still nominated a same-corridor prior
                // is a split loser: it shares ground with the prior but lost the
                // carry to a sibling. Record that prior as the parent so lineage
                // survives ("split into X and Y"). A candidate that nominated no
                // prior is genuinely new ground.
                split_from: cand_pick[j].map(|i| prior[i].id.clone()),
            },
        })
        .collect();

    // Retirements: any prior that carried no candidate. It merged into the
    // winner of its best-overlap candidate when that candidate was carried by
    // someone else, otherwise its ground is simply gone.
    let carried_prior: Vec<bool> = (0..np)
        .map(|i| (0..nc).any(|j| carrier_of[j] == Some(i)))
        .collect();
    let mut retired = Vec::new();
    for i in 0..np {
        if carried_prior[i] {
            continue;
        }
        let reason = match prior_pick[i] {
            Some(j) => match carrier_of[j] {
                Some(w) if w != i => RetireReason::MergedInto {
                    id: prior[w].id.clone(),
                },
                _ => RetireReason::Dissolved,
            },
            None => RetireReason::Dissolved,
        };
        retired.push(Retirement {
            id: prior[i].id.clone(),
            reason,
        });
    }

    IdentityPlan { decisions, retired }
}

/// `a` is more senior than `b`: earlier first_seen, then more visits, then more
/// metres, then a smaller id. Total, so a merge always picks the same winner.
fn more_senior(a: &PriorSection, b: &PriorSection) -> bool {
    match a.first_seen.cmp(&b.first_seen) {
        std::cmp::Ordering::Less => true,
        std::cmp::Ordering::Greater => false,
        std::cmp::Ordering::Equal => match a.visit_count.cmp(&b.visit_count) {
            std::cmp::Ordering::Greater => true,
            std::cmp::Ordering::Less => false,
            std::cmp::Ordering::Equal => {
                match calculate_route_distance(&a.polyline)
                    .total_cmp(&calculate_route_distance(&b.polyline))
                {
                    std::cmp::Ordering::Greater => true,
                    std::cmp::Ordering::Less => false,
                    std::cmp::Ordering::Equal => a.id < b.id,
                }
            }
        },
    }
}

/// Candidate `(mo_a, a)` at index `ja` beats `(mo_b, b)` at index `jb` for a
/// prior's split nomination: more mutual overlap, then more metres, then more
/// visits, then a smaller SW corner, then a smaller index.
fn better_candidate(
    mo_a: f64,
    a: &CandidateSection,
    mo_b: f64,
    b: &CandidateSection,
    ja: usize,
    jb: usize,
) -> bool {
    match mo_a.total_cmp(&mo_b) {
        std::cmp::Ordering::Greater => true,
        std::cmp::Ordering::Less => false,
        std::cmp::Ordering::Equal => {
            match calculate_route_distance(&a.polyline)
                .total_cmp(&calculate_route_distance(&b.polyline))
            {
                std::cmp::Ordering::Greater => true,
                std::cmp::Ordering::Less => false,
                std::cmp::Ordering::Equal => match a.visit_count.cmp(&b.visit_count) {
                    std::cmp::Ordering::Greater => true,
                    std::cmp::Ordering::Less => false,
                    std::cmp::Ordering::Equal => {
                        let (sa, sb) = (sw_corner(&a.polyline), sw_corner(&b.polyline));
                        match sa.0.total_cmp(&sb.0).then(sa.1.total_cmp(&sb.1)) {
                            std::cmp::Ordering::Less => true,
                            std::cmp::Ordering::Greater => false,
                            std::cmp::Ordering::Equal => ja < jb,
                        }
                    }
                },
            }
        }
    }
}

// ============================================================================
// Hysteresis, the low-pass filter over the plan
// ============================================================================

/// Tunable thresholds for [`HysteresisState`]. Defaults are the design's
/// calibrated values; a `Tunables`-style struct rather than magic literals.
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct HysteresisParams {
    /// Consecutive decisive plans before a dissolve or re-cut applies. An armed
    /// step ([`HysteresisState::arm_decisive`]) runs at 1 instead.
    pub k: u8,
    /// Extents overlapping by at least this adopt geometry immediately; below it
    /// a carried section is a material re-cut and debounces.
    pub recut_agreement: f64,
    /// Passed through to [`plan_identity_tuned`]'s [`IdentityParams`]. Default
    /// 0.0 keeps the shipped behaviour; a non-zero floor is the opt-in
    /// marginal-capture fix.
    pub merge_mutual_floor: f64,
    /// Passed through to [`plan_identity_tuned`]'s [`IdentityParams`] at the
    /// same 0.3.
    pub merge_size_ratio: f64,
    /// Steps a tombstone is kept after the step that retired it; see
    /// `TOMBSTONE_HORIZON_STEPS`. Defaulted on decode, so params from an
    /// older blob take the default rather than failing.
    #[serde(default = "default_tombstone_horizon_steps")]
    pub tombstone_horizon_steps: u64,
    /// Share of a held section's rides a longer line may leave off before it is
    /// no longer that section. A cut that grows the line and would shed more
    /// than this share of the rides is separate ground: it mints its own id,
    /// and the held section keeps its rides until the batch stops drawing it.
    /// Never written to the registry blob: a tuning, not state, so the blob's
    /// bytes are unchanged and every decode takes the current value.
    #[serde(skip, default = "default_split_shed_share")]
    pub split_shed_share: f64,
    /// Metres a carried line may run beside the held line and still adopt at
    /// once; see [`RECUT_SIDEWAYS_M`]. A tuning like `split_shed_share`, never
    /// written to the registry blob.
    #[serde(skip, default = "default_recut_sideways_m")]
    pub recut_sideways_m: f64,
    /// Metres an end of a carried line may lie from the held line's and still
    /// adopt at once; see [`RECUT_END_M`]. Never written to the registry blob.
    #[serde(skip, default = "default_recut_end_m")]
    pub recut_end_m: f64,
}

impl Default for HysteresisParams {
    fn default() -> Self {
        Self {
            k: DEFAULT_K,
            recut_agreement: RECUT_AGREEMENT,
            merge_mutual_floor: 0.0,
            merge_size_ratio: 0.3,
            tombstone_horizon_steps: TOMBSTONE_HORIZON_STEPS,
            split_shed_share: SPLIT_SHED_SHARE,
            recut_sideways_m: RECUT_SIDEWAYS_M,
            recut_end_m: RECUT_END_M,
        }
    }
}

/// One held section in the visible view.
#[derive(Clone, Debug, Serialize, Deserialize)]
struct HeldSection {
    polyline: Vec<GpsPoint>,
    visit_count: u32,
    first_seen: u64,
    /// The step that tombstoned it; `None` while visible. A tombstone decoded
    /// from a blob older than the stamp also reads `None`, and the next step
    /// stamps it with its own number, so it is kept a full horizon from there.
    #[serde(default)]
    retired_at: Option<u64>,
}

/// The debounce ledger of one visible id: both directions' streaks held
/// together, so neither kind of step erases the other's evidence. A frozen
/// carry advances the re-cut streak and preserves the dissolve streak; a
/// retiring plan advances the dissolve streak and preserves the re-cut
/// streak; only a decisive continuation (an agreement carry, or a fired
/// change) clears the ledger. The single-`kind` predecessor reset the other
/// streak on every flip, so a marginal capture rotating with absence pinned a
/// dead id forever (the corpus replay's stale visible-only sections) and
/// alternating plans never converged.
#[derive(Clone, Debug, Serialize, Deserialize)]
struct Pending {
    /// Retiring plans since the last decisive continuation.
    dissolve_streak: u8,
    /// Frozen carries since the last decisive continuation. A target that
    /// neither agrees with the one before it nor shares ground with the held
    /// line starts the streak again.
    recut_streak: u8,
    /// The batch geometry a re-cut will snap to at `k`: refreshed on every
    /// frozen carry, kept through retiring steps (the id keeps competing on
    /// the geometry it is re-cutting to). `None` while only absence has
    /// accumulated.
    target: Option<CandidateSection>,
}

/// What a held section should become after one step. Returned by the appliers
/// so `step` performs every mutation (including moving a dissolved ground into
/// the tombstones) in one place, after the read-only pass over the old view.
enum HeldAction {
    /// Stays visible with this geometry, no debounce.
    Keep(HeldSection),
    /// Stays visible with an active debounce toward a dissolve or re-cut.
    KeepPending(HeldSection, Pending),
    /// A sustained dissolve fired: retain the ground as a tombstone.
    Tombstone(HeldSection),
}

/// What one [`HysteresisState::step`] did, for measurement and assertions.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct StepOutcome {
    /// Sections in the batch this step.
    pub raw_count: usize,
    /// Sections in the visible view after the step.
    pub visible_count: usize,
    /// Fresh ids assigned to genuinely new ground.
    pub minted: usize,
    /// Ids restored from a tombstone because their ground re-emerged.
    pub restored: usize,
    /// Sustained dissolves that fired this step (moved to a tombstone).
    pub dissolved: usize,
    /// Tombstones dropped at the start of this step, their horizon passed.
    pub expired: usize,
    /// Sustained re-cuts that fired this step (geometry snapped to the batch).
    pub recut_applied: usize,
    /// Ids carrying an active debounce after the step.
    pub debouncing: usize,
    /// The fired retirements, each with the reason the plan gave at fire time
    /// (gone ground, or merged into a named survivor). The emitter's per-id
    /// record; `dissolved` is its length. Mints and restores need no list -
    /// the parallel [`CandidateResolution`]s already name them.
    pub retired: Vec<Retirement>,
    /// The ids whose sustained re-cut fired this step, in visible-id order.
    /// `recut_applied` is its length; the adopted geometry is the resolution
    /// carrying each id.
    pub recut_ids: Vec<String>,
    /// What each fired re-cut waited for, parallel to `recut_ids`. An
    /// adoption that agreed at once waited for nothing and is not listed.
    pub recut_confirmations: Vec<Confirmations>,
}

/// The detects that confirmed a fired re-cut and the `k` it needed. A step
/// standing for several arrivals confirms it with each, so `reached` can pass
/// `needed`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Confirmations {
    pub reached: u8,
    pub needed: u8,
}

/// How one candidate entered the visible view this step. The mirroring
/// contract a stateful caller (the veloqrs registry) builds on: for every
/// fate except [`CarriedFrozen`](CandidateFate::CarriedFrozen), the visible
/// ground held under the candidate's id IS the candidate's polyline, so the
/// caller's payload must follow it. A frozen carry keeps the prior geometry
/// until the re-cut debounce fires.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CandidateFate {
    /// Carried a prior and adopted the batch geometry: the extents agreed,
    /// or a sustained re-cut fired this step.
    CarriedAdopted,
    /// Carried a prior mid re-cut debounce; the held geometry stays frozen.
    CarriedFrozen,
    /// Fresh ground under a newly minted id.
    Minted,
    /// A tombstoned ground re-emerged under its old id.
    Restored,
}

/// One candidate's visible stable id and how it got it, parallel to the
/// `next` slice passed to [`HysteresisState::step_assign`].
#[derive(Clone, Debug)]
pub struct CandidateResolution {
    pub id: String,
    pub fate: CandidateFate,
    /// The visible id of the prior this candidate was carved from, set only on
    /// a freshly minted split loser (fate [`Minted`](CandidateFate::Minted)).
    /// A restored or carried candidate, and genuinely new ground, leave it
    /// `None`. Lets the caller store lineage without re-deriving the graph.
    pub split_from: Option<String>,
}

/// A change one step proposes for a held id, which the debounce counts before
/// it applies. The caller credits each with how many confirmations its step
/// stands for, see [`HysteresisState::step_assign_credited`].
#[derive(Clone, Copy, Debug)]
pub enum PendingChange<'a> {
    /// A material re-cut onto the candidate at this index of the step's batch.
    Recut(usize),
    /// A retirement for this reason. `survivor` is the index of the candidate
    /// carrying the senior id of a merge, `None` for a dissolve.
    Retire {
        reason: &'a RetireReason,
        survivor: Option<usize>,
    },
}

/// The streak a step adds for a credit: at least the step itself, and no more
/// than a streak can hold.
fn confirmations(credit: u32) -> u8 {
    u8::try_from(credit.max(1)).unwrap_or(u8::MAX)
}

/// The assign-once identity registry plus its hysteresis debounce. Holds the
/// visible catalogue (stable id -> held ground), the tombstones a dissolved
/// ground can re-emerge under, and the per-id debounce counters. In-memory for
/// the lab; the engine persists the same shape.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct HysteresisState {
    params: HysteresisParams,
    visible: BTreeMap<String, HeldSection>,
    tombstones: BTreeMap<String, HeldSection>,
    pending: BTreeMap<String, Pending>,
    /// Monotonic counter minting first_seen ordinals and `s_<n>` ids. Only ever
    /// grows, so a fresh id never collides with a live or tombstoned one.
    ordinal: u64,
    /// Set by [`arm_decisive`](Self::arm_decisive) and consumed by the next
    /// step, which then runs at `k = 1`. Part of the state, so the fold stays a
    /// pure function of it. Trailing and defaulted, so an older blob decodes.
    #[serde(default)]
    decisive: bool,
    /// Steps run with an arrival behind them, the clock tombstones age on. It
    /// counts steps rather than time, so the same batches in the same order
    /// expire the same tombstones on any device. Trailing and defaulted like
    /// `decisive`.
    #[serde(default)]
    steps: u64,
}

/// The shed report of a caller that has none: no cut leaves a ride off.
const NO_SHED: fn(&str, usize) -> f64 = |_, _| 0.0;

impl Default for HysteresisState {
    fn default() -> Self {
        Self::new(HysteresisParams::default())
    }
}

impl HysteresisState {
    pub fn new(params: HysteresisParams) -> Self {
        Self {
            params,
            visible: BTreeMap::new(),
            tombstones: BTreeMap::new(),
            pending: BTreeMap::new(),
            ordinal: 0,
            decisive: false,
            steps: 0,
        }
    }

    /// Arm the next step to apply dissolves and re-cuts on the first decisive
    /// plan instead of accumulating `k`.
    ///
    /// The debounce exists to absorb detector noise: a single add must not flip
    /// the visible view. A caller-side event that changes what the detector
    /// looks for is not that noise, so the batch it produces is trusted at once
    /// and the view tracks it in one step. Additions are immediate either way;
    /// this is only about how fast a departure or a re-cut lands.
    pub fn arm_decisive(&mut self) {
        self.decisive = true;
    }

    /// Whether the next step runs decisively.
    pub fn is_decisive(&self) -> bool {
        self.decisive
    }

    /// Change how many steps a tombstone is kept, on a state already built,
    /// for a replay that sweeps the horizon. It takes effect from the next
    /// step and changes nothing else.
    pub fn set_tombstone_horizon_steps(&mut self, steps: u64) {
        self.params.tombstone_horizon_steps = steps;
    }

    /// Fold a fresh batch catalogue into the visible view, damping churn.
    ///
    /// Additions are immediate: a candidate matching no held section appears at
    /// once, restoring its old id if its ground re-emerged from a tombstone,
    /// otherwise minting a fresh one. A carried section folds the batch's visits
    /// immediately and adopts geometry immediately when the extents agree; a
    /// material re-cut, and any dissolve, debounce over `k` decisive detects
    /// before they apply. A debounce, not a freeze: once the batch sustains the
    /// change for `k` steps it applies.
    pub fn step(&mut self, next: &[CandidateSection]) -> StepOutcome {
        self.step_assign(next).0
    }

    /// [`step_assign`](Self::step_assign) with no caller-side loss to report.
    pub fn step_assign(
        &mut self,
        next: &[CandidateSection],
    ) -> (StepOutcome, Vec<CandidateResolution>) {
        self.step_assign_guarded(next, &|_, _| false)
    }

    /// [`step`](Self::step) that also returns, parallel to `next`, the visible
    /// stable id each candidate resolved to and its [`CandidateFate`]. Every
    /// candidate maps to exactly one visible id (a carry/split/merge target
    /// inherits its prior's id, a mint or a tombstone-restore takes the
    /// fresh/restored id), so a stateful caller like the veloqrs registry can
    /// join its own per-id payload, real DB id, members, name, onto the plan
    /// without re-deriving the graph. The fate carries the geometry contract:
    /// unless it is `CarriedFrozen`, the visible ground under that id is the
    /// candidate's polyline, and the caller's payload must follow it. The pure
    /// layer's `s_<n>` id is the join key; the caller keeps the content id it
    /// persists on the side (sport and heart cell with the next free ordinal,
    /// or a clock id for a section with no line).
    ///
    /// `loses(id, j)` is the caller's half of the agreement floor: whether
    /// adopting candidate `j` under held id `id` would lose evidence the pure
    /// layer cannot see, a member whose track no longer qualifies on the new
    /// line. Asked only for a carry whose extents agree and whose passes
    /// hold; a `true` makes it a material re-cut like a visit loss.
    pub fn step_assign_guarded(
        &mut self,
        next: &[CandidateSection],
        loses: &dyn Fn(&str, usize) -> bool,
    ) -> (StepOutcome, Vec<CandidateResolution>) {
        self.fold(next, loses, &NO_SHED, &|_, _| 1, true)
    }

    /// [`step_assign_guarded`](Self::step_assign_guarded) for a step that
    /// stands for several arrivals folded at once. `credit(id, change)` is how
    /// many confirmations the step gives the change it proposes for held id
    /// `id`: the arrivals one at a time would each have been a step, and the
    /// caller knows which of them the change was there for. A credit of one is
    /// a plain step, and a credit of zero counts as one, since the step itself
    /// proposed the change.
    pub fn step_assign_credited(
        &mut self,
        next: &[CandidateSection],
        loses: &dyn Fn(&str, usize) -> bool,
        credit: &dyn Fn(&str, PendingChange<'_>) -> u32,
    ) -> (StepOutcome, Vec<CandidateResolution>) {
        self.fold(next, loses, &NO_SHED, credit, true)
    }

    /// [`step_assign_credited`](Self::step_assign_credited) where the caller
    /// also reports `shed(id, j)`: the share of held `id`'s rides that
    /// candidate `j` leaves off. A candidate that grows the line and sheds more
    /// than [`HysteresisParams::split_shed_share`] is not a re-cut of `id`. It
    /// is separate ground that mints its own id, and `id` keeps its rides until
    /// the batch stops drawing it. Asked only for a pair that shares a
    /// corridor, and at most once per step for each.
    pub fn step_assign_shedding(
        &mut self,
        next: &[CandidateSection],
        loses: &dyn Fn(&str, usize) -> bool,
        shed: &dyn Fn(&str, usize) -> f64,
        credit: &dyn Fn(&str, PendingChange<'_>) -> u32,
    ) -> (StepOutcome, Vec<CandidateResolution>) {
        self.fold(next, loses, shed, credit, true)
    }

    /// [`rerun_assign_guarded`](Self::rerun_assign_guarded) with the shed
    /// report of [`step_assign_shedding`](Self::step_assign_shedding).
    pub fn rerun_assign_shedding(
        &mut self,
        next: &[CandidateSection],
        loses: &dyn Fn(&str, usize) -> bool,
        shed: &dyn Fn(&str, usize) -> f64,
    ) -> (StepOutcome, Vec<CandidateResolution>) {
        self.fold(next, loses, shed, &|_, _| 1, false)
    }

    /// [`step_assign_guarded`](Self::step_assign_guarded) for a step with no
    /// arrival behind it, a re-detect of what is already held. It debounces
    /// like any step, but the tombstones age on arrivals, so it neither
    /// advances their clock nor drops one, and a re-run of an unchanged batch
    /// leaves the state as it found it.
    pub fn rerun_assign_guarded(
        &mut self,
        next: &[CandidateSection],
        loses: &dyn Fn(&str, usize) -> bool,
    ) -> (StepOutcome, Vec<CandidateResolution>) {
        self.fold(next, loses, &NO_SHED, &|_, _| 1, false)
    }

    fn fold(
        &mut self,
        next: &[CandidateSection],
        loses: &dyn Fn(&str, usize) -> bool,
        shed: &dyn Fn(&str, usize) -> f64,
        credit: &dyn Fn(&str, PendingChange<'_>) -> u32,
        arrival: bool,
    ) -> (StepOutcome, Vec<CandidateResolution>) {
        // Before the mint pass reads them.
        let expired = if arrival {
            self.steps += 1;
            self.expire_tombstones()
        } else {
            0
        };
        // An armed step runs at k = 1: the first decisive plan applies.
        let k = if std::mem::take(&mut self.decisive) {
            1
        } else {
            self.params.k
        };
        // The caller's loss query, asked at most once per (id, candidate) across
        // both plan passes and the carries they resolve.
        let loss_cache: RefCell<BTreeMap<(String, usize), bool>> = RefCell::new(BTreeMap::new());
        let loses_once = |id: &str, j: usize| -> bool {
            if let Some(&cached) = loss_cache.borrow().get(&(id.to_string(), j)) {
                return cached;
            }
            let lost = loses(id, j);
            loss_cache.borrow_mut().insert((id.to_string(), j), lost);
            lost
        };

        // A section mid re-cut competes on the batch geometry it is re-cutting TO
        // (its pending target), not its stale frozen footprint. Presenting the
        // stale, larger footprint lets it capture a neighbouring candidate's
        // identity while the geometry is held, minting phantom duplicates of the
        // carved-off piece (the balanced-split cascade). It still matches its own
        // re-cut candidate, which equals this target.
        let prior: Vec<PriorSection> = self
            .visible
            .iter()
            .map(|(id, h)| {
                let polyline = match self.pending.get(id).and_then(|p| p.target.as_ref()) {
                    Some(t) => t.polyline.clone(),
                    None => h.polyline.clone(),
                };
                PriorSection {
                    id: id.clone(),
                    polyline,
                    first_seen: h.first_seen,
                    visit_count: h.visit_count,
                }
            })
            .collect();
        let params = IdentityParams {
            merge_mutual_floor: self.params.merge_mutual_floor,
            merge_size_ratio: self.params.merge_size_ratio,
        };

        // A prior only has a pending target from the step AFTER it diverged, so on
        // the first divergent step the loop above hands the plan the footprint the
        // batch has already replaced. Close that window by planning twice: the
        // first pass learns which candidate each prior matched, the second competes
        // every materially re-cutting prior on that candidate instead of the ground
        // it is leaving. Two passes, not to convergence: the first discovers the
        // targets, the second competes on them, and a third would only move more
        // matches again. The seeding rule reads the first plan alone and never
        // iteration order, so the step stays byte-identical and permutation-stable.
        // The coverage memo is threaded through both passes, so the second pays
        // only for the pairs whose prior geometry it changed.
        let mut memo: HashMap<(u64, u64), (f64, f64)> = HashMap::new();
        // A longer cut that leaves off too many of a held section's rides is
        // not that section. Its edge to the section is removed, so it carries
        // a section of its own and the held one is carried by whatever still
        // draws it, or dissolves. The parent is kept for the lineage.
        let shed_cache: RefCell<BTreeMap<(String, usize), f64>> = RefCell::new(BTreeMap::new());
        let split_parents: RefCell<BTreeMap<usize, String>> = RefCell::new(BTreeMap::new());
        let forbid = |i: usize, j: usize| -> bool {
            let id = prior[i].id.as_str();
            let Some(held) = self.visible.get(id) else {
                return false;
            };
            if calculate_route_distance(&next[j].polyline)
                <= calculate_route_distance(&held.polyline)
            {
                return false;
            }
            let key = (id.to_string(), j);
            let cached = shed_cache.borrow().get(&key).copied();
            let share = cached.unwrap_or_else(|| {
                let share = shed(id, j);
                shed_cache.borrow_mut().insert(key, share);
                share
            });
            let splits = share > self.params.split_shed_share;
            if splits {
                split_parents
                    .borrow_mut()
                    .entry(j)
                    .or_insert_with(|| id.to_string());
            }
            splits
        };
        let first = plan_identity_forbidding(&prior, next, &params, &mut memo, &forbid);
        let prior_index: BTreeMap<&str, usize> = prior
            .iter()
            .enumerate()
            .map(|(i, p)| (p.id.as_str(), i))
            .collect();
        let mut seeded = prior.clone();
        let mut reseeded = false;
        for (j, d) in first.decisions.iter().enumerate() {
            let Some(id) = d.carried_id() else { continue };
            let (Some(&i), Some(held)) = (prior_index.get(id), self.visible.get(id)) else {
                continue;
            };
            if self.adopts_outright(held, &next[j], || loses_once(id, j))
                || seeded[i].polyline == next[j].polyline
            {
                continue;
            }
            seeded[i].polyline = next[j].polyline.clone();
            reseeded = true;
        }
        // A mint's parent is the ground it was carved from, which only the
        // first pass still holds: the second presents a re-cutting prior on
        // the candidate it matched, and a sibling carved off the far end no
        // longer shares a corridor with that, so its mint would name nobody.
        let lineage: Vec<Option<String>> = first
            .decisions
            .iter()
            .map(|d| d.split_from().map(str::to_string))
            .collect();
        let plan = if reseeded {
            plan_identity_forbidding(&seeded, next, &params, &mut memo, &forbid)
        } else {
            first
        };

        // Index the plan by prior id: which candidate carried it, and which
        // priors retired and why. `carried` doubles as the carry half of the
        // per-candidate id assignment.
        let mut carried: BTreeMap<&str, usize> = BTreeMap::new();
        for (j, d) in plan.decisions.iter().enumerate() {
            if let Some(id) = d.carried_id() {
                carried.insert(id, j);
            }
        }
        let retired: BTreeMap<&str, &RetireReason> = plan
            .retired
            .iter()
            .map(|r| (r.id.as_str(), &r.reason))
            .collect();

        // The id each candidate becomes visible under. A carried candidate takes
        // its inherited id; a mint/restore fills its slot in the loop below.
        let mut candidate_ids: Vec<String> = vec![String::new(); next.len()];
        for (&id, &j) in &carried {
            candidate_ids[j] = id.to_string();
        }
        let mut fates: Vec<Option<CandidateFate>> = vec![None; next.len()];
        // Parallel to `next`: the split parent a minted loser carried, surfaced
        // on its resolution. Only a fresh mint takes one; a restore comes back
        // as itself.
        let mut split_froms: Vec<Option<String>> = vec![None; next.len()];

        let mut new_visible: BTreeMap<String, HeldSection> = BTreeMap::new();
        let mut new_pending: BTreeMap<String, Pending> = BTreeMap::new();
        let mut out = StepOutcome {
            raw_count: next.len(),
            expired,
            ..StepOutcome::default()
        };

        // Carried and retired held sections. Every prior is exactly one of the
        // two (plan_identity accounts for all of them). Take the old view out so
        // a fired dissolve can move its ground into the tombstones without an
        // outstanding borrow of `self`.
        let old_visible = std::mem::take(&mut self.visible);
        for (id, held) in old_visible {
            let carried_j = carried.get(id.as_str()).copied();
            let action = if let Some(j) = carried_j {
                self.apply_carry(
                    &id,
                    &held,
                    &next[j],
                    k,
                    &mut out,
                    || loses_once(&id, j),
                    || credit(&id, PendingChange::Recut(j)),
                )
            } else if let Some(reason) = retired.get(id.as_str()) {
                let survivor = match reason {
                    RetireReason::MergedInto { id } => carried.get(id.as_str()).copied(),
                    RetireReason::Dissolved => None,
                };
                let credit = credit(&id, PendingChange::Retire { reason, survivor });
                self.apply_retire(&id, &held, reason, k, credit, &mut out)
            } else {
                // Unreachable in a correct plan; hold defensively rather than
                // silently drop a section.
                HeldAction::Keep(held)
            };
            if let Some(j) = carried_j {
                // apply_carry only ever keeps: geometry adopted outright, or
                // frozen behind a re-cut debounce.
                fates[j] = Some(match &action {
                    HeldAction::Keep(_) => CandidateFate::CarriedAdopted,
                    HeldAction::KeepPending(..) => CandidateFate::CarriedFrozen,
                    HeldAction::Tombstone(_) => unreachable!("a carried prior is never tombstoned"),
                });
            }
            match action {
                HeldAction::Keep(h) => {
                    new_visible.insert(id, h);
                }
                HeldAction::KeepPending(h, p) => {
                    new_visible.insert(id.clone(), h);
                    new_pending.insert(id, p);
                }
                HeldAction::Tombstone(mut h) => {
                    h.retired_at = Some(self.steps);
                    self.tombstones.insert(id, h);
                }
            }
        }

        // Mints, immediate. A re-emerged ground restores its tombstoned id.
        for (j, d) in plan.decisions.iter().enumerate() {
            if !matches!(d, Decision::Mint { .. }) {
                continue;
            }
            let cand = &next[j];
            if let Some(tomb_id) = self.match_tombstone(&cand.polyline) {
                let mut held = self.tombstones.remove(&tomb_id).expect("matched tombstone");
                held.retired_at = None;
                held.polyline = cand.polyline.clone();
                held.visit_count = cand.visit_count.max(held.visit_count);
                candidate_ids[j] = tomb_id.clone();
                fates[j] = Some(CandidateFate::Restored);
                new_visible.insert(tomb_id, held);
                out.restored += 1;
            } else {
                self.ordinal += 1;
                let id = format!("s_{:06}", self.ordinal);
                candidate_ids[j] = id.clone();
                fates[j] = Some(CandidateFate::Minted);
                split_froms[j] = d
                    .split_from()
                    .map(str::to_string)
                    .or_else(|| lineage[j].clone())
                    .or_else(|| split_parents.borrow().get(&j).cloned());
                new_visible.insert(
                    id,
                    HeldSection {
                        polyline: cand.polyline.clone(),
                        visit_count: cand.visit_count,
                        first_seen: self.ordinal,
                        retired_at: None,
                    },
                );
                out.minted += 1;
            }
        }

        out.visible_count = new_visible.len();
        out.debouncing = new_pending.len();
        self.visible = new_visible;
        self.pending = new_pending;
        let resolutions = candidate_ids
            .into_iter()
            .zip(fates)
            .zip(split_froms)
            .map(|((id, fate), split_from)| CandidateResolution {
                id,
                fate: fate.expect("every candidate resolves exactly once"),
                split_from,
            })
            .collect();
        (out, resolutions)
    }

    /// Drop an id from the visible view, its debounce, and any tombstone. The
    /// veloqrs registry calls this when a section's ground passes to a durable
    /// intent row (accept/trim/merge): identity ownership transfers to the DB
    /// row, so the registry must stop carrying, and stop debounce-dissolving -
    /// the ground it no longer owns. Idempotent: forgetting an absent id is a
    /// no-op.
    pub fn forget(&mut self, id: &str) {
        self.visible.remove(id);
        self.pending.remove(id);
        self.tombstones.remove(id);
    }

    /// Retain in this state, as tombstones, the ground `other` holds that this
    /// state does not, and return the ids so retained.
    ///
    /// A caller that rewinds to an earlier state calls this with the state it
    /// left, so ground minted since is not forgotten: if it re-emerges it
    /// returns under the id it had, and no fresh mint can land on one of those
    /// ids because the ordinal never falls behind `other`'s. Ids this state
    /// already holds, visible or tombstoned, are left as they are.
    pub fn retain_unheld_from(&mut self, other: &HysteresisState) -> Vec<String> {
        self.ordinal = self.ordinal.max(other.ordinal);
        self.steps = self.steps.max(other.steps);
        let mut kept = Vec::new();
        let held = other.visible.iter().chain(other.tombstones.iter());
        for (id, section) in held {
            if self.visible.contains_key(id) || self.tombstones.contains_key(id) {
                continue;
            }
            let mut tomb = section.clone();
            tomb.retired_at = Some(section.retired_at.unwrap_or(self.steps));
            self.tombstones.insert(id.clone(), tomb);
            kept.push(id.clone());
        }
        kept
    }

    /// Add one visible prior under a fresh id without planning it against the
    /// held view, and return that id. The ground is held as given, as a mint
    /// would hold it, junior to every id already minted, and every other
    /// visible, pending and tombstoned entry is left exactly as it was. A caller re-admitting ground it let go uses
    /// this so the cost is the one section, not the catalogue. The next step
    /// plans it like any other prior.
    ///
    /// Refuses, returning `None` and changing nothing, when the id it would
    /// mint is already held, visible or tombstoned. The ordinal only grows, so
    /// that happens only on a state whose ordinal fell behind its ids.
    pub fn admit(&mut self, cand: &CandidateSection) -> Option<String> {
        let ordinal = self.ordinal + 1;
        let id = format!("s_{ordinal:06}");
        if self.visible.contains_key(&id)
            || self.tombstones.contains_key(&id)
            || self.pending.contains_key(&id)
        {
            return None;
        }
        self.ordinal = ordinal;
        self.visible.insert(
            id.clone(),
            HeldSection {
                polyline: cand.polyline.clone(),
                visit_count: cand.visit_count,
                first_seen: ordinal,
                retired_at: None,
            },
        );
        Some(id)
    }

    /// Lower a visible id's held visit count after the caller removed `n`
    /// passes from it: an activity deleted from the library. Without this the
    /// next batch reads fewer passes on an unchanged line, which is the
    /// signature of a re-cut, and the ledger would narrate one that never
    /// happened. Unknown ids and over-drops are no-ops and saturate.
    pub fn drop_visits(&mut self, id: &str, n: u32) {
        if let Some(held) = self.visible.get_mut(id) {
            held.visit_count = held.visit_count.saturating_sub(n);
        }
    }

    /// Whether a carried candidate is adopted outright rather than debounced:
    /// the extents agree, the line stays within the sideways bar of the held
    /// line, the batch counts no fewer passes over the new line and the
    /// caller reports no loss of its own. Its negation is a material re-cut,
    /// which is both what [`Self::apply_carry`] debounces and what the step's
    /// second plan pass competes on the matched candidate.
    ///
    /// The bar is read against the held line, never the last target, so two
    /// paths a few metres apart cannot take turns being drawn. A move that is
    /// sustained still lands after `k` arrivals.
    fn adopts_outright(
        &self,
        held: &HeldSection,
        cand: &CandidateSection,
        loses: impl FnOnce() -> bool,
    ) -> bool {
        mutual_overlap(&held.polyline, &cand.polyline) >= self.params.recut_agreement
            && cand.visit_count >= held.visit_count
            && sideways_of_held(&cand.polyline, &held.polyline)
                .is_none_or(|m| m <= self.params.recut_sideways_m)
            && end_move_m(&held.polyline, &cand.polyline) < self.params.recut_end_m
            && !loses()
    }

    /// Decide a carried section: fold visits immediately; adopt geometry now
    /// when [`Self::adopts_outright`] holds, otherwise debounce the re-cut
    /// and keep the old geometry until it sustains `k`.
    ///
    /// The visit floor is what makes agreement a free update. The overlap
    /// tolerance admits a line that grew by a lane-width's worth at each
    /// end, and a longer line is covered by fewer of the old passes, so an
    /// "agreeing" adopt can shed a sixth of a section's history on one add.
    /// A pass count is evidence attributed to the drawn line; a line that
    /// loses evidence is a different cut, whatever the overlap says.
    #[allow(clippy::too_many_arguments)]
    fn apply_carry(
        &self,
        id: &str,
        held: &HeldSection,
        cand: &CandidateSection,
        k: u8,
        out: &mut StepOutcome,
        loses: impl FnOnce() -> bool,
        credit: impl FnOnce() -> u32,
    ) -> HeldAction {
        let visits = cand.visit_count.max(held.visit_count);
        if self.adopts_outright(held, cand, loses) {
            // Extents agree and nothing is lost: adopt the batch geometry,
            // clear any debounce.
            return HeldAction::Keep(HeldSection {
                polyline: cand.polyline.clone(),
                visit_count: visits,
                first_seen: held.first_seen,
                retired_at: None,
            });
        }
        // Material re-cut: debounce, folding visits but freezing geometry. The
        // dissolve streak rides along untouched, so a marginal capture cannot
        // erase the absence evidence a rotation accumulated.
        //
        // The streak counts detects proposing a re-cut of this held ground.
        // A target that moves within the agreement tolerance is the same
        // re-cut, and one that still shares ground with the held line is
        // still a re-cut of it. A target that does neither was reached only
        // through the target before it, so it is a fresh proposal and starts
        // from this step: carrying the streak over would let a line the batch
        // drew once fire on its first detect, onto ground the held line
        // shares nothing with.
        let ledger = self.pending.get(id);
        let same_recut = ledger.and_then(|p| p.target.as_ref()).is_none_or(|t| {
            mutual_overlap(&t.polyline, &cand.polyline) >= self.params.recut_agreement
                || shares_ground(&held.polyline, &cand.polyline)
        });
        let streak = ledger
            .filter(|_| same_recut)
            .map_or(0, |p| p.recut_streak)
            .saturating_add(confirmations(credit()));
        if streak >= k {
            out.recut_applied += 1;
            out.recut_ids.push(id.to_string());
            out.recut_confirmations.push(Confirmations {
                reached: streak,
                needed: k,
            });
            // The count follows the geometry it fired with. Holding the old
            // maximum would read the settled line as a fresh loss on the
            // next step, and re-fire every k steps for ever.
            HeldAction::Keep(HeldSection {
                polyline: cand.polyline.clone(),
                visit_count: cand.visit_count,
                first_seen: held.first_seen,
                retired_at: None,
            })
        } else {
            let frozen = HeldSection {
                polyline: held.polyline.clone(),
                visit_count: visits,
                first_seen: held.first_seen,
                retired_at: None,
            };
            HeldAction::KeepPending(
                frozen,
                Pending {
                    dissolve_streak: ledger.map_or(0, |p| p.dissolve_streak),
                    recut_streak: streak,
                    target: Some(cand.clone()),
                },
            )
        }
    }

    /// Decide a retired section: debounce the plan's retirement by COUNT and
    /// tombstone it once the plan has retired it for `k` detects uninterrupted
    /// by a decisive continuation, whether or not its ground stays covered.
    /// The fired retirement is reported per-id with the reason this step's
    /// plan gave (the fire-time reason: what was true when the change became
    /// visible, not when the streak began).
    ///
    /// Both a merge-away and a plain dissolve debounce identically here, on
    /// plan_identity's retirement persistence alone. A fast-path that skips the
    /// debounce is deliberately NOT used: it would let a single detect flip a
    /// visible section, breaking single-add stability.
    fn apply_retire(
        &self,
        id: &str,
        held: &HeldSection,
        reason: &RetireReason,
        k: u8,
        credit: u32,
        out: &mut StepOutcome,
    ) -> HeldAction {
        let ledger = self.pending.get(id);
        let streak = ledger
            .map_or(0, |p| p.dissolve_streak)
            .saturating_add(confirmations(credit));
        if streak >= k {
            out.dissolved += 1;
            out.retired.push(Retirement {
                id: id.to_string(),
                reason: reason.clone(),
            });
            HeldAction::Tombstone(held.clone())
        } else {
            HeldAction::KeepPending(
                held.clone(),
                Pending {
                    dissolve_streak: streak,
                    recut_streak: ledger.map_or(0, |p| p.recut_streak),
                    target: ledger.and_then(|p| p.target.clone()),
                },
            )
        }
    }

    /// Drop every tombstone retired more than the horizon of steps before this
    /// one, returning how many went. An unstamped tombstone, from a blob older
    /// than the stamp, is stamped with this step first. Its id stays retired:
    /// the ordinal only grows, so no later mint re-issues it.
    fn expire_tombstones(&mut self) -> usize {
        let now = self.steps;
        let horizon = self.params.tombstone_horizon_steps;
        let before = self.tombstones.len();
        self.tombstones.retain(|_, held| {
            let retired_at = *held.retired_at.get_or_insert(now);
            now.saturating_sub(retired_at) <= horizon
        });
        before - self.tombstones.len()
    }

    /// The tombstoned id whose ground the given candidate re-forms, if any. A
    /// restore needs MUTUAL coverage: the one-way tolerance `shares_ground`
    /// grants extent growth would also resurrect a dead id onto a spur that is
    /// mostly foreign ground (the capture-rotation pinning's second half). The
    /// best mutual overlap wins; BTreeMap iteration keeps it deterministic.
    /// A grave whose padded box misses the candidate's scores 0 and is skipped
    /// unscored; an empty ground has no box and is always scored.
    fn match_tombstone(&self, polyline: &[GpsPoint]) -> Option<String> {
        let cand_bb = (!polyline.is_empty()).then(|| ground_bbox_padded(polyline));
        let mut best: Option<(String, f64)> = None;
        for (id, h) in &self.tombstones {
            if let Some(cb) = cand_bb
                && !h.polyline.is_empty()
                && !padded_boxes_meet(cb, ground_bbox_padded(&h.polyline))
            {
                continue;
            }
            #[cfg(test)]
            TOMBSTONE_OVERLAPS.with(|n| n.set(n.get() + 1));
            let mo = mutual_overlap(polyline, &h.polyline);
            if mo >= CARRY_COVERAGE && best.as_ref().is_none_or(|(_, bmo)| mo > *bmo) {
                best = Some((id.clone(), mo));
            }
        }
        best.map(|(id, _)| id)
    }

    // -- read accessors for tests and the measurement -----------------------

    /// The visible section count.
    pub fn visible_len(&self) -> usize {
        self.visible.len()
    }

    /// Visible ids, sorted.
    pub fn visible_ids(&self) -> Vec<String> {
        self.visible.keys().cloned().collect()
    }

    /// Visible ids carrying an active debounce after the last step, sorted.
    /// A caller accumulating what arrived while a change was pending reads
    /// this after every step; an id that leaves the list has either fired
    /// or continued decisively, and its accumulation is over.
    pub fn pending_ids(&self) -> Vec<String> {
        self.pending.keys().cloned().collect()
    }

    /// The visible catalogue as `(id, ground)` pairs, sorted by id.
    pub fn visible_grounds(&self) -> Vec<(String, Vec<GpsPoint>)> {
        self.visible
            .iter()
            .map(|(id, h)| (id.clone(), h.polyline.clone()))
            .collect()
    }

    /// The ground currently held under `id`, if visible.
    pub fn ground_of(&self, id: &str) -> Option<&[GpsPoint]> {
        self.visible.get(id).map(|h| h.polyline.as_slice())
    }

    /// Whether `id` is currently tombstoned (dissolved, retained for re-emergence).
    pub fn is_tombstoned(&self, id: &str) -> bool {
        self.tombstones.contains_key(id)
    }

    /// The ground retained under a tombstoned `id`, if any. A stateful caller
    /// sweeps this when ownership of dead ground passes elsewhere (a durable
    /// user claim), so the tombstone does not outlive the ground it guards.
    pub fn tombstone_ground_of(&self, id: &str) -> Option<&[GpsPoint]> {
        self.tombstones.get(id).map(|h| h.polyline.as_slice())
    }

    /// Tombstoned ids, sorted.
    pub fn tombstone_ids(&self) -> Vec<String> {
        self.tombstones.keys().cloned().collect()
    }

    /// The step that tombstoned `id`, if it is tombstoned and stamped.
    pub fn tombstone_retired_at(&self, id: &str) -> Option<u64> {
        self.tombstones.get(id).and_then(|h| h.retired_at)
    }

    /// Steps run, the clock a tombstone's horizon is counted on.
    pub fn steps(&self) -> u64 {
        self.steps
    }

    /// Ids with an active debounce.
    pub fn pending_len(&self) -> usize {
        self.pending.len()
    }

    /// Visible ids whose debounce is a re-cut, sorted: the batch has
    /// drawn their ground materially differently and the held geometry
    /// is frozen until the change sustains. An id's first step in this
    /// list is the step it competed on a footprint the batch had already
    /// superseded, which is the window a duplicate can be minted in.
    pub fn pending_recut_ids(&self) -> Vec<String> {
        self.pending
            .iter()
            .filter(|(_, p)| p.target.is_some())
            .map(|(id, _)| id.clone())
            .collect()
    }

    /// Every visible id with an active debounce and what it is counting
    /// toward, sorted by id: the confirmations each kind of change has so
    /// far, the line a re-cut would snap to, and how many a change needs.
    /// A ledger counts both kinds at once, so one id may be counting toward
    /// a re-cut and a removal together; a count of zero is no proposal.
    pub fn pending_changes(&self) -> Vec<PendingCount<'_>> {
        self.pending
            .iter()
            .map(|(id, p)| PendingCount {
                id,
                recut: if p.target.is_some() {
                    p.recut_streak
                } else {
                    0
                },
                target: p.target.as_ref().map(|t| t.polyline.as_slice()),
                removal: p.dissolve_streak,
                needed: self.params.k,
            })
            .collect()
    }
}

/// What the debounce of one visible id has counted, read by
/// [`HysteresisState::pending_changes`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PendingCount<'a> {
    /// The visible id.
    pub id: &'a str,
    /// Steps that proposed a re-cut onto `target` since the last decisive
    /// continuation, zero when no re-cut is proposed.
    pub recut: u8,
    /// The line a re-cut would take once it reaches `needed`.
    pub target: Option<&'a [GpsPoint]>,
    /// Steps that proposed removing the id since the last decisive
    /// continuation.
    pub removal: u8,
    /// The count at which either change applies.
    pub needed: u8,
}

#[cfg(test)]
mod tests {
    use super::*;

    // A straight north-heading line of `n` points spaced ~11 m, starting at
    // `(lat0, lng0)`. Distinct, well-separated grounds come from distinct lng.
    fn line(lat0: f64, lng0: f64, n: usize) -> Vec<GpsPoint> {
        (0..n)
            .map(|i| GpsPoint::new(lat0 + i as f64 * 1.0e-4, lng0))
            .collect()
    }

    /// The plain double scan the grid-accelerated [`coverage`] must equal
    /// exactly: same haversine predicate, no pruning.
    fn coverage_naive(samples: &[GpsPoint], line: &[GpsPoint], tol_m: f64) -> f64 {
        if samples.is_empty() && line.is_empty() {
            return 1.0;
        }
        if samples.is_empty() || line.is_empty() {
            return 0.0;
        }
        let samples = resample_by_arc(samples, COVERAGE_STEP_M);
        let line = &resample_by_arc(line, COVERAGE_STEP_M);
        let covered = samples
            .iter()
            .filter(|s| line.iter().any(|p| haversine_distance(s, p) <= tol_m))
            .count();
        covered as f64 / samples.len() as f64
    }

    #[test]
    fn grid_coverage_equals_the_plain_scan() {
        // Deterministic scatter of shapes around the tolerance boundary:
        // wobbled parallels at offsets straddling GROUND_TOL_M, a crossing,
        // and a far line. Every pair and direction must agree exactly with
        // the unpruned scan.
        let base = line(46.0, 7.0, 400);
        let mut shapes: Vec<Vec<GpsPoint>> = vec![base.clone()];
        for (k, off_m) in [8.0, 45.0, 49.9, 50.1, 62.0, 300.0].iter().enumerate() {
            let wob: Vec<GpsPoint> = base
                .iter()
                .enumerate()
                .map(|(i, p)| {
                    let wobble = ((i as f64 * 0.7) + k as f64).sin() * 6.0;
                    GpsPoint::new(p.latitude, p.longitude + (off_m + wobble) / 77_000.0)
                })
                .collect();
            shapes.push(wob);
        }
        shapes.push(line(46.017, 6.999, 120));
        for a in &shapes {
            for b in &shapes {
                for tol in [25.0, GROUND_TOL_M, 80.0] {
                    assert_eq!(
                        coverage(a, b, tol),
                        coverage_naive(a, b, tol),
                        "grid and plain coverage diverged at tol {tol}"
                    );
                }
            }
        }
        assert_eq!(coverage(&[], &[], 50.0), coverage_naive(&[], &[], 50.0));
        assert_eq!(coverage(&base, &[], 50.0), coverage_naive(&base, &[], 50.0));
    }

    fn cand(polyline: Vec<GpsPoint>, visit_count: u32) -> CandidateSection {
        CandidateSection {
            polyline,
            visit_count,
        }
    }

    fn prior(id: &str, polyline: Vec<GpsPoint>, first_seen: u64, visit_count: u32) -> PriorSection {
        PriorSection {
            id: id.to_string(),
            polyline,
            first_seen,
            visit_count,
        }
    }

    // -- plan_identity ------------------------------------------------------

    #[test]
    fn a_prior_that_lost_its_candidate_takes_the_agreeing_one_left_over() {
        let ground = line(46.0, 7.0, 100);
        let priors = vec![
            prior("s_1", ground.clone(), 1, 9),
            prior("s_2", ground.clone(), 2, 9),
        ];
        let next = vec![cand(ground.clone(), 24), cand(ground, 18)];
        let plan = plan_identity(&priors, &next);
        assert!(
            plan.decisions
                .iter()
                .all(|d| !matches!(d, Decision::Mint { .. })),
            "a candidate over ground a prior still holds minted a twin: {:?}",
            plan.decisions
        );
        let mut carried: Vec<&str> = plan
            .decisions
            .iter()
            .filter_map(|d| d.carried_id())
            .collect();
        carried.sort();
        assert_eq!(carried, vec!["s_1", "s_2"]);
        assert!(plan.retired.is_empty());
    }

    #[test]
    fn carry_on_a_stable_catalogue() {
        let p = line(46.0, 7.0, 100);
        let prior = vec![prior("s_1", p.clone(), 1, 5)];
        let next = vec![cand(p, 6)];
        let plan = plan_identity(&prior, &next);
        assert_eq!(plan.decisions, vec![Decision::Carry { id: "s_1".into() }]);
        assert!(plan.retired.is_empty());
    }

    #[test]
    fn mint_on_new_ground() {
        // A prior far to the west; a candidate far to the east. No shared ground.
        let prior = vec![prior("s_1", line(46.0, 7.0, 100), 1, 5)];
        let next = vec![cand(line(46.0, 9.0, 100), 3)];
        let plan = plan_identity(&prior, &next);
        // Disjoint ground: a plain mint with no split parent.
        assert_eq!(plan.decisions, vec![Decision::Mint { split_from: None }]);
        assert_eq!(
            plan.retired,
            vec![Retirement {
                id: "s_1".into(),
                reason: RetireReason::Dissolved,
            }]
        );
    }

    #[test]
    fn split_inheritance_picks_the_larger_overlap() {
        // Prior P covers a 100-point line. C1 is its first 70%, C2 its first 40%.
        // Both are covered by P (they share ground), but C1 overlaps P more, so
        // C1 inherits and C2 mints.
        let p = line(46.0, 7.0, 100);
        let c1 = line(46.0, 7.0, 70);
        let c2 = line(46.0, 7.0, 40);
        let prior = vec![prior("s_1", p, 1, 9)];
        let next = vec![cand(c1, 4), cand(c2, 4)];
        let plan = plan_identity(&prior, &next);
        // C2 shares s_1's corridor but lost the carry to C1, so it mints with
        // s_1 recorded as its split parent.
        assert_eq!(
            plan.decisions,
            vec![
                Decision::SplitInherit { id: "s_1".into() },
                Decision::Mint {
                    split_from: Some("s_1".into())
                }
            ]
        );
        assert!(plan.retired.is_empty());
    }

    // A north-heading line through the given metre marks along its length.
    fn line_at_metres(lat0: f64, lng0: f64, marks: impl Iterator<Item = f64>) -> Vec<GpsPoint> {
        marks
            .map(|m| GpsPoint::new(lat0 + m / 111_132.0, lng0))
            .collect()
    }

    fn stepped(from: f64, to: f64, step: f64) -> impl Iterator<Item = f64> {
        let n = ((to - from) / step).round() as usize;
        (0..=n).map(move |i| from + i as f64 * step)
    }

    #[test]
    fn split_inheritance_follows_metres_of_ground_not_vertex_count() {
        // The prior is 20 m between vertices over its first 2.4 km and 6 m
        // over its last 0.6 km. Its 1.4 km middle holds more of the ground
        // than its 0.55 km tail, but the tail holds more of the vertices.
        let prior_line = line_at_metres(
            46.0,
            7.0,
            stepped(0.0, 2400.0, 20.0).chain(stepped(2406.0, 3000.0, 6.0)),
        );
        let middle = line_at_metres(46.0, 7.0, stepped(800.0, 2200.0, 10.0));
        let tail = line_at_metres(46.0, 7.0, stepped(2450.0, 3000.0, 10.0));
        let prior = vec![prior("s_1", prior_line, 1, 9)];
        let next = vec![cand(tail, 4), cand(middle, 4)];
        let plan = plan_identity(&prior, &next);
        assert_eq!(
            plan.decisions,
            vec![
                Decision::Mint {
                    split_from: Some("s_1".into())
                },
                Decision::SplitInherit { id: "s_1".into() },
            ]
        );
    }

    #[test]
    fn split_inheritance_on_uniform_sampling_still_follows_the_longer_piece() {
        let prior_line = line_at_metres(46.0, 7.0, stepped(0.0, 3000.0, 10.0));
        let middle = line_at_metres(46.0, 7.0, stepped(800.0, 2200.0, 10.0));
        let tail = line_at_metres(46.0, 7.0, stepped(2450.0, 3000.0, 10.0));
        let prior = vec![prior("s_1", prior_line, 1, 9)];
        let next = vec![cand(tail, 4), cand(middle, 4)];
        let plan = plan_identity(&prior, &next);
        assert_eq!(
            plan.decisions[1],
            Decision::SplitInherit { id: "s_1".into() }
        );
    }

    #[test]
    fn coverage_counts_ground_not_vertices() {
        let uneven = line_at_metres(
            46.0,
            7.0,
            stepped(0.0, 2400.0, 20.0).chain(stepped(2406.0, 3000.0, 6.0)),
        );
        let even = line_at_metres(46.0, 7.0, stepped(0.0, 3000.0, 10.0));
        let first_half = line_at_metres(46.0, 7.0, stepped(0.0, 1500.0, 10.0));
        let a = coverage(&uneven, &first_half, GROUND_TOL_M);
        let b = coverage(&even, &first_half, GROUND_TOL_M);
        assert!((a - b).abs() < 0.01, "uneven {a} vs even {b}");
    }

    #[test]
    fn split_tie_break_is_total_and_order_free() {
        // Left half and right half of P: equal mutual overlap, equal metres,
        // equal visits. The only separator is the SW corner (smaller longitude),
        // so the western piece must inherit regardless of input order.
        let p = line(46.0, 7.0, 100);
        // The halves share the middle vertex, so they are mirror images and
        // cover equal lengths of the prior.
        let west: Vec<GpsPoint> = p[..=50].to_vec();
        let east: Vec<GpsPoint> = p[50..].to_vec();
        let prior = vec![prior("s_1", p, 1, 9)];

        let forward = plan_identity(&prior, &[cand(west.clone(), 4), cand(east.clone(), 4)]);
        // west is index 0.
        assert_eq!(
            forward.decisions[0],
            Decision::SplitInherit { id: "s_1".into() }
        );
        assert_eq!(
            forward.decisions[1],
            Decision::Mint {
                split_from: Some("s_1".into())
            }
        );

        let reversed = plan_identity(&prior, &[cand(east, 4), cand(west, 4)]);
        // west is now index 1, and must still be the one that inherits.
        assert_eq!(
            reversed.decisions[1],
            Decision::SplitInherit { id: "s_1".into() }
        );
        assert_eq!(
            reversed.decisions[0],
            Decision::Mint {
                split_from: Some("s_1".into())
            }
        );
    }

    #[test]
    fn plan_is_deterministic_byte_for_byte() {
        let p = line(46.0, 7.0, 100);
        let prior = vec![
            prior("s_1", p[..50].to_vec(), 1, 3),
            prior("s_2", p[40..].to_vec(), 2, 3),
        ];
        let next = vec![cand(p.clone(), 6), cand(line(46.0, 9.0, 60), 2)];
        assert_eq!(plan_identity(&prior, &next), plan_identity(&prior, &next));
    }

    #[test]
    fn merge_inheritance_goes_to_the_senior() {
        // A (first_seen 1) and B (first_seen 2) each cover half of Z. Z inherits
        // the senior A; B retires MergedInto A.
        let z = line(46.0, 7.0, 100);
        let a = z[..50].to_vec();
        let b = z[50..].to_vec();
        let prior = vec![prior("s_A", a, 1, 5), prior("s_B", b, 2, 5)];
        let next = vec![cand(z, 10)];
        let plan = plan_identity(&prior, &next);
        assert_eq!(
            plan.decisions,
            vec![Decision::MergeInherit { id: "s_A".into() }]
        );
        assert_eq!(
            plan.retired,
            vec![Retirement {
                id: "s_B".into(),
                reason: RetireReason::MergedInto { id: "s_A".into() },
            }]
        );
    }

    #[test]
    fn self_pairing_is_the_identity_map() {
        // A short senior prior sits inside the long junior's corridor, both
        // ridden and both in the catalogue. Pairing the catalogue against
        // itself must carry every id and retire nothing: containment plus
        // seniority alone let the short prior out-nominate the long
        // candidate's own exact match, minting a duplicate on every
        // converged detect.
        let long = line(46.0, 7.0, 100);
        let short: Vec<GpsPoint> = long[20..40].to_vec();
        let away = line(46.0, 9.0, 60);
        let priors = vec![
            prior("s_short", short.clone(), 1, 5),
            prior("s_long", long.clone(), 2, 9),
            prior("s_away", away.clone(), 3, 2),
        ];
        let next = vec![cand(short, 5), cand(long, 9), cand(away, 2)];
        let plan = plan_identity(&priors, &next);
        for (j, id) in ["s_short", "s_long", "s_away"].iter().enumerate() {
            assert_eq!(
                plan.decisions[j].carried_id(),
                Some(*id),
                "candidate {j} must carry its own id"
            );
        }
        assert!(plan.retired.is_empty(), "a fixed point retires nothing");
    }

    #[test]
    fn self_pairing_holds_when_two_lines_cover_each_other() {
        // A short senior line and a longer junior one that runs the short
        // ground out and comes back 23 m beside it: at the ground tolerance
        // each covers the other whole, so both pairs tie on mutual overlap.
        // Seniority alone handed both candidates to the short prior, the
        // long candidate carried its id and the short one minted, on every
        // detect over an unchanged catalogue.
        let short = line(46.0, 7.0, 20);
        let mut long = short.clone();
        long.extend(
            short
                .iter()
                .rev()
                .map(|p| GpsPoint::new(p.latitude, p.longitude + 3.0e-4)),
        );
        assert_eq!(mutual_overlap(&short, &long), 1.0, "the two lines must tie");
        let priors = vec![
            prior("s_short", short.clone(), 1, 9),
            prior("s_long", long.clone(), 2, 5),
        ];
        for next in [
            vec![cand(short.clone(), 9), cand(long.clone(), 5)],
            vec![cand(long.clone(), 5), cand(short.clone(), 9)],
        ] {
            let plan = plan_identity(&priors, &next);
            for (j, c) in next.iter().enumerate() {
                let own = if c.polyline == short {
                    "s_short"
                } else {
                    "s_long"
                };
                assert_eq!(
                    plan.decisions[j].carried_id(),
                    Some(own),
                    "candidate {j} must carry its own id"
                );
            }
            assert!(plan.retired.is_empty(), "a fixed point retires nothing");
        }

        let mut state = HysteresisState::new(HysteresisParams::default());
        let batch = vec![cand(short, 9), cand(long, 5)];
        state.step(&batch);
        for k in 1..4 {
            let out = state.step(&batch);
            assert_eq!(
                (out.visible_count, out.minted),
                (2, 0),
                "step {k} over the unchanged catalogue"
            );
        }
    }

    #[test]
    fn merge_seniority_ignores_input_order() {
        // Same as above but the junior B is listed first; the senior A still wins.
        let z = line(46.0, 7.0, 100);
        let a = z[..50].to_vec();
        let b = z[50..].to_vec();
        let prior = vec![prior("s_B", b, 2, 5), prior("s_A", a, 1, 5)];
        let next = vec![cand(z, 10)];
        let plan = plan_identity(&prior, &next);
        assert_eq!(
            plan.decisions,
            vec![Decision::MergeInherit { id: "s_A".into() }]
        );
    }

    #[test]
    fn merge_floor_lets_the_dominant_junior_win_over_a_marginal_senior() {
        // A (senior) is a short section marginally inside the long candidate Z;
        // B (junior) dominantly covers Z without agreeing on its extent, so
        // neither prior reaches the 1:1 agreement tier. With BOTH guards off
        // seniority wins, so A captures Z. Above A's marginal overlap the
        // dominant junior B wins instead, and A folds into B. Both arms name
        // the size ratio explicitly, so this isolates the floor from the ratio
        // that now ships on.
        let long = line(46.0, 7.0, 120);
        let short = long[..20].to_vec();
        let most = long[..90].to_vec();
        let prior = vec![prior("s_A", short, 1, 3), prior("s_B", most, 2, 9)];
        let next = vec![cand(long, 12)];

        let default_plan = plan_identity_tuned(
            &prior,
            &next,
            &IdentityParams {
                merge_size_ratio: 0.0,
                ..IdentityParams::default()
            },
        );
        assert_eq!(
            default_plan.decisions,
            vec![Decision::MergeInherit { id: "s_A".into() }],
            "both guards off: the marginal senior captures the corridor"
        );

        let floored = plan_identity_tuned(
            &prior,
            &next,
            &IdentityParams {
                merge_mutual_floor: 0.4,
                merge_size_ratio: 0.0,
            },
        );
        assert_eq!(
            floored.decisions,
            vec![Decision::MergeInherit { id: "s_B".into() }],
            "with the floor alone: the dominant junior keeps the corridor"
        );
        assert_eq!(
            floored.retired,
            vec![Retirement {
                id: "s_A".into(),
                reason: RetireReason::MergedInto { id: "s_B".into() },
            }]
        );
    }

    #[test]
    fn merge_size_ratio_lets_the_dominant_junior_win_over_a_marginal_senior() {
        // A (senior) is ~210 m marginally inside the ~1316 m
        // candidate Z; B (junior) carries ~984 m of it. Neither reaches the
        // agreement tier, both are contained, so with the ratio off A captures
        // Z on age alone and the section that described that ground dies.
        // Under the ratio A loses the containment tier and B keeps it.
        let long = line(46.0, 7.0, 120);
        let short = long[..20].to_vec();
        let most = long[..90].to_vec();
        let prior = vec![
            prior("s_A", short.clone(), 1, 3),
            prior("s_B", most.clone(), 2, 9),
        ];
        let next = vec![cand(long.clone(), 12)];

        assert_eq!(
            plan_identity_tuned(
                &prior,
                &next,
                &IdentityParams {
                    merge_size_ratio: 0.0,
                    ..IdentityParams::default()
                }
            )
            .decisions,
            vec![Decision::MergeInherit { id: "s_A".into() }],
            "ratio off: the marginal senior captures the corridor"
        );

        let guarded = plan_identity_tuned(
            &prior,
            &next,
            &IdentityParams {
                merge_size_ratio: 0.4,
                ..IdentityParams::default()
            },
        );
        assert_eq!(
            guarded.decisions,
            vec![Decision::MergeInherit { id: "s_B".into() }],
            "with the ratio: the dominant junior keeps the corridor"
        );
        assert_eq!(
            guarded.retired,
            vec![Retirement {
                id: "s_A".into(),
                reason: RetireReason::MergedInto { id: "s_B".into() },
            }],
            "and the marginal senior retires INTO it, not dissolved"
        );

        // The floor is untouched by this: it still ships at 0.0 and the ratio
        // is a separate knob, so setting one must not imply the other.
        let floor_only = plan_identity_tuned(
            &prior,
            &next,
            &IdentityParams {
                merge_mutual_floor: 0.4,
                merge_size_ratio: 0.0,
            },
        );
        assert_eq!(
            floor_only.decisions, guarded.decisions,
            "the two knobs agree on this shape, by different mechanisms"
        );
    }

    #[test]
    fn merge_size_ratio_hands_a_two_dwarf_tie_to_the_longer_prior_not_the_older() {
        // Scenario: both contained priors are under the ratio, so both drop to
        // the bare same-corridor tier and the tie-break there used to be age
        // alone, handing the candidate back to the shortest prior. That is the
        // outcome the ratio exists to stop, so a tie of dwarfs ranks on metres
        // first.
        let make = prior;
        let long = line(46.0, 7.0, 120);
        let short = long[..30].to_vec();
        let mid = long[..52].to_vec();
        let prior = vec![make("s_A", short, 1, 3), make("s_B", mid, 2, 9)];
        let next = vec![cand(long.clone(), 12)];

        // 0.3 dwarfs only A, so containment already settles it. The guard must
        // not have moved this case.
        assert_eq!(
            plan_identity_tuned(
                &prior,
                &next,
                &IdentityParams {
                    merge_size_ratio: 0.3,
                    ..IdentityParams::default()
                },
            )
            .decisions,
            vec![Decision::MergeInherit { id: "s_B".into() }],
            "one dwarf: the undwarfed prior keeps the containment tier"
        );

        // 0.5 dwarfs both. Age alone would give the candidate back to the
        // 30-point senior over the 52-point junior.
        let both = plan_identity_tuned(
            &prior,
            &next,
            &IdentityParams {
                merge_size_ratio: 0.5,
                ..IdentityParams::default()
            },
        );
        assert_eq!(
            both.decisions,
            vec![Decision::MergeInherit { id: "s_B".into() }],
            "both dwarfed: the longer prior takes the candidate, not the older"
        );
        assert_eq!(
            both.retired,
            vec![Retirement {
                id: "s_A".into(),
                reason: RetireReason::MergedInto { id: "s_B".into() },
            }],
            "and the shorter senior retires INTO it"
        );

        // A ratio of 1.0 dwarfs everything short of the whole candidate, so
        // the guard must not invert past its own extreme.
        assert_eq!(
            plan_identity_tuned(
                &prior,
                &next,
                &IdentityParams {
                    merge_size_ratio: 1.0,
                    ..IdentityParams::default()
                },
            )
            .decisions,
            vec![Decision::MergeInherit { id: "s_B".into() }],
            "every prior dwarfed: still the longer one"
        );

        // Equal metres leaves nothing for the metres term to say, so seniority
        // decides, which is the rule the tie-break falls back to.
        let twin_a = long[..30].to_vec();
        let twin_b = long[90..].to_vec();
        let twins = vec![make("s_C", twin_a, 1, 3), make("s_D", twin_b, 2, 9)];
        assert_eq!(
            plan_identity_tuned(
                &twins,
                &next,
                &IdentityParams {
                    merge_size_ratio: 0.5,
                    ..IdentityParams::default()
                },
            )
            .decisions,
            vec![Decision::MergeInherit { id: "s_C".into() }],
            "dwarfs of equal metres still resolve by seniority"
        );

        // With the guard off nothing is dwarfed, so age alone decides.
        assert_eq!(
            plan_identity_tuned(
                &prior,
                &next,
                &IdentityParams {
                    merge_size_ratio: 0.0,
                    ..IdentityParams::default()
                },
            )
            .decisions,
            vec![Decision::MergeInherit { id: "s_A".into() }],
            "guard off: age first"
        );
    }

    #[test]
    fn merge_size_ratio_leaves_the_marginal_prior_competing_for_its_own_ground() {
        // The guard demotes a tier, it does not filter. So where the small
        // senior's own ground is still detected as a candidate of its own it
        // keeps it, which is what separates the ratio from the floor. Both
        // candidates are present here, so nothing may retire.
        let long = line(46.0, 7.0, 120);
        let short = long[..20].to_vec();
        let most = long[..90].to_vec();
        let prior = vec![prior("s_A", short.clone(), 1, 3), prior("s_B", most, 2, 9)];
        let next = vec![cand(short, 3), cand(long, 12)];

        let guarded = plan_identity_tuned(
            &prior,
            &next,
            &IdentityParams {
                merge_size_ratio: 0.4,
                ..IdentityParams::default()
            },
        );
        assert_eq!(
            guarded.decisions[0].carried_id(),
            Some("s_A"),
            "the demoted prior keeps its own ground: it agrees on that extent"
        );
        assert_eq!(
            guarded.decisions[1].carried_id(),
            Some("s_B"),
            "and the dominant junior takes the long corridor"
        );
        assert!(guarded.retired.is_empty(), "neither prior retires");
    }

    #[test]
    fn merge_size_ratio_preserves_a_genuine_half_and_half_merge() {
        // Both priors carry about half the corridor's metres, which clears a
        // 0.4 ratio, so both keep the containment tier and seniority decides.
        // This is `corridor_fusion_senior_survives_junior_merges` in miniature
        // and the shape the guard must not break.
        let z = line(46.0, 7.0, 100);
        let a = z[..50].to_vec();
        let b = z[50..].to_vec();
        let prior = vec![prior("s_A", a, 1, 5), prior("s_B", b, 2, 5)];
        let next = vec![cand(z, 10)];
        let guarded = plan_identity_tuned(
            &prior,
            &next,
            &IdentityParams {
                merge_size_ratio: 0.4,
                ..IdentityParams::default()
            },
        );
        assert_eq!(
            guarded.decisions,
            vec![Decision::MergeInherit { id: "s_A".into() }],
            "a genuine half-and-half merge still resolves by seniority"
        );
    }

    #[test]
    fn merge_size_ratio_at_the_shipped_value_is_the_untuned_plan() {
        // 0.3 is what ships, so naming it must be byte-identical to the untuned
        // plan, and turning the knob off must not be.
        let long = line(46.0, 7.0, 120);
        let short = long[..20].to_vec();
        let most = long[..90].to_vec();
        let prior = vec![prior("s_A", short, 1, 3), prior("s_B", most, 2, 9)];
        let next = vec![cand(long, 12)];
        assert_eq!(
            plan_identity_tuned(
                &prior,
                &next,
                &IdentityParams {
                    merge_size_ratio: 0.3,
                    ..IdentityParams::default()
                }
            ),
            plan_identity(&prior, &next)
        );
        assert_ne!(
            plan_identity_tuned(
                &prior,
                &next,
                &IdentityParams {
                    merge_size_ratio: 0.0,
                    ..IdentityParams::default()
                }
            ),
            plan_identity(&prior, &next),
            "and 0.0 is the off arm, not the default"
        );
    }

    #[test]
    fn the_shipped_ratio_denies_a_marginal_senior_the_corridor() {
        // A is ~210 m of a ~1316 m candidate and the senior; B carries ~984 m
        // of it. Neither agrees on the extent, so containment and age would
        // hand the corridor to A. The shipped ratio demotes A instead.
        let long = line(46.0, 7.0, 120);
        let short = long[..20].to_vec();
        let most = long[..90].to_vec();
        let prior = vec![prior("s_A", short, 1, 3), prior("s_B", most, 2, 9)];
        let next = vec![cand(long, 12)];

        let plan = plan_identity(&prior, &next);
        assert_eq!(
            plan.decisions,
            vec![Decision::MergeInherit { id: "s_B".into() }],
            "the dominant junior keeps the corridor at the shipped ratio"
        );
        assert_eq!(
            plan.retired,
            vec![Retirement {
                id: "s_A".into(),
                reason: RetireReason::MergedInto { id: "s_B".into() },
            }],
            "and the marginal senior retires INTO it, not dissolved"
        );
    }

    #[test]
    fn the_shipped_ratio_cuts_at_three_tenths_of_the_candidate() {
        // The boundary. `line` steps 1e-4 deg of latitude, ~11 m a point, so a
        // prefix of n points carries n - 1 of the candidate's 119 steps. 37
        // points is 0.302 of it and keeps the containment tier, 35 points is
        // 0.286 and loses it.
        let long = line(46.0, 7.0, 120);
        let above = long[..37].to_vec();
        let below = long[..35].to_vec();

        let senior_below = vec![
            prior("s_A", below.clone(), 1, 3),
            prior("s_B", above.clone(), 2, 3),
        ];
        assert_eq!(
            plan_identity(&senior_below, &[cand(long.clone(), 12)]).decisions,
            vec![Decision::MergeInherit { id: "s_B".into() }],
            "a senior under the ratio loses the corridor to the prior above it"
        );

        let senior_above = vec![prior("s_A", above, 1, 3), prior("s_B", below, 2, 3)];
        assert_eq!(
            plan_identity(&senior_above, &[cand(long, 12)]).decisions,
            vec![Decision::MergeInherit { id: "s_A".into() }],
            "a senior above the ratio still wins on age"
        );
    }

    #[test]
    fn merge_floor_preserves_a_genuine_half_and_half_merge() {
        // Both priors cover half of Z (mutual 0.5 each), so a 0.4 floor leaves
        // them both competing and seniority still decides.
        let z = line(46.0, 7.0, 100);
        let a = z[..50].to_vec();
        let b = z[50..].to_vec();
        let prior = vec![prior("s_A", a, 1, 5), prior("s_B", b, 2, 5)];
        let next = vec![cand(z, 10)];
        let floored = plan_identity_tuned(
            &prior,
            &next,
            &IdentityParams {
                merge_mutual_floor: 0.4,
                ..IdentityParams::default()
            },
        );
        assert_eq!(
            floored.decisions,
            vec![Decision::MergeInherit { id: "s_A".into() }]
        );
    }

    // -- hysteresis ---------------------------------------------------------

    #[test]
    fn hysteresis_carries_a_stable_catalogue() {
        let mut state = HysteresisState::default();
        let p = line(46.0, 7.0, 100);
        let out0 = state.step(&[cand(p.clone(), 5)]);
        assert_eq!(out0.minted, 1);
        let ids0 = state.visible_ids();
        let out1 = state.step(&[cand(p, 6)]);
        assert_eq!(out1.minted, 0);
        assert_eq!(out1.dissolved, 0);
        assert_eq!(
            state.visible_ids(),
            ids0,
            "a stable catalogue must keep its ids"
        );
    }

    #[test]
    fn hysteresis_mints_new_ground_immediately() {
        let mut state = HysteresisState::default();
        state.step(&[cand(line(46.0, 7.0, 100), 5)]);
        let out = state.step(&[cand(line(46.0, 7.0, 100), 5), cand(line(46.0, 9.0, 100), 3)]);
        assert_eq!(out.minted, 1, "genuinely new ground appears at once");
        assert_eq!(state.visible_len(), 2);
    }

    #[test]
    fn an_admit_holds_one_prior_without_planning_and_touches_nothing_else() {
        let mut state = HysteresisState::default();
        let held = line(46.0, 7.0, 100);
        let gone = line(46.0, 8.0, 100);
        state.step(&[cand(held.clone(), 5), cand(gone, 4)]);
        state.step(&[cand(held.clone(), 5)]);
        assert_eq!(state.pending_len(), 1, "one id is mid dissolve");
        let before = serde_json::to_value(&state).unwrap();

        let plans = identity_plans_run();
        let admitted = line(46.0, 9.0, 100);
        let id = state.admit(&cand(admitted.clone(), 3)).expect("a fresh id");

        assert_eq!(identity_plans_run(), plans, "an admit plans nothing");
        assert_eq!(state.ground_of(&id), Some(admitted.as_slice()));
        let mut after = serde_json::to_value(&state).unwrap();
        assert!(before["visible"].get(&id).is_none());
        after["visible"].as_object_mut().unwrap().remove(&id);
        for field in ["visible", "pending", "tombstones", "decisive", "params"] {
            assert_eq!(after[field], before[field], "{field} is unchanged");
        }

        // The next step carries the admitted ground under the admitted id.
        let out = state.step(&[cand(held, 5), cand(admitted, 3)]);
        assert_eq!(out.minted, 0);
        assert!(state.visible_ids().contains(&id));
    }

    #[test]
    fn an_admit_mints_past_every_id_already_held() {
        let mut state = HysteresisState::default();
        state.step(&[cand(line(46.0, 7.0, 100), 5)]);
        let first = state.visible_ids()[0].clone();
        let id = state.admit(&cand(line(46.0, 9.0, 100), 3)).unwrap();
        assert_ne!(id, first);
        let out = state.step(&[
            cand(line(46.0, 7.0, 100), 5),
            cand(line(46.0, 9.0, 100), 3),
            cand(line(46.0, 11.0, 100), 2),
        ]);
        assert_eq!(out.minted, 1);
        assert_eq!(state.visible_len(), 3, "a later mint takes neither id");
    }

    #[test]
    fn an_admit_refuses_an_id_it_already_holds() {
        let mut state = HysteresisState::default();
        state.step(&[cand(line(46.0, 7.0, 100), 5)]);
        // A state whose ordinal fell behind its ids, as only a damaged blob has.
        let mut blob = serde_json::to_value(&state).unwrap();
        blob["ordinal"] = 0.into();
        let mut state: HysteresisState = serde_json::from_value(blob).unwrap();
        let before = serde_json::to_value(&state).unwrap();

        assert_eq!(state.admit(&cand(line(46.0, 9.0, 100), 3)), None);
        assert_eq!(serde_json::to_value(&state).unwrap(), before);
    }

    #[test]
    fn params_from_an_older_blob_with_a_removed_field_decode() {
        let mut blob = serde_json::to_value(HysteresisParams::default()).unwrap();
        blob["dissolve_pressure_hi"] = 0.7.into();
        let params: HysteresisParams = serde_json::from_value(blob).unwrap();
        assert_eq!(params.k, DEFAULT_K);
        assert_eq!(params.recut_agreement, RECUT_AGREEMENT);
    }

    #[test]
    fn dissolve_requires_k_consecutive_detects() {
        let mut state = HysteresisState::default(); // k = 3
        let p = line(46.0, 7.0, 100);
        state.step(&[cand(p.clone(), 5)]);
        let id = state.visible_ids()[0].clone();

        // Two empty detects: the ground is decisively gone but the debounce
        // holds it visible.
        let s1 = state.step(&[]);
        assert_eq!(s1.dissolved, 0);
        assert!(state.visible_ids().contains(&id));
        let s2 = state.step(&[]);
        assert_eq!(s2.dissolved, 0);
        assert!(state.visible_ids().contains(&id));

        // The third sustained empty detect fires the dissolve.
        let s3 = state.step(&[]);
        assert_eq!(s3.dissolved, 1);
        assert_eq!(state.visible_len(), 0);
        assert!(
            state.is_tombstoned(&id),
            "a dissolved id is tombstoned, not forgotten"
        );
    }

    #[test]
    fn an_armed_step_dissolves_gone_ground_at_once() {
        let mut state = HysteresisState::default(); // k = 3
        let p = line(46.0, 7.0, 100);
        state.step(&[cand(p, 5)]);
        let id = state.visible_ids()[0].clone();

        state.arm_decisive();
        let out = state.step(&[]);
        assert_eq!(out.dissolved, 1, "an armed step needs no streak");
        assert_eq!(state.visible_len(), 0);
        assert!(state.is_tombstoned(&id));
    }

    #[test]
    fn an_armed_step_adopts_a_re_cut_at_once() {
        let mut state = HysteresisState::default();
        let held = line(46.0, 7.0, 100);
        state.step(&[cand(held, 5)]);
        let id = state.visible_ids()[0].clone();

        // Half the extent: a material re-cut, normally debounced.
        let recut = line(46.0, 7.0, 40);
        state.arm_decisive();
        let out = state.step(&[cand(recut.clone(), 6)]);
        assert_eq!(out.recut_applied, 1);
        assert_eq!(state.visible_ids(), vec![id.clone()], "the id carries");
        assert_eq!(state.ground_of(&id), Some(recut.as_slice()));
    }

    #[test]
    fn arming_lasts_one_step() {
        let mut state = HysteresisState::default();
        let a = line(46.0, 7.0, 100);
        let b = line(46.0, 9.0, 100);
        state.step(&[cand(a.clone(), 5), cand(b, 5)]);

        state.arm_decisive();
        let armed = state.step(&[cand(a.clone(), 5)]);
        assert_eq!(armed.dissolved, 1);
        assert!(!state.is_decisive(), "the arm is consumed by one step");

        // The surviving ground now goes: back to the full debounce.
        let after = state.step(&[]);
        assert_eq!(after.dissolved, 0, "k applies again on the next step");
        assert_eq!(state.visible_len(), 1);
    }

    #[test]
    fn flip_flop_damps_to_a_stable_view() {
        // A ground that dissolves and reforms every other detect must never
        // dissolve: each reappearance resets the debounce before it reaches k.
        let mut state = HysteresisState::default();
        let p = line(46.0, 7.0, 100);
        state.step(&[cand(p.clone(), 5)]);
        let id = state.visible_ids()[0].clone();
        for step in 0..12 {
            let batch = if step % 2 == 0 {
                vec![]
            } else {
                vec![cand(p.clone(), 5)]
            };
            let out = state.step(&batch);
            assert_eq!(
                out.dissolved, 0,
                "flip-flop must never dissolve (step {step})"
            );
            assert_eq!(
                state.visible_ids(),
                vec![id.clone()],
                "visible view must stay stable"
            );
        }
    }

    #[test]
    fn sustained_change_converges_and_reforms_under_the_old_id() {
        let mut state = HysteresisState::default();
        let p = line(46.0, 7.0, 100);
        state.step(&[cand(p.clone(), 5)]);
        let id = state.visible_ids()[0].clone();

        // Three sustained empty detects dissolve it.
        for _ in 0..3 {
            state.step(&[]);
        }
        assert_eq!(state.visible_len(), 0);
        assert!(state.is_tombstoned(&id));

        // The ground re-forms: it must come back under the SAME id, not a new one.
        let out = state.step(&[cand(p, 5)]);
        assert_eq!(out.restored, 1);
        assert_eq!(out.minted, 0);
        assert_eq!(state.visible_ids(), vec![id]);
    }

    const SHORT_HORIZON: u64 = 6;

    fn short_horizon_state() -> HysteresisState {
        HysteresisState::new(HysteresisParams {
            tombstone_horizon_steps: SHORT_HORIZON,
            ..HysteresisParams::default()
        })
    }

    /// A state holding one tombstoned ground, retired on the step just run,
    /// beside one live ground that keeps the steps coming. Returns the state,
    /// the tombstoned id, its ground and the live ground.
    fn one_tombstone(
        mut state: HysteresisState,
    ) -> (HysteresisState, String, Vec<GpsPoint>, Vec<GpsPoint>) {
        let gone = line(46.0, 7.0, 100);
        let live = line(46.0, 9.0, 100);
        let (_, r) = state.step_assign(&[cand(gone.clone(), 5), cand(live.clone(), 5)]);
        let id = r[0].id.clone();
        state.arm_decisive();
        let out = state.step(&[cand(live.clone(), 5)]);
        assert_eq!(
            out.dissolved, 1,
            "scenario fault: the ground did not retire"
        );
        assert!(state.is_tombstoned(&id));
        (state, id, gone, live)
    }

    /// Run `gap` steps without the ground, then one step where it re-forms.
    fn reform_after(
        state: &mut HysteresisState,
        gap: u64,
        gone: &[GpsPoint],
        live: &[GpsPoint],
    ) -> (StepOutcome, Vec<CandidateResolution>) {
        for _ in 0..gap {
            state.step(&[cand(live.to_vec(), 5)]);
        }
        state.step_assign(&[cand(gone.to_vec(), 5), cand(live.to_vec(), 5)])
    }

    #[test]
    fn a_tombstone_restores_through_its_horizon() {
        // Re-forming on the horizon-th step after retirement is the last
        // step that still finds the tombstone.
        for gap in [0, 1, SHORT_HORIZON - 1] {
            let (mut state, id, gone, live) = one_tombstone(short_horizon_state());
            let (out, r) = reform_after(&mut state, gap, &gone, &live);
            assert_eq!(out.restored, 1, "gap {gap}: the old id comes back");
            assert_eq!(out.minted, 0, "gap {gap}");
            assert_eq!(r[0].id, id, "gap {gap}");
            assert_eq!(r[0].fate, CandidateFate::Restored, "gap {gap}");
            assert!(state.tombstone_ids().is_empty(), "gap {gap}");
        }
    }

    #[test]
    fn a_tombstone_expires_once_its_horizon_has_passed() {
        for gap in [SHORT_HORIZON, SHORT_HORIZON + 1, 3 * SHORT_HORIZON] {
            let (mut state, id, gone, live) = one_tombstone(short_horizon_state());
            let (out, r) = reform_after(&mut state, gap, &gone, &live);
            assert_eq!(out.restored, 0, "gap {gap}: the old id is not restored");
            assert_eq!(out.minted, 1, "gap {gap}: the ground mints afresh");
            assert_ne!(r[0].id, id, "gap {gap}: an expired id is never re-minted");
            assert_eq!(r[0].fate, CandidateFate::Minted, "gap {gap}");
            assert!(
                state.tombstone_ids().is_empty(),
                "gap {gap}: nothing is retained"
            );
        }
    }

    #[test]
    fn an_expiry_drops_the_tombstone_on_its_own_step() {
        let (mut state, id, _gone, live) = one_tombstone(short_horizon_state());
        for step in 1..=SHORT_HORIZON {
            let out = state.step(&[cand(live.clone(), 5)]);
            assert_eq!(out.expired, 0, "step {step}");
            assert!(
                state.is_tombstoned(&id),
                "step {step}: still in the horizon"
            );
        }
        let out = state.step(&[cand(live.clone(), 5)]);
        assert_eq!(out.expired, 1);
        assert!(!state.is_tombstoned(&id));
        assert_eq!(state.tombstone_ids().len(), 0);
        let out = state.step(&[cand(live, 5)]);
        assert_eq!(out.expired, 0, "an expiry is counted once");
    }

    #[test]
    fn a_restore_starts_a_fresh_horizon_on_the_next_retirement() {
        let (mut state, id, gone, live) = one_tombstone(short_horizon_state());
        let (out, _) = reform_after(&mut state, SHORT_HORIZON - 1, &gone, &live);
        assert_eq!(out.restored, 1);
        state.arm_decisive();
        assert_eq!(state.step(&[cand(live.clone(), 5)]).dissolved, 1);
        assert!(state.is_tombstoned(&id));

        let (out, r) = reform_after(&mut state, SHORT_HORIZON - 1, &gone, &live);
        assert_eq!(out.restored, 1, "the second retirement has its own horizon");
        assert_eq!(r[0].id, id);
    }

    #[test]
    fn a_rerun_neither_ages_nor_drops_a_tombstone() {
        let (mut state, id, gone, live) = one_tombstone(short_horizon_state());
        let held = serde_json::to_value(&state).unwrap();
        for _ in 0..3 * SHORT_HORIZON {
            let (out, _) = state.rerun_assign_guarded(&[cand(live.clone(), 5)], &|_, _| false);
            assert_eq!(out.expired, 0);
        }
        assert_eq!(
            serde_json::to_value(&state).unwrap(),
            held,
            "a re-run of an unchanged batch leaves the state as it found it"
        );
        let (out, r) = reform_after(&mut state, SHORT_HORIZON - 1, &gone, &live);
        assert_eq!(out.restored, 1, "re-runs did not count against the horizon");
        assert_eq!(r[0].id, id);
    }

    #[test]
    fn a_tombstone_from_a_blob_without_its_stamp_keeps_a_full_horizon() {
        let (state, id, gone, live) = one_tombstone(short_horizon_state());
        // An older blob: no step clock, no retirement stamp on its tombstones.
        let mut blob = serde_json::to_value(&state).unwrap();
        blob.as_object_mut().unwrap().remove("steps");
        for (_, held) in blob["tombstones"].as_object_mut().unwrap() {
            held.as_object_mut().unwrap().remove("retired_at");
        }
        let old: HysteresisState = serde_json::from_value(blob).unwrap();
        assert!(old.is_tombstoned(&id));

        // The first step after the upgrade stamps it, so it lasts the
        // horizon from there, and the step after that drops it.
        let mut kept = old.clone();
        let (out, r) = reform_after(&mut kept, SHORT_HORIZON, &gone, &live);
        assert_eq!(
            out.restored, 1,
            "an unstamped tombstone keeps a full horizon"
        );
        assert_eq!(r[0].id, id);

        let mut expired = old;
        let (out, _) = reform_after(&mut expired, SHORT_HORIZON + 1, &gone, &live);
        assert_eq!(out.restored, 0, "and expires once the horizon has passed");
        assert!(expired.tombstone_ids().is_empty());
    }

    #[test]
    fn params_from_a_blob_without_a_horizon_take_the_default() {
        let state = HysteresisState::default();
        let mut blob = serde_json::to_value(&state).unwrap();
        blob["params"]
            .as_object_mut()
            .unwrap()
            .remove("tombstone_horizon_steps");
        let old: HysteresisState = serde_json::from_value(blob).unwrap();
        assert_eq!(
            old.params.tombstone_horizon_steps,
            HysteresisParams::default().tombstone_horizon_steps
        );
        assert!(old.params.tombstone_horizon_steps > 0);
    }

    /// Dissolve every visible section at once, leaving its ground tombstoned.
    fn tombstone_all(state: &mut HysteresisState) {
        state.arm_decisive();
        state.step(&[]);
        assert_eq!(state.visible_len(), 0);
    }

    #[test]
    fn a_mint_scores_only_the_tombstones_near_its_ground() {
        let mut state = HysteresisState::default();
        let near = line(46.0, 6.0, 100);
        // Fifty graves about 5 km apart in longitude, none within reach.
        let mut batch: Vec<CandidateSection> = (1..=50)
            .map(|i| cand(line(46.0, 6.0 + i as f64 * 0.07, 100), 3))
            .collect();
        batch.push(cand(near.clone(), 5));
        state.step(&batch);
        let near_id = state
            .visible_grounds()
            .into_iter()
            .find(|(_, g)| *g == near)
            .map(|(id, _)| id)
            .unwrap();
        tombstone_all(&mut state);
        assert_eq!(state.tombstone_ids().len(), 51);

        let before = tombstone_overlaps_scored();
        let out = state.step(&[cand(near, 5)]);
        assert_eq!(out.restored, 1);
        assert_eq!(state.visible_ids(), vec![near_id]);
        assert_eq!(
            tombstone_overlaps_scored() - before,
            1,
            "only the grave whose padded box meets the candidate is scored"
        );
    }

    #[test]
    fn a_mint_near_two_graves_restores_the_higher_overlap() {
        let mut state = HysteresisState::default();
        let ground = line(46.0, 6.0, 100);
        let weaker = line(46.0, 6.0, 80);
        let stronger = line(46.0, 6.0, 95);
        // The weaker grave mints first, so it holds the lower id and wins any
        // tie; only a strictly higher overlap moves the restore to the other.
        state.step(&[cand(weaker.clone(), 3), cand(stronger.clone(), 3)]);
        let id_of = |state: &HysteresisState, g: &Vec<GpsPoint>| {
            state
                .visible_grounds()
                .into_iter()
                .find(|(_, held)| held == g)
                .map(|(id, _)| id)
                .unwrap()
        };
        let weaker_id = id_of(&state, &weaker);
        let stronger_id = id_of(&state, &stronger);
        tombstone_all(&mut state);
        assert!(stronger_id > weaker_id);
        assert_eq!(state.tombstone_ids(), vec![weaker_id, stronger_id.clone()]);

        let before = tombstone_overlaps_scored();
        let out = state.step(&[cand(ground, 5)]);
        assert_eq!(out.restored, 1);
        assert_eq!(state.visible_ids(), vec![stronger_id]);
        assert_eq!(tombstone_overlaps_scored() - before, 2);
    }

    #[test]
    fn a_single_add_never_removes_a_visible_section() {
        // The headline stability property: one added activity (one new corridor
        // plus a churny dissolve of an existing one) cannot drop a visible id.
        let mut state = HysteresisState::default();
        let a = line(46.0, 7.0, 100);
        let b = line(46.0, 9.0, 100);
        state.step(&[cand(a.clone(), 5), cand(b.clone(), 5)]);
        let before = state.visible_ids();
        // Batch now drops `a` and adds a third corridor `c`: a single churny step.
        let c = line(46.0, 11.0, 100);
        let out = state.step(&[cand(b, 6), cand(c, 3)]);
        assert_eq!(out.dissolved, 0, "no dissolve may fire on a single step");
        for id in &before {
            assert!(
                state.visible_ids().contains(id),
                "id {id} must survive a single add"
            );
        }
    }

    /// An extent inside the agreement tolerance is not a free update when
    /// the batch counts fewer passes over it: the tolerance lets a 225 m
    /// line grow 100 m at 0.85 overlap, and a line most of the old traffic
    /// does not fully cover sheds that traffic. That is history leaving
    /// the visible view on one add, which is exactly what the debounce
    /// exists to stop. The change is held as a re-cut, fires after k, and
    /// the count then follows the geometry so a settled line never re-fires.
    #[test]
    fn an_agreeing_extent_that_loses_visits_is_a_re_cut() {
        let p = line(46.0, 7.0, 100);
        let mut state = HysteresisState::default();
        let (_, r) = state.step_assign(&[cand(p.clone(), 20)]);
        let id = r[0].id.clone();

        let longer = line(46.0, 7.0, 108);
        assert!(mutual_overlap(&p, &longer) >= RECUT_AGREEMENT);
        for _ in 0..(DEFAULT_K - 1) {
            let (out, r) = state.step_assign(&[cand(longer.clone(), 15)]);
            assert_eq!(r[0].fate, CandidateFate::CarriedFrozen);
            assert_eq!(out.recut_applied, 0);
            assert_eq!(state.ground_of(&id), Some(p.as_slice()));
            assert_eq!(state.visible[&id].visit_count, 20);
        }
        let (out, r) = state.step_assign(&[cand(longer.clone(), 15)]);
        assert_eq!(r[0].fate, CandidateFate::CarriedAdopted);
        assert_eq!(out.recut_applied, 1);
        assert_eq!(state.ground_of(&id), Some(longer.as_slice()));
        assert_eq!(
            state.visible[&id].visit_count, 15,
            "a fired re-cut takes the new line's count, or the next step re-fires"
        );

        // Settled: the same line at the same count is an agreement again.
        let (out, r) = state.step_assign(&[cand(longer.clone(), 15)]);
        assert_eq!(r[0].fate, CandidateFate::CarriedAdopted);
        assert_eq!(out.recut_applied, 0);
        assert!(state.pending_ids().is_empty());
    }

    /// Scenario: a held line is mid re-cut toward a longer target, and the
    /// batch then draws a third line that shares ground with that target but
    /// none with the held line.
    /// Expected behaviour: the streak toward the old target does not carry
    /// onto the new line, so one detect cannot move the id onto ground it
    /// never held; the new line fires once the batch sustains it for `k`.
    #[test]
    fn a_re_cut_that_changes_its_target_starts_its_streak_again() {
        let held = line(46.0, 7.0, 100);
        let target = line(46.0, 7.0, 200);
        let moved = line(46.011, 7.0, 89);
        assert!(shares_ground(&held, &target));
        assert!(shares_ground(&target, &moved));
        assert!(!shares_ground(&held, &moved));
        assert!(mutual_overlap(&target, &moved) < RECUT_AGREEMENT);

        let mut state = HysteresisState::default();
        let (_, r) = state.step_assign(&[cand(held.clone(), 10)]);
        let id = r[0].id.clone();
        for _ in 0..(DEFAULT_K - 1) {
            let (out, r) = state.step_assign(&[cand(target.clone(), 10)]);
            assert_eq!(r[0].fate, CandidateFate::CarriedFrozen);
            assert_eq!(out.recut_applied, 0);
        }

        for _ in 0..(DEFAULT_K - 1) {
            let (out, r) = state.step_assign(&[cand(moved.clone(), 10)]);
            assert_eq!(r[0].id, id, "the id rides the re-cut chain");
            assert_eq!(r[0].fate, CandidateFate::CarriedFrozen);
            assert_eq!(out.recut_applied, 0, "a new target restarts the streak");
            assert_eq!(state.ground_of(&id), Some(held.as_slice()));
        }
        let (out, r) = state.step_assign(&[cand(moved.clone(), 10)]);
        assert_eq!(r[0].id, id);
        assert_eq!(r[0].fate, CandidateFate::CarriedAdopted);
        assert_eq!(out.recut_ids, vec![id.clone()]);
        assert_eq!(state.ground_of(&id), Some(moved.as_slice()));
    }

    /// A target that moves within the agreement tolerance is the same re-cut,
    /// so the streak runs on and the line it fires onto is the latest one.
    #[test]
    fn a_re_cut_whose_target_jitters_within_agreement_keeps_its_streak() {
        let held = line(46.0, 7.0, 100);
        let target = line(46.0, 7.0, 200);
        let jittered = line(46.0, 7.0, 204);
        assert!(mutual_overlap(&target, &jittered) >= RECUT_AGREEMENT);

        let mut state = HysteresisState::default();
        let (_, r) = state.step_assign(&[cand(held, 10)]);
        let id = r[0].id.clone();
        for _ in 0..(DEFAULT_K - 1) {
            let (out, _) = state.step_assign(&[cand(target.clone(), 10)]);
            assert_eq!(out.recut_applied, 0);
        }
        let (out, _) = state.step_assign(&[cand(jittered.clone(), 10)]);
        assert_eq!(out.recut_ids, vec![id.clone()]);
        assert_eq!(state.ground_of(&id), Some(jittered.as_slice()));
    }

    /// A target that changes its cut but still shares ground with the held
    /// line is still a re-cut of it, so the streak runs on and a batch that
    /// keeps re-drawing the same ground converges.
    #[test]
    fn a_re_cut_whose_target_changes_over_the_held_ground_keeps_its_streak() {
        let held = line(46.0, 7.0, 100);
        let longer = line(46.0, 7.0, 200);
        let shorter = line(46.0, 7.0, 40);
        assert!(mutual_overlap(&longer, &shorter) < RECUT_AGREEMENT);
        assert!(shares_ground(&held, &shorter));

        let mut state = HysteresisState::default();
        let (_, r) = state.step_assign(&[cand(held, 10)]);
        let id = r[0].id.clone();
        for _ in 0..(DEFAULT_K - 1) {
            let (out, _) = state.step_assign(&[cand(longer.clone(), 10)]);
            assert_eq!(out.recut_applied, 0);
        }
        let (out, _) = state.step_assign(&[cand(shorter.clone(), 10)]);
        assert_eq!(out.recut_ids, vec![id.clone()]);
        assert_eq!(state.ground_of(&id), Some(shorter.as_slice()));
    }

    /// A step credited with several confirmations counts them all toward the
    /// change it proposes, so a re-cut credited `k` fires on that step and one
    /// credited `k - 1` fires on the next plain step. A dissolve counts the
    /// same way, and a credit of zero still counts the step itself.
    #[test]
    fn a_credited_step_counts_its_confirmations() {
        let none = |_: &str, _: usize| false;
        let p = line(46.0, 7.0, 100);
        let half: Vec<GpsPoint> = p[..50].to_vec();
        let elsewhere = line(46.1, 7.0, 100);

        let mut at_once = HysteresisState::default();
        let (_, r) = at_once.step_assign(&[cand(p.clone(), 20)]);
        let id = r[0].id.clone();
        let full = |_: &str, change: PendingChange<'_>| {
            assert!(matches!(change, PendingChange::Recut(0)));
            u32::from(DEFAULT_K)
        };
        let (out, _) = at_once.step_assign_credited(&[cand(half.clone(), 20)], &none, &full);
        assert_eq!(out.recut_ids, vec![id.clone()]);
        assert_eq!(at_once.ground_of(&id), Some(half.as_slice()));

        let mut short = HysteresisState::default();
        short.step_assign(&[cand(p.clone(), 20)]);
        let (out, _) = short.step_assign_credited(&[cand(half.clone(), 20)], &none, &|_, _| {
            u32::from(DEFAULT_K - 1)
        });
        assert_eq!(out.recut_applied, 0);
        assert_eq!(short.pending_ids(), vec![id.clone()]);
        let (out, _) = short.step_assign(&[cand(half.clone(), 20)]);
        assert_eq!(out.recut_ids, vec![id.clone()]);

        let mut gone = HysteresisState::default();
        gone.step_assign(&[cand(p.clone(), 20)]);
        let dissolve = |_: &str, change: PendingChange<'_>| {
            assert!(matches!(
                change,
                PendingChange::Retire {
                    reason: RetireReason::Dissolved,
                    survivor: None
                }
            ));
            0
        };
        for step in 1..DEFAULT_K {
            let (out, _) =
                gone.step_assign_credited(&[cand(elsewhere.clone(), 20)], &none, &dissolve);
            assert_eq!(out.dissolved, 0, "step {step} counts once");
        }
        let (out, _) = gone.step_assign_credited(&[cand(elsewhere.clone(), 20)], &none, &dissolve);
        assert_eq!(out.dissolved, 1);
        assert!(gone.is_tombstoned(&id));
    }

    /// The pure layer counts passes, the caller holds members. A caller that
    /// reports an agreeing adopt would drop a member gets the same debounce
    /// a visit loss gets: frozen, fired after k with a re-cut, never silent.
    #[test]
    fn a_guarded_agreement_is_a_re_cut_while_the_guard_holds() {
        let p = line(46.0, 7.0, 100);
        let mut state = HysteresisState::default();
        let (_, r) = state.step_assign(&[cand(p.clone(), 20)]);
        let id = r[0].id.clone();
        let moved: Vec<GpsPoint> = p[3..].to_vec();
        let loses = |_: &str, _: usize| true;
        for _ in 0..(DEFAULT_K - 1) {
            let (out, r) = state.step_assign_guarded(&[cand(moved.clone(), 25)], &loses);
            assert_eq!(r[0].fate, CandidateFate::CarriedFrozen);
            assert_eq!(out.recut_applied, 0);
            assert_eq!(state.ground_of(&id), Some(p.as_slice()));
        }
        let (out, r) = state.step_assign_guarded(&[cand(moved.clone(), 25)], &loses);
        assert_eq!(r[0].fate, CandidateFate::CarriedAdopted);
        assert_eq!(out.recut_applied, 1);
        assert_eq!(state.ground_of(&id), Some(moved.as_slice()));
        // The guard is asked about the held id and the candidate's index.
        let asked = std::cell::RefCell::new(Vec::new());
        let record = |id: &str, j: usize| {
            asked.borrow_mut().push((id.to_string(), j));
            false
        };
        let (out, r) = state.step_assign_guarded(&[cand(moved.clone(), 26)], &record);
        assert_eq!(r[0].fate, CandidateFate::CarriedAdopted);
        assert_eq!(out.recut_applied, 0);
        assert_eq!(asked.borrow().as_slice(), &[(id.clone(), 0)]);
    }

    /// A longer cut that leaves off more than the shed share of a held
    /// section's rides is separate ground. It mints its own id with the held
    /// section as parent, and the held section keeps its ground until the
    /// batch has stopped drawing it for `k` steps.
    #[test]
    fn a_longer_cut_that_sheds_past_the_share_splits_off() {
        let p = line(46.0, 7.0, 100);
        let grown = line(46.0, 7.0, 140);
        let mut state = HysteresisState::default();
        let (_, r) = state.step_assign(&[cand(p.clone(), 20)]);
        let id = r[0].id.clone();
        let sheds = |_: &str, _: usize| SPLIT_SHED_SHARE + 0.05;
        let none = |_: &str, _: usize| false;
        let once = |_: &str, _: PendingChange<'_>| 1;

        let (out, r) = state.step_assign_shedding(&[cand(grown.clone(), 12)], &none, &sheds, &once);
        assert_eq!(r[0].fate, CandidateFate::Minted);
        assert_eq!(r[0].split_from.as_deref(), Some(id.as_str()));
        assert_ne!(r[0].id, id);
        assert_eq!(out.recut_applied, 0);
        assert_eq!(state.ground_of(&id), Some(p.as_slice()));
        assert_eq!(state.visible_len(), 2);

        // The next step finds the split settled: the minted id carries the
        // cut and the held one is not re-captured by it.
        let minted = r[0].id.clone();
        for _ in 1..DEFAULT_K {
            let (out, r) =
                state.step_assign_shedding(&[cand(grown.clone(), 12)], &none, &sheds, &once);
            assert_eq!(r[0].id, minted);
            assert_eq!(r[0].fate, CandidateFate::CarriedAdopted);
            assert_eq!(out.minted, 0);
        }
        assert!(state.is_tombstoned(&id), "the held section dissolves");
        assert_eq!(state.visible_ids(), vec![minted]);
    }

    /// At or under the share a longer cut is the same section re-cut: the
    /// debounce holds it, as it always has.
    #[test]
    fn a_longer_cut_that_sheds_within_the_share_is_a_re_cut() {
        let p = line(46.0, 7.0, 100);
        let grown = line(46.0, 7.0, 140);
        let mut state = HysteresisState::default();
        let (_, r) = state.step_assign(&[cand(p.clone(), 20)]);
        let id = r[0].id.clone();
        let sheds = |_: &str, _: usize| SPLIT_SHED_SHARE;
        let lost = |_: &str, _: usize| true;
        let once = |_: &str, _: PendingChange<'_>| 1;
        let (_, r) = state.step_assign_shedding(&[cand(grown.clone(), 12)], &lost, &sheds, &once);
        assert_eq!(r[0].id, id);
        assert_eq!(r[0].fate, CandidateFate::CarriedFrozen);
        assert_eq!(state.visible_len(), 1);
    }

    /// Only a line that grows can split off. A shorter cut that sheds the
    /// same share stays a re-cut of the held section.
    #[test]
    fn a_shorter_cut_that_sheds_past_the_share_is_a_re_cut() {
        let p = line(46.0, 7.0, 100);
        let shorter = p[10..].to_vec();
        let mut state = HysteresisState::default();
        let (_, r) = state.step_assign(&[cand(p.clone(), 20)]);
        let id = r[0].id.clone();
        let sheds = |_: &str, _: usize| 0.9;
        let lost = |_: &str, _: usize| true;
        let once = |_: &str, _: PendingChange<'_>| 1;
        let (_, r) = state.step_assign_shedding(&[cand(shorter, 12)], &lost, &sheds, &once);
        assert_eq!(r[0].id, id);
        assert_eq!(r[0].fate, CandidateFate::CarriedFrozen);
    }

    /// The same extent with the same or more visits stays a free update,
    /// and one more visit on a slightly moved line never debounces.
    #[test]
    fn an_agreeing_extent_that_keeps_its_visits_adopts_at_once() {
        let p = line(46.0, 7.0, 100);
        // These cut 55 m off an end; the end bar is not under test here.
        let mut state = HysteresisState::new(HysteresisParams {
            recut_end_m: f64::INFINITY,
            ..HysteresisParams::default()
        });
        let (_, r) = state.step_assign(&[cand(p.clone(), 20)]);
        let id = r[0].id.clone();
        let (out, r) = state.step_assign(&[cand(p[..95].to_vec(), 20)]);
        assert_eq!(r[0].fate, CandidateFate::CarriedAdopted);
        assert_eq!(out.recut_applied, 0);
        assert_eq!(state.ground_of(&id), Some(&p[..95]));
        let (_, r) = state.step_assign(&[cand(p[..97].to_vec(), 21)]);
        assert_eq!(r[0].fate, CandidateFate::CarriedAdopted);
        assert_eq!(state.visible[&id].visit_count, 21);
    }

    /// A removed activity lowers the batch count on an unchanged line.
    /// The caller reports the drop, so the next step reads as agreement
    /// rather than a re-cut the ledger would narrate for nothing.
    #[test]
    fn a_reported_visit_drop_is_not_a_re_cut() {
        let p = line(46.0, 7.0, 100);
        let mut state = HysteresisState::default();
        let (_, r) = state.step_assign(&[cand(p.clone(), 20)]);
        let id = r[0].id.clone();
        state.drop_visits(&id, 3);
        assert_eq!(state.visible[&id].visit_count, 17);
        let (out, r) = state.step_assign(&[cand(p.clone(), 17)]);
        assert_eq!(r[0].fate, CandidateFate::CarriedAdopted);
        assert_eq!(out.recut_applied, 0);
        assert!(state.pending_ids().is_empty());
        // Unknown ids and over-drops are harmless.
        state.drop_visits("nobody", 5);
        state.drop_visits(&id, 100);
        assert_eq!(state.visible[&id].visit_count, 0);
    }

    #[test]
    fn fates_mirror_ground_adoption() {
        let p = line(46.0, 7.0, 100);
        // These cut 55 m off an end; the end bar is not under test here.
        let mut state = HysteresisState::new(HysteresisParams {
            recut_end_m: f64::INFINITY,
            ..HysteresisParams::default()
        });
        let (_, r) = state.step_assign(&[cand(p.clone(), 5)]);
        assert_eq!(r[0].fate, CandidateFate::Minted);
        let id = r[0].id.clone();

        // Agreement carry: 95 of 100 points overlap, above RECUT_AGREEMENT,
        // so the held ground adopts at once.
        let agree: Vec<GpsPoint> = p[..95].to_vec();
        let (_, r) = state.step_assign(&[cand(agree.clone(), 6)]);
        assert_eq!(r[0].fate, CandidateFate::CarriedAdopted);
        assert_eq!(state.ground_of(&id), Some(agree.as_slice()));

        // Material re-cut: frozen on the prior ground until the k-th
        // consecutive detect, which fires and adopts.
        let recut: Vec<GpsPoint> = p[..50].to_vec();
        for _ in 0..(DEFAULT_K - 1) {
            let (_, r) = state.step_assign(&[cand(recut.clone(), 7)]);
            assert_eq!(r[0].fate, CandidateFate::CarriedFrozen);
            assert_eq!(state.ground_of(&id), Some(agree.as_slice()));
        }
        let (out, r) = state.step_assign(&[cand(recut.clone(), 8)]);
        assert_eq!(r[0].fate, CandidateFate::CarriedAdopted);
        assert_eq!(out.recut_applied, 1);
        assert_eq!(state.ground_of(&id), Some(recut.as_slice()));

        // Dissolve over k detects, then the ground re-emerges as itself.
        for _ in 0..DEFAULT_K {
            let (_, r) = state.step_assign(&[]);
            assert!(r.is_empty());
        }
        assert!(state.is_tombstoned(&id));
        let (_, r) = state.step_assign(&[cand(recut.clone(), 8)]);
        assert_eq!(r[0].fate, CandidateFate::Restored);
        assert_eq!(r[0].id, id);
        assert_eq!(state.ground_of(&id), Some(recut.as_slice()));
    }

    /// Scenario: a section's ground stops being ridden, but a spur sharing
    /// 70% of the dead footprint one-way flickers past every second detect.
    /// Expected behaviour: the dead section still retires. The held footprint
    /// captures the spur (edge on one-way coverage, seniority at merge floor
    /// 0.0), but a frozen carry preserves the dissolve streak, so the absence
    /// evidence keeps accumulating through the flicker and the tombstone
    /// fires; the mostly-foreign spur then fails the mutual restore test and
    /// mints its own id instead of resurrecting the dead one.
    #[test]
    fn flickering_marginal_capture_must_not_pin_a_dead_section() {
        let ground = line(46.0, 7.0, 100);
        let mut state = HysteresisState::default();
        let (_, r) = state.step_assign(&[cand(ground.clone(), 8)]);
        let id = r[0].id.clone();

        let mut spur: Vec<GpsPoint> = ground[..70].to_vec();
        spur.extend(line(46.007, 7.02, 60));
        for _ in 0..4 {
            state.step_assign(&[]);
            state.step_assign(&[cand(spur.clone(), 3)]);
        }
        assert!(
            !state.visible_ids().contains(&id),
            "a ground gone for 8 detects must retire; a flickering marginal \
             capture must not reset the dissolve debounce forever"
        );
    }

    /// Scenario: a senior trunk and a junior neighbour whose ground one-way
    /// overlaps the trunk's footprint by more than CARRY_COVERAGE; both are
    /// ridden stably.
    /// Expected behaviour: each keeps its own id and the catalogue holds
    /// exactly two sections. Today the neighbour's candidate nominates the
    /// SENIOR on the one-sided edge (cand_pick is seniority-only at floor
    /// 0.0), the mutual-best confirmation fails for the junior, and the
    /// junior starves: it retires while its candidate re-mints fresh ids.
    #[test]
    fn a_neighbours_candidate_is_not_captured_by_a_senior_one_way_overlap() {
        let trunk = line(46.0, 7.0, 100);
        let mut neighbour: Vec<GpsPoint> = trunk[..50].to_vec();
        neighbour.extend(line(46.005, 7.012, 30));

        let mut state = HysteresisState::default();
        let (_, r) = state.step_assign(&[cand(trunk.clone(), 9)]);
        let trunk_id = r[0].id.clone();
        let (_, r) = state.step_assign(&[cand(trunk.clone(), 9), cand(neighbour.clone(), 4)]);
        assert_eq!(r[1].fate, CandidateFate::Minted, "neighbour ground mints");
        let neighbour_id = r[1].id.clone();

        for step in 0..5 {
            state.step_assign(&[cand(trunk.clone(), 9), cand(neighbour.clone(), 5)]);
            let visible = state.visible_ids();
            assert!(
                visible.contains(&trunk_id) && visible.contains(&neighbour_id),
                "step {step}: both ids must survive stable riding, visible = {visible:?}"
            );
            assert_eq!(
                state.visible_len(),
                2,
                "step {step}: stable ground must not mint churn ids"
            );
        }
    }

    /// The marginal one-sided senior case, held over repeated detects.
    ///
    /// A short senior sits marginally inside a long candidate while a dominant
    /// junior covers most of it. At the default `merge_mutual_floor` of 0.0
    /// seniority alone decides the capture, which the merge-floor tests cover
    /// for a single plan. The open question was whether that capture then
    /// oscillates once the outcome is fed back as the next prior, churning the
    /// id and resetting the section's PR era. It does not: the fold reaches a
    /// fixed point and holds it.
    #[test]
    fn a_marginal_senior_capture_settles_instead_of_churning() {
        let long = line(46.0, 7.0, 120);
        let most = long[..90].to_vec();
        let short = long[..20].to_vec();

        let mut state = HysteresisState::default();
        // The short senior is established first, so it out-ranks the rest.
        state.step_assign(&[cand(short.clone(), 3)]);

        let batch = [
            cand(short.clone(), 3),
            cand(most.clone(), 9),
            cand(long.clone(), 12),
        ];
        let (_, first) = state.step_assign(&batch);
        let settled: Vec<String> = first.iter().map(|r| r.id.clone()).collect();

        for step in 0..8 {
            let (_, r) = state.step_assign(&batch);
            let ids: Vec<String> = r.iter().map(|x| x.id.clone()).collect();
            assert_eq!(
                ids, settled,
                "step {step}: every ground must keep the id it settled on"
            );
            assert_eq!(
                state.visible_len(),
                3,
                "step {step}: a settled catalogue mints nothing further"
            );
            assert!(
                r.iter().all(|x| x.fate != CandidateFate::Minted),
                "step {step}: no ground re-mints once it has an id"
            );
        }
    }
}
