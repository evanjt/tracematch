//! Route grouping algorithms.
//!
//! This module provides functionality to group similar routes together
//! using spatial indexing and Union-Find for efficient grouping.

use std::borrow::Borrow;
#[cfg(feature = "parallel")]
use std::cell::Cell;
use std::collections::{BTreeMap, HashMap, HashSet};
#[cfg(feature = "parallel")]
use std::sync::OnceLock;

use crate::geo_utils::{distance_to_segment, haversine_distance};
use crate::grouping_filter::{
    RouteEndpointCells, cell_size_for_endpoint_threshold, endpoint_grid_filtered_pairs,
};
use crate::matching::{
    PreparedRoute, calculate_checkpoint_match, compare_prepared_routes, cumulative_distances,
    point_at_distance, prepare_route,
};
use crate::union_find::UnionFind;
use crate::{
    ActivityMatchInfo, Bounds, GpsPoint, GroupingResult, MatchConfig, RouteGroup, RouteSignature,
};

/// Check if two routes should be GROUPED into the same route.
///
/// A "route" is a complete, repeated JOURNEY - not just a shared section.
/// Two activities are the same route only if they represent the same end-to-end trip.
///
/// Criteria:
/// 1. Both routes must be at least min_route_distance
/// 2. Match percentage meets threshold
/// 3. Similar total distance (within max_distance_diff_ratio)
/// 4. Same endpoints (within endpoint_threshold)
/// 5. Middle points must also match
#[cfg(test)]
pub(crate) fn should_group_routes(
    sig1: &RouteSignature,
    sig2: &RouteSignature,
    match_result: &crate::MatchResult,
    config: &MatchConfig,
) -> bool {
    // Match percentage must be high enough
    if match_result.match_percentage < config.min_match_percentage {
        return false;
    }
    geometry_allows_grouping(sig1, sig2, config)
}

/// Every criterion of `should_group_routes` that reads the signatures alone:
/// length, similar total distance, endpoints, loop footprints and middle
/// points. It needs no comparison result, so the pair loops run it before the
/// resample-and-AMD comparison and skip that comparison for a pair it refuses.
pub(crate) fn geometry_allows_grouping(
    sig1: &RouteSignature,
    sig2: &RouteSignature,
    config: &MatchConfig,
) -> bool {
    // CHECK 0: Both routes must be meaningful length
    if sig1.total_distance < config.min_route_distance
        || sig2.total_distance < config.min_route_distance
    {
        return false;
    }

    // CHECK 2: Total distance must be similar
    let distance_diff = (sig1.total_distance - sig2.total_distance).abs();
    let max_distance = sig1.total_distance.max(sig2.total_distance);
    if max_distance > 0.0 && distance_diff / max_distance > config.max_distance_diff_ratio {
        return false;
    }

    // CHECK 3: Endpoints must match closely
    let start1 = &sig1.start_point;
    let end1 = &sig1.end_point;
    let start2 = &sig2.start_point;
    let end2 = &sig2.end_point;

    // Check if routes are loops (start and end are close)
    let sig1_is_loop = haversine_distance(start1, end1) < config.endpoint_threshold;
    let sig2_is_loop = haversine_distance(start2, end2) < config.endpoint_threshold;

    // For loops, the start point is arbitrary - you can start anywhere on the loop.
    // So we DON'T require starts to match. Instead, we check:
    // 1. Both must be loops
    // 2. Their start points must be somewhere on the OTHER loop (within tolerance)
    // 3. Middle points must match (using distance-based comparison)
    if sig1_is_loop && sig2_is_loop {
        // Check if sig1's start is anywhere near sig2's path
        let sig1_start_near_sig2 =
            is_point_near_route(start1, &sig2.points, config.endpoint_threshold);
        // Check if sig2's start is anywhere near sig1's path
        let sig2_start_near_sig1 =
            is_point_near_route(start2, &sig1.points, config.endpoint_threshold);

        if !sig1_start_near_sig2 || !sig2_start_near_sig1 {
            return false;
        }

        // For loops, middle point check is less meaningful since "middle" depends on start.
        // The AMD match percentage decides the rest.
        return true;
    }

    // Determine direction by checking which endpoint pairing is closer
    let same_start_dist = haversine_distance(start1, start2);
    let same_end_dist = haversine_distance(end1, end2);
    let reverse_start_dist = haversine_distance(start1, end2);
    let reverse_end_dist = haversine_distance(end1, start2);

    let same_direction_ok =
        same_start_dist < config.endpoint_threshold && same_end_dist < config.endpoint_threshold;
    let reverse_direction_ok = reverse_start_dist < config.endpoint_threshold
        && reverse_end_dist < config.endpoint_threshold;

    if !same_direction_ok && !reverse_direction_ok {
        return false;
    }

    // CHECK 4: Middle points must also match
    let points2_for_middle: Vec<GpsPoint> = if reverse_direction_ok && !same_direction_ok {
        sig2.points.iter().rev().cloned().collect()
    } else {
        sig2.points.clone()
    };

    // Middle-point tolerance is 1.5× endpoint to accommodate slight day-to-day
    // mid-route variation (lane changes, shortcuts around obstacles) that the
    // 43a39da change made too strict at 1× endpoint.
    check_middle_points_match(
        &sig1.points,
        &points2_for_middle,
        config.endpoint_threshold * 1.5,
    )
}

/// Check that the middle portions of two routes also match.
///
/// Checkpoints sit at seven fractions of each route's travelled distance,
/// so a pause adds points without moving the checkpoints. Indexing into the
/// point array instead would slide every checkpoint down the route of
/// whichever ride waited longer at a light.
pub fn check_middle_points_match(
    points1: &[GpsPoint],
    points2: &[GpsPoint],
    threshold: f64,
) -> bool {
    if points1.len() < 5 || points2.len() < 5 {
        return true; // Not enough points to check middle
    }

    let cumulative1 = cumulative_distances(points1);
    let cumulative2 = cumulative_distances(points2);
    let total1 = *cumulative1.last().unwrap_or(&0.0);
    let total2 = *cumulative2.last().unwrap_or(&0.0);

    if total1 < 1.0 || total2 < 1.0 {
        return true; // Stationary track, nothing to compare along
    }

    let check_positions = [0.15, 0.25, 0.35, 0.5, 0.65, 0.75, 0.85];

    for pos in check_positions {
        let p1 = point_at_distance(points1, &cumulative1, total1 * pos);
        let p2 = point_at_distance(points2, &cumulative2, total2 * pos);

        let dist = haversine_distance(&p1, &p2);
        if dist > threshold {
            return false;
        }
    }

    true
}

/// Group similar routes together (sequential).
///
/// Uses the endpoint grid pre-filter from [`crate::grouping_filter`] to
/// drop pairs whose start/end points cannot satisfy
/// `should_group_routes`, then runs the full matching pipeline on the
/// pruned pair set. For large datasets prefer
/// [`group_signatures_parallel`].
pub fn group_signatures(signatures: &[RouteSignature], config: &MatchConfig) -> Vec<RouteGroup> {
    group_signatures_with_progress(signatures, config, &mut |_, _, _| {})
}

/// Phase name used by `group_signatures_with_progress`.
pub const GROUPING_PHASE_COMPARING: &str = "comparing_pairs";

/// Group similar routes together while reporting progress.
///
/// The callback receives `(phase_name, current, total)`. Updates are
/// batched (~100 emissions per phase) so the cost of crossing FFI
/// boundaries stays negligible compared to the pair work itself.
pub fn group_signatures_with_progress(
    signatures: &[RouteSignature],
    config: &MatchConfig,
    on_progress: &mut dyn FnMut(&str, u32, u32),
) -> Vec<RouteGroup> {
    if signatures.is_empty() {
        return vec![];
    }

    let cell_size = cell_size_for_endpoint_threshold(config.endpoint_threshold);
    let endpoints: Vec<RouteEndpointCells> = signatures
        .iter()
        .map(|s| RouteEndpointCells::for_signature(s, config.endpoint_threshold, cell_size))
        .collect();
    let candidate_pairs = endpoint_grid_filtered_pairs(&endpoints, cell_size);

    let sig_map: HashMap<&str, &RouteSignature> = signatures
        .iter()
        .map(|s| (s.activity_id.as_str(), s))
        .collect();

    // Precompute resample + R-tree per signature once. Without this the
    // hot loop rebuilds the same R-trees on every pair comparison, at
    // 91k pairs that's 182k R-tree builds and Vec allocations, which is
    // catastrophic in WASM.
    let prepared: Vec<PreparedRoute> = signatures
        .iter()
        .map(|s| prepare_route(s, config))
        .collect();

    let mut uf = UnionFind::with_capacity(signatures.len());
    for sig in signatures {
        uf.make_set(sig.activity_id.clone());
    }

    let total_pairs = candidate_pairs.len() as u32;
    // Emit ~100 progress ticks across the full pair loop. Threshold is
    // pair count / 100, clamped to [1, 1000] so very small or very large
    // datasets still get sensible update granularity.
    let tick_interval = total_pairs.div_ceil(100).clamp(1, 1000);
    on_progress(GROUPING_PHASE_COMPARING, 0, total_pairs);

    for (idx, (i, j)) in candidate_pairs.into_iter().enumerate() {
        let sig1 = &signatures[i];
        let sig2 = &signatures[j];
        if !pair_passes_gates(sig1, sig2, config) {
            // Still tick to keep the bar moving even on skipped pairs.
            if (idx as u32 + 1).is_multiple_of(tick_interval) {
                on_progress(GROUPING_PHASE_COMPARING, idx as u32 + 1, total_pairs);
            }
            continue;
        }
        // The comparison returns a result only at or above the minimum match
        // percentage, and the geometry gate has already passed.
        if compare_prepared_routes(sig1, &prepared[i], sig2, &prepared[j], config).is_some() {
            uf.union(&sig1.activity_id, &sig2.activity_id);
        }
        if (idx as u32 + 1).is_multiple_of(tick_interval) {
            on_progress(GROUPING_PHASE_COMPARING, idx as u32 + 1, total_pairs);
        }
    }
    on_progress(GROUPING_PHASE_COMPARING, total_pairs, total_pairs);

    let groups_map = uf.groups();
    build_route_groups(groups_map, &sig_map, config)
}

/// The cheap gates every grouping path applies before comparing two routes.
/// One owner, so the sequential, parallel and incremental paths cannot drift.
fn pair_passes_gates(sig1: &RouteSignature, sig2: &RouteSignature, config: &MatchConfig) -> bool {
    distance_ratio_ok(sig1.total_distance, sig2.total_distance)
        && endpoints_could_group(sig1, sig2, config)
        && geometry_allows_grouping(sig1, sig2, config)
}

/// Group similar routes together and capture match info for each activity.
///
/// Returns both the groups and per-activity match percentages.
/// The match info is calculated by comparing each activity to the group's representative.
///
/// Also performs auto-splitting: if a subset of activities in a group has low match %
/// to the representative (< 80%), they are split into a separate route group.
pub fn group_signatures_with_matches(
    signatures: &[RouteSignature],
    config: &MatchConfig,
) -> GroupingResult {
    if signatures.is_empty() {
        return GroupingResult {
            groups: vec![],
            activity_matches: HashMap::new(),
        };
    }

    let initial_groups = group_signatures(signatures, config);

    let sig_map: HashMap<&str, &RouteSignature> = signatures
        .iter()
        .map(|s| (s.activity_id.as_str(), s))
        .collect();

    compute_matches_and_split(
        &initial_groups,
        &mut HeldMembers::new(&sig_map, config),
        &HashSet::new(),
    )
}

/// Group signatures using parallel processing.
///
/// Uses [`crate::grouping_filter`]'s endpoint grid to prune the
/// candidate pair set down to those whose start/end points could fall
/// within `config.endpoint_threshold` of each other, plus every pair of
/// loops whose footprints overlap, since a loop may be ridden from any
/// point on it. Pairs that survive the filter still go through the full
/// `distance_ratio_ok` → `compare_routes` → `should_group_routes`
/// pipeline, and the A/B test in
/// `crate::grouping_filter::tests::filter_produces_identical_groups_as_naive`
/// compares the grouped pairs with those of the all-pairs list.
#[cfg(feature = "parallel")]
pub fn group_signatures_parallel(
    signatures: &[RouteSignature],
    config: &MatchConfig,
) -> Vec<RouteGroup> {
    use rayon::prelude::*;

    if signatures.is_empty() {
        return vec![];
    }

    // Pre-filter pair candidates via endpoint grid.
    let cell_size = cell_size_for_endpoint_threshold(config.endpoint_threshold);
    let endpoints: Vec<RouteEndpointCells> = signatures
        .iter()
        .map(|s| RouteEndpointCells::for_signature(s, config.endpoint_threshold, cell_size))
        .collect();
    let candidate_pairs = endpoint_grid_filtered_pairs(&endpoints, cell_size);

    // Precompute resample + R-tree per signature (parallel). Avoids
    // rebuilding R-trees inside every pair comparison.
    let prepared: Vec<PreparedRoute> = signatures
        .par_iter()
        .map(|s| prepare_route(s, config))
        .collect();

    // Find matches in parallel over the pruned pair set.
    let matches: Vec<(String, String)> = candidate_pairs
        .par_iter()
        .filter_map(|&(i, j)| {
            let sig1 = &signatures[i];
            let sig2 = &signatures[j];

            if !pair_passes_gates(sig1, sig2, config) {
                return None;
            }

            // A result means the minimum match percentage is met, and the
            // geometry gate has already passed.
            compare_prepared_routes(sig1, &prepared[i], sig2, &prepared[j], config)?;

            // Order pair lexicographically, Union-Find doesn't care
            // but consistent ordering keeps the matches list canonical.
            if sig1.activity_id < sig2.activity_id {
                Some((sig1.activity_id.clone(), sig2.activity_id.clone()))
            } else {
                Some((sig2.activity_id.clone(), sig1.activity_id.clone()))
            }
        })
        .collect();

    let sig_map: HashMap<&str, &RouteSignature> = signatures
        .iter()
        .map(|s| (s.activity_id.as_str(), s))
        .collect();

    // Union-Find (sequential - fast enough)
    let mut uf = UnionFind::with_capacity(signatures.len());
    for sig in signatures {
        uf.make_set(sig.activity_id.clone());
    }
    for (id1, id2) in matches {
        uf.union(&id1, &id2);
    }

    let groups_map = uf.groups();
    build_route_groups(groups_map, &sig_map, config)
}

/// Group signatures in parallel and capture match info for each activity.
///
/// Returns both the groups and per-activity match percentages.
/// Also performs auto-splitting for divergent activities.
#[cfg(feature = "parallel")]
pub fn group_signatures_parallel_with_matches(
    signatures: &[RouteSignature],
    config: &MatchConfig,
) -> GroupingResult {
    if signatures.is_empty() {
        return GroupingResult {
            groups: vec![],
            activity_matches: HashMap::new(),
        };
    }

    let initial_groups = group_signatures_parallel(signatures, config);

    let sig_map: HashMap<&str, &RouteSignature> = signatures
        .iter()
        .map(|s| (s.activity_id.as_str(), s))
        .collect();

    compute_matches_and_split(
        &initial_groups,
        &mut HeldMembers::new(&sig_map, config),
        &HashSet::new(),
    )
}

/// Incremental grouping: efficiently add new signatures to existing groups.
///
/// Layers the endpoint grid pre-filter on top of the "new x existing
/// plus new x new" pair set, so even at thousands of existing routes
/// the per-new-activity work stays bounded by the spatial density of
/// routes in the same area.
///
/// Existing-vs-existing pairs are never re-evaluated (they're already
/// in their final group). Only pairs where at least one side is new
/// get to AMD.
#[cfg(feature = "parallel")]
pub fn group_incremental(
    new_signatures: &[RouteSignature],
    existing_groups: &[RouteGroup],
    existing_signatures: &[RouteSignature],
    config: &MatchConfig,
) -> Vec<RouteGroup> {
    group_incremental_with_matches(new_signatures, existing_groups, existing_signatures, config)
        .groups
}

/// Incremental grouping that also reports per-member match info and splits
/// a group whose new member turned out to run different ground.
///
/// A group that took no new member was settled by the run that built it, so
/// only groups that gained one are re-checked against their representative.
#[cfg(feature = "parallel")]
pub fn group_incremental_with_matches(
    new_signatures: &[RouteSignature],
    existing_groups: &[RouteGroup],
    existing_signatures: &[RouteSignature],
    config: &MatchConfig,
) -> GroupingResult {
    if let Some(result) = incremental_without_pairs(new_signatures, existing_groups, config) {
        return result;
    }
    let sig_map: HashMap<&str, &RouteSignature> = existing_signatures
        .iter()
        .chain(new_signatures.iter())
        .map(|s| (s.activity_id.as_str(), s))
        .collect();
    let cell_size = cell_size_for_endpoint_threshold(config.endpoint_threshold);
    let existing_ids: Vec<&str> = existing_signatures
        .iter()
        .map(|s| s.activity_id.as_str())
        .collect();
    let existing_cells: Vec<RouteEndpointCells> = existing_signatures
        .iter()
        .map(|s| RouteEndpointCells::for_signature(s, config.endpoint_threshold, cell_size))
        .collect();
    group_incremental_through(
        new_signatures,
        existing_groups,
        &existing_ids,
        existing_cells,
        &mut HeldMembers::new(&sig_map, config),
        config,
    )
}

/// An existing member as the loading grouping holds it while it works: its
/// ends and boxes, never its points.
#[derive(Debug, Clone, PartialEq)]
pub struct MemberOutline {
    pub activity_id: String,
    pub start_point: GpsPoint,
    pub end_point: GpsPoint,
    /// The box the signature carries, which a group's bounds are built from.
    pub bounds: Bounds,
    /// The box of the signature's points, `None` when it has none, which a
    /// loop's footprint is built from.
    pub footprint: Option<Bounds>,
}

impl MemberOutline {
    pub fn of(signature: &RouteSignature) -> Self {
        Self {
            activity_id: signature.activity_id.clone(),
            start_point: signature.start_point,
            end_point: signature.end_point,
            bounds: signature.bounds,
            footprint: Bounds::from_points(&signature.points),
        }
    }
}

/// [`group_incremental_with_matches`] over existing members held as outlines,
/// with `load` reading the signatures of the ids it is given. Candidate pairs
/// come from the outlines alone. Existing signatures are read a chunk at a
/// time, for that chunk's pairs, its measurement against a representative or
/// the sample a representative is chosen from, and dropped before the next
/// chunk is read, so what is held at once does not rise with a route's
/// member count. The result is the one the held signatures give.
///
/// `load` returns the signatures of those ids that have one, in any order,
/// and `None` when a read fails, which gives `None` here.
///
/// The pairs run on `pool` when one is given and on rayon's current pool
/// otherwise. A process with a memory limit gives a pool of one thread, so
/// the resampled copies alive at once are one existing member's.
#[cfg(feature = "parallel")]
pub fn group_incremental_with_loader<S, L>(
    new_signatures: &[RouteSignature],
    existing_groups: &[RouteGroup],
    existing: &[MemberOutline],
    load: L,
    config: &MatchConfig,
    pool: Option<&rayon::ThreadPool>,
) -> Option<GroupingResult>
where
    S: Borrow<RouteSignature> + Sync,
    L: Fn(&[&str]) -> Option<Vec<S>>,
{
    if let Some(result) = incremental_without_pairs(new_signatures, existing_groups, config) {
        return Some(result);
    }
    let cell_size = cell_size_for_endpoint_threshold(config.endpoint_threshold);
    let existing_ids: Vec<&str> = existing.iter().map(|o| o.activity_id.as_str()).collect();
    let existing_cells: Vec<RouteEndpointCells> = existing
        .iter()
        .map(|o| RouteEndpointCells::for_outline(o, config.endpoint_threshold, cell_size))
        .collect();
    let mut reads = LoadedMembers {
        new: new_signatures
            .iter()
            .map(|s| (s.activity_id.as_str(), s))
            .collect(),
        outlines: existing
            .iter()
            .map(|o| (o.activity_id.as_str(), o))
            .collect(),
        load: &load,
        config,
        pool,
        failed: Cell::new(false),
    };
    let result = group_incremental_through(
        new_signatures,
        existing_groups,
        &existing_ids,
        existing_cells,
        &mut reads,
        config,
    );
    (!reads.failed.get()).then_some(result)
}

/// The incremental result when there is nothing to pair: no new signature
/// leaves the groups as held, and no held group groups the new ones alone.
#[cfg(feature = "parallel")]
fn incremental_without_pairs(
    new_signatures: &[RouteSignature],
    existing_groups: &[RouteGroup],
    config: &MatchConfig,
) -> Option<GroupingResult> {
    if new_signatures.is_empty() {
        return Some(GroupingResult {
            groups: existing_groups.to_vec(),
            activity_matches: HashMap::new(),
        });
    }
    if existing_groups.is_empty() {
        return Some(group_signatures_parallel_with_matches(
            new_signatures,
            config,
        ));
    }
    None
}

/// The incremental grouping both entry points run: pair the new signatures
/// with each other and with the existing members their endpoints reach, join
/// the pairs that match into the held groups, and measure and split the
/// groups that gained a new member. `existing_cells` are the endpoint cells
/// of `existing_ids`, in the same order.
#[cfg(feature = "parallel")]
fn group_incremental_through<R: MemberReads>(
    new_signatures: &[RouteSignature],
    existing_groups: &[RouteGroup],
    existing_ids: &[&str],
    existing_cells: Vec<RouteEndpointCells>,
    reads: &mut R,
    config: &MatchConfig,
) -> GroupingResult {
    let cell_size = cell_size_for_endpoint_threshold(config.endpoint_threshold);
    let mut endpoints = existing_cells;
    endpoints.extend(
        new_signatures
            .iter()
            .map(|s| RouteEndpointCells::for_signature(s, config.endpoint_threshold, cell_size)),
    );
    let matches = new_pair_matches(new_signatures, existing_ids, &endpoints, cell_size, reads);

    let new_ids: HashSet<&str> = new_signatures
        .iter()
        .map(|s| s.activity_id.as_str())
        .collect();

    // Initialise Union-Find with existing group structure
    let mut uf = UnionFind::with_capacity(existing_ids.len() + new_signatures.len());
    for group in existing_groups {
        if group.activity_ids.len() > 1 {
            let first = &group.activity_ids[0];
            uf.make_set(first.clone());
            for id in group.activity_ids.iter().skip(1) {
                uf.make_set(id.clone());
                uf.union(first, id);
            }
        } else if !group.activity_ids.is_empty() {
            uf.make_set(group.activity_ids[0].clone());
        }
    }
    for sig in new_signatures {
        uf.make_set(sig.activity_id.clone());
    }
    for (id1, id2) in matches {
        uf.union(&id1, &id2);
    }

    let existing_reps = existing_representatives(existing_groups);

    let groups_map = uf.groups();
    let groups = build_route_groups_with_existing_reps(groups_map, reads, &existing_reps);

    let (touched, settled): (Vec<RouteGroup>, Vec<RouteGroup>) =
        groups.into_iter().partition(|g| {
            g.activity_ids
                .iter()
                .any(|id| new_ids.contains(id.as_str()))
        });

    let kept_reps: HashSet<&str> = touched
        .iter()
        .filter(|g| {
            preserved_representative(&g.activity_ids, &existing_reps) == Some(&g.representative_id)
        })
        .map(|g| g.group_id.as_str())
        .collect();
    let mut result = compute_matches_and_split(&touched, reads, &kept_reps);
    result.groups.extend(settled);
    result.groups.sort_by(|a, b| a.group_id.cmp(&b.group_id));
    result
}

/// The candidate pairs that hold a new signature and match, in the order the
/// endpoint grid gives them. Indices below `existing_ids.len()` in
/// `endpoints` are existing members, the rest the new signatures in order.
/// Existing-with-existing pairs are never evaluated, since those members are
/// already in their final group. The new signatures are held throughout; an
/// existing member is read with its chunk, for the pairs it is in, and each
/// signature is resampled and indexed once.
#[cfg(feature = "parallel")]
fn new_pair_matches<R: MemberReads>(
    new_signatures: &[RouteSignature],
    existing_ids: &[&str],
    endpoints: &[RouteEndpointCells],
    cell_size: f64,
    reads: &R,
) -> Vec<(String, String)> {
    use rayon::prelude::*;

    let config = reads.config();
    let pool = reads.pool();
    let existing_n = existing_ids.len();
    let pairs: Vec<(usize, usize)> = endpoint_grid_filtered_pairs(endpoints, cell_size)
        .into_iter()
        .filter(|&(i, j)| i >= existing_n || j >= existing_n)
        .collect();
    let new_prepared: Vec<OnceLock<PreparedRoute>> =
        new_signatures.iter().map(|_| OnceLock::new()).collect();
    let prepared_new =
        |at: usize| new_prepared[at].get_or_init(|| prepare_route(&new_signatures[at], config));
    // A pair's resamples are built only once its gates pass.
    fn matches_pair<'p>(
        sig1: &RouteSignature,
        prep1: impl FnOnce() -> &'p PreparedRoute,
        sig2: &RouteSignature,
        prep2: impl FnOnce() -> &'p PreparedRoute,
        config: &MatchConfig,
    ) -> bool {
        pair_passes_gates(sig1, sig2, config)
            && compare_prepared_routes(sig1, prep1(), sig2, prep2(), config).is_some()
    }

    let mut matched = vec![false; pairs.len()];

    // Pairs come as (i, j) with i < j, so a pair holding an existing member
    // has it first, and a pair whose first is new is two new signatures.
    let (among_new, by_existing): (Vec<usize>, Vec<usize>) =
        (0..pairs.len()).partition(|&at| pairs[at].0 >= existing_n);
    let found: Vec<bool> = run_on(pool, || {
        among_new
            .par_iter()
            .map(|&at| {
                let (i, j) = (pairs[at].0 - existing_n, pairs[at].1 - existing_n);
                matches_pair(
                    &new_signatures[i],
                    || prepared_new(i),
                    &new_signatures[j],
                    || prepared_new(j),
                    config,
                )
            })
            .collect()
    });
    for (at, found) in among_new.into_iter().zip(found) {
        matched[at] = found;
    }

    let mut pairs_of: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for at in by_existing {
        pairs_of.entry(pairs[at].0).or_default().push(at);
    }
    let reached: Vec<usize> = pairs_of.keys().copied().collect();
    for chunk in reached.chunks(reads.chunk()) {
        let ids: Vec<&str> = chunk.iter().map(|&i| existing_ids[i]).collect();
        let held = reads.read(&ids);
        let held_at: HashMap<&str, usize> = held
            .iter()
            .enumerate()
            .map(|(at, s)| (s.borrow().activity_id.as_str(), at))
            .collect();
        // One member's resampled copy lives for that member's pairs alone, so
        // the copies alive at once are the workers', not the chunk's.
        let found: Vec<(usize, bool)> = run_on(pool, || {
            chunk
                .par_iter()
                .flat_map_iter(|i| {
                    let held_prepared: OnceLock<PreparedRoute> = OnceLock::new();
                    let held_sig: Option<&RouteSignature> =
                        held_at.get(existing_ids[*i]).map(|&h| held[h].borrow());
                    pairs_of[i]
                        .iter()
                        .map(|&at| {
                            let Some(existing) = held_sig else {
                                return (at, false);
                            };
                            let j = pairs[at].1 - existing_n;
                            let found = matches_pair(
                                existing,
                                || held_prepared.get_or_init(|| prepare_route(existing, config)),
                                &new_signatures[j],
                                || prepared_new(j),
                                config,
                            );
                            (at, found)
                        })
                        .collect::<Vec<_>>()
                })
                .collect()
        });
        for (at, found) in found {
            matched[at] = found;
        }
    }

    let id = |at: usize| -> String {
        if at < existing_n {
            existing_ids[at].to_string()
        } else {
            new_signatures[at - existing_n].activity_id.clone()
        }
    };
    pairs
        .into_iter()
        .zip(matched)
        .filter(|(_, found)| *found)
        .map(|((i, j), _)| (id(i), id(j)))
        .collect()
}

/// Run `work` on `pool` when one is given, on the current pool otherwise.
#[cfg(feature = "parallel")]
fn run_on<R: Send>(pool: Option<&rayon::ThreadPool>, work: impl FnOnce() -> R + Send) -> R {
    match pool {
        Some(pool) => pool.install(work),
        None => work(),
    }
}

/// How a grouping reads its members' signatures: for the pairs, for the
/// bounds of a group, for each member's match to a representative, and for
/// the sample a representative is chosen from.
trait MemberReads {
    /// A signature as these reads hand it out.
    type Sig: Borrow<RouteSignature> + Sync;

    fn config(&self) -> &MatchConfig;

    /// Members read and dropped together.
    fn chunk(&self) -> usize;

    /// The pool the pairs run on, `None` for rayon's current one.
    #[cfg(feature = "parallel")]
    fn pool(&self) -> Option<&rayon::ThreadPool> {
        None
    }

    /// The signatures of those `ids` that have one, in any order.
    fn read(&self, ids: &[&str]) -> Vec<Self::Sig>;

    /// The box a member's signature carries, `None` when it has none.
    fn bounds_of(&self, id: &str) -> Option<Bounds>;

    /// Each member's match to `representative`, `None` when the
    /// representative has no signature. A member with no signature, or one
    /// the comparison does not reach, has no entry. The representative is
    /// prepared once and the members a chunk at a time.
    fn measure(
        &mut self,
        activity_ids: &[String],
        representative: &str,
    ) -> Option<Vec<ActivityMatchInfo>> {
        let config = self.config();
        let representative = self.read(&[representative]).into_iter().next()?;
        let representative: &RouteSignature = representative.borrow();
        let representative_prep = prepare_route(representative, config);
        let mut measured = Vec::with_capacity(activity_ids.len());
        for chunk in activity_ids.chunks(self.chunk()) {
            let ids: Vec<&str> = chunk.iter().map(String::as_str).collect();
            let held = self.read(&ids);
            let by_id: HashMap<&str, &RouteSignature> = held
                .iter()
                .map(|s| {
                    let s: &RouteSignature = s.borrow();
                    (s.activity_id.as_str(), s)
                })
                .collect();
            measured.extend(chunk.iter().filter_map(|activity_id| {
                let sig = by_id.get(activity_id.as_str())?;
                match_to_representative(
                    sig,
                    &prepare_route(sig, config),
                    representative,
                    &representative_prep,
                    config,
                )
            }));
        }
        Some(measured)
    }

    /// The member that best represents `members`, chosen from the sample
    /// [`representative_sample`] takes, which alone is read.
    fn best_representative(&self, members: &[&str]) -> String {
        let sample = representative_sample(members);
        let held = self.read(&sample);
        let by_id: HashMap<&str, &RouteSignature> = held
            .iter()
            .map(|s| {
                let s: &RouteSignature = s.borrow();
                (s.activity_id.as_str(), s)
            })
            .collect();
        find_best_representative(&sample, &by_id, self.config())
    }
}

/// Every signature in memory, with each one's resample and index kept from
/// its first comparison for every later one.
struct HeldMembers<'a> {
    signatures: &'a HashMap<&'a str, &'a RouteSignature>,
    config: &'a MatchConfig,
    prepared: HashMap<String, PreparedRoute>,
}

impl<'a> HeldMembers<'a> {
    fn new(signatures: &'a HashMap<&'a str, &'a RouteSignature>, config: &'a MatchConfig) -> Self {
        Self {
            signatures,
            config,
            prepared: HashMap::new(),
        }
    }
}

impl<'a> MemberReads for HeldMembers<'a> {
    type Sig = &'a RouteSignature;

    fn config(&self) -> &MatchConfig {
        self.config
    }

    fn chunk(&self) -> usize {
        usize::MAX
    }

    fn read(&self, ids: &[&str]) -> Vec<&'a RouteSignature> {
        ids.iter()
            .filter_map(|id| self.signatures.get(id).copied())
            .collect()
    }

    fn bounds_of(&self, id: &str) -> Option<Bounds> {
        self.signatures.get(id).map(|s| s.bounds)
    }

    fn measure(
        &mut self,
        activity_ids: &[String],
        representative: &str,
    ) -> Option<Vec<ActivityMatchInfo>> {
        let representative_sig = *self.signatures.get(representative)?;
        let config = self.config;
        let prepared = &mut self.prepared;
        prepared
            .entry(representative_sig.activity_id.clone())
            .or_insert_with(|| prepare_route(representative_sig, config));
        for activity_id in activity_ids {
            if let Some(sig) = self.signatures.get(activity_id.as_str()) {
                prepared
                    .entry(activity_id.clone())
                    .or_insert_with(|| prepare_route(sig, config));
            }
        }
        let representative_prep = &prepared[&representative_sig.activity_id];

        Some(
            activity_ids
                .iter()
                .filter_map(|activity_id| {
                    let activity_sig = self.signatures.get(activity_id.as_str())?;
                    match_to_representative(
                        activity_sig,
                        &prepared[activity_id],
                        representative_sig,
                        representative_prep,
                        config,
                    )
                })
                .collect(),
        )
    }

    fn best_representative(&self, members: &[&str]) -> String {
        find_best_representative(members, self.signatures, self.config)
    }
}

/// Existing members read through a loader, a chunk at a time, beside the new
/// signatures and the outlines held throughout. A member with no outline is
/// one with no signature, as it is among held signatures.
#[cfg(feature = "parallel")]
struct LoadedMembers<'a, L> {
    new: HashMap<&'a str, &'a RouteSignature>,
    outlines: HashMap<&'a str, &'a MemberOutline>,
    load: &'a L,
    config: &'a MatchConfig,
    /// Where the pairs run, `None` for rayon's current pool.
    pool: Option<&'a rayon::ThreadPool>,
    /// Set when a read failed, which voids the result.
    failed: Cell<bool>,
}

/// A signature [`LoadedMembers`] hands out: a new one it holds, or one it read.
#[cfg(feature = "parallel")]
enum LoadedSig<'a, S> {
    New(&'a RouteSignature),
    Read(S),
}

#[cfg(feature = "parallel")]
impl<S: Borrow<RouteSignature>> Borrow<RouteSignature> for LoadedSig<'_, S> {
    fn borrow(&self) -> &RouteSignature {
        match self {
            LoadedSig::New(sig) => sig,
            LoadedSig::Read(sig) => sig.borrow(),
        }
    }
}

/// Existing members a loading grouping reads at once: one chunk of pairs or
/// of a measurement, or the sample a representative is chosen from.
#[cfg(feature = "parallel")]
const MEMBERS_READ_AT_ONCE: usize = REPRESENTATIVE_SAMPLE_SIZE;

#[cfg(feature = "parallel")]
impl<'a, S, L> MemberReads for LoadedMembers<'a, L>
where
    S: Borrow<RouteSignature> + Sync,
    L: Fn(&[&str]) -> Option<Vec<S>>,
{
    type Sig = LoadedSig<'a, S>;

    fn config(&self) -> &MatchConfig {
        self.config
    }

    fn chunk(&self) -> usize {
        MEMBERS_READ_AT_ONCE
    }

    fn pool(&self) -> Option<&rayon::ThreadPool> {
        self.pool
    }

    fn read(&self, ids: &[&str]) -> Vec<LoadedSig<'a, S>> {
        let mut held: Vec<LoadedSig<'a, S>> = Vec::with_capacity(ids.len());
        let mut wanted: Vec<&str> = Vec::new();
        for &id in ids {
            if let Some(&sig) = self.new.get(id) {
                held.push(LoadedSig::New(sig));
            } else if self.outlines.contains_key(id) {
                wanted.push(id);
            }
        }
        if !wanted.is_empty() {
            match (self.load)(&wanted) {
                Some(read) => held.extend(read.into_iter().map(LoadedSig::Read)),
                None => self.failed.set(true),
            }
        }
        held
    }

    fn bounds_of(&self, id: &str) -> Option<Bounds> {
        self.new
            .get(id)
            .map(|s| s.bounds)
            .or_else(|| self.outlines.get(id).map(|o| o.bounds))
    }
}

/// Calculate match info for each activity in each group and split divergent groups.
///
/// Shared by every grouping path, each reading its members through `reads`.
fn compute_matches_and_split<R: MemberReads>(
    initial_groups: &[RouteGroup],
    reads: &mut R,
    kept_reps: &HashSet<&str>,
) -> GroupingResult {
    let mut final_groups: Vec<RouteGroup> = Vec::new();
    let mut activity_matches: HashMap<String, Vec<ActivityMatchInfo>> = HashMap::new();

    for group in initial_groups {
        // Calculate match info for each activity using AMD-based matching
        let mut group = group.clone();
        let Some(mut matches) = reads.measure(&group.activity_ids, &group.representative_id) else {
            final_groups.push(group);
            continue;
        };

        // A representative that fewer than MIN_SPLIT_GROUP_SIZE members reach would switch
        // the split off, so a group built round it is never checked. Choose again, unless
        // the representative was kept from an earlier run.
        if !kept_reps.contains(group.group_id.as_str())
            && matches
                .iter()
                .filter(|m| m.match_percentage >= SPLIT_THRESHOLD)
                .count()
                < MIN_SPLIT_GROUP_SIZE
        {
            let members: Vec<&str> = group.activity_ids.iter().map(String::as_str).collect();
            let better = reads.best_representative(&members);
            if better != group.representative_id
                && let Some(remeasured) = reads.measure(&group.activity_ids, &better)
            {
                matches = remeasured;
                group.representative_id = better;
            }
        }
        let group = &group;

        // Check if this group should be split, and each divergent side again
        let split_groups = split_until_settled(group, &matches, reads);

        if split_groups.len() == 1 {
            // No split occurred - use original group and matches
            final_groups.push(group.clone());
            activity_matches.insert(group.group_id.clone(), matches);
        } else {
            // Group was split - recalculate matches for each sub-group
            for split_group in split_groups {
                let Some(split_matches) =
                    reads.measure(&split_group.activity_ids, &split_group.representative_id)
                else {
                    final_groups.push(split_group);
                    continue;
                };

                activity_matches.insert(split_group.group_id.clone(), split_matches);
                final_groups.push(split_group);
            }
        }
    }

    GroupingResult {
        groups: final_groups,
        activity_matches,
    }
}

/// Split a group, then split the divergent side again round its own representative, until
/// each part holds or has fewer than `MIN_SPLIT_GROUP_SIZE` members matching its
/// representative. Every member stays in exactly one part. Each divergent part is smaller
/// than the group it came from, so this ends.
fn split_until_settled<R: MemberReads>(
    group: &RouteGroup,
    matches: &[ActivityMatchInfo],
    reads: &mut R,
) -> Vec<RouteGroup> {
    let mut parts = split_divergent_routes(group, matches, &*reads);
    if parts.len() == 1 {
        return parts;
    }
    let divergent = parts.pop().expect("a split has a divergent side");
    match reads.measure(&divergent.activity_ids, &divergent.representative_id) {
        Some(divergent_matches) => {
            parts.extend(split_until_settled(&divergent, &divergent_matches, reads));
        }
        None => parts.push(divergent),
    }
    parts
}

/// One member's match to a representative, both already prepared. `None`
/// when the comparison does not reach the minimum match percentage.
fn match_to_representative(
    activity_sig: &RouteSignature,
    activity_prep: &PreparedRoute,
    representative_sig: &RouteSignature,
    representative_prep: &PreparedRoute,
    config: &MatchConfig,
) -> Option<ActivityMatchInfo> {
    let result = compare_prepared_routes(
        activity_sig,
        activity_prep,
        representative_sig,
        representative_prep,
        config,
    )?;

    log::debug!(
        "tracematch: amd_match for {}: {:.1}% ({})",
        activity_sig.activity_id,
        result.match_percentage,
        result.direction
    );

    Some(ActivityMatchInfo {
        activity_id: activity_sig.activity_id.clone(),
        match_percentage: result.match_percentage,
        direction: result.direction,
    })
}

/// Build RouteGroup instances with full metadata from grouped activity IDs.
fn build_route_groups(
    groups_map: BTreeMap<String, Vec<String>>,
    sig_map: &HashMap<&str, &RouteSignature>,
    config: &MatchConfig,
) -> Vec<RouteGroup> {
    build_route_groups_with_existing_reps(
        groups_map,
        &HeldMembers::new(sig_map, config),
        &ExistingReps::new(),
    )
}

/// Each existing member mapped to its group's size and representative. Output
/// groups are keyed by a union-find root, never by the stored group id, so the
/// representative is found through the members.
type ExistingReps = HashMap<String, (usize, String)>;

fn existing_representatives(existing_groups: &[RouteGroup]) -> ExistingReps {
    existing_groups
        .iter()
        .flat_map(|g| {
            g.activity_ids.iter().map(|id| {
                (
                    id.clone(),
                    (g.activity_ids.len(), g.representative_id.clone()),
                )
            })
        })
        .collect()
}

/// The representative of the largest existing group the members came from, while
/// it is still a member. Ties go to the smaller id so the choice is stable.
fn preserved_representative<'a>(
    activity_ids: &[String],
    existing_reps: &'a ExistingReps,
) -> Option<&'a String> {
    activity_ids
        .iter()
        .filter_map(|id| existing_reps.get(id))
        .filter(|(_, rep)| activity_ids.contains(rep))
        .min_by(|(size_a, rep_a), (size_b, rep_b)| {
            size_b.cmp(size_a).then_with(|| rep_a.cmp(rep_b))
        })
        .map(|(_, rep)| rep)
}

/// Build RouteGroup instances, preserving existing representatives when available.
/// This ensures incremental loading produces stable results.
fn build_route_groups_with_existing_reps<R: MemberReads>(
    groups_map: BTreeMap<String, Vec<String>>,
    reads: &R,
    existing_reps: &ExistingReps,
) -> Vec<RouteGroup> {
    groups_map
        .into_iter()
        .map(|(group_id, activity_ids)| {
            // Preserve the existing representative while it is still a member.
            // Otherwise the member that matches the others best represents the
            // group: the sorted-first id says nothing about the track.
            let representative_id = preserved_representative(&activity_ids, existing_reps)
                .cloned()
                .unwrap_or_else(|| {
                    let members: Vec<&str> = activity_ids.iter().map(String::as_str).collect();
                    reads.best_representative(&members)
                });

            // Sentinel: route grouping doesn't know the sport. The caller
            // (engine, persistence, FFI) overrides with the authoritative
            // value from the activities map. We use "Unknown" rather than
            // a real sport so a missed override surfaces as obviously
            // wrong instead of silently masquerading as Ride/Run/etc.
            let sport_type = "Unknown".to_string();

            // Compute combined bounds from all signatures in group
            let bounds = compute_group_bounds(&activity_ids, reads);

            RouteGroup {
                group_id,
                representative_id,
                activity_ids,
                sport_type,
                bounds,
                custom_name: None,
                // Performance stats populated by engine when metrics are available
                best_time: None,
                avg_time: None,
                best_pace: None,
                best_activity_id: None,
            }
        })
        .collect()
}

/// Compute combined bounds for a group of activity IDs.
fn compute_group_bounds<R: MemberReads>(activity_ids: &[String], reads: &R) -> Option<Bounds> {
    let group_bounds: Vec<Bounds> = activity_ids
        .iter()
        .filter_map(|id| reads.bounds_of(id))
        .collect();

    if group_bounds.is_empty() {
        return None;
    }

    let mut min_lat = f64::MAX;
    let mut max_lat = f64::MIN;
    let mut min_lng = f64::MAX;
    let mut max_lng = f64::MIN;

    for bounds in group_bounds {
        min_lat = min_lat.min(bounds.min_lat);
        max_lat = max_lat.max(bounds.max_lat);
        min_lng = min_lng.min(bounds.min_lng);
        max_lng = max_lng.max(bounds.max_lng);
    }

    Some(Bounds {
        min_lat,
        max_lat,
        min_lng,
        max_lng,
    })
}

/// Check if two distances are within acceptable ratio (50%).
pub fn distance_ratio_ok(d1: f64, d2: f64) -> bool {
    if d1 <= 0.0 || d2 <= 0.0 {
        return false;
    }
    let ratio = if d1 > d2 { d2 / d1 } else { d1 / d2 };
    ratio >= crate::matching::MIN_LENGTH_RATIO
}

/// Cheap O(1) endpoint pre-check used by the grouping path before the
/// expensive `compare_routes` resampling+AMD pipeline.
///
/// Returns `true` if the pair's endpoints could plausibly satisfy the
/// strict `should_group_routes` gate. This duplicates a piece of the
/// gate's logic (lines 89–101) at the cheapest possible cost so we
/// can short-circuit pairs that survived the grid pre-filter (which
/// allows a 4× safety margin) but cannot pass the actual 1× threshold.
///
/// On the city corpus this cuts `compare_routes` calls by
/// another ~60% on top of the grid filter, since the grid is sized
/// generously to never drop a valid match. The check is conservative:
/// loops (start ≈ end) always pass through to the full gate, since
/// loop matching uses `is_point_near_route` instead of direct endpoint
/// comparison and we'd need the AMD result to decide.
pub fn endpoints_could_group(
    sig1: &RouteSignature,
    sig2: &RouteSignature,
    config: &MatchConfig,
) -> bool {
    let start1 = &sig1.start_point;
    let end1 = &sig1.end_point;
    let start2 = &sig2.start_point;
    let end2 = &sig2.end_point;

    let sig1_is_loop = haversine_distance(start1, end1) < config.endpoint_threshold;
    let sig2_is_loop = haversine_distance(start2, end2) < config.endpoint_threshold;

    // Loops use a different rule (is_point_near_route) in the strict
    // gate, let them through unconditionally here.
    if sig1_is_loop || sig2_is_loop {
        return true;
    }

    let same_direction_ok = haversine_distance(start1, start2) < config.endpoint_threshold
        && haversine_distance(end1, end2) < config.endpoint_threshold;
    let reverse_direction_ok = haversine_distance(start1, end2) < config.endpoint_threshold
        && haversine_distance(end1, start2) < config.endpoint_threshold;

    same_direction_ok || reverse_direction_ok
}

/// Check if a point lies within `threshold` metres of a route's path.
/// Used for loop matching - checks if a point lies on/near another loop.
///
/// Distance is measured to the segments between consecutive points, not to
/// the points alone, because a simplified signature can leave a long straight
/// with no vertex near a start that lies on it.
fn is_point_near_route(point: &GpsPoint, route: &[GpsPoint], threshold: f64) -> bool {
    match route {
        [] => false,
        [only] => haversine_distance(point, only) < threshold,
        _ => route
            .windows(2)
            .any(|w| distance_to_segment(point, &w[0], &w[1]) < threshold),
    }
}

/// Split threshold for divergent route detection.
/// Activities with match % below this will be candidates for splitting.
const SPLIT_THRESHOLD: f64 = 80.0;

/// Minimum activities required in a sub-group to warrant splitting.
const MIN_SPLIT_GROUP_SIZE: usize = 2;

/// Split a route group if a subset of activities diverges significantly.
///
/// If some activities have low match % to the representative, they may actually
/// be a different route variant. This function detects and splits such cases.
///
/// # Algorithm
/// 1. Partition activities into "high match" (>= threshold) and "low match" (< threshold)
/// 2. If low_match group has >= 2 activities, create a new group from them
/// 3. Find new representative for the split group (activity with highest avg match to others)
/// 4. Return the original group (possibly reduced) and any new split groups
fn split_divergent_routes<R: MemberReads>(
    group: &RouteGroup,
    matches: &[ActivityMatchInfo],
    reads: &R,
) -> Vec<RouteGroup> {
    // Partition activities by match percentage
    let high_match: Vec<&str> = matches
        .iter()
        .filter(|m| m.match_percentage >= SPLIT_THRESHOLD)
        .map(|m| m.activity_id.as_str())
        .collect();

    let mut low_match: Vec<&str> = matches
        .iter()
        .filter(|m| m.match_percentage < SPLIT_THRESHOLD)
        .map(|m| m.activity_id.as_str())
        .collect();

    // A member the representative did not match at all has no percentage, but it is still a
    // member. It joins the divergent side so the split never drops an activity, and it counts
    // towards the size of that side.
    let compared: HashSet<&str> = matches.iter().map(|m| m.activity_id.as_str()).collect();
    low_match.extend(
        group
            .activity_ids
            .iter()
            .map(String::as_str)
            .filter(|id| !compared.contains(id)),
    );

    // If not enough low-match activities to form a group, keep as-is
    if low_match.len() < MIN_SPLIT_GROUP_SIZE {
        return vec![group.clone()];
    }

    // If almost all activities are low-match, the representative may be wrong
    // In this case, don't split - just keep the group
    if high_match.len() < MIN_SPLIT_GROUP_SIZE {
        return vec![group.clone()];
    }
    debug_assert_eq!(
        high_match.len() + low_match.len(),
        group.activity_ids.len(),
        "a split must keep every member"
    );

    // Create original group (high match activities only)
    let original_group = RouteGroup {
        group_id: group.group_id.clone(),
        representative_id: group.representative_id.clone(),
        activity_ids: high_match.iter().map(|s| s.to_string()).collect(),
        sport_type: group.sport_type.clone(),
        bounds: compute_group_bounds(
            &high_match.iter().map(|s| s.to_string()).collect::<Vec<_>>(),
            reads,
        ),
        custom_name: group.custom_name.clone(),
        best_time: None,
        avg_time: None,
        best_pace: None,
        best_activity_id: None,
    };

    // Find representative for split group (activity with highest avg match to others in split)
    let split_representative = reads.best_representative(&low_match);

    // Create split group with new ID
    let split_group_id = format!("{}_split", group.group_id);
    let split_group = RouteGroup {
        group_id: split_group_id,
        representative_id: split_representative,
        activity_ids: low_match.iter().map(|s| s.to_string()).collect(),
        sport_type: group.sport_type.clone(),
        bounds: compute_group_bounds(
            &low_match.iter().map(|s| s.to_string()).collect::<Vec<_>>(),
            reads,
        ),
        custom_name: None,
        best_time: None,
        avg_time: None,
        best_pace: None,
        best_activity_id: None,
    };

    vec![original_group, split_group]
}

/// Members compared in `find_best_representative`. The comparison is quadratic in the
/// members, so a larger group is thinned to this many, the ones whose ids hash lowest.
const REPRESENTATIVE_SAMPLE_SIZE: usize = 24;

/// How far below the best mean match a member may sit and still be a candidate.
/// Among the candidates the lowest id wins, so a near tie does not flip with every
/// arrival.
const REPRESENTATIVE_MARGIN: f64 = 5.0;

/// FNV-1a with a final mix so near-identical ids spread, fixed so the sample is the
/// same on every platform and release.
fn id_hash(id: &str) -> u64 {
    let hash = id.bytes().fold(0xcbf2_9ce4_8422_2325_u64, |hash, byte| {
        (hash ^ u64::from(byte)).wrapping_mul(0x0100_0000_01b3)
    });
    let hash = (hash ^ (hash >> 33)).wrapping_mul(0xff51_afd7_ed55_8ccd);
    hash ^ (hash >> 33)
}

/// The members a representative is chosen among: every one, or for a group
/// over `REPRESENTATIVE_SAMPLE_SIZE` members the ones whose ids hash lowest, in id
/// order. A new member displaces at most one of them, and which ids sort first
/// does not matter.
fn representative_sample<'m>(members: &[&'m str]) -> Vec<&'m str> {
    let mut sample = members.to_vec();
    if sample.len() > REPRESENTATIVE_SAMPLE_SIZE {
        sample.sort_by_key(|id| (id_hash(id), *id));
        sample.truncate(REPRESENTATIVE_SAMPLE_SIZE);
    }
    sample.sort_unstable();
    sample
}

/// Find the best representative for a group of activities.
/// Returns the lowest id among the activities whose average checkpoint match to the
/// others is within `REPRESENTATIVE_MARGIN` of the best, which for a group over
/// `REPRESENTATIVE_SAMPLE_SIZE` members is a hashed sample of them.
fn find_best_representative(
    members: &[&str],
    sig_map: &HashMap<&str, &RouteSignature>,
    config: &MatchConfig,
) -> String {
    if members.is_empty() {
        return String::new();
    }
    if members.len() == 1 {
        return members[0].to_string();
    }
    let activity_ids = representative_sample(members);

    let mut averages: Vec<(&str, f64)> = Vec::with_capacity(activity_ids.len());

    for &candidate_id in &activity_ids {
        let candidate_sig = match sig_map.get(candidate_id) {
            Some(sig) => sig,
            None => continue,
        };

        // Calculate average match to all other activities
        let mut total_match = 0.0;
        let mut count = 0;

        for &other_id in &activity_ids {
            if other_id == candidate_id {
                continue;
            }
            if let Some(other_sig) = sig_map.get(other_id) {
                let match_pct =
                    calculate_checkpoint_match(&candidate_sig.points, &other_sig.points, config);
                total_match += match_pct;
                count += 1;
            }
        }

        let avg_match = if count > 0 {
            total_match / count as f64
        } else {
            0.0
        };

        averages.push((candidate_id, avg_match));
    }

    let best_avg_match = averages.iter().map(|&(_, avg)| avg).fold(0.0, f64::max);
    let best_id = averages
        .iter()
        .filter(|&&(_, avg)| avg >= best_avg_match - REPRESENTATIVE_MARGIN)
        .map(|&(id, _)| id)
        .min()
        .unwrap_or(activity_ids[0]);

    best_id.to_string()
}

#[cfg(test)]
mod middle_checkpoint_tests {
    use super::*;

    /// A straight run east along latitude 45, `n` points over roughly 1.6 km.
    fn straight_line(n: usize) -> Vec<GpsPoint> {
        (0..n)
            .map(|i| {
                let t = i as f64 / (n - 1) as f64;
                GpsPoint::new(45.0, t * 0.02)
            })
            .collect()
    }

    /// The same run with `held` extra samples recorded standing still a
    /// quarter of the way along, the shape a traffic light leaves.
    fn straight_line_with_a_stop(n: usize, held: usize) -> Vec<GpsPoint> {
        let base = straight_line(n);
        let at = n / 4;
        let mut points = base[..=at].to_vec();
        points.extend(std::iter::repeat_n(base[at], held));
        points.extend_from_slice(&base[at + 1..]);
        points
    }

    #[test]
    fn a_stop_does_not_move_the_checkpoints() {
        let clean = straight_line(200);
        let paused = straight_line_with_a_stop(200, 200);

        assert!(check_middle_points_match(&clean, &paused, 50.0));
    }

    #[test]
    fn indexing_by_array_position_would_have_failed_the_same_pair() {
        let clean = straight_line(200);
        let paused = straight_line_with_a_stop(200, 200);

        let worst = [0.15, 0.25, 0.35, 0.5, 0.65, 0.75, 0.85]
            .iter()
            .map(|pos| {
                let i1 = ((clean.len() - 1) as f64 * pos) as usize;
                let i2 = ((paused.len() - 1) as f64 * pos) as usize;
                haversine_distance(&clean[i1], &paused[i2])
            })
            .fold(0.0f64, f64::max);

        assert!(
            worst > 50.0,
            "the pair must be one array indexing rejects, else the test proves nothing: {worst} m"
        );
    }

    #[test]
    fn a_genuine_middle_divergence_is_still_rejected() {
        let clean = straight_line(200);
        let detour: Vec<GpsPoint> = clean
            .iter()
            .enumerate()
            .map(|(i, p)| {
                let t = i as f64 / (clean.len() - 1) as f64;
                let bulge = if (0.3..=0.7).contains(&t) { 0.005 } else { 0.0 };
                GpsPoint::new(p.latitude + bulge, p.longitude)
            })
            .collect();

        assert!(!check_middle_points_match(&clean, &detour, 50.0));
    }

    #[test]
    fn a_stationary_track_has_nothing_to_compare() {
        let parked = vec![GpsPoint::new(45.0, 0.0); 40];
        let moving = straight_line(200);

        assert!(check_middle_points_match(&parked, &moving, 50.0));
    }
}

#[cfg(test)]
mod split_membership_tests {
    use super::*;

    fn group_of(ids: &[&str]) -> RouteGroup {
        RouteGroup {
            group_id: "g".to_string(),
            representative_id: ids[0].to_string(),
            activity_ids: ids.iter().map(|s| s.to_string()).collect(),
            sport_type: "Run".to_string(),
            bounds: None,
            custom_name: None,
            best_time: None,
            avg_time: None,
            best_pace: None,
            best_activity_id: None,
        }
    }

    fn matched(id: &str, pct: f64) -> ActivityMatchInfo {
        ActivityMatchInfo {
            activity_id: id.to_string(),
            match_percentage: pct,
            direction: crate::Direction::Same,
        }
    }

    #[test]
    fn a_member_that_failed_to_match_the_representative_stays_in_a_route() {
        let group = group_of(&["a", "b", "c", "d", "e", "f"]);
        let matches = vec![
            matched("a", 100.0),
            matched("b", 90.0),
            matched("c", 90.0),
            matched("d", 60.0),
            matched("e", 75.0),
        ];
        let sig_map = HashMap::new();

        let config = MatchConfig::default();
        let out = split_divergent_routes(&group, &matches, &HeldMembers::new(&sig_map, &config));

        assert_eq!(out.len(), 2, "the divergent members still split");
        let mut ids: Vec<&str> = out
            .iter()
            .flat_map(|g| g.activity_ids.iter().map(String::as_str))
            .collect();
        ids.sort();
        assert_eq!(ids, ["a", "b", "c", "d", "e", "f"]);
    }
}

#[cfg(test)]
mod loop_pairing_tests {
    use super::*;
    use crate::matching::compare_routes;

    /// A rectangular circuit of about 10 km, sampled every ~10 m, ridden
    /// from the point `offset_m` along it and back to that point.
    fn circuit_from(offset_m: f64) -> Vec<GpsPoint> {
        let (lat0, lng0) = (46.0, 7.0);
        let (dlat, dlng) = (0.0315, 0.0430);
        let corners = [
            (lat0, lng0),
            (lat0 + dlat, lng0),
            (lat0 + dlat, lng0 + dlng),
            (lat0, lng0 + dlng),
            (lat0, lng0),
        ];
        let mut ring = Vec::new();
        for w in corners.windows(2) {
            let (a, b) = (w[0], w[1]);
            let len = haversine_distance(&GpsPoint::new(a.0, a.1), &GpsPoint::new(b.0, b.1));
            let steps = (len / 10.0).ceil() as usize;
            for s in 0..steps {
                let t = s as f64 / steps as f64;
                ring.push(GpsPoint::new(a.0 + (b.0 - a.0) * t, a.1 + (b.1 - a.1) * t));
            }
        }
        let start = ((offset_m / 10.0) as usize) % ring.len();
        let mut out: Vec<GpsPoint> = ring[start..]
            .iter()
            .chain(&ring[..start])
            .cloned()
            .collect();
        out.push(out[0]);
        out
    }

    fn signature(id: &str, points: &[GpsPoint]) -> RouteSignature {
        RouteSignature::from_points(id, points, &MatchConfig::default())
            .expect("circuit should produce a signature")
    }

    #[test]
    fn a_loop_ridden_from_a_start_3_km_along_it_groups_with_the_original() {
        let config = MatchConfig::default();
        let a = signature("from_car_park", &circuit_from(0.0));
        let b = signature("from_home", &circuit_from(3000.0));
        assert!(haversine_distance(&a.start_point, &b.start_point) > 2000.0);

        let mr = compare_routes(&a, &b, &config).expect("the circuits overlap");
        assert!(
            should_group_routes(&a, &b, &mr, &config),
            "the gate accepts the pair"
        );

        let groups = group_signatures(&[a, b], &config);
        assert_eq!(groups.len(), 1, "one route, ridden from two starts");
        assert_eq!(groups[0].activity_ids.len(), 2);
    }

    #[test]
    fn the_filter_loses_no_grouped_pair_among_loops_ridden_from_different_starts() {
        let config = MatchConfig::default();
        let sigs: Vec<RouteSignature> = [0.0, 1500.0, 3000.0, 6500.0]
            .iter()
            .enumerate()
            .map(|(n, off)| signature(&format!("ride{n}"), &circuit_from(*off)))
            .collect();
        let cell_size = cell_size_for_endpoint_threshold(config.endpoint_threshold);
        let endpoints: Vec<RouteEndpointCells> = sigs
            .iter()
            .map(|s| RouteEndpointCells::for_signature(s, config.endpoint_threshold, cell_size))
            .collect();
        let filtered: HashSet<_> = endpoint_grid_filtered_pairs(&endpoints, cell_size)
            .into_iter()
            .collect();
        for i in 0..sigs.len() {
            for j in (i + 1)..sigs.len() {
                let accepted = compare_routes(&sigs[i], &sigs[j], &config)
                    .is_some_and(|mr| should_group_routes(&sigs[i], &sigs[j], &mr, &config));
                assert!(
                    !accepted || filtered.contains(&(i, j)),
                    "the gate accepts ({i}, {j}) but the filter dropped it"
                );
            }
        }
    }

    #[test]
    fn a_loop_start_midway_along_a_long_straight_is_near_that_route() {
        let straight = [GpsPoint::new(46.0, 7.0), GpsPoint::new(46.0, 7.03)];
        let midway = GpsPoint::new(46.0, 7.015);
        assert!(is_point_near_route(&midway, &straight, 250.0));
        let off_by_a_kilometre = GpsPoint::new(46.01, 7.015);
        assert!(!is_point_near_route(&off_by_a_kilometre, &straight, 250.0));
    }
}

#[cfg(test)]
mod prepared_verification_tests {
    use super::*;
    use crate::matching::RESAMPLE_CALLS;

    fn run(n: usize, lat: f64) -> Vec<GpsPoint> {
        (0..n)
            .map(|i| GpsPoint::new(lat, i as f64 / (n - 1) as f64 * 0.02))
            .collect()
    }

    #[test]
    fn verifying_a_group_resamples_each_member_once() {
        let config = MatchConfig::default();
        let sigs: Vec<RouteSignature> = (0..12)
            .map(|i| {
                RouteSignature::from_points(
                    &format!("a{i}"),
                    &run(100, 45.0 + i as f64 * 1e-6),
                    &config,
                )
                .unwrap()
            })
            .collect();
        let sig_map: HashMap<&str, &RouteSignature> =
            sigs.iter().map(|s| (s.activity_id.as_str(), s)).collect();
        let group = RouteGroup {
            group_id: "g".to_string(),
            representative_id: "a0".to_string(),
            activity_ids: sigs.iter().map(|s| s.activity_id.clone()).collect(),
            sport_type: "Run".to_string(),
            bounds: None,
            custom_name: None,
            best_time: None,
            avg_time: None,
            best_pace: None,
            best_activity_id: None,
        };
        let kept: HashSet<&str> = HashSet::from(["g"]);

        RESAMPLE_CALLS.with(|c| c.set(0));
        let result =
            compute_matches_and_split(&[group], &mut HeldMembers::new(&sig_map, &config), &kept);

        assert_eq!(result.activity_matches["g"].len(), 12);
        assert_eq!(RESAMPLE_CALLS.with(|c| c.get()), 12);
    }
}
