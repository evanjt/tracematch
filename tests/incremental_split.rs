//! Scenario: a new activity shares the endpoints of an existing route group
//! but runs different ground in the middle.
//!
//! Expected behaviour: the incremental add path splits it out, the same way
//! a full regroup would, instead of leaving it in the group unchecked. Both
//! batch grouping paths split it out as well.

use std::borrow::Borrow;
use std::collections::HashMap;
use std::sync::Arc;
use std::sync::atomic::{AtomicUsize, Ordering};

use tracematch::grouping::{
    MemberOutline, group_incremental_with_loader, group_incremental_with_matches,
};
use tracematch::{
    GpsPoint, GroupingResult, MatchConfig, RouteGroup, RouteSignature, group_signatures_parallel,
    group_signatures_parallel_with_matches, group_signatures_with_matches,
};

/// A 3 km run east along latitude 45, bulged north by `peak_deg` across the
/// middle 40% of the route. `jitter` separates otherwise identical rides.
fn route(peak_deg: f64, jitter: f64) -> Vec<GpsPoint> {
    (0..300)
        .map(|i| {
            let t = i as f64 / 299.0;
            let bulge = if (0.3..=0.7).contains(&t) {
                let u = (t - 0.3) / 0.4;
                peak_deg * (u * std::f64::consts::PI).sin()
            } else {
                0.0
            };
            GpsPoint::new(45.0 + bulge + jitter, t * 0.038)
        })
        .collect()
}

fn signature(id: &str, points: &[GpsPoint]) -> RouteSignature {
    RouteSignature::from_points(id, points, &MatchConfig::default()).unwrap()
}

/// The bulge is tuned to land between `min_match_percentage` and the split
/// threshold, so the pair groups on endpoints and then fails verification.
const DETOUR_PEAK_DEG: f64 = 0.0015;

fn direct_group() -> (Vec<RouteSignature>, Vec<RouteGroup>) {
    let config = MatchConfig::default();
    let signatures: Vec<RouteSignature> = (0..3)
        .map(|i| signature(&format!("direct_{i}"), &route(0.0, i as f64 * 0.000_01)))
        .collect();
    let groups = group_signatures_parallel(&signatures, &config);
    assert_eq!(groups.len(), 1, "the three direct rides are one route");
    (signatures, groups)
}

#[test]
fn a_new_ride_that_diverges_in_the_middle_is_split_out() {
    let config = MatchConfig::default();
    let (existing_sigs, existing_groups) = direct_group();

    let new_sigs: Vec<RouteSignature> = (0..2)
        .map(|i| {
            signature(
                &format!("detour_{i}"),
                &route(DETOUR_PEAK_DEG, i as f64 * 0.000_01),
            )
        })
        .collect();

    let result =
        group_incremental_with_matches(&new_sigs, &existing_groups, &existing_sigs, &config);

    let detours: Vec<&RouteGroup> = result
        .groups
        .iter()
        .filter(|g| g.activity_ids.iter().any(|id| id.starts_with("detour_")))
        .collect();

    assert_eq!(detours.len(), 1, "both detour rides land in one group");
    assert!(
        detours[0]
            .activity_ids
            .iter()
            .all(|id| id.starts_with("detour_")),
        "the detour group holds no direct ride: {:?}",
        detours[0].activity_ids
    );
}

#[test]
fn the_pair_groups_before_it_is_split_so_the_split_is_what_separates_them() {
    let config = MatchConfig::default();
    let (existing_sigs, _) = direct_group();

    let mut all = existing_sigs.clone();
    all.push(signature("detour_0", &route(DETOUR_PEAK_DEG, 0.0)));

    let groups = group_signatures_parallel(&all, &config);

    assert_eq!(
        groups.len(),
        1,
        "endpoint matching alone puts the detour in the group, so only \
         verification can take it out again: {groups:?}"
    );
}

#[test]
fn a_settled_group_keeps_its_members_when_nothing_new_touches_it() {
    let config = MatchConfig::default();
    let (existing_sigs, existing_groups) = direct_group();

    let elsewhere: Vec<RouteSignature> = (0..2)
        .map(|i| {
            let points: Vec<GpsPoint> = (0..300)
                .map(|j| {
                    let t = j as f64 / 299.0;
                    GpsPoint::new(48.0 + i as f64 * 0.000_01, t * 0.038)
                })
                .collect();
            signature(&format!("far_{i}"), &points)
        })
        .collect();

    let result =
        group_incremental_with_matches(&elsewhere, &existing_groups, &existing_sigs, &config);

    let settled = result
        .groups
        .iter()
        .find(|g| g.activity_ids.iter().any(|id| id.starts_with("direct_")))
        .expect("the direct group survives");
    assert_eq!(settled.activity_ids.len(), 3);
}

#[test]
fn a_chosen_representative_survives_an_incremental_join_under_a_minted_group_id() {
    let config = MatchConfig::default();
    let mut sigs: Vec<RouteSignature> = (0..3)
        .map(|i| signature(&format!("direct_{i}"), &route(0.0, i as f64 * 0.000_01)))
        .collect();
    sigs.push(signature("chosen", &route(0.0003, 0.0)));
    let mut group = group_signatures_parallel(&sigs, &config).remove(0);
    assert_eq!(
        group.activity_ids.len(),
        4,
        "the chosen ride joins the route"
    );
    group.group_id = "r_9".to_string();
    group.representative_id = "chosen".to_string();

    let new_sigs = vec![signature("direct_9", &route(0.0, 0.000_05))];
    let result = group_incremental_with_matches(&new_sigs, &[group], &sigs, &config);

    let joined = result
        .groups
        .iter()
        .find(|g| g.activity_ids.iter().any(|id| id == "direct_9"))
        .expect("the new ride is grouped");
    assert!(joined.activity_ids.iter().any(|id| id == "chosen"));
    assert_eq!(joined.representative_id, "chosen");
}

fn mixed_batch() -> Vec<RouteSignature> {
    let (mut signatures, _) = direct_group();
    signatures.extend((0..2).map(|i| {
        signature(
            &format!("detour_{i}"),
            &route(DETOUR_PEAK_DEG, i as f64 * 0.000_01),
        )
    }));
    signatures
}

fn assert_detours_split_from_direct_rides(result: &GroupingResult) {
    let detours: Vec<&RouteGroup> = result
        .groups
        .iter()
        .filter(|g| g.activity_ids.iter().any(|id| id.starts_with("detour_")))
        .collect();
    assert_eq!(detours.len(), 1, "both detour rides land in one group");
    assert_eq!(detours[0].activity_ids.len(), 2);
    assert!(
        detours[0]
            .activity_ids
            .iter()
            .all(|id| id.starts_with("detour_")),
        "the detour group holds no direct ride: {:?}",
        detours[0].activity_ids
    );
    assert_eq!(result.groups.len(), 2);
}

#[test]
fn the_parallel_batch_path_splits_a_ride_that_diverges_in_the_middle() {
    let result = group_signatures_parallel_with_matches(&mixed_batch(), &MatchConfig::default());
    assert_detours_split_from_direct_rides(&result);
}

#[test]
fn the_sequential_batch_path_splits_a_ride_that_diverges_in_the_middle() {
    let result = group_signatures_with_matches(&mixed_batch(), &MatchConfig::default());
    assert_detours_split_from_direct_rides(&result);
}

/// Two loops either side of the direct line, each ridden twice, beside three direct rides.
fn two_loops_and_a_direct_route() -> Vec<RouteSignature> {
    let (mut signatures, _) = direct_group();
    for (name, peak) in [("north", DETOUR_PEAK_DEG), ("south", -DETOUR_PEAK_DEG)] {
        signatures.extend(
            (0..2).map(|i| signature(&format!("{name}_{i}"), &route(peak, i as f64 * 0.000_01))),
        );
    }
    signatures
}

/// The rides of each group, sorted, the groups sorted.
fn members_by_group(result: &GroupingResult) -> Vec<Vec<String>> {
    let mut groups: Vec<Vec<String>> = result
        .groups
        .iter()
        .map(|g| {
            let mut ids = g.activity_ids.clone();
            ids.sort();
            ids
        })
        .collect();
    groups.sort();
    groups
}

fn assert_one_group_per_loop(result: &GroupingResult) {
    let ids: Vec<String> = result.groups.iter().map(|g| g.group_id.clone()).collect();
    let mut unique = ids.clone();
    unique.sort();
    unique.dedup();
    assert_eq!(unique.len(), ids.len(), "each part has its own id: {ids:?}");
    assert_eq!(
        members_by_group(result),
        vec![
            vec!["direct_0", "direct_1", "direct_2"],
            vec!["north_0", "north_1"],
            vec!["south_0", "south_1"],
        ],
        "one group per loop, no ride dropped"
    );
}

#[test]
fn the_divergent_side_is_split_again_so_two_loops_do_not_share_a_group() {
    let signatures = two_loops_and_a_direct_route();
    assert_one_group_per_loop(&group_signatures_parallel_with_matches(
        &signatures,
        &MatchConfig::default(),
    ));
    assert_one_group_per_loop(&group_signatures_with_matches(
        &signatures,
        &MatchConfig::default(),
    ));
}

#[test]
fn adding_rides_one_at_a_time_ends_with_one_group_per_loop() {
    let config = MatchConfig::default();
    let all = two_loops_and_a_direct_route();
    let mut held: Vec<RouteSignature> = all[..3].to_vec();
    let mut groups = group_signatures_parallel(&held, &config);
    let mut result = None;
    for next in &all[3..] {
        let r = group_incremental_with_matches(std::slice::from_ref(next), &groups, &held, &config);
        held.push(next.clone());
        groups = r.groups.clone();
        result = Some(r);
    }
    assert_one_group_per_loop(&result.expect("rides were added"));
}

#[test]
fn a_group_already_fused_across_two_loops_parts_when_a_ride_is_added() {
    let config = MatchConfig::default();
    let all = two_loops_and_a_direct_route();
    let mut fused = group_signatures_parallel(&all[..3], &config).remove(0);
    fused.activity_ids = all[..7].iter().map(|s| s.activity_id.clone()).collect();
    fused.custom_name = Some("Ridge loop".to_string());

    let extra = signature("direct_3", &route(0.0, 0.000_04));
    let result = group_incremental_with_matches(&[extra], &[fused], &all[..7], &config);

    assert_eq!(
        members_by_group(&result),
        vec![
            vec!["direct_0", "direct_1", "direct_2", "direct_3"],
            vec!["north_0", "north_1"],
            vec!["south_0", "south_1"],
        ]
    );
}

#[test]
fn members_the_representative_does_not_match_at_all_count_towards_the_split() {
    let config = MatchConfig::default();
    let (mut held, groups) = direct_group();
    // One ride the representative reads below the split threshold, and two on a bulge so far
    // out that it reads no percentage for them at all.
    held.push(signature("detour_0", &route(DETOUR_PEAK_DEG, 0.0)));
    held.extend(
        (0..2).map(|i| signature(&format!("wide_{i}"), &route(0.006, i as f64 * 0.000_01))),
    );
    let mut fused = groups[0].clone();
    fused.activity_ids = held.iter().map(|s| s.activity_id.clone()).collect();

    let extra = signature("direct_3", &route(0.0, 0.000_04));
    let result = group_incremental_with_matches(&[extra], &[fused], &held, &config);

    let direct = result
        .groups
        .iter()
        .find(|g| g.activity_ids.iter().any(|id| id == "direct_0"))
        .expect("the direct rides keep a group");
    let mut direct_ids = direct.activity_ids.clone();
    direct_ids.sort();
    assert_eq!(
        direct_ids,
        vec!["direct_0", "direct_1", "direct_2", "direct_3"],
        "the unmatched rides leave the direct group"
    );
    let total: usize = result.groups.iter().map(|g| g.activity_ids.len()).sum();
    assert_eq!(total, 7, "every ride stays in a group");
}

/// A signature handed out by a loader, counted while it is held.
struct Held {
    signature: RouteSignature,
    live: Arc<AtomicUsize>,
}

impl Borrow<RouteSignature> for Held {
    fn borrow(&self) -> &RouteSignature {
        &self.signature
    }
}

impl Drop for Held {
    fn drop(&mut self) {
        self.live.fetch_sub(1, Ordering::SeqCst);
    }
}

/// One route of `members` direct rides, a quarter of them detours, and two
/// new rides that reach it: one direct and one detour.
fn one_large_route(members: usize) -> (Vec<RouteSignature>, RouteGroup, Vec<RouteSignature>) {
    let config = MatchConfig::default();
    let existing: Vec<RouteSignature> = (0..members)
        .map(|i| {
            let peak = if i % 4 == 3 { DETOUR_PEAK_DEG } else { 0.0 };
            signature(&format!("m_{i:04}"), &route(peak, i as f64 * 0.000_001))
        })
        .collect();
    let mut groups = group_signatures_parallel(&existing, &config);
    assert_eq!(groups.len(), 1, "endpoint matching makes one route of them");
    let group = groups.remove(0);
    let new = vec![
        signature("new_direct", &route(0.0, 0.000_02)),
        signature("new_detour", &route(DETOUR_PEAK_DEG, 0.000_02)),
    ];
    (existing, group, new)
}

/// Groups the new rides into the route through a loader, and returns what
/// it gave and the most signatures the loader had out at once.
fn group_through_loader(
    existing: &[RouteSignature],
    group: &RouteGroup,
    new: &[RouteSignature],
    pool: Option<&rayon::ThreadPool>,
) -> (GroupingResult, usize) {
    let live = Arc::new(AtomicUsize::new(0));
    let peak = AtomicUsize::new(0);
    let store: HashMap<&str, &RouteSignature> = existing
        .iter()
        .map(|s| (s.activity_id.as_str(), s))
        .collect();
    let outlines: Vec<MemberOutline> = existing.iter().map(MemberOutline::of).collect();
    let load = |ids: &[&str]| -> Option<Vec<Held>> {
        let read: Vec<Held> = ids
            .iter()
            .filter_map(|id| store.get(id))
            .map(|s| Held {
                signature: (*s).clone(),
                live: Arc::clone(&live),
            })
            .collect();
        let now = live.fetch_add(read.len(), Ordering::SeqCst) + read.len();
        peak.fetch_max(now, Ordering::SeqCst);
        Some(read)
    };
    let result = group_incremental_with_loader(
        new,
        std::slice::from_ref(group),
        &outlines,
        load,
        &MatchConfig::default(),
        pool,
    )
    .expect("every read succeeds");
    assert_eq!(live.load(Ordering::SeqCst), 0, "every read is dropped");
    (result, peak.load(Ordering::SeqCst))
}

/// The groups and every member's match, in a form two results compare by.
fn outcome(result: &GroupingResult) -> Vec<String> {
    let mut lines: Vec<String> = result
        .groups
        .iter()
        .map(|g| {
            format!(
                "{} rep={} {:?} {:?}",
                g.group_id, g.representative_id, g.activity_ids, g.bounds
            )
        })
        .collect();
    for (group_id, matches) in &result.activity_matches {
        for m in matches {
            lines.push(format!(
                "{group_id} {} {} {:?}",
                m.activity_id, m.match_percentage, m.direction
            ));
        }
    }
    lines.sort();
    lines
}

#[test]
fn grouping_through_a_loader_gives_what_grouping_held_signatures_gives() {
    let (existing, group, new) = one_large_route(40);

    let held = group_incremental_with_matches(
        &new,
        std::slice::from_ref(&group),
        &existing,
        &MatchConfig::default(),
    );
    let (loaded, _) = group_through_loader(&existing, &group, &new, None);

    assert!(
        held.groups.len() > 1,
        "the detours split, so the measurement and split ran: {:?}",
        held.groups
    );
    assert_eq!(outcome(&loaded), outcome(&held));
}

#[test]
fn the_signatures_held_at_once_do_not_rise_with_the_members_of_one_route() {
    let (existing, group, new) = one_large_route(40);
    let (_, small) = group_through_loader(&existing, &group, &new, None);
    let (existing, group, new) = one_large_route(160);
    let (_, large) = group_through_loader(&existing, &group, &new, None);

    assert!(small > 0, "the route's members were read");
    assert!(
        small < 40,
        "a route is never read whole: {small} of 40 held"
    );
    assert_eq!(large, small, "four times the members, the same peak held");
}

/// The most resampled copies alive at once while the new rides are grouped
/// into a route of `members`, on a pool of `workers` threads.
#[cfg(feature = "counters")]
fn prepared_peak_on(members: usize, workers: usize) -> usize {
    let (existing, group, new) = one_large_route(members);
    let pool = rayon::ThreadPoolBuilder::new()
        .num_threads(workers)
        .build()
        .expect("a pool builds");
    tracematch::matching::reset_prepared_peak();
    group_through_loader(&existing, &group, &new, Some(&pool));
    tracematch::matching::prepared_peak()
}

#[cfg(feature = "counters")]
#[test]
fn the_resampled_copies_held_at_once_follow_the_workers_not_the_route() {
    // One worker holds the two new rides' copies and one existing member's.
    let one_small = prepared_peak_on(40, 1);
    let one_large = prepared_peak_on(160, 1);
    assert!(
        one_small <= 3,
        "one worker prepares one existing member at a time: {one_small}"
    );
    assert_eq!(
        one_large, one_small,
        "four times the members, the same peak"
    );

    let four = prepared_peak_on(160, 4);
    assert!(
        four <= 2 + 4,
        "no more existing copies than workers: {four}"
    );
}
