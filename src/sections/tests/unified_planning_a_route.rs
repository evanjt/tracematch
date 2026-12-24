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
        route_only(
            &mut cache,
            POOLED_SPORT,
            id,
            TrackView::from(&track(*lat, *lng)),
            &tun,
        );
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
        TrackView::from(&track(HOME.0, HOME.1)),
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
