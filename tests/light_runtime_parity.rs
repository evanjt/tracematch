//! The light runtime at its limit against the fold, on the public GeoLife
//! corpus: a pool that holds the whole cluster, at full resolution, says what
//! the fold says.
//!
//! `fold_drift_batch_parity.rs` holds the batch to the fold on a synthetic
//! corpus. This holds the light entry to the fold on real GPS, so a failure
//! here names the entry (its pool, its projection, its side tables) and not
//! the batch.
//!
//! Run: `scripts/fetch_geolife.sh && cargo test --release --features public-corpus \
//!       --test light_runtime_parity`
#![cfg(feature = "public-corpus")]

mod bitwise;
mod geolife_corpus;

use std::collections::BTreeSet;

use bitwise::fold;
use tracematch::sections::{
    DetectRuntime, LightRuntime, POOLED_SPORT, PoolTrack, bbox_of, cluster_projection_lat,
    detect_over_pool, pool_for_fold,
};
use tracematch::{FrequentSection, SectionConfig, SectionEvidenceCache, Tunables};

/// Ground, not count: a section is the set of activities that traverse it.
fn ground<'a>(sections: impl IntoIterator<Item = &'a FrequentSection>) -> Vec<Vec<String>> {
    let mut all: Vec<Vec<String>> = sections
        .into_iter()
        .map(|s| {
            let mut ids = s.activity_ids.clone();
            ids.sort();
            ids
        })
        .collect();
    all.sort();
    all
}

/// Scenario: the busiest GeoLife logger folded cold up to its newest
/// activity, then that activity folded in. Beside it, the light runtime is
/// handed the newest activity and every member of the cluster it joins, with
/// a reach that keeps them all, no thinning, no cap short of the pool, and
/// the cluster's projection latitude.
/// Expected behaviour: the light pool is the cluster, and its sections are
/// the fold's sections on that cluster, by ground.
#[test]
fn the_light_runtime_over_the_whole_cluster_is_the_fold() {
    let c = geolife_corpus::load_busiest();
    let config = SectionConfig::default();
    let split = c.tracks.len() - 1;
    let head_ids: Vec<&str> = c.tracks[..split]
        .iter()
        .map(|(id, _)| id.as_str())
        .collect();
    let (new_id, new_track) = &c.tracks[split];

    let mut cache = SectionEvidenceCache::new();
    let cold = fold(&mut cache, &[], &c.tracks[..split], &head_ids, &c, &config);
    let cluster: BTreeSet<String> = pool_for_fold(
        &cache.cluster_footprints(POOLED_SPORT),
        &[(new_id.clone(), bbox_of(new_track))],
    );
    assert!(cluster.len() > 2, "the newest activity joins a cluster");
    let after = fold(
        &mut cache,
        &cold,
        &c.tracks,
        &[new_id.as_str()],
        &c,
        &config,
    );

    let members = || {
        c.tracks
            .iter()
            .filter(|(id, _)| cluster.contains(id))
            .map(|(id, points)| PoolTrack {
                id: id.clone(),
                sport: c.sports[id].clone(),
                points: points.clone(),
                seconds: c.seconds.get(id).cloned().unwrap_or_default(),
                start_epoch: c.starts.get(id).copied(),
            })
    };
    let lat = cluster_projection_lat(
        c.tracks
            .iter()
            .filter(|(id, _)| cluster.contains(id))
            .map(|(_, points)| points.as_slice()),
        &Tunables::DEFAULT,
    );
    let new = members().find(|t| &t.id == new_id).expect("the new member");
    let runtime = DetectRuntime::Light(
        LightRuntime::new(usize::MAX)
            .with_reach(1.0e7)
            .with_projection_lat(lat),
    );

    let light = detect_over_pool(new, members(), &runtime, &config).expect("no cap");

    let pool: BTreeSet<String> = light.pool.iter().cloned().collect();
    assert_eq!(pool, cluster, "the pool is the cluster");
    let on_cluster = after
        .iter()
        .filter(|s| s.activity_ids.iter().all(|id| cluster.contains(id)));
    let full = ground(on_cluster);
    assert!(
        full.iter().any(|g| g.contains(new_id)),
        "the fold puts the newest activity on a section"
    );
    assert_eq!(
        ground(&light.detection.sections),
        full,
        "light {} sections, fold {} on the cluster",
        light.detection.sections.len(),
        full.len()
    );
}
