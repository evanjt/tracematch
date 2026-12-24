//! What adding one activity costs a process that starts with nothing loaded.
//!
//! Scenario: a short-lived process with a small memory ceiling is handed one
//! new activity. It holds no evidence cache, no coverage grid and no track:
//! it decodes the persisted cache, loads the tracks the fold asks for, and
//! folds. `drip_budget` measures the same add in a process that already holds
//! all three, which is a different cost.
//!
//! Three readings per add, each over the same cache state:
//! - warm: the running cache with its grids, the whole pool resident. The
//!   window holds the fold alone, with no cold fold inside it.
//! - fresh, cluster pool: the cache decoded from its persisted bytes, then
//!   only the tracks `pool_for_fold` names, copied inside the window.
//! - fresh, overlap pool: the same, with the pool cut further to the members
//!   whose own bounds overlap the new track's. Its catalogue is compared with
//!   the warm one, since a narrower pool is only usable if nothing moves.
//!
//! A measurement, not a gate: it asserts only that the cluster pool gives the
//! warm catalogue, and prints the rest.
//!
//! Run: `cargo test --release --features real-corpus --test fresh_process_add_measure -- --ignored --nocapture --test-threads=1`
//! `MEASURE_ADDS` sets how many of the newest activities are added, 50 unset.

#![cfg(feature = "real-corpus")]

mod bitwise;
mod corpus;

use std::collections::{BTreeSet, HashMap};
use std::time::Instant;

use bitwise::baseline;
use bitwise::{Corpus, catalogue_digest, enrichment_digest, fold};
use tracematch::sections::{
    DetectInput, FrequentSection, POOLED_SPORT, bbox_of, detect_fold, pool_for_fold,
};
use tracematch::{GpsPoint, SectionConfig, SectionEvidenceCache, SectionUpdatePolicy};

const CORPUS: &str = "fullcorpus";
const MB: f64 = 1024.0 * 1024.0;

type Bbox = (f64, f64, f64, f64);

fn overlaps(a: Bbox, b: Bbox) -> bool {
    a.0 <= b.1 && b.0 <= a.1 && a.2 <= b.3 && b.2 <= a.3
}

struct Fresh {
    tracks: usize,
    points: usize,
    decoded_bytes: u64,
    peak_bytes: u64,
    ms: u64,
    digests: Option<(u64, u64)>,
}

/// Decode the cache, copy the wanted tracks and fold, all inside one window.
fn fresh_add(
    blob: &[u8],
    existing: &[FrequentSection],
    wanted: &BTreeSet<String>,
    pool: &[(String, Vec<GpsPoint>)],
    new_id: &str,
    c: &Corpus,
    config: &SectionConfig,
) -> Fresh {
    let window = baseline::anchor_peak();
    let t = Instant::now();
    let mut cache: SectionEvidenceCache = rmp_serde::from_slice(blob).expect("cache decodes");
    let decoded_bytes = window.rise_bytes();
    let existing: Vec<FrequentSection> = existing.to_vec();
    let tracks: Vec<(String, Vec<GpsPoint>)> = pool
        .iter()
        .filter(|(id, _)| wanted.contains(id))
        .cloned()
        .collect();
    let seconds: Vec<Vec<u32>> = tracks
        .iter()
        .map(|(id, _)| c.seconds.get(id).cloned().unwrap_or_default())
        .collect();
    let view: Vec<&[u32]> = seconds.iter().map(Vec::as_slice).collect();
    let points = tracks.iter().map(|(_, t)| t.len()).sum();
    let folded = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        detect_fold(
            &mut cache,
            &existing,
            &DetectInput::new(&tracks, &c.sports)
                .with_seconds(&view)
                .with_start_epochs(&c.starts),
            &[new_id],
            config,
            &SectionUpdatePolicy::default(),
            None,
        )
        .ok()
        .map(|f| f.catalogue)
    }))
    .ok()
    .flatten();
    let ms = t.elapsed().as_millis() as u64;
    let peak_bytes = window.rise_bytes();
    Fresh {
        tracks: tracks.len(),
        points,
        decoded_bytes,
        peak_bytes,
        ms,
        digests: folded.map(|s| (catalogue_digest(&s), enrichment_digest(&s))),
    }
}

fn summary(name: &str, values: &[f64], unit: &str) {
    let mut sorted = values.to_vec();
    sorted.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let at = |q: usize| sorted[(sorted.len() * q / 100).min(sorted.len() - 1)];
    println!(
        "{name}: min {:.1}, median {:.1}, p95 {:.1}, max {:.1} {unit}",
        sorted[0],
        at(50),
        at(95),
        sorted[sorted.len() - 1]
    );
}

#[test]
#[ignore = "measurement"]
fn one_add_in_a_process_that_starts_empty() {
    let adds: usize = std::env::var("MEASURE_ADDS")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(50);
    let (tracks, starts, seconds) = corpus::load_tracks(CORPUS, 1000);
    let c = bitwise::single_sport(tracks, starts, seconds);
    let config = SectionConfig::default();
    let total_points: usize = c.tracks.iter().map(|(_, t)| t.len()).sum();
    println!("corpus: {} tracks, {total_points} points", c.tracks.len());

    let split = c.tracks.len() - adds;
    let head_ids: Vec<&str> = c.tracks[..split]
        .iter()
        .map(|(id, _)| id.as_str())
        .collect();
    let mut cache = SectionEvidenceCache::new();
    let mut catalogue = fold(&mut cache, &[], &c.tracks[..split], &head_ids, &c, &config);
    println!("cold {split} activities: {} sections", catalogue.len());
    let clusters = cache.cluster_footprints(POOLED_SPORT);
    let mut sizes: Vec<usize> = clusters.iter().map(|f| f.member_ids.len()).collect();
    sizes.sort_unstable_by(|a, b| b.cmp(a));
    println!(
        "clusters: {}, largest {:?}",
        sizes.len(),
        &sizes[..sizes.len().min(8)]
    );

    let bounds: HashMap<String, Bbox> = c
        .tracks
        .iter()
        .map(|(id, pts)| (id.clone(), bbox_of(pts)))
        .collect();

    let mut blob_mb = Vec::new();
    let mut warm_mb = Vec::new();
    let mut warm_ms = Vec::new();
    let mut cluster_tracks = Vec::new();
    let mut cluster_track_mb = Vec::new();
    let mut cluster_decoded_mb = Vec::new();
    let mut cluster_mb = Vec::new();
    let mut cluster_ms = Vec::new();
    let mut overlap_tracks = Vec::new();
    let mut overlap_mb = Vec::new();
    let mut overlap_same = 0usize;
    let mut overlap_failed = 0usize;

    println!(
        "add  new_pts  blob_MB | warm_MB warm_ms | cluster: tracks pts_MB decoded_MB peak_MB ms | overlap: tracks peak_MB same"
    );
    for i in 0..adds {
        let pool = &c.tracks[..split + i + 1];
        let (new_id, new_pts) = &c.tracks[split + i];
        let new_bbox = bounds[new_id];

        let blob = rmp_serde::to_vec_named(&cache).expect("cache encodes");
        let footprints = cache.cluster_footprints(POOLED_SPORT);
        let wanted = pool_for_fold(&footprints, &[(new_id.clone(), new_bbox)]);
        let near: BTreeSet<String> = wanted
            .iter()
            .filter(|id| *id == new_id || overlaps(bounds[*id], new_bbox))
            .cloned()
            .collect();
        let before = catalogue.clone();

        let cluster = fresh_add(&blob, &before, &wanted, pool, new_id, &c, &config);
        let overlap = fresh_add(&blob, &before, &near, pool, new_id, &c, &config);

        let existing = before.clone();
        let window = baseline::anchor_peak();
        let t = Instant::now();
        catalogue = fold(&mut cache, &existing, pool, &[new_id.as_str()], &c, &config);
        let w_ms = t.elapsed().as_millis() as u64;
        let w_bytes = window.rise_bytes();
        drop(window);
        let reference = (catalogue_digest(&catalogue), enrichment_digest(&catalogue));

        assert_eq!(
            cluster.digests,
            Some(reference),
            "add {i}: the cluster pool gave another catalogue than the whole pool"
        );
        let same = overlap.digests == Some(reference);
        overlap_same += same as usize;
        overlap_failed += overlap.digests.is_none() as usize;

        // 24 bytes a point, and 8 more for a timed one.
        let track_bytes = cluster.points * 24
            + pool
                .iter()
                .filter(|(id, _)| wanted.contains(id))
                .map(|(id, _)| c.seconds.get(id).map_or(0, |s| s.len() * 8))
                .sum::<usize>();
        println!(
            "{i:3}  {:7}  {:7.1} | {:7.1} {:7} | {:6} {:6.1} {:10.1} {:7.1} {:6} | {:6} {:7.1} {}",
            new_pts.len(),
            blob.len() as f64 / MB,
            w_bytes as f64 / MB,
            w_ms,
            cluster.tracks,
            track_bytes as f64 / MB,
            cluster.decoded_bytes as f64 / MB,
            cluster.peak_bytes as f64 / MB,
            cluster.ms,
            overlap.tracks,
            overlap.peak_bytes as f64 / MB,
            if same { "yes" } else { "no" },
        );
        blob_mb.push(blob.len() as f64 / MB);
        warm_mb.push(w_bytes as f64 / MB);
        warm_ms.push(w_ms as f64);
        cluster_tracks.push(cluster.tracks as f64);
        cluster_track_mb.push(track_bytes as f64 / MB);
        cluster_decoded_mb.push(cluster.decoded_bytes as f64 / MB);
        cluster_mb.push(cluster.peak_bytes as f64 / MB);
        cluster_ms.push(cluster.ms as f64);
        overlap_tracks.push(overlap.tracks as f64);
        overlap_mb.push(overlap.peak_bytes as f64 / MB);
    }

    println!();
    summary(
        "persisted cache, named msgpack before deflate",
        &blob_mb,
        "MB",
    );
    summary("warm add, fold alone, heap rise", &warm_mb, "MB");
    summary("warm add, fold alone", &warm_ms, "ms");
    summary("fresh, cluster pool: tracks read", &cluster_tracks, "");
    summary("fresh, cluster pool: track bytes", &cluster_track_mb, "MB");
    summary(
        "fresh, cluster pool: decoded cache",
        &cluster_decoded_mb,
        "MB",
    );
    summary("fresh, cluster pool: heap peak", &cluster_mb, "MB");
    summary(
        "fresh, cluster pool: decode, copy and fold",
        &cluster_ms,
        "ms",
    );
    summary("fresh, overlap pool: tracks read", &overlap_tracks, "");
    summary("fresh, overlap pool: heap peak", &overlap_mb, "MB");
    println!(
        "fresh, overlap pool: {overlap_same} of {adds} adds gave the whole-pool catalogue, {overlap_failed} did not fold"
    );
}
