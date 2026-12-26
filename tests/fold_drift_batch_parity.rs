//! The lifecycle corpus dripped in its five buckets against the same corpus
//! in one batch, at the detector layer.
//!
//! `scenario_f` in veloqrs measures the same drift through the engine, which
//! adds persistence, an apply and a pool plan to the picture. This runs the
//! fold and the batch directly, so a failure here names the detector and a
//! pass here would have named the engine.

mod shapes;

use std::collections::HashMap;
use tracematch::scenarios::{LifecycleActivity, LifecycleConfig, LifecycleCorpus};
use tracematch::{
    DetectInput, FrequentSection, GpsPoint, SectionConfig, SectionEvidenceCache,
    SectionUpdatePolicy, Tunables, detect_batch, detect_fold, detect_sections,
};

/// Ground, not count: the two paths mint their own ids, so a section is the
/// set of activities that traverse it. Equal counts over different ground
/// would pass a count check and still be two libraries.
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

fn tracks_of(activities: &[&LifecycleActivity]) -> Vec<(String, Vec<GpsPoint>)> {
    activities
        .iter()
        .map(|a| (a.id.clone(), a.gps_points.clone()))
        .collect()
}

/// Drip `buckets` through the cached fold, one call per bucket, and return the
/// final catalogue.
fn drip(
    buckets: &[Vec<(String, Vec<GpsPoint>)>],
    sports: &HashMap<String, String>,
    cfg: &SectionConfig,
) -> Vec<FrequentSection> {
    let mut cache = SectionEvidenceCache::new();
    let mut pool: Vec<(String, Vec<GpsPoint>)> = Vec::new();
    let mut catalogue: Vec<FrequentSection> = Vec::new();

    for bucket in buckets {
        let arriving: Vec<String> = bucket.iter().map(|(id, _)| id.clone()).collect();
        pool.extend(bucket.iter().cloned());
        let new_ids: Vec<&str> = arriving.iter().map(String::as_str).collect();
        catalogue = detect_fold(
            &mut cache,
            &catalogue,
            &DetectInput::new(&pool, sports),
            &new_ids,
            cfg,
            &SectionUpdatePolicy::default(),
            None,
        )
        .unwrap()
        .catalogue;
    }
    catalogue
}

#[test]
#[ignore] // ~2 min in release on the 550-activity corpus. --ignored --release.
fn lifecycle_buckets_converge_to_the_batch() {
    let cfg = SectionConfig::default();
    let corpus = LifecycleCorpus::generate(&LifecycleConfig::default());
    let sports = corpus.sport_map_through_e();

    let buckets = vec![
        tracks_of(&corpus.through_a()),
        tracks_of(&corpus.bucket_b_delta.iter().collect::<Vec<_>>()),
        tracks_of(&[&corpus.bucket_c_single]),
        tracks_of(&corpus.bucket_d_delta.iter().collect::<Vec<_>>()),
        tracks_of(&corpus.bucket_e_delta.iter().collect::<Vec<_>>()),
    ];

    let dripped = drip(&buckets, &sports, &cfg);
    let batch = detect_sections(&corpus.tracks_through_e(), &[], &sports, &cfg);

    for section in &dripped {
        println!(
            "[drip] {} over {} activities, {} points",
            section.id,
            section.activity_ids.len(),
            section.polyline.len()
        );
    }
    for section in &batch {
        println!(
            "[batch] {} over {} activities, {} points",
            section.id,
            section.activity_ids.len(),
            section.polyline.len()
        );
    }

    assert_eq!(
        ground(&dripped),
        ground(&batch),
        "dripped {} sections, batch {}",
        dripped.len(),
        batch.len()
    );
}

/// A library that syncs one ride a day: the last bucket folds one ride per
/// call, in date order, long enough for the memo maps to reach their caps and
/// be swept part way through.
#[test]
#[ignore] // ~5 min in release on the 550-activity corpus. --ignored --release.
fn one_ride_per_fold_converges_to_the_batch() {
    let cfg = SectionConfig::default();
    let policy = SectionUpdatePolicy::default();
    let corpus = LifecycleCorpus::generate(&LifecycleConfig::default());
    let sports = corpus.sport_map_through_e();
    let starts: HashMap<String, i64> = corpus
        .through_e()
        .iter()
        .map(|a| (a.id.clone(), a.start_date_unix))
        .collect();

    let mut pool = tracks_of(&corpus.through_d());
    let ids: Vec<&str> = pool.iter().map(|(id, _)| id.as_str()).collect();
    let mut cache = SectionEvidenceCache::new();
    let mut catalogue = detect_fold(
        &mut cache,
        &[],
        &DetectInput::new(&pool, &sports).with_start_epochs(&starts),
        &ids,
        &cfg,
        &policy,
        None,
    )
    .unwrap()
    .catalogue;
    let mut rides: Vec<&LifecycleActivity> = corpus.bucket_e_delta.iter().collect();
    rides.sort_by_key(|a| a.start_date_unix);
    for ride in rides {
        pool.push((ride.id.clone(), ride.gps_points.clone()));
        catalogue = detect_fold(
            &mut cache,
            &catalogue,
            &DetectInput::new(&pool, &sports).with_start_epochs(&starts),
            &[ride.id.as_str()],
            &cfg,
            &policy,
            None,
        )
        .unwrap()
        .catalogue;
    }

    let batch = detect_batch(
        &DetectInput::new(&pool, &sports).with_start_epochs(&starts),
        &cfg,
        &Tunables::DEFAULT,
    );
    assert_eq!(
        ground(&catalogue),
        ground(&batch.sections),
        "dripped {} sections, batch {}",
        catalogue.len(),
        batch.sections.len()
    );
}

/// Three grounds: a corridor here, a lollipop 120 km east of it and a fork
/// 3° north of both, with one long ride joining the first two. The cluster
/// gap is 50 km, so the ride bridges the corridor and the lollipop into one
/// cluster, and taking it out leaves two.
fn removal_library() -> Vec<(String, Vec<GpsPoint>)> {
    let named = |prefix: &str, tracks: Vec<(String, Vec<GpsPoint>)>| {
        tracks
            .into_iter()
            .map(|(id, pts)| (format!("{prefix}{id}"), pts))
            .collect::<Vec<_>>()
    };
    let mut pool = named("west_", shapes::plain_corridor(5));
    pool.extend(named(
        "east_",
        shapes::shift_east(shapes::lollipop(4), 120_000.0),
    ));
    pool.extend(named(
        "north_",
        shapes::translate_deg(shapes::fork_y(4), 3.0, 0.0),
    ));
    let bridge: Vec<GpsPoint> = (0..=120)
        .map(|km| shapes::to_gps(km as f64 * 1_000.0, 5_000.0))
        .collect();
    pool.push(("bridge".to_string(), bridge));
    pool
}

/// Each cluster as `(members, sections)`, sorted, so two caches cut over the
/// same library compare equal whatever order they hold their clusters in.
fn cluster_shape(cache: &SectionEvidenceCache) -> Vec<(usize, usize)> {
    let mut shape: Vec<(usize, usize)> = cache
        .debug_summary()
        .into_iter()
        .map(|(_, members, _, sections)| (members, sections))
        .collect();
    shape.sort_unstable();
    shape
}

fn fold_all(
    cache: &mut SectionEvidenceCache,
    existing: &[FrequentSection],
    pool: &[(String, Vec<GpsPoint>)],
    new_ids: &[&str],
    cfg: &SectionConfig,
) -> Vec<FrequentSection> {
    let sports = shapes::pooled(pool);
    detect_fold(
        cache,
        existing,
        &DetectInput::new(pool, &sports),
        new_ids,
        cfg,
        &SectionUpdatePolicy::default(),
        None,
    )
    .unwrap()
    .catalogue
}

/// SplitMix64, so the draws are the same on every machine.
fn draw(state: &mut u64) -> u64 {
    *state = state.wrapping_add(0x9E37_79B9_7F4A_7C15);
    let mut z = *state;
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^ (z >> 31)
}

/// Scenario: a folded library loses one activity, which may be the one ride
/// that joined two grounds into one cluster.
///
/// Expected behaviour: taking it out of the cache and folding with nothing
/// new gives the catalogue a batch over the library without it gives, and
/// the cache's clusters are the ones a cold fold of that library cuts.
#[test]
fn removing_one_activity_then_folding_equals_the_batch_without_it() {
    let cfg = SectionConfig::default();
    let library = removal_library();
    let all_ids: Vec<&str> = library.iter().map(|(id, _)| id.as_str()).collect();

    let mut gone: Vec<String> = vec!["bridge".to_string()];
    let mut state = 0x5EED_u64;
    for _ in 0..4 {
        let at = (draw(&mut state) % library.len() as u64) as usize;
        gone.push(library[at].0.clone());
    }

    for id in &gone {
        let mut cache = SectionEvidenceCache::new();
        let held = fold_all(&mut cache, &[], &library, &all_ids, &cfg);
        let clusters_before = cache.debug_summary().len();

        assert!(cache.remove_activity(id), "{id}: the cache folded it");
        assert!(
            cache.dirty_clusters() > 0 || cache.debug_summary().len() < clusters_before,
            "{id}: the ground it left is owed a cut"
        );
        let rest: Vec<(String, Vec<GpsPoint>)> = library
            .iter()
            .filter(|(other, _)| other != id)
            .cloned()
            .collect();
        let folded = fold_all(&mut cache, &held, &rest, &[], &cfg);
        assert_eq!(
            cache.dirty_clusters(),
            0,
            "{id}: the fold paid what it owed"
        );

        let sports = shapes::pooled(&rest);
        let batch = detect_batch(&DetectInput::new(&rest, &sports), &cfg, &Tunables::DEFAULT);
        assert_eq!(
            ground(&folded),
            ground(&batch.sections),
            "{id}: removed then folded {} sections, batch {}",
            folded.len(),
            batch.sections.len()
        );
        assert!(
            folded.iter().all(|s| !s.activity_ids.contains(id)),
            "{id}: no section still names it"
        );

        let rest_ids: Vec<&str> = rest.iter().map(|(id, _)| id.as_str()).collect();
        let mut cold = SectionEvidenceCache::new();
        fold_all(&mut cold, &[], &rest, &rest_ids, &cfg);
        assert_eq!(
            cluster_shape(&cache),
            cluster_shape(&cold),
            "{id}: the clusters left are the ones a cold fold cuts"
        );
        if id == "bridge" {
            assert_eq!(
                cache.debug_summary().len(),
                clusters_before + 1,
                "taking the bridge out splits its cluster in two"
            );
        }
    }
}

/// Scenario: a folded activity's track is replaced under the same id, by one
/// that runs somewhere else, and the cache is told before the fold that reads
/// the new track.
///
/// Expected behaviour: the fold that takes the id as new gives the batch over
/// the library holding the new track: nothing the cache kept for the old
/// points is read for the new ones.
#[test]
fn a_replaced_track_folded_again_equals_the_batch_over_the_new_one() {
    let cfg = SectionConfig::default();
    let library = removal_library();
    let all_ids: Vec<&str> = library.iter().map(|(id, _)| id.as_str()).collect();
    let mut cache = SectionEvidenceCache::new();
    let held = fold_all(&mut cache, &[], &library, &all_ids, &cfg);

    // The corridor ride now runs the lollipop: same id, other points.
    let moved = "west_cor_0";
    let replacement = library
        .iter()
        .find(|(id, _)| id == "east_lolli_0")
        .map(|(_, pts)| pts.clone())
        .unwrap();
    let replaced: Vec<(String, Vec<GpsPoint>)> = library
        .iter()
        .map(|(id, pts)| {
            let pts = if id == moved {
                replacement.clone()
            } else {
                pts.clone()
            };
            (id.clone(), pts)
        })
        .collect();

    assert!(cache.remove_activity(moved));
    let folded = fold_all(&mut cache, &held, &replaced, &[moved], &cfg);

    let sports = shapes::pooled(&replaced);
    let batch = detect_batch(
        &DetectInput::new(&replaced, &sports),
        &cfg,
        &Tunables::DEFAULT,
    );
    assert_eq!(
        ground(&folded),
        ground(&batch.sections),
        "replaced then folded {} sections, batch {}",
        folded.len(),
        batch.sections.len()
    );
}

/// Scenario: every activity on one ground leaves the library, one at a time,
/// with no fold between the removals.
///
/// Expected behaviour: the fold that follows gives the catalogue a batch over
/// the library without them gives: nothing is left on that ground, and the
/// cache owes no cut once it has run.
#[test]
fn removing_a_whole_ground_before_a_fold_equals_the_batch_without_it() {
    let cfg = SectionConfig::default();
    let library = removal_library();
    let all_ids: Vec<&str> = library.iter().map(|(id, _)| id.as_str()).collect();
    let mut cache = SectionEvidenceCache::new();
    let held = fold_all(&mut cache, &[], &library, &all_ids, &cfg);
    assert!(
        held.iter()
            .any(|s| s.activity_ids.iter().any(|id| id.starts_with("north_"))),
        "the north ground holds a section before the removals"
    );

    for (id, _) in library.iter().filter(|(id, _)| id.starts_with("north_")) {
        assert!(cache.remove_activity(id), "{id}: the cache folded it");
    }
    assert!(cache.dirty_clusters() > 0, "the emptied ground owes a cut");

    let rest: Vec<(String, Vec<GpsPoint>)> = library
        .iter()
        .filter(|(id, _)| !id.starts_with("north_"))
        .cloned()
        .collect();
    let folded = fold_all(&mut cache, &held, &rest, &[], &cfg);
    assert_eq!(cache.dirty_clusters(), 0, "the fold paid what it owed");

    let sports = shapes::pooled(&rest);
    let batch = detect_batch(&DetectInput::new(&rest, &sports), &cfg, &Tunables::DEFAULT);
    assert_eq!(
        ground(&folded),
        ground(&batch.sections),
        "removed then folded {} sections, batch {}",
        folded.len(),
        batch.sections.len()
    );
}
