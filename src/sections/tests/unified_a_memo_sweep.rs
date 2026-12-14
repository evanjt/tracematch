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
    let mut catalogue = detect_fold(
        &mut cache,
        &[],
        &DetectInput::new(&pool, &sports).with_start_epochs(&starts),
        &ids,
        &config,
        &policy,
        None,
    )
    .unwrap()
    .catalogue;
    for (k, ride) in all[split..].iter().enumerate() {
        if k == 3 {
            bring_the_sweep_forward(&mut cache);
        }
        pool.push(ride.clone());
        catalogue = detect_fold(
            &mut cache,
            &catalogue,
            &DetectInput::new(&pool, &sports).with_start_epochs(&starts),
            &[ride.0.as_str()],
            &config,
            &policy,
            None,
        )
        .unwrap()
        .catalogue;
    }

    let cold = detect_batch(
        &DetectInput::new(&pool, &sports).with_start_epochs(&starts),
        &config,
        &Tunables::DEFAULT,
    );
    assert_eq!(
        ground(&catalogue),
        ground(&cold.sections),
        "folded {} sections, cold {}",
        catalogue.len(),
        cold.sections.len()
    );
}
