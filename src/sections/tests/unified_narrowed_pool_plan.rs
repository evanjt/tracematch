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
        route_only(&mut probe, sport, id, TrackView::from(pts), &tun);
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
        let seconds: Vec<&[u32]> = pool.iter().map(|_| &[] as &[u32]).collect();
        let new_refs: Vec<&str> = pool.iter().map(|(id, _)| id.as_str()).collect();

        let mut cache = SectionEvidenceCache::new();
        let folded = detect_fold(
            &mut cache,
            &[],
            &DetectInput::new(&pool, &sport_types).with_seconds(&seconds),
            &new_refs,
            &SectionConfig::default(),
            &SectionUpdatePolicy::default(),
            Some(&mut |_, _, _| ControlFlow::Continue(())),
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
        let warm_seconds: Vec<&[u32]> = warm_pool.iter().map(|_| &[] as &[u32]).collect();
        let _ = detect_fold(
            &mut cache.clone(),
            &folded.catalogue,
            &DetectInput::new(&warm_pool, &sport_types).with_seconds(&warm_seconds),
            &[new_id.as_str()],
            &SectionConfig::default(),
            &SectionUpdatePolicy::default(),
            Some(&mut |_, _, _| ControlFlow::Continue(())),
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
