use super::*;
use crate::sections::identity::{resample_by_arc, resample_by_arc_timed, resampled_len};
use std::cell::Cell;

/// A point `east_m` east and `north_m` north of a fixed origin.
fn at_m(east_m: f64, north_m: f64) -> GpsPoint {
    let lat0 = 46.5_f64;
    GpsPoint::new(
        lat0 + north_m / 111_132.0,
        6.6 + east_m / (111_320.0 * lat0.to_radians().cos()),
    )
}

/// A 1 km line running east, `north_m` north of the origin, a point every 10 m.
fn east_line(north_m: f64) -> Vec<GpsPoint> {
    (0..=100)
        .map(|k| at_m(f64::from(k) * 10.0, north_m))
        .collect()
}

fn ride(id: &str, points: Vec<GpsPoint>) -> PoolTrack {
    let seconds = (0..points.len()).map(|k| k as f64 * 2.0).collect();
    PoolTrack {
        id: id.to_string(),
        sport: "Ride".to_string(),
        points,
        seconds,
        start_epoch: None,
    }
}

fn unlimited() -> DetectRuntime {
    DetectRuntime::Light(LightRuntime::new(usize::MAX))
}

fn kept(
    runtime: &DetectRuntime,
    new: PoolTrack,
    candidates: Vec<PoolTrack>,
) -> Result<Vec<String>, PoolRefused> {
    detect_over_pool(new, candidates, runtime, &SectionConfig::default()).map(|d| d.pool)
}

/// Scenario: a new ride and candidates whose bounds lie 1 km, just inside
/// the light pool's reach and just beyond it, to the north.
/// Expected behaviour: the light runtime keeps the two inside its reach and
/// never the one beyond it; the full runtime keeps all three.
#[test]
fn a_candidate_beyond_the_reach_is_not_kept() {
    let reach = LIGHT_POOL_REACH_M;
    let candidates = || {
        vec![
            ride("near", east_line(1_000.0)),
            ride("inside", east_line(reach - 100.0)),
            ride("beyond", east_line(reach + 200.0)),
        ]
    };
    let new = || ride("new", east_line(0.0));

    assert_eq!(
        kept(&unlimited(), new(), candidates()).unwrap(),
        vec!["new", "near", "inside"]
    );
    assert_eq!(
        kept(&DetectRuntime::Full, new(), candidates()).unwrap(),
        vec!["new", "near", "inside", "beyond"]
    );
}

/// Scenario: the candidates the caller reads include the new activity itself,
/// as a store's bounds query does once the activity is saved.
/// Expected behaviour: it is in the pool once.
#[test]
fn the_new_track_is_pooled_once() {
    let pool = kept(
        &unlimited(),
        ride("new", east_line(0.0)),
        vec![ride("new", east_line(0.0)), ride("near", east_line(50.0))],
    )
    .unwrap();
    assert_eq!(pool, vec!["new", "near"]);
}

/// Scenario: ten candidates of 101 points each, every one inside the reach,
/// read one at a time against a cap of 450 pool points with no thinning.
/// Expected behaviour: the fourth candidate would take the pool to 505 points,
/// so the run is refused there, before detecting, having read four candidates
/// and no more.
#[test]
fn a_pool_over_its_cap_is_refused_before_the_rest_is_read() {
    let pulled = Cell::new(0usize);
    let candidates = (0..10).map(|k| {
        pulled.set(pulled.get() + 1);
        ride(&format!("c{k}"), east_line(f64::from(k) * 20.0))
    });
    let runtime = DetectRuntime::Light(LightRuntime::new(450));

    let refused = detect_over_pool(
        ride("new", east_line(0.0)),
        candidates,
        &runtime,
        &SectionConfig::default(),
    )
    .err()
    .expect("a pool of 1,111 points is over a cap of 450");

    assert_eq!(
        refused,
        PoolRefused {
            cap_points: 450,
            points: 404,
            read: 4,
        }
    );
    assert_eq!(pulled.get(), 4, "candidates read past the refusal");
}

/// Scenario: a cap below the new track's own points at the thinning step.
/// Expected behaviour: refused before a candidate is read and before any
/// track is thinned, and the points it names are the thinned count.
#[test]
fn a_new_track_over_the_cap_is_refused_before_anything_is_read() {
    let pulled = Cell::new(0usize);
    let candidates = (0..3).map(|k| {
        pulled.set(pulled.get() + 1);
        ride(&format!("c{k}"), east_line(f64::from(k) * 20.0))
    });
    let runtime = DetectRuntime::Light(LightRuntime::new(10).with_thin_step(50.0));

    let refused = detect_over_pool(
        ride("new", east_line(0.0)),
        candidates,
        &runtime,
        &SectionConfig::default(),
    )
    .err()
    .expect("a 1 km track at 50 m holds 21 points, over a cap of 10");

    assert_eq!(
        refused,
        PoolRefused {
            cap_points: 10,
            points: 0,
            read: 0,
        }
    );
    assert_eq!(pulled.get(), 0);
}

/// Scenario: a pool of 1,010 points at full resolution, thinned to 50 m,
/// against a cap of 300.
/// Expected behaviour: the cap counts the thinned points, so the pool fits
/// and is detected over, and the points it reports are the thinned total.
#[test]
fn the_cap_counts_the_points_the_detector_is_handed() {
    let runtime = DetectRuntime::Light(LightRuntime::new(300).with_thin_step(50.0));
    let candidates: Vec<PoolTrack> = (1..10)
        .map(|k| ride(&format!("c{k}"), east_line(f64::from(k) * 20.0)))
        .collect();
    let thinned: usize = std::iter::once(east_line(0.0))
        .chain(candidates.iter().map(|c| c.points.clone()))
        .map(|p| resample_by_arc(&p, 50.0).len())
        .sum();

    let detection = detect_over_pool(
        ride("new", east_line(0.0)),
        candidates,
        &runtime,
        &SectionConfig::default(),
    )
    .expect("thinned, the pool fits its cap");

    assert_eq!(detection.points, thinned);
    assert!(thinned <= 300, "thinned to {thinned}");
}

/// Scenario: ten rides over one shared kilometre, run through the full
/// runtime and through the light runtime with an unlimited cap, against
/// `detect_batch` over the same tracks with the default tunables.
/// Expected behaviour: all three give the same sections, by ground and line.
#[test]
fn the_runtimes_at_their_limits_are_the_batch() {
    let tracks: Vec<PoolTrack> = (0..10)
        .map(|k| ride(&format!("r{k}"), east_line(f64::from(k % 3) * 5.0)))
        .collect();
    let plain: Vec<(String, Vec<GpsPoint>)> = tracks
        .iter()
        .map(|t| (t.id.clone(), t.points.clone()))
        .collect();
    let seconds: Vec<&[f64]> = tracks.iter().map(|t| t.seconds.as_slice()).collect();
    let sports: HashMap<String, String> = tracks
        .iter()
        .map(|t| (t.id.clone(), t.sport.clone()))
        .collect();
    let config = SectionConfig::default();
    let batch = detect_batch(
        &DetectInput::new(&plain, &sports).with_seconds(&seconds),
        &config,
        &Tunables::DEFAULT,
    );
    assert!(
        !batch.sections.is_empty(),
        "the shared kilometre is a section"
    );

    for runtime in [DetectRuntime::Full, unlimited()] {
        let mut rest = tracks.clone();
        let new = rest.remove(0);
        let got = detect_over_pool(new, rest, &runtime, &config).unwrap();
        let lines = |d: &Detection| -> Vec<(Vec<String>, Vec<GpsPoint>)> {
            d.sections
                .iter()
                .map(|s| (s.activity_ids.clone(), s.polyline.clone()))
                .collect()
        };
        assert_eq!(lines(&got.detection), lines(&batch), "{runtime:?}");
    }
}

/// Scenario: lines with uneven spacing, a repeated vertex, one point, none,
/// and a step that is not positive.
/// Expected behaviour: the timed resample yields the very points the plain
/// one does, its seconds run parallel to them, and the counted length is the
/// resampled length, so the cap never disagrees with the thinning it checks.
#[test]
fn the_timed_resample_and_its_count_follow_the_plain_one() {
    let uneven: Vec<GpsPoint> = [0.0, 3.0, 3.0, 40.0, 41.0, 140.0, 141.5, 300.0]
        .iter()
        .map(|&m| at_m(m, m * 0.3))
        .collect();
    let lines = [
        uneven,
        east_line(0.0),
        vec![at_m(0.0, 0.0)],
        Vec::new(),
        vec![at_m(0.0, 0.0), at_m(0.0, 0.0)],
    ];
    for line in &lines {
        let seconds: Vec<f64> = (0..line.len()).map(|k| k as f64 * 3.0).collect();
        for step in [7.0, 33.0, 50.0, 1_000.0, 0.0, -1.0] {
            let plain = resample_by_arc(line, step);
            let (points, secs) = resample_by_arc_timed(line, &seconds, step);
            assert_eq!(points, plain, "step {step}");
            assert_eq!(secs.len(), points.len(), "step {step}");
            assert_eq!(resampled_len(line, step), plain.len(), "step {step}");
            assert!(secs.windows(2).all(|w| w[0] <= w[1]), "seconds run back");
            let (_, none) = resample_by_arc_timed(line, &[], step);
            assert!(none.is_empty() || line.is_empty());
        }
    }
}

/// Scenario: ten rides over one kilometre, all started within the same hour,
/// handed to the full runtime once with their start times and once without.
/// Expected behaviour: with them the rides are one occasion and the support
/// floor draws nothing, as the batch given the same start times does; without
/// them each ride is its own occasion and the kilometre is a section.
#[test]
fn start_times_reach_the_detector() {
    let rides = |with_start: bool| -> Vec<PoolTrack> {
        (0..10)
            .map(|k| PoolTrack {
                start_epoch: with_start.then_some(1_000_000 + i64::from(k) * 60),
                ..ride(&format!("r{k}"), east_line(f64::from(k % 3) * 5.0))
            })
            .collect()
    };
    let sections = |with_start: bool| {
        let mut rest = rides(with_start);
        let new = rest.remove(0);
        detect_over_pool(new, rest, &DetectRuntime::Full, &SectionConfig::default())
            .unwrap()
            .detection
            .sections
            .len()
    };
    assert_eq!(sections(true), 0, "one occasion is under the floor");
    assert!(sections(false) > 0, "ten occasions draw the kilometre");
}
