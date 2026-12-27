//! Executable contracts for the unified section detector.
//!
//! Each test pins a rule or a locked invariant of the algorithm
//! (`src/sections/unified.rs`) on deterministic synthetic ground, so a
//! behaviour change that breaks a ruling fails CI instead of waiting for
//! a corpus review. The assumption register mapping v1 failure modes to
//! these tests lives in `tests/ASSUMPTIONS.md`.

mod shapes;

use std::collections::HashMap;
use tracematch::geo_utils::haversine_distance;
use tracematch::sections::GROUND_TOL_M;
use tracematch::{
    BoundaryReason, DetectInput, Direction, FrequentSection, GpsPoint, PreparedLine, SectionConfig,
    SectionEvidenceCache, SectionPortion, SectionUpdatePolicy, Tunables, detect_batch, detect_fold,
    detect_sections, shares_ground,
};

type Tracks = Vec<(String, Vec<GpsPoint>)>;

fn config() -> SectionConfig {
    SectionConfig::default()
}

fn detect(tracks: &[(String, Vec<GpsPoint>)]) -> Vec<FrequentSection> {
    detect_sections(tracks, &[], &shapes::pooled(tracks), &config())
}

// ------------------------------------------------------------- helpers

fn min_dist(p: &GpsPoint, line: &[GpsPoint]) -> f64 {
    line.iter()
        .map(|q| haversine_distance(p, q))
        .fold(f64::INFINITY, f64::min)
}

/// Share of `samples` lying within `tol` of any section polyline.
fn coverage(samples: &[GpsPoint], sections: &[FrequentSection], tol: f64) -> f64 {
    if samples.is_empty() {
        return 0.0;
    }
    let hit = samples
        .iter()
        .filter(|p| sections.iter().any(|s| min_dist(p, &s.polyline) < tol))
        .count();
    hit as f64 / samples.len() as f64
}

/// Share of a polyline's points that revisit ground the same polyline
/// already covered (index gap > 15, within 20 m, same elevation level).
/// Single-passed real traces stay near zero; a laps-included cut does
/// not. The elevation guard mirrors the detector's pass rule so hairpin
/// legs stacked in plan do not read as re-passes.
fn self_overlap_frac(polyline: &[GpsPoint]) -> f64 {
    if polyline.len() < 20 {
        return 0.0;
    }
    let mut overlapping = 0usize;
    let mut total = 0usize;
    for i in (0..polyline.len()).step_by(3) {
        total += 1;
        let p = &polyline[i];
        let near = polyline.iter().enumerate().any(|(j, q)| {
            if (j as i64 - i as i64).abs() <= 15 || haversine_distance(p, q) >= 20.0 {
                return false;
            }
            match (p.elevation, q.elevation) {
                (Some(a), Some(b)) => (a - b).abs() < 15.0,
                _ => true,
            }
        });
        if near {
            overlapping += 1;
        }
    }
    overlapping as f64 / total.max(1) as f64
}

/// One line per section on stderr: visible only when a test fails.
fn dump(sections: &[FrequentSection]) {
    for s in sections {
        let a = s.polyline.first().map(|p| (p.latitude, p.longitude));
        eprintln!(
            "  {}  {:.0} m  visits {}  rep {}  anchor {:?}",
            s.id, s.distance_meters, s.visit_count, s.representative_activity_id, a
        );
    }
}

fn metre_samples(waypoints: &[(f64, f64)], step: f64) -> Vec<GpsPoint> {
    let dense = shapes::densify(waypoints);
    let stride = (step / shapes::SPACING_M).round().max(1.0) as usize;
    dense
        .iter()
        .step_by(stride)
        .map(|&(x, y)| shapes::to_gps(x, y))
        .collect()
}

/// Invariants that hold for every catalogue on every shape:
/// real-trace geometry (rule 5), single-passed geometry, and
/// corridor-disjointness at the backoff tolerance (rule 6).
fn assert_catalogue_invariants(tracks: &[(String, Vec<GpsPoint>)], sections: &[FrequentSection]) {
    let by_id: HashMap<&str, &Vec<GpsPoint>> =
        tracks.iter().map(|(id, pts)| (id.as_str(), pts)).collect();
    for s in sections {
        assert!(!s.polyline.is_empty(), "{}: empty polyline", s.id);
        assert!(s.distance_meters > 0.0, "{}: no length", s.id);
        let rep = by_id
            .get(s.representative_activity_id.as_str())
            .unwrap_or_else(|| panic!("{}: representative not an input track", s.id));
        let worst = s
            .polyline
            .iter()
            .map(|p| min_dist(p, rep))
            .fold(0.0, f64::max);
        assert!(
            worst < 25.0,
            "{}: polyline strays {:.0} m from its representative trace, geometry must be a real single cutout, never synthesised",
            s.id,
            worst
        );
        let so = self_overlap_frac(&s.polyline);
        assert!(
            so < 0.25,
            "{}: self-overlap {:.2}, geometry must be single-passed",
            s.id,
            so
        );
    }
    for a in sections {
        for b in sections {
            if a.id == b.id {
                continue;
            }
            // Corridor-disjointness binds per population: two lines on
            // the same ground are a duplicate only when they carry the
            // same users. A distinct population's parallel path, the
            // other bank of a river, is its own corridor.
            let shared_acts = a
                .activity_ids
                .iter()
                .filter(|x| b.activity_ids.contains(x))
                .count();
            if 2 * shared_acts < a.activity_ids.len().min(b.activity_ids.len()) {
                continue;
            }
            let within = a
                .polyline
                .iter()
                .filter(|p| min_dist(p, &b.polyline) < 100.0)
                .count() as f64
                / a.polyline.len().max(1) as f64;
            assert!(
                within < 0.6,
                "{} vs {}: {:.0}% shared corridor, represented ground must be trimmed, not re-emitted",
                a.id,
                b.id,
                within * 100.0
            );
        }
    }
}

/// Order-insensitive catalogue identity: everything that defines the
/// catalogue as a pure function of the activity set.
fn normalise(sections: &[FrequentSection]) -> String {
    let mut rows: Vec<String> = sections
        .iter()
        .map(|s| {
            let coords: Vec<(i64, i64)> = s
                .polyline
                .iter()
                .map(|p| {
                    (
                        (p.latitude * 1e6).round() as i64,
                        (p.longitude * 1e6).round() as i64,
                    )
                })
                .collect();
            let mut acts = s.activity_ids.clone();
            acts.sort();
            acts.dedup();
            format!(
                "{}|{}|{}|{}|{:.0}|{:?}",
                s.id,
                s.representative_activity_id,
                s.visit_count,
                acts.join(","),
                s.distance_meters,
                coords
            )
        })
        .collect();
    rows.sort();
    rows.join("\n")
}

// ------------------------------------------------- rule 4: boundaries

#[test]
fn oval_and_stem_split_at_the_usage_change() {
    // Scenario: stem to an oval, three laps, stem home. The stem is
    // passed twice per outing, the oval three times.
    // Expected behaviour: the pass-class change at the entrance is the
    // boundary; the oval's geometry is one lap, never three.
    let tracks = shapes::oval_stem(6);
    let sections = detect(&tracks);
    assert_catalogue_invariants(&tracks, &sections);
    assert_eq!(sections.len(), 2, "expected stem + oval");

    let centre = shapes::to_gps(800.0, 0.0);
    let on_oval = |s: &FrequentSection| {
        let mid: f64 = s
            .polyline
            .iter()
            .map(|p| haversine_distance(p, &centre))
            .sum::<f64>()
            / s.polyline.len() as f64;
        (140.0..260.0).contains(&mid)
    };
    let oval = sections.iter().find(|s| on_oval(s)).expect("oval section");
    assert!(
        (900.0..1600.0).contains(&oval.distance_meters),
        "oval length {:.0} m should be one lap (~1250 m)",
        oval.distance_meters
    );
    let stem = sections.iter().find(|s| !on_oval(s)).expect("stem section");
    assert!(
        (400.0..850.0).contains(&stem.distance_meters),
        "stem length {:.0} m should be one pass (~600 m)",
        stem.distance_meters
    );

    let stem_mid = shapes::to_gps(300.0, 0.0);
    let oval_east = shapes::to_gps(1000.0, 0.0);
    for s in &sections {
        let both =
            min_dist(&stem_mid, &s.polyline) < 100.0 && min_dist(&oval_east, &s.polyline) < 100.0;
        assert!(!both, "{}: spans the stem-oval boundary", s.id);
    }
}

#[test]
fn lollipop_splits_at_the_mouth() {
    // Stick passed twice per outing, head once: the mouth is a visible
    // usage boundary and the stick's geometry is one pass, not two.
    let tracks = shapes::lollipop(6);
    let sections = detect(&tracks);
    assert_catalogue_invariants(&tracks, &sections);
    assert_eq!(sections.len(), 2, "expected stick + head");

    let centre = shapes::to_gps(950.0, 0.0);
    // The joint snap may extend the head a few points down the stick to
    // close the mouth seam, so the head is the section MOSTLY on the
    // circle, not entirely on it.
    let head = sections
        .iter()
        .find(|s| {
            let on_circle = s
                .polyline
                .iter()
                .filter(|p| (90.0..230.0).contains(&haversine_distance(p, &centre)))
                .count();
            on_circle * 10 >= s.polyline.len() * 7
        })
        .expect("head section");
    assert!((650.0..1250.0).contains(&head.distance_meters));
    let stick = sections.iter().find(|s| s.id != head.id).unwrap();
    assert!(
        (500.0..1000.0).contains(&stick.distance_meters),
        "stick length {:.0} m should be one pass (~800 m)",
        stick.distance_meters
    );
}

#[test]
fn chain_members_share_one_reference_and_meet_exactly() {
    // Rule 7: the stick and head tile one physical line and every
    // outing covers both, so both sections must cut their geometry
    // from the same activity and their joint must be a shared trace
    // point, never splices from different days with an offset seam.
    let tracks = shapes::lollipop(6);
    let sections = detect(&tracks);
    assert_catalogue_invariants(&tracks, &sections);
    assert_eq!(sections.len(), 2, "expected stick + head");
    assert_eq!(
        sections[0].representative_activity_id, sections[1].representative_activity_id,
        "chain members must share one covering reference"
    );
    let ends = |s: &FrequentSection| [*s.polyline.first().unwrap(), *s.polyline.last().unwrap()];
    let joint = ends(&sections[0])
        .iter()
        .flat_map(|a| ends(&sections[1]).map(|b| haversine_distance(a, &b)))
        .fold(f64::INFINITY, f64::min);
    assert!(
        joint < 0.5,
        "joint gap {joint:.1} m, chain joints must meet on a shared trace point"
    );
}

// ----------------------------------- v1 assumption: whole-track pooling

#[test]
fn deviation_emerges_from_unique_outings() {
    // Eight globally distinct activities share only one straight. v1
    // pooled whole activities, so shared portions inside unique rides
    // never surfaced. The straight must emerge on its own.
    let tracks = shapes::deviation_straight(8);
    let sections = detect(&tracks);
    assert_catalogue_invariants(&tracks, &sections);
    assert!(!sections.is_empty(), "shared straight must emerge");
    assert!(sections.len() <= 2, "one corridor, got {}", sections.len());
    let straight = metre_samples(&[(50.0, 0.0), (1150.0, 0.0)], 50.0);
    assert!(
        coverage(&straight, &sections, 120.0) >= 0.8,
        "straight under-covered"
    );
    for s in &sections {
        for p in s.polyline.iter().step_by(5) {
            let x_ok = min_dist(p, &metre_samples(&[(-300.0, 0.0), (1500.0, 0.0)], 25.0)) < 350.0;
            assert!(
                x_ok,
                "{}: section ground far from the shared straight",
                s.id
            );
        }
    }
}

// ------------------------------- rules 5+6: real geometry, never merged

#[test]
fn usage_cliff_ends_the_busy_corridor() {
    // Scenario: ten outings share a corridor; three continue past its
    // end for another 1.5 km while seven disperse on unique exits. No
    // turnaround, no shared third corridor, the visible reason the
    // busy section ends is that most of its traffic stops there.
    // Expected behaviour: no section spans the cliff; the busy stretch
    // keeps its own honest visit count and any quiet-tail section
    // carries only its minority's.
    let tracks = shapes::cliff_tail(10, 4);
    let sections = detect(&tracks);
    dump(&sections);
    assert_catalogue_invariants(&tracks, &sections);
    assert!(!sections.is_empty());
    assert_majority_rendered(&tracks, &sections);

    let busy_core = metre_samples(&[(200.0, 0.0), (1300.0, 0.0)], 10.0);
    let quiet_deep = metre_samples(&[(1900.0, 0.0), (2900.0, 0.0)], 10.0);
    assert!(
        coverage(&busy_core, &sections, 100.0) >= 0.8,
        "the busy corridor must surface"
    );
    assert!(
        coverage(&quiet_deep, &sections, 100.0) >= 0.8,
        "the minority tail is real repeated ground and must surface on its own"
    );
    for s in &sections {
        let in_busy = busy_core.iter().any(|p| min_dist(p, &s.polyline) < 100.0);
        let in_quiet = quiet_deep.iter().any(|p| min_dist(p, &s.polyline) < 100.0);
        assert!(
            !(in_busy && in_quiet),
            "{}: spans the usage cliff ({} visits)",
            s.id,
            s.visit_count
        );
        if in_busy {
            assert!(
                s.visit_count >= 9,
                "{}: busy section under-counted ({} visits)",
                s.id,
                s.visit_count
            );
        }
        if in_quiet {
            assert!(
                s.visit_count <= 5,
                "{}: quiet tail inherited the corridor's visits ({})",
                s.id,
                s.visit_count
            );
        }
    }
}

#[test]
fn scattered_traffic_is_still_one_corridor() {
    // Scenario: twelve outings ride one corridor, each drifting across
    // a lane band 110 m wide, so any single evidence cell records only
    // the subset whose lane crossed it, and two outings can run further
    // apart than the ground tolerance.
    // Expected behaviour: per-cell count noise is not a usage boundary,
    // so the corridor ground stays covered by a section. A member counts
    // only where its pass stays on the drawn line end to end, so the
    // visit count is the outings that rode that lane, not the band.
    let tracks = shapes::scattered_corridor(12);
    let sections = detect(&tracks);
    dump(&sections);
    assert_catalogue_invariants(&tracks, &sections);

    let spine = metre_samples(&[(100.0, 0.0), (2800.0, 0.0)], 10.0);
    assert!(
        coverage(&spine, &sections, 90.0) >= 0.9,
        "scattered corridor ground must survive whole (coverage {:.0}%)",
        coverage(&spine, &sections, 90.0) * 100.0
    );
    let tol = tracematch::sections::GROUND_TOL_M;
    for s in &sections {
        for p in &s.activity_portions {
            let track = &tracks
                .iter()
                .find(|(id, _)| *id == p.activity_id)
                .unwrap()
                .1;
            let pass = &track[p.start_index as usize..p.end_index as usize];
            assert!(
                s.polyline.iter().all(|q| min_dist(q, pass) <= tol),
                "{}: {}'s pass leaves part of the line unridden",
                s.id,
                p.activity_id
            );
            let off = pass
                .iter()
                .filter(|q| min_dist(q, &s.polyline) > tol)
                .count();
            assert!(
                off <= tracematch::sections::TRACK_GAP_POINTS,
                "{}: {} points of {}'s pass run off the line",
                s.id,
                off,
                p.activity_id
            );
        }
    }
}

#[test]
fn corridor_no_one_runs_end_to_end_is_still_covered() {
    // Scenario: a 4 km valley corridor where every outing covers only
    // its own 1.5 km window, joining and leaving at its own points.
    // Interior traffic is 8-14 tracks and only ever changes by one
    // track at a join, so no boundary fires and the ground is one
    // corridor, while the longest single pass spans barely a third.
    // Expected behaviour: a section draws one real pass, so the
    // corridor is covered by a chain of honest single-pass sections.
    // Ground a section owns but cannot draw must re-enter the
    // candidate pool, not vanish behind the one rendered line.
    let tracks = shapes::sliding_corridor(24);
    let sections = detect(&tracks);
    dump(&sections);
    assert_catalogue_invariants(&tracks, &sections);

    let interior = metre_samples(&[(800.0, 0.0), (3200.0, 0.0)], 40.0);
    let cov = coverage(&interior, &sections, 90.0);
    assert!(
        cov >= 0.9,
        "busy interior must stay covered by the section chain (coverage {:.0}%)",
        cov * 100.0
    );
}

/// Activities whose own track runs `line` end to end: every point of the
/// line lies within the ground tolerance of the track.
fn runs_whole<'a>(line: &[GpsPoint], tracks: &'a [(String, Vec<GpsPoint>)]) -> Vec<&'a str> {
    tracks
        .iter()
        .filter(|(_, pts)| {
            line.iter()
                .all(|p| min_dist(p, pts) <= tracematch::sections::GROUND_TOL_M)
        })
        .map(|(id, _)| id.as_str())
        .collect()
}

#[test]
fn every_drawn_line_is_run_whole_by_the_support_floor() {
    // Scenario: the sliding corridor again, where each outing covers its
    // own 1.5 km window, so a line drawn from one outing's whole window
    // is run end to end by that outing alone.
    // Expected behaviour: a section draws only the stretch of its pass
    // that the support floor of outings runs end to end, and the ground
    // beyond re-enters the queue, so the chain still covers the
    // interior.
    let tracks = shapes::sliding_corridor(24);
    let sections = detect(&tracks);
    dump(&sections);
    assert_catalogue_invariants(&tracks, &sections);
    assert!(!sections.is_empty(), "the corridor surfaced nothing");
    for s in &sections {
        let whole = runs_whole(&s.polyline, &tracks);
        assert!(
            whole.len() >= config().min_activities as usize,
            "{}: its {:.0} m line is run end to end only by {:?}",
            s.id,
            s.distance_meters,
            whole
        );
    }
    let interior = metre_samples(&[(800.0, 0.0), (3200.0, 0.0)], 40.0);
    let cov = coverage(&interior, &sections, 90.0);
    assert!(
        cov >= 0.9,
        "the trimmed chain must still cover the interior (coverage {:.0}%)",
        cov * 100.0
    );
}

#[test]
fn a_corridor_every_outing_runs_whole_draws_its_full_length() {
    // Scenario: every outing rides the whole corridor.
    // Expected behaviour: no stretch is short of riders, so nothing is
    // trimmed and one section spans the corridor.
    let tracks = shapes::plain_corridor(6);
    let sections = detect(&tracks);
    dump(&sections);
    assert_catalogue_invariants(&tracks, &sections);
    assert_eq!(sections.len(), 1, "the corridor must stay one section");
    let spine = metre_samples(&[(-80.0, 0.0), (880.0, 0.0)], 10.0);
    assert!(
        coverage(&spine, &sections, 30.0) >= 0.98,
        "the drawn line was trimmed short of the ground everyone runs"
    );
    assert_eq!(runs_whole(&sections[0].polyline, &tracks).len(), 6);
}

#[test]
fn a_crossing_pass_hands_the_line_to_one_the_riders_run_whole() {
    // Scenario: four outings ride one corridor out and back, and a fifth
    // crosses it and runs 100 m of it on the way.
    // Expected behaviour: the crossing pass is run whole by nobody over a
    // section's length, so the line is drawn from a pass the four run end
    // to end, and the corridor is one section rather than pieces.
    let tracks = shapes::doubled_back_corridor(4);
    let sections = detect(&tracks);
    dump(&sections);
    assert_catalogue_invariants(&tracks, &sections);
    assert_eq!(sections.len(), 1, "the corridor must surface one section");
    let s = &sections[0];
    let whole = runs_whole(&s.polyline, &tracks);
    assert!(
        whole.len() >= 4 && !whole.contains(&"cross"),
        "the line must be run end to end by the four, got {whole:?}"
    );
    assert!(
        s.distance_meters >= 800.0,
        "the line must span the shared corridor, got {:.0} m",
        s.distance_meters
    );
}

#[cfg(feature = "synthetic")]
#[test]
fn riders_whose_every_pass_folds_draw_a_stretch_they_share() {
    // Scenario: a generated library where the four riders of one corridor
    // each lap it in a single folded pass, and the only pass that is one
    // traversal is a 312 m strand of a fifth activity that no one else
    // runs.
    // Expected behaviour: the strand is no section's line. The line is
    // the longest fold-free stretch of a folded pass that the floor of
    // riders runs end to end, so the corridor still has its section.
    use tracematch::scenarios::{LifecycleConfig, LifecycleCorpus};
    let corpus = LifecycleCorpus::generate(&LifecycleConfig {
        origin: GpsPoint::with_elevation(47.37, 8.55, 410.0),
        seed: 0xC0FFEE,
        bucket_a_count: 14,
        bucket_b_delta_count: 0,
        bucket_d_delta_count: 3,
        bucket_e_delta_count: 0,
        ..LifecycleConfig::default()
    });
    let tracks: Tracks = corpus
        .bucket_a
        .iter()
        .map(|a| (a.id.clone(), a.gps_points.clone()))
        .collect();
    let epochs: HashMap<String, i64> = corpus
        .bucket_a
        .iter()
        .map(|a| (a.id.clone(), a.start_date_unix))
        .collect();
    let sections = detect_batch(
        &DetectInput::new(&tracks, &shapes::pooled(&tracks)).with_start_epochs(&epochs),
        &config(),
        &Tunables::DEFAULT,
    )
    .sections;
    dump(&sections);
    assert!(!sections.is_empty(), "the lapped corridor surfaced nothing");
    for s in &sections {
        let whole = runs_whole(&s.polyline, &tracks);
        assert!(
            whole.len() >= config().min_activities as usize,
            "{}: its {:.0} m line is run end to end only by {:?}",
            s.id,
            s.distance_meters,
            whole
        );
    }
}

#[test]
fn a_stretch_two_outings_share_briefly_draws_nothing() {
    // Scenario: two outings share 300 m of ground and part on either
    // side.
    // Expected behaviour: two traversals sit under the floor a 300 m
    // stretch needs, so no section is drawn.
    let tracks = shapes::brief_share();
    let sections = detect(&tracks);
    dump(&sections);
    assert!(sections.is_empty(), "a brief share minted a section");
}

#[test]
fn displaced_render_does_not_pinch_the_parallel_street() {
    // Scenario: a busy street and a quieter parallel street 180 m
    // away, plus three outings that swap across for the middle stretch.
    // The swap portions run unbroken through the busy street's capture
    // ring, so its longest pass walks the quiet street's middle while
    // the drawn line stays on the busy street (rule B).
    // Expected behaviour: ground is occupied by the line a section
    // SHOWS. The quiet street keeps its whole extent, its middle must
    // not back off against a line nobody sees.
    let tracks = shapes::parallel_street(16, 5, 3);
    let sections = detect(&tracks);
    dump(&sections);
    assert_catalogue_invariants(&tracks, &sections);
    assert_majority_rendered(&tracks, &sections);

    let busy_mid = metre_samples(&[(200.0, 0.0), (1400.0, 0.0)], 10.0);
    let quiet_mid = metre_samples(&[(700.0, 180.0), (900.0, 180.0)], 10.0);
    assert!(
        coverage(&busy_mid, &sections, 60.0) >= 0.8,
        "the busy street must surface"
    );
    assert!(
        coverage(&quiet_mid, &sections, 60.0) >= 0.8,
        "quiet street's middle backed off against unrendered ground (coverage {:.0}%)",
        coverage(&quiet_mid, &sections, 60.0) * 100.0
    );
}

#[test]
fn minority_braid_strand_stays_off_the_body() {
    // Scenario: fourteen outings run one body; five swap onto a strand
    // 180 m north for the middle stretch. The strand is real minority
    // ground; the body keeps the majority everywhere.
    // Expected behaviour: no emitted line mixes the two, a body
    // section stays on the body with the majority's count, and any
    // strand section carries only its minority's.
    let tracks = shapes::minority_braid(14, 5);
    let sections = detect(&tracks);
    dump(&sections);
    assert_catalogue_invariants(&tracks, &sections);
    assert_majority_rendered(&tracks, &sections);

    let body_mid = metre_samples(&[(550.0, 0.0), (1250.0, 0.0)], 10.0);
    let strand_mid = metre_samples(&[(550.0, 180.0), (1250.0, 180.0)], 10.0);
    assert!(
        coverage(&body_mid, &sections, 100.0) >= 0.8,
        "the body must surface"
    );
    for s in &sections {
        let on_body = body_mid.iter().any(|p| min_dist(p, &s.polyline) < 60.0);
        let on_strand = strand_mid.iter().any(|p| min_dist(p, &s.polyline) < 60.0);
        assert!(
            !(on_body && on_strand),
            "{}: one line walks both braid strands",
            s.id
        );
        if on_strand {
            assert!(
                s.visit_count <= 6,
                "{}: minority strand inherited the body's visits ({})",
                s.id,
                s.visit_count
            );
        }
        if on_body {
            assert!(
                s.visit_count >= 9,
                "{}: body section under-counted ({} visits)",
                s.id,
                s.visit_count
            );
        }
    }
}

/// Every rendered point must lie on ground that at least half the
/// section's own contributors traverse: the drawn line is where the
/// majority went, never a minority variant or a private tail.
///
/// Both sides count distinct tracks. `visit_count` counts passes, so an
/// out-and-back circuit would put twice the traversals against the same
/// population and read every faithful line as minority ground.
fn assert_majority_rendered(tracks: &[(String, Vec<GpsPoint>)], sections: &[FrequentSection]) {
    for s in sections {
        // Support comes from the section's OWN contributors. Counting the whole
        // corpus lets a displaced line borrow passers-by on a parallel street and
        // clear a bar set by its own, much smaller, population.
        let own: Vec<&Vec<GpsPoint>> = tracks
            .iter()
            .filter(|(id, _)| s.activity_ids.contains(id))
            .map(|(_, pts)| pts)
            .collect();
        assert_eq!(
            own.len(),
            s.activity_ids.len(),
            "{}: {} of {} contributors are not in the corpus, so support cannot be counted",
            s.id,
            own.len(),
            s.activity_ids.len()
        );
        let contributors = own.len();
        assert!(contributors > 0, "{}: no contributors", s.id);

        let mut low = 0usize;
        let mut total = 0usize;
        for p in s.polyline.iter().step_by(5) {
            total += 1;
            let sup = own
                .iter()
                .filter(|pts| pts.iter().any(|q| haversine_distance(p, q) < 50.0))
                .count();
            if (sup as f64) < 0.5 * contributors as f64 {
                low += 1;
            }
        }
        assert!(
            low * 10 <= total,
            "{}: {}/{} rendered points sit on minority ground ({} contributors)",
            s.id,
            low,
            total,
            contributors
        );
    }
}

/// Guards the helper above: the bar is set by the section's own contributors,
/// so a line on ground none of them travelled must fail even where the wider
/// corpus is dense. A corpus-wide support count would pass this.
#[test]
#[should_panic(expected = "rendered points sit on minority ground")]
fn majority_bar_ignores_non_contributor_traffic() {
    let tracks = shapes::parallel_street(16, 5, 3);
    let sections = detect(&tracks);
    let busiest = sections
        .iter()
        .max_by_key(|s| s.activity_ids.len())
        .expect("a section on the busy street");
    let closest_approach = |t: &(String, Vec<GpsPoint>)| {
        t.1.iter()
            .map(|q| min_dist(q, &busiest.polyline))
            .fold(f64::INFINITY, f64::min)
    };
    let stranger = tracks
        .iter()
        .max_by(|a, b| closest_approach(a).total_cmp(&closest_approach(b)))
        .expect("a track");
    assert!(
        closest_approach(stranger) > 50.0,
        "fixture no longer has a track off the busy street"
    );

    let mut borrowed = busiest.clone();
    borrowed.activity_ids = vec![stranger.0.clone()];
    assert_majority_rendered(&tracks, &[borrowed]);
}

#[test]
fn short_strand_fragment_does_not_bend_the_line() {
    // Scenario: fourteen outings on one busy line; five swap onto a
    // 200 m variant strand mid-way, real minority evidence, but far
    // too short to ever be a section of its own.
    // Expected behaviour: the fragment is not absorbed into the busy
    // sections around it, no rendered line leaves the majority path,
    // and no extent quietly carries the strand's ground.
    let tracks = shapes::short_strand(14, 5);
    let sections = detect(&tracks);
    dump(&sections);
    assert_catalogue_invariants(&tracks, &sections);

    let body_mid = metre_samples(&[(400.0, 0.0), (720.0, 0.0)], 10.0);
    assert!(
        coverage(&body_mid, &sections, 100.0) >= 0.8,
        "the body must surface"
    );
    let strand_mid = metre_samples(&[(540.0, 120.0), (580.0, 120.0)], 10.0);
    for s in &sections {
        let on_strand = strand_mid.iter().any(|p| min_dist(p, &s.polyline) < 60.0);
        assert!(
            !on_strand,
            "{}: rendered line walks the minority strand",
            s.id
        );
    }
    assert_majority_rendered(&tracks, &sections);
}

#[test]
fn braid_variants_read_as_real_lines_not_a_midline() {
    // Two lanes 30 m apart, every outing rides both. Whatever extent is
    // emitted, its points must lie on one real lane at a time, a
    // consensus midline (~15 m from both) is the banned v1 geometry.
    let tracks = shapes::parallel_variants(6, 30.0);
    let sections = detect(&tracks);
    dump(&sections);
    assert_catalogue_invariants(&tracks, &sections);
    assert!(!sections.is_empty());
    let lane_a = metre_samples(&[(0.0, -30.0), (0.0, 730.0)], 5.0);
    let lane_b = metre_samples(&[(30.0, -30.0), (30.0, 730.0)], 5.0);
    for s in &sections {
        let on_lane = s
            .polyline
            .iter()
            .filter(|p| min_dist(p, &lane_a).min(min_dist(p, &lane_b)) < 9.0)
            .count() as f64
            / s.polyline.len() as f64;
        assert!(
            on_lane >= 0.85,
            "{}: only {:.0}% of points sit on a real lane",
            s.id,
            on_lane * 100.0
        );
    }
}

#[test]
fn separated_variants_stay_distinct_ground() {
    // The same circuit with the lanes 180 m apart: both lines are real,
    // visible ground. They may emit as one circuit or two lines, but
    // never as an averaged midline and never with a bank missing.
    let tracks = shapes::parallel_variants(6, 180.0);
    let sections = detect(&tracks);
    dump(&sections);
    assert_catalogue_invariants(&tracks, &sections);
    assert!((1..=2).contains(&sections.len()), "got {}", sections.len());
    let lane_a = metre_samples(&[(0.0, -30.0), (0.0, 730.0)], 5.0);
    let lane_b = metre_samples(&[(180.0, -30.0), (180.0, 730.0)], 5.0);
    let links = metre_samples(&[(-20.0, 700.0), (200.0, 700.0)], 5.0)
        .into_iter()
        .chain(metre_samples(&[(200.0, 0.0), (-20.0, 0.0)], 5.0))
        .collect::<Vec<_>>();
    assert!(coverage(&lane_a, &sections, 100.0) >= 0.6, "west lane lost");
    assert!(coverage(&lane_b, &sections, 100.0) >= 0.6, "east lane lost");
    for s in &sections {
        let real = s
            .polyline
            .iter()
            .filter(|p| {
                min_dist(p, &lane_a)
                    .min(min_dist(p, &lane_b))
                    .min(min_dist(p, &links))
                    < 12.0
            })
            .count() as f64
            / s.polyline.len() as f64;
        assert!(
            real >= 0.85,
            "{}: {:.0}% of points off every real line, midline geometry",
            s.id,
            real * 100.0
        );
    }
}

// ------------------------------------- rule 1: elevation-aware passes

#[test]
fn switchback_climb_survives_as_one_section() {
    // Hairpin legs 30 m apart in plan revisit coarse cells, but at
    // elevation levels 25 m apart, beyond the 15 m tolerance, so the
    // single-pass walk must not cut the climb into legs.
    let tracks = shapes::switchback_climb(6);
    let sections = detect(&tracks);
    dump(&sections);
    assert_catalogue_invariants(&tracks, &sections);
    let climb_samples: Vec<GpsPoint> = (0..8)
        .flat_map(|leg| {
            let y = 30.0 * leg as f64 + 15.0;
            (0..=3).map(move |k| shapes::to_gps(50.0 * k as f64, y))
        })
        .collect();
    let climb = sections
        .iter()
        .find(|s| {
            let c = climb_samples
                .iter()
                .filter(|p| min_dist(p, &s.polyline) < 100.0)
                .count() as f64
                / climb_samples.len() as f64;
            c >= 0.7
        })
        .expect("switchback climb missing from the catalogue");
    assert!(
        climb.distance_meters >= 1000.0,
        "climb cut down to {:.0} m, legs must not fragment",
        climb.distance_meters
    );
}

// --------------------------------- rule 3+5: floors and fork boundaries

#[test]
fn grid_city_respects_floors_and_forks() {
    // Eight staircase commutes across a street grid. Minority branches
    // sit below their floors, so they are not section-worthy and their
    // fork boundaries dissolve: the corridor follows the through-flow
    // and its geometry is one real commute. What must hold: the shared
    // terminal blocks are represented, once-visited streets never
    // appear, and the count stays sane for eight overlapping routes.
    let tracks = shapes::grid_city();
    let sections = detect(&tracks);
    dump(&sections);
    assert_catalogue_invariants(&tracks, &sections);
    assert!(
        (1..=6).contains(&sections.len()),
        "got {} sections",
        sections.len()
    );

    let covered = [
        shapes::to_gps(125.0, 0.0),   // start block, all eight routes
        shapes::to_gps(750.0, 690.0), // NE funnel block, all eight routes
    ];
    for p in &covered {
        assert!(
            sections.iter().any(|s| min_dist(p, &s.polyline) < 130.0),
            "shared terminal ground missing from the catalogue"
        );
    }
    // The guard is the matching corridor half-width (one evidence
    // cell): quiet ground is IN a section when a line runs within its
    // corridor. Remainder re-queue surfaces the 3-visit bottom-street
    // continuation, whose honest end may stop one ring short of the
    // quiet stretch, outside the corridor, but nearer than padding
    // would allow.
    let silent = [
        shapes::to_gps(625.0, 0.0),   // 1 visit: never hot ground
        shapes::to_gps(250.0, 625.0), // 1 visit
    ];
    for p in &silent {
        assert!(
            sections.iter().all(|s| min_dist(p, &s.polyline) > 100.0),
            "once-visited ground appeared in a section"
        );
    }
}

// ------------------------------------------- occasions: support floor

#[test]
fn one_trip_ground_is_not_a_section() {
    // Scenario: the same corridor walked twice, once as a single
    // weekend trip (two recordings 25 h apart), once as a fortnightly
    // habit. The evidence is identical; only the calendar differs.
    // Expected behaviour: a trip's files chain into one occasion and
    // one occasion is not repetition; the habit is.
    use tracematch::{DetectInput, Tunables, detect_batch};
    let tracks = shapes::plain_corridor(2);
    let detect_at = |epochs: &[(&str, i64)]| {
        let map: HashMap<String, i64> = epochs.iter().map(|&(id, e)| (id.to_string(), e)).collect();
        detect_batch(
            &DetectInput::new(&tracks, &shapes::pooled(&tracks)).with_start_epochs(&map),
            &config(),
            &Tunables::DEFAULT,
        )
        .sections
    };
    const DAY: i64 = 86_400;

    let trip = detect_at(&[("cor_0", 0), ("cor_1", 25 * 3600)]);
    assert!(
        trip.is_empty(),
        "one trip minted a section: {:?}",
        trip.iter().map(|s| &s.id).collect::<Vec<_>>()
    );

    let habit = detect_at(&[("cor_0", 0), ("cor_1", 14 * DAY)]);
    assert_eq!(habit.len(), 1, "the fortnightly habit must surface");
    assert_eq!(habit[0].visit_count, 2, "visits stay real traversals");

    let undated = detect(&tracks);
    assert_eq!(undated.len(), 1, "dateless corpora keep activity counting");
}

#[test]
fn a_daily_habit_is_repetition_but_one_stay_is_not() {
    // Scenario: the same corridor walked every day. Ten days of it is
    // routine (the days stretch past one stay); six days of it is a
    // holiday's jogging loop, one visit to a place, however many
    // recordings the stay produced. Day gaps cannot draw this line
    // (trip days and commute days are both ~24 h apart); the span can.
    use tracematch::{DetectInput, Tunables, detect_batch};
    const DAY: i64 = 86_400;
    let habit = shapes::plain_corridor(10);
    let map: HashMap<String, i64> = (0..10)
        .map(|i| (format!("cor_{}", i), i as i64 * DAY))
        .collect();
    let out = detect_batch(
        &DetectInput::new(&habit, &shapes::pooled(&habit)).with_start_epochs(&map),
        &config(),
        &Tunables::DEFAULT,
    )
    .sections;
    assert_eq!(out.len(), 1, "a daily habit must surface");
    assert_eq!(out[0].visit_count, 10);

    let stay = shapes::plain_corridor(6);
    let map: HashMap<String, i64> = (0..6)
        .map(|i| (format!("cor_{}", i), i as i64 * DAY))
        .collect();
    let out = detect_batch(
        &DetectInput::new(&stay, &shapes::pooled(&stay)).with_start_epochs(&map),
        &config(),
        &Tunables::DEFAULT,
    )
    .sections;
    assert!(
        out.is_empty(),
        "a single stay's daily loop minted a section: {:?}",
        out.iter().map(|s| &s.id).collect::<Vec<_>>()
    );
}

#[test]
fn a_trip_plus_a_later_return_clears_the_floor() {
    // Three recordings: two on consecutive days (one trip), a third a
    // fortnight later. The trip collapses to one occasion; the return
    // makes two, the ground was genuinely returned to.
    use tracematch::{DetectInput, Tunables, detect_batch};
    let tracks = shapes::plain_corridor(3);
    const DAY: i64 = 86_400;
    let map: HashMap<String, i64> = [
        ("cor_0".to_string(), 0),
        ("cor_1".to_string(), 25 * 3600),
        ("cor_2".to_string(), 14 * DAY),
    ]
    .into();
    let out = detect_batch(
        &DetectInput::new(&tracks, &shapes::pooled(&tracks)).with_start_epochs(&map),
        &config(),
        &Tunables::DEFAULT,
    )
    .sections;
    assert_eq!(out.len(), 1, "two occasions are repetition");
    assert_eq!(out[0].visit_count, 3, "all three traversals count");
}

// ------------------------------------------- rule 2: lift exclusion

#[test]
fn lift_ground_forms_no_section_but_the_piste_does() {
    // A cable-smooth straight 25% ascent, only ever ridden uphill, next
    // to a winding human descent. The lift line is ineligible ground;
    // the piste is a section.
    let tracks = shapes::lift_piste(6);
    let sections = detect(&tracks);
    dump(&sections);
    let view: Vec<(&str, tracematch::TrackView)> = tracks
        .iter()
        .map(|(id, pts)| (id.as_str(), pts.into()))
        .collect();
    eprintln!(
        "  confirmed lift spans: {:?}",
        tracematch::confirmed_lift_spans_tuned(&view, &[], &tracematch::Tunables::DEFAULT)
    );
    assert_catalogue_invariants(&tracks, &sections);
    let lift_line = metre_samples(&[(0.0, 0.0), (0.0, 900.0)], 25.0);
    for s in &sections {
        let on_lift = s
            .polyline
            .iter()
            .filter(|p| min_dist(p, &lift_line) < 80.0)
            .count() as f64
            / s.polyline.len() as f64;
        assert!(
            on_lift < 0.3,
            "{}: {:.0}% of its ground runs up the lift line",
            s.id,
            on_lift * 100.0
        );
    }
    let piste_samples: Vec<GpsPoint> = (0..=20)
        .map(|s| {
            let t = s as f64 / 20.0;
            shapes::to_gps(
                300.0 + 130.0 * (t * 5.5 * std::f64::consts::PI).sin(),
                900.0 * (1.0 - t),
            )
        })
        .collect();
    assert!(
        coverage(&piste_samples, &sections, 120.0) >= 0.6,
        "the human piste should be a section"
    );
}

// ----------------------------------------------------------- personas

#[test]
fn persona_casual_produces_no_sections() {
    // Eight one-off loops with no shared ground: nothing repeats, so
    // nothing may be invented.
    let tracks = shapes::persona_casual();
    let sections = detect(&tracks);
    assert!(
        sections.is_empty(),
        "one-off ground produced {} sections",
        sections.len()
    );
}

#[test]
fn persona_weekender_finds_only_the_favourite_loop() {
    let tracks = shapes::persona_weekender();
    let sections = detect(&tracks);
    assert_catalogue_invariants(&tracks, &sections);
    assert!((1..=3).contains(&sections.len()), "got {}", sections.len());
    let loop_samples: Vec<GpsPoint> = (0..24)
        .map(|k| {
            let a = std::f64::consts::PI + k as f64 / 24.0 * 2.0 * std::f64::consts::PI;
            shapes::to_gps(900.0 + 500.0 * a.cos(), 500.0 * a.sin())
        })
        .collect();
    assert!(
        coverage(&loop_samples, &sections, 120.0) >= 0.6,
        "favourite loop missing"
    );
    let one_off_samples = metre_samples(&[(-2500.0, 2000.0), (-2200.0, 2600.0)], 60.0);
    assert!(
        coverage(&one_off_samples, &sections, 120.0) < 0.2,
        "one-off ground must stay silent"
    );
}

#[test]
fn persona_commuter_is_one_unfragmented_corridor() {
    // Twelve traversals of the same two-corner road, half in each
    // direction. No fork, no usage change, no support edge: no reason
    // for any internal boundary the athlete could see.
    let tracks = shapes::persona_commuter();
    let sections = detect(&tracks);
    assert_catalogue_invariants(&tracks, &sections);
    assert_eq!(sections.len(), 1, "commute fragmented");
    let s = &sections[0];
    assert!(
        (1500.0..2200.0).contains(&s.distance_meters),
        "corridor length {:.0} m",
        s.distance_meters
    );
    let mut same = 0;
    let mut reverse = 0;
    for (_, pts) in &tracks {
        for (_, _, dir) in tracematch::find_all_track_portions(pts, &s.polyline, 200.0) {
            match dir {
                Direction::Same => same += 1,
                Direction::Reverse => reverse += 1,
                _ => {}
            }
        }
    }
    assert!(
        same >= 4 && reverse >= 4,
        "both directions must match one section (same {}, reverse {})",
        same,
        reverse
    );
}

#[test]
fn persona_racer_hill_is_single_passed() {
    // Four hill repeats per outing: eight passes of the same 400 m.
    // The hill is a section once; laps are traversals, not geometry.
    let tracks = shapes::persona_racer();
    let sections = detect(&tracks);
    assert_catalogue_invariants(&tracks, &sections);
    let hill_mid = shapes::to_gps(700.0, 0.0);
    let hill = sections
        .iter()
        .find(|s| min_dist(&hill_mid, &s.polyline) < 100.0)
        .expect("hill section missing");
    assert!(
        hill.distance_meters <= 700.0,
        "hill geometry {:.0} m, repeats leaked into the cut",
        hill.distance_meters
    );
    let approach_mid = shapes::to_gps(250.0, 0.0);
    for s in &sections {
        let both = min_dist(&approach_mid, &s.polyline) < 100.0
            && min_dist(&hill_mid, &s.polyline) < 100.0;
        assert!(!both, "{}: spans the approach-hill usage boundary", s.id);
    }
}

// ----------------------------------- rule 9: boundaries explain themselves

/// A long street ridden end to end by `through` outings, and `detour`
/// outings that leave it for a path `gap` metres north over its middle
/// stretch and rejoin it.
fn street_with_detour(through: usize, detour: usize, gap: f64) -> Tracks {
    let street = shapes::densify(&[(0.0, 0.0), (1200.0, 0.0)]);
    let bypass = shapes::densify(&[
        (0.0, 0.0),
        (500.0, 0.0),
        (500.0, gap),
        (700.0, gap),
        (700.0, 0.0),
        (1200.0, 0.0),
    ]);
    let ride = |name: &str, i: usize, path: &[(f64, f64)]| {
        (
            format!("{name}_{i}"),
            shapes::track(&shapes::wobble(
                path,
                shapes::HUMAN_WOBBLE_M,
                i as f64 * 0.7,
            )),
        )
    };
    (0..through)
        .map(|i| ride("street", i, &street))
        .chain((0..detour).map(|i| ride("bypass", i, &bypass)))
        .collect()
}

#[test]
fn a_path_beside_a_drawn_street_run_by_enough_riders_is_named() {
    // Scenario: fourteen outings ride a street end to end and seven
    // others leave it for a path 55 m north over 200 m, then rejoin it.
    // The path lies within a cell of the street, so the backoff reads it
    // as represented by the street, and beyond the ground tolerance, so
    // no accepted line is within reach of it.
    // Expected behaviour: the street is the one line drawn, and a
    // record with no section names the path and the seven who ran it.
    let tracks = street_with_detour(14, 7, 55.0);
    let out = detect_batch(
        &DetectInput::new(&tracks, &shapes::pooled(&tracks)),
        &config(),
        &Tunables::DEFAULT,
    );
    assert_eq!(out.sections.len(), 1, "{:?}", out.boundaries);
    let path = shapes::to_gps(600.0, 55.0);
    let named = out.boundaries.iter().find(|r| {
        r.section_ids.is_empty()
            && matches!(r.reason, BoundaryReason::DrawnPopulation { .. })
            && haversine_distance(&GpsPoint::new(r.latitude, r.longitude), &path) < 100.0
    });
    let Some(record) = named else {
        panic!("no record names the path: {:?}", out.boundaries);
    };
    let BoundaryReason::DrawnPopulation {
        kept,
        floor,
        representative,
        ..
    } = &record.reason
    else {
        unreachable!()
    };
    assert_eq!(*kept, 7);
    assert!(*floor <= *kept, "floor {floor} above the {kept} who ran it");
    assert!(representative.starts_with("bypass_"), "{representative}");
}

#[test]
fn boundaries_explain_the_cuts() {
    // Every surviving cut carries its mechanism and numbers as data.
    // The oval entrance is a usage change; the Y junction is a fork
    // with a worthy branch; a boundary-free corridor emits nothing.
    use tracematch::{BoundaryReason, DetectInput, Tunables, detect_batch};

    let tracks = shapes::oval_stem(6);
    let out = detect_batch(
        &DetectInput::new(&tracks, &shapes::pooled(&tracks)),
        &config(),
        &Tunables::DEFAULT,
    );
    assert_eq!(out.sections.len(), 2);
    let entrance = shapes::to_gps(600.0, 0.0);
    let near_entrance = out.boundaries.iter().any(|r| {
        matches!(r.reason, BoundaryReason::UsageChange { .. })
            && haversine_distance(&GpsPoint::new(r.latitude, r.longitude), &entrance) < 250.0
    });
    assert!(
        near_entrance,
        "no usage-change record at the oval entrance: {:?}",
        out.boundaries
    );

    let tracks = shapes::fork_y(8);
    let out = detect_batch(
        &DetectInput::new(&tracks, &shapes::pooled(&tracks)),
        &config(),
        &Tunables::DEFAULT,
    );
    assert_catalogue_invariants(&tracks, &out.sections);
    assert_eq!(out.sections.len(), 3, "trunk + two branches");
    let junction = shapes::to_gps(0.0, 1000.0);
    let fork_here = out.boundaries.iter().any(|r| {
        matches!(r.reason, BoundaryReason::Fork { .. })
            && haversine_distance(&GpsPoint::new(r.latitude, r.longitude), &junction) < 250.0
    });
    assert!(
        fork_here,
        "no fork record at the junction: {:?}",
        out.boundaries
    );

    let tracks = shapes::persona_commuter();
    let out = detect_batch(
        &DetectInput::new(&tracks, &shapes::pooled(&tracks)),
        &config(),
        &Tunables::DEFAULT,
    );
    assert_eq!(out.sections.len(), 1);
    assert!(
        out.boundaries.is_empty(),
        "an unbroken corridor has no cuts to explain: {:?}",
        out.boundaries
    );
}

#[test]
fn a_fork_names_the_activities_its_branch_collected() {
    // The Y's even outings peel west and the odd ones east, so the
    // leavers a fork record names are exactly one parity class, and the
    // two records at the junction between them name every outing. A
    // change at that join can then say which activities were around it.
    // The fold reports the same sets as the batch: attribution is a
    // property of the ground, not of arrival order.
    use tracematch::{
        BoundaryReason, BoundaryRecord, DetectInput, Tunables, detect_batch,
        detect_sections_incremental,
    };
    let tracks = shapes::fork_y(8);
    let pooled = shapes::pooled(&tracks);
    let junction = shapes::to_gps(0.0, 1000.0);
    let fork_sets = |records: &[BoundaryRecord]| -> Vec<Vec<String>> {
        let mut sets: Vec<Vec<String>> = records
            .iter()
            .filter(|r| {
                haversine_distance(&GpsPoint::new(r.latitude, r.longitude), &junction) < 250.0
            })
            .filter_map(|r| match &r.reason {
                BoundaryReason::Fork {
                    branch_leavers,
                    branch_activity_ids,
                    ..
                } => {
                    assert_eq!(
                        *branch_leavers as usize,
                        branch_activity_ids.len(),
                        "the count and the list must agree"
                    );
                    Some(branch_activity_ids.clone())
                }
                _ => None,
            })
            .collect();
        sets.sort();
        sets
    };

    let batch = detect_batch(
        &DetectInput::new(&tracks, &pooled),
        &config(),
        &Tunables::DEFAULT,
    );
    let sets = fork_sets(&batch.boundaries);
    assert!(!sets.is_empty(), "no fork record at the junction");
    let parity = |id: &str| id.trim_start_matches("fork_").parse::<usize>().unwrap() % 2;
    for set in &sets {
        assert!(!set.is_empty(), "a fork record must name its leavers");
        let first = parity(&set[0]);
        assert!(
            set.iter().all(|id| parity(id) == first),
            "a branch collects one parity class, got {set:?}"
        );
    }
    let named: std::collections::BTreeSet<&String> = sets.iter().flatten().collect();
    assert_eq!(
        named.len(),
        tracks.len(),
        "every outing left by one branch or the other"
    );

    let fold = detect_sections_incremental(&[], &tracks, &[], &pooled, &config());
    assert_eq!(
        fork_sets(&fold.boundaries),
        sets,
        "the fold names the same activities the batch does"
    );
}

/// The cuts at `at`, each with the catalogue sections it names. Panics on a
/// record naming an id the catalogue does not hold, and on a record for a
/// candidate that was never emitted naming any id at all.
fn cuts_at<'a>(
    sections: &'a [FrequentSection],
    records: &'a [tracematch::BoundaryRecord],
    at: &GpsPoint,
) -> Vec<Vec<&'a FrequentSection>> {
    for r in records {
        for id in &r.section_ids {
            assert!(
                sections.iter().any(|s| &s.id == id),
                "{:?} names {id}, which the catalogue does not hold",
                r.reason
            );
        }
        let dropped = matches!(
            r.reason,
            BoundaryReason::Backoff { .. }
                | BoundaryReason::NoSinglePass { .. }
                | BoundaryReason::DrawnPopulation { .. }
                | BoundaryReason::DrawnEmpty { .. }
                | BoundaryReason::ShortRemainder { .. }
        );
        assert!(
            !dropped || r.section_ids.is_empty(),
            "a candidate that was not emitted has no section to name: {r:?}"
        );
    }
    records
        .iter()
        .filter(|r| {
            matches!(
                r.reason,
                BoundaryReason::Fork { .. }
                    | BoundaryReason::UsageChange { .. }
                    | BoundaryReason::TrafficCliff { .. }
                    | BoundaryReason::Terminus { .. }
            ) && haversine_distance(&GpsPoint::new(r.latitude, r.longitude), at) < 250.0
        })
        .map(|r| {
            r.section_ids
                .iter()
                .map(|id| {
                    sections
                        .iter()
                        .find(|s| &s.id == id)
                        .expect("checked above")
                })
                .collect()
        })
        .collect()
}

/// Scenario: a Y junction cuts a trunk and two branches. In the fold a
/// corridor south-west of it was cut first, so the Y's sections are
/// numbered after the corridor's while the Y's cluster is the one cut.
/// Expected behaviour: every cut at the junction names, by id, the
/// sections on its two sides, each of which ends at the junction, and
/// between them the cuts name all three; the fold's records name the
/// same ground the batch's do.
#[test]
fn a_cut_names_the_sections_on_its_two_sides() {
    use tracematch::{DetectInput, detect_fold};
    let fork = shapes::fork_y(8);
    let junction = shapes::to_gps(0.0, 1000.0);
    let ends_at_junction = |s: &FrequentSection| {
        let first = s.polyline.first().expect("a line");
        let last = s.polyline.last().expect("a line");
        haversine_distance(first, &junction).min(haversine_distance(last, &junction)) < 250.0
    };
    let check =
        |sections: &[FrequentSection], records: &[tracematch::BoundaryRecord], label: &str| {
            let cuts = cuts_at(sections, records, &junction);
            assert!(!cuts.is_empty(), "{label}: no cut at the junction");
            let mut named = std::collections::BTreeSet::new();
            for sides in &cuts {
                assert_eq!(
                    sides.len(),
                    2,
                    "{label}: a cut between two surviving sections names both, got {:?}",
                    sides.iter().map(|s| &s.id).collect::<Vec<_>>()
                );
                for s in sides {
                    assert!(
                        ends_at_junction(s),
                        "{label}: {} is named by a junction cut but does not end there",
                        s.id
                    );
                    named.insert(s.id.clone());
                }
            }
            let at_junction: std::collections::BTreeSet<String> = sections
                .iter()
                .filter(|s| ends_at_junction(s))
                .map(|s| s.id.clone())
                .collect();
            assert_eq!(at_junction.len(), 3, "{label}: trunk and two branches");
            assert_eq!(named, at_junction, "{label}: the cuts name all three");
        };

    let pooled = shapes::pooled(&fork);
    let batch = detect_batch(
        &DetectInput::new(&fork, &pooled),
        &config(),
        &Tunables::DEFAULT,
    );
    check(&batch.sections, &batch.boundaries, "batch");

    let corridor = shapes::translate_deg(shapes::plain_corridor(6), -0.5, -0.5);
    let mut pool = corridor.clone();
    pool.extend(fork.iter().cloned());
    let pooled = shapes::pooled(&pool);
    let policy = SectionUpdatePolicy::default();
    let mut cache = SectionEvidenceCache::default();
    let corridor_ids: Vec<&str> = corridor.iter().map(|(id, _)| id.as_str()).collect();
    let first = detect_fold(
        &mut cache,
        &[],
        &DetectInput::new(&pool[..corridor.len()], &pooled),
        &corridor_ids,
        &config(),
        &policy,
        None,
    )
    .unwrap();
    assert!(!first.catalogue.is_empty(), "the corridor is a section");
    let fork_ids: Vec<&str> = fork.iter().map(|(id, _)| id.as_str()).collect();
    let fold = detect_fold(
        &mut cache,
        &first.catalogue,
        &DetectInput::new(&pool, &pooled),
        &fork_ids,
        &config(),
        &policy,
        None,
    )
    .unwrap();
    check(&fold.catalogue, &fold.boundaries, "fold");
}

/// Catalogue rows with the positional section ids stripped: cluster
/// ordering renumbers ids when far ground joins the corpus, and ids
/// were never content-stable; everything else must hold exactly.
fn sans_ids(catalogue: &str) -> String {
    catalogue
        .lines()
        .map(|row| row.split_once('|').map_or(row, |(_, rest)| rest))
        .collect::<Vec<_>>()
        .join("\n")
}

#[test]
fn far_ground_changes_nothing_local() {
    // Each geographic cluster projects and detects on its own plane, so
    // a season on another continent must not re-bucket a single home
    // cell, and the far ground must still detect correctly at its own
    // latitude. The oval is the sensitive probe: under one global plane
    // the hemisphere-shifted mean re-sizes home cells and measurably
    // re-cuts curved ground (oval, lollipop, switchback, hill repeats
    // all re-cut when this was probed; straight grids survive).
    let home = shapes::oval_stem(6);
    let alone = detect(&home);
    assert!(!alone.is_empty());

    let mut both = home.clone();
    both.extend(shapes::translate_deg(
        shapes::persona_commuter(),
        -83.8,
        138.0,
    ));
    let combined = detect(&both);

    let (south, north): (Vec<FrequentSection>, Vec<FrequentSection>) = combined
        .into_iter()
        .partition(|s| s.polyline.first().is_some_and(|p| p.latitude < 0.0));
    assert_eq!(
        south.len(),
        1,
        "the far commuter road is one section on its own plane"
    );
    assert_eq!(
        sans_ids(&normalise(&north)),
        sans_ids(&normalise(&alone)),
        "home catalogue re-cut by ground on another continent"
    );
}

// ------------------------------------------- invariant 4: order-free

#[test]
fn catalogue_is_a_pure_function_of_the_activity_set() {
    // The same activity set in three arrival orders must produce the
    // identical catalogue, ids, geometry, everything. This is the
    // parity spec the incremental path must meet. The three shape
    // families sit on disjoint ground so each keeps its own topology.
    let mut tracks = shapes::grid_city();
    tracks.extend(shapes::shift_east(shapes::persona_commuter(), 20_000.0));
    tracks.extend(shapes::shift_east(shapes::persona_weekender(), 40_000.0));

    let base = normalise(&detect(&tracks));

    let mut reversed = tracks.clone();
    reversed.reverse();
    assert_eq!(
        base,
        normalise(&detect(&reversed)),
        "catalogue depends on arrival order (reversed)"
    );

    let n = tracks.len();
    let shuffled: Vec<_> = (0..n).map(|i| tracks[(i * 7) % n].clone()).collect();
    assert_eq!(shuffled.len(), n, "stride shuffle must be a permutation");
    assert_eq!(
        base,
        normalise(&detect(&shuffled)),
        "catalogue depends on arrival order (shuffled)"
    );
}

// --------------------------------- invariant 6: evidence and deletion

#[test]
fn deleting_activities_is_the_only_way_evidence_leaves() {
    // Remove five of the six favourite-loop outings: the loop falls
    // below its floor and vanishes. Restore them: the catalogue is
    // byte-identical to the original. Deletion removes evidence;
    // nothing else is remembered or invented.
    let tracks = shapes::persona_weekender();
    let full = normalise(&detect(&tracks));

    let culled: Vec<_> = tracks
        .iter()
        .filter(|(id, _)| !id.starts_with("wkd_loop_") || id.ends_with("_0"))
        .cloned()
        .collect();
    let after_cull = detect(&culled);
    let loop_samples: Vec<GpsPoint> = (0..24)
        .map(|k| {
            let a = std::f64::consts::PI + k as f64 / 24.0 * 2.0 * std::f64::consts::PI;
            shapes::to_gps(900.0 + 500.0 * a.cos(), 500.0 * a.sin())
        })
        .collect();
    assert!(
        coverage(&loop_samples, &after_cull, 120.0) < 0.2,
        "single-visit loop must fall below the floor"
    );

    assert_eq!(
        full,
        normalise(&detect(&tracks)),
        "restoring the activity set must restore the catalogue exactly"
    );
}

// ------------------------- rule 5: support binds along the length

#[test]
fn one_off_tail_is_cut_where_its_own_support_ends() {
    // One outing takes a wrong turn off a busy corridor and rides a
    // tail nobody else traverses end to end. Peel-off traffic thins one
    // track per cell, so the tail welds onto the corridor through the
    // one-missing-track rule and short stray strands keep its cells
    // hot. Support must bind everywhere, not just in total: the deep
    // tail is one outing's private ground, cut with a low-support
    // record, while the corridor keeps all five contributors.
    use tracematch::{BoundaryReason, DetectInput, Tunables, detect_batch};

    let tracks = shapes::welded_tail();
    let out = detect_batch(
        &DetectInput::new(&tracks, &shapes::pooled(&tracks)),
        &config(),
        &Tunables::DEFAULT,
    );
    dump(&out.sections);
    assert_catalogue_invariants(&tracks, &out.sections);

    let corridor: Vec<GpsPoint> = (2..=13)
        .map(|i| shapes::to_gps(i as f64 * 100.0, 0.0))
        .collect();
    assert!(
        coverage(&corridor, &out.sections, 130.0) >= 0.9,
        "the corridor itself must survive"
    );
    for y in [700.0, 800.0, 900.0] {
        let p = shapes::to_gps(1500.0, y);
        assert!(
            out.sections
                .iter()
                .all(|s| min_dist(&p, &s.polyline) > 130.0),
            "one outing's tail ground appeared in a section at y={y}"
        );
    }
    let cut_line = shapes::to_gps(0.0, 500.0).latitude;
    assert!(
        out.boundaries.iter().any(|r| {
            matches!(r.reason, BoundaryReason::LowSupport { .. }) && r.latitude > cut_line
        }),
        "no low-support record on the tail: {:?}",
        out.boundaries
    );
}

#[test]
fn folded_reps_render_their_longest_clean_stretch() {
    // Scenario: every outing runs a corridor with interval reps mid
    // way, forward, back over the same ground, forward again, at a
    // window that shifts per outing, so no pass-class boundary forms
    // and every pass carries a legal but visibly folded knot.
    // Expected behaviour: the drawn line is the pass's longest
    // fold-free stretch, and the undrawn remainder re-enters the
    // queue, so the corridor is covered by clean lines instead of one
    // folded face.
    let tracks = shapes::interval_reps(6);
    let sections = detect(&tracks);
    dump(&sections);
    assert_catalogue_invariants(&tracks, &sections);
    for s in &sections {
        assert!(
            self_overlap_frac(&s.polyline) <= 0.05,
            "{}: rendered line folds over itself ({:.0}%)",
            s.id,
            self_overlap_frac(&s.polyline) * 100.0
        );
    }
    let body = metre_samples(&[(50.0, 0.0), (750.0, 0.0)], 20.0);
    assert!(
        coverage(&body, &sections, 90.0) >= 0.8,
        "corridor body must stay covered by clean renders (coverage {:.0}%)",
        coverage(&body, &sections, 90.0) * 100.0
    );
}

#[test]
fn junction_shredded_middle_pools_back_into_a_section() {
    // Scenario: heavy bulks leave a through corridor at both ends
    // (cliff + fork boundaries) and a crossing path inflates one
    // middle cell's track set, so the strict same-traffic partition
    // shreds the 12-track middle into sub-length pieces. Each piece
    // alone dies, under the length floor or backed off against the
    // flanks' render bleed, while the middle carries 12 through
    // tracks end to end.
    // Expected behaviour: ground orphaned by dead candidates pools at
    // visible-boundary granularity and re-enters the queue, so the
    // honest middle surfaces instead of leaving a hole.
    let tracks = shapes::shredded_corridor();
    let sections = detect(&tracks);
    dump(&sections);
    assert_catalogue_invariants(&tracks, &sections);
    let mid = metre_samples(&[(620.0, 0.0), (820.0, 0.0)], 10.0);
    assert!(
        coverage(&mid, &sections, 90.0) >= 0.8,
        "shredded middle must be salvaged (coverage {:.0}%)",
        coverage(&mid, &sections, 90.0) * 100.0
    );
}

#[test]
fn a_pooled_middle_beside_the_flanks_lines_is_drawn_end_to_end() {
    // Scenario: the shredded corridor, whose 12 through riders run the
    // middle 480 m to 980 m whole while the heavy bulks' lines stand on
    // either flank and lie within a cell of its two ends.
    // Expected behaviour: the middle's pooled ground is judged as a
    // candidate whole and the backoff trims only what a flank already
    // draws, so the through riders' line covers the stretch between
    // the flanks' junction ends rather than stopping short of one.
    let tracks = shapes::shredded_corridor();
    let sections = detect(&tracks);
    dump(&sections);
    let middle = metre_samples(&[(540.0, 0.0), (920.0, 0.0)], 10.0);
    let through: Vec<FrequentSection> = sections
        .iter()
        .filter(|s| s.visit_count == 12)
        .cloned()
        .collect();
    let covered = coverage(&middle, &through, 30.0);
    assert!(
        covered >= 0.95,
        "the through riders' line covers {:.0}% of the middle",
        covered * 100.0
    );
}

#[test]
fn lapped_small_oval_renders_the_closed_lap() {
    // Scenario: interval sessions on a small athletics oval, stem in,
    // many laps, stem home. The oval spans only a couple of evidence
    // cells, so the mouth cell blends lap and stem ground, the usage
    // boundary cannot separate them, and the default pass is the stem
    // plus the first lap.
    // Expected behaviour: a pass that ends by closing onto its own
    // interior renders the LOOP. The stem is through-ground the
    // closure disowns; it re-enters the queue on its own merits.
    let tracks = shapes::small_oval_stem(6);
    let sections = detect(&tracks);
    dump(&sections);
    assert_catalogue_invariants(&tracks, &sections);
    let centre = shapes::to_gps(220.0, 0.0);
    let oval = sections
        .iter()
        .find(|s| {
            let mean = s
                .polyline
                .iter()
                .map(|p| haversine_distance(p, &centre))
                .sum::<f64>()
                / s.polyline.len() as f64;
            mean < 120.0
        })
        .expect("oval section");
    let endgap = haversine_distance(
        oval.polyline.first().unwrap(),
        oval.polyline.last().unwrap(),
    );
    assert!(
        endgap <= 40.0,
        "oval render is not a closed lap (endgap {endgap:.0} m)"
    );
    assert!(
        (350.0..520.0).contains(&oval.distance_meters),
        "oval render {:.0} m is not one revolution (~440 m)",
        oval.distance_meters
    );
    let stem_mid = shapes::to_gps(40.0, 0.0);
    assert!(
        min_dist(&stem_mid, &oval.polyline) > 60.0,
        "oval render still reaches down the stem"
    );
}

#[test]
fn lapped_oval_counts_every_revolution() {
    // Scenario: six interval sessions on the small oval, ten laps each.
    // Sixty real revolutions of one 440 m circuit.
    // Expected behaviour: a visit is a pass over the ground, not an
    // outing. Counting outings tells an athlete they ran the oval six
    // times when they ran it sixty, and it starves the render of
    // candidates, only the first lap of each session can ever be
    // drawn, and a first lap carries the entry from the stem.
    let tracks = shapes::small_oval_stem(6);
    let sections = detect(&tracks);
    dump(&sections);
    assert_catalogue_invariants(&tracks, &sections);
    let centre = shapes::to_gps(220.0, 0.0);
    let oval = sections
        .iter()
        .find(|s| {
            let mean = s
                .polyline
                .iter()
                .map(|p| haversine_distance(p, &centre))
                .sum::<f64>()
                / s.polyline.len() as f64;
            mean < 120.0
        })
        .expect("oval section");
    assert!(
        oval.visit_count >= 50,
        "oval counts {} visits for sixty real revolutions, laps inside an \
         activity are being discarded",
        oval.visit_count
    );
}

#[test]
fn a_deviating_lap_does_not_render_the_circuit() {
    // Scenario: five clean interval sessions lap the small oval; a
    // sixth outing cuts a chord across it every lap, and its longer
    // stem makes its pass the longest, the default. The deviant's
    // revolution is one real single pass, but it is minority ground
    // against five faithful circuits.
    // Expected behaviour: the loop render is judged like any other
    // render, faithfulness on the final line, so the circuit
    // renders from a faithful lap, not the deviant default.
    let tracks = shapes::small_oval_stem_deviant();
    let sections = detect(&tracks);
    dump(&sections);
    assert_catalogue_invariants(&tracks, &sections);
    let centre = shapes::to_gps(220.0, 0.0);
    let oval = sections
        .iter()
        .find(|s| {
            let mean = s
                .polyline
                .iter()
                .map(|p| haversine_distance(p, &centre))
                .sum::<f64>()
                / s.polyline.len() as f64;
            mean < 120.0
        })
        .expect("oval section");
    let endgap = haversine_distance(
        oval.polyline.first().unwrap(),
        oval.polyline.last().unwrap(),
    );
    assert!(
        endgap <= 40.0,
        "oval render is not a closed lap (endgap {endgap:.0} m)"
    );
    let worst_radial = oval
        .polyline
        .iter()
        .map(|p| (haversine_distance(p, &centre) - 70.0).abs())
        .fold(0.0f64, f64::max);
    assert!(
        worst_radial <= 25.0,
        "oval render strays {worst_radial:.0} m from the circuit: a deviating lap won the render"
    );
}

/// One population: `activity_ids` names exactly the activities whose passes
/// survive against the DRAWN line (`activity_portions`). A cluster
/// contributor whose ground was trimmed or displaced off the render is not a
/// member of what the section shows.
#[test]
fn activity_ids_are_the_drawn_line_population() {
    let corpora: Vec<(&str, Tracks)> = vec![
        ("oval_stem", shapes::oval_stem(6)),
        ("lollipop", shapes::lollipop(6)),
        ("cliff_tail", shapes::cliff_tail(10, 4)),
        ("parallel_street", shapes::parallel_street(16, 5, 3)),
        ("minority_braid", shapes::minority_braid(14, 5)),
        ("grid_city", shapes::grid_city()),
    ];
    for (name, tracks) in corpora {
        for s in detect(&tracks) {
            let mut ids: Vec<&str> = s.activity_ids.iter().map(String::as_str).collect();
            ids.sort();
            ids.dedup();
            let mut drawn: Vec<&str> = s
                .activity_portions
                .iter()
                .map(|p| p.activity_id.as_str())
                .collect();
            drawn.sort();
            drawn.dedup();
            assert_eq!(
                ids, drawn,
                "{name}/{}: activity_ids diverge from the drawn-line population",
                s.id
            );
        }
    }
}

/// Scenario: a chain neighbour is re-drawn from another activity's trace
/// after its members were counted.
/// Expected behaviour: every member's stored rows are exactly the passes a
/// fresh cut of the emitted line finds, and every track with a pass over
/// the emitted line is a member.
#[test]
fn stored_rows_are_the_fresh_cut_of_the_emitted_line() {
    let corpora: Vec<(&str, Tracks)> = vec![
        ("deviation_straight", shapes::deviation_straight(8)),
        ("grid_city", shapes::grid_city()),
        ("parallel_street", shapes::parallel_street(16, 5, 3)),
        ("oval_stem", shapes::oval_stem(6)),
        ("lollipop", shapes::lollipop(6)),
    ];
    let cfg = config();
    for (name, tracks) in corpora {
        for s in detect(&tracks) {
            for (id, track) in &tracks {
                let fresh: Vec<(u32, u32)> =
                    tracematch::track_portions(id, track, &s.polyline, &cfg)
                        .iter()
                        .map(|p| (p.start_index, p.end_index))
                        .collect();
                let mut stored: Vec<(u32, u32)> = s
                    .activity_portions
                    .iter()
                    .filter(|p| &p.activity_id == id)
                    .map(|p| (p.start_index, p.end_index))
                    .collect();
                stored.sort();
                assert_eq!(
                    stored, fresh,
                    "{name}/{}: rows of {id} differ from a fresh cut of the emitted line",
                    s.id
                );
                assert_eq!(
                    s.activity_ids.contains(id),
                    !fresh.is_empty(),
                    "{name}/{}: membership of {id} differs from the emitted line's passes",
                    s.id
                );
            }
        }
    }
}

/// The over-claim direction of the population seam, concrete: stub walkers
/// covering ~20% of the corridor join the cluster (their portion clears the
/// candidate's length floor) but have no qualifying pass over the drawn
/// line, so they must not appear in `activity_ids`.
#[test]
fn stub_contributors_are_not_claimed_by_the_drawn_line() {
    let mut tracks: Vec<(String, Vec<GpsPoint>)> = (0..8)
        .map(|i| {
            let path = shapes::densify(&[(-300.0, 0.0), (900.0, 0.0)]);
            (
                format!("full_{i}"),
                shapes::track(&shapes::wobble(
                    &path,
                    shapes::HUMAN_WOBBLE_M,
                    i as f64 * 0.7,
                )),
            )
        })
        .collect();
    for i in 0..3 {
        let path = shapes::densify(&[(-300.0, 0.0), (-50.0, 0.0)]);
        tracks.push((
            format!("stub_{i}"),
            shapes::track(&shapes::wobble(
                &path,
                shapes::HUMAN_WOBBLE_M,
                10.0 + i as f64 * 0.7,
            )),
        ));
    }

    let sections = detect(&tracks);
    assert!(!sections.is_empty(), "corridor failed to form a section");
    let main = sections
        .iter()
        .max_by(|a, b| {
            a.distance_meters
                .partial_cmp(&b.distance_meters)
                .unwrap_or(std::cmp::Ordering::Equal)
        })
        .unwrap();
    let drawn: std::collections::HashSet<&str> = main
        .activity_portions
        .iter()
        .map(|p| p.activity_id.as_str())
        .collect();
    let claimed: std::collections::HashSet<&str> =
        main.activity_ids.iter().map(String::as_str).collect();
    assert_eq!(
        claimed, drawn,
        "activity_ids claims activities with no pass over the drawn line"
    );
}

/// The redraw rebuilds the population under a different admission rule
/// than the floors the candidate cleared, so the survivors can sit under
/// the floor that created the section. A section below `min_activities`
/// is not a section: it is dropped, and its ground goes back to the
/// orphan pool. The recount after the chain alignment is held to the same
/// floor: a line re-cut from a covering ride that only one member runs whole
/// is not emitted.
#[test]
fn the_drawn_population_keeps_the_activity_floor() {
    let config = config();
    let corpora = [
        (
            "split_population_corridor",
            shapes::split_population_corridor(1),
        ),
        (
            "chain_with_an_overrunning_cover",
            shapes::chain_with_an_overrunning_cover(2, 2, 100.0),
        ),
    ];

    for (name, tracks) in corpora {
        for s in detect(&tracks) {
            assert!(
                s.activity_ids.len() >= config.min_activities as usize,
                "{name}/{} shows {} activities, under the floor of {}",
                s.id,
                s.activity_ids.len(),
                config.min_activities
            );
        }
    }
}

/// Scenario: thirty rides run A to B and turn off north or south, five run
/// on from B to C, so the A to B line sits in a chain with all three onward
/// lines and the chain alignment may re-cut it from a ride that runs past B.
/// Expected behaviour: the line over A to B keeps every ride that ran it
/// whole; a re-cut that would take it from the majority onto ground only
/// the minority rides is refused.
#[test]
fn a_redrawn_line_keeps_the_majority_that_ran_it() {
    let tracks = shapes::majority_turns_off(30, 5);
    let sections = detect(&tracks);
    dump(&sections);
    let spine = metre_samples(&[(100.0, 0.0), (700.0, 0.0)], 20.0);
    let over_ab: Vec<&FrequentSection> = sections
        .iter()
        .filter(|s| spine.iter().all(|p| min_dist(p, &s.polyline) < 30.0))
        .collect();
    assert!(!over_ab.is_empty(), "no line covers A to B");
    let best = over_ab
        .iter()
        .map(|s| s.activity_ids.len())
        .max()
        .unwrap_or(0);
    assert!(
        best >= 30,
        "the line over A to B lists {best} of the 35 rides that ran it whole"
    );
    for s in &over_ab {
        let whole = runs_whole(&s.polyline, &tracks);
        assert!(
            whole.len() * 5 >= s.activity_ids.len() * 4,
            "{}: {} rides run the drawn line whole against {} counted on it",
            s.id,
            whole.len(),
            s.activity_ids.len()
        );
    }
}

/// The floor is a floor, not a margin: a drawn population of exactly
/// `min_activities` is a section and must survive.
#[test]
fn a_drawn_population_at_the_floor_is_kept() {
    let tracks = shapes::split_population_corridor(2);

    let main = detect(&tracks)
        .into_iter()
        .max_by(|a, b| {
            a.distance_meters
                .partial_cmp(&b.distance_meters)
                .unwrap_or(std::cmp::Ordering::Equal)
        })
        .expect("the corridor formed no section");
    assert_eq!(
        main.activity_ids.len(),
        2,
        "the drawn population is not the two through riders: {:?}",
        main.activity_ids
    );
    assert!(
        main.distance_meters > 2000.0,
        "the through pass was not drawn end to end ({:.0} m)",
        main.distance_meters
    );
}

/// The floor applies to every corpus, not only the shape that found it,
/// and the drop must not eat sections that were always populated.
#[test]
fn no_corpus_emits_a_section_under_the_activity_floor() {
    let corpora: Vec<(&str, Tracks)> = vec![
        ("oval_stem", shapes::oval_stem(6)),
        ("lollipop", shapes::lollipop(6)),
        ("cliff_tail", shapes::cliff_tail(10, 4)),
        ("parallel_street", shapes::parallel_street(16, 5, 3)),
        ("minority_braid", shapes::minority_braid(14, 5)),
        ("grid_city", shapes::grid_city()),
    ];
    let floor = config().min_activities as usize;
    for (name, tracks) in corpora {
        for s in detect(&tracks) {
            assert!(
                s.activity_ids.len() >= floor,
                "{name}/{}: {} activities, under the floor of {floor}",
                s.id,
                s.activity_ids.len()
            );
        }
    }
}

// ------------------------------------ rule 7: ground is sport-agnostic

/// Sports for a corpus: the first `runs` tracks are Run, the rest Ride.
fn mixed(tracks: &[(String, Vec<GpsPoint>)], runs: usize) -> HashMap<String, String> {
    tracks
        .iter()
        .enumerate()
        .map(|(i, (id, _))| {
            let sport = if i < runs { "Run" } else { "Ride" };
            (id.clone(), sport.to_string())
        })
        .collect()
}

#[test]
fn pooling_counts_every_sport_on_shared_ground() {
    let tracks = shapes::plain_corridor(4);
    let sports = mixed(&tracks, 3);
    let config = SectionConfig {
        pool_sports: true,
        ..config()
    };

    let sections = detect_sections(&tracks, &[], &sports, &config);

    let main = sections
        .iter()
        .max_by(|a, b| a.activity_ids.len().cmp(&b.activity_ids.len()))
        .expect("shared corridor formed no section");
    assert_eq!(
        main.activity_ids.len(),
        4,
        "pooled detection dropped a traversal on sport"
    );
    assert_eq!(main.sport_type, "Run", "section took the minority label");
}

/// Partitioned, the lone ride falls below `min_activities` in its own
/// bucket, so its traversal is lost rather than relabelled.
#[test]
fn partitioning_strands_the_minority_sport() {
    let tracks = shapes::plain_corridor(4);
    let sports = mixed(&tracks, 3);
    let config = SectionConfig {
        pool_sports: false,
        ..config()
    };
    let sections = detect_sections(&tracks, &[], &sports, &config);

    let ride = tracks[3].0.as_str();
    assert!(
        sections
            .iter()
            .all(|s| !s.activity_ids.iter().any(|id| id == ride)),
        "the ride cleared a bucket it cannot clear"
    );
}

/// An even split has no majority, so the label falls to a rule.
#[test]
fn tied_sports_label_the_same_way_whatever_the_order() {
    let tracks = shapes::plain_corridor(4);
    let sports = mixed(&tracks, 2);
    let mut reversed = tracks.clone();
    reversed.reverse();

    let config = SectionConfig {
        pool_sports: true,
        ..config()
    };
    let forward = detect_sections(&tracks, &[], &sports, &config);
    let backward = detect_sections(&reversed, &[], &sports, &config);

    let label = |s: &[FrequentSection]| {
        s.iter()
            .max_by(|a, b| a.activity_ids.len().cmp(&b.activity_ids.len()))
            .map(|s| s.sport_type.clone())
    };
    assert_eq!(
        label(&forward),
        label(&backward),
        "a tied sport label depends on input order"
    );
}

// --------------------- rule 7: a pooled fold agrees with the pooled batch

/// A long ride corridor with per-outing ends, plus a shorter run corridor
/// 30 m off its flank. Pooled, the two populations cut sections on
/// overlapping ground, the shape a per-sport partition never produces.
fn parallel_sports() -> (Tracks, HashMap<String, String>) {
    let mut tracks = Vec::new();
    let mut sports = HashMap::new();
    for i in 0..4 {
        let spur = 200.0 + 60.0 * i as f64;
        let mut path = shapes::densify(&[(-300.0, -spur), (0.0, 0.0)]);
        path.extend(shapes::densify(&[(0.0, 0.0), (3000.0, 0.0)]));
        path.extend(shapes::densify(&[(3000.0, 0.0), (3300.0, spur)]));
        let id = format!("ride_{i}");
        let phase = i as f64 * 1.7;
        tracks.push((
            id.clone(),
            shapes::track(&shapes::wobble(&path, shapes::HUMAN_WOBBLE_M, phase)),
        ));
        sports.insert(id, "Ride".to_string());
    }
    for i in 0..4 {
        let spur = 400.0 + 60.0 * i as f64;
        let mut path = shapes::densify(&[(900.0, spur), (1000.0, 30.0)]);
        path.extend(shapes::densify(&[(1000.0, 30.0), (2000.0, 30.0)]));
        path.extend(shapes::densify(&[(2000.0, 30.0), (2100.0, spur)]));
        let id = format!("run_{i}");
        let phase = i as f64 * 1.3;
        tracks.push((
            id.clone(),
            shapes::track(&shapes::wobble(&path, shapes::HUMAN_WOBBLE_M, phase)),
        ));
        sports.insert(id, "Run".to_string());
    }
    (tracks, sports)
}

/// Every section on one side has a partner on the same ground on the
/// other, and the two sides are the same size.
fn assert_same_ground(left: &[FrequentSection], right: &[FrequentSection], what: &str) {
    assert_eq!(
        left.len(),
        right.len(),
        "{what}: {} sections against {}",
        left.len(),
        right.len()
    );
    for l in left {
        assert!(
            right
                .iter()
                .any(|r| shares_ground(&l.polyline, &r.polyline)),
            "{what}: {} has no partner on its ground",
            l.id
        );
    }
}

#[test]
fn pooled_fold_agrees_with_the_pooled_batch() {
    // Expected behaviour: over one pool, a cold detect and a later fold
    // that adds nothing describe the same ground, whatever order the
    // caller holds the catalogue in, and the fold reports no churn.
    let (tracks, sports) = parallel_sports();
    let config = SectionConfig {
        pool_sports: true,
        ..config()
    };
    let ids: Vec<&str> = tracks.iter().map(|(id, _)| id.as_str()).collect();
    let starts = HashMap::new();

    let batch = detect_batch(
        &DetectInput::new(&tracks, &sports).with_start_epochs(&starts),
        &config,
        &Tunables::DEFAULT,
    );
    let mut cache = SectionEvidenceCache::default();
    let cold = detect_fold(
        &mut cache,
        &[],
        &DetectInput::new(&tracks, &sports).with_start_epochs(&starts),
        &ids,
        &config,
        &SectionUpdatePolicy::default(),
        None,
    )
    .unwrap();
    assert_same_ground(&batch.sections, &cold.catalogue, "cold fold against batch");

    let mut reversed = cold.catalogue.clone();
    reversed.reverse();
    for (order, existing) in [("as cut", &cold.catalogue), ("reversed", &reversed)] {
        let warm = detect_fold(
            &mut cache.clone(),
            existing,
            &DetectInput::new(&tracks, &sports).with_start_epochs(&starts),
            &[],
            &config,
            &SectionUpdatePolicy::default(),
            None,
        )
        .unwrap();
        assert_same_ground(
            &batch.sections,
            &warm.catalogue,
            &format!("warm fold ({order}) against batch"),
        );
        assert!(
            warm.added.is_empty() && warm.dissolved.is_empty(),
            "warm fold ({order}) churned {} added and {} dissolved with nothing new",
            warm.added.len(),
            warm.dissolved.len()
        );
    }
}

/// Scenario: a track folded into a cluster is later missing from the pool
/// (unreadable, or its elevation reopened), then a new track routes into
/// the same cluster.
/// Expected behaviour: the fold returns, and no section lists the missing
/// track.
#[test]
fn a_fold_drops_a_cached_member_the_pool_no_longer_holds() {
    let tracks = shapes::plain_corridor(4);
    let config = SectionConfig {
        pool_sports: true,
        ..config()
    };
    let starts = HashMap::new();
    let policy = SectionUpdatePolicy::default();
    let sports: HashMap<String, String> = tracks
        .iter()
        .map(|(id, _)| (id.clone(), "Run".to_string()))
        .collect();

    let first: Vec<(String, Vec<GpsPoint>)> = tracks[..3].to_vec();
    let first_ids: Vec<&str> = first.iter().map(|(id, _)| id.as_str()).collect();
    let mut cache = SectionEvidenceCache::default();
    let cold = detect_fold(
        &mut cache,
        &[],
        &DetectInput::new(&first, &sports).with_start_epochs(&starts),
        &first_ids,
        &config,
        &policy,
        None,
    )
    .unwrap();
    assert!(!cold.catalogue.is_empty(), "three runs cut no section");

    let gone = first[1].0.clone();
    let pool: Vec<(String, Vec<GpsPoint>)> =
        vec![tracks[0].clone(), tracks[2].clone(), tracks[3].clone()];
    let warm = detect_fold(
        &mut cache,
        &cold.catalogue,
        &DetectInput::new(&pool, &sports).with_start_epochs(&starts),
        &[tracks[3].0.as_str()],
        &config,
        &policy,
        None,
    )
    .unwrap();
    assert!(
        warm.catalogue
            .iter()
            .all(|s| !s.activity_ids.contains(&gone)),
        "a section still lists the track the pool dropped"
    );
}

/// Scenario: a corridor cut from three runs, then folded over with three
/// rides on the same ground.
/// Expected behaviour: the fold's catalogue carries the same labels a
/// batch detect over the whole pool derives. The detector holds no memory
/// of a prior's label, so freezing one is the engine's job.
#[test]
fn a_pooled_fold_labels_sport_the_way_the_batch_does() {
    let tracks = shapes::plain_corridor(7);
    let config = SectionConfig {
        pool_sports: true,
        ..config()
    };
    let starts = HashMap::new();
    let policy = SectionUpdatePolicy::default();

    let runs: Vec<(String, Vec<GpsPoint>)> = tracks[..3].to_vec();
    let mut sports: HashMap<String, String> = runs
        .iter()
        .map(|(id, _)| (id.clone(), "Run".to_string()))
        .collect();
    let run_ids: Vec<&str> = runs.iter().map(|(id, _)| id.as_str()).collect();

    let mut cache = SectionEvidenceCache::default();
    let cold = detect_fold(
        &mut cache,
        &[],
        &DetectInput::new(&runs, &sports).with_start_epochs(&starts),
        &run_ids,
        &config,
        &policy,
        None,
    )
    .unwrap();
    assert!(!cold.catalogue.is_empty(), "three runs cut no section");
    assert!(
        cold.catalogue.iter().all(|s| s.sport_type == "Run"),
        "a run-only corridor derived another sport"
    );

    for (id, _) in &tracks[3..] {
        sports.insert(id.clone(), "Ride".to_string());
    }
    let ride_ids: Vec<&str> = tracks[3..].iter().map(|(id, _)| id.as_str()).collect();
    let warm = detect_fold(
        &mut cache,
        &cold.catalogue,
        &DetectInput::new(&tracks, &sports).with_start_epochs(&starts),
        &ride_ids,
        &config,
        &policy,
        None,
    )
    .unwrap();

    let on_prior_ground: Vec<&FrequentSection> = warm
        .catalogue
        .iter()
        .filter(|s| {
            cold.catalogue
                .iter()
                .any(|c| shares_ground(&c.polyline, &s.polyline))
        })
        .collect();
    assert!(
        !on_prior_ground.is_empty(),
        "the corridor left the catalogue"
    );
    assert!(
        on_prior_ground.iter().any(|s| s
            .activity_ids
            .iter()
            .any(|id| ride_ids.contains(&id.as_str()))),
        "no ride joined the corridor, so the label was never at risk"
    );

    let batch = detect_batch(
        &DetectInput::new(&tracks, &sports).with_start_epochs(&starts),
        &config,
        &Tunables::DEFAULT,
    );
    assert!(
        batch.sections.iter().any(|b| b.sport_type == "Ride"),
        "the rides never outnumbered the runs, so the equality below is vacuous"
    );
    for s in on_prior_ground {
        let twin = batch
            .sections
            .iter()
            .find(|b| shares_ground(&b.polyline, &s.polyline))
            .expect("the batch cut the same ground");
        assert_eq!(
            s.sport_type, twin.sport_type,
            "the fold labelled {} as {} where the batch derives {}",
            s.id, s.sport_type, twin.sport_type
        );
    }
}

#[test]
fn lap_seam_excursion_loses_to_a_clean_revolution() {
    // Scenario: six interval sessions on the small oval. One of them
    // breaks off the circuit at a lap seam to fetch water and rejoins
    // where it left.
    // Expected behaviour: the excursion is one pass over ground nobody
    // else touches, so it stays out of the circuit's line. Letting a
    // seam detour into the render would hand every lapped session a
    // circuit that wanders off to whatever the athlete did between reps.
    let tracks = shapes::small_oval_seam_excursion();
    let sections = detect(&tracks);
    dump(&sections);
    assert_catalogue_invariants(&tracks, &sections);

    let centre = shapes::to_gps(220.0, 0.0);
    let oval = sections
        .iter()
        .find(|s| {
            let mean = s
                .polyline
                .iter()
                .map(|p| haversine_distance(p, &centre))
                .sum::<f64>()
                / s.polyline.len() as f64;
            mean < 120.0
        })
        .expect("oval section");

    assert!(
        (350.0..520.0).contains(&oval.distance_meters),
        "circuit render {:.0} m is not one revolution (~440 m)",
        oval.distance_meters
    );
    let excursion_mid = shapes::to_gps(150.0, 130.0);
    assert!(
        min_dist(&excursion_mid, &oval.polyline) > 60.0,
        "the circuit render reaches up the water detour"
    );
    let seam_passes = oval
        .activity_portions
        .iter()
        .filter(|p| p.activity_id == "oval_seam")
        .count();
    assert!(
        seam_passes >= 8,
        "the detouring session kept only {seam_passes} of its ten laps"
    );
}

#[test]
fn interval_session_does_not_manufacture_support() {
    // Scenario: one athlete, one outing, twelve there-and-back reps
    // over the same 300 m stretch. Nobody else has ever used it.
    // Expected behaviour: passes count visits, they do not stand in for
    // athletes. A section owes support from separate outings, or a
    // single hard session mints a section the athlete will never see
    // again and every track day becomes permanent furniture.
    let tracks = shapes::lone_interval_session(12);
    let sections = detect(&tracks);
    dump(&sections);
    assert_catalogue_invariants(&tracks, &sections);

    assert!(
        !sections.is_empty(),
        "the background traffic minted nothing, so this proves nothing"
    );
    let rep_mid = shapes::to_gps(150.0, 0.0);
    let on_the_reps: Vec<&FrequentSection> = sections
        .iter()
        .filter(|s| min_dist(&rep_mid, &s.polyline) < 60.0)
        .collect();
    assert!(
        on_the_reps.is_empty(),
        "one outing's reps minted {} section(s) on ground no second \
         outing has ever covered",
        on_the_reps.len()
    );
}

#[test]
fn an_existing_member_gains_newly_found_laps() {
    // Scenario: eight riders each cross a corridor once; a ninth rides
    // it out, back and out again in one outing.
    // Expected behaviour: the lapper owns a junction row per pass, and
    // every pass counts toward the section. Keeping only the longest
    // pass tells the athlete they rode the corridor once on a day they
    // rode it three times, and starves the consensus of two thirds of
    // what it saw.
    let plain = shapes::plain_corridor(8);
    let baseline = detect(&plain);
    let baseline_visits = baseline
        .iter()
        .map(|s| s.visit_count)
        .max()
        .expect("the plain corridor is a section");
    assert_eq!(
        baseline_visits, 8,
        "eight single crossings are eight visits"
    );

    let tracks = shapes::corridor_with_a_lapper(8, 3);
    let sections = detect(&tracks);
    dump(&sections);
    assert_catalogue_invariants(&tracks, &sections);

    let corridor = sections
        .iter()
        .find(|s| s.activity_ids.iter().any(|id| id == "lapper"))
        .expect("the lapper joined the corridor");
    let passes = corridor
        .activity_portions
        .iter()
        .filter(|p| p.activity_id == "lapper")
        .count();

    assert_eq!(passes, 3, "the lapper's three passes are not all attached");
    assert_eq!(
        corridor.visit_count, 11,
        "eight crossings plus three laps is eleven visits, not {}",
        corridor.visit_count
    );
}

// ----------------------------- rule 3: a terminus keeps its boundary

/// Scenario: nine outings run a 3 km corridor whole and three join it at
/// the 1500 m mark. No third corridor, no pass-class change, and the
/// traffic does not halve.
/// Expected behaviour: the join is a boundary because a share of the
/// traffic starts there, so the second half counts all twelve.
#[test]
fn a_start_shared_by_a_significant_share_keeps_the_boundary() {
    let tracks = shapes::late_starters(9, 3);
    let out = detect_batch(
        &DetectInput::new(&tracks, &shapes::pooled(&tracks)),
        &config(),
        &Tunables::DEFAULT,
    );

    let second_half = metre_samples(&[(1700.0, 0.0), (2800.0, 0.0)], 10.0);
    let first_half = metre_samples(&[(200.0, 0.0), (1300.0, 0.0)], 10.0);
    let on = |samples: &[GpsPoint]| -> Vec<&FrequentSection> {
        out.sections
            .iter()
            .filter(|s| samples.iter().any(|p| min_dist(p, &s.polyline) < 50.0))
            .collect()
    };
    let late = on(&second_half);
    let early = on(&first_half);
    assert!(
        late.iter().any(|s| s.visit_count >= 12),
        "the shared half must count all twelve: {:?}",
        late.iter().map(|s| s.visit_count).collect::<Vec<_>>()
    );
    assert!(
        early.iter().any(|s| s.visit_count == 9),
        "the first half counts its nine"
    );
    for s in &out.sections {
        let in_first = first_half.iter().any(|p| min_dist(p, &s.polyline) < 50.0);
        let in_second = second_half.iter().any(|p| min_dist(p, &s.polyline) < 50.0);
        assert!(!(in_first && in_second), "{}: spans the join", s.id);
    }

    let join = metre_samples(&[(1500.0, 0.0)], 10.0);
    let record = out
        .boundaries
        .iter()
        .find(|r| matches!(r.reason, BoundaryReason::Terminus { .. }))
        .expect("a terminus boundary record");
    let at = GpsPoint::new(record.latitude, record.longitude);
    assert!(
        haversine_distance(&at, &join[0]) < 150.0,
        "record sits at the 1500 m mark"
    );
    if let BoundaryReason::Terminus {
        through, ending, ..
    } = record.reason
    {
        assert_eq!(through, 9);
        assert_eq!(ending, 3);
    }
}

/// One late starter is below the support floor, so it is attrition and
/// the corridor stays whole.
#[test]
fn a_lone_start_is_attrition_and_the_corridor_stays_whole() {
    let tracks = shapes::late_starters(9, 1);
    let out = detect_batch(
        &DetectInput::new(&tracks, &shapes::pooled(&tracks)),
        &config(),
        &Tunables::DEFAULT,
    );
    assert!(
        !out.boundaries
            .iter()
            .any(|r| matches!(r.reason, BoundaryReason::Terminus { .. })),
        "{:?}",
        out.boundaries
    );
}

/// A majority ending at the join is a traffic cliff, recorded as one and
/// not as a terminus.
#[test]
fn a_cliff_is_recorded_as_a_cliff_not_a_terminus() {
    let tracks = shapes::cliff_tail(10, 4);
    let out = detect_batch(
        &DetectInput::new(&tracks, &shapes::pooled(&tracks)),
        &config(),
        &Tunables::DEFAULT,
    );
    assert!(
        out.boundaries
            .iter()
            .any(|r| matches!(r.reason, BoundaryReason::TrafficCliff { .. }))
    );
    assert!(
        !out.boundaries
            .iter()
            .any(|r| matches!(r.reason, BoundaryReason::Terminus { .. }))
    );
}

// ------------------------------------------------------ forced rides

/// The relaxed bar a ride the athlete attaches by hand gets. Mirrors
/// `FORCED_PROXIMITY_FACTOR` in veloqrs, which sets the same lateral
/// tolerance on [`PreparedLine`].
const FORCED_PROXIMITY_FACTOR: f64 = 2.5;

/// `points` points `spacing_m` apart going north, `east_m` east, from
/// `start` points up the line.
fn northbound(points: usize, spacing_m: f64, east_m: f64, start: f64) -> Vec<GpsPoint> {
    let lat0 = 46.5_f64;
    let lng0 = 6.6_f64;
    let m_per_deg_lat = 111_320.0;
    let m_per_deg_lng = m_per_deg_lat * lat0.to_radians().cos();
    (0..points)
        .map(|i| {
            GpsPoint::new(
                lat0 + (start + i as f64) * spacing_m / m_per_deg_lat,
                lng0 + east_m / m_per_deg_lng,
            )
        })
        .collect()
}

/// Every traversal of `line` by a ride attached by hand, as its rows.
fn forced_rows(line: &[GpsPoint], ride: &[GpsPoint]) -> Vec<SectionPortion> {
    let config = config();
    let lateral_m = config.proximity_threshold * FORCED_PROXIMITY_FACTOR - GROUND_TOL_M;
    PreparedLine::with_lateral_tolerance(line, &config, lateral_m)
        .expect("a line of two points or more")
        .portions("ride", ride)
}

/// Scenario: a 150 m line, and a forced ride that runs 100 points of
/// approach, the line, and 100 points of run-out, all on the line's axis.
/// Expected behaviour: one pass whose ends sit within one point of the
/// line's, so the section gets one row and not two.
#[test]
fn a_forced_ride_with_approach_and_run_out_is_one_pass() {
    let spacing = 11.1_f64;
    let lead = 100;
    let points = (150.0 / spacing).round() as usize + 1;
    let line = northbound(points, spacing, 0.0, lead as f64);
    let ride = northbound(points + 2 * lead, spacing, 0.0, 0.0);

    let rows = forced_rows(&line, &ride);

    assert_eq!(rows.len(), 1, "{rows:?}");
    let row = &rows[0];
    assert!((row.start_index as usize).abs_diff(lead) <= 1, "{row:?}");
    assert!(
        (row.end_index as usize).abs_diff(lead + points) <= 1,
        "{row:?}"
    );
}

/// Scenario: a forced ride starts on a 150 m line and runs it to its far
/// end, turns, runs back 10 m to one side, then runs it again. The return
/// sits in one range with the ride after it, so the pass before the ride
/// is only found by the leg-ahead step.
/// Expected behaviour: three passes, one per traversal.
#[test]
fn a_forced_return_held_with_the_ride_after_it_is_a_pass() {
    let spacing = 11.1_f64;
    let points = (150.0 / spacing).round() as usize + 1;
    let line = northbound(points, spacing, 0.0, 0.0);
    let out = northbound(points, spacing, 0.0, 0.0);
    let back: Vec<GpsPoint> = northbound(points, spacing, 10.0, 0.0)
        .into_iter()
        .rev()
        .collect();
    let mut ride = out.clone();
    ride.extend(back);
    ride.extend(out);

    let rows = forced_rows(&line, &ride);

    assert_eq!(rows.len(), 3, "{rows:?}");
}

/// Scenario: a 166 m line in the middle of a 115-point leg out and the
/// same leg back, both on the line's axis, so the turn is 544 m past the
/// line's end and the run-out after the first pass leaves the forced
/// tolerance before the turn.
/// Expected behaviour: two passes, one per traversal, and no row for the
/// run-out after the first.
#[test]
fn a_forced_run_out_that_leaves_the_tolerance_before_the_turn_is_not_a_pass() {
    let spacing = 11.1_f64;
    let leg = 115;
    let out = northbound(leg, spacing, 0.0, 0.0);
    let mut ride = out.clone();
    ride.extend(out.iter().rev().copied());
    let line = northbound(16, spacing, 0.0, 50.0);

    let rows = forced_rows(&line, &ride);

    assert_eq!(rows.len(), 2, "{rows:?}");
    let near = |row: &SectionPortion, s: usize, e: usize| {
        (row.start_index as usize).abs_diff(s) <= 1 && (row.end_index as usize).abs_diff(e) <= 1
    };
    assert!(near(&rows[0], 50, 66), "{rows:?}");
    assert!(near(&rows[1], 164, 180), "{rows:?}");
}

/// A ride that goes out along `line`, back along it `back_east_m` east of
/// the axis (reversed), then out again `third_east_m` east of it.
fn out_back_out(points: usize, spacing: f64, back_east_m: f64, third_east_m: f64) -> Vec<GpsPoint> {
    let mut ride = northbound(points, spacing, 0.0, 0.0);
    ride.extend(
        northbound(points, spacing, back_east_m, 0.0)
            .into_iter()
            .rev(),
    );
    ride.extend(northbound(points, spacing, third_east_m, 0.0));
    ride
}

/// Every traversal of `line` by a ride held to the detector's bar.
fn detector_rows(line: &[GpsPoint], ride: &[GpsPoint]) -> Vec<SectionPortion> {
    PreparedLine::new(line, &config())
        .expect("a line of two points or more")
        .portions("ride", ride)
}

/// Scenario: a 150 m line ridden out, back on the axis, and out again
/// 30 m east, so the splitter makes one range of the three legs and the
/// trimmed pass is the first leg.
/// Expected behaviour: three passes at the detector bar and at the forced
/// bar.
#[test]
fn a_retraced_line_with_the_third_leg_off_axis_is_three_passes() {
    let spacing = 11.1_f64;
    let points = (150.0 / spacing).round() as usize + 1;
    let line = northbound(points, spacing, 0.0, 0.0);
    let ride = out_back_out(points, spacing, 0.0, 30.0);

    let forced = forced_rows(&line, &ride);
    let detected = detector_rows(&line, &ride);

    assert_eq!(forced.len(), 3, "forced {forced:?}");
    assert_eq!(detected.len(), 3, "detector {detected:?}");
}

/// Scenario: a 150 m line ridden out, back and out again, every leg on the
/// axis, so the ground run is trimmed to the middle leg and the third is
/// behind it.
/// Expected behaviour: three passes at the detector bar and at the forced
/// bar.
#[test]
fn a_retraced_line_on_one_axis_is_three_passes() {
    let spacing = 11.1_f64;
    let points = (150.0 / spacing).round() as usize + 1;
    let line = northbound(points, spacing, 0.0, 0.0);
    let ride = out_back_out(points, spacing, 0.0, 0.0);

    let forced = forced_rows(&line, &ride);
    let detected = detector_rows(&line, &ride);

    assert_eq!(forced.len(), 3, "forced {forced:?}");
    assert_eq!(detected.len(), 3, "detector {detected:?}");
}

#[test]
fn a_straight_stretch_survives_a_folded_neighbour_sharing_its_end() {
    // Scenario: ten rides run a straight 210 m stretch whole, and three
    // walks leave from its far end, 140 m out and 140 m back 20 m aside, so
    // their legs are under the section floor and the fold orphans.
    // Expected behaviour: the stretch the ten ride whole is not a hairpin
    // and is not orphaned: a section is drawn over it, with the ten as
    // members.
    let ride = metre_samples(&[(0.0, 0.0), (210.0, 0.0)], 10.0);
    let walk = metre_samples(
        &[(70.0, 0.0), (210.0, 0.0), (210.0, 20.0), (70.0, 20.0)],
        10.0,
    );
    let mut tracks: Tracks = (0..10)
        .map(|k| (format!("ride{k}"), ride.clone()))
        .collect();
    tracks.extend((0..3).map(|k| (format!("walk{k}"), walk.clone())));
    let sections = detect(&tracks);
    dump(&sections);
    let stretch = metre_samples(&[(20.0, 0.0), (190.0, 0.0)], 10.0);
    let drawn: Vec<_> = sections
        .iter()
        .filter(|s| coverage(&stretch, std::slice::from_ref(s), 30.0) >= 0.9)
        .collect();
    assert!(
        drawn.iter().any(|s| s.activity_ids.len() >= 10),
        "no section over the stretch with its ten riders: {:?}",
        sections
            .iter()
            .map(|s| (s.distance_meters.round(), s.activity_ids.len()))
            .collect::<Vec<_>>()
    );
}

#[test]
fn a_detour_split_by_a_drawn_lines_ring_is_still_drawn() {
    // Scenario: twelve of sixteen outings ride a 400 m detour off a
    // corridor, out and back along one line. The corridor's line leaves
    // the detour's cell beside it held back and one cell beyond it
    // pooled, each under the 150 m floor alone, both carrying only the
    // twelve detour riders.
    // Expected behaviour: the held cell joins the pooled one before the
    // floor, so the detour is drawn with its riders' traversals instead
    // of vanishing.
    let tracks = shapes::corridor_with_a_detour();
    let sections = detect(&tracks);
    dump(&sections);
    assert_catalogue_invariants(&tracks, &sections);
    let detour = metre_samples(&[(320.0, 130.0), (320.0, 390.0)], 10.0);
    let drawn: Vec<&FrequentSection> = sections
        .iter()
        .filter(|s| coverage(&detour, std::slice::from_ref(s), 30.0) >= 0.9)
        .collect();
    assert!(
        drawn.iter().any(|s| s.visit_count >= 12),
        "no section over the detour with its twelve riders: {:?}",
        sections
            .iter()
            .map(|s| (s.distance_meters.round(), s.visit_count))
            .collect::<Vec<_>>()
    );
}

// ------------------------------------------------------ projection latitude

/// A north-south corridor ridden by `count` outings from `y0` to `y1`, with
/// staggered ends, east of the origin.
fn meridian_corridor(prefix: &str, count: usize, y0: f64, y1: f64) -> Tracks {
    (0..count)
        .map(|i| {
            let stagger = 40.0 * i as f64;
            let lateral = 9.0 * i as f64;
            let path = shapes::densify(&[(lateral, y0 - stagger), (lateral, y1 + stagger)]);
            (
                format!("{prefix}_{i}"),
                shapes::track(&shapes::wobble(&path, 2.5, i as f64 * 0.7)),
            )
        })
        .collect()
}

fn ends_of(sections: &[FrequentSection]) -> Vec<[i64; 4]> {
    let mut out: Vec<[i64; 4]> = sections
        .iter()
        .filter_map(|s| {
            let (a, b) = (s.polyline.first()?, s.polyline.last()?);
            let q = |v: f64| (v * 1e6).round() as i64;
            Some([q(a.latitude), q(a.longitude), q(b.latitude), q(b.longitude)])
        })
        .collect();
    out.sort_unstable();
    out
}

/// Scenario: one cluster spans two latitude bands, and a pool of the southern
/// outings alone would project at the southern band's mean.
/// Expected behaviour: given the whole cluster's latitude, that pool cuts the
/// same ground the whole cluster cuts for those outings.
#[test]
fn a_pool_narrower_than_its_cluster_cuts_on_the_clusters_grid_when_given_its_latitude() {
    let south = meridian_corridor("south", 6, 0.0, 15_000.0);
    let north = meridian_corridor("north", 6, 20_000.0, 40_000.0);
    let whole: Tracks = south.iter().chain(north.iter()).cloned().collect();
    let sports = shapes::pooled(&whole);
    let cfg = config();
    let tun = Tunables::DEFAULT;

    let cluster_lat =
        tracematch::sections::cluster_projection_lat(whole.iter().map(|(_, p)| p.as_slice()), &tun);
    let pool_lat =
        tracematch::sections::cluster_projection_lat(south.iter().map(|(_, p)| p.as_slice()), &tun);
    assert!(
        (cluster_lat - pool_lat).abs() > 0.05,
        "fixture must put the pool on another lattice step"
    );

    let from_whole = detect_batch(&DetectInput::new(&whole, &sports), &cfg, &tun);
    let south_ids: std::collections::HashSet<&str> =
        south.iter().map(|(id, _)| id.as_str()).collect();
    let expected: Vec<FrequentSection> = from_whole
        .sections
        .into_iter()
        .filter(|s| {
            s.activity_ids
                .iter()
                .all(|id| south_ids.contains(id.as_str()))
        })
        .collect();
    assert!(
        !expected.is_empty(),
        "the southern ground must yield sections"
    );

    let given = detect_batch(
        &DetectInput::new(&south, &sports).with_projection_lat(cluster_lat),
        &cfg,
        &tun,
    );
    assert_eq!(ends_of(&given.sections), ends_of(&expected));

    let own = detect_batch(&DetectInput::new(&south, &sports), &cfg, &tun);
    assert_ne!(
        ends_of(&own.sections),
        ends_of(&expected),
        "without the latitude the pool projects at its own mean"
    );
}

/// Expected behaviour: a latitude off the lattice is snapped to it, so the
/// pool lands on a grid a full run could use; none given changes nothing.
#[test]
fn a_projection_latitude_off_the_lattice_is_snapped_and_absent_changes_nothing() {
    let tracks = meridian_corridor("lone", 6, 0.0, 15_000.0);
    let sports = shapes::pooled(&tracks);
    let cfg = config();
    let tun = Tunables::DEFAULT;
    let own = cluster_lat(&tracks, &tun);
    let base = detect_batch(&DetectInput::new(&tracks, &sports), &cfg, &tun);
    let same = detect_batch(
        &DetectInput::new(&tracks, &sports).with_projection_lat(own),
        &cfg,
        &tun,
    );
    assert_eq!(ends_of(&same.sections), ends_of(&base.sections));
    let nudged = detect_batch(
        &DetectInput::new(&tracks, &sports).with_projection_lat(own + tun.ref_lat_quant_deg * 0.2),
        &cfg,
        &tun,
    );
    assert_eq!(ends_of(&nudged.sections), ends_of(&base.sections));
}

fn cluster_lat(tracks: &Tracks, tun: &Tunables) -> f64 {
    tracematch::sections::cluster_projection_lat(tracks.iter().map(|(_, p)| p.as_slice()), tun)
}

/// `few` outings on a 2 km line and `many` on one 40 m beside it, the
/// whole corpus moved `dlat` degrees north of the shapes' base latitude.
fn near_parallel_lines(few: usize, many: usize, dlat: f64) -> Tracks {
    let line = |name: &str, i: usize, y: f64| {
        let path = shapes::densify(&[(0.0, y), (2000.0, y)]);
        (
            format!("{name}_{i}"),
            shapes::track(&shapes::wobble(&path, 1.0, i as f64 * 1.7)),
        )
    };
    let tracks: Tracks = (0..few)
        .map(|i| line("few", i, 0.0))
        .chain((0..many).map(|i| line("many", i, 40.0)))
        .collect();
    shapes::translate_deg(tracks, dlat, 0.0)
}

/// Whether `a` and `b` each lie within `tol` of the other over `share`
/// of their points.
fn draw_each_other(a: &FrequentSection, b: &FrequentSection, tol: f64, share: f64) -> bool {
    let within = |x: &FrequentSection, y: &FrequentSection| {
        coverage(&x.polyline, std::slice::from_ref(y), tol) >= share
    };
    within(a, b) && within(b, a)
}

#[test]
fn two_sections_never_draw_the_same_path() {
    // Scenario: a quiet line and a busier one 40 m beside it. A cell edge
    // between close paths can make one road two nodes, and once the first
    // section's line flips onto the other path both draw it.
    // Expected behaviour: no two sections cover each other within 10 m.
    let tracks = near_parallel_lines(15, 40, 0.0);
    let sections = detect(&tracks);
    dump(&sections);
    for (i, a) in sections.iter().enumerate() {
        for b in &sections[i + 1..] {
            assert!(
                !draw_each_other(a, b, 10.0, 0.85),
                "{} and {} draw the same path",
                a.id,
                b.id
            );
        }
    }
}

#[test]
fn paths_forty_metres_apart_both_survive_at_another_latitude() {
    // The same ground at 46.07, where a cell edge splits the road in two:
    // the lines sit 40 m apart, and a new path is what the athlete should
    // see.
    let tracks = near_parallel_lines(15, 40, 0.07);
    let sections = detect(&tracks);
    dump(&sections);
    assert_eq!(sections.len(), 2, "both paths keep a line");
    let quiet = metre_samples(&[(200.0, 0.0), (1800.0, 0.0)], 10.0);
    let busy = metre_samples(&[(200.0, 40.0), (1800.0, 40.0)], 10.0);
    let moved = |s: Vec<GpsPoint>| {
        shapes::translate_deg(vec![("s".to_string(), s)], 0.07, 0.0)
            .pop()
            .unwrap()
            .1
    };
    for line in [moved(quiet), moved(busy)] {
        assert!(
            coverage(&line, &sections, 10.0) >= 0.8,
            "a path 40 m from another lost its line"
        );
    }
}

/// Distance from `p` to the nearest segment of `track`, in a local plane.
fn track_offset(p: &GpsPoint, track: &[GpsPoint]) -> f64 {
    let m_lng = 111_320.0 * p.latitude.to_radians().cos();
    let xy = |q: &GpsPoint| {
        (
            (q.longitude - p.longitude) * m_lng,
            (q.latitude - p.latitude) * 111_132.0,
        )
    };
    track
        .windows(2)
        .map(|w| {
            let (a, b) = (xy(&w[0]), xy(&w[1]));
            let (dx, dy) = (b.0 - a.0, b.1 - a.1);
            let len2 = dx * dx + dy * dy;
            let t = if len2 > 0.0 {
                (-(a.0 * dx + a.1 * dy) / len2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            (a.0 + t * dx).hypot(a.1 + t * dy)
        })
        .fold(f64::INFINITY, f64::min)
}

/// The section's members whose own track lies within 20 m of the line at
/// the 95th percentile, judged at stations every 5 m along it.
fn members_on_line<'a>(s: &'a FrequentSection, tracks: &[(String, Vec<GpsPoint>)]) -> Vec<&'a str> {
    let stations = metre_samples_along(&s.polyline, 5.0);
    s.activity_ids
        .iter()
        .filter(|id| {
            let track = &tracks
                .iter()
                .find(|(t, _)| t == *id)
                .expect("member track")
                .1;
            let mut d: Vec<f64> = stations.iter().map(|p| track_offset(p, track)).collect();
            d.sort_by(|a, b| a.total_cmp(b));
            d[((d.len() - 1) as f64 * 0.95).round() as usize] < 20.0
        })
        .map(String::as_str)
        .collect()
}

/// Points every `step` metres along a polyline, both ends included.
fn metre_samples_along(line: &[GpsPoint], step: f64) -> Vec<GpsPoint> {
    let mut out = vec![line[0]];
    let mut next = step;
    let mut walked = 0.0;
    for w in line.windows(2) {
        let d = haversine_distance(&w[0], &w[1]);
        while next <= walked + d && d > 0.0 {
            let t = (next - walked) / d;
            out.push(GpsPoint::new(
                w[0].latitude + t * (w[1].latitude - w[0].latitude),
                w[0].longitude + t * (w[1].longitude - w[0].longitude),
            ));
            next += step;
        }
        walked += d;
    }
    out.push(line[line.len() - 1]);
    out
}

#[test]
fn a_drawn_line_lies_on_the_rides_it_lists() {
    // Scenario: sixteen outings ride one corridor and five run a lane 25 m
    // beside it for its middle third, placed where the medoid's sampled
    // scoring picks their lane.
    // Expected behaviour: all twenty-one stay members, and the line is
    // drawn where the sixteen ride, not on the lane only five do.
    let tracks = shapes::sampled_lane(21);
    let sections = detect(&tracks);
    dump(&sections);
    assert_catalogue_invariants(&tracks, &sections);
    assert_eq!(sections.len(), 1, "the corridor is one section");
    let s = &sections[0];
    assert_eq!(s.activity_ids.len(), 21, "every outing stays listed");
    let on = members_on_line(s, &tracks);
    assert!(
        on.len() >= 16,
        "the line lies on {} of its {} members: {on:?}",
        on.len(),
        s.activity_ids.len()
    );
}
