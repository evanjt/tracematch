#[test]
fn a_short_line_mostly_its_own_ground_is_not_a_backoff_duplicate() {
    // 184 m line, 40 m of it on accepted ground, 144 m fresh.
    assert!(!render_is_duplicate(true, 144.0, 184.0, 150.0));
}

#[test]
fn a_short_line_mostly_represented_is_a_backoff_duplicate() {
    assert!(render_is_duplicate(true, 60.0, 184.0, 150.0));
}

#[test]
fn a_long_line_is_held_to_the_fixed_minimum() {
    assert!(render_is_duplicate(true, 149.0, 900.0, 150.0));
    assert!(!render_is_duplicate(true, 150.0, 900.0, 150.0));
}

#[test]
fn a_probe_whose_run_is_what_a_line_owes_stands_whole() {
    // 223 m probe, head on a neighbour's mouth, 147 m fresh: a trim to the
    // run would be under the floor, backing off would drop ground the
    // render check would keep.
    assert_eq!(run_choice(147.0, 223.0, 150.0), RunChoice::KeepWhole);
    assert_eq!(run_choice(150.0, 223.0, 150.0), RunChoice::Trim);
    assert_eq!(run_choice(100.0, 223.0, 150.0), RunChoice::BackOff);
    assert_eq!(run_choice(0.0, 223.0, 150.0), RunChoice::BackOff);
}

#[test]
fn a_long_probe_owes_the_fixed_minimum_as_a_run() {
    assert_eq!(run_choice(149.0, 900.0, 150.0), RunChoice::BackOff);
}

#[test]
fn a_line_touching_nothing_is_never_a_duplicate() {
    assert!(!render_is_duplicate(false, 0.0, 184.0, 150.0));
}

use super::*;

fn winding_line(points: usize) -> Vec<GpsPoint> {
    let (mut lat, mut lng, mut heading) = (46.2_f64, 7.35_f64, 0.3_f64);
    let mut s = 7_u64;
    (0..points)
        .map(|_| {
            s = s
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            heading += ((s >> 33) as f64 / f64::from(u32::MAX) - 0.5) * 0.3;
            lat += 8.0 * heading.cos() / M_PER_DEG_LAT;
            lng += 8.0 * heading.sin() / (M_PER_DEG_LNG_EQUATOR * lat.to_radians().cos());
            GpsPoint::new(lat, lng)
        })
        .collect()
}

/// Whether `q` lies within `cell_m` of any segment, measuring every one.
fn near_by_every_segment(index: &SegmentIndex, q: (f64, f64)) -> bool {
    index.segments.iter().any(|&(a, b)| {
        let (sx, sy) = (b.0 - a.0, b.1 - a.1);
        let l2 = sx * sx + sy * sy;
        let f = if l2 > 0.0 {
            (((q.0 - a.0) * sx + (q.1 - a.1) * sy) / l2).clamp(0.0, 1.0)
        } else {
            0.0
        };
        f64::hypot(q.0 - (a.0 + sx * f), q.1 - (a.1 + sy * f)) <= index.cell_m
    })
}

/// Scenario: points on a winding line, beside it, and at, just inside and
/// just outside the tolerance from it.
///
/// Expected behaviour: the index answers exactly as measuring every
/// segment does, the edge of the tolerance included.
#[test]
fn segment_index_near_matches_measuring_every_segment() {
    let line = winding_line(400);
    let tol = 12.0;
    let index = SegmentIndex::new(TrackView::from(&line), line[0].latitude, tol);
    let mut checked = 0;
    for w in line.windows(2) {
        let (a, b) = (index.xy(&w[0]), index.xy(&w[1]));
        let (mx, my) = ((a.0 + b.0) / 2.0, (a.1 + b.1) / 2.0);
        let len = f64::hypot(b.0 - a.0, b.1 - a.1);
        let (nx, ny) = (-(b.1 - a.1) / len, (b.0 - a.0) / len);
        for d in [
            0.0,
            3.0,
            tol * (1.0 - 1e-12),
            tol,
            tol * (1.0 + 1e-12),
            tol * 1.5,
            tol * 2.5,
        ] {
            for side in [-1.0, 1.0] {
                let q = (mx + side * d * nx, my + side * d * ny);
                let p = GpsPoint::new(q.1 / index.m_lat, q.0 / index.m_lng);
                let q = index.xy(&p);
                assert_eq!(
                    index.near(&p),
                    near_by_every_segment(&index, q),
                    "offset {d} m"
                );
                checked += 1;
            }
        }
    }
    assert!(checked > 5000);
}

/// Scenario: a ride that runs the line, each point within a metre of it.
///
/// Expected behaviour: each point settles in its own cell, so the index
/// measures a handful of segments for it, not the whole block's.
#[cfg(feature = "counters")]
#[test]
fn a_point_on_the_line_settles_in_its_own_cell() {
    let line = winding_line(2000);
    let index = SegmentIndex::new(TrackView::from(&line), line[0].latitude, 12.0);
    NEAR_SEGMENT_TESTS.with(|n| n.set(0));
    for p in &line {
        assert!(index.near(p));
    }
    let per_point = NEAR_SEGMENT_TESTS.with(std::cell::Cell::get) as f64 / line.len() as f64;
    assert!(per_point < 10.0, "{per_point:.1} segments measured a point");
}

/// The splitter as it ran when every point of the previous pass was
/// probed for each resumed stretch.
fn simple_pass_ranges_by_full_probe(
    pts: &[GpsPoint],
    fine: &CellGrid,
    tun: &Tunables,
) -> Vec<(usize, usize)> {
    let ref_lat = pts.iter().map(|p| p.latitude).fold(f64::MIN, f64::max);
    let mut out: Vec<(usize, usize)> = Vec::new();
    let mut visited = CellMap::default();
    let mut base = 0usize;
    while base + 1 < pts.len() {
        let (s, e) = simple_pass_range(TrackView::from(&pts[base..]), fine, tun, &mut visited);
        if e <= s + 1 {
            break;
        }
        let next = (base + s, base + e);
        match out.last_mut() {
            Some(prev) => {
                let reach =
                    RunReach::new(TrackView::from(&pts[next.0..next.1]), ref_lat, GROUND_TOL_M);
                let prev_pts = &pts[prev.0..prev.1];
                let covered = prev_pts.iter().filter(|p| reach.near(p)).count();
                if 2 * covered >= prev_pts.len() {
                    out.push(next);
                } else {
                    prev.1 = next.1;
                }
            }
            None => out.push(next),
        }
        base += e;
    }
    out
}

/// A long ride of straight legs with a short sharp spur every few
/// hundred metres, which the splitter cuts and rejoins, plus a return
/// leg now and then that it keeps.
fn ride_with_false_cuts(spurs: usize, seed: u64) -> Vec<GpsPoint> {
    let mut state = seed
        .wrapping_mul(6364136223846793005)
        .wrapping_add(1442695040888963407);
    let mut next = move |n: u64| {
        state = state
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        (state >> 33) % n
    };
    let (mut x, mut y) = (0.0_f64, 0.0_f64);
    let mut corners = vec![(x, y)];
    for k in 0..spurs {
        let leg = 150.0 + next(200) as f64;
        let rise = (next(60) as f64) - 30.0;
        x += leg;
        y += rise;
        corners.push((x, y));
        let spur = 20.0 + next(40) as f64;
        corners.push((x + spur, y + 15.0));
        corners.push((x + 5.0, y + 2.0));
        if k % 25 == 24 {
            // A return along the ground just ridden.
            let back = corners[corners.len() - 40.min(corners.len() - 1)];
            corners.push((back.0, back.1 + 8.0));
            corners.push((x + 5.0, y + 8.0));
        }
    }
    sampled(&corners)
}

/// Scenario: rides with many cuts the splitter rejoins and some it
/// keeps.
/// Expected behaviour: probing only the previous pass's points that a
/// resumed stretch can reach leaves every range as probing them all did.
#[test]
fn candidate_probing_keeps_every_range() {
    let line = sampled(&[(0.0, 0.0), (500.0, 0.0)]);
    let matcher = LineMatcher::new(TrackView::from(&line), &SectionConfig::default());
    let mut kept = 0;
    let mut rejoined = 0;
    for seed in 0..12 {
        let track = ride_with_false_cuts(60 + 10 * seed as usize, seed);
        let got = simple_pass_ranges(
            TrackView::from(&track),
            &matcher.pass_grid,
            &Tunables::DEFAULT,
        );
        let want = simple_pass_ranges_by_full_probe(&track, &matcher.pass_grid, &Tunables::DEFAULT);
        assert_eq!(got, want, "seed {seed}");
        kept += got.len();
        rejoined += 1;
    }
    assert!(kept > 12 && rejoined == 12);
}

/// Scenario: a long ride that the splitter cuts many times and rejoins.
/// Expected behaviour: the work to settle the cuts follows the stretches
/// that can be covered, not the growing pass, so it stays near the
/// ride's point count.
#[cfg(feature = "counters")]
#[test]
fn covering_work_does_not_grow_with_the_pass() {
    let line = sampled(&[(0.0, 0.0), (500.0, 0.0)]);
    let matcher = LineMatcher::new(TrackView::from(&line), &SectionConfig::default());
    let track = ride_with_false_cuts(600, 7);
    COVERS_PROBES.with(|n| n.set(0));
    let got = simple_pass_ranges(
        TrackView::from(&track),
        &matcher.pass_grid,
        &Tunables::DEFAULT,
    );
    let probes = COVERS_PROBES.with(std::cell::Cell::get);
    eprintln!(
        "points {} ranges {} probes {probes}",
        track.len(),
        got.len()
    );
    assert!(
        probes < track.len() as u64,
        "{probes} probes for {} points",
        track.len()
    );
}

#[test]
fn node_cell_sets_iterate_in_a_fixed_order() {
    let node = Supernode {
        cells: (0..30).flat_map(|y| (0..30).map(move |x| (y, x))).collect(),
        tracks: Default::default(),
    };
    let order = |n: &Supernode| node_cell_sets(n).1.into_iter().collect::<Vec<_>>();
    assert_eq!(order(&node), order(&node));
}

/// Folds one track over its whole length on the default grids at
/// `ref_lat`, returning the coarse and pass maps it filled.
#[allow(clippy::type_complexity)]
fn fold_one(pts: &[GpsPoint], ref_lat: f64) -> (CellMap<TrackSet>, CellMap<FastMap<u32, u8>>) {
    let tun = Tunables::DEFAULT;
    let grid = CellGrid::new(100.0, ref_lat);
    let fine = CellGrid::new(100.0 / tun.pass_subgrid, ref_lat);
    let mut cell_tracks = Default::default();
    let mut cell_passes = Default::default();
    fold_track_into_grid(
        &grid,
        &fine,
        &mut cell_tracks,
        &mut Default::default(),
        &mut cell_passes,
        0,
        TrackView::from(pts),
        &[(0, pts.len() - 1)],
        &tun,
    );
    (cell_tracks, cell_passes)
}

/// A point `east_m` east and `north_m` north of a fixed origin.
fn at_m(east_m: f64, north_m: f64) -> GpsPoint {
    let lat0 = 46.5_f64;
    GpsPoint::new(
        lat0 + north_m / 111_132.0,
        6.6 + east_m / (111_320.0 * lat0.to_radians().cos()),
    )
}

/// A path through `corners`, sampled every 10 m.
fn sampled(corners: &[(f64, f64)]) -> Vec<GpsPoint> {
    let mut out = vec![at_m(corners[0].0, corners[0].1)];
    for w in corners.windows(2) {
        let ((x0, y0), (x1, y1)) = (w[0], w[1]);
        let steps = (f64::hypot(x1 - x0, y1 - y0) / 10.0).ceil().max(1.0) as usize;
        for k in 1..=steps {
            let f = k as f64 / steps as f64;
            out.push(at_m(x0 + (x1 - x0) * f, y0 + (y1 - y0) * f));
        }
    }
    out
}

/// Scenario: a 1 km line, and three outings on three days that weave
/// across it every 80 m, 150 m to either side, so every point of the
/// line lies within the ground tolerance of each outing somewhere, and
/// three more that ride the line end to end.
/// Expected behaviour: the weavers run no stretch of the line whole and
/// the floor finds none; the riders run all of it and the floor finds
/// the whole line, the same verdict the pass matcher gives each.
#[test]
fn an_outing_weaving_across_a_line_runs_no_stretch_of_it() {
    let line = sampled(&[(0.0, 0.0), (1000.0, 0.0)]);
    let weave = |phase: f64| {
        let corners: Vec<(f64, f64)> = (0..=13)
            .map(|k| {
                let side = if k % 2 == 0 { -150.0 } else { 150.0 };
                (-40.0 + phase + 80.0 * k as f64, side)
            })
            .collect();
        sampled(&corners)
    };
    let weavers = [weave(0.0), weave(20.0), weave(40.0)];
    let riders = [
        sampled(&[(-100.0, 5.0), (1100.0, 5.0)]),
        sampled(&[(-100.0, -5.0), (1100.0, -5.0)]),
        sampled(&[(1100.0, 0.0), (-100.0, 0.0)]),
    ];
    let config = SectionConfig::default();
    let matcher = LineMatcher::new(TrackView::from(&line), &config);
    let reach_of = |tracks: &[Vec<GpsPoint>]| {
        let named: Vec<(&str, TrackView)> = tracks
            .iter()
            .map(|t| ("outing", t.as_slice().into()))
            .collect();
        let portions: Vec<Portion> = tracks
            .iter()
            .enumerate()
            .map(|(t, pts)| (t, 0, pts.len(), 0.0))
            .collect();
        let epochs: Vec<Option<i64>> = (0..tracks.len()).map(|t| Some(t as i64 * 86_400)).collect();
        ContributorReach::new(&portions, &named, 46.5).floor_stretch(
            TrackView::from(&line),
            &epochs,
            tracks.len(),
            &config,
        )
    };

    for w in &weavers {
        assert!(
            matcher.passes(TrackView::from(w)).is_empty(),
            "a weaver counted as a pass"
        );
    }
    let found = reach_of(&weavers);
    assert!(
        found.is_err(),
        "the floor drew {found:?} that no weaver runs"
    );

    for r in &riders {
        assert_eq!(
            matcher.passes(TrackView::from(r)).len(),
            1,
            "a rider did not count"
        );
    }
    assert_eq!(reach_of(&riders), Ok((0, line.len() - 1)));
}

/// Scenario: a 700 m line, and a track that runs it end to end, turns
/// 20 m past the end and runs it back 8 m to one side, once or five
/// times over.
/// Expected behaviour: each leg is a pass of its own, the outbound
/// `Same` and the return reverse, so n reps count 2n passes.
#[test]
fn an_out_and_back_counts_each_leg_as_a_pass() {
    let line = sampled(&[(0.0, 0.0), (700.0, 0.0)]);
    let matcher = LineMatcher::new(TrackView::from(&line), &SectionConfig::default());
    let reps = |n: usize| {
        let mut corners = vec![(-30.0, 0.0)];
        for _ in 0..n {
            corners.extend([(720.0, 0.0), (720.0, 40.0), (-20.0, 40.0), (-20.0, 0.0)]);
        }
        sampled(&corners)
    };
    let one = reps(1);
    let passes = matcher.passes(TrackView::from(&one));
    assert_eq!(passes.len(), 2, "passes {passes:?}");
    assert!(passes[0].1 <= passes[1].0 + 1, "legs overlap {passes:?}");
    assert_eq!(matcher.passes(TrackView::from(&reps(5))).len(), 10);
}

/// Scenario: a 198 m line, and a track that rides it end to end, comes
/// back 30 m to one side of it, and rides it end to end again, the
/// return and the second ride held in one range by the splitter.
/// Expected behaviour: three passes, the middle one the return leg, so
/// the ride after a return does not swallow it.
#[test]
fn a_return_leg_held_with_the_ride_after_it_is_a_pass() {
    let line = sampled(&[(0.0, 0.0), (198.0, 0.0)]);
    let matcher = LineMatcher::new(TrackView::from(&line), &SectionConfig::default());
    let track = sampled(&[
        (-20.0, 0.0),
        (220.0, 0.0),
        (220.0, 30.0),
        (-20.0, 30.0),
        (-20.0, 0.0),
        (220.0, 0.0),
    ]);
    let cuts = simple_pass_ranges(
        TrackView::from(&track),
        &matcher.pass_grid,
        &Tunables::DEFAULT,
    );
    let passes = matcher.passes(TrackView::from(&track));
    assert_eq!(cuts.len(), 2, "the splitter left {cuts:?}");
    assert_eq!(passes.len(), 3, "passes {passes:?} of cuts {cuts:?}");
    assert!(
        passes.windows(2).all(|w| w[0].1 <= w[1].0 + 1),
        "passes overlap {passes:?}"
    );
}

/// Scenario: a 540 m line, and a track that rides the corridor for
/// 300 m, leaves it by 60 m for 100 m, rejoins at the start and runs
/// the whole line to the far end.
/// Expected behaviour: the run that covers the line whole is one pass,
/// whether or not the approach before it was.
#[test]
fn a_whole_run_after_a_partial_approach_is_a_pass() {
    let line = sampled(&[(0.0, 0.0), (540.0, 0.0)]);
    let matcher = LineMatcher::new(TrackView::from(&line), &SectionConfig::default());
    let track = sampled(&[
        (0.0, 0.0),
        (300.0, 0.0),
        (300.0, 60.0),
        (200.0, 60.0),
        (0.0, 0.0),
        (540.0, 0.0),
    ]);
    let passes = matcher.passes(TrackView::from(&track));
    assert_eq!(passes.len(), 1, "passes {passes:?}");
    let (s, e) = passes[0];
    assert!(
        track[s..e]
            .iter()
            .any(|p| crate::geo_utils::haversine_distance(p, &line[line.len() - 1]) < 10.0),
        "the pass {passes:?} does not reach the far end"
    );
}

/// Scenario: a 540 m line, and walks that run it end to end but turn
/// back inside it: one 60 m before the line's end, retracing 200 m and
/// going on to the end; one 140 m before it, retracing 300 m. The pass
/// splitter cuts each at its turns, so no range of either runs the
/// line whole.
/// Expected behaviour: each walk is one pass, and it reaches the line's
/// far end.
#[test]
fn a_walk_cut_inside_the_line_is_a_pass_where_it_runs_the_line_whole() {
    let line = sampled(&[(0.0, 0.0), (540.0, 0.0)]);
    let matcher = LineMatcher::new(TrackView::from(&line), &SectionConfig::default());
    let far_end = |track: &[GpsPoint], (s, e): (usize, usize)| {
        track[s..e]
            .iter()
            .any(|p| crate::geo_utils::haversine_distance(p, &line[line.len() - 1]) < 25.0)
    };
    let walks = [
        (
            "turns short of the end",
            vec![
                (-30.0, 0.0),
                (480.0, 0.0),
                (480.0, 8.0),
                (280.0, 8.0),
                (280.0, 0.0),
                (570.0, 0.0),
            ],
        ),
        (
            "turns back twice over",
            vec![
                (-30.0, 0.0),
                (400.0, 0.0),
                (400.0, 8.0),
                (100.0, 8.0),
                (100.0, 0.0),
                (570.0, 0.0),
            ],
        ),
    ];
    for (name, corners) in walks {
        let track = sampled(&corners);
        let cuts = simple_pass_ranges(
            TrackView::from(&track),
            &matcher.pass_grid,
            &Tunables::DEFAULT,
        );
        let passes = matcher.passes(TrackView::from(&track));
        assert!(cuts.len() > 1, "{name}: the splitter left {cuts:?} whole");
        assert_eq!(
            passes.len(),
            1,
            "{name}: passes {passes:?} of cuts {cuts:?}"
        );
        assert!(
            far_end(&track, passes[0]),
            "{name}: pass {passes:?} stops short"
        );
    }
}

/// Scenario: a 200 m line, and a track that runs it Reverse, turns
/// within 20 m of the end without leaving the corridor, and runs it
/// Same.
/// Expected behaviour: two passes.
#[test]
fn a_turn_inside_the_corridor_yields_both_legs() {
    let line = sampled(&[(0.0, 0.0), (200.0, 0.0)]);
    let matcher = LineMatcher::new(TrackView::from(&line), &SectionConfig::default());
    let track = sampled(&[(220.0, 0.0), (-15.0, 0.0), (220.0, 0.0)]);
    let passes = matcher.passes(TrackView::from(&track));
    assert_eq!(passes.len(), 2, "passes {passes:?}");
}

/// Scenario: five walks, each 200 m out along a path, a turn, and 200 m
/// back 20 m to one side of it.
/// Expected behaviour: the detector draws one leg of the hairpin, not
/// both, so each walk passes the section twice, the outbound leg `Same`
/// and the return `Reverse`, and the line is about one leg long.
#[test]
fn a_section_over_an_out_and_back_is_drawn_over_one_leg() {
    let walk = sampled(&[(0.0, 0.0), (200.0, 0.0), (200.0, 20.0), (0.0, 20.0)]);
    let tracks: Vec<(String, Vec<GpsPoint>)> =
        (0..5).map(|k| (format!("walk{k}"), walk.clone())).collect();
    let sections = detect_sections(&tracks, &[], &HashMap::new(), &SectionConfig::default());

    assert_eq!(
        sections.len(),
        1,
        "sections {:?}",
        sections
            .iter()
            .map(|s| s.distance_meters)
            .collect::<Vec<_>>()
    );
    let section = &sections[0];
    assert!(
        (150.0..=260.0).contains(&section.distance_meters),
        "the line is {:.0} m, a leg is 200 m and the hairpin 420 m",
        section.distance_meters
    );
    let same = section
        .activity_portions
        .iter()
        .filter(|p| p.direction == crate::Direction::Same)
        .count();
    let reverse = section
        .activity_portions
        .iter()
        .filter(|p| p.direction == crate::Direction::Reverse)
        .count();
    assert_eq!((same, reverse), (5, 5));
    assert_eq!(section.visit_count, 10);
}

/// Scenario: five walks, each 100 to 140 m out along a path, a turn, and
/// the same back 20 m to one side of it, so each leg is under the section
/// floor and the whole walk is over it.
/// Expected behaviour: no section is drawn over the folded walk, so none
/// of the sections turns back on itself.
#[test]
fn an_out_and_back_with_legs_under_the_floor_draws_no_folded_section() {
    for leg in [100.0, 120.0, 140.0] {
        let walk = sampled(&[(0.0, 0.0), (leg, 0.0), (leg, 20.0), (0.0, 20.0)]);
        let tracks: Vec<(String, Vec<GpsPoint>)> =
            (0..5).map(|k| (format!("walk{k}"), walk.clone())).collect();
        let sections = detect_sections(&tracks, &[], &HashMap::new(), &SectionConfig::default());
        let folded: Vec<_> = sections
            .iter()
            .filter(|s| hairpin_turn(TrackView::from(&s.polyline)).is_some())
            .map(|s| (s.distance_meters, s.visit_count))
            .collect();
        assert!(
            folded.is_empty(),
            "{leg} m legs: folded sections {folded:?}"
        );
    }
}

/// Scenario: eight walks out 140 m and back 20 m to one side, whose legs
/// are under the section floor, and four straight rides over the same
/// ground that are over it.
/// Expected behaviour: the ground is drawn from a straight ride rather than
/// orphaned with the folded walks, and no drawn section turns back on itself.
#[test]
fn straight_rides_keep_ground_shared_with_folded_walks() {
    let walk = sampled(&[(0.0, 0.0), (140.0, 0.0), (140.0, 20.0), (0.0, 20.0)]);
    let ride = sampled(&[(0.0, 10.0), (300.0, 10.0)]);
    let mut tracks: Vec<(String, Vec<GpsPoint>)> =
        (0..8).map(|k| (format!("walk{k}"), walk.clone())).collect();
    tracks.extend((0..4).map(|k| (format!("ride{k}"), ride.clone())));
    let sections = detect_sections(&tracks, &[], &HashMap::new(), &SectionConfig::default());
    let folded: Vec<_> = sections
        .iter()
        .filter(|s| hairpin_turn(TrackView::from(&s.polyline)).is_some())
        .map(|s| s.distance_meters)
        .collect();
    assert!(folded.is_empty(), "folded sections {folded:?}");
    assert!(
        sections.iter().any(|s| s.distance_meters >= 150.0),
        "no section drawn over the shared ground: {:?}",
        sections
            .iter()
            .map(|s| s.distance_meters)
            .collect::<Vec<_>>()
    );
}

/// Scenario: a hairpin line, 200 m out and 200 m back 20 m aside, the
/// same line turned end for end, a corner, a lap and a straight line.
/// Expected behaviour: only the hairpin turns back, at its apex, and the
/// leg kept is the same ground whichever way the line is stored.
#[test]
fn a_line_turns_back_only_over_ground_it_has_travelled() {
    let hairpin = sampled(&[(0.0, 0.0), (200.0, 0.0), (200.0, 20.0), (-20.0, 20.0)]);
    let apex = hairpin_turn(TrackView::from(&hairpin)).expect("the hairpin turns back");
    let x = (hairpin[apex].longitude - 6.6) * 111_320.0 * 46.5_f64.to_radians().cos();
    assert!((150.0..=250.0).contains(&x), "the turn is at {x:.0} m east");

    let (s, e) = single_leg(TrackView::from(&hairpin));
    let kept = crate::matching::calculate_route_distance(&hairpin[s..e]);
    assert!((200.0..=240.0).contains(&kept), "kept {kept:.0} m");

    let mut turned = hairpin.clone();
    turned.reverse();
    let (ts, te) = single_leg(TrackView::from(&turned));
    let mut a: Vec<_> = hairpin[s..e]
        .iter()
        .map(|p| (p.latitude, p.longitude))
        .collect();
    let mut b: Vec<_> = turned[ts..te]
        .iter()
        .map(|p| (p.latitude, p.longitude))
        .collect();
    a.sort_by(|x, y| x.partial_cmp(y).unwrap());
    b.sort_by(|x, y| x.partial_cmp(y).unwrap());
    assert_eq!(a, b, "the same leg whichever way the line is stored");

    let corner = sampled(&[(0.0, 0.0), (200.0, 0.0), (200.0, 200.0)]);
    let lap = sampled(&[
        (0.0, 0.0),
        (150.0, 0.0),
        (150.0, 150.0),
        (0.0, 150.0),
        (0.0, 0.0),
    ]);
    let straight = sampled(&[(0.0, 0.0), (400.0, 0.0)]);
    for (name, line) in [("corner", &corner), ("lap", &lap), ("line", &straight)] {
        assert_eq!(
            hairpin_turn(TrackView::from(line)),
            None,
            "{name} does not turn back"
        );
        assert_eq!(
            single_leg(TrackView::from(line)),
            (0, line.len()),
            "{name} is kept whole"
        );
    }
}

/// `corners` sampled every 10 m, with an elevation that climbs
/// `rise_per_m` for every metre of path walked, as a climb does.
fn sampled_climbing(corners: &[(f64, f64)], rise_per_m: f64) -> Vec<GpsPoint> {
    let flat = sampled(corners);
    let mut walked = 0.0;
    let mut out = Vec::with_capacity(flat.len());
    for (i, p) in flat.iter().enumerate() {
        if i > 0 {
            walked += crate::geo_utils::haversine_distance(&flat[i - 1], p);
        }
        out.push(GpsPoint::with_elevation(
            p.latitude,
            p.longitude,
            rise_per_m * walked,
        ));
    }
    out
}

/// Eight 150 m legs, 30 m apart, joined at their ends.
fn switchback_corners() -> Vec<(f64, f64)> {
    let mut corners = vec![(0.0, 0.0)];
    for leg in 0..8 {
        let y = 30.0 * leg as f64;
        let x_far = if leg % 2 == 0 { 150.0 } else { 0.0 };
        corners.push((x_far, y));
        corners.push((x_far, y + 30.0));
    }
    corners
}

/// Scenario: a climb of eight 150 m legs 30 m apart in plan, rising
/// 0.14 m for every metre walked, so a leg sits 25 m above the leg
/// beside it, past the elevation level tolerance.
/// Expected behaviour: the legs are stacked ground, not a return over
/// ground already travelled, so the climb is kept whole, walked up or
/// down.
#[test]
fn a_switchback_climb_is_kept_whole() {
    let climb = sampled_climbing(&switchback_corners(), 0.14);
    assert_eq!(single_leg(TrackView::from(&climb)), (0, climb.len()));
    let mut down = climb.clone();
    down.reverse();
    assert_eq!(
        single_leg(TrackView::from(&down)),
        (0, down.len()),
        "the climb walked down"
    );
}

/// Scenario: the same climb, then a descent that runs back east along
/// the road 30 m above its last leg for 150 m and on for 450 m more.
/// Expected behaviour: the road rejoins a tenth of the climb's ground,
/// so the walk is no out-and-back and neither part is dropped.
#[test]
fn a_descent_over_the_last_leg_of_a_climb_drops_neither() {
    let mut corners = switchback_corners();
    let top = *corners.last().unwrap();
    corners.extend([(600.0, top.1), (600.0, -150.0), (0.0, -150.0)]);
    let walk = sampled_climbing(&corners, 0.14);
    let down: Vec<GpsPoint> = {
        let mut line = walk.clone();
        let ascent = sampled(&switchback_corners()).len();
        let top_ele = line[ascent - 1].elevation.unwrap();
        let n = (line.len() - ascent) as f64;
        for (i, p) in line[ascent..].iter_mut().enumerate() {
            p.elevation = Some(top_ele * (1.0 - (i + 1) as f64 / n));
        }
        line
    };
    assert_eq!(single_leg(TrackView::from(&down)), (0, down.len()));
}

/// Scenario: the same eight legs with every point at one elevation, and
/// with none.
/// Expected behaviour: there is no level to tell the legs apart by, so
/// the line turns back over its own ground and is cut to one leg.
#[test]
fn a_climb_with_one_level_or_none_is_cut_to_one_leg() {
    let corners = switchback_corners();
    for (name, line) in [
        ("one level", sampled_climbing(&corners, 0.0)),
        ("no elevation", sampled(&corners)),
    ] {
        assert_ne!(
            single_leg(TrackView::from(&line)),
            (0, line.len()),
            "{name}"
        );
    }
}

/// Scenario: 200 m out up a hill, a turn, and 200 m back down it 20 m
/// aside, so the walk back reads the elevations the walk out did.
/// Expected behaviour: the return is at the level of the outbound
/// ground, so the line is cut to one leg.
#[test]
fn an_out_and_back_over_one_hill_still_turns_back() {
    let mut line = sampled_climbing(&[(0.0, 0.0), (200.0, 0.0)], 0.14);
    let top = line.last().unwrap().elevation.unwrap();
    let back = sampled(&[(200.0, 20.0), (0.0, 20.0)]);
    let n = back.len() as f64;
    line.extend(back.iter().enumerate().map(|(i, p)| {
        GpsPoint::with_elevation(p.latitude, p.longitude, top * (1.0 - i as f64 / (n - 1.0)))
    }));
    assert_ne!(single_leg(TrackView::from(&line)), (0, line.len()));
}

/// Scenario: walks that approach a turn along 60 to 600 m of path, turn
/// back, and walk 1.5 km away along a path 5 to 45 m aside, so the
/// approach lies within the ground tolerance of the start of the walk
/// away, sampled every 3, 6 and 10 m.
/// Expected behaviour: the walk away is drawn as the section's line and
/// the walk it was cut from counts it whole: the leg begins where the
/// pass counter begins the pass, not at the turn's apex, which the
/// counter places up to a few cells past the turn.
#[test]
fn a_line_cut_to_one_leg_is_a_pass_of_the_walk_it_was_cut_from() {
    let config = SectionConfig::default();
    for approach in [60.0, 100.0, 200.0, 300.0, 600.0] {
        for aside in [5.0, 20.0, 45.0] {
            for step in [3.0, 6.0, 10.0] {
                let corners = [(-approach, 0.0), (0.0, 0.0), (0.0, aside), (-1500.0, aside)];
                let mut walk = vec![at_m(corners[0].0, corners[0].1)];
                for w in corners.windows(2) {
                    let ((x0, y0), (x1, y1)) = (w[0], w[1]);
                    let n = (f64::hypot(x1 - x0, y1 - y0) / step).ceil().max(1.0) as usize;
                    for k in 1..=n {
                        let f = k as f64 / n as f64;
                        walk.push(at_m(x0 + (x1 - x0) * f, y0 + (y1 - y0) * f));
                    }
                }
                let PassLeg::Leg(ls, le) =
                    one_leg_of_pass(TrackView::from(&walk), (0, walk.len()), &config)
                else {
                    panic!("{approach} m approach, {aside} m aside: no leg");
                };
                let leg = (ls, le);
                let passes = LineMatcher::new(TrackView::from(&walk[leg.0..leg.1]), &config)
                    .passes(TrackView::from(&walk));
                assert!(
                    passes.iter().any(|&(s, e)| s < leg.1 && e > leg.0),
                    "{approach} m approach, {aside} m aside, {step} m step: the leg {leg:?} of {} points is no pass of its own walk, passes {passes:?}",
                    walk.len()
                );
            }
        }
    }
}

/// Scenario: a 300 m hairpin-shaped track against a 200 m one-leg line.
/// Expected behaviour: the track passes the line twice, the outbound leg
/// and the return, which is what the section drawn over one leg counts.
#[test]
fn a_hairpin_track_passes_a_one_leg_line_twice() {
    let line = sampled(&[(0.0, 0.0), (200.0, 0.0)]);
    let track = sampled(&[(0.0, 0.0), (200.0, 0.0), (200.0, 20.0), (0.0, 20.0)]);
    let prepared = super::super::portions::PreparedLine::new(&line, &SectionConfig::default())
        .expect("a line long enough to match");
    let passes = prepared.portions("walk", &track);
    assert_eq!(passes.len(), 2, "passes {passes:?}");
}

#[test]
fn an_antimeridian_crossing_folds_only_the_ground_it_covers() {
    let pts = [
        GpsPoint::new(-17.0, 179.999),
        GpsPoint::new(-17.0, -179.999),
        GpsPoint::new(-17.0, -179.998),
    ];
    let (cell_tracks, cell_passes) = fold_one(&pts, -17.0);
    assert!(
        cell_tracks.len() < 10,
        "a 213 m step across 180 degrees folded {} coarse cells",
        cell_tracks.len()
    );
    assert!(cell_passes.len() < 10);
}

#[test]
fn a_null_island_first_fix_draws_no_line_home() {
    let pts = [
        GpsPoint::new(0.0, 0.0),
        GpsPoint::new(46.5, 6.6),
        GpsPoint::new(46.5001, 6.6),
    ];
    let (cell_tracks, cell_passes) = fold_one(&pts, 46.5);
    assert!(
        cell_tracks.len() < 10,
        "a (0, 0) fix folded {} coarse cells",
        cell_tracks.len()
    );
    assert!(cell_passes.len() < 10);
}

#[test]
fn a_tunnel_length_gap_still_bridges() {
    // 2 km due north with no fix in between, as through a tunnel.
    let pts = [GpsPoint::new(46.5, 6.6), GpsPoint::new(46.518, 6.6)];
    let (cell_tracks, _) = fold_one(&pts, 46.5);
    let grid = CellGrid::new(100.0, 46.5);
    let (a, b) = (grid.cell_of(46.5, 6.6), grid.cell_of(46.518, 6.6));
    assert_eq!(cell_tracks.len(), (b.0 - a.0 + 1) as usize);
    assert!(
        cell_tracks.contains_key(&(a.0 + 10, a.1)),
        "the middle of the gap is covered"
    );
}

#[test]
fn the_bridge_cap_is_inclusive_and_counted_in_cells() {
    let grid = CellGrid::new(100.0, 46.5);
    let fix = |cell: Cell| {
        let (lat, lng) = grid.centre_of(cell);
        GpsPoint::new(lat, lng)
    };
    let home = (5_000, 6_000);
    let cap = Tunables::DEFAULT.bridge_max_m;
    let reach = (cap / 100.0) as i32;
    assert!(bridges(
        &grid,
        &fix(home),
        &fix((home.0 + reach, home.1)),
        cap
    ));
    assert!(bridges(
        &grid,
        &fix(home),
        &fix((home.0 + reach, home.1 - reach)),
        cap
    ));
    assert!(!bridges(
        &grid,
        &fix(home),
        &fix((home.0 + reach + 1, home.1)),
        cap
    ));
    assert!(!bridges(
        &grid,
        &fix(home),
        &fix((home.0, home.1 + reach + 1)),
        cap
    ));
    assert!(bridges(&grid, &fix(home), &fix(home), cap));
}

#[test]
fn an_antimeridian_step_never_bridges_however_few_cells_it_spans() {
    // Near the pole a degree of longitude is a few metres of grid,
    // so the whole globe spans fewer cells than the cap.
    let grid = CellGrid::new(100.0, 89.99);
    let a = GpsPoint::new(89.99, 179.9);
    let b = GpsPoint::new(89.99, -179.9);
    let span =
        (grid.cell_of(a.latitude, a.longitude).1 - grid.cell_of(b.latitude, b.longitude).1).abs();
    assert!(f64::from(span) * 100.0 < Tunables::DEFAULT.bridge_max_m);
    assert!(!bridges(&grid, &a, &b, Tunables::DEFAULT.bridge_max_m));
    assert!(!bridges(&grid, &b, &a, Tunables::DEFAULT.bridge_max_m));
}

#[test]
fn ground_rejoined_after_a_break_is_a_new_pass() {
    // Out and back over the same fine cells, with the far fix a
    // whole region away: the return is a second pass, as it is
    // after a skipped lift stretch.
    let home = GpsPoint::new(46.5, 6.6);
    let far = GpsPoint::new(47.5, 6.6);
    let (_, cell_passes) = fold_one(&[home, far, home], 46.5);
    let grid = CellGrid::new(100.0, 46.5);
    let class = cell_passes[&grid.cell_of(46.5, 6.6)][&0];
    assert_eq!(class, 2);
    assert_eq!(cell_passes.len(), 2, "only the two fixes are folded");
}

fn climb(step_deg: f64, ele_step: f64, zigzag: bool, n: usize) -> Vec<GpsPoint> {
    (0..n)
        .map(|i| {
            let lng = if zigzag {
                // Alternate heading so the arc far exceeds the chord.
                if i % 2 == 0 { 0.0 } else { step_deg * 1.8 }
            } else {
                0.0
            };
            GpsPoint::with_elevation(46.0 + step_deg * i as f64, 7.0 + lng, ele_step * i as f64)
        })
        .collect()
}

#[test]
fn a_pinned_requirement_does_not_follow_the_portions_median() {
    let day = 86_400;
    let epochs = [Some(0), Some(30 * day), Some(60 * day)];
    let config = SectionConfig::default();
    let span_s = 168 * 3600;
    // Three portions on three days, each 1000 m: the length tier
    // alone asks for two visits.
    let portions: Vec<Portion> = vec![(0, 0, 10, 1000.0), (1, 0, 10, 1000.0), (2, 0, 10, 1000.0)];
    assert!(has_support(&portions, 1000.0, &config, 10, &epochs, span_s));
    assert_eq!(required_for_portions(&portions, 1000.0, 10), 2);
    // A floor of four, fixed before the line was redrawn, is not met
    // by three days however long the redrawn portions measure.
    assert!(!has_support_at(&portions, 4, &config, &epochs, span_s));
    assert!(has_support_at(&portions, 3, &config, &epochs, span_s));
}

#[test]
fn occasion_support_counts_an_undated_lapped_track_once() {
    let portions: Vec<Portion> = vec![
        (0, 0, 10, 1.0),
        (0, 20, 30, 1.0),
        (0, 40, 50, 1.0),
        (1, 0, 10, 1.0),
    ];
    let (occasions, span, undated) = occasion_support(&portions, &[None, None]);
    assert_eq!((occasions, span, undated), (2, None, 2));
}

#[test]
fn occasion_support_counts_dated_laps_by_day_and_undated_by_track() {
    let day = 86_400;
    let portions: Vec<Portion> = vec![
        (0, 0, 10, 1.0),
        (0, 20, 30, 1.0),
        (1, 0, 10, 1.0),
        (2, 0, 10, 1.0),
        (2, 20, 30, 1.0),
    ];
    let epochs = [Some(5 * day), Some(9 * day), None];
    let (occasions, span, undated) = occasion_support(&portions, &epochs);
    assert_eq!((occasions, span, undated), (3, Some(4 * day), 1));
}

#[test]
fn ref_lat_is_quantised_and_add_stable() {
    // Two track sets whose latitude means differ but sit inside one
    // quantisation band must project identically: the grid is a step
    // function of the activity set, so a routine add moves no cell
    // boundary. Scenario: home ground near 46.02; a new ride at 46.04.
    let a: Vec<GpsPoint> = (0..200)
        .map(|i| GpsPoint::new(46.02 + 1.0e-5 * i as f64, 7.0))
        .collect();
    let b: Vec<GpsPoint> = (0..200)
        .map(|i| GpsPoint::new(46.04 + 1.0e-5 * i as f64, 7.01))
        .collect();
    let one: Vec<(&str, TrackView)> = vec![("a", a.as_slice().into())];
    let two: Vec<(&str, TrackView)> = vec![("a", a.as_slice().into()), ("b", b.as_slice().into())];
    let g1 = build_coverage_grid(
        &one,
        &[],
        100.0,
        &Tunables::DEFAULT,
        &mut LeafMemos::default(),
    );
    let g2 = build_coverage_grid(
        &two,
        &[],
        100.0,
        &Tunables::DEFAULT,
        &mut LeafMemos::default(),
    );
    assert_eq!(
        g1.ref_lat, g2.ref_lat,
        "an add inside the band must not move the projection"
    );
    let bands = g1.ref_lat / Tunables::DEFAULT.ref_lat_quant_deg;
    assert!(
        (bands - bands.round()).abs() < 1e-9,
        "ref_lat {} is not on the quantisation lattice",
        g1.ref_lat
    );
}

/// Scenario: a sparse line, its points several cells apart at headings
/// that are not a whole number of cells, is turned end for end.
/// Expected behaviour: the matcher holds the same cells either way, so a
/// pass is judged on the ground and not on which end the line starts at.
#[test]
fn a_turned_line_holds_the_same_cells() {
    let config = SectionConfig::default();
    let line: Vec<GpsPoint> = [
        (0.0, 0.0),
        (-600.0, -500.0),
        (-1200.0, -800.0),
        (-1300.0, -1400.0),
    ]
    .iter()
    .map(|&(north, east): &(f64, f64)| {
        GpsPoint::new(
            47.37 + north / 111_320.0,
            8.55 + east / (111_320.0 * 47.37f64.to_radians().cos()),
        )
    })
    .collect();
    let mut turned = line.clone();
    turned.reverse();

    let drawn = LineMatcher::new(TrackView::from(&line), &config);
    let turned = LineMatcher::new(TrackView::from(&turned), &config);

    assert_eq!(drawn.dilated, turned.dilated);
}

#[test]
fn ref_lat_quantisation_error_is_negligible() {
    // Snapping the projection latitude moves it at most half a band;
    // the resulting east-west scale error must stay an order under the
    // 1% budget that sized cluster_gap_m, out to polar-circle latitudes.
    let half_band = Tunables::DEFAULT.ref_lat_quant_deg / 2.0;
    let mut lat: f64 = 0.0;
    while lat <= 66.5 {
        let snapped = (lat + half_band).to_radians().cos();
        let true_scale = lat.to_radians().cos();
        let err = (snapped / true_scale - 1.0).abs();
        // tan(66.5 deg) x half a band = 0.201%, the polar-circle worst
        // case; still five times under the 1% cluster_gap_m budget.
        assert!(
            err < 0.0025,
            "scale error {:.4} at latitude {} exceeds the bound",
            err,
            lat
        );
        lat += 0.5;
    }
}

#[test]
fn leaf_memos_do_not_change_the_catalogue() {
    // Cold, warm, and re-warmed runs over the same grid and leaves must
    // be byte-identical: the memos may only ever change cost.
    let a = row(0.0, 60);
    let b = row(6.0, 60);
    let c = row(-6.0, 60);
    let d = row(3.0, 60);
    let tracks: Vec<(&str, TrackView)> = vec![
        ("a", TrackView::from(&a)),
        ("b", TrackView::from(&b)),
        ("c", TrackView::from(&c)),
        ("d", TrackView::from(&d)),
    ];
    let config = SectionConfig::default();
    let cell = cluster_cell_size(&config);
    let mut leaves = LeafMemos::default();
    let coverage = build_coverage_grid(&tracks, &[], cell, &Tunables::DEFAULT, &mut leaves);
    let run = |leaves: &mut LeafMemos| {
        let mut idx = 0usize;
        let mut records = Vec::new();
        detect_for_cluster_with_grid(
            "All",
            &tracks,
            &coverage,
            cell,
            &config,
            &Tunables::DEFAULT,
            &mut idx,
            &mut records,
            leaves,
            &HashMap::new(),
            &HashSet::new(),
        )
    };
    let cold = run(&mut leaves);
    assert!(!cold.is_empty(), "the corridor must emit a section");
    let warm = run(&mut leaves);
    let rewarm = run(&mut leaves);
    let enc = |s: &Vec<FrequentSection>| serde_json::to_string(s).unwrap();
    assert_eq!(enc(&cold), enc(&warm));
    assert_eq!(enc(&cold), enc(&rewarm));
    assert!(
        !leaves.track_portions.is_empty() && !leaves.consensus.is_empty(),
        "the warm runs must actually have consulted the memos"
    );
}

#[test]
fn lift_memo_matches_fresh_computation() {
    // The memoised candidate path must be observationally identical to
    // the fresh scan: same keep ranges cold, warm, and re-warmed.
    let up = climb(9.0e-5, 5.0, false, 80);
    let flat: Vec<GpsPoint> = (0..80)
        .map(|i| GpsPoint::with_elevation(46.0 + 9.0e-5 * i as f64, 7.02, 500.0))
        .collect();
    let tracks: Vec<(&str, TrackView)> = vec![
        ("up", up.as_slice().into()),
        ("flat", TrackView::from(&flat)),
    ];
    let fresh = build_coverage_grid(
        &tracks,
        &[],
        100.0,
        &Tunables::DEFAULT,
        &mut LeafMemos::default(),
    );
    let mut memo = LeafMemos::default();
    let cold = build_coverage_grid(&tracks, &[], 100.0, &Tunables::DEFAULT, &mut memo);
    let warm = build_coverage_grid(&tracks, &[], 100.0, &Tunables::DEFAULT, &mut memo);
    assert_eq!(fresh.keep, cold.keep);
    assert_eq!(fresh.keep, warm.keep);
    assert!(memo.lift_candidates.contains_key("up") && memo.lift_candidates.contains_key("flat"));
}

#[test]
fn a_time_stream_arriving_after_the_first_fold_is_not_answered_untimed() {
    // Streams reach the engine after the points do: the ingest fetches
    // them in a second pass, and an upgraded install backfills them later
    // still. A memo keyed by track alone answers the second fold from the
    // first fold's untimed verdict and keeps doing so for the life of the
    // cache, which outlives the process.
    let pts = climb(9.0e-5, 2.6, false, 80);
    let secs = times_at(&pts, 0.7);
    let tracks: Vec<(&str, TrackView)> = vec![("climb", pts.as_slice().into())];
    let timed: Vec<&[u32]> = vec![secs.as_slice()];

    let fresh_untimed = build_coverage_grid(
        &tracks,
        &[],
        100.0,
        &Tunables::DEFAULT,
        &mut LeafMemos::default(),
    );
    let fresh_timed = build_coverage_grid(
        &tracks,
        &timed,
        100.0,
        &Tunables::DEFAULT,
        &mut LeafMemos::default(),
    );
    assert_ne!(
        fresh_untimed.keep, fresh_timed.keep,
        "the fixture must disagree timed and untimed or it tests nothing: \
         steep and straight enough to be carried ground by geometry, timed \
         at hiking pace"
    );

    let mut memo = LeafMemos::default();
    build_coverage_grid(&tracks, &[], 100.0, &Tunables::DEFAULT, &mut memo);
    let warm = build_coverage_grid(&tracks, &timed, 100.0, &Tunables::DEFAULT, &mut memo);
    assert_eq!(
        warm.keep, fresh_timed.keep,
        "the stream arrived and the veto still ruled on the untimed track"
    );
}

#[test]
fn a_stream_that_goes_away_is_not_answered_from_the_timed_memo() {
    // The other direction, which a corrupt or dropped row produces: a
    // fold that no longer has the stream must not keep the timed verdict.
    let pts = climb(9.0e-5, 2.6, false, 80);
    let secs = times_at(&pts, 0.7);
    let tracks: Vec<(&str, TrackView)> = vec![("climb", pts.as_slice().into())];
    let timed: Vec<&[u32]> = vec![secs.as_slice()];

    let fresh_untimed = build_coverage_grid(
        &tracks,
        &[],
        100.0,
        &Tunables::DEFAULT,
        &mut LeafMemos::default(),
    );
    let mut memo = LeafMemos::default();
    build_coverage_grid(&tracks, &timed, 100.0, &Tunables::DEFAULT, &mut memo);
    let warm = build_coverage_grid(&tracks, &[], 100.0, &Tunables::DEFAULT, &mut memo);
    assert_eq!(warm.keep, fresh_untimed.keep);
}

#[test]
fn a_stream_that_does_not_cover_every_point_keys_as_no_stream() {
    // `lift_spans_tuned` drops a stream whose length disagrees with the
    // points, so that fold IS the untimed one and must share its entry
    // rather than mint a second.
    let pts = climb(9.0e-5, 2.6, false, 80);
    let secs = times_at(&pts, 0.7);
    let short: Vec<&[u32]> = vec![&secs[..40]];
    let tracks: Vec<(&str, TrackView)> = vec![("climb", pts.as_slice().into())];

    let mut memo = LeafMemos::default();
    let untimed = build_coverage_grid(&tracks, &[], 100.0, &Tunables::DEFAULT, &mut memo);
    let partial = build_coverage_grid(&tracks, &short, 100.0, &Tunables::DEFAULT, &mut memo);
    assert_eq!(untimed.keep, partial.keep);
    assert_eq!(
        memo.lift_candidates.len(),
        1,
        "a dropped stream is not a second input"
    );
}

#[test]
fn repeating_a_fold_with_the_same_stream_still_hits_the_memo() {
    // The re-key must not defeat the memo it is keying: the same track
    // under the same stream is one entry, however many folds ask for it.
    let pts = climb(9.0e-5, 2.6, false, 80);
    let secs = times_at(&pts, 0.7);
    let tracks: Vec<(&str, TrackView)> = vec![("climb", pts.as_slice().into())];
    let timed: Vec<&[u32]> = vec![secs.as_slice()];

    let mut memo = LeafMemos::default();
    build_coverage_grid(&tracks, &timed, 100.0, &Tunables::DEFAULT, &mut memo);
    build_coverage_grid(&tracks, &timed, 100.0, &Tunables::DEFAULT, &mut memo);
    build_coverage_grid(&tracks, &timed, 100.0, &Tunables::DEFAULT, &mut memo);
    assert_eq!(memo.lift_candidates.len(), 1);
}

#[test]
fn late_descender_rescue_survives_the_candidate_memo() {
    // A lift span whose candidates were cached before the rescuing
    // descent arrived must still be rescued: the rescue is recomputed
    // over the present membership, never cached with the candidates.
    let up = climb(9.0e-5, 5.0, false, 80);
    let mut down = up.clone();
    down.reverse();
    let one: Vec<(&str, TrackView)> = vec![("up", up.as_slice().into())];
    let both: Vec<(&str, TrackView)> = vec![
        ("up", up.as_slice().into()),
        ("down", TrackView::from(&down)),
    ];
    let mut memo = LeafMemos::default();
    let alone = build_coverage_grid(&one, &[], 100.0, &Tunables::DEFAULT, &mut memo);
    assert_ne!(
        alone.keep[0],
        vec![(0usize, 79usize)],
        "the straight steep ascent must be excluded while unrescued"
    );
    let rescued = build_coverage_grid(&both, &[], 100.0, &Tunables::DEFAULT, &mut memo);
    assert_eq!(
        rescued.keep[0],
        vec![(0usize, 79usize)],
        "a straight descent over the same line rescues the cached span"
    );
}

#[test]
fn the_rescue_reads_its_track_boxes_from_the_memo() {
    // The cross-track rescue rebuilt a bounding box per track on every
    // fold, over the whole pool, unmemoised: a warm add that touched one
    // cluster paid a full pass over that cluster's points. The box is pure
    // per track, so it belongs in the leaves beside the candidate spans.
    //
    // Probed by poisoning: a stored box that puts the only descender in
    // another hemisphere gates it out of the rescue, so the span it would
    // have cleared stays carried ground. Fresh boxes cannot see the
    // poison, which is what makes this discriminating.
    let up = climb(9.0e-5, 5.0, false, 80);
    let mut down = up.clone();
    down.reverse();
    let both: Vec<(&str, TrackView)> = vec![
        ("up", up.as_slice().into()),
        ("down", TrackView::from(&down)),
    ];

    let mut leaves = LeafMemos::default();
    let rescued = build_coverage_grid(&both, &[], 100.0, &Tunables::DEFAULT, &mut leaves);
    assert_eq!(
        rescued.keep[0],
        vec![(0usize, 79usize)],
        "the fixture must rescue, or the poison below proves nothing"
    );
    assert_eq!(
        leaves.track_bounds.get("down"),
        Some(&super::super::portions::track_bounds(&down)),
        "the rescue must leave its boxes in the leaves"
    );

    let mut poisoned = LeafMemos::default();
    poisoned
        .track_bounds
        .insert("down".to_string(), (30.0, 30.1, 7.0, 7.1));
    let gated = build_coverage_grid(&both, &[], 100.0, &Tunables::DEFAULT, &mut poisoned);
    assert_ne!(
        gated.keep[0],
        vec![(0usize, 79usize)],
        "the rescue recomputed the box instead of reading the memo"
    );
}

#[test]
fn the_box_memo_does_not_change_what_the_veto_decides() {
    // The memo may only ever change cost. Cold, warm and re-warmed folds
    // must match a fold that has no memo at all, on ground where the veto
    // both fires and is rescued.
    let up = climb(9.0e-5, 5.0, false, 80);
    let mut down = up.clone();
    down.reverse();
    let flat: Vec<GpsPoint> = (0..80)
        .map(|i| GpsPoint::with_elevation(46.0 + 9.0e-5 * i as f64, 7.02, 500.0))
        .collect();
    let tracks: Vec<(&str, TrackView)> = vec![
        ("up", up.as_slice().into()),
        ("down", down.as_slice().into()),
        ("flat", flat.as_slice().into()),
    ];

    let fresh = build_coverage_grid(
        &tracks,
        &[],
        100.0,
        &Tunables::DEFAULT,
        &mut LeafMemos::default(),
    );
    let mut leaves = LeafMemos::default();
    let cold = build_coverage_grid(&tracks, &[], 100.0, &Tunables::DEFAULT, &mut leaves);
    let warm = build_coverage_grid(&tracks, &[], 100.0, &Tunables::DEFAULT, &mut leaves);
    let rewarm = build_coverage_grid(&tracks, &[], 100.0, &Tunables::DEFAULT, &mut leaves);
    assert_eq!(fresh.keep, cold.keep);
    assert_eq!(fresh.keep, warm.keep);
    assert_eq!(fresh.keep, rewarm.keep);
    assert_eq!(
        leaves.track_bounds.len(),
        3,
        "every track in the pool must be memoised, not only the candidates"
    );
}

/// `n` straight steep climbs up one line, each a hair east of the last so
/// every one comes within the descent pad of every other, starting
/// `from` steps up the slope.
fn climbs_up_one_line(prefix: &str, n: usize, from: usize) -> Vec<(String, Vec<GpsPoint>)> {
    (0..n)
        .map(|k| {
            let pts = (0..80)
                .map(|i| {
                    let step = (from + i) as f64;
                    GpsPoint::with_elevation(
                        46.0 + 9.0e-5 * step,
                        7.0 + 1.0e-5 * k as f64,
                        5.0 * step,
                    )
                })
                .collect();
            (format!("{prefix}{k}"), pts)
        })
        .collect()
}

fn as_pool(tracks: &[(String, Vec<GpsPoint>)]) -> Vec<(&str, TrackView<'_>)> {
    tracks
        .iter()
        .map(|(id, pts)| (id.as_str(), pts.into()))
        .collect()
}

fn cold_keep(tracks: &[(&str, TrackView)]) -> Vec<Vec<(usize, usize)>> {
    build_coverage_grid(
        tracks,
        &[],
        100.0,
        &Tunables::DEFAULT,
        &mut LeafMemos::default(),
    )
    .keep
}

#[cfg(feature = "synthetic")]
#[test]
fn an_added_ride_tests_old_lift_spans_against_itself_only() {
    // Scenario: twelve climbs, none ever descended, folded warm; then a
    // thirteenth climb arrives on its own.
    // Expected behaviour: the old spans are tested against the newcomer
    // alone, and the newcomer's span against every member, rather than
    // every span against every member again.
    let mut tracks = climbs_up_one_line("climb", 12, 0);
    let mut leaves = LeafMemos::default();
    let warm = build_coverage_grid(
        &as_pool(&tracks),
        &[],
        100.0,
        &Tunables::DEFAULT,
        &mut leaves,
    );
    assert_eq!(
        leaves.rescue_matches,
        12 * 12,
        "every span must reach every member, or the bound below proves nothing"
    );
    assert!(
        warm.keep.iter().all(|k| k != &vec![(0usize, 79usize)]),
        "every climb must carry an unrescued lift span"
    );

    let before = leaves.rescue_matches;
    tracks.extend(climbs_up_one_line("late", 1, 0));
    let pool = as_pool(&tracks);
    let added = build_coverage_grid(&pool, &[], 100.0, &Tunables::DEFAULT, &mut leaves);
    let new_spans = 1;
    let old_unrescued_spans = 12;
    assert!(
        leaves.rescue_matches - before <= new_spans * tracks.len() + old_unrescued_spans,
        "the add made {} rescue matcher calls",
        leaves.rescue_matches - before
    );
    assert_eq!(added.keep, cold_keep(&pool));

    let again = leaves.rescue_matches;
    build_coverage_grid(&pool, &[], 100.0, &Tunables::DEFAULT, &mut leaves);
    assert_eq!(
        leaves.rescue_matches, again,
        "a repeat rebuild owes the matcher nothing"
    );
}

#[test]
fn a_late_descender_rescues_cached_spans_as_a_cold_pass_does() {
    let mut tracks = climbs_up_one_line("climb", 12, 0);
    let mut leaves = LeafMemos::default();
    build_coverage_grid(
        &as_pool(&tracks),
        &[],
        100.0,
        &Tunables::DEFAULT,
        &mut leaves,
    );

    let mut down = tracks[0].1.clone();
    down.reverse();
    tracks.push(("down".to_string(), down));
    let pool = as_pool(&tracks);
    let added = build_coverage_grid(&pool, &[], 100.0, &Tunables::DEFAULT, &mut leaves);
    assert_eq!(added.keep, cold_keep(&pool));
    assert!(
        added.keep[..12]
            .iter()
            .all(|k| k == &vec![(0usize, 79usize)]),
        "the straight descent must rescue every old climb"
    );

    // The rescuer leaves the membership: the verdict it settled must not
    // outlive it.
    let without = as_pool(&tracks[..12]);
    let dropped = build_coverage_grid(&without, &[], 100.0, &Tunables::DEFAULT, &mut leaves);
    assert_eq!(dropped.keep, cold_keep(&without));
    assert!(dropped.keep.iter().all(|k| k != &vec![(0usize, 79usize)]));
}

#[test]
fn a_bridge_merging_two_warm_clusters_rescues_as_a_cold_pass_does() {
    // Two groups of climbs on one slope, one above the other, each folded
    // warm on its own; then one straight descent of the whole slope joins
    // them.
    let below = climbs_up_one_line("below", 6, 0);
    let above = climbs_up_one_line("above", 6, 80);
    let mut leaves = LeafMemos::default();
    build_coverage_grid(
        &as_pool(&below),
        &[],
        100.0,
        &Tunables::DEFAULT,
        &mut leaves,
    );
    build_coverage_grid(
        &as_pool(&above),
        &[],
        100.0,
        &Tunables::DEFAULT,
        &mut leaves,
    );

    let mut bridge: Vec<GpsPoint> = (0..160)
        .map(|i| GpsPoint::with_elevation(46.0 + 9.0e-5 * i as f64, 7.0, 5.0 * i as f64))
        .collect();
    bridge.reverse();
    let mut merged = below.clone();
    merged.extend(above.iter().cloned());
    merged.push(("bridge".to_string(), bridge));
    let pool = as_pool(&merged);
    let warm = build_coverage_grid(&pool, &[], 100.0, &Tunables::DEFAULT, &mut leaves);
    let cold = cold_keep(&pool);
    assert_eq!(warm.keep, cold);
    assert!(
        cold[..12].iter().all(|k| k == &vec![(0usize, 79usize)]),
        "the bridge must rescue both groups, or the comparison proves nothing"
    );
}

#[test]
fn a_pool_with_no_candidate_anywhere_builds_no_boxes() {
    // The early exit is the reason this pass stayed invisible while the
    // corpus was flat, and it has to stay in front of the boxes: a library
    // with no elevation owes the rescue nothing, so it must not pay a pass
    // over its points to find that out.
    let a: Vec<GpsPoint> = (0..80)
        .map(|i| GpsPoint::new(46.0 + 9.0e-5 * i as f64, 7.0))
        .collect();
    let b: Vec<GpsPoint> = (0..80)
        .map(|i| GpsPoint::new(46.0 + 9.0e-5 * i as f64, 7.001))
        .collect();
    let tracks: Vec<(&str, TrackView)> =
        vec![("a", a.as_slice().into()), ("b", b.as_slice().into())];
    let mut leaves = LeafMemos::default();
    build_coverage_grid(&tracks, &[], 100.0, &Tunables::DEFAULT, &mut leaves);
    assert!(
        leaves.track_bounds.is_empty(),
        "a flat pool built boxes for a rescue that had nothing to rescue"
    );
}

#[test]
fn straight_steep_ascent_is_lift() {
    // ~10m steps north, +5m elevation each: 50% grade, dead straight.
    let pts = climb(9.0e-5, 5.0, false, 80);
    let spans = lift_spans(&pts, None);
    assert_eq!(spans.len(), 1);
    let (s, e) = spans[0];
    assert!(
        s <= 2 && e >= 75,
        "span {}..{} should cover the ascent",
        s,
        e
    );
}

#[test]
fn winding_climb_is_not_lift() {
    // Same climb rate per metre of ground but zigzagging: a trail.
    let pts = climb(9.0e-5, 5.0, true, 80);
    assert!(lift_spans(&pts, None).is_empty());
}

#[test]
fn straight_steep_descent_is_not_lift() {
    let mut pts = climb(9.0e-5, 5.0, false, 80);
    pts.reverse();
    assert!(lift_spans(&pts, None).is_empty());
}

#[test]
fn a_slice_mostly_outside_the_kept_ground_is_lift_ground() {
    // Points 40..=79 of a 120-point track are a confirmed lift span.
    let keep = [(0, 39), (80, 119)];
    assert!(on_lift_ground((40, 80), &keep), "wholly on the span");
    assert!(on_lift_ground((30, 80), &keep), "40 of 50 on the span");
    assert!(on_lift_ground((20, 60), &keep), "exactly half on the span");
    assert!(!on_lift_ground((10, 50), &keep), "10 of 40 on the span");
    assert!(!on_lift_ground((80, 120), &keep), "wholly kept");
    assert!(!on_lift_ground((0, 120), &[(0, 119)]), "no span at all");
    assert!(on_lift_ground((0, 10), &[]), "the whole track is a span");
    assert!(!on_lift_ground((5, 5), &keep), "an empty slice");
}

#[test]
fn straight_chairlift_grade_is_lift() {
    // 26% sustained and dead straight: a typical chairlift line.
    let pts = climb(9.0e-5, 2.6, false, 80);
    assert_eq!(lift_spans(&pts, None).len(), 1);
}

/// A straight cableway that climbs, traverses a shoulder at
/// near-constant height, then climbs again to its top station.
/// Grade can only ever see the two steep stretches.
fn cableway_over_a_shoulder() -> Vec<GpsPoint> {
    let mut ele = 0.0;
    (0..180)
        .map(|i| {
            let here = ele;
            ele += if (40..110).contains(&i) { 0.1 } else { 2.6 };
            GpsPoint::with_elevation(46.0 + 9.0e-5 * i as f64, 7.0, here)
        })
        .collect()
}

#[test]
fn level_traverse_does_not_split_a_cableway() {
    // The gap between the two steep stretches is the whole defect:
    // left eligible, it becomes a straight section under the cable.
    let pts = cableway_over_a_shoulder();
    let spans = lift_spans(&pts, None);
    assert_eq!(spans.len(), 1, "the traverse must not split the line");
    let (s, e) = spans[0];
    assert!(
        s <= 2 && e >= 175,
        "span {s}..{e} should run station to station"
    );
}

#[test]
fn run_out_below_the_top_station_is_not_eaten() {
    // A flat piste run-out carrying straight on down the cable's own
    // bearing. Geometry alone cannot refuse it; the rider's speed
    // leaving the station can, and does.
    let mut pts = cableway_over_a_shoulder();
    let top = pts.len();
    let ele = pts.last().unwrap().elevation.unwrap();
    pts.extend((0..80).map(|i| {
        GpsPoint::with_elevation(46.0 + 9.0e-5 * (top + i) as f64, 7.0, ele - 0.2 * i as f64)
    }));
    // Cable speed to the top station, then a skier's own pace.
    let mut secs = vec![0.0f64];
    for (i, w) in pts.windows(2).enumerate() {
        let speed = if i < top { 4.0 } else { 11.0 + (i % 5) as f64 };
        let d = crate::geo_utils::haversine_distance(&w[0], &w[1]);
        secs.push(secs.last().unwrap() + d / speed);
    }
    let secs: Vec<u32> = secs.into_iter().map(|s| s.round() as u32).collect();
    let spans = lift_spans(&pts, Some(&secs));
    assert_eq!(spans.len(), 1);
    let (_, e) = spans[0];
    assert!(
        e < top + 20,
        "span ran {} points past the top station into the run-out",
        e - top
    );
}

#[test]
fn gentle_straight_ascent_is_not_lift() {
    // 10% sustained: an ordinary straight road climb.
    let pts = climb(9.0e-5, 1.0, false, 80);
    assert!(lift_spans(&pts, None).is_empty());
}

#[test]
fn wobbling_stair_climb_is_not_lift() {
    // A walker's micro-wobble inflates the raw arc over the smoothed
    // arc; a cabin's track does not.
    let pts: Vec<GpsPoint> = (0..80)
        .map(|i| {
            let lng = 7.0 + if i % 2 == 0 { 5.0e-5 } else { -5.0e-5 };
            GpsPoint::with_elevation(46.0 + 9.0e-5 * i as f64, lng, 2.6 * i as f64)
        })
        .collect();
    assert!(lift_spans(&pts, None).is_empty());
}

#[test]
fn straight_retrace_downhill_rescues_stairs() {
    // Vineyard stairs: climbed straight, walked straight back down.
    let up = climb(9.0e-5, 2.6, false, 80);
    let mut down = up.clone();
    down.reverse();
    let tracks: Vec<(&str, TrackView)> = vec![
        ("up", up.as_slice().into()),
        ("down", down.as_slice().into()),
    ];
    let confirmed = confirmed_lift_spans_tuned(&tracks, &[], &Tunables::DEFAULT);
    assert!(confirmed.iter().all(|c| c.is_empty()));
}

#[test]
fn weaving_descent_does_not_rescue_lift() {
    // Riders weave under the lift line; the line stays carried ground.
    let up = climb(9.0e-5, 2.6, false, 80);
    let down: Vec<GpsPoint> = (0..80)
        .map(|i| {
            let t = 79 - i;
            let lng = 7.0 + if i % 2 == 0 { 2.0e-4 } else { -2.0e-4 };
            GpsPoint::with_elevation(46.0 + 9.0e-5 * t as f64, lng, 2.6 * t as f64)
        })
        .collect();
    let tracks: Vec<(&str, TrackView)> = vec![
        ("up", up.as_slice().into()),
        ("down", down.as_slice().into()),
    ];
    let confirmed = confirmed_lift_spans_tuned(&tracks, &[], &Tunables::DEFAULT);
    assert_eq!(confirmed[0].len(), 1);
}

/// Timestamps for `climb` geometry at a constant ground speed;
/// steps are ~10 m apart.
fn times_at(pts: &[GpsPoint], speed_ms: f64) -> Vec<u32> {
    let mut t = vec![0.0f64];
    for w in pts.windows(2) {
        let d = crate::geo_utils::haversine_distance(&w[0], &w[1]);
        t.push(t.last().unwrap() + d / speed_ms);
    }
    t.into_iter().map(|s| s.round() as u32).collect()
}

#[test]
fn slow_timed_climb_is_not_lift() {
    // Straight and steep enough to be a lift by geometry, but timed
    // at hiking pace: the velocity veto keeps it human ground.
    let pts = climb(9.0e-5, 2.6, false, 80);
    let secs = times_at(&pts, 0.7);
    assert!(lift_spans(&pts, Some(&secs)).is_empty());
}

#[test]
fn carried_speed_confirms_lift() {
    let pts = climb(9.0e-5, 2.6, false, 80);
    let secs = times_at(&pts, 4.0);
    assert_eq!(lift_spans(&pts, Some(&secs)).len(), 1);
}

#[test]
fn far_blobs_cluster_apart_and_a_bridge_joins_them() {
    let near: Vec<GpsPoint> = (0..10)
        .map(|i| GpsPoint::new(46.0 + 1.0e-4 * i as f64, 7.0))
        .collect();
    let far: Vec<GpsPoint> = (0..10)
        .map(|i| GpsPoint::new(37.0 + 1.0e-4 * i as f64, 7.0))
        .collect();
    let tracks: Vec<(&str, TrackView)> = vec![
        ("north", near.as_slice().into()),
        ("south", far.as_slice().into()),
    ];
    let clusters = geo_clusters(&tracks, Tunables::DEFAULT.cluster_gap_m);
    assert_eq!(clusters.len(), 2);
    assert_eq!(clusters[0], vec![1], "south-west cluster orders first");
    assert_eq!(clusters[1], vec![0]);

    let bridge: Vec<GpsPoint> = (0..=90)
        .map(|i| GpsPoint::new(37.0 + 0.1 * i as f64, 7.0))
        .collect();
    let tracks: Vec<(&str, TrackView)> = vec![
        ("north", near.as_slice().into()),
        ("south", far.as_slice().into()),
        ("bridge", bridge.as_slice().into()),
    ];
    assert_eq!(
        geo_clusters(&tracks, Tunables::DEFAULT.cluster_gap_m).len(),
        1,
        "a track spanning both grounds bridges them"
    );
}

#[test]
fn halted_cabin_is_still_lift() {
    // A mid-ride loading halt drags the mean but occupies a single
    // distance window; the median windowed speed stays carried.
    let pts = climb(9.0e-5, 2.6, false, 80);
    let mut secs = times_at(&pts, 4.0);
    for s in secs.iter_mut().skip(40) {
        *s += 240;
    }
    assert_eq!(lift_spans(&pts, Some(&secs)).len(), 1);
}

/// A line of points heading north at ~10 m spacing, offset east.
fn row(east_m: f64, n: usize) -> Vec<GpsPoint> {
    (0..n)
        .map(|i| GpsPoint::new(46.0 + 9.0e-5 * i as f64, 7.0 + east_m / 77_000.0))
        .collect()
}

fn accept(line: &[GpsPoint], grid: &CellGrid) -> CellMap<Vec<(GpsPoint, u32)>> {
    let mut map: CellMap<Vec<(GpsPoint, u32)>> = Default::default();
    for p in line {
        map.entry(grid.cell_of(p.latitude, p.longitude))
            .or_default()
            .push((*p, 0));
    }
    map
}

#[test]
fn probe_beside_accepted_line_is_represented() {
    let grid = CellGrid::new(100.0, 46.0);
    let accepted = accept(&row(0.0, 100), &grid);
    let shared: Vec<TrackSet> = vec![[1u32, 2, 3].into_iter().collect()];
    let cand: TrackSet = [1u32, 2, 3].into_iter().collect();
    let mask = probe_mask(
        TrackView::from(&row(30.0, 100)),
        &accepted,
        &shared,
        &cand,
        &|_| false,
        0.5,
        &grid,
        100.0,
    );
    assert!(mask.iter().all(|&m| m), "30 m offset is braid width");
    let mask = probe_mask(
        TrackView::from(&row(300.0, 100)),
        &accepted,
        &shared,
        &cand,
        &|_| false,
        0.5,
        &grid,
        100.0,
    );
    assert!(mask.iter().all(|&m| !m), "300 m offset is distinct ground");
}

#[test]
fn cell_ground_is_represented_only_within_a_cell_size_of_shared_traffic() {
    let grid = CellGrid::new(100.0, 46.0);
    let accepted = accept(&row(0.0, 100), &grid);
    let shared: Vec<TrackSet> = vec![[1u32, 2, 3].into_iter().collect()];
    let foreign: Vec<TrackSet> = vec![[7u32, 8, 9].into_iter().collect()];
    let riders: TrackSet = [1u32, 2, 3].into_iter().collect();
    let at = |east_m: f64| GpsPoint::new(46.0 + 9.0e-5 * 50.0, 7.0 + east_m / 77_000.0);
    let represents = |east_m: f64, traffic: &TrackSet, tracks: &[TrackSet]| {
        AcceptedGround {
            points: &accepted,
            tracks,
            grid: &grid,
            same_traffic: 0.5,
            cell_size: 100.0,
        }
        .represents(&at(east_m), traffic)
    };
    let line_cell = grid.cell_of(at(0.0).latitude, at(0.0).longitude);
    let far_cell = grid.cell_of(at(150.0).latitude, at(150.0).longitude);
    assert_eq!(
        (far_cell.1 - line_cell.1).abs(),
        1,
        "the 150 m case sits in the line's neighbouring backoff cell"
    );
    assert!(
        represents(60.0, &riders, &shared),
        "60 m from a shared line is drawn"
    );
    assert!(
        !represents(150.0, &riders, &shared),
        "150 m away is free, though the line is in the neighbouring backoff cell"
    );
    assert!(
        !represents(60.0, &riders, &foreign),
        "a line sharing none of the cell's traffic does not draw it"
    );
    assert!(
        represents(60.0, &TrackSet::default(), &foreign),
        "a cell with no recorded traffic is drawn by any line within reach"
    );
}

#[test]
fn a_ring_cell_with_the_remainders_traffic_joins_it_before_the_floor() {
    let riders: TrackSet = (0u32..12).collect();
    let crowd: TrackSet = (0u32..42).collect();
    let few: TrackSet = (30u32..34).collect();
    let remainder = Supernode {
        cells: vec![(10, 10)],
        tracks: riders.clone(),
    };
    let cell_tracks: CellMap<TrackSet> = [
        ((10, 10), riders.clone()),
        ((10, 11), riders.clone()),
        ((10, 12), riders.clone()),
        ((11, 9), crowd),
        ((9, 10), few),
    ]
    .into_iter()
    .collect();
    let held: CellSet = [(10, 11), (10, 12), (11, 9), (9, 10), (30, 30)]
        .into_iter()
        .collect();
    let joined = ring_join(&remainder, &held, &cell_tracks, 0.5);
    assert_eq!(
        joined,
        vec![(10, 11)],
        "only an adjacent ring cell of the same traffic joins: not a \
         cell two away, a crowded one or a quiet one"
    );
    assert!(ring_join(&remainder, &CellSet::default(), &cell_tracks, 0.5).is_empty());
}

#[test]
fn a_short_pooled_remainder_run_by_enough_riders_is_named() {
    let grid = CellGrid::new(100.0, 46.0);
    let config = SectionConfig::default();
    let cells: Vec<Cell> = vec![(51_312, 5_675)];
    let riders: TrackSet = (0u32..12).collect();
    let record = short_remainder_record(&cells, &riders, &grid, &config)
        .expect("12 riders ran ground the pool dropped");
    assert!(matches!(
        record.reason,
        BoundaryReason::ShortRemainder {
            cells: 1,
            riders: 12
        }
    ));
    let (lat, lng) = grid.centre_of(cells[0]);
    assert_eq!((record.latitude, record.longitude), (lat, lng));
    assert!(record.section_ids.is_empty());

    let few: TrackSet = (0u32..config.min_activities - 1).collect();
    assert!(short_remainder_record(&cells, &few, &grid, &config).is_none());
    assert!(short_remainder_record(&[], &riders, &grid, &config).is_none());
}

#[test]
fn leftover_ground_is_what_no_line_within_a_cell_size_draws() {
    // A node of cells along an 800 m east-west strip, drawn over its
    // first 200 m. An accepted line of the cells' own riders runs 150
    // m north of the strip, in the neighbouring backoff row.
    let grid = CellGrid::new(100.0, 46.0);
    let at = |x: f64, y: f64| GpsPoint::new(46.0 + y / 111_320.0, 7.0 + x / 77_000.0);
    let along =
        |y: f64| -> Vec<GpsPoint> { (0..=80).map(|i| at(10.0 * f64::from(i), y)).collect() };
    let strip = along(0.0);
    let mut cells: Vec<Cell> = strip
        .iter()
        .map(|p| grid.cell_of(p.latitude, p.longitude))
        .collect::<HashSet<_>>()
        .into_iter()
        .collect();
    cells.sort_unstable();
    let riders: TrackSet = [1u32, 2, 3].into_iter().collect();
    let foreign: TrackSet = [7u32, 8, 9].into_iter().collect();
    let cell_tracks: CellMap<TrackSet> = cells.iter().map(|c| (*c, riders.clone())).collect();
    let drawn = &strip[..=20];
    let index = |lines: &[&[GpsPoint]]| {
        let mut accepted: CellMap<Vec<(GpsPoint, u32)>> = Default::default();
        for (ai, line) in lines.iter().enumerate() {
            for p in line.iter().step_by(3) {
                accepted
                    .entry(grid.cell_of(p.latitude, p.longitude))
                    .or_default()
                    .push((*p, ai as u32));
            }
        }
        accepted
    };
    let leftover = |accepted: &CellMap<Vec<(GpsPoint, u32)>>, tracks: &[TrackSet]| {
        leftover_cells(
            &cells,
            drawn,
            &grid,
            &cell_tracks,
            &AcceptedGround {
                points: accepted,
                tracks,
                grid: &grid,
                same_traffic: 0.5,
                cell_size: 100.0,
            },
        )
    };
    let beside_line = |c: &Cell| {
        drawn.iter().any(|p| {
            let pc = grid.cell_of(p.latitude, p.longitude);
            (pc.0 - c.0).abs() <= 1 && (pc.1 - c.1).abs() <= 1
        })
    };
    let reach = |c: &Cell, lines: &[&[GpsPoint]]| {
        let (la, ln) = grid.centre_of(*c);
        let centre = GpsPoint::new(la, ln);
        lines.iter().any(|line| {
            line.iter()
                .step_by(3)
                .any(|p| crate::geo_utils::haversine_distance(&centre, p) < 100.0)
        })
    };

    // A sharing line 150 m away draws nothing of the strip: the cells
    // beyond the drawn line's own neighbourhood and a cell size from
    // it are a remainder, though the line sits in the next backoff row.
    let north = along(150.0);
    let lines: [&[GpsPoint]; 2] = [drawn, &north];
    let accepted = index(&lines);
    let free = leftover(&accepted, &[riders.clone(), riders.clone()]);
    let expected: Vec<Cell> = cells
        .iter()
        .copied()
        .filter(|c| !beside_line(c) && !reach(c, &lines))
        .collect();
    assert!(
        expected.len() >= 3,
        "the strip has ground beyond the drawn line"
    );
    assert_eq!(free, expected);

    // The drawn line frees the cells beside it even when the riders it
    // was drawn for share nothing with them, which is what makes every
    // re-queue smaller than the node it came from.
    let free = leftover(&accepted, &[foreign.clone(), foreign.clone()]);
    assert!(free.len() < cells.len());
    assert!(free.iter().all(|c| !beside_line(c)));

    // A line that shares the cells' traffic and runs within a cell size
    // of them represents their ground, so nothing is left over.
    let close = along(60.0);
    let accepted = index(&[drawn, &close]);
    let free = leftover(&accepted, &[riders.clone(), riders.clone()]);
    assert!(free.is_empty(), "a sharing line 60 m away draws the strip");

    // The same line ridden by others draws none of it.
    let free = leftover(&accepted, &[riders.clone(), foreign.clone()]);
    assert_eq!(
        free,
        cells
            .iter()
            .copied()
            .filter(|c| !beside_line(c))
            .collect::<Vec<_>>(),
        "a line 60 m away that shares no traffic leaves the ground free"
    );
}

#[test]
fn a_foreign_populations_line_represents_nothing() {
    // The other bank of a river sits a braid width away in plan,
    // but its users never run this side: the candidate keeps its
    // ground. Regression: the south Rhone bank (99 exclusive
    // tracks) was suffocated by the north bank's accepted line.
    let grid = CellGrid::new(100.0, 46.0);
    let accepted = accept(&row(0.0, 100), &grid);
    let foreign: Vec<TrackSet> = vec![[7u32, 8, 9].into_iter().collect()];
    let cand: TrackSet = [1u32, 2, 3, 4].into_iter().collect();
    let mask = probe_mask(
        TrackView::from(&row(60.0, 100)),
        &accepted,
        &foreign,
        &cand,
        &|_| false,
        0.5,
        &grid,
        100.0,
    );
    assert!(
        mask.iter().all(|&m| !m),
        "a line whose users never run this corridor cannot represent it"
    );
    let sharing: Vec<TrackSet> = vec![[1u32, 2, 7].into_iter().collect()];
    let mask = probe_mask(
        TrackView::from(&row(60.0, 100)),
        &accepted,
        &sharing,
        &cand,
        &|_| false,
        0.5,
        &grid,
        100.0,
    );
    assert!(
        mask.iter().all(|&m| m),
        "a line carrying half the candidate's users still represents it"
    );
}

#[test]
fn crossing_islands_bridge_but_long_overlap_splits() {
    // 10 m point spacing: cum[i] = 10 * i.
    let cum: Vec<f64> = (0..40).map(|i| 10.0 * i as f64).collect();
    let mut mask = vec![false; 40];
    for m in mask.iter_mut().skip(18).take(3) {
        *m = true; // 30 m contact: an incidental crossing
    }
    let runs = unrepresented_runs(&mask, &cum, 100.0);
    assert_eq!(runs, vec![(0, 40)], "short island bridges");
    for m in mask.iter_mut().skip(18).take(15) {
        *m = true; // 150 m of real duplication
    }
    let runs = unrepresented_runs(&mask, &cum, 100.0);
    assert_eq!(runs, vec![(0, 18), (33, 40)], "long overlap splits runs");
}

#[test]
fn straight_line_has_no_self_pass() {
    let pen = self_pass_penalty(&row(0.0, 100), 20.0, 100.0);
    assert!(pen < 0.02, "a single straight pass never revisits: {pen}");
}

#[test]
fn out_and_back_revisits_its_outbound_leg() {
    let out = row(0.0, 60);
    let mut pts = out.clone();
    pts.extend(out.into_iter().rev().skip(1));
    let pen = self_pass_penalty(&pts, 20.0, 100.0);
    // The retracing half scores far above a single pass (~0); the
    // turnaround and the start-adjacent tail are legitimately exempt.
    assert!(
        pen > 0.3,
        "the return leg retraces the outbound ground: {pen}"
    );
}

#[test]
fn closed_loop_join_is_exempt() {
    // A square circuit back to the start: each edge is fresh ground
    // ~300 m from any other, only the final vertex meets the first,
    // and the opening gap exempts that join.
    let s = 30i32;
    let (n, e) = (9.0e-5, 1.3e-4);
    let mut pts = Vec::new();
    for i in 0..s {
        pts.push(GpsPoint::new(46.0 + n * i as f64, 7.0));
    }
    for i in 0..s {
        pts.push(GpsPoint::new(46.0 + n * s as f64, 7.0 + e * i as f64));
    }
    for i in 0..s {
        pts.push(GpsPoint::new(46.0 + n * (s - i) as f64, 7.0 + e * s as f64));
    }
    for i in 0..=s {
        pts.push(GpsPoint::new(46.0, 7.0 + e * (s - i) as f64));
    }
    let pen = self_pass_penalty(&pts, 20.0, 100.0);
    assert!(pen < 0.05, "a clean loop only rejoins at the start: {pen}");
}

#[test]
fn support_counts_contributor_passes_not_strangers_or_clips() {
    // Two corridor traversals (one a braid row over), one that
    // continues onto a private tail, and a perpendicular crossing.
    // Corridor ground is supported by all three traversals, tail
    // ground by its one rider alone; the crossing's corner clip
    // lends nothing, and a non-contributor lends nothing anywhere.
    let corridor = row(0.0, 60);
    let braid = row(30.0, 60);
    let with_tail = row(0.0, 120);
    let cross: Vec<GpsPoint> = (0..60)
        .map(|i| {
            GpsPoint::new(
                46.0 + 9.0e-5 * 30.0,
                7.0 + (i as f64 * 10.0 - 300.0) / 77_000.0,
            )
        })
        .collect();
    let tracks: Vec<(&str, TrackView)> = vec![
        ("a", corridor.as_slice().into()),
        ("b", braid.as_slice().into()),
        ("c", with_tail.as_slice().into()),
        ("x", cross.as_slice().into()),
    ];
    let coverage = build_coverage_grid(
        &tracks,
        &[],
        100.0,
        &Tunables::DEFAULT,
        &mut LeafMemos::default(),
    );
    let cell_set: CellSet = with_tail
        .iter()
        .chain(braid.iter())
        .flat_map(|p| {
            let c = coverage.grid.cell_of(p.latitude, p.longitude);
            (-1..=1i32).flat_map(move |dy| (-1..=1i32).map(move |dx| (c.0 + dy, c.1 + dx)))
        })
        .collect();
    // The crossing is deliberately NOT a contributor; c's fragment
    // status is irrelevant here, every qualifying pass counts.
    let portions: Vec<Portion> = vec![(0, 0, 60, 600.0), (1, 0, 60, 600.0), (2, 0, 120, 1200.0)];
    let support = candidate_support(
        &mut LeafMemos::default(),
        &portions,
        &cell_set,
        &coverage,
        &tracks,
        100.0,
        &vec![None; tracks.len()],
    );
    let mid = coverage
        .grid
        .cell_of(corridor[30].latitude, corridor[30].longitude);
    assert_eq!(support[&mid], 3, "braid row lends the lane support");
    let tail = coverage
        .grid
        .cell_of(with_tail[100].latitude, with_tail[100].longitude);
    assert_eq!(support[&tail], 1, "a tail is its one rider's alone");
}

#[test]
fn a_minority_branch_behind_a_cliff_clips_but_a_taper_does_not() {
    // Twenty tracks run a 600 m body east; only two turn north for a
    // 200 m branch. The branch is short, thin, and behind a cliff, so
    // it leaves the display; a body that instead tapers gradually to
    // the same thinness keeps its full length.
    let east = |m: f64| -> Vec<GpsPoint> {
        let n = (m / 10.0) as usize;
        (0..=n)
            .map(|i| GpsPoint::new(46.0, 7.0 + i as f64 * 10.0 / 77_000.0))
            .collect()
    };
    let end_lng = 7.0 + 600.0 / 77_000.0;
    let mut branch = east(600.0);
    branch.extend((1..=20).map(|i| GpsPoint::new(46.0 + i as f64 * 10.0 / 111_132.0, end_lng)));
    let mut tracks: Vec<Vec<GpsPoint>> = (0..20).map(|_| east(600.0)).collect();
    tracks[0] = branch.clone();
    tracks[1] = branch.clone();
    let views: Vec<(&str, TrackView)> = tracks.iter().map(|t| ("", t.as_slice().into())).collect();
    let portions: Vec<Portion> = tracks
        .iter()
        .enumerate()
        .map(|(i, t)| (i, 0, t.len(), 0.0))
        .collect();
    let index = portion_point_index(&portions, &views, 46.0, 25.0);
    let (s, e) = minority_end_clip(TrackView::from(&branch), &index, 46.0, 25.0, 25.0);
    let kept = crate::matching::calculate_route_distance(&branch[s..e]);
    assert_eq!(s, 0, "the busy body start is kept");
    assert!(
        (540.0..=680.0).contains(&kept),
        "the north branch is clipped back to the ~600 m body, got {kept:.0}"
    );

    // Gradual taper: twenty bodies, each 20 m shorter than the last,
    // so support falls one track per step. No cliff, kept whole.
    let taper: Vec<Vec<GpsPoint>> = (0..20).map(|i| east(600.0 - i as f64 * 20.0)).collect();
    let tviews: Vec<(&str, TrackView)> = taper.iter().map(|t| ("", t.as_slice().into())).collect();
    let tportions: Vec<Portion> = taper
        .iter()
        .enumerate()
        .map(|(i, t)| (i, 0, t.len(), 0.0))
        .collect();
    let tindex = portion_point_index(&tportions, &tviews, 46.0, 25.0);
    let n = taper[0].len();
    assert_eq!(
        minority_end_clip(TrackView::from(&taper[0]), &tindex, 46.0, 25.0, 25.0),
        (0, n),
        "a gradual taper is not a branch"
    );
}

#[test]
fn out_and_back_scores_high_but_a_through_line_does_not() {
    // Out along a street and back over it: closed and antiparallel.
    let out = row(0.0, 50);
    let mut there_back = out.clone();
    there_back.extend(out.into_iter().rev().skip(1));
    assert!(
        out_and_back_penalty(TrackView::from(&there_back), 20.0, 100.0) > 0.6,
        "a forward-and-reverse runs back over its own ground"
    );
    // A single straight pass ends far from its start: never scored.
    assert_eq!(
        out_and_back_penalty(TrackView::from(&row(0.0, 50)), 20.0, 100.0),
        0.0
    );
}

#[test]
fn tight_corner_on_a_closed_loop_is_not_an_out_and_back() {
    // A closed lap whose entry corner is hairpin-tight: the legs
    // into and out of the corner run antiparallel within `near`,
    // but only a corner's arc apart along the line, the corner's
    // own shape, not a retrace. An out-and-back's antiparallel
    // pairs sit a full out-leg apart. Regression: an
    // athletics oval charged its own entry corner 0.064, failed
    // the clean bar, and lost the closed-lap render to a
    // lap-plus-stem pass.
    let mut xy: Vec<(f64, f64)> = Vec::new();
    for i in 0..=6 {
        xy.push((5.0 * i as f64, 0.0));
    }
    for i in 1..6 {
        let a = -std::f64::consts::FRAC_PI_2 + std::f64::consts::PI * i as f64 / 6.0;
        xy.push((30.0 + 7.5 * a.cos(), 7.5 + 7.5 * a.sin()));
    }
    for i in (0..=6).rev() {
        xy.push((5.0 * i as f64, 15.0));
    }
    // Wide return arc closing the loop from (0, 15) back to (0, 0).
    let r = (55.0f64 * 55.0 + 7.5 * 7.5).sqrt();
    let a0 = (7.5f64).atan2(55.0);
    for i in 1..=72 {
        let a = a0 + (2.0 * std::f64::consts::PI - 2.0 * a0) * i as f64 / 72.0;
        xy.push((-55.0 + r * a.cos(), 7.5 + r * a.sin()));
    }
    let pts: Vec<GpsPoint> = xy
        .iter()
        .map(|&(x, y)| {
            GpsPoint::new(
                46.0 + y / 111_132.0,
                7.0 + x / (111_320.0 * 46.0f64.to_radians().cos()),
            )
        })
        .collect();
    assert_eq!(
        out_and_back_penalty(TrackView::from(&pts), 20.0, 100.0),
        0.0,
        "a tight corner is the loop's own shape, not a retrace"
    );
    assert_eq!(
        self_pass_penalty(&pts, 20.0, 100.0),
        0.0,
        "a single closed lap never revisits its own ground"
    );
}

#[test]
fn switchback_climb_is_not_an_out_and_back() {
    // Hairpins with antiparallel legs, but the line climbs away and
    // ends far from its start, so the closed-line gate never fires.
    let mut pts = Vec::new();
    for leg in 0..6 {
        let base = 46.0 + 6.0e-4 * leg as f64;
        let east = leg % 2 == 0;
        for i in 0..20 {
            let lng = if east {
                7.0 + 1.3e-4 * i as f64
            } else {
                7.0 + 1.3e-4 * (20 - i) as f64
            };
            pts.push(GpsPoint::new(base + 3.0e-5 * i as f64, lng));
        }
    }
    assert_eq!(
        out_and_back_penalty(TrackView::from(&pts), 20.0, 100.0),
        0.0,
        "a switchback climbs away; its hairpins are not a retrace"
    );
}

/// Scenario: a straight line 287 m long, its points 7 m apart, stored
/// from its south end and then turned end for end.
/// Expected behaviour: both stored orders keep the same points as
/// stations, since the station walk starts from the same end either way.
#[test]
fn line_stations_keep_the_same_points_whichever_way_a_line_is_stored() {
    let line: Vec<GpsPoint> = (0..=41)
        .map(|i| GpsPoint::new(46.0 + i as f64 * 7.0 / 111_320.0, 7.0))
        .collect();
    let turned: Vec<GpsPoint> = line.iter().rev().copied().collect();
    let kept = |l: &[GpsPoint]| -> Vec<GpsPoint> {
        let (_, stations) = line_stations(TrackView::from(l));
        let mut points: Vec<GpsPoint> = stations.iter().map(|&k| l[k]).collect();
        points.sort_by(|a, b| a.latitude.total_cmp(&b.latitude));
        points
    };
    assert_eq!(kept(&line), kept(&turned));
}

fn twin_line(ids: std::ops::Range<usize>, north_m: f64) -> FrequentSection {
    // 100 points over 2 km due east at 46.0, shifted `north_m` metres north.
    let dlat = north_m / 111_320.0;
    let mut s = FrequentSection {
        id: "s".to_string(),
        name: None,
        sport_type: "Run".to_string(),
        polyline: Vec::new(),
        representative_activity_id: "a".to_string(),
        representative_range: None,
        representative_reversed: false,
        activity_ids: Vec::new(),
        activity_portions: Vec::new(),
        visit_count: 0,
        distance_meters: 2000.0,
        activity_traces: HashMap::new(),
        confidence: 1.0,
        observation_count: 1,
        average_spread: 0.0,
        point_density: Vec::new(),
        scale: None,
        is_user_defined: false,
        stability: 1.0,
        elevation_gain_m: None,
        avg_grade_percent: None,
        version: 1,
        updated_at: None,
        created_at: None,
        enrichment: Default::default(),
        rank: None,
    };
    s.polyline = (0..100)
        .map(|i| GpsPoint::new(46.0 + dlat, 7.0 + i as f64 * 0.00026))
        .collect();
    s.activity_ids = ids.map(|i| format!("a{i}")).collect();
    s
}

#[test]
fn lines_drawn_on_one_path_with_the_same_visits_are_twins() {
    assert!(drawn_twins(&twin_line(0..55, 0.0), &twin_line(0..55, 3.0)));
    // Visits a little apart still count as the same effort.
    assert!(drawn_twins(&twin_line(0..55, 0.0), &twin_line(3..55, 3.0)));
}

#[test]
fn a_path_forty_metres_away_is_not_a_twin_whatever_its_visits() {
    assert!(!drawn_twins(
        &twin_line(0..55, 0.0),
        &twin_line(0..55, 40.0)
    ));
}

#[test]
fn the_same_path_with_other_visits_is_not_a_twin() {
    assert!(!drawn_twins(&twin_line(0..15, 0.0), &twin_line(0..55, 3.0)));
}
