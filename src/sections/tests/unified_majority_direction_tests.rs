use super::*;
use crate::Direction;

const POINTS: usize = 40;

/// A line running north, its elevation climbing with it.
fn climbing_north() -> Vec<GpsPoint> {
    (0..POINTS)
        .map(|i| GpsPoint::with_elevation(47.0 + i as f64 * 0.0005, 8.0, 400.0 + i as f64 * 2.0))
        .collect()
}

fn descending_south() -> Vec<GpsPoint> {
    let mut line = climbing_north();
    line.reverse();
    line
}

/// One lap per id, each along the whole line: `north` of them climbing
/// north and `south` of them descending south.
fn laps(north: usize, south: usize) -> Vec<(String, Vec<GpsPoint>)> {
    (0..north)
        .map(|i| (format!("north{i:02}"), climbing_north()))
        .chain((0..south).map(|i| (format!("south{i:02}"), descending_south())))
        .collect()
}

fn lookup(laps: &[(String, Vec<GpsPoint>)]) -> HashMap<&str, (&[GpsPoint], &[f64])> {
    laps.iter()
        .map(|(id, pts)| (id.as_str(), (pts.as_slice(), &[][..])))
        .collect()
}

/// A section drawn along `polyline` with one portion per lap, its flags
/// measured against the line, as a cluster's detection emits it.
fn section(polyline: Vec<GpsPoint>, laps: &[(String, Vec<GpsPoint>)]) -> FrequentSection {
    let distance_meters = crate::matching::calculate_route_distance(&polyline);
    let mut s = FrequentSection {
        id: "sec".to_string(),
        name: None,
        sport_type: "Ride".to_string(),
        polyline,
        representative_activity_id: laps[0].0.clone(),
        representative_range: Some((0, POINTS as u32)),
        representative_reversed: false,
        activity_ids: laps.iter().map(|(id, _)| id.clone()).collect(),
        activity_portions: laps
            .iter()
            .map(|(id, _)| SectionPortion {
                activity_id: id.clone(),
                start_index: 0,
                end_index: POINTS as u32,
                distance_meters,
                direction: Direction::Same,
            })
            .collect(),
        visit_count: laps.len() as u32,
        distance_meters,
        activity_traces: HashMap::new(),
        confidence: 1.0,
        observation_count: laps.len() as u32,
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
    enrich_section(&mut s, false);
    reorient_portion_flags(
        std::slice::from_mut(&mut s),
        &lookup(laps),
        &SectionConfig::default(),
        &mut PassMemo::default(),
    );
    s
}

/// The cold path's direction step: flags measured against the line, then
/// the line turned to face the majority.
fn orient(sections: &mut [FrequentSection], laps: &[(String, Vec<GpsPoint>)]) {
    reorient_portion_flags(
        sections,
        &lookup(laps),
        &SectionConfig::default(),
        &mut PassMemo::default(),
    );
    orient_to_majority(sections);
}

fn count(section: &FrequentSection, direction: Direction) -> usize {
    section
        .activity_portions
        .iter()
        .filter(|p| p.direction == direction)
        .count()
}

fn starts_south(section: &FrequentSection) -> bool {
    section.polyline[0].latitude < section.polyline[section.polyline.len() - 1].latitude
}

fn fold(
    existing: &[FrequentSection],
    fresh: FrequentSection,
    laps: &[(String, Vec<GpsPoint>)],
) -> FrequentSection {
    let out = resolve_fold(
        vec![fresh],
        Vec::new(),
        existing,
        &SectionUpdatePolicy::default(),
        &SectionConfig::default(),
        &lookup(laps),
        ResolveMemos {
            coverage: &mut HashMap::new(),
            passes: &mut PassMemo::default(),
        },
    );
    assert_eq!(out.catalogue.len(), 1, "the fold kept one section");
    assert_eq!(out.carried.len(), 1, "the fold carried the prior");
    out.catalogue.into_iter().next().unwrap()
}

#[test]
fn a_line_most_laps_ride_against_turns_to_face_them() {
    let laps = laps(2, 8);
    let mut sections = vec![section(climbing_north(), &laps)];

    orient(&mut sections, &laps);

    assert!(
        !starts_south(&sections[0]),
        "the start sits at the north end, where 8 laps start"
    );
    assert_eq!(count(&sections[0], Direction::Same), 8);
    assert!(
        sections[0].representative_reversed,
        "the line reads its representative's slice backwards"
    );
    assert_eq!(count(&sections[0], Direction::Reverse), 2);
}

/// The profile is read in the order the line runs, so a turned line's
/// climb becomes its descent.
#[test]
fn a_turned_line_reads_its_profile_the_way_it_now_runs() {
    let laps = laps(2, 8);
    let mut sections = vec![section(climbing_north(), &laps)];
    assert!(sections[0].elevation_gain_m.unwrap() > 50.0);

    orient(&mut sections, &laps);

    assert!(sections[0].elevation_gain_m.unwrap() < 1.0);
    assert!(sections[0].enrichment.elevation_loss_m.unwrap() > 50.0);
    assert!(sections[0].avg_grade_percent.unwrap() < 0.0);
}

#[test]
fn a_line_most_laps_ride_with_stays_as_drawn() {
    let laps = laps(8, 2);
    let mut sections = vec![section(climbing_north(), &laps)];

    orient(&mut sections, &laps);

    assert!(starts_south(&sections[0]));
    assert_eq!(count(&sections[0], Direction::Same), 8);
    assert!(!sections[0].representative_reversed);
}

/// The bar is 60 per cent of the portions and a lead of two: both have to
/// hold, and meeting both exactly is enough.
#[test]
fn the_line_turns_only_past_both_the_share_and_the_lead() {
    for (north, south, turns) in [
        (4, 6, true),
        (2, 3, false),
        (12, 13, false),
        (0, 2, true),
        (0, 1, false),
    ] {
        let laps = laps(north, south);
        let mut sections = vec![section(climbing_north(), &laps)];

        orient(&mut sections, &laps);

        assert_eq!(
            !starts_south(&sections[0]),
            turns,
            "{north} north, {south} south"
        );
    }
}

#[test]
fn a_section_the_athlete_drew_is_never_turned() {
    let laps = laps(0, 10);
    let mut sections = vec![section(climbing_north(), &laps)];
    sections[0].is_user_defined = true;

    orient(&mut sections, &laps);

    assert!(starts_south(&sections[0]));
    assert_eq!(count(&sections[0], Direction::Reverse), 10);
}

/// A detected cut, measured and turned the way a cluster's detection
/// leaves it before the fold sees it.
fn cut(polyline: Vec<GpsPoint>, laps: &[(String, Vec<GpsPoint>)]) -> FrequentSection {
    let mut sections = vec![section(polyline, laps)];
    orient(&mut sections, laps);
    sections.pop().unwrap()
}

/// The fold carries a prior an older build drew north while 80 per cent
/// of its laps ride south. The carried line is the fresh cut's, turned.
#[test]
fn a_fold_carries_the_fresh_cut_turned_to_its_majority() {
    let laps = laps(2, 8);
    let prior = section(climbing_north(), &laps);

    let out = fold(&[prior], cut(climbing_north(), &laps), &laps);

    assert!(!starts_south(&out));
    assert!(out.representative_reversed);
    assert_eq!(count(&out, Direction::Same), 8);
}

/// A section ridden 13 one way and 12 the other is never turned, so its
/// line runs the way its representative rode, fold after fold, whichever
/// way the prior ran. The direction is a function of the pool and not of
/// the order the laps arrived in.
#[test]
fn a_near_even_section_keeps_its_representatives_order_across_folds() {
    let laps = laps(12, 13);
    for (drawn, south) in [(climbing_north(), false), (descending_south(), true)] {
        let prior = section(descending_south(), &laps);

        let once = fold(&[prior], cut(drawn.clone(), &laps), &laps);
        let twice = fold(
            std::slice::from_ref(&once),
            cut(drawn.clone(), &laps),
            &laps,
        );

        for out in [&once, &twice] {
            assert_eq!(!starts_south(out), south, "drawn south: {south}");
            assert!(!out.representative_reversed);
        }
    }
}

/// A pinned line holds its geometry, so the fold measures its laps against
/// it and leaves it facing the way it was drawn.
#[test]
fn a_fold_never_turns_a_pinned_line() {
    let laps = laps(0, 10);
    let prior = section(climbing_north(), &laps);
    let out = resolve_fold(
        vec![section(climbing_north(), &laps)],
        Vec::new(),
        std::slice::from_ref(&prior),
        &SectionUpdatePolicy {
            pinned_ids: vec![prior.id.clone()],
            freeze_all_geometry: false,
        },
        &SectionConfig::default(),
        &lookup(&laps),
        ResolveMemos {
            coverage: &mut HashMap::new(),
            passes: &mut PassMemo::default(),
        },
    );

    let pinned = out
        .catalogue
        .iter()
        .find(|s| s.id == prior.id)
        .expect("the pin survives");
    assert!(starts_south(pinned));
    assert_eq!(count(pinned, Direction::Reverse), 10);
}
