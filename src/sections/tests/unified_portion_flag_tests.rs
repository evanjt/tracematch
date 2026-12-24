use super::*;
use crate::Direction;

fn line_north(n: usize) -> Vec<GpsPoint> {
    (0..n)
        .map(|i| GpsPoint {
            latitude: 47.0 + i as f64 * 0.0005,
            longitude: 8.0,
            elevation: None,
        })
        .collect()
}

fn section_with(polyline: Vec<GpsPoint>, portions: Vec<SectionPortion>) -> FrequentSection {
    let dist = crate::matching::calculate_route_distance(&polyline);
    FrequentSection {
        id: "sec".to_string(),
        name: None,
        sport_type: "All".to_string(),
        polyline,
        representative_activity_id: "a".to_string(),
        representative_range: None,
        representative_reversed: false,
        activity_ids: vec!["a".to_string()],
        activity_portions: portions,
        visit_count: 1,
        distance_meters: dist,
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
    }
}

fn portion(start: u32, end: u32, direction: Direction) -> SectionPortion {
    SectionPortion {
        activity_id: "a".to_string(),
        start_index: start,
        end_index: end,
        distance_meters: 100.0,
        direction,
    }
}

/// Expected behaviour: the flag says which way the lap runs along the line
/// the section emits, whatever line the portion was originally cut on.
#[test]
fn a_lap_against_the_emitted_line_reads_reverse() {
    let track = line_north(12);
    let mut against = line_north(12);
    against.reverse();
    let seconds: Vec<u32> = (0..8).map(|i| i as u32).collect();
    let tracks: HashMap<&str, (TrackView, &[u32])> =
        [("a", (track.as_slice().into(), seconds.as_slice()))]
            .into_iter()
            .collect();

    let mut sections = vec![
        section_with(against, vec![portion(0, 12, Direction::Same)]),
        section_with(line_north(12), vec![portion(0, 12, Direction::Reverse)]),
    ];
    reorient_portion_flags(
        &mut sections,
        &tracks,
        &SectionConfig::default(),
        &mut PassMemo::default(),
    );

    assert_eq!(
        sections[0].activity_portions[0].direction,
        Direction::Reverse
    );
    assert_eq!(sections[1].activity_portions[0].direction, Direction::Same);
}

/// Scenario: a row's range runs the line and carries on past its end, then
/// comes back to the line's start along a street clear of the line, so its
/// two ends project onto the same end of the line.
///
/// Expected behaviour: the flag is the direction of the pass the row
/// holds over the line, whatever flag the cut gave it.
#[test]
fn a_row_that_leaves_the_line_and_returns_reads_its_pass() {
    let up = line_north(12);
    let top = up[11];
    let back: Vec<GpsPoint> = (0..12)
        .map(|i| GpsPoint {
            latitude: top.latitude - i as f64 * 0.0005,
            longitude: 8.0 + 0.002,
            elevation: None,
        })
        .collect();
    let track: Vec<GpsPoint> = up
        .iter()
        .copied()
        .chain([GpsPoint {
            latitude: top.latitude,
            longitude: 8.001,
            elevation: None,
        }])
        .chain(back)
        .collect();
    let seconds: Vec<u32> = (0..track.len()).map(|i| i as u32).collect();
    let tracks: HashMap<&str, (TrackView, &[u32])> =
        [("a", (track.as_slice().into(), seconds.as_slice()))]
            .into_iter()
            .collect();

    let mut sections = vec![section_with(
        line_north(12),
        vec![portion(0, track.len() as u32, Direction::Reverse)],
    )];
    reorient_portion_flags(
        &mut sections,
        &tracks,
        &SectionConfig::default(),
        &mut PassMemo::default(),
    );

    assert_eq!(sections[0].activity_portions[0].direction, Direction::Same);
}

#[test]
fn a_portion_the_pool_no_longer_holds_is_left_alone() {
    let tracks: HashMap<&str, (TrackView, &[u32])> = HashMap::new();
    let mut sections = vec![section_with(
        line_north(12),
        vec![portion(0, 12, Direction::Reverse)],
    )];
    reorient_portion_flags(
        &mut sections,
        &tracks,
        &SectionConfig::default(),
        &mut PassMemo::default(),
    );

    assert_eq!(
        sections[0].activity_portions[0].direction,
        Direction::Reverse
    );
}

#[test]
fn a_portion_too_short_to_measure_keeps_its_flag() {
    let track = line_north(12);
    let seconds: Vec<u32> = (0..8).map(|i| i as u32).collect();
    let tracks: HashMap<&str, (TrackView, &[u32])> =
        [("a", (track.as_slice().into(), seconds.as_slice()))]
            .into_iter()
            .collect();
    let mut against = line_north(12);
    against.reverse();

    let mut sections = vec![section_with(against, vec![portion(0, 2, Direction::Same)])];
    reorient_portion_flags(
        &mut sections,
        &tracks,
        &SectionConfig::default(),
        &mut PassMemo::default(),
    );

    assert_eq!(sections[0].activity_portions[0].direction, Direction::Same);
}

/// An `end_index` past the track is clamped rather than panicking, which is
/// the shape a stale carried portion carries.
#[test]
fn an_end_past_the_track_is_clamped() {
    let track = line_north(12);
    let seconds: Vec<u32> = (0..8).map(|i| i as u32).collect();
    let tracks: HashMap<&str, (TrackView, &[u32])> =
        [("a", (track.as_slice().into(), seconds.as_slice()))]
            .into_iter()
            .collect();
    let mut against = line_north(12);
    against.reverse();

    let mut sections = vec![section_with(
        against,
        vec![portion(0, 400, Direction::Same)],
    )];
    reorient_portion_flags(
        &mut sections,
        &tracks,
        &SectionConfig::default(),
        &mut PassMemo::default(),
    );

    assert_eq!(
        sections[0].activity_portions[0].direction,
        Direction::Reverse
    );
}

#[test]
fn a_section_with_no_line_is_left_alone() {
    let track = line_north(12);
    let seconds: Vec<u32> = (0..8).map(|i| i as u32).collect();
    let tracks: HashMap<&str, (TrackView, &[u32])> =
        [("a", (track.as_slice().into(), seconds.as_slice()))]
            .into_iter()
            .collect();

    let mut sections = vec![section_with(
        line_north(2),
        vec![portion(0, 12, Direction::Same)],
    )];
    reorient_portion_flags(
        &mut sections,
        &tracks,
        &SectionConfig::default(),
        &mut PassMemo::default(),
    );

    assert_eq!(sections[0].activity_portions[0].direction, Direction::Same);
}
