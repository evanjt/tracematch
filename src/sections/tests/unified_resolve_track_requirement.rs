use super::*;

/// The one section shape this module needs, spelled out because
/// `FrequentSection` has no `Default` and the fields the test cares about are
/// the polyline and the portions.
fn section_for_direction_test(
    polyline: Vec<GpsPoint>,
    portions: Vec<SectionPortion>,
) -> FrequentSection {
    let distance_meters = crate::matching::calculate_route_distance(&polyline);
    FrequentSection {
        id: "sec".to_string(),
        name: None,
        sport_type: "All".to_string(),
        polyline,
        representative_activity_id: "absent".to_string(),
        representative_range: None,
        representative_reversed: false,
        activity_ids: vec!["absent".to_string()],
        activity_portions: portions,
        visit_count: 1,
        distance_meters,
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

#[test]
fn the_set_is_the_routed_ids_plus_the_recomputed_members() {
    let wanted = tracks_the_resolve_reads(&["a9"], ["a1", "a2", "a9"].into_iter());

    assert_eq!(
        wanted.iter().copied().collect::<Vec<_>>(),
        vec!["a1", "a2", "a9"],
        "the new id is in it once, not twice"
    );
}

#[test]
fn a_routed_id_with_no_cluster_yet_is_still_asked_for() {
    // The first activity of a new sport routes into a cluster too small to
    // recompute, so it appears in no member list and the resolve still needs
    // its track.
    let wanted = tracks_the_resolve_reads(&["a9"], std::iter::empty());

    assert!(wanted.contains("a9"));
    assert_eq!(wanted.len(), 1);
}

#[test]
fn nothing_routed_and_nothing_recomputed_asks_for_nothing() {
    assert!(tracks_the_resolve_reads(&[], std::iter::empty()).is_empty());
}

/// The property the narrowing rests on: an absent track leaves the portion's
/// stored direction alone. If this ever became a reset to `Same`, narrowing
/// the set would silently reorient every untouched section.
#[test]
fn an_absent_track_leaves_the_stored_direction_alone() {
    let polyline: Vec<GpsPoint> = (0..40)
        .map(|i| GpsPoint::new(46.0 + f64::from(i) * 0.0005, 7.0))
        .collect();
    let mut sections = vec![section_for_direction_test(
        polyline,
        vec![SectionPortion {
            activity_id: "absent".to_string(),
            start_index: 0,
            end_index: 30,
            distance_meters: 800.0,
            direction: crate::Direction::Reverse,
        }],
    )];

    reorient_portion_flags(
        &mut sections,
        &HashMap::new(),
        &SectionConfig::default(),
        &mut PassMemo::default(),
    );

    assert_eq!(
        sections[0].activity_portions[0].direction,
        crate::Direction::Reverse,
        "an absent track must not reset the direction"
    );
}
