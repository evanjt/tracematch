use super::*;

fn sec(id: &str, visits: u32, pts: Vec<GpsPoint>) -> FrequentSection {
    let dist = crate::matching::calculate_route_distance(&pts);
    FrequentSection {
        id: id.to_string(),
        name: None,
        sport_type: "All".to_string(),
        polyline: pts,
        representative_activity_id: "a".to_string(),
        representative_range: None,
        representative_reversed: false,
        activity_ids: vec!["a".to_string()],
        activity_portions: Vec::new(),
        visit_count: visits,
        distance_meters: dist,
        activity_traces: HashMap::new(),
        confidence: 1.0,
        observation_count: visits,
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

fn east_line(x0: f64, x1: f64, y: f64) -> Vec<GpsPoint> {
    let m_lng = 111_320.0 * 46.0f64.to_radians().cos();
    let n = ((x1 - x0).abs() / 10.0) as usize;
    (0..=n)
        .map(|k| {
            let x = x0 + (x1 - x0) * k as f64 / n as f64;
            GpsPoint::new(46.0 + y / 111_132.0, 7.0 + x / m_lng)
        })
        .collect()
}

/// The clip is a display adjustment and nothing else. The traffic on the
/// ground did not change when the line the user sees got shorter, so the
/// population the redraw measured stands, and a contributor whose coverage
/// sat entirely in the clipped tail still counts toward the section. A
/// comment said so and was 300 lines from the code it described, which is
/// how this came to be read as a bug twice.
#[test]
fn the_clip_moves_the_line_and_leaves_the_population_alone() {
    let busy = east_line(0.0, 1000.0, 0.0);
    let mut quiet = east_line(800.0, 1000.0, 10.0);
    quiet.extend(east_line(1010.0, 1780.0, 40.0));
    let mut sections = vec![sec("s_busy", 73, busy), sec("s_quiet", 65, quiet)];
    sections[1].activity_ids = vec!["a".to_string(), "b".to_string(), "c".to_string()];
    sections[1].activity_portions = vec![
        SectionPortion {
            activity_id: "a".to_string(),
            start_index: 0,
            end_index: 40,
            distance_meters: 400.0,
            direction: crate::Direction::Same,
        },
        SectionPortion {
            activity_id: "b".to_string(),
            start_index: 0,
            end_index: 12,
            distance_meters: 120.0,
            direction: crate::Direction::Same,
        },
    ];
    sections[1].representative_range = Some((0, 96));
    let before = sections[1].clone();

    let mut records = Vec::new();
    reconcile_seam_overruns(&mut sections, 46.0, 150.0, &mut records);

    let after = &sections[1];
    assert!(
        after.polyline.len() < before.polyline.len(),
        "the quieter line clips back to the meet"
    );
    assert!(after.distance_meters < before.distance_meters);
    assert_ne!(after.representative_range, before.representative_range);

    assert_eq!(after.visit_count, before.visit_count);
    assert_eq!(after.activity_ids, before.activity_ids);
    assert_eq!(
        after.activity_portions.len(),
        before.activity_portions.len(),
        "a contributor whose pass sat in the clipped end still counts"
    );
    assert_eq!(
        after.activity_portions[1].end_index, before.activity_portions[1].end_index,
        "the portions are the pre-clip line's and are not re-cut"
    );
}

#[test]
fn an_overrunning_tail_clips_back_to_the_meet() {
    // The busier line covers x 0..1000; the quieter neighbour's
    // opening 200 m runs a GPS-drift lane (10 m) alongside it
    // before diverging east. The quieter line clips to the meet;
    // the busier keeps its full render. Regression: full
    // sec_all_146/149 double-drew ~200 m of the same trail from
    // two activities' traces.
    let busy = east_line(0.0, 1000.0, 0.0);
    let mut quiet = east_line(800.0, 1000.0, 10.0);
    quiet.extend(east_line(1010.0, 1780.0, 40.0));
    let mut sections = vec![sec("s_busy", 73, busy.clone()), sec("s_quiet", 65, quiet)];
    let mut records = Vec::new();
    reconcile_seam_overruns(&mut sections, 46.0, 150.0, &mut records);
    assert_eq!(
        sections[0].polyline.len(),
        busy.len(),
        "the busier line must keep its full render"
    );
    let [record] = records.as_slice() else {
        panic!("one clip, one record, got {}", records.len());
    };
    let BoundaryReason::SeamClip {
        clipped_metres,
        kept_metres,
    } = &record.reason
    else {
        panic!("the seam pass records a SeamClip, got {:?}", record.reason);
    };
    assert_eq!(record.section_ids, ["s_quiet"]);
    // The 200 m lane plus the 31 m jump onto the diverging leg.
    assert!(
        (225.0..=237.0).contains(clipped_metres),
        "the overrun is the clip, got {clipped_metres:.0}"
    );
    assert!(
        (kept_metres - sections[1].distance_meters).abs() < 1e-6,
        "kept metres is the line that remains"
    );
    assert!(
        (record.longitude - sections[1].polyline[0].longitude).abs() < 1e-9,
        "the record sits at the meet the line now starts from"
    );
    let q0 = &sections[1].polyline[0];
    let m_lng = 111_320.0 * 46.0f64.to_radians().cos();
    let qx = (q0.longitude - 7.0) * m_lng;
    assert!(
        qx > 990.0,
        "quieter line still starts at x {qx:.0}: the overrun did not clip to the meet"
    );
}

#[test]
fn a_meeting_end_is_not_an_overrun() {
    // Chain members whose ends merely touch within tolerance for a
    // few metres must keep their renders.
    let a = east_line(0.0, 1000.0, 0.0);
    let b = east_line(990.0, 1990.0, 8.0);
    let mut sections = vec![sec("s_a", 40, a.clone()), sec("s_b", 30, b.clone())];
    let mut records = Vec::new();
    reconcile_seam_overruns(&mut sections, 46.0, 150.0, &mut records);
    assert_eq!(sections[0].polyline.len(), a.len());
    assert_eq!(sections[1].polyline.len(), b.len());
    assert!(records.is_empty(), "no clip, no record: {records:?}");
}

#[test]
fn a_closed_ring_beside_a_busier_path_stays_whole() {
    // A lapped ring hugs the busier walking path around its own
    // ground: a revolution is self-justified, never an overrun.
    let m_lng = 111_320.0 * 46.0f64.to_radians().cos();
    let ring: Vec<GpsPoint> = (0..=60)
        .map(|k| {
            let a = std::f64::consts::PI * 2.0 * k as f64 / 60.0;
            GpsPoint::new(
                46.0 + (70.0 * a.sin()) / 111_132.0,
                7.0 + (70.0 + 70.0 * a.cos()) / m_lng,
            )
        })
        .collect();
    let path: Vec<GpsPoint> = (0..=80)
        .map(|k| {
            let a = std::f64::consts::PI * 2.0 * k as f64 / 80.0;
            GpsPoint::new(
                46.0 + (85.0 * a.sin()) / 111_132.0,
                7.0 + (70.0 + 85.0 * a.cos()) / m_lng,
            )
        })
        .collect();
    let ring_len = ring.len();
    let mut sections = vec![sec("s_path", 68, path), sec("s_ring", 9, ring)];
    reconcile_seam_overruns(&mut sections, 46.0, 150.0, &mut Vec::new());
    assert_eq!(
        sections[1].polyline.len(),
        ring_len,
        "the closed ring must keep its full revolution"
    );
}

#[test]
fn parallel_streets_are_never_touched() {
    // Two genuinely parallel lines 40 m apart sit wider than the
    // drift scale and keep their full renders.
    let a = east_line(0.0, 1000.0, 0.0);
    let b = east_line(0.0, 1000.0, 40.0);
    let mut sections = vec![sec("s_a", 40, a.clone()), sec("s_b", 30, b.clone())];
    reconcile_seam_overruns(&mut sections, 46.0, 150.0, &mut Vec::new());
    assert_eq!(sections[0].polyline.len(), a.len());
    assert_eq!(sections[1].polyline.len(), b.len());
}

/// Scenario: one track carries two sections whose cuts overlap by
/// 70 m. The first is 160 m, the second 500 m, and the minimum is 150.
/// Expected behaviour: the joint snap would move the first's end back
/// to the overlap's midpoint and leave it 130 m, so the alignment
/// leaves both lines as they were counted.
#[test]
fn chain_alignment_never_cuts_a_section_under_the_minimum() {
    let track: Vec<GpsPoint> = (0..100)
        .map(|i| GpsPoint::new(46.0 + i as f64 * 10.0 / 111_320.0, 7.0))
        .collect();
    let mut sections = vec![
        sec("s_a", 5, track[0..17].to_vec()),
        sec("s_b", 5, track[10..60].to_vec()),
    ];
    let portions: Vec<Vec<Portion>> = vec![vec![(0, 0, 17, 160.0)], vec![(0, 10, 60, 500.0)]];
    let tracks = [("t", TrackView::from(&track))];
    let tun = Tunables::DEFAULT;
    let _ = unify_chain_references(
        &mut sections,
        &portions,
        &tracks,
        AlignScale {
            cell_size: 50.0,
            divergence: 0.25,
            min_len: 150.0,
        },
        &tun,
        &mut LeafMemos::default(),
    );
    for s in &sections {
        assert!(
            s.distance_meters >= 150.0,
            "{} was cut to {:.1} m",
            s.id,
            s.distance_meters
        );
    }
}
