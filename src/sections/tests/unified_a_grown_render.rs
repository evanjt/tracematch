use super::*;

const LAT: f64 = 46.0;
const CELL: f64 = 100.0;

/// A street east from the origin, a point every 10 m, `north` metres off
/// the centre line, with a detour `away` metres north between `from` and
/// `to` metres along.
fn street(len_m: f64, north: f64, detour: Option<(f64, f64, f64)>) -> Vec<GpsPoint> {
    (0..=(len_m / 10.0) as usize)
        .map(|i| {
            let x = i as f64 * 10.0;
            let off = match detour {
                Some((from, to, away)) if x >= from && x <= to => away,
                _ => 0.0,
            };
            GpsPoint::new(
                LAT + (north + off) / 111_132.0,
                7.0 + x / (111_320.0 * LAT.to_radians().cos()),
            )
        })
        .collect()
}

fn whole(tracks: &[Vec<GpsPoint>], ts: std::ops::Range<usize>) -> Vec<Portion> {
    ts.map(|t| (t, 0, tracks[t].len(), 0.0)).collect()
}

/// The child's render derived from the parent's kept support, and the
/// same render with no support at hand.
fn grown(
    tracks: &[Vec<GpsPoint>],
    parent: &[Portion],
    added: &[Portion],
) -> (RenderLeaf, RenderLeaf) {
    let views: Vec<(&str, TrackView)> = tracks
        .iter()
        .map(|t| ("ride", t.as_slice().into()))
        .collect();
    let nums: Vec<u32> = (0..tracks.len() as u32).collect();
    let none = vec![false; tracks.len()];
    let mut routed = none.clone();
    for p in added {
        routed[p.0] = true;
    }
    let mut memo = SupportMemo::default();
    let before = render_leaf(
        parent,
        &views,
        &nums,
        &HashMap::new(),
        &memo,
        &none,
        LAT,
        CELL,
    );
    memo.keep(render_key(parent, &nums, LAT, CELL), before.support);
    memo.next_fold();
    let child: Vec<Portion> = parent.iter().chain(added).copied().collect();
    let derived = render_leaf(
        &child,
        &views,
        &nums,
        &HashMap::new(),
        &memo,
        &routed,
        LAT,
        CELL,
    );
    let full = render_leaf(
        &child,
        &views,
        &nums,
        &HashMap::new(),
        &SupportMemo::default(),
        &routed,
        LAT,
        CELL,
    );
    (derived, full)
}

fn assert_same(derived: &RenderLeaf, full: &RenderLeaf) {
    let bits = |l: &RenderLeaf| -> Vec<(usize, usize, u64, u64)> {
        l.rows
            .iter()
            .map(|r| (r.1, r.2, r.3.to_bits(), r.4.to_bits()))
            .collect()
    };
    assert_eq!(
        bits(derived),
        bits(full),
        "derived rows differ from the full scan"
    );
    assert_eq!(
        derived.support, full.support,
        "derived support differs from the full scan"
    );
}

/// Four rides on one street, the last with a 200 m detour 40 m north, so
/// the detour reads as a minority run.
fn four_with_a_detour() -> Vec<Vec<GpsPoint>> {
    vec![
        street(1000.0, 0.0, None),
        street(1000.0, 3.0, None),
        street(1000.0, -3.0, None),
        street(1000.0, 1.5, Some((300.0, 500.0, 40.0))),
    ]
}

#[test]
fn a_new_track_with_two_passes_derives_the_full_scan_rows() {
    let mut tracks = four_with_a_detour();
    let mut there_back = street(1000.0, 2.0, Some((300.0, 500.0, 40.0)));
    let turn = there_back.len();
    there_back.extend(street(1000.0, -2.0, None).into_iter().rev());
    tracks.push(there_back);
    let added = [(4, 0, turn, 0.0), (4, turn, tracks[4].len(), 0.0)];
    let (derived, full) = grown(&tracks, &whole(&tracks, 0..4), &added);
    assert!(
        full.rows.iter().any(|r| r.4 > 0.0),
        "the detour must read as a run"
    );
    assert_same(&derived, &full);
    assert!(
        derived.tests < full.tests,
        "the derived render must test fewer points"
    );
}

#[test]
fn a_new_track_far_from_every_sample_derives_the_full_scan_rows() {
    let mut tracks = four_with_a_detour();
    tracks.push(street(1000.0, 500.0, None));
    let added = whole(&tracks, 4..5);
    let (derived, full) = grown(&tracks, &whole(&tracks, 0..4), &added);
    assert_same(&derived, &full);
}

#[test]
fn contributors_crossing_the_floor_of_three_derive_the_full_scan_rows() {
    // Two rides render no run at all; the third lifts the candidate to
    // the floor and the detour starts to count.
    let tracks = vec![
        street(1000.0, 0.0, None),
        street(1000.0, 1.5, Some((300.0, 500.0, 40.0))),
        street(1000.0, -3.0, None),
    ];
    let (before, _) = grown(&tracks[..2], &whole(&tracks, 0..1), &whole(&tracks, 1..2));
    assert!(
        before.rows.iter().all(|r| r.4 == 0.0),
        "under the floor, no run"
    );
    let (derived, full) = grown(&tracks, &whole(&tracks, 0..2), &whole(&tracks, 2..3));
    assert!(
        full.rows.iter().any(|r| r.4 > 0.0),
        "at the floor the detour reads as a run"
    );
    assert_same(&derived, &full);
}

#[test]
fn a_parent_with_no_kept_support_falls_back_to_the_full_scan() {
    let mut tracks = four_with_a_detour();
    tracks.push(street(1000.0, 2.0, None));
    let views: Vec<(&str, TrackView)> = tracks
        .iter()
        .map(|t| ("ride", t.as_slice().into()))
        .collect();
    let nums: Vec<u32> = (0..tracks.len() as u32).collect();
    let mut routed = vec![false; tracks.len()];
    routed[4] = true;
    let mut memo = SupportMemo::default();
    // Kept support for another portion set is no parent of this one.
    let other = whole(&tracks, 0..3);
    let kept = render_leaf(
        &other,
        &views,
        &nums,
        &HashMap::new(),
        &memo,
        &routed,
        LAT,
        CELL,
    );
    memo.keep(render_key(&other, &nums, LAT, CELL), kept.support);
    let child = whole(&tracks, 0..5);
    let fallen = render_leaf(
        &child,
        &views,
        &nums,
        &HashMap::new(),
        &memo,
        &routed,
        LAT,
        CELL,
    );
    let full = render_leaf(
        &child,
        &views,
        &nums,
        &HashMap::new(),
        &SupportMemo::default(),
        &routed,
        LAT,
        CELL,
    );
    assert_same(&fallen, &full);
    assert_eq!(
        fallen.tests, full.tests,
        "with no parent every pass scans the whole index"
    );
}

#[test]
fn a_hundred_pass_candidate_gaining_one_pays_for_the_new_pass_only() {
    // A hundred rides on one street, each a metre or so off the next, so
    // every pass is within reach of every sample: the full scan's n².
    let mut tracks: Vec<Vec<GpsPoint>> = (0..101)
        .map(|i| street(1000.0, (i % 11) as f64 - 5.0, None))
        .collect();
    tracks[37] = street(1000.0, 1.0, Some((300.0, 500.0, 40.0)));
    let (derived, full) = grown(&tracks, &whole(&tracks, 0..100), &whole(&tracks, 100..101));
    assert_same(&derived, &full);
    // The derived render tests each old sample against the one new pass
    // and the new pass's samples against all 101, about 2/101 of the
    // full scan, which tests every sample against all 101.
    assert!(
        derived.tests * 25 < full.tests,
        "derived {} tests against the full scan's {}",
        derived.tests,
        full.tests
    );
}

#[test]
fn a_fold_of_one_ride_pays_for_its_portions_not_the_candidate_square() {
    let rides: Vec<(String, Vec<GpsPoint>)> = (0..40)
        .map(|i| {
            (
                format!("ride{i:02}"),
                street(2000.0, (i % 9) as f64 - 4.0, None),
            )
        })
        .collect();
    let sports: HashMap<String, String> = rides
        .iter()
        .map(|(id, _)| (id.clone(), "Ride".into()))
        .collect();
    let starts: HashMap<String, i64> = rides
        .iter()
        .enumerate()
        .map(|(i, (id, _))| (id.clone(), 1_700_000_000 + i as i64 * 86_400))
        .collect();
    let config = SectionConfig::default();
    let policy = SectionUpdatePolicy::default();
    let fold = |cache: &mut SectionEvidenceCache,
                existing: &[FrequentSection],
                pool: &[(String, Vec<GpsPoint>)],
                ids: &[&str]| {
        detect_fold(
            cache,
            existing,
            &DetectInput::new(pool, &sports).with_start_epochs(&starts),
            ids,
            &config,
            &policy,
            None,
        )
        .unwrap()
        .catalogue
    };

    let mut warm = SectionEvidenceCache::new();
    let ids: Vec<&str> = rides[..39].iter().map(|(id, _)| id.as_str()).collect();
    let catalogue = fold(&mut warm, &[], &rides[..39], &ids);
    assert!(!catalogue.is_empty(), "the street must emit a section");
    let before = warm.render_tests();
    let folded = fold(&mut warm, &catalogue, &rides, &["ride39"]);
    let one_ride = warm.render_tests() - before;

    let mut cold = SectionEvidenceCache::new();
    let all: Vec<&str> = rides.iter().map(|(id, _)| id.as_str()).collect();
    let batch = fold(&mut cold, &[], &rides, &all);
    let enc = |s: &[FrequentSection]| serde_json::to_string(s).unwrap();
    assert_eq!(
        enc(&folded),
        enc(&batch),
        "the fold must cut what the batch cuts"
    );
    assert!(
        one_ride * 5 < cold.render_tests(),
        "one ride's render made {one_ride} tests against a cold render's {}",
        cold.render_tests()
    );
}
