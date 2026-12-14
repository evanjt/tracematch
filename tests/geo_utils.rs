//! Tests for geo_utils module

use tracematch::GpsPoint;
use tracematch::geo_utils::*;

fn approx_eq(a: f64, b: f64, epsilon: f64) -> bool {
    (a - b).abs() < epsilon
}

#[test]
fn test_haversine_distance_known_value() {
    // London to Paris is approximately 344 km
    let london = GpsPoint::new(51.5074, -0.1278);
    let paris = GpsPoint::new(48.8566, 2.3522);
    let dist = haversine_distance(&london, &paris);
    assert!(approx_eq(dist, 343_560.0, 5000.0)); // Within 5km
}

#[test]
fn test_compute_bounds() {
    let track = vec![
        GpsPoint::new(51.50, -0.13),
        GpsPoint::new(51.51, -0.12),
        GpsPoint::new(51.505, -0.125),
    ];
    let bounds = compute_bounds(&track);
    assert_eq!(bounds.min_lat, 51.50);
    assert_eq!(bounds.max_lat, 51.51);
    assert_eq!(bounds.min_lng, -0.13);
    assert_eq!(bounds.max_lng, -0.12);
}

#[test]
fn project_onto_line_reports_gap_and_distance_along() {
    let line = vec![
        GpsPoint::new(47.0, 8.0),
        GpsPoint::new(47.001, 8.0),
        GpsPoint::new(47.002, 8.0),
    ];
    let at = GpsPoint::new(47.0015, 8.0);
    let (gap, along) = project_onto_line(&line, &at, LineTie::Earliest).unwrap();
    assert!(gap < 1e-6, "on the line, gap {gap}");
    let expected = haversine_distance(&line[0], &line[1]) + haversine_distance(&line[1], &at);
    assert!(
        approx_eq(along, expected, 0.01),
        "along {along} vs {expected}"
    );

    let beside = GpsPoint::new(47.0005, 8.001);
    let (gap, along) = project_onto_line(&line, &beside, LineTie::Earliest).unwrap();
    let expected_gap = 0.001 * 47.0005_f64.to_radians().cos() * 111_194.9;
    assert!(
        approx_eq(gap, expected_gap, 0.5),
        "gap {gap} vs {expected_gap}"
    );
    assert!(approx_eq(
        along,
        haversine_distance(&line[0], &line[1]) / 2.0,
        0.5
    ));
}

#[test]
fn project_onto_line_empty_and_single_point_lines_have_no_projection() {
    let at = GpsPoint::new(47.0, 8.0);
    assert!(project_onto_line(&[], &at, LineTie::Earliest).is_none());
    assert!(project_onto_line(std::slice::from_ref(&at), &at, LineTie::LowestAlong).is_none());
}

#[test]
fn project_onto_line_tie_picks_by_the_stated_rule() {
    // Out and back along one meridian: the target is equally near both legs.
    let line = vec![
        GpsPoint::new(47.0, 8.0),
        GpsPoint::new(47.002, 8.0),
        GpsPoint::new(47.0, 8.0),
    ];
    let at = GpsPoint::new(47.001, 8.0);
    let (_, earliest) = project_onto_line(&line, &at, LineTie::Earliest).unwrap();
    let (_, lowest) = project_onto_line(&line, &at, LineTie::LowestAlong).unwrap();
    let half = haversine_distance(&line[0], &line[1]) / 2.0;
    assert!(approx_eq(earliest, half, 0.01));
    assert!(approx_eq(lowest, half, 0.01));
}
