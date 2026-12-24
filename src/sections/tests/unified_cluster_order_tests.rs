use super::*;

fn track(lat: f64, lng: f64) -> Vec<GpsPoint> {
    (0..10)
        .map(|i| GpsPoint {
            latitude: lat + f64::from(i) * 0.00001,
            longitude: lng,
            elevation: None,
        })
        .collect()
}

/// Two clusters sharing a south-west corner must order by their lowest
/// member index, not by whatever order the union-find map drained in.
#[test]
fn clusters_tied_on_a_corner_order_by_lowest_member() {
    let a = track(46.0, 7.0);
    let b = track(46.0, 7.5);
    let tracks: Vec<(&str, TrackView)> =
        vec![("a", TrackView::from(&a)), ("b", TrackView::from(&b))];

    let first = geo_clusters(&tracks, 50.0);
    for _ in 0..20 {
        assert_eq!(
            geo_clusters(&tracks, 50.0),
            first,
            "the cluster order changed between runs on the same input"
        );
    }
    let lowest: Vec<Option<&usize>> = first.iter().map(|members| members.first()).collect();
    let mut sorted = lowest.clone();
    sorted.sort();
    assert_eq!(
        lowest, sorted,
        "clusters must come out in lowest-member order"
    );
}
