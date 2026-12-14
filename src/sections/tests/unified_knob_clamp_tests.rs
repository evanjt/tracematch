use super::*;

fn at(proximity: f64, divergence: f64) -> SectionConfig {
    SectionConfig {
        proximity_threshold: proximity,
        divergence_threshold: divergence,
        ..SectionConfig::default()
    }
}

#[test]
fn the_cell_is_half_the_proximity_between_its_floor_and_its_cap() {
    assert_eq!(cluster_cell_size(&at(200.0, 0.2)), 100.0);
    assert_eq!(cluster_cell_size(&at(240.0, 0.2)), 120.0);
}

#[test]
fn the_cell_floors_at_fifty_and_caps_at_one_fifty() {
    // Everything at or below 100 m draws the same grid, and everything at
    // or above 300 m draws the same grid. That is the flattening a sweep
    // past the slider has to be able to name.
    assert_eq!(cluster_cell_size(&at(10.0, 0.2)), 50.0);
    assert_eq!(cluster_cell_size(&at(100.0, 0.2)), 50.0);
    assert_eq!(cluster_cell_size(&at(300.0, 0.2)), 150.0);
    assert_eq!(cluster_cell_size(&at(600.0, 0.2)), 150.0);
}

#[test]
fn divergence_passes_through_inside_its_range() {
    assert_eq!(clamped_divergence(&at(200.0, 0.05)), 0.05);
    assert_eq!(clamped_divergence(&at(200.0, 0.25)), 0.25);
    assert_eq!(clamped_divergence(&at(200.0, 0.5)), 0.5);
}

#[test]
fn divergence_clamps_to_exactly_the_slider_range() {
    assert_eq!(clamped_divergence(&at(200.0, 0.01)), 0.05);
    assert_eq!(clamped_divergence(&at(200.0, 0.8)), 0.5);
}

#[test]
fn the_same_traffic_share_is_the_clamped_divergences_complement() {
    assert!((same_traffic_share(&at(200.0, 0.2)) - 0.8).abs() < 1e-12);
    // Past the clamp both ends collapse onto one share, which is what a
    // control that moves and changes nothing looks like from here.
    assert_eq!(
        same_traffic_share(&at(200.0, 0.8)),
        same_traffic_share(&at(200.0, 0.5))
    );
    assert_eq!(
        same_traffic_share(&at(200.0, 0.01)),
        same_traffic_share(&at(200.0, 0.05))
    );
}
