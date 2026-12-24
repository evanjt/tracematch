use super::*;

const CELL_M: f64 = 100.0;

/// A line due east of `steps` ten-metre steps.
fn east_line(steps: u16) -> Vec<GpsPoint> {
    let m_lng = 111_320.0 * 46.0f64.to_radians().cos();
    (0..=steps)
        .map(|k| GpsPoint::new(46.0, 7.0 + 10.0 * f64::from(k) / m_lng))
        .collect()
}

/// Two riders run an 820 m line whole on two days, four more run the
/// first 200 m of it, and a section is drawn over those 200 m. The
/// riders are tracks 0 and 1 (long) and 2 to 5 (short).
struct Ground {
    tracks: Vec<Vec<GpsPoint>>,
    epochs: Vec<Option<i64>>,
}

impl Ground {
    fn new() -> Self {
        let mut tracks = vec![east_line(82), east_line(82)];
        tracks.extend((0..4).map(|_| east_line(20)));
        let epochs = [0, 40, 10, 20, 30, 50]
            .iter()
            .map(|d| Some(d * 86_400))
            .collect();
        Ground { tracks, epochs }
    }

    fn portions(&self, long_riders: usize) -> Vec<Portion> {
        self.tracks
            .iter()
            .enumerate()
            .filter(|(t, _)| *t >= 2 || *t < long_riders)
            .map(|(t, line)| {
                (
                    t,
                    0,
                    line.len(),
                    crate::matching::calculate_route_distance(line),
                )
            })
            .collect()
    }

    /// The drawn line's points as the fold stores them, every third one.
    fn accepted(grid: &CellGrid, drawn: &[GpsPoint]) -> CellMap<Vec<(GpsPoint, u32)>> {
        let mut by_cell: CellMap<Vec<(GpsPoint, u32)>> = Default::default();
        for p in drawn.iter().step_by(3) {
            by_cell
                .entry(grid.cell_of(p.latitude, p.longitude))
                .or_default()
                .push((*p, 0));
        }
        by_cell
    }

    fn verdict(&self, long_riders: usize, drawn_m: f64, covered_steps: u16) -> Option<UndrawnPass> {
        let grid = CellGrid::new(CELL_M, 46.0);
        let cells: CellSet = self.tracks[0]
            .iter()
            .map(|p| grid.cell_of(p.latitude, p.longitude))
            .collect();
        let accepted_points = Self::accepted(&grid, &east_line(covered_steps));
        let accepted_tracks = vec![(0..6u32).collect::<TrackSet>()];
        let accepted = AcceptedGround {
            points: &accepted_points,
            tracks: &accepted_tracks,
            grid: &grid,
            same_traffic: 0.8,
            cell_size: CELL_M,
        };
        let ids: Vec<String> = (0..6).map(|t| format!("t{t}")).collect();
        let sport_tracks: Vec<(&str, TrackView)> = self
            .tracks
            .iter()
            .zip(&ids)
            .map(|(line, id)| (id.as_str(), line.as_slice().into()))
            .collect();
        let portions = self.portions(long_riders);
        let node = EmittedNode {
            line_m: drawn_m,
            portions: &portions,
            cells: &cells,
            tracks: &accepted_tracks[0],
            opportunity: 0,
        };
        undrawn_long_pass(
            &node,
            &accepted,
            &grid,
            &sport_tracks,
            &SectionConfig::default(),
            &self.epochs,
            168 * 3600,
        )
    }
}

#[test]
fn a_pass_two_riders_ran_whole_beyond_the_drawn_line_is_named() {
    let ground = Ground::new();
    let found = ground.verdict(2, 200.0, 20).expect("the pass is named");
    assert_eq!((found.pass.0, found.pass.1, found.pass.2), (0, 0, 83));
    assert_eq!((found.kept, found.floor), (2, 2));
    assert!(
        found.at.longitude > east_line(30)[30].longitude,
        "the record sits on the undrawn ground"
    );
}

#[test]
fn one_rider_alone_does_not_make_a_section_to_name() {
    assert!(Ground::new().verdict(1, 200.0, 20).is_none());
}

#[test]
fn a_line_drawn_over_the_whole_pass_leaves_nothing_to_name() {
    assert!(Ground::new().verdict(2, 820.0, 82).is_none());
}

#[test]
fn ground_another_line_represents_is_not_named() {
    assert!(Ground::new().verdict(2, 200.0, 82).is_none());
}

#[test]
fn a_pass_longer_by_less_than_a_section_is_not_named() {
    assert!(Ground::new().verdict(2, 700.0, 70).is_none());
}
