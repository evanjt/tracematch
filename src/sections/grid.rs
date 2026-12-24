//! Cell grid the unified detector rasterises tracks onto.

use crate::geo_utils::haversine_distance;
use crate::{GpsPoint, TrackView};
use std::collections::HashSet;

/// Cell grid converting lat/lng ↔ integer cell indices.
///
/// Latitude → meters is roughly constant at 111 km/°. Longitude →
/// meters depends on `cos(lat)`, so we cache that factor for a
/// reference latitude (the corpus centroid). The resulting cells are
/// approximately `cell_size_m` square in physical space.
#[derive(Clone, Copy)]
pub(super) struct CellGrid {
    pub(super) cell_size_m: f64,
    pub(super) lat_to_m: f64,
    pub(super) lng_to_m: f64,
}

impl CellGrid {
    pub fn new(cell_size_m: f64, ref_lat_deg: f64) -> Self {
        Self {
            cell_size_m,
            lat_to_m: 111_000.0,
            lng_to_m: 111_000.0 * ref_lat_deg.to_radians().cos(),
        }
    }

    pub fn cell_of(&self, lat: f64, lng: f64) -> (i32, i32) {
        let lat_idx = (lat * self.lat_to_m / self.cell_size_m).floor() as i32;
        let lng_idx = (lng * self.lng_to_m / self.cell_size_m).floor() as i32;
        (lat_idx, lng_idx)
    }

    /// Centre of a cell, as (lat, lng). Inverse of [`Self::cell_of`].
    pub fn centre_of(&self, cell: (i32, i32)) -> (f64, f64) {
        (
            (cell.0 as f64 + 0.5) * self.cell_size_m / self.lat_to_m,
            (cell.1 as f64 + 0.5) * self.cell_size_m / self.lng_to_m,
        )
    }
}

/// Whether the straight line between consecutive fixes `a` and `b` may
/// stand in for the unrecorded ground between them, as it does across a
/// tunnel. Not across a longitude step over 180 degrees: the track
/// crossed the antimeridian, a few metres in fact and the whole globe in
/// cell space. Not across a step longer than `max_m` in cells either,
/// which is a lost or bogus fix rather than ground covered. The cap is
/// read in the grid's own cells because that is the length the line
/// would cost.
pub(super) fn bridges(grid: &CellGrid, a: &GpsPoint, b: &GpsPoint, max_m: f64) -> bool {
    if (b.longitude - a.longitude).abs() > 180.0 {
        return false;
    }
    let ca = grid.cell_of(a.latitude, a.longitude);
    let cb = grid.cell_of(b.latitude, b.longitude);
    let steps = (i64::from(cb.0) - i64::from(ca.0))
        .abs()
        .max((i64::from(cb.1) - i64::from(ca.1)).abs());
    steps as f64 * grid.cell_size_m <= max_m
}

/// Standard 2D Bresenham, 8-connected: a step can move x and y together, so
/// the line takes diagonal steps. Every cell from start to end inclusive.
pub(super) fn bresenham_cells(start: (i32, i32), end: (i32, i32)) -> Vec<(i32, i32)> {
    let (dx, dy) = ((end.0 - start.0).abs(), (end.1 - start.1).abs());
    let mut cells = Vec::with_capacity((dx.max(dy) + 1) as usize);
    cells.extend(bresenham_iter(start, end));
    cells
}

/// The cells of [`bresenham_cells`], in the same order, without
/// allocating: the grid fold walks one line per GPS step.
pub(super) fn bresenham_iter(
    start: (i32, i32),
    end: (i32, i32),
) -> impl Iterator<Item = (i32, i32)> {
    let (x0, y0) = start;
    let (x1, y1) = end;
    let dx = (x1 - x0).abs();
    let dy = (y1 - y0).abs();
    let sx = if x0 < x1 { 1 } else { -1 };
    let sy = if y0 < y1 { 1 } else { -1 };
    let mut err = dx - dy;
    let (mut x, mut y) = (x0, y0);
    let mut done = false;
    std::iter::from_fn(move || {
        if done {
            return None;
        }
        let cell = (x, y);
        if x == x1 && y == y1 {
            done = true;
        } else {
            let e2 = 2 * err;
            if e2 > -dy {
                err -= dy;
                x += sx;
            }
            if e2 < dx {
                err += dx;
                y += sy;
            }
        }
        Some(cell)
    })
}

/// Every contiguous run of `pts` whose cells fall in `cell_set`, as
/// `(start_idx, end_idx_exclusive, distance_m)`. Each return to the cell
/// set is its own run, and a run that never moves is dropped.
///
/// The distance is a lower bound, not the run's length: once it is
/// positive only its positivity decides a run, so steps that cannot
/// change that are not measured. No caller reads the value.
pub(super) fn runs_in_cells<S: std::hash::BuildHasher>(
    pts: TrackView,
    cell_set: &HashSet<(i32, i32), S>,
    grid: &CellGrid,
) -> Vec<(usize, usize, f64)> {
    let mut runs = Vec::new();
    let mut current_start: Option<usize> = None;
    let mut current_dist = 0.0f64;
    // Consecutive fixes nearly always share a cell, so the set is probed
    // only when the cell changes.
    let mut last: Option<((i32, i32), bool)> = None;

    for (i, p) in pts.iter().enumerate() {
        let c = grid.cell_of(p.latitude, p.longitude);
        let inside = match last {
            Some((lc, li)) if lc == c => li,
            _ => {
                let li = cell_set.contains(&c);
                last = Some((c, li));
                li
            }
        };
        if inside {
            if current_start.is_none() {
                current_start = Some(i);
                current_dist = 0.0;
            } else if i > 0 && (current_dist == 0.0 || !step_is_finite(&pts.at(i - 1), &p)) {
                current_dist += haversine_distance(&pts.at(i - 1), &p);
            }
        } else if let Some(s) = current_start {
            if current_dist > 0.0 {
                runs.push((s, i, current_dist));
            }
            current_start = None;
            current_dist = 0.0;
        }
    }
    if let Some(s) = current_start
        && current_dist > 0.0
    {
        runs.push((s, pts.len(), current_dist));
    }
    runs
}

/// Whether the haversine between `a` and `b` is certainly finite and not
/// negative. With both latitudes in range the cosines are not negative,
/// and steps under 60 degrees keep the haversine term at or under 0.5, so
/// its root stays inside `asin`'s domain. Adding such a step to a positive
/// sum keeps it positive, and to a NaN sum keeps it NaN, so skipping it
/// cannot move a run boundary. Any other step is measured as before.
fn step_is_finite(a: &GpsPoint, b: &GpsPoint) -> bool {
    a.latitude.abs() <= 90.0
        && b.latitude.abs() <= 90.0
        && (b.latitude - a.latitude).abs() < 60.0
        && (b.longitude - a.longitude).abs() < 60.0
}
