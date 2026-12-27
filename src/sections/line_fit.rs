//! How closely a drawn line lies on the rides its section lists.
//!
//! A member covers a line when its own track runs within [`FIT_TOL_M`] of
//! at least [`FIT_SHARE`] of the line's stations, which is the 95th
//! percentile offset judged at metre resolution. The membership tolerance is
//! far wider, so a line can list every ride on its ground and still sit off
//! most of them; this is the check that sees it.

use std::collections::HashMap;

use crate::{GpsPoint, TrackView};

/// Derived: a quarter of [`FIT_TOL_M`], so a stretch off the track cannot
/// hide between two stations.
const FIT_STATION_M: f64 = 5.0;

/// Derived: the offset a rider reads as on the line on a map at street
/// zoom, two lane widths of a road plus consumer GPS error, and well under
/// the 50 m ground tolerance that admits a member.
pub(crate) const FIT_TOL_M: f64 = 20.0;

/// Derived: the 95th percentile, so a member covers the line when its
/// offset is within [`FIT_TOL_M`] at all but one station in twenty.
const FIT_SHARE: f64 = 0.95;

/// Derived: a jump between fixes longer than two [`FIT_TOL_M`] cells and
/// more is a recording gap, not ground the rider was seen on, so only its
/// two fixes count.
const FIT_GAP_M: f64 = 100.0;

/// A stretch of track between two fixes, in the local plane.
type Segment = ((f64, f64), (f64, f64));

/// Which members lie within [`FIT_TOL_M`] of each station of one line.
pub(crate) struct StationHits {
    /// Distance along the line of each point.
    cum: Vec<f64>,
    /// Distance along the line of each station.
    at: Vec<f64>,
    /// Per member, whether its track lies within the tolerance of each station.
    hits: Vec<Vec<bool>>,
}

/// A local plane in metres around one latitude.
struct Plane {
    lat0: f64,
    lng0: f64,
    m_lng: f64,
}

impl Plane {
    fn new(p: GpsPoint) -> Self {
        Self {
            lat0: p.latitude,
            lng0: p.longitude,
            m_lng: 111_320.0 * p.latitude.to_radians().cos(),
        }
    }

    fn xy(&self, p: GpsPoint) -> (f64, f64) {
        (
            (p.longitude - self.lng0) * self.m_lng,
            (p.latitude - self.lat0) * 111_132.0,
        )
    }
}

fn seg_dist2(p: (f64, f64), a: (f64, f64), b: (f64, f64)) -> f64 {
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let len2 = dx * dx + dy * dy;
    let t = if len2 > 0.0 {
        (((p.0 - a.0) * dx + (p.1 - a.1) * dy) / len2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let (ex, ey) = (a.0 + t * dx - p.0, a.1 + t * dy - p.1);
    ex * ex + ey * ey
}

fn cell(p: (f64, f64)) -> (i64, i64) {
    (
        (p.0 / FIT_TOL_M).floor() as i64,
        (p.1 / FIT_TOL_M).floor() as i64,
    )
}

impl StationHits {
    pub(crate) fn new(line: TrackView, members: &[TrackView]) -> Self {
        let mut cum = Vec::with_capacity(line.len());
        let mut acc = 0.0;
        if !line.is_empty() {
            cum.push(0.0);
        }
        for w in line.pairs() {
            acc += crate::geo_utils::haversine_distance(&w[0], &w[1]);
            cum.push(acc);
        }
        if line.is_empty() {
            return Self {
                cum,
                at: Vec::new(),
                hits: vec![Vec::new(); members.len()],
            };
        }
        let plane = Plane::new(line.at(0));
        let pts: Vec<(f64, f64)> = line.iter().map(|p| plane.xy(p)).collect();
        let count = ((acc / FIT_STATION_M).floor() as usize + 1).max(2);
        let at: Vec<f64> = (0..count)
            .map(|k| acc * k as f64 / (count - 1) as f64)
            .collect();
        let mut seg = 0usize;
        let stations: Vec<(f64, f64)> = at
            .iter()
            .map(|&d| {
                while seg + 2 < cum.len() && cum[seg + 1] < d {
                    seg += 1;
                }
                if pts.len() < 2 {
                    return pts[0];
                }
                let span = cum[seg + 1] - cum[seg];
                let t = if span > 0.0 {
                    ((d - cum[seg]) / span).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                let (a, b) = (pts[seg], pts[seg + 1]);
                (a.0 + t * (b.0 - a.0), a.1 + t * (b.1 - a.1))
            })
            .collect();
        let (mut lo, mut hi) = ((f64::MAX, f64::MAX), (f64::MIN, f64::MIN));
        for &(x, y) in &stations {
            lo = (lo.0.min(x), lo.1.min(y));
            hi = (hi.0.max(x), hi.1.max(y));
        }
        let (lo, hi) = (
            (lo.0 - FIT_TOL_M, lo.1 - FIT_TOL_M),
            (hi.0 + FIT_TOL_M, hi.1 + FIT_TOL_M),
        );
        let tol2 = FIT_TOL_M * FIT_TOL_M;
        let hits = members
            .iter()
            .map(|track| {
                let mut grid: HashMap<(i64, i64), Vec<Segment>> = HashMap::new();
                let mut file = |a: (f64, f64), b: (f64, f64)| {
                    if a.0.max(b.0) < lo.0
                        || a.0.min(b.0) > hi.0
                        || a.1.max(b.1) < lo.1
                        || a.1.min(b.1) > hi.1
                    {
                        return;
                    }
                    let (c0, c1) = (
                        cell((a.0.min(b.0), a.1.min(b.1))),
                        cell((a.0.max(b.0), a.1.max(b.1))),
                    );
                    for cx in c0.0..=c1.0 {
                        for cy in c0.1..=c1.1 {
                            grid.entry((cx, cy)).or_default().push((a, b));
                        }
                    }
                };
                let txy: Vec<(f64, f64)> = track.iter().map(|p| plane.xy(p)).collect();
                if txy.len() == 1 {
                    file(txy[0], txy[0]);
                }
                for w in txy.windows(2) {
                    let (dx, dy) = (w[1].0 - w[0].0, w[1].1 - w[0].1);
                    if (dx * dx + dy * dy).sqrt() > FIT_GAP_M {
                        file(w[0], w[0]);
                        file(w[1], w[1]);
                    } else {
                        file(w[0], w[1]);
                    }
                }
                stations
                    .iter()
                    .map(|&s| {
                        let c = cell(s);
                        (-1..=1).any(|dx| {
                            (-1..=1).any(|dy| {
                                grid.get(&(c.0 + dx, c.1 + dy)).is_some_and(|v| {
                                    v.iter().any(|&(a, b)| seg_dist2(s, a, b) <= tol2)
                                })
                            })
                        })
                    })
                    .collect()
            })
            .collect();
        Self { cum, at, hits }
    }

    /// Members whose track lies within the tolerance of [`FIT_SHARE`] of the
    /// stations in `lo..hi`.
    pub(crate) fn covering(&self, lo: usize, hi: usize) -> usize {
        if hi <= lo {
            return 0;
        }
        let need = FIT_SHARE * (hi - lo) as f64;
        self.hits
            .iter()
            .filter(|h| h[lo..hi].iter().filter(|&&x| x).count() as f64 >= need)
            .count()
    }

    pub(crate) fn stations(&self) -> usize {
        self.at.len()
    }

    /// The stations from the first to the last that at least half the
    /// members reach, as a range. Empty when no station is reached by half.
    fn majority_reach(&self) -> (usize, usize) {
        let n = self.hits.len();
        let reached = |k: usize| 2 * self.hits.iter().filter(|h| h[k]).count() >= n;
        let Some(lo) = (0..self.at.len()).find(|&k| reached(k)) else {
            return (0, 0);
        };
        let hi = (0..self.at.len()).rev().find(|&k| reached(k)).unwrap_or(lo) + 1;
        (lo, hi)
    }

    /// The line's points that span stations `lo..hi`, as a range of point
    /// indices: the line stays a sub-range of the real trace.
    fn point_range(&self, lo: usize, hi: usize) -> (usize, usize) {
        let (from, to) = (self.at[lo], self.at[hi - 1]);
        let s = self.cum.partition_point(|&c| c <= from).saturating_sub(1);
        let e = (self.cum.partition_point(|&c| c < to) + 1).min(self.cum.len());
        (s, e.max(s + 1))
    }

    /// The length of the line over points `s..e`.
    fn length(&self, s: usize, e: usize) -> f64 {
        self.cum[e - 1] - self.cum[s]
    }
}

/// Whether `a` and `b` are one stretch of ground: each lies within
/// [`FIT_TOL_M`] of the other over at least half its stations. A pass on a
/// path of its own beside the drawn one fails this, so a refit moves a line
/// on its ground and never onto a neighbouring path.
fn same_ground(a: TrackView, b: TrackView) -> bool {
    let half = |x: TrackView, y: TrackView| {
        let h = StationHits::new(x, &[y]);
        let n = h.stations();
        2 * h.hits[0].iter().filter(|&&v| v).count() >= n
    };
    half(a, b) && half(b, a)
}

/// How many of `members` cover `line`.
pub(crate) fn covered(line: TrackView, members: &[TrackView]) -> usize {
    if members.is_empty() || line.len() < 2 {
        return members.len();
    }
    let hits = StationHits::new(line, members);
    hits.covering(0, hits.stations())
}

/// Whether at least half of `members` cover `line`.
pub(crate) fn fits(line: TrackView, members: &[TrackView]) -> bool {
    2 * covered(line, members) >= members.len()
}

/// The line to draw in place of `lines[0]` when fewer than half of
/// `members` cover it, as `(k, start, end)`: the points `start..end` of
/// `lines[k]`. Each line is cut to the stretch at least half the members
/// reach, kept whole when that stretch is under `min_len`, and the line
/// covered by the most members wins, the earlier on a tie. A line on other
/// ground than `lines[0]` is never offered. `None` keeps
/// `lines[0]` as it is: it already fits, or nothing fits better.
pub(crate) fn refit(
    lines: &[TrackView],
    members: &[TrackView],
    min_len: f64,
) -> Option<(usize, usize, usize)> {
    let first = lines.first()?;
    if members.is_empty() || first.len() < 2 {
        return None;
    }
    let drawn = StationHits::new(*first, members);
    let fit = drawn.covering(0, drawn.stations());
    if 2 * fit >= members.len() {
        return None;
    }
    let mut best: Option<(usize, usize, usize, usize)> = None;
    for (k, line) in lines.iter().enumerate() {
        if line.len() < 2 {
            continue;
        }
        let built;
        let hits = if k == 0 {
            &drawn
        } else {
            built = StationHits::new(*line, members);
            &built
        };
        let (lo, hi) = hits.majority_reach();
        let (lo, hi, s, e) = match (hi > lo).then(|| hits.point_range(lo, hi)) {
            Some((s, e)) if e - s >= 2 && hits.length(s, e) >= min_len => (lo, hi, s, e),
            _ => (0, hits.stations(), 0, line.len()),
        };
        if k > 0 && !same_ground(line.slice(s..e), *first) {
            continue;
        }
        let score = hits.covering(lo, hi);
        if best.is_none_or(|b| score > b.0) {
            best = Some((score, k, s, e));
        }
    }
    let (score, k, s, e) = best?;
    (score > fit).then_some((k, s, e))
}

#[cfg(test)]
mod tests {
    use super::*;

    const M_LAT: f64 = 111_132.0;

    fn at(x: f64, y: f64) -> GpsPoint {
        GpsPoint::new(
            46.0 + y / M_LAT,
            7.0 + x / (111_320.0 * 46f64.to_radians().cos()),
        )
    }

    /// A ride along y = 0 from `x0` to `x1`, its stretch `off` lifted to
    /// `dy`, sampled every 5 m.
    fn ride(x0: f64, x1: f64, off: (f64, f64), dy: f64) -> Vec<GpsPoint> {
        let n = ((x1 - x0) / 5.0) as usize;
        (0..=n)
            .map(|i| {
                let x = x0 + 5.0 * i as f64;
                at(x, if x >= off.0 && x <= off.1 { dy } else { 0.0 })
            })
            .collect()
    }

    #[test]
    fn a_line_beside_most_members_hands_over_to_one_they_ride() {
        let mut tracks: Vec<Vec<GpsPoint>> = (0..16)
            .map(|_| ride(0.0, 1200.0, (0.0, 0.0), 0.0))
            .collect();
        tracks.extend((0..5).map(|_| ride(0.0, 1200.0, (400.0, 800.0), 25.0)));
        let members: Vec<TrackView> = tracks.iter().map(TrackView::from).collect();
        let lines = [members[16], members[3]];
        let (k, s, e) = refit(&lines, &members, 200.0).expect("a line beside 16 of 21 is redrawn");
        assert_eq!(k, 1);
        let fit = StationHits::new(lines[k].slice(s..e), &members);
        assert!(fit.covering(0, fit.stations()) >= 16);
    }

    #[test]
    fn a_line_most_members_ride_is_kept() {
        let tracks: Vec<Vec<GpsPoint>> =
            (0..6).map(|_| ride(0.0, 800.0, (0.0, 0.0), 0.0)).collect();
        let members: Vec<TrackView> = tracks.iter().map(TrackView::from).collect();
        assert_eq!(refit(&[members[0], members[1]], &members, 200.0), None);
    }

    #[test]
    fn an_end_the_members_do_not_reach_is_cut() {
        let long = ride(0.0, 1000.0, (0.0, 0.0), 0.0);
        let mut tracks: Vec<Vec<GpsPoint>> = (0..8)
            .map(|_| ride(150.0, 1000.0, (0.0, 0.0), 0.0))
            .collect();
        tracks.push(long.clone());
        let members: Vec<TrackView> = tracks.iter().map(TrackView::from).collect();
        let (k, s, e) =
            refit(&[TrackView::from(&long)], &members, 200.0).expect("the overshoot is cut");
        assert_eq!(k, 0);
        assert_eq!(e, long.len());
        let start_x = (long[s].longitude - 7.0) * 111_320.0 * 46f64.to_radians().cos();
        assert!(
            (start_x - 130.0).abs() <= 10.0,
            "the cut starts where the riders join, got {start_x:.0} m"
        );
    }
}
