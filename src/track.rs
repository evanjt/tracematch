//! A track held as columns: its coordinates as 16-byte pairs, its elevation
//! beside them and absent when no point carries one.
//!
//! The detector holds every track of its pool resident at once, so the bytes
//! a point costs there are the floor under the whole run. A [`GpsPoint`] is
//! 32 bytes, 16 of them the elevation's tag and padding. Read through a
//! [`TrackView`], a point comes back as the same bits it was built from.

use crate::GpsPoint;
use std::ops::{Bound, RangeBounds};

/// A coordinate pair with no elevation, 16 bytes.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LatLng {
    pub latitude: f64,
    pub longitude: f64,
}

/// One track's points as columns.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct TrackColumns {
    coords: Box<[LatLng]>,
    /// One value a point, `None` when no point carries an elevation. A point
    /// with none holds `0.0` here and is marked in `missing`.
    elevation: Option<Box<[f64]>>,
    /// A bit a point, set where the point carries no elevation. Empty when
    /// every point carries one, or none does.
    missing: Box<[u64]>,
}

impl TrackColumns {
    /// Columns of `points`, in order.
    pub fn from_points(points: &[GpsPoint]) -> Self {
        let coords: Box<[LatLng]> = points
            .iter()
            .map(|p| LatLng {
                latitude: p.latitude,
                longitude: p.longitude,
            })
            .collect();
        let carrying = points.iter().filter(|p| p.elevation.is_some()).count();
        if carrying == 0 {
            return Self {
                coords,
                elevation: None,
                missing: Box::default(),
            };
        }
        let elevation: Box<[f64]> = points.iter().map(|p| p.elevation.unwrap_or(0.0)).collect();
        let missing: Box<[u64]> = if carrying == points.len() {
            Box::default()
        } else {
            let mut bits = vec![0u64; points.len().div_ceil(64)];
            for (i, p) in points.iter().enumerate() {
                if p.elevation.is_none() {
                    bits[i / 64] |= 1 << (i % 64);
                }
            }
            bits.into_boxed_slice()
        };
        Self {
            coords,
            elevation: Some(elevation),
            missing,
        }
    }

    pub fn len(&self) -> usize {
        self.coords.len()
    }

    pub fn is_empty(&self) -> bool {
        self.coords.is_empty()
    }

    /// The borrowed view the detector reads.
    pub fn view(&self) -> TrackView<'_> {
        TrackView(Repr::Columns {
            coords: &self.coords,
            elevation: self.elevation.as_deref(),
            missing: &self.missing,
            start: 0,
        })
    }

    /// Every point, built whole.
    pub fn to_points(&self) -> Vec<GpsPoint> {
        self.view().to_vec()
    }
}

impl From<&[GpsPoint]> for TrackColumns {
    fn from(points: &[GpsPoint]) -> Self {
        Self::from_points(points)
    }
}

impl From<Vec<GpsPoint>> for TrackColumns {
    fn from(points: Vec<GpsPoint>) -> Self {
        Self::from_points(&points)
    }
}

#[derive(Debug, Clone, Copy)]
enum Repr<'a> {
    Points(&'a [GpsPoint]),
    Columns {
        coords: &'a [LatLng],
        elevation: Option<&'a [f64]>,
        missing: &'a [u64],
        /// The bit in `missing` of this view's first point.
        start: usize,
    },
}

/// A borrowed run of points, over columns or over whole points. Copy, and
/// cheap to slice.
#[derive(Debug, Clone, Copy)]
pub struct TrackView<'a>(Repr<'a>);

impl<'a> TrackView<'a> {
    pub fn len(&self) -> usize {
        match self.0 {
            Repr::Points(p) => p.len(),
            Repr::Columns { coords, .. } => coords.len(),
        }
    }

    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// Point `i`. Panics past the end, as indexing a slice does.
    #[inline]
    pub fn at(&self, i: usize) -> GpsPoint {
        match self.0 {
            Repr::Points(p) => p[i],
            Repr::Columns {
                coords,
                elevation,
                missing,
                start,
            } => {
                let c = coords[i];
                let elevation = elevation.and_then(|e| {
                    let bit = start + i;
                    let absent = !missing.is_empty() && missing[bit / 64] & (1 << (bit % 64)) != 0;
                    (!absent).then_some(e[i])
                });
                GpsPoint {
                    latitude: c.latitude,
                    longitude: c.longitude,
                    elevation,
                }
            }
        }
    }

    pub fn get(&self, i: usize) -> Option<GpsPoint> {
        (i < self.len()).then(|| self.at(i))
    }

    pub fn first(&self) -> Option<GpsPoint> {
        self.get(0)
    }

    pub fn last(&self) -> Option<GpsPoint> {
        self.len().checked_sub(1).map(|i| self.at(i))
    }

    pub fn iter(&self) -> TrackIter<'a> {
        TrackIter {
            view: *self,
            front: 0,
            back: self.len(),
        }
    }

    /// Consecutive pairs of points, as `windows(2)` gives over a slice.
    pub fn pairs(&self) -> impl Iterator<Item = [GpsPoint; 2]> + 'a {
        let view = *self;
        (1..view.len()).map(move |i| [view.at(i - 1), view.at(i)])
    }

    /// The points in `range`. Panics on a range past the end, as slicing does.
    pub fn slice(&self, range: impl RangeBounds<usize>) -> TrackView<'a> {
        let lo = match range.start_bound() {
            Bound::Included(&s) => s,
            Bound::Excluded(&s) => s + 1,
            Bound::Unbounded => 0,
        };
        let hi = match range.end_bound() {
            Bound::Included(&e) => e + 1,
            Bound::Excluded(&e) => e,
            Bound::Unbounded => self.len(),
        };
        TrackView(match self.0 {
            Repr::Points(p) => Repr::Points(&p[lo..hi]),
            Repr::Columns {
                coords,
                elevation,
                missing,
                start,
            } => Repr::Columns {
                coords: &coords[lo..hi],
                elevation: elevation.map(|e| &e[lo..hi]),
                missing,
                start: start + lo,
            },
        })
    }

    /// Every point, built whole.
    pub fn to_vec(&self) -> Vec<GpsPoint> {
        match self.0 {
            Repr::Points(p) => p.to_vec(),
            Repr::Columns { .. } => self.iter().collect(),
        }
    }

    /// Whether `self` and `other` are the same run of the same storage.
    pub fn same_as(&self, other: &TrackView<'_>) -> bool {
        match (self.0, other.0) {
            (Repr::Points(a), Repr::Points(b)) => std::ptr::eq(a, b),
            (Repr::Columns { coords: a, .. }, Repr::Columns { coords: b, .. }) => {
                std::ptr::eq(a, b)
            }
            _ => false,
        }
    }
}

impl<'a> From<&'a [GpsPoint]> for TrackView<'a> {
    fn from(points: &'a [GpsPoint]) -> Self {
        TrackView(Repr::Points(points))
    }
}

impl<'a> From<&'a Vec<GpsPoint>> for TrackView<'a> {
    fn from(points: &'a Vec<GpsPoint>) -> Self {
        TrackView(Repr::Points(points))
    }
}

impl<'a, const N: usize> From<&'a [GpsPoint; N]> for TrackView<'a> {
    fn from(points: &'a [GpsPoint; N]) -> Self {
        TrackView(Repr::Points(points))
    }
}

impl<'x, 'a: 'x> From<&'x TrackView<'a>> for TrackView<'x> {
    fn from(view: &'x TrackView<'a>) -> Self {
        *view
    }
}

impl<'a> From<&'a TrackColumns> for TrackView<'a> {
    fn from(track: &'a TrackColumns) -> Self {
        track.view()
    }
}

impl<'a> IntoIterator for TrackView<'a> {
    type Item = GpsPoint;
    type IntoIter = TrackIter<'a>;
    fn into_iter(self) -> TrackIter<'a> {
        self.iter()
    }
}

/// Anything that reads as a run of points: whole points or a view.
pub trait AsTrackView {
    fn as_view(&self) -> TrackView<'_>;
}

impl AsTrackView for [GpsPoint] {
    fn as_view(&self) -> TrackView<'_> {
        self.into()
    }
}

impl AsTrackView for Vec<GpsPoint> {
    fn as_view(&self) -> TrackView<'_> {
        self.into()
    }
}

impl AsTrackView for TrackView<'_> {
    fn as_view(&self) -> TrackView<'_> {
        *self
    }
}

impl<T: AsTrackView + ?Sized> AsTrackView for &T {
    fn as_view(&self) -> TrackView<'_> {
        (**self).as_view()
    }
}

/// The points of a [`TrackView`], by value.
#[derive(Debug, Clone)]
pub struct TrackIter<'a> {
    view: TrackView<'a>,
    front: usize,
    back: usize,
}

impl Iterator for TrackIter<'_> {
    type Item = GpsPoint;

    #[inline]
    fn next(&mut self) -> Option<GpsPoint> {
        (self.front < self.back).then(|| {
            self.front += 1;
            self.view.at(self.front - 1)
        })
    }

    fn size_hint(&self) -> (usize, Option<usize>) {
        let n = self.back - self.front;
        (n, Some(n))
    }

    fn nth(&mut self, n: usize) -> Option<GpsPoint> {
        self.front = self.front.saturating_add(n).min(self.back);
        self.next()
    }
}

impl DoubleEndedIterator for TrackIter<'_> {
    fn next_back(&mut self) -> Option<GpsPoint> {
        (self.front < self.back).then(|| {
            self.back -= 1;
            self.view.at(self.back)
        })
    }
}

impl ExactSizeIterator for TrackIter<'_> {}

/// The detector's pool: every track by activity id, held as whole points or
/// as columns.
#[derive(Debug, Clone, Copy)]
pub enum PoolView<'a> {
    Points(&'a [(String, Vec<GpsPoint>)]),
    Columns(&'a [(String, TrackColumns)]),
}

impl<'a> PoolView<'a> {
    pub fn len(&self) -> usize {
        match self {
            PoolView::Points(p) => p.len(),
            PoolView::Columns(p) => p.len(),
        }
    }

    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// The id and points of track `i`.
    pub fn at(&self, i: usize) -> (&'a str, TrackView<'a>) {
        match *self {
            PoolView::Points(p) => (p[i].0.as_str(), (&p[i].1).into()),
            PoolView::Columns(p) => (p[i].0.as_str(), p[i].1.view()),
        }
    }

    pub fn iter(&self) -> impl ExactSizeIterator<Item = (&'a str, TrackView<'a>)> + 'a {
        let pool = *self;
        (0..pool.len()).map(move |i| pool.at(i))
    }
}

impl<'a> From<&'a [(String, Vec<GpsPoint>)]> for PoolView<'a> {
    fn from(pool: &'a [(String, Vec<GpsPoint>)]) -> Self {
        PoolView::Points(pool)
    }
}

impl<'a> From<&'a Vec<(String, Vec<GpsPoint>)>> for PoolView<'a> {
    fn from(pool: &'a Vec<(String, Vec<GpsPoint>)>) -> Self {
        PoolView::Points(pool)
    }
}

impl<'a, const N: usize> From<&'a [(String, Vec<GpsPoint>); N]> for PoolView<'a> {
    fn from(pool: &'a [(String, Vec<GpsPoint>); N]) -> Self {
        PoolView::Points(pool)
    }
}

impl<'a> From<&'a [(String, TrackColumns)]> for PoolView<'a> {
    fn from(pool: &'a [(String, TrackColumns)]) -> Self {
        PoolView::Columns(pool)
    }
}

impl<'a> From<&'a Vec<(String, TrackColumns)>> for PoolView<'a> {
    fn from(pool: &'a Vec<(String, TrackColumns)>) -> Self {
        PoolView::Columns(pool)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn bits(p: GpsPoint) -> (u64, u64, Option<u64>) {
        (
            p.latitude.to_bits(),
            p.longitude.to_bits(),
            p.elevation.map(f64::to_bits),
        )
    }

    #[test]
    fn a_point_reads_back_as_the_bits_it_was_built_from() {
        let points = vec![
            GpsPoint::with_elevation(46.1, 7.2, 1200.5),
            GpsPoint::new(46.2, 7.3),
            GpsPoint::with_elevation(-0.0, f64::MIN_POSITIVE, f64::NAN),
            GpsPoint::with_elevation(46.4, 7.5, -3.0),
        ];
        let columns = TrackColumns::from_points(&points);
        let read: Vec<_> = columns.view().iter().map(bits).collect();
        let held: Vec<_> = points.iter().copied().map(bits).collect();
        assert_eq!(read, held);
    }

    #[test]
    fn a_missing_elevation_stays_missing_beside_ones_that_are_not() {
        let points: Vec<GpsPoint> = (0..130)
            .map(|i| {
                if i % 7 == 0 {
                    GpsPoint::new(i as f64, 0.0)
                } else {
                    GpsPoint::with_elevation(i as f64, 0.0, i as f64 * 2.0)
                }
            })
            .collect();
        let columns = TrackColumns::from_points(&points);
        let tail = columns.view().slice(65..);
        for (i, p) in tail.iter().enumerate() {
            assert_eq!(p, points[65 + i], "point {}", 65 + i);
        }
        assert_eq!(tail.slice(..5).to_vec(), points[65..70].to_vec());
        assert_eq!(columns.view().iter().next_back(), points.last().copied());
    }

    #[test]
    fn a_track_with_no_elevation_holds_no_column_for_one() {
        let columns = TrackColumns::from_points(&[GpsPoint::new(1.0, 2.0); 10]);
        assert!(columns.elevation.is_none());
        assert!(columns.missing.is_empty());
        assert_eq!(columns.view().at(9), GpsPoint::new(1.0, 2.0));
    }
}
