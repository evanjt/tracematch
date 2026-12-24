//! The runtime a detection runs under, as a value, and the one entry that
//! runs either.
//!
//! The full runtime is the detector over every activity it is handed, at full
//! resolution. The light runtime is the same stages over a smaller input: the
//! activities whose bounds lie within its reach of the new track's, thinned
//! by arc length only when a step is set, refused before detecting when the
//! pool passes its cap. Both end in [`detect_batch`] with
//! [`Tunables::DEFAULT`], so there is one detector and no stage is copied. A
//! thinned line is good for finding where sections lie; a lap or a time is
//! cut over the full-resolution track.

use super::fold::bounds_within;
use super::*;
use crate::sections::identity::{resample_by_arc_timed, resampled_len};

/// How far the light pool reaches around the new track's bounds. A pool of the
/// activities whose bounds lie within it, projected at the cluster's latitude,
/// gave the fold's answer about every new activity replayed on two real-GPS
/// corpora, where a pool of the activities passing within the proximity
/// threshold did not.
pub const LIGHT_POOL_REACH_M: f64 = 5_000.0;

/// Peak heap the batch takes per pool point at full resolution, on one thread:
/// the larger of the figures read on two real-GPS corpora (70 and 110 bytes).
/// The peak also grows with the thread count, so a budget read this way holds
/// for a run on one thread.
pub const POOL_POINT_BYTES: usize = 110;

/// Which runtime a detection runs under.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum DetectRuntime {
    /// Every candidate, at full resolution, with no cap.
    Full,
    /// Only the candidates near the new track, thinned if a step is set,
    /// within a cap.
    Light(LightRuntime),
}

/// The light runtime's pool rule, thinning and cap.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LightRuntime {
    /// A candidate is kept when its bounds lie within this many metres of the
    /// new track's bounds.
    pub reach_m: f64,
    /// The latitude the pool projects at, the cluster's when the pool is
    /// narrower than its cluster; `None` projects at the pool's own mean.
    pub projection_lat: Option<f64>,
    /// Each pool track is resampled at this arc-length step before it is
    /// held; `None` keeps every point.
    pub thin_step_m: Option<f64>,
    /// The most pool points, after thinning, the run holds. A pool past it is
    /// refused before it is detected.
    pub cap_points: usize,
}

impl LightRuntime {
    /// The light pool rule at [`LIGHT_POOL_REACH_M`], no thinning, no
    /// projection latitude, and `cap_points`.
    pub fn new(cap_points: usize) -> Self {
        Self {
            reach_m: LIGHT_POOL_REACH_M,
            projection_lat: None,
            thin_step_m: None,
            cap_points,
        }
    }

    /// The cap a memory budget allows at [`POOL_POINT_BYTES`] a point.
    pub fn with_budget_bytes(budget: usize) -> Self {
        Self::new(budget / POOL_POINT_BYTES)
    }

    /// Projects the pool at `lat`, which [`DetectInput::with_projection_lat`]
    /// snaps to the lattice.
    pub fn with_projection_lat(mut self, lat: f64) -> Self {
        self.projection_lat = Some(lat);
        self
    }

    /// Thins every pool track to points `step_m` apart along its arc.
    pub fn with_thin_step(mut self, step_m: f64) -> Self {
        self.thin_step_m = Some(step_m);
        self
    }

    /// Keeps candidates within `reach_m` of the new track's bounds.
    pub fn with_reach(mut self, reach_m: f64) -> Self {
        self.reach_m = reach_m;
        self
    }
}

/// One activity handed to [`detect_over_pool`], with the side tables a detect
/// input carries for it.
#[derive(Debug, Clone, PartialEq)]
pub struct PoolTrack {
    pub id: String,
    pub sport: String,
    pub points: Vec<GpsPoint>,
    /// Per-point time offsets parallel to `points`, empty when the activity
    /// has no time stream.
    pub seconds: Vec<u32>,
    /// Start time, which groups activities into occasions; `None` makes the
    /// activity its own occasion.
    pub start_epoch: Option<i64>,
}

/// A light run refused because its pool passed the cap.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PoolRefused {
    /// The cap it passed.
    pub cap_points: usize,
    /// Pool points held before the track that would have passed it.
    pub points: usize,
    /// Candidates read, the one that would have passed it included.
    pub read: usize,
}

impl std::fmt::Display for PoolRefused {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "pool refused at {} points after {} candidates, over its cap of {}",
            self.points, self.read, self.cap_points
        )
    }
}

impl std::error::Error for PoolRefused {}

/// A detection over a pool, and the pool it ran on.
pub struct PoolDetection {
    pub detection: Detection,
    /// Ids of the activities kept, the new one first, then in reading order.
    pub pool: Vec<String>,
    /// Points the detector was handed, after thinning.
    pub points: usize,
}

/// Detects over the new track and the candidates `runtime` keeps.
///
/// Candidates are read one at a time and only a kept one is held, thinned when
/// the runtime thins, so a light run holds at most its cap however many
/// candidates the caller has. The new track is always kept; a candidate with
/// an id already in the pool is skipped. The cap is checked before a track is
/// thinned or held, and a pool that would pass it is refused at once, with
/// the rest of the candidates left unread. The batch is order-free, so the
/// order candidates arrive in does not change the sections.
pub fn detect_over_pool(
    new: PoolTrack,
    candidates: impl IntoIterator<Item = PoolTrack>,
    runtime: &DetectRuntime,
    config: &SectionConfig,
) -> Result<PoolDetection, PoolRefused> {
    let light = match runtime {
        DetectRuntime::Full => None,
        DetectRuntime::Light(light) => Some(light),
    };
    let new_bbox = bbox_of(&new.points);
    let mut pool = Pool {
        cap: light.map(|l| l.cap_points),
        step: light.and_then(|l| l.thin_step_m),
        held: Vec::new(),
        ids: HashSet::new(),
        points: 0,
        read: 0,
    };
    pool.admit(new)?;
    for candidate in candidates {
        pool.read += 1;
        if pool.ids.contains(&candidate.id) {
            continue;
        }
        if light.is_some_and(|l| !bounds_within(new_bbox, bbox_of(&candidate.points), l.reach_m)) {
            continue;
        }
        pool.admit(candidate)?;
    }

    let points = pool.points;
    let mut tracks = Vec::with_capacity(pool.held.len());
    let mut seconds = Vec::with_capacity(pool.held.len());
    let mut sports = HashMap::with_capacity(pool.held.len());
    let mut starts = HashMap::new();
    for t in pool.held {
        sports.insert(t.id.clone(), t.sport);
        if let Some(epoch) = t.start_epoch {
            starts.insert(t.id.clone(), epoch);
        }
        seconds.push(t.seconds);
        tracks.push((t.id, t.points));
    }
    let seconds_view: Vec<&[u32]> = seconds.iter().map(Vec::as_slice).collect();
    let mut input = DetectInput::new(&tracks, &sports)
        .with_seconds(&seconds_view)
        .with_start_epochs(&starts);
    if let Some(lat) = light.and_then(|l| l.projection_lat) {
        input = input.with_projection_lat(lat);
    }
    let detection = detect_batch(&input, config, &Tunables::DEFAULT);
    Ok(PoolDetection {
        detection,
        pool: tracks.into_iter().map(|(id, _)| id).collect(),
        points,
    })
}

/// The pool as it is read: what is held, and the counts the cap is held to.
struct Pool {
    cap: Option<usize>,
    step: Option<f64>,
    held: Vec<PoolTrack>,
    ids: HashSet<String>,
    points: usize,
    read: usize,
}

impl Pool {
    /// Holds `track`, thinned when a step is set, or refuses the pool when its
    /// points would pass the cap. The count comes first, so a refused track is
    /// never thinned.
    fn admit(&mut self, track: PoolTrack) -> Result<(), PoolRefused> {
        let n = self.step.map_or(track.points.len(), |step| {
            resampled_len(&track.points, step)
        });
        if let Some(cap) = self.cap
            && self.points + n > cap
        {
            return Err(PoolRefused {
                cap_points: cap,
                points: self.points,
                read: self.read,
            });
        }
        let track = match self.step {
            Some(step) => {
                let (points, seconds) = resample_by_arc_timed(&track.points, &track.seconds, step);
                PoolTrack {
                    points,
                    seconds,
                    ..track
                }
            }
            None => track,
        };
        self.points += n;
        self.ids.insert(track.id.clone());
        self.held.push(track);
        Ok(())
    }
}
