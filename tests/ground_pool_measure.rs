//! Whether a batch run over only the activities near a new activity says the
//! same about that activity as the fold over its whole cluster.
//!
//! Scenario: a cold fold over the head of a corpus, then the newest activities
//! added one at a time. After each add the fold's catalogue is the reference.
//! Beside it, `detect_batch` runs over a narrower pool, with no evidence
//! cache, and the two are compared on the new activity only: the sections it
//! passes, as ranges of its own track, their lines, their ground and the laps
//! the matcher cuts on each.
//!
//! Pools, narrowest first:
//! - ground: the new track and every activity with a point within the
//!   proximity threshold of one of its points, found by bounds first and then
//!   tested one candidate at a time.
//! - bounds within 1, 5 and 20 km of the new track's bounds.
//! - cluster: what `pool_for_fold` names, the control. Its disagreement is the
//!   batch against the fold, with no pool effect in it.
//!
//! A light section and a full section are the same section when the ranges of
//! the new track they cover overlap by half or more (intersection over
//! union, in points). An add agrees when every section on either side has its
//! partner, says less when only full sections are left over, and says
//! something else when a light section has no partner.
//!
//! A measurement, not a gate: it asserts nothing and prints figures only.
//!
//! Run: `cargo test --release --features real-corpus --test ground_pool_measure -- --ignored --nocapture --test-threads=1`
//! `MEASURE_CORPUS` is `fullcorpus` (unset) or `geolife`, `MEASURE_ADDS` the
//! number of newest activities added (50 unset), `MEASURE_POOLS` a comma list
//! of `ground,1km,5km,20km,cluster` (all unset), `MEASURE_GEOLIFE_CAP` the
//! most activities read for the GeoLife logger (1200 unset).
//!
//! The detector projects a pool at the mean latitude of the pool it is given,
//! snapped to `Tunables::ref_lat_quant_deg`, so a narrow pool can cut on
//! another grid than its cluster. Each add prints whether its pool's latitude
//! is the cluster's. `MEASURE_FORCE_LAT` hands each narrow run the cluster's
//! latitude through `DetectInput::with_projection_lat`.
//!
//! Thinning: a rule with a step, `5km@33`, runs that pool with every track,
//! the new one included, thinned to one point every 33 m and projected at the
//! cluster's latitude. `MEASURE_THIN` chooses how: `arc` (unset) re-samples
//! at equal arc length by interpolation, times interpolated with it; `skip`
//! keeps recorded points, dropping each one closer than the step to the last
//! kept. The ranges a thinned run covers are mapped back to the points of the
//! full-resolution track before they are compared, and every lap is cut by
//! the matcher over the full-resolution track. The heap window holds the
//! thinned pool and the run, never a full-resolution copy: a reader thins
//! each track as it decodes it. `MEASURE_BUDGETS_MB` is a comma list of
//! budgets (6,8,12,16 unset): for each, the adds whose peak fits it and what
//! those said.

#![cfg(feature = "real-corpus")]

mod bitwise;
mod corpus;
#[path = "../examples/common/geolife.rs"]
mod geolife;

use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::path::PathBuf;
use std::time::Instant;

use bitwise::baseline;
use bitwise::{Corpus, fold};
use tracematch::geo_utils::haversine_distance;
use tracematch::sections::{
    DetectInput, FrequentSection, POOLED_SPORT, PreparedLine, bbox_of, cluster_projection_lat,
    pool_for_fold,
};
use tracematch::{GpsPoint, SectionConfig, SectionEvidenceCache, Tunables, detect_batch};

const MB: f64 = 1024.0 * 1024.0;
/// Two sections are one when their ranges of the new track overlap this far.
const SAME_IOU: f64 = 0.5;
/// A line point counts as on the other line within this many metres.
const ON_LINE_M: f64 = 30.0;

type Bbox = (f64, f64, f64, f64);

fn padded(b: Bbox, pad_m: f64) -> Bbox {
    let d_lat = pad_m / 111_132.0;
    let d_lng = pad_m / (111_320.0 * b.0.to_radians().cos()).max(1.0);
    (b.0 - d_lat, b.1 + d_lat, b.2 - d_lng, b.3 + d_lng)
}

fn overlaps(a: Bbox, b: Bbox) -> bool {
    a.0 <= b.1 && b.0 <= a.1 && a.2 <= b.3 && b.2 <= a.3
}

/// Points hashed into square cells of `radius_m`, answering "is any of them
/// within `radius_m` of this point".
struct Near<'a> {
    cells: HashMap<(i64, i64), Vec<&'a GpsPoint>>,
    d_lat: f64,
    d_lng: f64,
    radius_m: f64,
}

impl<'a> Near<'a> {
    fn new(points: &'a [GpsPoint], radius_m: f64) -> Self {
        let lat = points.first().map_or(0.0, |p| p.latitude);
        let d_lat = radius_m / 111_132.0;
        let d_lng = radius_m / (111_320.0 * lat.to_radians().cos()).max(1.0);
        let mut cells: HashMap<(i64, i64), Vec<&GpsPoint>> = HashMap::new();
        for p in points {
            cells
                .entry((
                    (p.latitude / d_lat).floor() as i64,
                    (p.longitude / d_lng).floor() as i64,
                ))
                .or_default()
                .push(p);
        }
        Near {
            cells,
            d_lat,
            d_lng,
            radius_m,
        }
    }

    fn nearest_m(&self, p: &GpsPoint) -> Option<f64> {
        let (cy, cx) = (
            (p.latitude / self.d_lat).floor() as i64,
            (p.longitude / self.d_lng).floor() as i64,
        );
        let mut best: Option<f64> = None;
        for dy in -1..=1 {
            for dx in -1..=1 {
                if let Some(cell) = self.cells.get(&(cy + dy, cx + dx)) {
                    for q in cell {
                        let d = haversine_distance(p, q);
                        if d <= self.radius_m && best.is_none_or(|b| d < b) {
                            best = Some(d);
                        }
                    }
                }
            }
        }
        best
    }

    fn touches(&self, track: &[GpsPoint]) -> bool {
        track.iter().any(|p| self.nearest_m(p).is_some())
    }
}

/// What one run says about the new activity: each section it passes, as the
/// points of its track the section covers.
struct About<'a> {
    section: &'a FrequentSection,
    covered: BTreeSet<u32>,
}

/// `source` maps a point of the track the run saw to the point of the
/// full-resolution track it came from; `None` when the run saw that track.
fn about<'a>(
    sections: &'a [FrequentSection],
    new_id: &str,
    source: Option<&[u32]>,
) -> Vec<About<'a>> {
    let at = |i: u32| source.map_or(i, |s| s[(i as usize).min(s.len() - 1)]);
    sections
        .iter()
        .filter_map(|s| {
            let covered: BTreeSet<u32> = s
                .activity_portions
                .iter()
                .filter(|p| p.activity_id == new_id)
                .flat_map(|p| at(p.start_index)..=at(p.end_index))
                .collect();
            (!covered.is_empty()).then_some(About {
                section: s,
                covered,
            })
        })
        .collect()
}

fn iou(a: &BTreeSet<u32>, b: &BTreeSet<u32>) -> f64 {
    let both = a.intersection(b).count() as f64;
    let either = (a.len() + b.len()) as f64 - both;
    if either == 0.0 { 0.0 } else { both / either }
}

fn share_inside(a: &BTreeSet<u32>, b: &BTreeSet<u32>) -> f64 {
    a.intersection(b).count() as f64 / a.len().max(1) as f64
}

/// A point every `step_m` along the line, its vertices included.
fn resample_by_arc(line: &[GpsPoint], step_m: f64) -> Vec<GpsPoint> {
    let mut out = Vec::new();
    for pair in line.windows(2) {
        let d = haversine_distance(&pair[0], &pair[1]);
        let steps = (d / step_m).ceil().max(1.0) as usize;
        for k in 0..steps {
            let f = k as f64 / steps as f64;
            let mut p = pair[0].clone();
            p.latitude += (pair[1].latitude - pair[0].latitude) * f;
            p.longitude += (pair[1].longitude - pair[0].longitude) * f;
            out.push(p);
        }
    }
    out.extend(line.last().cloned());
    out
}

/// Share of `a`'s line, resampled every 10 m, within `ON_LINE_M` of `b`'s.
fn line_share(a: &[GpsPoint], b: &[GpsPoint]) -> f64 {
    let a = resample_by_arc(a, 10.0);
    let b = resample_by_arc(b, 10.0);
    if a.is_empty() || b.is_empty() {
        return 0.0;
    }
    let near = Near::new(&b, ON_LINE_M);
    a.iter().filter(|p| near.nearest_m(p).is_some()).count() as f64 / a.len() as f64
}

/// The larger of the two endpoint distances, under the orientation that
/// makes it smaller.
fn endpoint_shift(a: &[GpsPoint], b: &[GpsPoint]) -> f64 {
    let (a0, a1) = (&a[0], &a[a.len() - 1]);
    let (b0, b1) = (&b[0], &b[b.len() - 1]);
    let same = haversine_distance(a0, b0).max(haversine_distance(a1, b1));
    let flipped = haversine_distance(a0, b1).max(haversine_distance(a1, b0));
    same.min(flipped)
}

/// The laps the matcher cuts over `track` on `line`, as point ranges.
fn laps(line: &[GpsPoint], track: &[GpsPoint], config: &SectionConfig) -> Vec<(usize, usize)> {
    PreparedLine::new(line, config)
        .map(|l| {
            l.portions("new", track)
                .into_iter()
                .map(|p| (p.start_index as usize, p.end_index as usize))
                .collect()
        })
        .unwrap_or_default()
}

#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Debug)]
enum Verdict {
    /// Neither run says anything about the activity.
    Silent,
    Agrees,
    SaysLess,
    SaysElse,
}

/// The latitude the detector projects a pool at.
fn projection_lat(tracks: &[(String, Vec<GpsPoint>)]) -> f64 {
    cluster_projection_lat(
        tracks.iter().map(|(_, pts)| pts.as_slice()),
        &Tunables::DEFAULT,
    )
}

/// A track thinned to one point every `step_m`, its times, and for each kept
/// point the point of the full track it came from.
struct Thinned {
    points: Vec<GpsPoint>,
    seconds: Vec<u32>,
    source: Vec<u32>,
}

/// `arc` interpolates a point at every `step_m` of arc length; otherwise
/// recorded points are kept, each at least `step_m` of arc past the last
/// kept. The first point and the last always stay.
fn thin(track: &[GpsPoint], seconds: &[u32], step_m: f64, arc: bool) -> Thinned {
    let timed = seconds.len() == track.len();
    let mut out = Thinned {
        points: Vec::new(),
        seconds: Vec::new(),
        source: Vec::new(),
    };
    if track.is_empty() {
        return out;
    }
    fn keep(out: &mut Thinned, timed: bool, p: GpsPoint, s: u32, i: usize) {
        out.points.push(p);
        if timed {
            out.seconds.push(s);
        }
        out.source.push(i as u32);
    }
    let sec = |i: usize| if timed { seconds[i] } else { 0 };
    keep(&mut out, timed, track[0], sec(0), 0);
    let mut next_at = step_m;
    let mut run = 0.0;
    let mut last_kept = 0usize;
    for (i, w) in track.windows(2).enumerate() {
        let d = haversine_distance(&w[0], &w[1]);
        if arc {
            while d > 0.0 && run + d >= next_at {
                let t = (next_at - run) / d;
                keep(
                    &mut out,
                    timed,
                    GpsPoint::new(
                        w[0].latitude + (w[1].latitude - w[0].latitude) * t,
                        w[0].longitude + (w[1].longitude - w[0].longitude) * t,
                    ),
                    (f64::from(sec(i)) + (f64::from(sec(i + 1)) - f64::from(sec(i))) * t).round()
                        as u32,
                    if t >= 1.0 { i + 1 } else { i },
                );
                last_kept = if t >= 1.0 { i + 1 } else { i };
                next_at += step_m;
            }
            run += d;
        } else {
            run += d;
            if run >= step_m {
                keep(&mut out, timed, w[1], sec(i + 1), i + 1);
                last_kept = i + 1;
                run = 0.0;
            }
        }
    }
    let last = track.len() - 1;
    let end = track[last];
    let same = out
        .points
        .last()
        .is_some_and(|p| p.latitude == end.latitude && p.longitude == end.longitude);
    if !same && (arc || last_kept != last) {
        keep(&mut out, timed, end, sec(last), last);
    }
    out
}

#[derive(Default)]
struct Tally {
    verdicts: BTreeMap<Verdict, usize>,
    /// The same, for the adds whose pool projects at the cluster's latitude
    /// and for those whose pool does not.
    verdicts_same_lat: BTreeMap<Verdict, usize>,
    verdicts_other_lat: BTreeMap<Verdict, usize>,
    full_sections: usize,
    light_sections: usize,
    paired: usize,
    /// Light sections with no partner, by what they are beside the full run.
    unpaired_light: BTreeMap<&'static str, usize>,
    unpaired_full: usize,
    full_new: usize,
    light_new: usize,
    new_paired: usize,
    light_new_full_existing: usize,
    full_new_light_existing: usize,
    full_new_unpaired: usize,
    light_new_unpaired: usize,
    pair_iou: Vec<f64>,
    ground_equal: usize,
    ground_full_in_pool: usize,
    line_full_on_light: Vec<f64>,
    line_light_on_full: Vec<f64>,
    shift_m: Vec<f64>,
    lap_count_same: usize,
    lap_start_pts: Vec<f64>,
    lap_end_pts: Vec<f64>,
    lap_dt_s: Vec<f64>,
    candidates: Vec<f64>,
    candidate_points: Vec<f64>,
    pool: Vec<f64>,
    pool_points: Vec<f64>,
    peak_mb: Vec<f64>,
    ms: Vec<f64>,
    /// Each add's peak, pool points and verdict, for the budget table.
    per_add: Vec<(f64, f64, Verdict)>,
}

fn quantiles(values: &[f64]) -> Option<(f64, f64, f64, f64, f64)> {
    if values.is_empty() {
        return None;
    }
    let mut sorted = values.to_vec();
    sorted.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let at = |q: usize| sorted[(sorted.len() * q / 100).min(sorted.len() - 1)];
    Some((sorted[0], at(5), at(50), at(95), sorted[sorted.len() - 1]))
}

fn line(name: &str, values: &[f64], unit: &str) {
    match quantiles(values) {
        Some((min, p5, median, p95, max)) => println!(
            "  {name}: min {min:.1}, p5 {p5:.1}, median {median:.1}, p95 {p95:.1}, max {max:.1} {unit} (n {})",
            values.len()
        ),
        None => println!("  {name}: none"),
    }
}

fn share_within(values: &[f64], bound: f64) -> String {
    let n = values.iter().filter(|v| **v <= bound).count();
    format!("{n} of {}", values.len())
}

fn load_geolife() -> Corpus {
    let cap: usize = std::env::var("MEASURE_GEOLIFE_CAP")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(1200);
    let dir = std::env::var("LAB_GEOLIFE_DIR").map_or_else(
        |_| PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("geolife/Geolife Trajectories 1.3/Data"),
        PathBuf::from,
    );
    assert!(dir.is_dir(), "GeoLife not found at {}", dir.display());
    let (trajectories, _) = geolife::load_geolife(&dir, 200, cap);
    let user_of = |id: &str| id.split_once('_').map_or(id, |(u, _)| u).to_string();
    let mut counts: BTreeMap<String, usize> = BTreeMap::new();
    for t in &trajectories {
        *counts.entry(user_of(&t.id)).or_default() += 1;
    }
    let busiest = counts
        .iter()
        .max_by_key(|(user, n)| (**n, std::cmp::Reverse((*user).clone())))
        .map(|(user, _)| user.clone())
        .expect("at least one user loaded");
    let mut mine: Vec<_> = trajectories
        .into_iter()
        .filter(|t| user_of(&t.id) == busiest)
        .collect();
    mine.sort_by(|a, b| a.date.cmp(&b.date).then(a.id.cmp(&b.id)));
    let seconds = mine
        .iter()
        .filter(|t| t.seconds.len() == t.points.len())
        .map(|t| (t.id.clone(), t.seconds.clone()))
        .collect();
    // Date order is the only start a GeoLife day carries here.
    let starts = mine
        .iter()
        .enumerate()
        .map(|(i, t)| (t.id.clone(), i as i64 * 86_400))
        .collect();
    let tracks = mine.into_iter().map(|t| (t.id, t.points)).collect();
    bitwise::single_sport(tracks, starts, seconds)
}

#[test]
#[ignore = "measurement"]
fn a_narrow_pool_against_the_fold_on_the_new_activity() {
    let adds: usize = std::env::var("MEASURE_ADDS")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(50);
    let corpus_name = std::env::var("MEASURE_CORPUS").unwrap_or_else(|_| "fullcorpus".into());
    let rules: Vec<String> = std::env::var("MEASURE_POOLS")
        .unwrap_or_else(|_| "ground,1km,5km,20km,cluster".into())
        .split(',')
        .map(str::to_string)
        .collect();
    let c = if corpus_name == "geolife" {
        load_geolife()
    } else {
        let (tracks, starts, seconds) = corpus::load_tracks(&corpus_name, 1000);
        bitwise::single_sport(tracks, starts, seconds)
    };
    let force_lat = std::env::var("MEASURE_FORCE_LAT").is_ok();
    let thin_by_arc = std::env::var("MEASURE_THIN").map_or(true, |v| v != "skip");
    let budgets: Vec<f64> = std::env::var("MEASURE_BUDGETS_MB")
        .unwrap_or_else(|_| "6,8,12,16".into())
        .split(',')
        .map(|v| v.parse().expect("a budget in MB"))
        .collect();
    let config = SectionConfig::default();
    let total_points: usize = c.tracks.iter().map(|(_, t)| t.len()).sum();
    println!(
        "corpus {corpus_name}: {} tracks, {total_points} points, {} timed",
        c.tracks.len(),
        c.seconds.len()
    );
    assert!(c.tracks.len() > adds, "fewer tracks than adds");

    let split = c.tracks.len() - adds;
    let head_ids: Vec<&str> = c.tracks[..split]
        .iter()
        .map(|(id, _)| id.as_str())
        .collect();
    let mut cache = SectionEvidenceCache::new();
    let mut catalogue = fold(&mut cache, &[], &c.tracks[..split], &head_ids, &c, &config);
    println!("cold {split} activities: {} sections", catalogue.len());

    let bounds: HashMap<&str, Bbox> = c
        .tracks
        .iter()
        .map(|(id, pts)| (id.as_str(), bbox_of(pts)))
        .collect();
    let mut tallies: BTreeMap<String, Tally> = BTreeMap::new();

    for i in 0..adds {
        let pool = &c.tracks[..split + i + 1];
        let (new_id, new_track) = &c.tracks[split + i];
        let new_bbox = bounds[new_id.as_str()];
        let new_seconds = c.seconds.get(new_id);

        let footprints = cache.cluster_footprints(POOLED_SPORT);
        let cluster_ids = pool_for_fold(&footprints, &[(new_id.clone(), new_bbox)]);
        let cluster_tracks: Vec<(String, Vec<GpsPoint>)> = pool
            .iter()
            .filter(|(id, _)| cluster_ids.contains(id))
            .cloned()
            .collect();
        let cluster_lat = projection_lat(&cluster_tracks);
        drop(cluster_tracks);
        let before = catalogue.clone();
        // Where the stored lines already put the new activity, the matcher's
        // own reading before any detection.
        let stored: Vec<BTreeSet<u32>> = before
            .iter()
            .flat_map(|s| laps(&s.polyline, new_track, &config))
            .map(|(a, b)| (a as u32..=b as u32).collect())
            .collect();
        let is_new = |covered: &BTreeSet<u32>| stored.iter().all(|s| iou(s, covered) < SAME_IOU);

        catalogue = fold(&mut cache, &before, pool, &[new_id.as_str()], &c, &config);
        let full = about(&catalogue, new_id, None);

        for rule in &rules {
            let (pool_rule, step_m) = match rule.split_once('@') {
                Some((r, s)) => (r, Some(s.parse::<f64>().expect("a step in metres"))),
                None => (rule.as_str(), None),
            };
            let window = baseline::anchor_peak();
            let t = Instant::now();
            let mut candidates = 0usize;
            let mut candidate_points = 0usize;
            let keep: Vec<&(String, Vec<GpsPoint>)> = match pool_rule {
                "ground" => {
                    let reach = padded(new_bbox, config.proximity_threshold);
                    let near = Near::new(new_track, config.proximity_threshold);
                    pool.iter()
                        .filter(|(id, track)| {
                            if id == new_id {
                                return true;
                            }
                            if !overlaps(bounds[id.as_str()], reach) {
                                return false;
                            }
                            candidates += 1;
                            candidate_points += track.len();
                            near.touches(track)
                        })
                        .collect()
                }
                "cluster" => pool
                    .iter()
                    .filter(|(id, _)| cluster_ids.contains(id))
                    .collect(),
                km => {
                    let km: f64 = km
                        .strip_suffix("km")
                        .and_then(|v| v.parse().ok())
                        .expect("a pool rule is ground, cluster or <n>km");
                    let reach = padded(new_bbox, km * 1000.0);
                    pool.iter()
                        .filter(|(id, _)| id == new_id || overlaps(bounds[id.as_str()], reach))
                        .collect()
                }
            };
            if pool_rule != "ground" {
                candidates = keep.len();
                candidate_points = keep.iter().map(|(_, t)| t.len()).sum();
            }
            let mut new_source: Option<Vec<u32>> = None;
            let mut tracks: Vec<(String, Vec<GpsPoint>)> = Vec::with_capacity(keep.len());
            let mut seconds: Vec<Vec<u32>> = Vec::with_capacity(keep.len());
            for (id, pts) in keep {
                let secs = c.seconds.get(id).map_or(&[][..], Vec::as_slice);
                match step_m {
                    Some(step) => {
                        let mut thinned = thin(pts, secs, step, thin_by_arc);
                        thinned.points.shrink_to_fit();
                        thinned.seconds.shrink_to_fit();
                        if id == new_id {
                            new_source = Some(thinned.source);
                        }
                        tracks.push((id.clone(), thinned.points));
                        seconds.push(thinned.seconds);
                    }
                    None => {
                        tracks.push((id.clone(), pts.clone()));
                        seconds.push(secs.to_vec());
                    }
                }
            }
            let view: Vec<&[u32]> = seconds.iter().map(Vec::as_slice).collect();
            let mut input = DetectInput::new(&tracks, &c.sports)
                .with_seconds(&view)
                .with_start_epochs(&c.starts);
            if force_lat || step_m.is_some() {
                input = input.with_projection_lat(cluster_lat);
            }
            let detection = detect_batch(&input, &config, &Tunables::DEFAULT);
            let ms = t.elapsed().as_millis() as f64;
            let peak = window.rise_bytes() as f64 / MB;
            drop(window);

            let pool_ids: BTreeSet<&str> = tracks.iter().map(|(id, _)| id.as_str()).collect();
            let light = about(&detection.sections, new_id, new_source.as_deref());
            let tally = tallies.entry(rule.clone()).or_default();
            tally.candidates.push(candidates as f64);
            tally.candidate_points.push(candidate_points as f64);
            tally.pool.push(tracks.len() as f64);
            tally
                .pool_points
                .push(tracks.iter().map(|(_, t)| t.len()).sum::<usize>() as f64);
            tally.peak_mb.push(peak);
            tally.ms.push(ms);
            tally.full_sections += full.len();
            tally.light_sections += light.len();

            // Best partner each way, kept when each is the other's best.
            let best_full: Vec<Option<usize>> = light
                .iter()
                .map(|l| {
                    full.iter()
                        .enumerate()
                        .map(|(k, f)| (k, iou(&l.covered, &f.covered)))
                        .filter(|(_, v)| *v >= SAME_IOU)
                        .max_by(|a, b| a.1.partial_cmp(&b.1).unwrap())
                        .map(|(k, _)| k)
                })
                .collect();
            let mut full_paired = vec![false; full.len()];
            let mut light_left = 0usize;
            let full_new: Vec<bool> = full.iter().map(|f| is_new(&f.covered)).collect();
            tally.full_new += full_new.iter().filter(|n| **n).count();
            for (l, partner) in light.iter().zip(&best_full) {
                let l_new = is_new(&l.covered);
                tally.light_new += l_new as usize;
                let partner = partner.filter(|k| !full_paired[*k]);
                let Some(k) = partner else {
                    light_left += 1;
                    tally.light_new_unpaired += l_new as usize;
                    let inside_any = full
                        .iter()
                        .map(|f| share_inside(&l.covered, &f.covered))
                        .fold(0.0, f64::max);
                    let holds_any = full
                        .iter()
                        .map(|f| share_inside(&f.covered, &l.covered))
                        .fold(0.0, f64::max);
                    let all: BTreeSet<u32> = full
                        .iter()
                        .flat_map(|f| f.covered.iter().copied())
                        .collect();
                    let class = if share_inside(&l.covered, &all) < 0.2 {
                        "on ground the full run leaves bare"
                    } else if inside_any >= 0.8 {
                        "a piece of a longer full section"
                    } else if holds_any >= 0.8 {
                        "longer than the full section it holds"
                    } else {
                        "cut elsewhere over shared ground"
                    };
                    *tally.unpaired_light.entry(class).or_default() += 1;
                    continue;
                };
                full_paired[k] = true;
                let f = &full[k];
                tally.paired += 1;
                tally.pair_iou.push(iou(&l.covered, &f.covered));
                match (l_new, full_new[k]) {
                    (true, true) => tally.new_paired += 1,
                    (true, false) => tally.light_new_full_existing += 1,
                    (false, true) => tally.full_new_light_existing += 1,
                    (false, false) => {}
                }
                let full_ground: BTreeSet<&str> =
                    f.section.activity_ids.iter().map(String::as_str).collect();
                let light_ground: BTreeSet<&str> =
                    l.section.activity_ids.iter().map(String::as_str).collect();
                tally.ground_equal += (full_ground == light_ground) as usize;
                tally.ground_full_in_pool += full_ground.is_subset(&pool_ids) as usize;
                tally
                    .line_full_on_light
                    .push(100.0 * line_share(&f.section.polyline, &l.section.polyline));
                tally
                    .line_light_on_full
                    .push(100.0 * line_share(&l.section.polyline, &f.section.polyline));
                tally
                    .shift_m
                    .push(endpoint_shift(&f.section.polyline, &l.section.polyline));
                let full_laps = laps(&f.section.polyline, new_track, &config);
                let light_laps = laps(&l.section.polyline, new_track, &config);
                if full_laps.len() == light_laps.len() {
                    tally.lap_count_same += 1;
                    for (a, b) in full_laps.iter().zip(&light_laps) {
                        tally.lap_start_pts.push((a.0 as f64 - b.0 as f64).abs());
                        tally.lap_end_pts.push((a.1 as f64 - b.1 as f64).abs());
                        if let Some(s) = new_seconds {
                            let time = |r: &(usize, usize)| {
                                f64::from(s[r.1.min(s.len() - 1)]) - f64::from(s[r.0])
                            };
                            tally.lap_dt_s.push((time(a) - time(b)).abs());
                        }
                    }
                }
            }
            let full_left = full_paired.iter().filter(|p| !**p).count();
            tally.unpaired_full += full_left;
            tally.full_new_unpaired += full_paired
                .iter()
                .zip(&full_new)
                .filter(|(p, n)| !**p && **n)
                .count();
            let verdict = if full.is_empty() && light.is_empty() {
                Verdict::Silent
            } else if light_left > 0 {
                Verdict::SaysElse
            } else if full_left > 0 {
                Verdict::SaysLess
            } else {
                Verdict::Agrees
            };
            *tally.verdicts.entry(verdict).or_default() += 1;
            tally.per_add.push((
                peak,
                tracks.iter().map(|(_, t)| t.len()).sum::<usize>() as f64,
                verdict,
            ));
            let same_lat = force_lat
                || step_m.is_some()
                || projection_lat(&tracks).to_bits() == cluster_lat.to_bits();
            let by_lat = if same_lat {
                &mut tally.verdicts_same_lat
            } else {
                &mut tally.verdicts_other_lat
            };
            *by_lat.entry(verdict).or_default() += 1;
            println!(
                "add {i:3} {rule:>8}: new_pts {:6} pool {:4} pts {:7} peak {:6.1} MB {:6.0} ms | full {:2} light {:2} left full {:2} light {:2} | lat {} | {verdict:?}",
                new_track.len(),
                tracks.len(),
                tracks.iter().map(|(_, t)| t.len()).sum::<usize>(),
                peak,
                ms,
                full.len(),
                light.len(),
                full_left,
                light_left,
                if same_lat { "same" } else { "other" },
            );
        }
    }

    for rule in &rules {
        let Some(t) = tallies.get(rule) else { continue };
        println!("\n== pool {rule}, {adds} adds on {corpus_name} ==");
        println!("  adds: {:?}", t.verdicts);
        println!(
            "  adds whose pool projects at the cluster's latitude: {:?}, at another: {:?}",
            t.verdicts_same_lat, t.verdicts_other_lat
        );
        println!(
            "  sections on the new activity: full {}, light {}, paired {}, full with no partner {}, light with no partner {}",
            t.full_sections,
            t.light_sections,
            t.paired,
            t.unpaired_full,
            t.light_sections - t.paired
        );
        println!("  light with no partner, by kind: {:?}", t.unpaired_light);
        println!(
            "  new sections (no stored line cuts that range): full {}, light {}, paired and new in both {}, light new where full is stored {}, full new where light is stored {}, full new with no partner {}, light new with no partner {}",
            t.full_new,
            t.light_new,
            t.new_paired,
            t.light_new_full_existing,
            t.full_new_light_existing,
            t.full_new_unpaired,
            t.light_new_unpaired
        );
        println!(
            "  paired: same ground {} of {}, full ground inside the pool {} of {}, same lap count {} of {}",
            t.ground_equal, t.paired, t.ground_full_in_pool, t.paired, t.lap_count_same, t.paired
        );
        line(
            "paired range overlap",
            &t.pair_iou.iter().map(|v| v * 100.0).collect::<Vec<_>>(),
            "%",
        );
        line("full line on the light line", &t.line_full_on_light, "%");
        line("light line on the full line", &t.line_light_on_full, "%");
        line("endpoint shift", &t.shift_m, "m");
        println!(
            "  endpoint shift within 25 m: {}, within 100 m: {}",
            share_within(&t.shift_m, 25.0),
            share_within(&t.shift_m, 100.0)
        );
        line("lap start shift", &t.lap_start_pts, "points");
        line("lap end shift", &t.lap_end_pts, "points");
        line("lap time difference", &t.lap_dt_s, "s");
        println!(
            "  lap time the same: {}, within 2 s: {}, within 10 s: {}",
            share_within(&t.lap_dt_s, 0.0),
            share_within(&t.lap_dt_s, 2.0),
            share_within(&t.lap_dt_s, 10.0)
        );
        line("candidates by bounds", &t.candidates, "tracks");
        line(
            "candidate points read",
            &t.candidate_points
                .iter()
                .map(|v| v / 1000.0)
                .collect::<Vec<_>>(),
            "thousand",
        );
        line("pool", &t.pool, "tracks");
        line(
            "pool points",
            &t.pool_points.iter().map(|v| v / 1000.0).collect::<Vec<_>>(),
            "thousand",
        );
        line("heap peak, pool copied and batch run", &t.peak_mb, "MB");
        line(
            "heap peak a pool point, pools of 10,000 points or more",
            &t.per_add
                .iter()
                .filter(|(_, points, _)| *points >= 10_000.0)
                .map(|(peak, points, _)| peak * MB / points)
                .collect::<Vec<_>>(),
            "bytes",
        );
        line("time", &t.ms, "ms");
        for budget in &budgets {
            let mut inside: BTreeMap<Verdict, usize> = BTreeMap::new();
            let mut outside: BTreeMap<Verdict, usize> = BTreeMap::new();
            for (peak, _, verdict) in &t.per_add {
                let side = if peak <= budget {
                    &mut inside
                } else {
                    &mut outside
                };
                *side.entry(*verdict).or_default() += 1;
            }
            println!(
                "  budget {budget} MB: fits {} of {}: {inside:?}; over: {outside:?}",
                inside.values().sum::<usize>(),
                t.per_add.len()
            );
        }
    }
}
