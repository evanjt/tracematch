//! How often a route's automatic reference changes as activities arrive.
//!
//! The app regroups the library when an activity arrives and picks every
//! route's reference again, so this regroups the first i activities for each i
//! and follows each route through its members. A change is a flip. A flip that
//! moves the line more than 15 m or 50 m sideways, or goes back to a reference
//! the route had before, is the kind the athlete sees.
//!
//!     cargo run --release --example reference_replay -- private [--out finals.txt]
//!     LAB_GEOLIFE_DIR=".../Data" cargo run --release --example reference_replay -- geolife
//!
//! `private` reads `$TRACEMATCH_CORPUS/fullcorpus` in date order. `geolife` replays
//! each person on their own, as the app groups within one athlete. `--out` writes
//! the final groups (members and reference) so two runs can be diffed.

use std::collections::{BTreeMap, HashMap, HashSet};
use std::path::PathBuf;

use tracematch::{
    GpsPoint, MatchConfig, RouteSignature, geo_utils::haversine_distance,
    group_signatures_parallel_with_matches,
};

#[path = "common/geolife.rs"]
mod geolife;

struct Track {
    id: String,
    date: String,
    points: Vec<GpsPoint>,
}

fn load_private() -> Vec<Track> {
    let root = std::env::var("TRACEMATCH_CORPUS").expect("TRACEMATCH_CORPUS must be set");
    let dir = PathBuf::from(root).join("fullcorpus");
    let mut out = Vec::new();
    let mut paths: Vec<_> = std::fs::read_dir(&dir)
        .expect("fullcorpus directory")
        .flatten()
        .map(|e| e.path())
        .filter(|p| p.extension().is_some_and(|e| e == "gpx"))
        .collect();
    paths.sort();
    for path in paths {
        let Ok(content) = std::fs::read_to_string(&path) else {
            continue;
        };
        let mut points = Vec::new();
        for line in content.lines() {
            if let (Some(a), Some(o)) = (line.find("lat=\""), line.find("lon=\""))
                && let (Some(ae), Some(oe)) = (line[a + 5..].find('"'), line[o + 5..].find('"'))
                && let (Ok(lat), Ok(lon)) = (
                    line[a + 5..a + 5 + ae].parse::<f64>(),
                    line[o + 5..o + 5 + oe].parse::<f64>(),
                )
            {
                points.push(GpsPoint::new(lat, lon));
            }
        }
        if points.len() < 50 {
            continue;
        }
        let date = content
            .find("<time>")
            .and_then(|s| {
                content[s + 6..]
                    .find("</time>")
                    .map(|e| content[s + 6..s + 6 + e].to_string())
            })
            .unwrap_or_default();
        let id = path.file_stem().unwrap().to_string_lossy().to_string();
        out.push(Track { id, date, points });
    }
    out.sort_by(|a, b| a.date.cmp(&b.date).then(a.id.cmp(&b.id)));
    out
}

/// Mean distance from each point of `a` to the nearest point of `b`, both thinned.
fn line_gap(a: &[GpsPoint], b: &[GpsPoint]) -> f64 {
    let thin = |p: &[GpsPoint]| -> Vec<GpsPoint> {
        let step = (p.len() / 60).max(1);
        p.iter().step_by(step).cloned().collect()
    };
    let (a, b) = (thin(a), thin(b));
    let directed = |x: &[GpsPoint], y: &[GpsPoint]| {
        x.iter()
            .map(|p| {
                y.iter()
                    .map(|q| haversine_distance(p, q))
                    .fold(f64::MAX, f64::min)
            })
            .sum::<f64>()
            / x.len() as f64
    };
    directed(&a, &b).max(directed(&b, &a))
}

#[derive(Default)]
struct Tally {
    arrivals: usize,
    flips: usize,
    over15: usize,
    over50: usize,
    returns: usize,
}

fn replay(tracks: &[Track], tally: &mut Tally, finals: &mut Vec<String>) {
    let cfg = MatchConfig::default();
    let sigs: Vec<RouteSignature> = tracks
        .iter()
        .filter_map(|t| RouteSignature::from_points(&t.id, &t.points, &cfg))
        .collect();
    let points: HashMap<&str, &[GpsPoint]> = sigs
        .iter()
        .map(|s| (s.activity_id.as_str(), s.points.as_slice()))
        .collect();
    // Reference history of each route, keyed by the route's smallest member.
    let mut history: HashMap<String, HashSet<String>> = HashMap::new();
    let mut previous: Vec<(Vec<String>, String)> = Vec::new();
    for i in 1..=sigs.len() {
        let groups = group_signatures_parallel_with_matches(&sigs[..i], &cfg).groups;
        tally.arrivals += 1;
        let mut next = Vec::new();
        let mut next_history: HashMap<String, HashSet<String>> = HashMap::new();
        for g in &groups {
            let mut members = g.activity_ids.clone();
            members.sort();
            let key = members[0].clone();
            let mut best = (0usize, None::<&(Vec<String>, String)>);
            for old in &previous {
                let shared = old
                    .0
                    .iter()
                    .filter(|m| members.binary_search(m).is_ok())
                    .count();
                if shared > best.0 {
                    best = (shared, Some(old));
                }
            }
            let mut seen: HashSet<String> = HashSet::new();
            if let Some((old_members, old_rep)) = best.1.filter(|(m, _)| m.len() >= 2) {
                seen = history.get(&old_members[0]).cloned().unwrap_or_default();
                seen.insert(old_rep.clone());
                if *old_rep != g.representative_id {
                    tally.flips += 1;
                    if seen.contains(&g.representative_id) {
                        tally.returns += 1;
                    }
                    if let (Some(a), Some(b)) = (
                        points.get(old_rep.as_str()),
                        points.get(g.representative_id.as_str()),
                    ) {
                        let gap = line_gap(a, b);
                        tally.over15 += usize::from(gap > 15.0);
                        tally.over50 += usize::from(gap > 50.0);
                    }
                }
            }
            seen.insert(g.representative_id.clone());
            next_history.insert(key, seen);
            next.push((members, g.representative_id.clone()));
        }
        history = next_history;
        previous = next;
    }
    for (members, rep) in &previous {
        if members.len() >= 2 {
            finals.push(format!("{}\t{}\t{}", members[0], members.len(), rep));
        }
    }
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let which = args.first().map(String::as_str).unwrap_or("private");
    let out = args
        .iter()
        .position(|a| a == "--out")
        .and_then(|i| args.get(i + 1));
    let mut tally = Tally::default();
    let mut finals = Vec::new();
    match which {
        "private" => replay(&load_private(), &mut tally, &mut finals),
        "geolife" => {
            let root = PathBuf::from(std::env::var("LAB_GEOLIFE_DIR").expect("LAB_GEOLIFE_DIR"));
            let (trips, _) = geolife::load_geolife(&root, usize::MAX, 120);
            let mut people: BTreeMap<String, Vec<Track>> = BTreeMap::new();
            for t in trips {
                let user =
                    t.id.split_once('_')
                        .map(|(u, _)| u)
                        .unwrap_or(&t.id)
                        .to_string();
                people.entry(user).or_default().push(Track {
                    id: t.id,
                    date: t.date,
                    points: t.points,
                });
            }
            for (_, mut trips) in people {
                if trips.len() < 20 {
                    continue;
                }
                trips.sort_by(|a, b| a.date.cmp(&b.date).then(a.id.cmp(&b.id)));
                replay(&trips, &mut tally, &mut finals);
            }
        }
        other => panic!("unknown corpus {other}"),
    }
    println!(
        "{which}: arrivals {} flips {} over15m {} over50m {} returns {} groups {}",
        tally.arrivals,
        tally.flips,
        tally.over15,
        tally.over50,
        tally.returns,
        finals.len()
    );
    if let Some(path) = out {
        finals.sort();
        std::fs::write(path, finals.join("\n")).unwrap();
    }
}
