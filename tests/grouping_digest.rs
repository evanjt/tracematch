//! Grouping output identity and pair-comparison cost over invented rides.
//!
//! Scenario: rides repeat a few corridors and loops, some reversed, some with
//! the same two ends as a corridor but a different middle. Grouping is run in
//! full and as a 90/10 incremental step.
//! Expected behaviour: the digest of every group id, representative, member,
//! bounds bit, match-percentage bit and direction equals the recorded value,
//! and the number of `compare_prepared_routes` calls stays under its ceiling.

use tracematch::matching::compare_prepared_calls;
use tracematch::{
    Direction, GpsPoint, GroupingResult, MatchConfig, RouteGroup, RouteSignature,
    group_incremental_with_matches, group_signatures_parallel_with_matches,
    group_signatures_with_matches,
};

struct Lcg(u64);

impl Lcg {
    fn next(&mut self) -> f64 {
        self.0 = self
            .0
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        ((self.0 >> 11) as f64) / ((1u64 << 53) as f64)
    }
}

const ORIGIN: (f64, f64) = (46.2, 7.3);
const M: f64 = 1.0 / 111_320.0;

fn at(east: f64, north: f64) -> (f64, f64) {
    (
        ORIGIN.0 + north * M,
        ORIGIN.1 + east * M / ORIGIN.0.to_radians().cos(),
    )
}

/// A path through `waypoints`, sampled about every 15 m.
fn densify(waypoints: &[(f64, f64)]) -> Vec<(f64, f64)> {
    let mut out = Vec::new();
    for w in waypoints.windows(2) {
        let len = ((w[1].0 - w[0].0).powi(2) + (w[1].1 - w[0].1).powi(2)).sqrt();
        let steps = (len / 15.0).ceil().max(1.0) as usize;
        for s in 0..steps {
            let t = s as f64 / steps as f64;
            out.push((
                w[0].0 + (w[1].0 - w[0].0) * t,
                w[0].1 + (w[1].1 - w[0].1) * t,
            ));
        }
    }
    out.push(*waypoints.last().unwrap());
    out
}

fn corridor(k: usize, bulge: f64) -> Vec<(f64, f64)> {
    let x0 = k as f64 * 700.0;
    let mid = 1500.0 + (k as f64) * 120.0;
    densify(&[
        (x0, 0.0),
        (x0 + bulge, mid),
        (x0 + 200.0, mid * 2.0),
        (x0 + 100.0, mid * 3.0),
    ])
}

fn circle(k: usize) -> Vec<(f64, f64)> {
    let (cx, cy, r) = (-3000.0 - k as f64 * 900.0, 1000.0, 450.0 + k as f64 * 60.0);
    let n = 64;
    let pts: Vec<(f64, f64)> = (0..=n)
        .map(|i| {
            let a = i as f64 / n as f64 * std::f64::consts::TAU;
            (cx + r * a.cos(), cy + r * a.sin())
        })
        .collect();
    densify(&pts)
}

fn ride(
    id: &str,
    path: &[(f64, f64)],
    rng: &mut Lcg,
    reverse: bool,
    rotate: usize,
) -> RouteSignature {
    let mut p: Vec<(f64, f64)> = path.to_vec();
    if rotate > 0 {
        p.pop();
        let r = rotate % p.len();
        p.rotate_left(r);
        let first = p[0];
        p.push(first);
    }
    if reverse {
        p.reverse();
    }
    let points: Vec<GpsPoint> = p
        .iter()
        .map(|&(e, n)| {
            let (lat, lon) = at(e + (rng.next() - 0.5) * 12.0, n + (rng.next() - 0.5) * 12.0);
            GpsPoint::new(lat, lon)
        })
        .collect();
    RouteSignature::from_points(id, &points, &MatchConfig::default()).expect("signature")
}

fn rides() -> Vec<RouteSignature> {
    let mut rng = Lcg(0x5eed);
    let mut out = Vec::new();
    for k in 0..5 {
        for r in 0..8 {
            out.push(ride(
                &format!("c{k}_{r:02}"),
                &corridor(k, 0.0),
                &mut rng,
                r % 3 == 2,
                0,
            ));
        }
        for r in 0..3 {
            out.push(ride(
                &format!("c{k}_detour_{r}"),
                &corridor(k, 450.0),
                &mut rng,
                r % 2 == 1,
                0,
            ));
        }
    }
    for k in 0..3 {
        for r in 0..6 {
            out.push(ride(
                &format!("l{k}_{r:02}"),
                &circle(k),
                &mut rng,
                r % 2 == 1,
                r * 17,
            ));
        }
    }
    out
}

struct Digest(u64);

impl Digest {
    fn bytes(&mut self, b: &[u8]) {
        for &x in b {
            self.0 = (self.0 ^ u64::from(x)).wrapping_mul(0x100000001b3);
        }
    }
    fn text(&mut self, s: &str) {
        self.bytes(s.as_bytes());
        self.bytes(&[0xff]);
    }
    fn bits(&mut self, v: f64) {
        self.bytes(&v.to_bits().to_le_bytes());
    }
}

fn digest(result: &GroupingResult) -> u64 {
    let mut d = Digest(0xcbf29ce484222325);
    let mut groups: Vec<&RouteGroup> = result.groups.iter().collect();
    groups.sort_by(|a, b| a.group_id.cmp(&b.group_id));
    for g in groups {
        d.text(&g.group_id);
        d.text(&g.representative_id);
        let mut ids: Vec<&String> = g.activity_ids.iter().collect();
        ids.sort();
        for id in ids {
            d.text(id);
        }
        if let Some(b) = &g.bounds {
            for v in [b.min_lat, b.max_lat, b.min_lng, b.max_lng] {
                d.bits(v);
            }
        }
        let mut matches: Vec<_> = result
            .activity_matches
            .get(&g.group_id)
            .map(|m| m.iter().collect())
            .unwrap_or_default();
        matches.sort_by(|a, b| a.activity_id.cmp(&b.activity_id));
        for m in matches {
            d.text(&m.activity_id);
            d.bits(m.match_percentage);
            d.bytes(&[match m.direction {
                Direction::Same => 0,
                Direction::Reverse => 1,
                Direction::Partial => 2,
            }]);
        }
    }
    d.0
}

#[test]
fn grouping_digest_and_comparison_count() {
    let config = MatchConfig::default();
    let all = rides();
    let split = all.len() * 9 / 10;
    let (old, new) = all.split_at(split);

    let before = compare_prepared_calls();
    let sequential = group_signatures_with_matches(&all, &config);
    let parallel = group_signatures_parallel_with_matches(&all, &config);
    let base = group_signatures_parallel_with_matches(old, &config);
    let incremental = group_incremental_with_matches(new, &base.groups, old, &config);
    let calls = compare_prepared_calls() - before;

    let digests = [digest(&sequential), digest(&parallel), digest(&incremental)];
    println!("groups {}", sequential.groups.len());
    println!("digests {digests:016x?} calls {calls}");
    assert_eq!(digests, EXPECTED_DIGESTS);
    assert!(
        calls <= MAX_COMPARE_CALLS,
        "{calls} comparisons, ceiling {MAX_COMPARE_CALLS}"
    );
}

const EXPECTED_DIGESTS: [u64; 3] = [0x42dc9066c725ee16, 0x42dc9066c725ee16, 0x6e440a0abc5d8205];
const MAX_COMPARE_CALLS: u64 = 850;
