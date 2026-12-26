//! The evidence cache and the incremental fold that keeps it current.

use super::*;

/// On-disk layout version of [`SectionEvidenceCache`]. Bump when the stored
/// per-cluster shape changes so a persisted blob from an older build is
/// recognised as stale and the engine cold-rebatches instead of trusting it.
// 4: the lift-candidate memo is keyed by track and stream, not track alone,
// so a cache written before that carries entries a timed fold must not read.
// 5: an interned cell-set number is never reissued after a sweep, so a cache
// written before that can hold entries filed under a number that now names
// another set.
const EVIDENCE_CACHE_VERSION: u32 = 5;

/// The work a cache's folds have done, counted rather than timed.
#[cfg(feature = "counters")]
#[doc(hidden)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct FoldWork {
    /// Clusters recomputed.
    pub recomputes: usize,
    /// Member tracks fed to those recomputes.
    pub members: usize,
    /// Matcher calls the descent rescue made.
    pub rescue_matches: usize,
    /// Point-distance tests the render's minority runs made.
    pub render_tests: usize,
    /// Member tracks whose passes were counted over an emitted line to read
    /// their rows' direction.
    pub direction_tracks: usize,
}

/// Persisted per-(sport, geo-cluster) evidence backing
/// [`detect_fold`]. The engine holds one across
/// folds and (in a later phase) persists it as a blob; this layer only defines
/// the type and keeps it warm in memory.
///
/// Per cluster it stores the member set with per-member bounding boxes (for
/// routing a new activity and detecting a bridge) and the cluster's last-emitted
/// catalogue, reused verbatim whenever an add does not touch that cluster. No
/// grid is persisted: a touched cluster is rebuilt from the pool on demand.
/// `version` guards the blob: a decode that finds a different version must
/// discard and cold-rebatch.
#[derive(Clone, Serialize, Deserialize)]
pub struct SectionEvidenceCache {
    version: u32,
    /// One bucket per sport; each holds that sport's geographically disjoint
    /// clusters. Sport is a bucketing key here only, never part of a section's
    /// identity (that is the engine's concern).
    pub(super) sports: HashMap<String, Vec<ClusterEvidence>>,
    /// Memoised pure leaves of the per-cluster pipeline (see [`LeafMemos`]).
    #[serde(default)]
    pub(super) leaves: LeafMemos,
}

/// What the descent rescue knows about one lift candidate span: the member
/// that came down it straight, if one has, and the sorted members tested and
/// found not to. The verdict stands while its rescuer is among the members
/// being rebuilt; otherwise the span is tested against every present member
/// outside `cleared`, which is the cold verdict because the test is pure per
/// pair.
#[derive(Clone, Default, Serialize, Deserialize)]
pub(super) struct RescueVerdict {
    pub(super) rescuer: Option<u32>,
    pub(super) cleared: Vec<u32>,
}

/// Rescue verdicts by (interned track, span start, span end).
pub(super) type RescueMemo = HashMap<(u32, usize, usize), RescueVerdict>;

impl Default for SectionEvidenceCache {
    fn default() -> Self {
        Self {
            version: EVIDENCE_CACHE_VERSION,
            sports: HashMap::new(),
            leaves: LeafMemos::default(),
        }
    }
}

impl SectionEvidenceCache {
    /// A fresh, empty cache at the current layout version.
    pub fn new() -> Self {
        Self::default()
    }

    /// True when the blob's layout matches this build. A mismatch means the
    /// persisted grid cannot be trusted and the caller should cold-rebatch.
    pub fn is_current(&self) -> bool {
        self.version == EVIDENCE_CACHE_VERSION
    }

    /// Clusters whose membership changed since they were last cut: the
    /// work a fold over this cache still owes, zero after a completed fold.
    pub fn dirty_clusters(&self) -> usize {
        self.sports
            .values()
            .map(|cs| cs.iter().filter(|c| c.dirty).count())
            .sum()
    }

    /// Member ids of every cluster that owes a cut, buckets in name order: the
    /// tracks a fold reads whatever it routes, so a caller planning its pool
    /// with [`pool_for_fold`] adds these. A removal leaves the cluster it took
    /// an activity from owing one.
    pub fn dirty_member_ids(&self) -> Vec<String> {
        let mut sports: Vec<&String> = self.sports.keys().collect();
        sports.sort_unstable();
        sports
            .into_iter()
            .flat_map(|s| self.sports[s].iter())
            .filter(|c| c.dirty)
            .flat_map(|c| c.member_ids.iter().cloned())
            .collect()
    }

    /// Member ids of the clusters recomputed since the last resolve step: what
    /// a fold's resolve reads beside the ids it routed. A checkpoint carries
    /// the mark, so a resumed fold reads the clusters its interrupted run cut.
    #[doc(hidden)]
    pub fn resolve_pending_members(&self) -> Vec<String> {
        let mut sports: Vec<&String> = self.sports.keys().collect();
        sports.sort_unstable();
        sports
            .into_iter()
            .flat_map(|s| self.sports[s].iter())
            .filter(|c| c.awaiting_resolve)
            .flat_map(|c| c.member_ids.iter().cloned())
            .collect()
    }

    /// The cache without its memos or grids: what a checkpoint persists
    /// mid-fold, small enough to write after every cluster. A fold resumed
    /// from it cuts exactly the clusters still marked dirty and rebuilds the
    /// memos as it goes.
    pub fn checkpoint(&self) -> SectionEvidenceCache {
        SectionEvidenceCache {
            version: self.version,
            sports: self
                .sports
                .iter()
                .map(|(sport, clusters)| {
                    (
                        sport.clone(),
                        clusters
                            .iter()
                            .map(|c| ClusterEvidence {
                                member_ids: c.member_ids.clone(),
                                member_bboxes: c.member_bboxes.clone(),
                                union_bbox: c.union_bbox,
                                ref_lat: c.ref_lat,
                                ref_lat_current: c.ref_lat_current,
                                sections: c.sections.clone(),
                                grid: None,
                                dirty: c.dirty,
                                awaiting_resolve: c.awaiting_resolve,
                            })
                            .collect(),
                    )
                })
                .collect(),
            leaves: LeafMemos::default(),
        }
    }

    /// Every work counter the folds into this cache have advanced, read
    /// together so a gate compares counts rather than clocks.
    #[cfg(feature = "counters")]
    #[doc(hidden)]
    pub fn fold_work(&self) -> FoldWork {
        let l = &self.leaves;
        FoldWork {
            recomputes: l.recompute_work.0,
            members: l.recompute_work.1,
            rescue_matches: l.rescue_matches,
            render_tests: l.render_tests,
            direction_tracks: l.passes.counted,
        }
    }

    /// `(clusters recomputed, member tracks they held)` summed over every fold
    /// into this cache, for the cost gates.
    #[cfg(feature = "counters")]
    #[doc(hidden)]
    pub fn recompute_work(&self) -> (usize, usize) {
        let w = self.fold_work();
        (w.recomputes, w.members)
    }

    /// Point-distance tests the render's minority runs made over every fold
    /// into this cache, for the cost gates.
    #[cfg(feature = "counters")]
    #[doc(hidden)]
    pub fn render_tests(&self) -> usize {
        self.fold_work().render_tests
    }

    /// Entry count of each leaf memo a persist could carry, by field name,
    /// for the tests that pin which of them it does.
    #[cfg(feature = "synthetic")]
    #[doc(hidden)]
    pub fn memo_counts(&self) -> std::collections::BTreeMap<&'static str, usize> {
        let l = &self.leaves;
        [
            ("lift_candidates", l.lift_candidates.len()),
            ("rescues", l.rescues.len()),
            ("cell_sets", l.cell_sets.len()),
            ("footprints", l.footprints.len()),
            ("node_sets", l.node_sets.len()),
            ("node_portions", l.node_portions.len()),
            ("coverage", l.coverage.len()),
            ("unify", l.unify.len()),
            ("track_ids", l.track_ids.len()),
            ("defaults", l.defaults.len()),
            ("support_cells", l.support_cells.len()),
            ("end_clips", l.end_clips.len()),
            ("agreements", l.agreements.len()),
            ("pens", l.pens.len()),
            ("track_portions", l.track_portions.len()),
            ("consensus", l.consensus.len()),
            ("render", l.render.len()),
            ("drawn", l.drawn.len()),
            ("track_bounds", l.track_bounds.len()),
        ]
        .into_iter()
        .collect()
    }

    /// The cache as a build that also persisted the memos a restart rebuilds
    /// cheaply wrote it, for the tests that open a row such a build left.
    #[cfg(feature = "synthetic")]
    #[doc(hidden)]
    pub fn with_rebuildable_memos(&self) -> impl Serialize + '_ {
        #[derive(Serialize)]
        struct Cache<'a> {
            version: u32,
            sports: &'a HashMap<String, Vec<ClusterEvidence>>,
            leaves: Leaves<'a>,
        }
        #[derive(Serialize)]
        struct Leaves<'a> {
            #[serde(flatten)]
            persisted: &'a LeafMemos,
            cell_sets: &'a Interned<Vec<(Cell, bool)>>,
            track_portions: &'a HashMap<TrackPortionKey, Vec<(usize, usize, f64)>>,
            support_cells: &'a HashMap<SupportKey, Vec<Cell>>,
        }
        Cache {
            version: self.version,
            sports: &self.sports,
            leaves: Leaves {
                persisted: &self.leaves,
                cell_sets: &self.leaves.cell_sets,
                track_portions: &self.leaves.track_portions,
                support_cells: &self.leaves.support_cells,
            },
        }
    }

    /// Per-cluster `(sport, members, ref_lat, sections)` snapshot, for tests
    /// and diagnostics.
    #[doc(hidden)]
    pub fn debug_summary(&self) -> Vec<(String, usize, f64, usize)> {
        let mut sports: Vec<&String> = self.sports.keys().collect();
        sports.sort_unstable();
        let mut out = Vec::new();
        for s in sports {
            for c in &self.sports[s] {
                out.push((s.clone(), c.member_ids.len(), c.ref_lat, c.sections.len()));
            }
        }
        out
    }

    /// Take one activity out of the cache, as if it had never been folded:
    /// it left the library, or its track or clock was replaced and it will
    /// be folded again as new.
    ///
    /// The cluster that held it keeps the members left, split into the
    /// clusters their bounds still connect, each marked dirty, so the next
    /// fold cuts exactly those members again: what a cold detect of the
    /// library without the activity cuts on that ground. Every other cluster
    /// keeps its cut. The memos that name the activity go with it, and its
    /// interned number is retired, so the id stored again is a new track to
    /// every memo rather than a hit on the old one's points.
    ///
    /// A cluster left with no member, no sections and no cut owed is dropped.
    /// One that had sections, or already owed a cut, stays, empty and dirty,
    /// so the next fold still runs and takes out of the catalogue what the
    /// cluster last gave it; that fold drops it. An earlier removal from the
    /// same cluster is what leaves it owing a cut with its sections gone.
    ///
    /// Returns whether a cluster held the activity.
    pub fn remove_activity(&mut self, id: &str) -> bool {
        self.leaves.forget_track(id);
        let mut held = false;
        // Each bucket is changed on its own, so the order they are visited in
        // does not matter.
        #[allow(clippy::iter_over_hash_type)]
        for clusters in self.sports.values_mut() {
            let Some(at) = clusters
                .iter()
                .position(|c| c.member_ids.iter().any(|m| m == id))
            else {
                continue;
            };
            held = true;
            let mut cluster = clusters.remove(at);
            let owes_fold = !cluster.sections.is_empty() || cluster.dirty;
            cluster.retain_members(|m| m != id);
            let mut parts = split_connected(&cluster, CLUSTER_GAP_M);
            if parts.is_empty() && owes_fold {
                let mut emptied = ClusterEvidence::empty();
                emptied.dirty = true;
                parts.push(emptied);
            }
            for (k, part) in parts.into_iter().enumerate() {
                clusters.insert(at + k, part);
            }
        }
        held
    }
}

/// The members of `cluster` regrouped into the clusters their padded bounds
/// connect, by the relation [`geo_clusters`] and routing both use. Each part
/// keeps its members in the order the cluster held them, and is marked dirty
/// with no grid and no sections, so the next fold cuts it from its members.
fn split_connected(cluster: &ClusterEvidence, gap_m: f64) -> Vec<ClusterEvidence> {
    let n = cluster.member_ids.len();
    let padded: Vec<Bbox> = cluster
        .member_bboxes
        .iter()
        .map(|&b| pad_bbox(b, gap_m))
        .collect();
    let mut uf: crate::union_find::UnionFind<usize> = crate::union_find::UnionFind::new();
    for i in 0..n {
        uf.make_set(i);
    }
    for i in 0..n {
        for j in (i + 1)..n {
            if boxes_overlap(padded[i], padded[j]) {
                uf.union(&i, &j);
            }
        }
    }
    let mut part_of: HashMap<usize, usize> = HashMap::new();
    let mut parts: Vec<ClusterEvidence> = Vec::new();
    for i in 0..n {
        let root = uf.find(&i);
        let at = *part_of.entry(root).or_insert_with(|| {
            parts.push(ClusterEvidence::empty());
            parts.len() - 1
        });
        parts[at].push_member(&cluster.member_ids[i], cluster.member_bboxes[i]);
    }
    parts
}

#[allow(clippy::too_many_arguments)]
pub(super) fn fold_by_sport(
    cache: &mut SectionEvidenceCache,
    existing: &[FrequentSection],
    pool: PoolView,
    new_activity_ids: &[&str],
    seconds: &[&[u32]],
    sport_types: &HashMap<String, String>,
    start_epochs: &HashMap<String, i64>,
    config: &SectionConfig,
    policy: &SectionUpdatePolicy,
    observe: &mut dyn FnMut(usize, usize, &SectionEvidenceCache) -> ControlFlow<()>,
) -> Result<IncrementalResult, FoldStopped> {
    let tun = Tunables::DEFAULT;
    let cell_size = cluster_cell_size(config);

    // Pool lookup: id → (points, seconds). Empty slice when a stream is absent,
    // mirroring how the batch reads a missing `seconds` entry.
    let lookup: HashMap<&str, (TrackView, &[u32])> = pool
        .iter()
        .enumerate()
        .map(|(i, (id, pts))| {
            let secs: &[u32] = seconds.get(i).copied().unwrap_or(&[]);
            (id, (pts, secs))
        })
        .collect();

    // A cluster a removal emptied has nothing to cut. It was kept only so this
    // fold would run and take its sections out, which assembling without it
    // does.
    // Each bucket is pruned on its own, so the visiting order does not matter.
    #[allow(clippy::iter_over_hash_type)]
    for clusters in cache.sports.values_mut() {
        clusters.retain(|c| !c.member_ids.is_empty());
    }

    // Phase 1, ROUTE every new activity into its sport's clusters, marking each
    // touched cluster dirty. Routing stays per-id and ordered because routing a
    // later activity can bridge clusters an earlier one just formed. NO detection
    // runs here: only membership + bridges are updated.
    for &new_id in new_activity_ids {
        let Some((new_pts, _)) = lookup.get(new_id).copied() else {
            continue; // a named new id not present in the pool: nothing to route
        };
        let sport = sport_types
            .get(new_id)
            .map(|s| s.as_str())
            .unwrap_or("Unknown");
        route_only(cache, sport, new_id, new_pts, &tun);
    }

    // Phase 2, RECOMPUTE each touched cluster exactly ONCE, over its FINAL
    // membership. This is what makes a cold cache or a bulk window-expand O(sum
    // of touched clusters) = O(N), not the O(N²) of recomputing per new activity.
    // Recompute-once over the final membership equals the batch's per-cluster
    // detect, so `cached == batch` is preserved (the oracle guards it).
    let leaves = &mut cache.leaves;
    // Blunt cap sweeps: a full clear costs one cold rebuild and keeps every
    // hit exact. The intern table and its dependent keys clear together.
    if leaves.cell_sets.len() > MEMO_CELL_SETS_CAP
        || leaves.track_portions.len() > MEMO_TRACK_PORTIONS_CAP
    {
        leaves.cell_sets.clear();
        leaves.track_portions.clear();
        leaves.node_sets.clear();
        leaves.node_portions.clear();
        leaves.support_cells.clear();
        leaves.opportunities.clear();
    }
    if leaves.coverage.len() > MEMO_COVERAGE_CAP {
        leaves.coverage.clear();
    }
    if leaves.unify.len() > MEMO_UNIFY_CAP {
        leaves.unify.clear();
    }
    if leaves.support_cells.len() > MEMO_TRACK_PORTIONS_CAP {
        leaves.support_cells.clear();
    }
    if leaves.end_clips.len() > MEMO_UNIFY_CAP {
        leaves.end_clips.clear();
    }
    if leaves.agreements.len() > MEMO_UNIFY_CAP {
        leaves.agreements.clear();
    }
    if leaves.pens.len() > MEMO_TRACK_PORTIONS_CAP {
        leaves.pens.clear();
    }
    if leaves.consensus.len() > MEMO_CONSENSUS_CAP {
        leaves.consensus.clear();
    }
    leaves.medoid.sweep(MEMO_MEDOID_PAIRS_CAP);
    if leaves.render.len() > MEMO_RENDER_CAP {
        leaves.render.clear();
    }
    if leaves.drawn.len() > MEMO_DRAWN_CAP {
        leaves.drawn.clear();
    }
    leaves.supports.next_fold();
    leaves.passes.next_fold();
    let routed: HashSet<&str> = new_activity_ids.iter().copied().collect();
    if leaves
        .rescues
        .values()
        .map(|v| v.cleared.len() + 1)
        .sum::<usize>()
        > MEMO_RESCUE_IDS_CAP
    {
        leaves.rescues.clear();
    }
    // Each cluster is recomputed on its own. Boundary records are gathered
    // per sport in name order so the fold's report is order-free, each with
    // the cluster that cut it, whose section ids the assembly renumbers.
    let mut cut_records: Vec<((String, usize), Vec<BoundaryRecord>)> = Vec::new();
    let mut sport_names: Vec<String> = cache.sports.keys().cloned().collect();
    sport_names.sort_unstable();
    let total = cache.dirty_clusters();
    let mut done = 0usize;
    // Which clusters this call actually recomputed, since `dirty` is cleared as
    // each one finishes and the resolve step below needs to know afterwards.
    let mut recomputed: Vec<(String, usize)> = Vec::new();
    for sport in &sport_names {
        let n = cache.sports[sport].len();
        for ci in 0..n {
            if !cache.sports[sport][ci].dirty {
                continue;
            }
            recomputed.push((sport.clone(), ci));
            let records = recompute_cluster(
                &mut cache.sports.get_mut(sport).expect("sport just listed")[ci],
                sport,
                &lookup,
                config,
                cell_size,
                &tun,
                &mut cache.leaves,
                start_epochs,
                &routed,
            );
            cut_records.push(((sport.clone(), ci), records));
            let cluster = &mut cache.sports.get_mut(sport).expect("sport just listed")[ci];
            cluster.dirty = false;
            cluster.awaiting_resolve = true;
            done += 1;
            if observe(done, total, &*cache).is_break() {
                return Err(FoldStopped { done, total });
            }
        }
    }

    // Assemble the catalogue from every cluster, renumbering section ids
    // per-sport in SW-corner cluster order so they match the batch's scheme,
    // then resolve it against what the caller holds. The pairing inside
    // `resolve_fold` is bbox-gated, so the delta cost tracks the CHANGED
    // ground rather than the whole (growing) catalogue.
    let t_assemble = web_time::Instant::now();
    let (assembled, renamed) = assemble_catalogue(cache);
    let boundaries = cut_records
        .into_iter()
        .flat_map(|(cluster, mut records)| {
            let ids = renamed.get(&cluster);
            for r in &mut records {
                r.section_ids = r
                    .section_ids
                    .iter()
                    .filter_map(|id| ids?.get(id).cloned())
                    .collect();
            }
            records
        })
        .collect();
    phase!("assemble", t_assemble);
    // The resolve step reads the members of every cluster recomputed since the
    // last resolve, not only this call's: a fold resumed from a checkpoint finds
    // the clusters it cut before the checkpoint already clean, and `dirty` no
    // longer names them, so the mark that outlives the checkpoint does.
    // Built against the pool rather than filtered out of `lookup`, so a loader
    // that decodes on demand has a set to decode and not a map to shrink.
    let wanted = tracks_the_resolve_reads(
        new_activity_ids,
        sport_names
            .iter()
            .flat_map(|sport| cache.sports[sport].iter())
            .filter(|c| c.awaiting_resolve)
            .flat_map(|c| c.member_ids.iter().map(String::as_str)),
    );
    if std::env::var("TRACEMATCH_RESOLVE_SET_REPORT").is_ok() {
        eprintln!(
            "resolve set: {} of pool {} ({} clusters recomputed)",
            wanted.len(),
            pool.len(),
            recomputed.len()
        );
    }
    let resolve_tracks: HashMap<&str, (TrackView, &[u32])> = pool
        .iter()
        .enumerate()
        .filter(|(_, (id, _))| wanted.contains(id))
        .map(|(i, (id, pts))| {
            let secs: &[u32] = seconds.get(i).copied().unwrap_or(&[]);
            (id, (pts, secs))
        })
        .collect();
    let t_resolve = web_time::Instant::now();
    let out = resolve_fold(
        assembled,
        boundaries,
        existing,
        policy,
        config,
        &resolve_tracks,
        ResolveMemos {
            coverage: &mut cache.leaves.coverage,
            passes: &mut cache.leaves.passes,
        },
    );
    phase!("resolve", t_resolve);
    // Clearing a flag on every cluster does not depend on the order they are visited in.
    #[allow(clippy::iter_over_hash_type)]
    for clusters in cache.sports.values_mut() {
        for c in clusters.iter_mut() {
            c.awaiting_resolve = false;
        }
    }
    Ok(out)
}

/// Pad a raw bbox by half `gap_m`, exactly as [`geo_clusters`] does (longitude
/// scaled by the box's own mid-latitude cosine).
fn pad_bbox(bb: (f64, f64, f64, f64), gap_m: f64) -> (f64, f64, f64, f64) {
    let pad_lat = gap_m * 0.5 / M_PER_DEG_LAT;
    let mid = ((bb.0 + bb.1) * 0.5).to_radians();
    let pad_lng = gap_m * 0.5 / (M_PER_DEG_LNG_EQUATOR * mid.cos().abs().max(0.01));
    (
        bb.0 - pad_lat,
        bb.1 + pad_lat,
        bb.2 - pad_lng,
        bb.3 + pad_lng,
    )
}

/// Whether `other` lies within `reach_m` of `bbox`: `bbox` padded by the whole
/// reach on every side overlaps `other`. The light pool's rule, on the same
/// padding the cluster relation uses.
pub(super) fn bounds_within(
    bbox: (f64, f64, f64, f64),
    other: (f64, f64, f64, f64),
    reach_m: f64,
) -> bool {
    boxes_overlap(pad_bbox(bbox, 2.0 * reach_m), other)
}

/// Two padded boxes overlap: the [`geo_clusters`] union relation.
fn boxes_overlap(a: (f64, f64, f64, f64), b: (f64, f64, f64, f64)) -> bool {
    a.0 <= b.1 && b.0 <= a.1 && a.2 <= b.3 && b.2 <= a.3
}

/// Route a new activity into the cache's clusters (Phase 1): append it to the
/// single cluster it touches, seed a new singleton if it touches none, or bridge
/// (merge) the clusters it connects. Marks every touched cluster dirty and does
/// NOT recompute, the recompute pass does that once, after all routing.
/// The bboxes the routing relation compares, per cluster, and nothing else.
///
/// A caller that wants to know what routing WOULD do, before deciding which
/// tracks to load, needs these three fields and no track but the new one. It
/// must not clone the cache to get them: a cluster also carries its
/// last-emitted [`FrequentSection`]s with their polylines, so a clone copies the
/// whole catalogue to read three numbers.
pub struct ClusterFootprint {
    /// Member activity ids in arrival order, the set a recompute will read.
    pub member_ids: Vec<String>,
    /// Per-member raw bbox, parallel to `member_ids`.
    pub member_bboxes: Vec<(f64, f64, f64, f64)>,
    /// Union of the member bboxes, the O(1) pre-filter.
    pub union_bbox: (f64, f64, f64, f64),
}

/// Which clusters an activity's bbox routes into, decided and nothing changed.
///
/// This is the whole of `route_only`'s decision, lifted so it can be asked
/// rather than only done. The indices are into `clusters`, in ascending order:
/// none means a fresh cluster, one means a join, more than one means a bridge
/// that will merge them all.
///
/// **The `clusters` slice has to be the sport bucket the fold will use.** Under
/// [`SectionConfig::pool_sports`], which is the default, every track is
/// relabelled [`POOLED_SPORT`] before the cache is touched, so a caller that
/// looks up the activity's own sport finds an empty bucket, is told "a fresh
/// cluster", and concludes a detect needs one track when it needs the library.
/// That is an answer wrong in the direction that drops cached members from the
/// recompute.
pub fn clusters_touched_by(
    clusters: &[ClusterFootprint],
    new_bbox: (f64, f64, f64, f64),
    gap_m: f64,
) -> Vec<usize> {
    let new_padded = pad_bbox(new_bbox, gap_m);
    clusters
        .iter()
        .enumerate()
        .filter(|(_, c)| {
            // Union-bbox pre-filter rejects a far cluster in O(1); only a cluster
            // the activity might actually join pays the per-member scan.
            boxes_overlap(new_padded, pad_bbox(c.union_bbox, gap_m))
                && c.member_bboxes
                    .iter()
                    .any(|&m| boxes_overlap(new_padded, pad_bbox(m, gap_m)))
        })
        .map(|(i, _)| i)
        .collect()
}

/// The bbox of a track, for a caller planning a route without a cache.
pub fn bbox_of(points: &[GpsPoint]) -> (f64, f64, f64, f64) {
    crate::sections::portions::track_bounds(points)
}

/// The cluster gap the fold routes with, so a caller planning a pool pads the
/// same way rather than guessing.
pub const CLUSTER_GAP_M: f64 = Tunables::DEFAULT.cluster_gap_m;

/// The activities a fold has to be given, decided from the cache's footprints
/// before a single track is read.
///
/// Phase one routes on the new ids alone, phase two recomputes only a dirty
/// cluster and reads only that cluster's own `member_ids`, and phase three
/// tolerates an id it cannot find. So the honest pool is the new ids plus every
/// member of every cluster they route into, and everything else in the library
/// is a track loaded and decoded for nothing.
///
/// Answering **short** is the failure that matters: `recompute_cluster` indexes
/// its members with a hard lookup, so a member left out is a panic rather than
/// a worse catalogue. Each new id is routed independently and the results
/// unioned, which is a safe superset: a cluster a new id creates holds only
/// that id, and a bridge routes into every cluster it bridges.
///
/// An empty `clusters` is a cold cache, where the answer is the new ids, which
/// on a cold cache is the whole pool. That is the shape that makes a restart
/// self-heal.
pub fn pool_for_fold(
    clusters: &[ClusterFootprint],
    new: &[(String, Bbox)],
) -> std::collections::BTreeSet<String> {
    // Ordered, not hashed: a detection input is ordered so the output cannot
    // depend on which way a hash happened to fall.
    let mut pool: std::collections::BTreeSet<String> = std::collections::BTreeSet::new();
    for (id, bbox) in new {
        pool.insert(id.clone());
        for index in clusters_touched_by(clusters, *bbox, CLUSTER_GAP_M) {
            pool.extend(clusters[index].member_ids.iter().cloned());
        }
    }
    pool
}

/// The latitude a whole cluster projects at, from its member tracks: the
/// expression the detector's own grid build uses, so a caller never restates
/// it. A caller that detects over a pool narrower than the cluster passes this
/// to [`DetectInput::with_projection_lat`], and the pool cuts on the cluster's
/// grid.
pub fn cluster_projection_lat<'a, T: Into<TrackView<'a>>>(
    members: impl IntoIterator<Item = T>,
    tun: &Tunables,
) -> f64 {
    super::mean_projection_lat(members.into_iter().map(Into::into), tun)
}

impl SectionEvidenceCache {
    /// The routing footprints of one sport bucket, in cluster order.
    ///
    /// Empty for a sport the cache has never seen, which is the honest answer:
    /// the first activity of a sport routes into a cluster that does not exist
    /// yet. Pass [`POOLED_SPORT`] under `pool_sports`.
    pub fn cluster_footprints(&self, sport: &str) -> Vec<ClusterFootprint> {
        self.sports
            .get(sport)
            .map(|clusters| {
                clusters
                    .iter()
                    .map(|c| ClusterFootprint {
                        member_ids: c.member_ids.clone(),
                        member_bboxes: c.member_bboxes.clone(),
                        union_bbox: c.union_bbox,
                    })
                    .collect()
            })
            .unwrap_or_default()
    }
}

/// One cluster as the last fold left it, for a caller that routes an activity
/// and projects its pool without holding the cache.
///
/// `member_ids` is the set [`clusters_touched_by`] routes against once each
/// member's bounds are known. `projection_lat` is the latitude the cluster's
/// last recompute projected at, over the members it holds now: what
/// [`cluster_projection_lat`] gives over those members. `None` when the cluster
/// changed membership since it was cut, or the cache was written before the
/// latitude was kept, so the caller cannot know which grid the next run uses.
#[derive(Debug, Clone, PartialEq)]
pub struct ClusterProjection {
    /// The sport bucket, [`POOLED_SPORT`] under `pool_sports`.
    pub sport: String,
    /// Member activity ids in arrival order.
    pub member_ids: Vec<String>,
    /// The latitude the cluster projects at, if it is known.
    pub projection_lat: Option<f64>,
}

impl SectionEvidenceCache {
    /// Every cluster of every sport bucket, buckets in name order and clusters
    /// in cache order, so the same cache always reports the same list.
    pub fn cluster_projections(&self) -> Vec<ClusterProjection> {
        let mut sports: Vec<&String> = self.sports.keys().collect();
        sports.sort_unstable();
        sports
            .into_iter()
            .flat_map(|sport| {
                self.sports[sport].iter().map(move |c| ClusterProjection {
                    sport: sport.clone(),
                    member_ids: c.member_ids.clone(),
                    projection_lat: (c.ref_lat_current && !c.dirty).then_some(c.ref_lat),
                })
            })
            .collect()
    }
}

pub(super) fn route_only(
    cache: &mut SectionEvidenceCache,
    sport: &str,
    new_id: &str,
    new_pts: TrackView,
    tun: &Tunables,
) {
    let gap = tun.cluster_gap_m;
    let new_bbox = crate::sections::portions::track_bounds(new_pts);

    let clusters = cache.sports.entry(sport.to_string()).or_default();
    // The decision is `clusters_touched_by` and nothing else, so a caller that
    // asks it beforehand gets exactly what happens here.
    let footprints: Vec<ClusterFootprint> = clusters
        .iter()
        .map(|c| ClusterFootprint {
            member_ids: Vec::new(),
            member_bboxes: c.member_bboxes.clone(),
            union_bbox: c.union_bbox,
        })
        .collect();
    let touched = clusters_touched_by(&footprints, new_bbox, gap);

    match touched.as_slice() {
        [] => {
            let mut c = ClusterEvidence::empty();
            c.push_member(new_id, new_bbox);
            clusters.push(c);
        }
        [i] => {
            clusters[*i].push_member(new_id, new_bbox);
        }
        _ => bridge_only(clusters, &touched, new_id, new_bbox),
    }
}

/// Merge every cluster a bridging activity touches, plus the activity itself,
/// into one cluster (marked dirty). The connected-component result matches the
/// batch's [`geo_clusters`] union-find. Bounded by the merged size, and rare (a
/// genuinely new connecting route). The recompute pass rebuilds the union once.
fn bridge_only(
    clusters: &mut Vec<ClusterEvidence>,
    touched: &[usize],
    new_id: &str,
    new_bbox: (f64, f64, f64, f64),
) {
    // Remove touched clusters high-index first so earlier indices stay valid,
    // then restore ascending order so members keep their arrival sequence.
    let mut desc = touched.to_vec();
    desc.sort_unstable_by(|a, b| b.cmp(a));
    let mut removed: Vec<ClusterEvidence> = desc.iter().map(|&i| clusters.remove(i)).collect();
    removed.reverse();

    let mut merged = ClusterEvidence::empty();
    for c in removed {
        for (id, bbox) in c.member_ids.iter().zip(&c.member_bboxes) {
            merged.push_member(id, *bbox);
        }
    }
    merged.push_member(new_id, new_bbox);
    clusters.push(merged);
}

/// Rebuild one cluster's coverage grid over its current members and re-run
/// detection, storing the fresh catalogue. This is exactly the batch's
/// per-cluster computation (`build_coverage_grid` +
/// [`detect_for_cluster_with_grid`]), so the cluster's sections equal what the
/// batch would emit for it. Below `min_activities` the cluster emits nothing,
/// matching the batch's per-cluster gate.
#[allow(clippy::too_many_arguments)]
fn recompute_cluster(
    cluster: &mut ClusterEvidence,
    sport: &str,
    lookup: &HashMap<&str, (TrackView, &[u32])>,
    config: &SectionConfig,
    cell_size: f64,
    tun: &Tunables,
    leaves: &mut LeafMemos,
    starts: &HashMap<String, i64>,
    routed: &HashSet<&str>,
) -> Vec<BoundaryRecord> {
    #[cfg(feature = "counters")]
    {
        leaves.recompute_work.0 += 1;
        leaves.recompute_work.1 += cluster.member_ids.len();
    }
    cluster.retain_members(|id| lookup.contains_key(id));
    if cluster.member_ids.len() < config.min_activities as usize {
        cluster.sections.clear();
        // No grid is cut, so the latitude is the one the grid would take,
        // which is the cluster's answer when the next member joins it.
        cluster.ref_lat = super::mean_projection_lat(
            cluster.member_ids.iter().map(|id| lookup[id.as_str()].0),
            tun,
        );
        cluster.ref_lat_current = !cluster.member_ids.is_empty();
        return Vec::new();
    }

    let members = std::mem::take(&mut cluster.member_ids);
    let sport_tracks: Vec<(&str, TrackView)> = members
        .iter()
        .map(|id| (id.as_str(), lookup[id.as_str()].0))
        .collect();
    let sport_seconds: Vec<&[u32]> = members.iter().map(|id| lookup[id.as_str()].1).collect();

    let t_grid = web_time::Instant::now();
    let coverage = build_coverage_grid_from(
        cluster.grid.take(),
        &sport_tracks,
        &sport_seconds,
        cell_size,
        tun,
        leaves,
        None,
    );
    phase!("grid", t_grid);
    let ref_lat = coverage.ref_lat;
    let mut idx = 0usize;
    let mut records = Vec::new();
    let t_detect = web_time::Instant::now();
    let sections = detect_for_cluster_with_grid(
        sport,
        &sport_tracks,
        &coverage,
        cell_size,
        config,
        tun,
        &mut idx,
        &mut records,
        leaves,
        starts,
        routed,
    );

    phase!("detect", t_detect);
    cluster.member_ids = members;
    cluster.ref_lat = ref_lat;
    cluster.ref_lat_current = true;
    cluster.sections = sections;
    cluster.grid = Some(coverage);
    records
}
