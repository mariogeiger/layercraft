//! Seams that melt away. Where a loop starts at a corner, the corner hides its seam. Where it
//! starts as smooth as anywhere, no place hides it: it is not placed there but spread.
//!
//! Over the loop's first `ℓ` the bead grows from nothing to its whole slab, the nozzle climbing
//! with it to the layer's top; once round, it goes on for `ℓ` more over that wedge, level, thinning
//! to nothing. At the share `t` of the way the first wedge takes `t` of the slab and the second
//! `1 − t`: together they lay what the loop does everywhere, and nothing starts or stops there but
//! a bead with no thickness.
//!
//! On its first wedge the nozzle runs under the layer's top, where its face would plough what lies
//! beside it. So such a loop is laid before those it touches (`nest`), which it may be only if it
//! needs none of them to lean on: its middle rests on the layer below all round. A loop keeps its
//! seam where the face, wide and level, has no room to start low: on a bent layer or over one, and
//! with a bead already laid within its reach.

use crate::crossing::{Laid, Segment, segments};
use crate::seam::starts_at_a_corner;
use crate::{Climb, Path, PathParams, PathPass, Role, Station};
use layercraft_geom::{distance, edges, segment_distance};
use serde::{Deserialize, Serialize};

/// How seams melt; a length of 0 leaves them all as they are.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct Melt {
    /// How long the wedges are, in mm. A loop melts that is at least two of them long.
    pub length: f64,
    /// How far from another bead's centre line the nozzle's face clears its bead, in mm.
    pub clear: f64,
}

/// The height the nozzle starts at above the layer below, as a share of the layer's: lower, it
/// would touch, and nothing could leave it.
const FOOT: f64 = 0.1;

/// The most of its width a bead may hang over air and still have its middle on what lies below.
const RESTING: f64 = 0.5;

/// Whether the loop `path` may melt its seam, on a level layer over a level one, if nothing lies
/// beside it.
pub(crate) fn melts(path: &Path, p: &PathParams) -> bool {
    path.role == Role::OUTER_WALL
        && path.closed
        && p.melt.length > 0.0
        && edges(&path.points).map(|(a, b)| distance(a, b)).sum::<f64>() >= 2.0 * p.melt.length
        && path.overhang.iter().all(|hangs| *hangs <= RESTING)
        && !starts_at_a_corner(&path.points, path.width, p.resolution)
}

/// Melts the seams of `passes`, their beads in printing order.
pub(crate) fn melt(passes: &mut [PathPass], p: &PathParams) {
    let mut level_below = false;
    for layer in passes.chunk_by_mut(|a, b| a.index == b.index) {
        let level = layer.iter().all(|pass| pass.warp.is_zero());
        let may = |pass: &PathPass, path: &Path| pass.climb == Climb::Level && melts(path, p);
        if level && level_below && layer.iter().any(|pass| pass.paths.iter().any(|path| may(pass, path))) {
            melt_layer(layer, p, may);
        }
        level_below = level;
    }
}

/// Melts the seams of a layer's loops that `may`, and marks anew the moves that cross a bead: a
/// melted loop ends farther on than it began.
fn melt_layer(layer: &mut [PathPass], p: &PathParams, may: impl Fn(&PathPass, &Path) -> bool) {
    let heights = || layer.iter().flat_map(|q| &q.paths).flat_map(|q| &q.points).map(|q| q[1]);
    let (low, high) = heights().fold((f64::MAX, f64::MIN), |(lo, hi), y| (lo.min(y), hi.max(y)));
    let mut laid = Laid::new(low, high, heights().count());
    for pass in layer {
        laid.lift();
        let height = pass.height;
        for k in 0..pass.paths.len() {
            let melted = pass
                .paths
                .get(k)
                .filter(|path| may(pass, path) && clear(path, &laid, p.melt))
                .and_then(|path| melted(path, height, p.melt.length));
            let Some(path) = pass.paths.get_mut(k) else { continue };
            if let Some(melted) = melted {
                *path = melted;
            }
            laid.lay(path);
        }
    }
}

/// Whether the nozzle's face passes no bead of `laid` over the loop's first wedge.
fn clear(path: &Path, laid: &Laid, melt: Melt) -> bool {
    let apart = |(a, b): Segment, (c, d): Segment| {
        segment_distance(a, c, d)
            .min(segment_distance(b, c, d))
            .min(segment_distance(c, a, b))
            .min(segment_distance(d, a, b))
    };
    let mut s = 0.0;
    segments(path)
        .into_iter()
        .take_while(|(a, b)| {
            let starts = s;
            s += distance(*a, *b);
            starts < melt.length
        })
        .all(|one| laid.near(one, melt.clear).all(|other| apart(one, other) >= melt.clear))
}

/// The loop as one open bead, once round and on over its first `length`.
fn melted(path: &Path, height: f64, length: f64) -> Option<Path> {
    let n = path.points.len();
    let around: f64 = edges(&path.points).map(|(a, b)| distance(a, b)).sum();
    let end = around + length;
    let width = |i: usize| path.stations.get(i % n).map_or(path.width, |s| s.width);
    let station = |s: f64, width: f64| {
        let grown = (s / length).min(1.0);
        let slab = if s <= around { grown } else { ((end - s) / length).max(0.0) };
        Station { width, drop: (1.0 - FOOT) * (1.0 - grown) * height, slab }
    };
    let mut points = vec![*path.points.first()?];
    let (mut stations, mut overhang) = (vec![station(0.0, width(0))], Vec::new());
    let mut s = 0.0;
    // The loop's segments, and those of its first wedge again.
    for (i, (a, b)) in edges(&path.points).chain(edges(&path.points)).enumerate() {
        // Once round exactly, whatever the sum's rounding.
        s = if i == n { around } else { s };
        let long = distance(a, b);
        // Where the bead stops growing, and where it ends, it takes a point of its own.
        let marks = [length, end].into_iter().filter(|m| s < *m && *m < s + long);
        for at in marks.chain([s + long]).filter(|at| *at <= end && long > 0.0) {
            let t = (at - s) / long;
            let mix = |x: f64, y: f64| x + t * (y - x);
            points.push(if t < 1.0 { [mix(a[0], b[0]), mix(a[1], b[1])] } else { b });
            stations.push(station(at, mix(width(i), width(i + 1))));
            overhang.push(path.overhang.get(i % n).copied().unwrap_or(0.0));
        }
        s += long;
        if s >= end {
            break;
        }
    }
    if path.overhang.is_empty() {
        overhang.clear();
    }
    let travel_crosses = path.travel_crosses;
    Some(Path { travel_crosses, stations, overhang, ..Path::new(path.role, path.width, false, points) })
}
