//! The loops of an island's walls, in nests: the loops whose beads touch one another from wall to
//! wall, as a hole's loops, one round the other. A loop leans on the loops one wall further in,
//! so it is laid after those it touches, unless it needs none of them; between nests nothing holds, and each is laid whole
//! before the nozzle goes on to the next.

use crate::Path;
use crate::crossing::{Segment, segments};
use layercraft_geom::{Point, segment_distance};

/// The loops of one nest, wall by wall, the innermost first.
pub struct Nest {
    pub walls: Vec<Vec<Path>>,
}

impl Nest {
    /// Where the nest is found: the start of its outermost loop, which its other loops' follow.
    pub fn start(&self) -> Point {
        let outermost = self.walls.iter().rev().flatten().next();
        outermost.and_then(|p| p.points.first()).copied().unwrap_or([0.0, 0.0])
    }

    /// The nest's walls in the order they are laid: the loops that `comes_first` says, which lean
    /// on no other, then the rest, the innermost first.
    pub fn laid_first(self, comes_first: &dyn Fn(&Path) -> bool) -> Vec<Vec<Path>> {
        let (first, rest): (Vec<_>, Vec<_>) = self
            .walls
            .into_iter()
            .map(|wall| wall.into_iter().partition::<Vec<Path>, _>(|path| comes_first(path)))
            .unzip();
        first.into_iter().chain(rest).collect()
    }
}

/// A loop's segments and the box round them.
struct Loop {
    depth: usize,
    width: f64,
    segments: Vec<Segment>,
    low: Point,
    high: Point,
}

impl Loop {
    fn new(depth: usize, path: &Path) -> Loop {
        let fold = |of: fn(f64, f64) -> f64, from: f64| {
            path.points.iter().fold([from; 2], |[x, y], p| [of(x, p[0]), of(y, p[1])])
        };
        let (low, high) = (fold(f64::min, f64::INFINITY), fold(f64::max, f64::NEG_INFINITY));
        Loop { depth, width: path.width, segments: segments(path), low, high }
    }

    /// Whether the beads of two loops, which do not cross, touch: whether an end of a segment of
    /// one lies within their widths' mean of the other.
    fn touches(&self, other: &Loop) -> bool {
        let reach = (self.width + other.width) / 2.0;
        let apart = |k: usize| {
            let (a, b) = (self.low.get(k).zip(other.high.get(k)), other.low.get(k).zip(self.high.get(k)));
            [a, b].into_iter().flatten().any(|(low, high)| low - high > reach)
        };
        let near = |one: &Loop, two: &Loop| one.segments.iter().any(|&(p, _)| two.holds_within(p, reach));
        !apart(0) && !apart(1) && (near(self, other) || near(other, self))
    }

    /// Whether `p` lies within `reach` of the loop.
    fn holds_within(&self, p: Point, reach: f64) -> bool {
        let boxed = p
            .iter()
            .zip(self.low.iter().zip(&self.high))
            .all(|(x, (lo, hi))| lo - reach <= *x && *x <= hi + reach);
        boxed && self.segments.iter().any(|&(a, b)| segment_distance(p, a, b) <= reach)
    }
}

/// The nests of the loops `walls`, each with its wall's depth, 0 for the outer one.
pub fn nests(walls: Vec<(usize, Path)>) -> Vec<Nest> {
    let loops: Vec<Loop> = walls.iter().map(|(k, path)| Loop::new(*k, path)).collect();
    // The nest of each loop, named by one of its loops.
    let mut nest: Vec<usize> = (0..loops.len()).collect();
    for (i, one) in loops.iter().enumerate() {
        for (j, two) in loops.iter().enumerate().filter(|(_, two)| two.depth == one.depth + 1) {
            let (Some(&a), Some(&b)) = (nest.get(i), nest.get(j)) else { continue };
            if a != b && one.touches(two) {
                nest.iter_mut().filter(|n| **n == b).for_each(|n| *n = a);
            }
        }
    }
    let deepest = loops.iter().map(|l| l.depth).max().unwrap_or(0);
    let mut nests: Vec<(usize, Nest)> = Vec::new();
    for ((depth, path), name) in walls.into_iter().zip(nest) {
        let at = nests.iter().position(|(n, _)| *n == name).unwrap_or_else(|| {
            nests.push((name, Nest { walls: vec![Vec::new(); deepest + 1] }));
            nests.len() - 1
        });
        if let Some(wall) = nests.get_mut(at).and_then(|(_, n)| n.walls.get_mut(deepest - depth)) {
            wall.push(path);
        }
    }
    nests.into_iter().map(|(_, nest)| nest).collect()
}
