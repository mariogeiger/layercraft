//! Where a closed bead starts and which way it runs, from the part's own geometry. A seam goes
//! to the concave corner nearest a reference point, else to the vertex nearest it; the first
//! layer of a solid has no seam below, and takes the point of its outline farthest along the
//! solid's frame. A loop of a mirrored part runs the other way. Nothing here names a plate
//! direction, so a part turned, moved or mirrored has its seams turned, moved or mirrored.

use crate::Path;
use layercraft_geom::{Frame, GRID_MM, Point, distance, edges, segment_distance};
use std::collections::HashMap;

/// The seams of each solid's islands on the last pass, which the next pass's seams follow. A
/// pass's seams are held back until `commit`, so that no island follows another of its own pass:
/// the order of a pass's islands comes from the clipper, not from the part.
#[derive(Default)]
pub(crate) struct Seams {
    last: HashMap<usize, Vec<Point>>,
    pending: HashMap<usize, Vec<Point>>,
}

impl Seams {
    /// The seam the island of `solid` with outer contour `outline` follows: that of the last
    /// pass nearest the outline, the one farthest along the solid's frame where several lie as
    /// near (to within `resolution`).
    pub fn follow(&self, solid: usize, outline: &[Point], frame: &Frame, resolution: f64) -> Option<Point> {
        let seams = self.last.get(&solid)?;
        let near = |p: &Point| distance_to_loop(outline, *p);
        let nearest = seams.iter().map(near).fold(f64::MAX, f64::min);
        let tied: Vec<Point> = seams.iter().filter(|p| near(p) <= nearest + resolution).copied().collect();
        Some(farthest_along(&tied, frame, resolution))
    }

    /// Notes the seam of an island of `solid` on this pass.
    pub fn keep(&mut self, solid: usize, seam: Point) {
        self.pending.entry(solid).or_default().push(seam);
    }

    /// Ends the pass: its seams are the ones the next follows.
    pub fn commit(&mut self) {
        self.last.extend(std::mem::take(&mut self.pending));
    }
}

/// How far `p` lies from the closed loop.
fn distance_to_loop(loop_: &[Point], p: Point) -> f64 {
    edges(loop_).map(|(a, b)| segment_distance(p, a, b)).fold(f64::MAX, f64::min)
}

fn at(loop_: &[Point], k: usize) -> Point {
    loop_.get(k % loop_.len().max(1)).copied().unwrap_or([0.0, 0.0])
}

/// The point at arc length `d` along the loop from vertex `k`, forward or backward.
fn along(loop_: &[Point], k: usize, d: f64, forward: bool) -> Point {
    let n = loop_.len();
    let mut here = at(loop_, k);
    let mut index = k;
    let mut left = d;
    for _ in 0..n {
        let next = if forward { index + 1 } else { index + n - 1 } % n;
        let to = at(loop_, next);
        let step = distance(here, to);
        if step >= left {
            let t = if step > 0.0 { left / step } else { 0.0 };
            return [here[0] + t * (to[0] - here[0]), here[1] + t * (to[1] - here[1])];
        }
        left -= step;
        here = to;
        index = next;
    }
    here
}

/// How far vertex `k` lies to the left of the chord between the points `width / 2` of arc
/// before and after it: positive on the material's side of a loop with material on its left.
fn depth(loop_: &[Point], k: usize, width: f64) -> f64 {
    let (a, b, v) = (along(loop_, k, width / 2.0, false), along(loop_, k, width / 2.0, true), at(loop_, k));
    let chord = distance(a, b);
    if chord <= 0.0 {
        return 0.0;
    }
    ((b[0] - a[0]) * (v[1] - a[1]) - (b[1] - a[1]) * (v[0] - a[0])) / chord
}

/// The rounding of the depths, in mm: depths closer than this are equal. A small round hole has all
/// its vertices equally deep, and which of them rounding put higher must not decide. A vertex lies
/// within two roundings to the lattice of its place, its contour's and its move's, `√2` steps; so
/// does the chord its depth is taken from, and two depths are compared: `4√2` steps, under ten.
const ROUNDING_MM: f64 = 10.0 * GRID_MM;

/// Whether the loop turns, where it starts, sharper than the printer can tell from a curve, to
/// either side.
pub(crate) fn starts_at_a_corner(loop_: &[Point], width: f64, resolution: f64) -> bool {
    depth(loop_, 0, width).abs() > resolution
}

/// The concave corners of a loop with material on its left, as vertex indices.
///
/// A vertex is concave when the loop, within its own bead width `width` of it, strays from its
/// chord on the material's side by more than the printer's resolution `resolution`: a corner is
/// where the wall turns sharper than the printer can tell from a curve, a fillet tighter than
/// about `width² / (8 resolution)` (1.7 mm on the X2D). Of consecutive concave vertices, only
/// the tips of the corner, where the strays peak, are kept; where the strays are equal, as round
/// a small hole, all of them are.
fn concave_corners(loop_: &[Point], width: f64, resolution: f64) -> Vec<usize> {
    let depths: Vec<f64> = (0..loop_.len()).map(|k| depth(loop_, k, width)).collect();
    let n = depths.len();
    let get = |k: usize| depths.get(k % n.max(1)).copied().unwrap_or(0.0);
    (0..n)
        .filter(|&k| {
            get(k) > resolution
                && get(k) >= get(k + n - 1) - ROUNDING_MM
                && get(k) >= get(k + 1) - ROUNDING_MM
        })
        .collect()
}

/// The index of the vertex a loop with material on its left starts at, for a seam near
/// `reference`: the concave corner nearest it, else the vertex nearest it.
fn seam_index(loop_: &[Point], reference: Point, width: f64, resolution: f64) -> usize {
    let nearest = |candidates: Vec<usize>| {
        candidates
            .into_iter()
            .min_by(|&a, &b| distance(at(loop_, a), reference).total_cmp(&distance(at(loop_, b), reference)))
    };
    nearest(concave_corners(loop_, width, resolution))
        .or_else(|| nearest((0..loop_.len()).collect()))
        .unwrap_or(0)
}

/// The point of `outline` farthest along the frame's first axis, ties to the farthest along its
/// second: a solid's first seam.
pub(crate) fn farthest_along(outline: &[Point], frame: &Frame, tolerance: f64) -> Point {
    let (axis, second) = (frame.axis(), frame.second());
    let along = |p: &Point, d: [f64; 2]| p[0] * d[0] + p[1] * d[1];
    let top = outline.iter().map(|p| along(p, axis)).fold(f64::MIN, f64::max);
    outline
        .iter()
        .filter(|p| along(p, axis) >= top - tolerance)
        .max_by(|a, b| along(a, second).total_cmp(&along(b, second)))
        .copied()
        .unwrap_or([0.0, 0.0])
}

impl Path {
    /// Starts a loop with material on its left at its seam near `reference`, and runs it the way a
    /// part of that handedness runs; its overhangs are not measured yet. An open bead stays as it is.
    pub(crate) fn start_near(&mut self, reference: Point, resolution: f64, right_handed: bool) {
        if !self.closed {
            return;
        }
        fn turn<T>(of: &mut [T], start: usize, right_handed: bool) {
            of.rotate_left(start.min(of.len()));
            if !right_handed {
                of.get_mut(1..).into_iter().for_each(<[T]>::reverse);
            }
        }
        let start = seam_index(&self.points, reference, self.width, resolution);
        turn(&mut self.points, start, right_handed);
        turn(&mut self.stations, start, right_handed);
    }
}
