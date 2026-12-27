//! A contour's edges moved along their normals and joined again: the raw offset curve.
//!
//! The points the curve winds round once, the way the contour does, are the contour's offset
//! (Chen & McMains): an edge moved sweeps a strip, taken from what the contour bounds or added to
//! it. Where moved edges part, a join closes the gap: an arc, or a mitre. Where they cross, they
//! meet on the corner's bisector, and what each edge has left is its length less what crossing
//! trims at its ends.
//!
//! An edge with nothing left, a facet of a curve moved past its radius, has no such meeting points.
//! Its strip still counts, and drawn into the curve it would cross the strip of every other such
//! facet within reach, the square of their number, though all together bound a plain region. The
//! curve stays on the contour there, and the strips come apart, for a tree of unions (`Moved`).

use crate::ops::Lattice;
use i_overlay::i_float::int::point::IntPoint;
use std::f64::consts::{FRAC_PI_2, PI, SQRT_2};

/// The most chords one arc is cut into.
const MAX_CHORDS: f64 = 65_536.0;

/// What closes the gap where two moved edges part.
#[derive(Debug, Clone, Copy)]
pub(crate) enum Join {
    /// An arc about the corner, cut into equal chords spanning at most `chord` radians.
    Round { chord: f64 },
    /// The edges' lines run on until they meet, clipped at a corner sharper than `sharpest`
    /// (radians) as far out as they would meet at one that sharp.
    Mitre { sharpest: f64 },
}

/// An edge of a contour, and its move: a step of the lattice rounded once, so that it stays
/// parallel to itself.
#[derive(Debug, Clone, Copy)]
struct Edge {
    from: Lattice,
    to: Lattice,
    along: [f64; 2],
    length: f64,
    shift: Lattice,
}

impl Edge {
    /// The edge between two distinct points, moved `d` steps along its right-hand normal.
    fn new(from: Lattice, to: Lattice, d: f64) -> Edge {
        let along = [(to.x - from.x) as f64, (to.y - from.y) as f64];
        let length = along[0].hypot(along[1]);
        let shift =
            IntPoint::new((d * along[1] / length).round() as i64, (-d * along[0] / length).round() as i64);
        Edge { from, to, along, length, shift }
    }
}

fn plus(p: Lattice, t: Lattice) -> Lattice {
    IntPoint::new(p.x + t.x, p.y + t.y)
}

/// The corner between two consecutive edges.
struct Corner {
    /// Whether the moved edges part here, or else cross.
    parting: bool,
    /// How much of each edge crossing cuts off, zero where they part.
    trim: f64,
    /// The turn, 0 to π.
    turn: f64,
}

impl Corner {
    fn new(a: &Edge, b: &Edge, d: f64) -> Corner {
        let (u, v) = (a.along, b.along);
        let (sine, cosine) = (u[0] * v[1] - u[1] * v[0], u[0] * v[0] + u[1] * v[1]);
        let parting = if sine != 0.0 { (sine > 0.0) == (d > 0.0) } else { cosine < 0.0 };
        // The half-angle's tangent, sin / (1 + cos), times the distance.
        let trim = if parting { 0.0 } else { d.abs() * sine.abs() / (a.length * b.length + cosine) };
        Corner { parting, trim, turn: sine.abs().atan2(cosine) }
    }

    /// Whether parted edges run on until their lines meet. An arc's turn within one chord does too,
    /// as far outside the arc as a chord is inside it: the stages of an offset carry a curve's
    /// vertices and lines along, instead of doubling the vertices.
    fn mitred(&self, join: Join) -> bool {
        match join {
            Join::Round { chord } => self.turn <= chord.min(FRAC_PI_2),
            Join::Mitre { sharpest } => PI - self.turn >= sharpest,
        }
    }

    /// Where the lines of the two moved edges meet: `d / cos(turn / 2)` along the bisector.
    fn meet(&self, a: &Edge, b: &Edge) -> Lattice {
        let (m, k) = (a.shift, b.shift);
        let squared = |t: Lattice| t.x as f64 * t.x as f64 + t.y as f64 * t.y as f64;
        let mean = (squared(m) + squared(k)) / 2.0;
        let reach = mean / (mean + m.x as f64 * k.x as f64 + m.y as f64 * k.y as f64);
        let along = |a: i64, b: i64| ((a + b) as f64 * reach).round() as i64;
        plus(a.to, IntPoint::new(along(m.x, k.x), along(m.y, k.y)))
    }

    /// The points of the join between the ends of the two parted edges, those left out.
    fn join(&self, a: &Edge, b: &Edge, d: f64, join: Join, out: &mut Vec<Lattice>) {
        match join {
            _ if self.mitred(join) => out.push(self.meet(a, b)),
            Join::Mitre { sharpest } => {
                let on = d.abs() / (sharpest / 2.0).tan();
                let run = |e: &Edge, by: f64| {
                    let [x, y] = e.along.map(|v| (v / e.length * by).round() as i64);
                    plus(plus(a.to, e.shift), IntPoint::new(x, y))
                };
                out.extend([run(a, on), run(b, -on)]);
            }
            Join::Round { chord } => {
                // The way the normal turns: anticlockwise growing, clockwise shrinking.
                let (from, sweep) = ((a.shift.y as f64).atan2(a.shift.x as f64), self.turn.copysign(d));
                // The chords' ends round to the lattice, each by half a diagonal at most, so that a
                // turn cut under `chord` by what that can tip over stays under it in the next stages.
                let r = d.abs();
                let span = (chord - 2.0 * SQRT_2 / (r * chord)).max(chord / 2.0);
                let pieces = (self.turn / span).ceil().clamp(1.0, MAX_CHORDS) as usize;
                out.extend((1..pieces).map(|j| {
                    let (sin, cos) = (from + sweep * j as f64 / pieces as f64).sin_cos();
                    plus(a.to, IntPoint::new((r * cos).round() as i64, (r * sin).round() as i64))
                }));
            }
        }
    }
}

/// A contour moved: the points `curve` winds round the way the contour does, less the `strips` when
/// the contour's region shrinks, or with them when it grows, are its offset.
pub(crate) struct Moved {
    pub curve: Vec<Lattice>,
    /// What each edge with nothing left sweeps, in the contour's order, neighbours overlapping.
    pub strips: Vec<Vec<Lattice>>,
}

/// Moves a lattice contour's edges `d` steps along their right-hand normals, out of the region it
/// bounds, and joins them. The contour has three points or more, no two consecutive ones alike.
///
/// Where moved edges cross and both have something left, they meet at a single point: a point this
/// cuts away, swept by both edges, has lost two to the one it gets back and still does not
/// wind positively.
pub(crate) fn moved_contour(contour: &[Lattice], d: f64, join: Join) -> Moved {
    let edges: Vec<Edge> =
        contour.iter().zip(contour.iter().cycle().skip(1)).map(|(&a, &b)| Edge::new(a, b, d)).collect();
    let corners: Vec<Corner> =
        edges.iter().zip(edges.iter().cycle().skip(1)).map(|(a, b)| Corner::new(a, b, d)).collect();
    let n = edges.len();
    // What crossing leaves of each edge, between the corner before it and its own.
    let lasts: Vec<bool> = edges
        .iter()
        .zip(corners.iter().cycle().skip(n - 1).zip(&corners))
        .map(|(e, (start, end))| start.trim + end.trim < e.length)
        .collect();
    let strips = edges
        .iter()
        .zip(&lasts)
        .filter(|&(_, &lasts)| !lasts)
        .map(|(e, _)| vec![e.from, e.to, plus(e.to, e.shift), plus(e.from, e.shift)])
        .collect();
    let mut curve = Vec::with_capacity(n);
    let after = edges.iter().zip(&lasts).cycle().skip(1);
    for (((a, &a_lasts), (b, &b_lasts)), c) in edges.iter().zip(&lasts).zip(after).zip(&corners) {
        if a_lasts && b_lasts && (!c.parting || c.mitred(join)) {
            curve.push(c.meet(a, b));
            continue;
        }
        // From the first edge moved, over the join where they part, to the second one moved; from
        // the corner itself, or back to it, where the curve stays on the contour.
        if !a_lasts {
            curve.push(a.to);
        }
        if a_lasts || c.parting {
            curve.push(plus(a.to, a.shift));
        }
        if c.parting {
            c.join(a, b, d, join, &mut curve);
        }
        if b_lasts || c.parting {
            curve.push(plus(a.to, b.shift));
        }
        if !b_lasts {
            curve.push(a.to);
        }
    }
    curve.dedup();
    Moved { curve, strips }
}
