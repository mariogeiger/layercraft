//! The way most of a boundary runs, by the length of its edges.
//!
//! Every edge votes for its own direction, a quarter turn counting as none, with its length: a
//! direction that more than half the length runs along, or across, has the majority, and no change
//! to the rest of the boundary, wherever it lies and however far it reaches, turns it. An axis of
//! inertia moves with every gram of the part.

use crate::Point;

/// Directions closer than this, in degrees, are one.
const SAME_DIRECTION: f64 = 0.5;

/// Lengths closer than this share are a tie: a part per million, the lattice's nanometre in a
/// millimetre.
const SAME_LENGTH: f64 = 1e-6;

/// The unit vectors along the way most of `edges`, each weighing what is given with it, run or
/// cross: the one of the two that the longer length runs along, or both where they tie; none
/// where no way has the majority, as round a disc.
pub(crate) fn majority(edges: impl Iterator<Item = (Point, Point, f64)>) -> Vec<[f64; 2]> {
    // Each edge's direction within a half turn, in degrees, and its weighed length.
    let mut votes: Vec<(f64, f64)> = edges
        .map(|(a, b, w)| {
            let (x, y) = (b[0] - a[0], b[1] - a[1]);
            (y.atan2(x).to_degrees().rem_euclid(180.0), w * x.hypot(y))
        })
        .filter(|(_, l)| l.is_finite() && *l > 0.0)
        .collect();
    votes.sort_by(|x, y| x.0.rem_euclid(90.0).total_cmp(&y.0.rem_euclid(90.0)));
    let whole: f64 = votes.iter().map(|v| v.1).sum();
    let Some(way) = heaviest(&votes).filter(|(_, l)| 2.0 * l > whole * (1.0 + SAME_LENGTH)) else {
        return Vec::new();
    };
    // Of the length that runs its way, what runs along it and what across.
    let (mut along, mut across) = (0.0, 0.0);
    for &(d, l) in &votes {
        let off = (d - way.0 + 90.0).rem_euclid(180.0) - 90.0;
        if off.abs() < SAME_DIRECTION {
            along += l;
        } else if 90.0 - off.abs() < SAME_DIRECTION {
            across += l;
        }
    }
    let tie = SAME_LENGTH * (along + across);
    let unit = |degrees: f64| {
        let (sin, cos) = degrees.to_radians().sin_cos();
        [cos, sin]
    };
    let runs = [(way.0, along >= across - tie), (way.0 + 90.0, across >= along - tie)];
    runs.into_iter().filter(|(_, most)| *most).map(|(d, _)| unit(d)).collect()
}

/// The mean of the directions within `SAME_DIRECTION` on from the one that, with them, holds the
/// most length, a quarter turn counting as none, and that length; `votes` in order.
fn heaviest(votes: &[(f64, f64)]) -> Option<(f64, f64)> {
    let n = votes.len();
    let at = |i: usize| votes.get(i % n.max(1)).copied().unwrap_or_default();
    // How far on the vote `i` lies from the vote `from`, round the quarter turn.
    let on = |from: usize, i: usize| (at(i).0 - at(from).0).rem_euclid(90.0);
    let mut best: Option<(usize, usize, f64)> = None;
    let (mut end, mut held) = (0, 0.0);
    for from in 0..n {
        while end < from + n && (end == from || on(from, end) < SAME_DIRECTION) {
            held += at(end).1;
            end += 1;
        }
        if best.is_none_or(|(_, _, l)| held > l * (1.0 + SAME_LENGTH)) {
            best = Some((from, end, held));
        }
        held -= at(from).1;
    }
    let (from, end, held) = best?;
    let off: f64 = (from..end).map(|i| on(from, i) * at(i).1).sum();
    Some((at(from).0.rem_euclid(90.0) + off / held, held))
}
