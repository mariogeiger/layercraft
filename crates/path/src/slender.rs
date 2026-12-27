//! The beads of the shapes too thin for two walls side by side: one bead along each centre line,
//! as wide as the shape is thick.
//!
//! Two outer walls `w` wide fill a shape as thick as their width and their spacing together,
//! `w + s(w)`, `s(w) = w − h·(1 − π/4)` on a layer `h` high. One bead as wide as the shape is
//! thick touches both its sides, as the outer walls of a thicker one do, and lays, at that limit,
//! what the two would: `s(w + s(w)) = 2·s(w)`. Thinner still, two walls would run over each other,
//! or leave nothing. The first layer's beads are `first_layer_width` wide at least.

use crate::seam::seamed;
use crate::{Path, PathError, PathParams, Role, Station};
use layercraft_geom::{Contour, Point, Region, Shape, chordal_axis, distance};
use std::collections::HashMap;
use std::f64::consts::PI;

/// The beads of the slender `shape` on layer `index`, `height` high: each along one of its centre
/// lines, its stations kept where its width changes by more than the resolution, a loop started near
/// `seam` and run the way a part of that handedness runs; a piece too short for its line to have a
/// direction lies the way `axis_at` settles it.
pub(crate) fn beads(
    shape: &Shape,
    p: &PathParams,
    (index, height): (usize, f64),
    axis_at: &dyn Fn(Point) -> [f64; 2],
    (seam, right_handed): (Point, bool),
) -> Result<Vec<Path>, PathError> {
    let region: Region = vec![shape.clone()];
    let mut out = Vec::new();
    // Sides sampled as `gap` samples its strips'.
    for line in chordal_axis(&region, PI * height / 4.0, p.resolution, axis_at)? {
        let least = if index == 0 { p.first_layer_width } else { 0.0 };
        let widths: Vec<f64> = line.thickness.iter().map(|t| t.max(least)).collect();
        let Some(width) = mean(&line.points, &widths, line.closed) else { continue };
        let (lo, hi) = widths.iter().fold((f64::MAX, f64::MIN), |(lo, hi), w| (lo.min(*w), hi.max(*w)));
        let mut path = Path::new(Role::OUTER_WALL, width, line.closed, line.points);
        let key = |q: &Point| (q[0].to_bits(), q[1].to_bits());
        let at: HashMap<_, _> = path.points.iter().map(key).zip(widths).collect();
        if path.closed {
            path.points = seamed(path.points, seam, width, p.resolution, right_handed);
        }
        if hi - lo > p.resolution {
            let width_at = |q: &Point| at.get(&key(q)).copied().unwrap_or(width);
            path.stations = path.points.iter().map(|q| Station::flat(width_at(q))).collect();
        }
        out.push(path);
    }
    Ok(out)
}

/// The mean along the line of `values`, given at its points; none for a line of no length.
fn mean(points: &Contour, values: &[f64], closed: bool) -> Option<f64> {
    let n = points.len();
    let (mut length, mut sum) = (0.0, 0.0);
    for i in 0..if closed { n } else { n.saturating_sub(1) } {
        let j = (i + 1) % n;
        let (a, b, va, vb) = (points.get(i)?, points.get(j)?, values.get(i)?, values.get(j)?);
        let d = distance(*a, *b);
        length += d;
        sum += d * (va + vb) / 2.0;
    }
    (length > 0.0).then(|| sum / length)
}

/// The stations of a bead once points were added along its segments: at each of `now`, that of
/// `before`, whose points it runs through in order, or between two of them where it is new.
pub(crate) fn restation(before: &Path, now: &[Point]) -> Vec<Station> {
    let n = before.points.len();
    let at = |i: usize| Some((*before.points.get(i % n.max(1))?, *before.stations.get(i % n.max(1))?));
    let mut last = 0;
    now.iter()
        .filter_map(|&q| {
            let next = at(last + 1).filter(|_| before.closed || last + 1 < n);
            if q == at(last)?.0 {
                return Some(at(last)?.1);
            }
            let (a, sa) = at(last)?;
            let (b, sb) = next?;
            if q == b {
                last += 1;
                return Some(sb);
            }
            let whole = distance(a, b);
            Some(if whole > 0.0 { sa.toward(sb, distance(a, q) / whole) } else { sa })
        })
        .collect()
}
