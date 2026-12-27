//! The beads of the shapes too thin for two walls side by side: one bead along each centre line,
//! as wide as the shape is thick.
//!
//! Two outer walls `w` wide fill a shape as thick as their width and their spacing together,
//! `w + s(w)`, `s(w) = w − h·(1 − π/4)` on a layer `h` high. One bead as wide as the shape is
//! thick touches both its sides, as the outer walls of a thicker one do, and lays, at that limit,
//! what the two would: `s(w + s(w)) = 2·s(w)`. Thinner still, two walls would run over each other,
//! or leave nothing. The first layer's beads are `first_layer_width` wide at least.

use crate::{Path, PathError, PathParams, Role, Station};
use layercraft_geom::{Contour, Point, Region, Shape, chordal_axis, distance};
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
        let Some(mut path) = bead(Role::OUTER_WALL, line.closed, line.points, widths, p.resolution) else {
            continue;
        };
        path.start_near(seam, p.resolution, right_handed);
        out.push(path);
    }
    Ok(out)
}

/// The bead along `points`, `widths` wide at each to within `2·resolution`, as each of its sides is
/// known to within one: of their mean width along it where they all lie that near it, else changing
/// evenly between the fewest places. None for a line of no length.
pub(crate) fn bead(
    role: Role,
    closed: bool,
    points: Vec<Point>,
    widths: Vec<f64>,
    resolution: f64,
) -> Option<Path> {
    let width = mean(&points, &widths, closed)?;
    let changes = widths.iter().any(|w| (w - width).abs() > 2.0 * resolution);
    let stations = if changes {
        evened(&points, widths, 2.0 * resolution).into_iter().map(Station::flat).collect()
    } else {
        Vec::new()
    };
    Some(Path { stations, ..Path::new(role, width, closed, points) })
}

/// `widths` along `points`, changing evenly along the line between the fewest places that keep each
/// within `tolerance`: between two kept places the one farthest off the even change is kept too.
fn evened(points: &[Point], mut widths: Vec<f64>, tolerance: f64) -> Vec<f64> {
    let mut run = 0.0;
    let steps = points.windows(2).map(|w| match w {
        &[a, b] => distance(a, b),
        _ => 0.0,
    });
    let along: Vec<f64> = std::iter::once(0.0)
        .chain(steps.map(|d| {
            run += d;
            run
        }))
        .collect();
    let mut spans = vec![(0, widths.len().saturating_sub(1))];
    while let Some((a, b)) = spans.pop() {
        let ends = along.get(a).zip(along.get(b)).zip(widths.get(a).zip(widths.get(b)));
        let Some(((&sa, &sb), (&wa, &wb))) = ends else { continue };
        let even = |s: f64| if sb > sa { wa + (wb - wa) * (s - sa) / (sb - sa) } else { wa };
        let inside = || along.iter().enumerate().take(b).skip(a + 1);
        let off = |(i, &s): (usize, &f64)| (i, widths.get(i).map_or(0.0, |w| (w - even(s)).abs()));
        match inside().map(off).max_by(|x, y| x.1.total_cmp(&y.1)) {
            Some((i, d)) if d > tolerance => spans.extend([(a, i), (i, b)]),
            _ => {
                let laid: Vec<(usize, f64)> = inside().map(|(i, &s)| (i, even(s))).collect();
                for (i, w) in laid {
                    if let Some(slot) = widths.get_mut(i) {
                        *slot = w;
                    }
                }
            }
        }
    }
    widths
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
