//! The strips of an area too thin for its lines, each filled by one bead along its centre line
//! as wide as the strip is thick.
//!
//! A strip `t` thick holds one bead whose spacing is `t` (`bead_width`): `w = t + h·(1 − π/4)`
//! wide on a layer `h` high, which fills it exactly, side to side and along, where lines across
//! it would be short, all ends. The strips of an area are what an opening by its line spacing
//! `s` takes away: the parts narrower than two lines. Between its sides the bead holds the
//! strip's plastic however thin it is; only a strip thinner than the printer's resolution is
//! left, and one smaller than the nozzle's opening, which the plastic pushed back after the move to
//! it would fill alone. The bead widens and thins with the strip, without a stop, from one end of
//! its line to the other: it ends only where the strip does, or its area's role.

use crate::slender::bead;
use crate::{Path, Role};
use layercraft_geom::{GeomError, Point, Region, chordal_axis, difference, distance, opening};
use std::f64::consts::PI;

/// The strips of `region` narrower than two lines `s` apart, and the rest of it.
pub fn strips(region: &Region, s: f64) -> Result<(Region, Region), GeomError> {
    let wide = opening(region, s)?;
    Ok((difference(region, &wide)?, wide))
}

/// The beads filling the strips `thin`, on a layer `h` high, at most two lines `s` apart thick, each
/// as wide along its way as the strip is there, to within `resolution`, and of the role `role_at`
/// gives; a run of them covering less than `least` is left out, and a piece too short for a strip
/// that leaves its line open lies the way `axis_at` settles it.
pub fn gap_fill(
    thin: &Region,
    role_at: impl Fn(Point) -> Role,
    axis_at: &dyn Fn(Point) -> [f64; 2],
    s: f64,
    h: f64,
    resolution: f64,
    least: f64,
) -> Result<Vec<Path>, GeomError> {
    let mut out = Vec::new();
    // Sides sampled closer than the narrowest bead of rounded sides, a quarter turn of the
    // layer's height across: a thinner strip's line still runs between its sides.
    for line in chordal_axis(thin, PI * h / 4.0, resolution, axis_at)? {
        let mut places: Vec<Place> = line
            .points
            .iter()
            .zip(&line.thickness)
            .map(|(&at, t)| Place { at, thickness: t.min(2.0 * s) })
            .collect();
        if line.closed {
            places.extend(places.first().copied());
        }
        // The segments the printer can tell from nothing, in runs of one role.
        let role = |w: &[Place]| {
            let &[a, b] = w else { return None };
            let middle = [(a.at[0] + b.at[0]) / 2.0, (a.at[1] + b.at[1]) / 2.0];
            ((a.thickness + b.thickness) / 2.0 > resolution).then(|| role_at(middle))
        };
        let roles: Vec<Option<Role>> = places.windows(2).map(role).collect();
        let mut first = 0;
        for run in roles.chunk_by(|a, b| a.is_some() == b.is_some()) {
            let from = first;
            first += run.len();
            let covers = |w: &[Place]| match w {
                &[a, b] => distance(a.at, b.at) * (a.thickness + b.thickness) / 2.0,
                _ => 0.0,
            };
            let covered: f64 = places.get(from..=first).unwrap_or_default().windows(2).map(covers).sum();
            if covered < least {
                continue;
            }
            let mut start = from;
            for same in run.chunk_by(|a, b| a == b) {
                let end = start + same.len();
                let (Some(&Some(role)), Some(stretch)) = (same.first(), places.get(start..=end)) else {
                    continue;
                };
                start = end;
                // A line laid whole as one bead closes.
                let closed = line.closed && same.len() == roles.len();
                let stretch = if closed { stretch.split_last().map_or(stretch, |(_, s)| s) } else { stretch };
                let points = stretch.iter().map(|p| p.at).collect();
                let widths = stretch.iter().map(|p| bead_width(p.thickness, h)).collect();
                out.extend(bead(role, closed, points, widths, resolution));
            }
        }
    }
    Ok(out)
}

/// The width of the bead whose spacing is `spacing` on a layer `h` high: `bead_spacing` undone.
fn bead_width(spacing: f64, h: f64) -> f64 {
    spacing + h * (1.0 - PI / 4.0)
}

/// A point of a centre line and the strip's thickness there.
#[derive(Clone, Copy)]
struct Place {
    at: Point,
    thickness: f64,
}
