//! The brim's loops in printing order, before all else on the plate: from the outside in, so that the
//! nozzle's first plastic, the least sure, lands farthest from the part, and each loop lies against
//! the one before. Each starts at its point nearest the seam of the island it goes round, which
//! the part sets, so that the nozzle steps straight in from loop to loop.

use crate::island::{Island, holder, on_line};
use crate::{Path, PathParams, Role};
use layercraft_geom::{Contour, Point, distance2};
use layercraft_region::RegionPass;

/// The brim of `pass` as islands, one for each of its pieces, their loops the walls, the one beside
/// the part the deepest-lying last; `parts` are the islands it goes round.
pub fn islands(pass: &RegionPass, p: &PathParams, parts: &[Island]) -> Vec<Island> {
    let seams: Vec<Point> = parts.iter().map(Island::first_start).collect();
    let outlines = pass.brim.last().into_iter().flatten().filter_map(|shape| shape.first());
    let mut islands: Vec<Island> = outlines.cloned().map(Island::new).collect();
    let outermost = pass.brim.len().saturating_sub(1);
    for (depth, shapes) in pass.brim.iter().enumerate() {
        for (i, shape) in shapes.iter().enumerate() {
            // The outermost loops bound their pieces; the others lie inside one.
            let inside = || {
                let at = on_line(shape.first()?)?;
                holder(islands.iter().map(|island| &island.outline), at)
            };
            let home = if depth == outermost { Some(i) } else { inside() };
            let Some(island) = home.and_then(|i| islands.get_mut(i)) else { continue };
            for ring in shape {
                let ring = started(ring.clone(), &seams);
                island.walls.push((depth, Path::new(Role::SUPPORT, p.first_layer_width, true, ring)));
            }
        }
    }
    islands
}

/// The loop `ring` started at its point nearest any of `seams`.
fn started(mut ring: Contour, seams: &[Point]) -> Contour {
    let near = |p: &Point| seams.iter().map(|s| distance2(*s, *p)).fold(f64::MAX, f64::min);
    let nearest = ring.iter().enumerate().min_by(|(_, a), (_, b)| near(a).total_cmp(&near(b)));
    let start = nearest.map_or(0, |(i, _)| i);
    ring.rotate_left(start);
    ring
}
