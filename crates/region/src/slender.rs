//! The shapes of a layer too thin for two walls side by side, which take one bead.
//!
//! Two outer walls `w` wide stand side by side in a shape `w + s(w)` thick, `s` their spacing.
//! Where a shape is nowhere that thick, its two walls would run over each other, or their centre
//! lines vanish: it is one bead, as wide as it is thick (`layercraft_path`). The first layer draws
//! its shapes in against the squash on the bed, but not one that would leave thinner than a bead.
//! What is thinner than `thinnest_wall` takes no plastic.

use crate::{RegionError, RegionParams, widths};
use layercraft_geom::{RESOLUTION_MM, Region, bead_spacing, difference, offset, opening, union};

/// A layer's shapes by how they are laid.
pub struct Sorted {
    /// Those that hold two walls somewhere.
    pub walled: Region,
    /// Those that hold one bead.
    pub slender: Region,
    /// Those too thin for any.
    pub unlaid: Region,
}

/// Sorts the `shapes` of layer `index`, `height` high, drawn in where it is the first.
pub fn sort(shapes: &Region, p: &RegionParams, index: usize, height: f64) -> Result<Sorted, RegionError> {
    let shrink = if index == 0 { p.first_layer_shrink } else { 0.0 };
    let w = widths(p, index).outer;
    let mut sorted = Sorted { walled: Vec::new(), slender: Vec::new(), unlaid: Vec::new() };
    for shape in shapes {
        let whole: Region = vec![shape.clone()];
        let drawn = offset(&whole, -shrink)?;
        let pair = w + bead_spacing(w, height);
        if p.walls == 0 || !opening(&drawn, pair / 2.0)?.is_empty() {
            sorted.walled.extend(drawn);
            continue;
        }
        // Drawn in where a bead's width is left, whole elsewhere.
        let whole = if shrink > 0.0 {
            let left = offset(&opening(&drawn, w / 2.0)?, shrink)?;
            union(&drawn, &opening(&difference(&whole, &left)?, 10.0 * RESOLUTION_MM)?)?
        } else {
            whole
        };
        // As thin as the thinnest is thick enough, to the lattice's arcs and a round wall's facets.
        let least = (p.thinnest_wall / 2.0 - RESOLUTION_MM).max(0.0);
        let wide = offset(&opening(&whole, least)?, 10.0 * RESOLUTION_MM)?;
        let thin = opening(&difference(&whole, &wide)?, 10.0 * RESOLUTION_MM)?;
        if thin.is_empty() {
            sorted.slender.extend(whole);
        } else {
            sorted.slender.extend(difference(&whole, &thin)?);
            sorted.unlaid.extend(thin);
        }
    }
    Ok(sorted)
}
