//! The brim: loops laid flat on the plate round the foot of what stands on it, a layer thick, which
//! hold down a tall or thin part and are peeled off after.
//!
//! One local law: the plate takes plastic wherever it lies within `width` of the foot, measured
//! outward, beyond a gap of `gap` that lets the brim come off. A place knows nothing of the part but
//! what stands within its reach. Where the plate is hemmed in closer than that, in a screw hole or a
//! slit narrower than `width`, there is no room to grip and no way to clean: none is laid (the foot's
//! closing by a disc `width` across).

use crate::RegionParams;
use layercraft_geom::{GeomError, Region, bead_spacing, disc_offset};
use serde::{Deserialize, Serialize};

/// How far a brim reaches, in mm; a width of 0 lays none.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct BrimParams {
    /// From the foot to the brim's outer edge.
    pub width: f64,
    /// From the foot to the brim's inner edge.
    pub gap: f64,
}

/// The centre lines of the brim's loops round `foot`, on a first layer `height` high, the one beside
/// the foot first: as many beads, side by side, as cover its width.
pub fn loops(foot: &Region, p: &RegionParams, height: f64) -> Result<Vec<Region>, GeomError> {
    let BrimParams { width, gap } = p.brim;
    let bead = p.first_layer_width;
    let spacing = bead_spacing(bead, height);
    if foot.is_empty() || width <= 0.0 || spacing <= 0.0 {
        return Ok(Vec::new());
    }
    let hemmed = width / 2.0;
    let reached = disc_offset(foot, hemmed)?;
    let count = ((width - gap) / spacing).round().max(1.0) as usize;
    (0..count).map(|k| disc_offset(&reached, gap + bead / 2.0 + k as f64 * spacing - hemmed)).collect()
}
