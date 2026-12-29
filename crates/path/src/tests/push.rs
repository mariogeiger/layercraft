//! What sets the rolls going is near: a change far off fades with the distance, and an area that
//! begins above a full layer is filled as any other.

use super::{PATHS, distance_to, rolls_over};
use crate::{Path, PathParams, Regions, Role, SparsePattern, trace};
use layercraft_geom::{Point, polyline_length};
use layercraft_region::RegionPass;
use layercraft_tune::Field;

/// A bar 140 by 36 mm along x, its far end as `end` has it.
fn bar(end: &[Point]) -> Vec<Point> {
    [&[[0.0, 0.0]], end, &[[0.0, 36.0]]].concat()
}

/// How far the lines of `a` between `from` and `to` along x lie from those of `b`, on average.
fn moved(a: &[Path], b: &[Path], from: f64, to: f64) -> f64 {
    let lines: Vec<Vec<Point>> = b.iter().map(|p| p.points.clone()).collect();
    let here = a.iter().flat_map(|p| &p.points).filter(|p| (from..to).contains(&p[0]));
    let far: Vec<f64> = here.map(|&p| distance_to(p, &lines)).collect();
    far.iter().sum::<f64>() / far.len() as f64
}

#[test]
fn a_change_at_one_end_fades_toward_the_other() {
    // The owner's experiment in the middle of a room (2026-12-29): the walls' shape shows there
    // only as far as it reaches. Seeded with noise laid in the part's frame, which a wing at the
    // right end moves whole, the lines at the left end came out elsewhere, 0.45 mm off on average.
    let plain = &rolls_over(&bar(&[[140.0, 0.0], [140.0, 36.0]]), 30.0, 1)[0];
    let ends: [&[Point]; 2] = [
        &[[140.0, 0.0], [170.0, -30.0], [190.0, 0.0], [140.0, 36.0]],
        // Longer, the bar's walls run as before: a breath as strong as a millionth laid from its
        // middle reached the left end before the corners' rolls, and moved it by 0.4 mm.
        &[[160.0, 0.0], [160.0, 36.0]],
    ];
    for end in ends {
        let changed = &rolls_over(&bar(end), 30.0, 1)[0];
        let (left, right) = (moved(plain, changed, 0.0, 40.0), moved(plain, changed, 90.0, 140.0));
        assert!(left < 0.05, "{left} mm at the left end");
        assert!(right > 5.0 * left, "{right} mm by the change, {left} mm at the left end");
    }
}

#[test]
fn an_area_that_begins_in_mid_air_is_filled_as_any_other() {
    // A post, and from layer `HIGH` on a narrow island apart, joined to it by the last. Nothing but the
    // first layer had noise to start from: where the island begins the field was the dust of its
    // damping, whose zeros filled it nearly solid for a few layers (seen under the flower's
    // petals, 2026-12-29).
    const HIGH: usize = 14;
    const WIDE: f64 = 2.4;
    let bar = |from: f64, to: f64, wide: f64| vec![vec![[from, 0.0], [to, 0.0], [to, wide], [from, wide]]];
    let areas = |k: usize| match k {
        ..HIGH => vec![bar(0.0, 20.0, 14.0)],
        HIGH..20 => vec![bar(0.0, 20.0, 14.0), bar(60.0, 90.0, WIDE)],
        _ => vec![bar(0.0, 90.0, 14.0)],
    };
    let layer = |k: usize| RegionPass {
        index: k,
        top: 0.2 * (k + 1) as f64,
        height: 0.2,
        sparse: areas(k),
        ..Default::default()
    };
    let regions = Regions { carrier: Default::default(), passes: (1..=20).map(layer).collect() };
    let params = PathParams { sparse_pattern: SparsePattern::Rolls { tilt: 30.0, ply: 1.0 }, ..PATHS };
    let paths = trace(&regions, &Field::uniform(params)).unwrap();
    let spacing = (0.4 - 0.2 * (1.0 - std::f64::consts::FRAC_PI_4)) / 0.2;
    for pass in paths.passes.iter().filter(|p| (HIGH..20).contains(&p.index)) {
        let island = pass.paths.iter().filter(|p| p.role == Role::SPARSE && p.points[0][0] > 40.0);
        let length: f64 = island.map(|p| polyline_length(&p.points)).sum();
        let lines = WIDE * 30.0 / spacing;
        assert!(length < 1.5 * lines, "layer {}: {length} mm for {lines} mm", pass.index);
    }
}
