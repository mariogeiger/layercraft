//! Region splits of analytic solids, checked against areas computed by hand.
#![allow(clippy::unwrap_used, clippy::panic, clippy::indexing_slicing)]

use super::*;
use layercraft_geom::{Region, area, difference};
use layercraft_mesh::Mesh;
use layercraft_mesh::solids::cuboid;
use layercraft_section::{Layering, section};
use layercraft_tune::Field;
use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2};

const PARAMS: RegionParams = RegionParams {
    walls: 2,
    outer_wall_width: 0.4,
    inner_wall_width: 0.5,
    top_layers: 3,
    bottom_layers: 2,
    first_layer_shrink: 0.0,
    first_layer_width: 0.4,
    one_wall_on_top: false,
    sparse_gap: 2.0,
    bridge_width: 0.4,
    min_sparse_area: 15.0,
    skin_span: 0.0,
    thinnest_wall: 0.3,
    brim: BrimParams { width: 0.0, gap: 0.1 },
    supports: SUPPORTS,
};

/// Equal up to the nanometre lattice: offsets round to it, moving a 10 mm square's area by
/// at most its perimeter times a step.
fn close(a: f64, b: f64) -> bool {
    (a - b).abs() < 40.0 * layercraft_geom::GRID_MM
}

fn cube_regions() -> Regions {
    let mesh = Mesh { bodies: vec![cuboid("c", [0.0; 3], [10.0, 10.0, 2.0])], ..Mesh::default() };
    let sections =
        section(&mesh, &Layering { first_layer_height: 0.2, layer_height: 0.2, foliation: None }).unwrap();
    split(&sections, &Field::uniform(PARAMS.clone())).unwrap()
}

#[test]
fn walls_sit_at_their_centre_lines() {
    let layer = &cube_regions().passes[4];
    assert_eq!(layer.walls.len(), 2);
    assert!(close(area(&layer.walls[0]), 9.6 * 9.6));
    // The outer bead's side on the edge, then beads at their tiling spacing s = w − h(1 − π/4).
    let s = |w: f64| w - 0.2 * (1.0 - std::f64::consts::FRAC_PI_4);
    let inner = 0.2 + s(0.4) / 2.0 + s(0.5) / 2.0;
    let side = 10.0 - 2.0 * inner;
    assert!(close(area(&layer.walls[1]), side * side), "{}", area(&layer.walls[1]));
}

#[test]
fn shells_and_sparse_partition_the_inside() {
    let regions = cube_regions();
    let s = |w: f64| w - 0.2 * (1.0 - std::f64::consts::FRAC_PI_4);
    for layer in &regions.passes {
        // The first layer's beads are all `first_layer_width` (0.4 here).
        let inner = if layer.index == 0 { 0.4 } else { 0.5 };
        let side = 10.0 - 2.0 * (0.2 + s(0.4) / 2.0 + s(inner));
        let inside = side * side;
        let total = area(&layer.top_surface)
            + area(&layer.solid)
            + area(&layer.bridge)
            + area(&layer.bridge_on_sparse)
            + area(&layer.sparse);
        assert!(close(total, inside), "layer {}: {total}", layer.index);
    }
    // 10 layers: 2 bottom shells, 5 sparse, then 3 top shells: the first bridges the sparse
    // infill, the last is exposed.
    let kinds: Vec<(bool, bool, bool, bool)> = regions
        .passes
        .iter()
        .map(|l| {
            (
                !l.top_surface.is_empty(),
                !l.solid.is_empty(),
                !l.bridge_on_sparse.is_empty(),
                !l.sparse.is_empty(),
            )
        })
        .collect();
    let solid = (false, true, false, false);
    let sparse = (false, false, false, true);
    let bridge = (false, false, true, false);
    let top = (true, false, false, false);
    assert_eq!(kinds, vec![solid, solid, sparse, sparse, sparse, sparse, sparse, bridge, solid, top]);
}

#[test]
fn bad_params_are_refused() {
    let mesh = Mesh { bodies: vec![cuboid("c", [0.0; 3], [1.0; 3])], ..Mesh::default() };
    let sections =
        section(&mesh, &Layering { first_layer_height: 0.2, layer_height: 0.2, foliation: None }).unwrap();
    assert!(
        split(&sections, &Field::uniform(RegionParams { outer_wall_width: f64::NAN, ..PARAMS })).is_err()
    );
    assert!(split(&sections, &Field::uniform(RegionParams { walls: 1_000_000, ..PARAMS })).is_err());
    // Without a shell layer over and under the sparse infill, nothing would keep it off the air
    // below, or hold up what stands on it: refused, rather than laid all solid.
    assert!(split(&sections, &Field::uniform(RegionParams { top_layers: 0, ..PARAMS })).is_err());
    assert!(split(&sections, &Field::uniform(RegionParams { bottom_layers: 0, ..PARAMS })).is_err());
}

#[test]
fn an_overhang_over_air_is_a_bridge() {
    // A 10 mm slab on two 2 mm posts: its first layer spans the 6 mm between them.
    let mesh = Mesh {
        bodies: vec![
            cuboid("left", [0.0; 3], [2.0, 10.0, 1.0]),
            cuboid("right", [8.0, 0.0, 0.0], [10.0, 10.0, 1.0]),
            cuboid("slab", [0.0, 0.0, 1.0], [10.0, 10.0, 2.0]),
        ],
        ..Mesh::default()
    };
    let sections =
        section(&mesh, &Layering { first_layer_height: 0.2, layer_height: 0.2, foliation: None }).unwrap();
    let regions = split(&sections, &Field::uniform(PARAMS.clone())).unwrap();
    let first = &regions.passes[5];
    let s = |w: f64| w - 0.2 * (1.0 - std::f64::consts::FRAC_PI_4);
    let inside = 10.0 - 2.0 * (0.2 + s(0.4) / 2.0 + s(0.5));
    // The 6 mm gap, plus a 0.5 mm bead's width onto each post.
    assert!(close(area(&first.bridge), 7.0 * inside), "{}", area(&first.bridge));
    assert!(regions.passes[6].bridge.is_empty());
}

#[test]
fn a_strand_hangs_only_over_air_deeper_than_it_reaches() {
    // A plate with a 4 × 1 mm slot engraved in its bottom. A strand 0.4 mm round hangs 0.2 mm
    // below a 0.2 mm layer: over a slot one layer deep it would lie on the bed and fill it, so
    // the layer over it is solid; over a slot two layers deep it hangs.
    for (depth, hangs) in [(0.2, false), (0.4, true)] {
        let mesh = Mesh {
            bodies: vec![
                cuboid("front", [0.0; 3], [10.0, 4.5, depth]),
                cuboid("back", [0.0, 5.5, 0.0], [10.0, 10.0, depth]),
                cuboid("left", [0.0, 4.5, 0.0], [3.0, 5.5, depth]),
                cuboid("right", [7.0, 4.5, 0.0], [10.0, 5.5, depth]),
                cuboid("plate", [0.0, 0.0, depth], [10.0, 10.0, 2.0]),
            ],
            ..Mesh::default()
        };
        let sections =
            section(&mesh, &Layering { first_layer_height: 0.2, layer_height: 0.2, foliation: None })
                .unwrap();
        let regions = split(&sections, &Field::uniform(PARAMS.clone())).unwrap();
        let over = &regions.passes[(depth / 0.2).round() as usize];
        assert_eq!(!over.bridge.is_empty(), hangs, "slot {depth} mm deep: bridge {}", area(&over.bridge));
        assert!(regions.passes.iter().all(|l| l.index == over.index || l.bridge.is_empty()));
    }
}

#[test]
fn an_inner_wall_runs_only_where_its_bead_passes() {
    // Two 10 mm squares joined by a 1.6 mm neck. Inside the outer walls the inner wall's inset
    // narrows there to 0.39 mm, under its 0.5 mm bead: the loop through the neck would run in and
    // back over its own plastic. The inner wall is two loops, one per square; the neck's band is
    // solid.
    let mesh = Mesh {
        bodies: vec![
            cuboid("left", [0.0; 3], [10.0, 10.0, 2.0]),
            cuboid("neck", [10.0, 4.2, 0.0], [14.0, 5.8, 2.0]),
            cuboid("right", [14.0, 0.0, 0.0], [24.0, 10.0, 2.0]),
        ],
        ..Mesh::default()
    };
    let sections =
        section(&mesh, &Layering { first_layer_height: 0.2, layer_height: 0.2, foliation: None }).unwrap();
    let regions = split(&sections, &Field::uniform(PARAMS.clone())).unwrap();
    let layer = &regions.passes[5];
    let s = |w: f64| w - 0.2 * (1.0 - std::f64::consts::FRAC_PI_4);
    let inset = offset(&sections.layers[5].region, -(0.2 + s(0.4) / 2.0 + s(0.5) / 2.0)).unwrap();
    assert_eq!(inset.len(), 1, "the plain inset runs through the neck");
    assert_eq!(layer.walls[1].len(), 2);
    let neck = vec![vec![vec![[11.0, 4.0], [13.0, 4.0], [13.0, 6.0], [11.0, 6.0]]]];
    let filled = union(&layer.solid, &layer.sparse).unwrap();
    assert!(area(&intersection(&filled, &neck).unwrap()) > 0.5, "the neck's band is filled");
}

/// A plate whose upper layers reach `lean` past the first all round: the first is drawn in by
/// 0.15 mm less the lean, so what stands on it hangs by 0.15 mm or its own lean, never by both.
#[test]
fn the_first_layer_is_drawn_in_from_the_outline_of_the_layer_above() {
    for (lean, drawn_in) in [(-0.1, 0.15), (0.0, 0.15), (0.1, 0.05), (0.2, 0.0)] {
        let foot = cuboid("foot", [0.0; 3], [10.0, 10.0, 0.2]);
        let rest = cuboid("rest", [-lean, -lean, 0.2], [10.0 + lean, 10.0 + lean, 1.0]);
        let mesh = Mesh { bodies: vec![foot, rest], ..Mesh::default() };
        let sections =
            section(&mesh, &Layering { first_layer_height: 0.2, layer_height: 0.2, foliation: None })
                .unwrap();
        let params = RegionParams { first_layer_shrink: 0.15, ..PARAMS };
        let regions = split(&sections, &Field::uniform(params)).unwrap();
        let side = 10.0 - 2.0 * drawn_in - 0.4;
        let wall = area(&regions.passes[0].walls[0]);
        assert!(close(wall, side * side), "lean {lean}: {wall} for {}", side * side);
    }
}

#[test]
fn the_first_layer_is_wider_and_the_top_has_one_wall() {
    let mesh = Mesh { bodies: vec![cuboid("c", [0.0; 3], [10.0, 10.0, 2.0])], ..Mesh::default() };
    let sections =
        section(&mesh, &Layering { first_layer_height: 0.2, layer_height: 0.2, foliation: None }).unwrap();
    let params = RegionParams { first_layer_width: 0.5, one_wall_on_top: true, ..PARAMS };
    let regions = split(&sections, &Field::uniform(params.clone())).unwrap();
    assert!(close(area(&regions.passes[0].walls[0]), 9.5 * 9.5));
    let top = regions.passes.last().unwrap();
    // Nothing covers the top layer: its inner walls are drawn nowhere.
    assert!(top.inner_walls_within.as_ref().is_some_and(|r| r.is_empty()));
    let s = 0.4 - 0.2 * (1.0 - std::f64::consts::FRAC_PI_4);
    let side = 10.0 - 2.0 * (0.2 + s / 2.0);
    assert!(close(area(&top.top_surface), side * side), "{}", area(&top.top_surface));
    assert!(regions.passes[8].inner_walls_within.as_ref().is_some_and(|r| !r.is_empty()));
}

#[test]
fn a_band_narrower_than_the_sparse_gap_is_not_a_bridge() {
    // A wide block whose top shells start early over a narrow step: the step's ring over the
    // sparse infill below is 1 mm wide, under the 2 mm gap between sparse lines.
    let mesh = Mesh {
        bodies: vec![
            cuboid("base", [0.0; 3], [20.0, 20.0, 2.0]),
            cuboid("step", [0.0, 0.0, 2.0], [20.0, 1.9, 3.0]),
        ],
        ..Mesh::default()
    };
    let sections =
        section(&mesh, &Layering { first_layer_height: 0.2, layer_height: 0.2, foliation: None }).unwrap();
    let regions = split(&sections, &Field::uniform(PARAMS.clone())).unwrap();
    for layer in &regions.passes {
        let a = area(&layer.bridge_on_sparse);
        assert!(a == 0.0 || a > 10.0, "layer {}: a {a} mm² sliver of bridge", layer.index);
    }
}

#[test]
fn small_pieces_of_sparse_are_solid() {
    // Inside its walls a 5 × 5 mm post leaves 3.3² = 11 mm² (under 15: solid); a 10 × 10 mm
    // post leaves 69 mm² (sparse).
    for (side, sparse) in [(5.0, false), (10.0, true)] {
        let mesh = Mesh { bodies: vec![cuboid("post", [0.0; 3], [side, side, 3.0])], ..Mesh::default() };
        let sections =
            section(&mesh, &Layering { first_layer_height: 0.2, layer_height: 0.2, foliation: None })
                .unwrap();
        let regions = split(&sections, &Field::uniform(PARAMS.clone())).unwrap();
        let middle = &regions.passes[7];
        assert_eq!(!middle.sparse.is_empty(), sparse, "{side} mm post");
        assert!(!middle.solid.is_empty() || sparse);
    }
}

#[test]
fn a_thin_rib_stands_on_solid() {
    // A 1 mm rib along a 20 mm block: its two walls fill it, it has no inside. The three layers
    // under it are top shells, under the rib as elsewhere: the rib stands on solid.
    let mesh = Mesh {
        bodies: vec![
            cuboid("block", [0.0; 3], [20.0, 20.0, 3.0]),
            cuboid("rib", [2.0, 9.5, 3.0], [18.0, 10.5, 4.0]),
        ],
        ..Mesh::default()
    };
    let sections =
        section(&mesh, &Layering { first_layer_height: 0.2, layer_height: 0.2, foliation: None }).unwrap();
    let regions = split(&sections, &Field::uniform(PARAMS.clone())).unwrap();
    // Layers 12 to 14 (z 2.4 to 3) have the rib among their three layers above. Taken by its
    // section, the rib once left them a 16 mm² strip of sparse under it, over the 15 mm² minimum.
    for layer in &regions.passes[12..15] {
        assert!(layer.sparse.is_empty(), "layer {}: sparse {}", layer.index, area(&layer.sparse));
        assert!(!layer.solid.is_empty() || !layer.bridge_on_sparse.is_empty(), "layer {}", layer.index);
    }
    // Deeper, the whole inside is sparse again.
    assert!(area(&regions.passes[8].sparse) > 200.0);
}

#[test]
fn a_skin_runs_on_under_a_narrow_post() {
    // A post 7 mm wide on a 40 mm plate: under it the inside goes on, and the plate's skin left a
    // hole there, every strand stopping on one side and starting again on the other. A skin that
    // spans 10 mm runs on across it; the post above stays sparse, and so does the skin's hole
    // under a post wider than the span.
    for (side, runs_on) in [(7.0, true), (20.0, false)] {
        let mesh = Mesh {
            bodies: vec![
                cuboid("plate", [0.0; 3], [40.0, 40.0, 3.0]),
                cuboid("post", [10.0, 10.0, 3.0], [10.0 + side, 10.0 + side, 6.0]),
            ],
            ..Mesh::default()
        };
        let sections =
            section(&mesh, &Layering { first_layer_height: 0.2, layer_height: 0.2, foliation: None })
                .unwrap();
        let params = RegionParams { skin_span: 10.0, ..PARAMS };
        let regions = split(&sections, &Field::uniform(params)).unwrap();
        // Layers 12 to 14 are the skin, 8 the plate's inside, 20 the post's.
        for layer in &regions.passes[12..15] {
            assert_eq!(layer.sparse.is_empty(), runs_on, "{side} mm post, layer {}", layer.index);
        }
        assert!(area(&regions.passes[8].sparse) > 1000.0);
        assert!(area(&regions.passes[20].sparse) > 20.0, "{side} mm post");
    }
}

#[test]
fn an_island_of_infill_runs_on_whatever_stands_beside_it() {
    // A band 3 mm wide lies along a wide skin, and past its other side the corner of a square
    // island, rounded by the span's half. Opened with the band, the square would grow back a sharp
    // corner over it, and every island of the plate would be opened for the one skin.
    let along = |u: f64, v: f64| [(u + v) * FRAC_1_SQRT_2, (u - v) * FRAC_1_SQRT_2];
    let block =
        |u0: f64, u1: f64, v: f64| vec![vec![along(u0, v), along(u1, v), along(u1, -v), along(u0, -v)]];
    let arc = (0..=16).map(|k| f64::from(k) * FRAC_PI_2 / 16.0);
    let corner = arc.map(|a| [35.0 + 5.0 * a.cos(), 35.0 + 5.0 * a.sin()]);
    let square = vec![[[0.0, 0.0], [40.0, 0.0]].into_iter().chain(corner).chain([[0.0, 40.0]]).collect()];
    // The rounding ends 35 √2 + 5 = 54.5 mm out along the diagonal, the sharp corner 56.6 mm.
    let band = block(55.0, 58.0, 10.0);
    let skin = vec![block(58.0, 78.0, 10.0)];
    let alone = runs_on(&skin, &vec![band.clone()], 10.0).unwrap();
    assert!(close(area(&alone), 60.0), "{}", area(&alone));
    assert_eq!(runs_on(&skin, &vec![square, band], 10.0).unwrap(), alone);
}

#[test]
fn a_band_narrower_than_the_sparse_gap_is_solid() {
    // Within its walls a rail 3 mm wide leaves a band 1.3 mm wide, over the smallest sparse area
    // but under the 2 mm between sparse lines: solid all along. One 5 mm wide leaves 3.3 mm.
    for (width, sparse) in [(3.0, false), (5.0, true)] {
        let rail = cuboid("rail", [0.0; 3], [40.0, width, 3.0]);
        let mesh = Mesh { bodies: vec![rail], ..Mesh::default() };
        let sections =
            section(&mesh, &Layering { first_layer_height: 0.2, layer_height: 0.2, foliation: None })
                .unwrap();
        let middle = &split(&sections, &Field::uniform(PARAMS.clone())).unwrap().passes[7];
        assert_eq!(!middle.sparse.is_empty(), sparse, "{width} mm rail");
        assert_eq!(middle.solid.is_empty(), sparse, "{width} mm rail");
    }
}

#[test]
fn a_ring_under_a_slope_is_no_skin_to_run_on() {
    // A stepped cone, 1 mm in at every step of three layers: each step's shells are a ring as
    // narrow, and its core stays sparse although narrower than the span.
    let steps = (0..4).map(|k| {
        let (a, z) = (f64::from(k), 0.6 * f64::from(k));
        cuboid("step", [a, a, z], [16.0 - a, 16.0 - a, z + 0.6])
    });
    let mesh = Mesh { bodies: steps.collect(), ..Mesh::default() };
    let sections =
        section(&mesh, &Layering { first_layer_height: 0.2, layer_height: 0.2, foliation: None }).unwrap();
    let split_by = |skin_span| {
        split(&sections, &Field::uniform(RegionParams { skin_span, ..PARAMS })).unwrap().passes[4].clone()
    };
    assert!(area(&split_by(0.0).sparse) > 50.0);
    assert_eq!(split_by(14.0), split_by(0.0));
}

#[test]
fn each_shape_splits_by_the_parameters_at_its_centre() {
    let mesh = Mesh {
        bodies: vec![
            cuboid("a", [0.0; 3], [10.0, 10.0, 2.0]),
            cuboid("b", [20.0, 0.0, 0.0], [30.0, 10.0, 2.0]),
        ],
        ..Mesh::default()
    };
    let sections =
        section(&mesh, &Layering { first_layer_height: 0.2, layer_height: 0.2, foliation: None }).unwrap();
    let tuning: layercraft_tune::Tuning =
        serde_json::from_str(r#"[{"within": {"x": [15, 40]}, "set": {"region": {"walls": 1}}}]"#).unwrap();
    let field = Field::new(PARAMS.clone(), &tuning, "region").unwrap();
    let layer = &split(&sections, &field).unwrap().passes[4];
    // Both cubes have their outer wall; only the left one, untouched, an inner wall.
    assert_eq!(layer.walls[0].len(), 2);
    assert_eq!(layer.walls[1].len(), 1);
    assert!(layer.walls[1][0][0].iter().all(|p| p[0] < 10.0));
    // The right cube's inside starts one wall in: more sparse infill than the left one's.
    let sparse_x = |lo: f64, hi: f64| -> f64 {
        layer.sparse.iter().filter(|s| (lo..hi).contains(&s[0][0][0])).map(|s| area(&vec![s.clone()])).sum()
    };
    assert!(sparse_x(15.0, 40.0) > sparse_x(-1.0, 15.0) + 1.0);
}

/// Supports as the X2D's process sets them: 0.2 mm under and over the part, 0.35 mm beside it,
/// two interface layers, any bridge held at both ends left to bridge.
const SUPPORTS: SupportParams = SupportParams {
    max_bridge: None,
    top_gap: 0.2,
    bottom_gap: 0.2,
    xy_gap: 0.35,
    interface_layers: 2,
    on_plate_only: false,
    column_material: None,
    interface_material: None,
};

fn supported(bodies: Vec<layercraft_mesh::Body>, supports: SupportParams) -> Regions {
    supported_in(Mesh { bodies, ..Mesh::default() }, supports)
}

fn supported_in(mesh: Mesh, supports: SupportParams) -> Regions {
    let sections =
        section(&mesh, &Layering { first_layer_height: 0.2, layer_height: 0.2, foliation: None }).unwrap();
    split(&sections, &Field::uniform(RegionParams { supports, ..PARAMS })).unwrap()
}

/// The bodies in grey, material 0, and pink, material 1.
fn grey_and_pink(bodies: Vec<layercraft_mesh::Body>) -> Mesh {
    let colour = |c: &str| layercraft_mesh::Material { colour: Some(c.into()) };
    Mesh { bodies, materials: vec![colour("#808080"), colour("#F5A0C0")] }
}

fn in_pink(body: layercraft_mesh::Body) -> layercraft_mesh::Body {
    layercraft_mesh::Body { material: 1, ..body }
}

/// The materials of the passes of layer `index`, in order.
fn materials_of(regions: &Regions, index: usize) -> Vec<usize> {
    regions.passes.iter().filter(|p| p.index == index).map(|p| p.material).collect()
}

#[test]
fn two_colours_side_by_side_meet_on_the_bed() {
    // Two 5 × 10 mm halves of a slab: each is drawn in on its three free sides, not on the fourth.
    let half = |x: f64| cuboid("half", [x, 0.0, 0.0], [x + 5.0, 10.0, 1.0]);
    let mesh = grey_and_pink(vec![half(0.0), in_pink(half(5.0))]);
    let sections =
        section(&mesh, &Layering { first_layer_height: 0.2, layer_height: 0.2, foliation: None }).unwrap();
    let params = RegionParams { first_layer_shrink: 0.15, ..PARAMS };
    let regions = split(&sections, &Field::uniform(params)).unwrap();
    for pass in regions.passes.iter().filter(|p| p.index == 0) {
        assert!(close(area(&pass.walls[0]), (5.0 - 0.15 - 0.4) * (10.0 - 0.3 - 0.4)));
    }
    assert_eq!(materials_of(&regions, 0), [0, 1]);
}

/// The passes that lay columns or their interface.
fn holding(regions: &Regions) -> Vec<&RegionPass> {
    regions.passes.iter().filter(|p| !p.supports.is_empty() || !p.support_interface.is_empty()).collect()
}

/// A T: a 4 × 4 mm stem 10 mm high under a 20 × 4 mm bar, 7.8 mm past the stem's side and the
/// half bead its edge may reach on either side.
fn tee() -> Vec<layercraft_mesh::Body> {
    vec![
        cuboid("stem", [-2.0, -2.0, 0.0], [2.0, 2.0, 10.0]),
        cuboid("bar", [-10.0, -2.0, 10.0], [10.0, 2.0, 12.0]),
    ]
}

#[test]
fn a_cantilever_stands_on_supports_down_to_the_plate() {
    let regions = supported(tee(), SUPPORTS);
    // The bar's first layer is 50 (z 10 to 10.2), laid flat on the columns as solid, not as
    // strands hanging over air; the columns' top is layer 48, at 9.8, 0.2 mm of air under the
    // bar. Each column runs from the stem's side, 0.35 mm off, to the bar's end: 7.65 × 4 mm,
    // twice.
    let column = 2.0 * 7.65 * 4.0;
    for layer in &regions.passes {
        let (body, interface) = (area(&layer.supports), area(&layer.support_interface));
        let (want_body, want_interface) = match layer.index {
            0..=46 => (column, 0.0),
            47 | 48 => (0.0, column),
            _ => (0.0, 0.0),
        };
        assert!(close(body, want_body), "layer {}: body {body}", layer.index);
        assert!(close(interface, want_interface), "layer {}: interface {interface}", layer.index);
        // Never inside the part, nor nearer it than the gap.
        let part = offset(&regions.passes[layer.index].walls[0], 0.2 + 0.35 - 1e-3).unwrap();
        let both = union(&layer.supports, &layer.support_interface).unwrap();
        assert!(area(&intersection(&both, &part).unwrap()) < 1e-6, "layer {}", layer.index);
    }
    let bar = &regions.passes[50];
    assert!(bar.bridge.is_empty(), "the bar hangs {} mm² of strands", area(&bar.bridge));
    assert!(area(&bar.solid) > column / 2.0, "the bar's first layer is not solid");
}

#[test]
fn the_interface_in_a_material_of_its_own_takes_a_pass_of_it() {
    // The T in material 0, its columns' interface in material 1: on layers 47 and 48 a pass of
    // material 1 holds the interface and nothing else, the bodies stay with the part's pass,
    // and the passes start with the material the layer before ended in.
    let regions = supported(tee(), SupportParams { interface_material: Some(1), ..SUPPORTS });
    let of =
        |index: usize| -> Vec<&RegionPass> { regions.passes.iter().filter(|l| l.index == index).collect() };
    for index in [47, 48] {
        let passes = of(index);
        let materials: Vec<usize> = passes.iter().map(|p| p.material).collect();
        assert_eq!(materials, if index == 47 { [0, 1] } else { [1, 0] }, "layer {index}");
        for pass in passes {
            let own = pass.material == 1;
            assert_eq!(!pass.support_interface.is_empty(), own, "layer {index}");
            assert!(pass.supports.is_empty(), "layer {index}");
            assert_eq!(pass.walls.iter().all(Vec::is_empty), own, "layer {index}");
        }
    }
    assert!(of(46).iter().all(|p| p.material == 0) && !of(46).iter().all(|p| p.supports.is_empty()));
    assert!(of(49).iter().all(|p| p.material == 0));
}

#[test]
fn the_columns_keep_their_filament_whatever_the_order_of_the_passes() {
    // The T in material 0 beside a post in material 1, every layer laid in both: the passes
    // start with the material the layer before ended in, but the columns and their interface,
    // whose layers print both materials alike, stay in the least, material 0, over their whole
    // height.
    let mut bodies = tee();
    bodies.push(in_pink(cuboid("post", [20.0, -2.0, 0.0], [24.0, 2.0, 12.0])));
    let regions = supported_in(grey_and_pink(bodies), SUPPORTS);
    let held = holding(&regions);
    assert_eq!(held.iter().map(|p| p.index).max(), Some(48));
    assert!(
        held.iter().all(|p| p.material == 0),
        "{:?}",
        held.iter().map(|p| (p.index, p.material)).collect::<Vec<_>>()
    );
    let firsts = regions.layers().filter(|passes| passes.first().is_some_and(|p| p.material == 1)).count();
    assert!(firsts > 10, "the passes' order changes from layer to layer: {firsts}");
    // Asked for in material 1, they stay in it.
    let regions = supported(tee(), SupportParams { column_material: Some(1), ..SUPPORTS });
    assert!(regions.passes.iter().filter(|p| !p.supports.is_empty()).all(|p| p.material == 1));
}

#[test]
fn columns_under_a_part_on_a_base_of_another_material_take_the_parts_filament() {
    // The T in pink on a grey base 1 mm high under its stem: the columns stand on the plate,
    // their body on layers 0 to 46, of which the base prints on 5 and the T on the 42 above.
    // They are pink, over their whole height: above the base, every layer is one pass, and
    // only the base's layers change filament.
    let bodies = vec![
        cuboid("base", [-2.0, -2.0, 0.0], [2.0, 2.0, 1.0]),
        in_pink(cuboid("stem", [-2.0, -2.0, 1.0], [2.0, 2.0, 10.0])),
        in_pink(cuboid("bar", [-10.0, -2.0, 10.0], [10.0, 2.0, 12.0])),
    ];
    let regions = supported_in(grey_and_pink(bodies.clone()), SUPPORTS);
    let held = holding(&regions);
    assert_eq!(held.iter().map(|p| p.index).collect::<Vec<_>>(), (0..=48).collect::<Vec<_>>());
    assert!(held.iter().all(|p| p.material == 1));
    for index in 0..=59 {
        let want: &[usize] = if index < 5 { &[0, 1] } else { &[1] };
        let mut materials = materials_of(&regions, index);
        materials.sort_unstable();
        assert_eq!(materials, want, "layer {index}");
    }
    // In the first filament, as asked, they take a pass of it on every layer.
    let regions = supported_in(grey_and_pink(bodies), SupportParams { column_material: Some(0), ..SUPPORTS });
    assert!(holding(&regions).iter().all(|p| p.material == 0));
    assert_eq!(materials_of(&regions, 20).len(), 2);
}

#[test]
fn each_column_takes_the_filament_of_its_own_layers() {
    // A grey T 12 mm high beside a pink one 22 mm high: the grey T's columns, whose layers
    // print both, stay grey; the pink T's, whose body reaches past the grey T, are pink. On a
    // layer they share, each is in its own filament's pass.
    let mut bodies = tee();
    bodies.extend([
        in_pink(cuboid("tall stem", [38.0, -2.0, 0.0], [42.0, 2.0, 20.0])),
        in_pink(cuboid("tall bar", [30.0, -2.0, 20.0], [50.0, 2.0, 22.0])),
    ]);
    let regions = supported_in(grey_and_pink(bodies), SUPPORTS);
    let column = 2.0 * 7.65 * 4.0;
    let at = |index: usize, material: usize| {
        regions.passes.iter().find(|p| p.index == index && p.material == material).unwrap()
    };
    for (material, side) in [(0, -20.0..20.0), (1, 20.0..60.0)] {
        let pass = at(20, material);
        assert!(close(area(&pass.supports), column), "material {material}: {}", area(&pass.supports));
        assert!(
            pass.supports.iter().flatten().flatten().all(|p| side.contains(&p[0])),
            "material {material}"
        );
    }
    assert!(holding(&regions).iter().filter(|p| p.index > 48).all(|p| p.material == 1));
    assert!(close(area(&at(90, 1).supports), column));
}

#[test]
fn a_bridge_held_at_both_ends_needs_no_support_unless_it_is_too_long() {
    // A 20 mm deck on two 4 mm pillars: its strands span the 12 mm between them, 12.4 mm long
    // with a bead's reach onto each pillar.
    let deck = || {
        vec![
            cuboid("left", [-10.0, -2.0, 0.0], [-6.0, 2.0, 10.0]),
            cuboid("right", [6.0, -2.0, 0.0], [10.0, 2.0, 10.0]),
            cuboid("deck", [-10.0, -2.0, 10.0], [10.0, 2.0, 12.0]),
        ]
    };
    let total =
        |r: &Regions| r.passes.iter().map(|l| area(&l.supports) + area(&l.support_interface)).sum::<f64>();
    assert_eq!(total(&supported(deck(), SUPPORTS)), 0.0);
    assert_eq!(total(&supported(deck(), SupportParams { max_bridge: Some(20.0), ..SUPPORTS })), 0.0);
    // Shorter than the span, or 0, which holds every strand up: the 11.3 × 4 mm between the
    // pillars, 0.35 mm off each, stands on columns, layers 0 to 47.
    for max_bridge in [Some(10.0), Some(0.0)] {
        let regions = supported(deck(), SupportParams { max_bridge, ..SUPPORTS });
        let layer = &regions.passes[20];
        assert!(close(area(&layer.supports), 11.3 * 4.0), "{max_bridge:?}: {}", area(&layer.supports));
    }
}

#[test]
fn a_column_stands_on_the_part_or_only_on_the_plate() {
    // The T over a 20 × 4 mm base 2 mm high: the columns stand on the base, 0.2 mm above it.
    let mut bodies = tee();
    bodies[0] = cuboid("stem", [-2.0, -2.0, 2.0], [2.0, 2.0, 10.0]);
    bodies.push(cuboid("base", [-10.0, -2.0, 0.0], [10.0, 2.0, 2.0]));
    let regions = supported(bodies.clone(), SUPPORTS);
    // Layers 0 to 9 are the base, 10 the gap over it; the columns start on layer 11.
    assert!(regions.passes[..11].iter().all(|l| l.supports.is_empty()));
    assert!(close(area(&regions.passes[11].supports), 2.0 * 7.65 * 4.0));
    // Only on the plate, no column can stand under the bar: it would fall, and nothing is split.
    let sections = section(
        &Mesh { bodies, ..Mesh::default() },
        &Layering { first_layer_height: 0.2, layer_height: 0.2, foliation: None },
    )
    .unwrap();
    let plate_only = RegionParams { supports: SupportParams { on_plate_only: true, ..SUPPORTS }, ..PARAMS };
    let refused = split(&sections, &Field::uniform(plate_only)).unwrap_err();
    assert!(matches!(refused, RegionError::Unheld { layer: 51, .. }), "{refused}");
}

#[test]
fn a_layer_that_hangs_where_no_column_can_stand_is_refused() {
    // A 4 mm square first layer under a 20 mm wide second one: nothing lies under the second's
    // overhang for a column to stand on, and the 0.2 mm gap leaves it no room either.
    let bodies = vec![
        cuboid("foot", [-2.0, -2.0, 0.0], [2.0, 2.0, 0.2]),
        cuboid("slab", [-10.0, -2.0, 0.2], [10.0, 2.0, 1.0]),
    ];
    let sections = section(
        &Mesh { bodies, ..Mesh::default() },
        &Layering { first_layer_height: 0.2, layer_height: 0.2, foliation: None },
    )
    .unwrap();
    let refused = split(&sections, &Field::uniform(PARAMS.clone())).unwrap_err();
    match refused {
        RegionError::Unheld { layer, z, area } => {
            assert_eq!(layer, 2);
            assert!((z - 0.4).abs() < 1e-9 && area > 40.0, "z {z}, area {area}");
        }
        other => panic!("{other}"),
    }
    // A T's bar on supports down to the plate, and a deck bridged between pillars, are held.
    assert!(
        split(
            &section(
                &Mesh { bodies: tee(), ..Mesh::default() },
                &Layering { first_layer_height: 0.2, layer_height: 0.2, foliation: None }
            )
            .unwrap(),
            &Field::uniform(PARAMS.clone())
        )
        .is_ok()
    );
}

#[test]
fn bad_support_params_are_refused() {
    let mesh = Mesh { bodies: vec![cuboid("c", [0.0; 3], [1.0; 3])], ..Mesh::default() };
    let sections =
        section(&mesh, &Layering { first_layer_height: 0.2, layer_height: 0.2, foliation: None }).unwrap();
    for bad in [
        SupportParams { top_gap: f64::NAN, ..SUPPORTS },
        SupportParams { xy_gap: -1.0, ..SUPPORTS },
        SupportParams { max_bridge: Some(f64::INFINITY), ..SUPPORTS },
        SupportParams { interface_layers: 1_000, ..SUPPORTS },
        // A column is a hollow shell: without an interface, nothing would span it under the roof.
        SupportParams { interface_layers: 0, ..SUPPORTS },
    ] {
        assert!(split(&sections, &Field::uniform(RegionParams { supports: bad, ..PARAMS })).is_err());
    }
}

#[test]
fn materials_split_into_passes_judged_against_the_whole_layer() {
    // A 10 × 10 × 2 base and a 4 × 4 inlay of another material from z = 1 to 3, set into it.
    let base = cuboid("base", [0.0; 3], [10.0, 10.0, 2.0]);
    let inlay = layercraft_mesh::Body { material: 1, ..cuboid("inlay", [2.0, 2.0, 1.0], [6.0, 6.0, 3.0]) };
    let colour = |c: &str| layercraft_mesh::Material { colour: Some(c.into()) };
    let mesh = Mesh { bodies: vec![base, inlay], materials: vec![colour("#0A2989"), colour("#FEC600")] };
    let sections =
        section(&mesh, &Layering { first_layer_height: 0.2, layer_height: 0.2, foliation: None }).unwrap();
    let regions = split(&sections, &Field::uniform(PARAMS.clone())).unwrap();
    let passes =
        |i: usize| regions.passes.iter().filter(|l| l.index == i).map(|l| l.material).collect::<Vec<_>>();
    // Below the inlay, one pass; beside it, both, each layer starting with the material the one
    // before ended with; above the base, the inlay alone.
    assert_eq!(passes(4), [0]);
    assert_eq!(passes(5), [0, 1]);
    assert_eq!(passes(6), [1, 0]);
    assert_eq!(passes(7), [0, 1]);
    assert_eq!(passes(10), [1]);
    // The base's layer under the inlay is covered by it: no top surface there.
    let under = regions.passes.iter().find(|l| l.index == 4).unwrap();
    assert!(area(&under.top_surface) < 1e-9);
    // Each pass has walls of its own: the inlay's outer wall runs 0.2 mm inside its 4 mm square,
    // the base's around both its outline and the inlay's hole.
    let side = regions.passes.iter().find(|l| l.index == 6 && l.material == 0).unwrap();
    let inlay = regions.passes.iter().find(|l| l.index == 6 && l.material == 1).unwrap();
    assert!(close(area(&inlay.walls[0]), 3.6 * 3.6));
    assert!(close(area(&side.walls[0]), 9.6 * 9.6 - 4.4 * 4.4));
    // The top of the base, beside the inlay, is a top surface; the inlay's top layers are too.
    let last_base = regions.passes.iter().find(|l| l.index == 9 && l.material == 0).unwrap();
    assert!(area(&last_base.top_surface) > 30.0);
    let last = regions.passes.last().unwrap();
    assert_eq!((last.index, last.material), (14, 1));
    assert!(area(&last.top_surface) > 0.0);
}

#[test]
fn the_supports_under_a_turned_bridge_are_the_turned_supports() {
    // The strands of a bridge too long to hang lie across its own span, on lines through its
    // own centre, not along the plate's axes: the deck turned on the plate has its supports
    // turned with it.
    let turn = 37f64.to_radians();
    let (s, c) = turn.sin_cos();
    let at = |p: [f64; 2]| [c * p[0] - s * p[1] + 12.5, s * p[0] + c * p[1] - 7.0];
    let supports = |turned: bool| {
        let post = |x0: f64, x1: f64, z1: f64, z0: f64, name: &str| {
            let outline: Vec<[f64; 2]> = [[x0, -2.0], [x1, -2.0], [x1, 2.0], [x0, 2.0]]
                .into_iter()
                .map(|p| if turned { at(p) } else { p })
                .collect();
            layercraft_mesh::solids::prism(name, &outline, z0, z1)
        };
        let bodies = vec![
            post(-10.0, -6.0, 10.0, 0.0, "left"),
            post(6.0, 10.0, 10.0, 0.0, "right"),
            post(-10.0, 10.0, 12.0, 10.0, "deck"),
        ];
        supported(bodies, SupportParams { max_bridge: Some(10.0), ..SUPPORTS }).passes[20].supports.clone()
    };
    let (flat, turned) = (supports(false), supports(true));
    let moved: Region = flat
        .iter()
        .map(|shape| shape.iter().map(|contour| contour.iter().map(|&p| at(p)).collect()).collect())
        .collect();
    let off = area(&difference(&moved, &turned).unwrap()) + area(&difference(&turned, &moved).unwrap());
    assert!(area(&turned) > 40.0 && off < 0.01 * area(&turned), "{off} mm² off of {}", area(&turned));
}

/// The first two layers of a wall `t` thick and 10 mm long, standing on the plate, drawn in by
/// 0.1 mm on the first.
fn fin(t: f64) -> Regions {
    let mesh = Mesh { bodies: vec![cuboid("fin", [0.0; 3], [10.0, t, 0.4])], ..Mesh::default() };
    let layering = Layering { first_layer_height: 0.2, layer_height: 0.2, foliation: None };
    let p = RegionParams { first_layer_shrink: 0.1, ..PARAMS };
    split(&section(&mesh, &layering).unwrap(), &Field::uniform(p)).unwrap()
}

#[test]
fn a_shape_too_thin_for_two_walls_is_slender_and_one_too_thin_for_a_bead_is_left() {
    // Two walls stand side by side in 0.4 + s(0.4) = 0.7571 mm.
    let walled = |r: &Regions| r.passes[1].walls.iter().any(|w| !w.is_empty());
    let single = |r: &Regions| area(&r.passes[1].slender);
    for t in [0.32, 0.45, 0.75] {
        let r = fin(t);
        assert!(!walled(&r) && (single(&r) - 10.0 * t).abs() < 1e-3, "{t}: {}", single(&r));
        // Nothing else is laid there.
        assert!(r.passes[1].infill().into_iter().all(Vec::is_empty));
    }
    assert!(walled(&fin(0.77)) && single(&fin(0.77)) == 0.0);
    assert!(!walled(&fin(0.28)) && single(&fin(0.28)) == 0.0);
}

#[test]
fn a_thin_wall_on_the_plate_is_drawn_in_only_as_far_as_leaves_a_bead() {
    // 0.7 mm drawn in by 0.1 a side holds a bead of 0.4: its area is that of the shape drawn in.
    let first = |t: f64| area(&fin(t).passes[0].slender);
    assert!((first(0.7) - 9.8 * 0.5).abs() < 0.02, "{}", first(0.7));
    // 0.45 mm would leave 0.25: it stays whole.
    assert!((first(0.45) - 10.0 * 0.45).abs() < 0.02, "{}", first(0.45));
}

#[test]
fn a_brim_lies_within_its_width_of_the_foot_and_out_of_narrow_holes() {
    let square = |x: f64, side: f64| vec![[x, x], [x + side, x], [x + side, x + side], [x, x + side]];
    let hole = |x: f64, side: f64| square(x, side).into_iter().rev().collect::<Vec<_>>();
    let p = RegionParams { brim: BrimParams { width: 3.0, gap: 0.1 }, ..PARAMS };
    // A block with a hole 2.5 mm wide, narrower than the brim, and one 10 mm wide.
    let foot = vec![vec![square(0.0, 40.0), hole(5.0, 2.5), hole(20.0, 10.0)]];
    let loops = brim::loops(&foot, &p, 0.2).unwrap();
    // 2.9 mm of beads 0.4 wide, 0.3571 apart.
    assert_eq!(loops.len(), 8);
    for (k, centre) in loops.iter().enumerate() {
        let out = 0.1 + 0.2 + k as f64 * bead_spacing(0.4, 0.2);
        // Round the block and in its wide hole, never in the narrow one.
        let [ring] = centre.as_slice() else { panic!("{} pieces", centre.len()) };
        assert_eq!(ring.len(), 2, "loop {k}");
        let low = |c: &Vec<[f64; 2]>| c.iter().map(|p| p[0]).fold(f64::MAX, f64::min);
        assert!((low(&ring[0]) + out).abs() < 1e-3 && (low(&ring[1]) - 20.0 - out).abs() < 1e-3);
    }
    // What stands farther off changes nothing here.
    let far = vec![vec![square(60.0, 5.0)]];
    let both = brim::loops(&[foot.clone(), far.clone()].concat(), &p, 0.2).unwrap();
    for ((all, one), other) in both.iter().zip(&loops).zip(brim::loops(&far, &p, 0.2).unwrap()) {
        let apart = [one.clone(), other].concat();
        assert!(area(&difference(all, &apart).unwrap()) + area(&difference(&apart, all).unwrap()) < 1e-3);
    }
    // None unless asked for.
    assert!(brim::loops(&foot, &PARAMS, 0.2).unwrap().is_empty());
}
