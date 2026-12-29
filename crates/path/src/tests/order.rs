//! What follows what on a layer: each hole's walls together, the last lines ending toward the
//! next island, and no stroke the nozzle's own opening would lay.

use super::*;
use crate::gap::gap_fill;
use crate::nest::nests;
use crate::tour::tour;
use layercraft_geom::{bead_spacing, disc_area, polyline_length};

/// The square loop `half` from the centre `x`, `y`.
fn square(role: Role, [x, y]: Point, half: f64) -> Path {
    let points = vec![[x - half, y - half], [x + half, y - half], [x + half, y + half], [x - half, y + half]];
    Path::new(role, 0.4, true, points)
}

#[test]
fn a_holes_walls_are_laid_before_the_next_ones() {
    // A plate with a hole at each end: the nozzle once went round both holes for their inner
    // walls, then round both again for their outer ones.
    let (left, right) = ([10.0, 10.0], [50.0, 10.0]);
    let outer = |at: Point| (0, square(Role::OUTER_WALL, at, 3.0));
    let inner = |at: Point| (1, square(Role::INNER_WALL, at, 3.35));
    let nests = nests(vec![outer(left), outer(right), inner(left), inner(right)]);
    assert_eq!(nests.len(), 2);
    for (nest, at) in nests.iter().zip([left, right]) {
        let loops: Vec<&Path> = nest.walls.iter().flatten().collect();
        assert_eq!(loops, [&inner(at).1, &outer(at).1]);
        assert_eq!(nest.start(), outer(at).1.points[0]);
    }
}

#[test]
fn a_wall_two_holes_lean_on_comes_before_both() {
    // Two holes a wall apart share the inner loop round them: neither is laid before it.
    let outer = |x: f64| (0, square(Role::OUTER_WALL, [x, 10.0], 3.0));
    let round = Path::new(
        Role::INNER_WALL,
        0.4,
        true,
        vec![[6.65, 6.65], [20.35, 6.65], [20.35, 13.35], [6.65, 13.35]],
    );
    let nests = nests(vec![outer(10.0), outer(17.0), (1, round.clone())]);
    assert_eq!(nests.len(), 1);
    assert_eq!(nests[0].walls, [vec![round], vec![outer(10.0).1, outer(17.0).1]]);
}

#[test]
fn a_tour_ends_toward_what_comes_next() {
    let dot = |x: f64| Path::new(Role::SPARSE, 0.4, false, vec![[x, 0.0]]);
    for (next, last) in [(9.0, 1.0), (-9.0, -1.0)] {
        let (mut at, mut out) = ([0.0, 0.0], Vec::new());
        tour(vec![dot(1.0), dot(-1.0)], &mut at, Some([next, 0.0]), &mut out, &laid_of(&[]));
        assert_eq!((out.len(), at), (2, [last, 0.0]));
    }
}

#[test]
fn a_strip_smaller_than_the_nozzles_opening_takes_no_bead() {
    // Strips 0.2 mm thick: 0.5 mm of one covers 0.1 mm², less than a 0.4 mm nozzle's 0.126.
    let beads = |length: f64| {
        let strip = vec![vec![vec![[0.0, 0.0], [length, 0.0], [length, 0.2], [0.0, 0.2]]]];
        let axis = |_: Point| [1.0, 0.0];
        gap_fill(&strip, |_| Role::SOLID, &axis, 0.36, 0.2, 0.012, disc_area(0.4)).unwrap()
    };
    assert!(beads(0.5).is_empty(), "{:?}", beads(0.5));
    assert!(!beads(2.0).is_empty());
}

#[test]
fn a_strip_of_changing_thickness_is_one_bead_that_widens_with_it() {
    // A strip 20 mm long, 0.2 mm thick at one end and 0.6 at the other, in one area, then in two.
    let strip = vec![vec![vec![[0.0, -0.1], [20.0, -0.3], [20.0, 0.3], [0.0, 0.1]]]];
    let h = 0.2;
    let filled = |role_at: &dyn Fn(Point) -> Role| {
        gap_fill(&strip, role_at, &|_| [1.0, 0.0], 0.36, h, 0.012, disc_area(0.4)).unwrap()
    };
    let beads = filled(&|_| Role::SOLID);
    let [bead] = beads.as_slice() else { panic!("{} beads", beads.len()) };
    assert_eq!(bead.stations.len(), bead.points.len());
    let mut laid = 0.0;
    for (p, s) in bead.points.windows(2).zip(bead.stations.windows(2)) {
        let spacing = |s: &Station| bead_spacing(s.width, h);
        laid += polyline_length(p) * (spacing(&s[0]) + spacing(&s[1])) / 2.0;
    }
    // Each side known to within the resolution, the width is to within two.
    for (p, s) in bead.points.iter().zip(&bead.stations).filter(|(p, _)| (1.0..19.0).contains(&p[0])) {
        assert!((bead_spacing(s.width, h) - (0.2 + 0.02 * p[0])).abs() < 0.024, "{s:?} at {p:?}");
    }
    assert!((laid - 8.0).abs() < 0.1, "{laid} mm² of the strip's 8");
    let two = filled(&|p| if p[0] < 10.0 { Role::SOLID } else { Role::TOP_SURFACE });
    assert_eq!(two.len(), 2);
}

#[test]
fn every_layer_goes_round_the_islands_the_same_way() {
    // Three posts in a row. Each layer began where the last one ended, to and fro: every other time
    // the nozzle came back to a post at an end as soon as it had left it, still soft.
    let post = |x: f64| cuboid("post", [x, 0.0, 0.0], [x + 8.0, 8.0, 3.0]);
    let (_, paths) = paths_of(&Mesh { bodies: vec![post(0.0), post(45.0), post(90.0)], ..Mesh::default() });
    let round = |pass: &PathPass| -> Vec<i64> {
        let outer = pass.paths.iter().filter(|p| p.role == Role::OUTER_WALL);
        outer.map(|p| (p.points[0][0] / 45.0).floor() as i64).collect()
    };
    let first = round(&paths.passes[0]);
    assert_eq!(first.len(), 3);
    for pass in &paths.passes {
        assert_eq!(round(pass), first, "layer {}", pass.index);
    }
}
