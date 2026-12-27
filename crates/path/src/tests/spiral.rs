//! Shapes one bead wide, and the spirals their rings make: the volume they lay, where they climb,
//! and which layers stay loops.

use super::*;
use layercraft_geom::{bead_spacing, distance};
use std::f64::consts::TAU;

const H: f64 = 0.2;

/// A ring `wall` thick about `centre`, its middle at the radius `r(angle)`: corners enough for its
/// sides to stray a micrometre from the round.
fn ring(centre: Point, wall: f64, r: &dyn Fn(f64) -> f64) -> layercraft_geom::Shape {
    let side = |off: f64| -> Vec<Point> {
        (0..720)
            .map(|k| TAU * k as f64 / 720.0)
            .map(|a| [centre[0] + (r(a) + off) * a.cos(), centre[1] + (r(a) + off) * a.sin()])
            .collect()
    };
    let mut hole = side(-wall / 2.0);
    hole.reverse();
    vec![side(wall / 2.0), hole]
}

fn disc(r: f64) -> Region {
    vec![vec![(0..90).map(|k| TAU * k as f64 / 90.0).map(|a| [r * a.cos(), r * a.sin()]).collect()]]
}

/// A flat layer, a disc, then one layer of the slender shapes of each of `layers`.
fn traced(layers: &[Region]) -> Paths {
    traced_on(disc(30.0), layers)
}

fn traced_on(base: Region, layers: &[Region]) -> Paths {
    let base = RegionPass { top: H, height: H, solid: base, ..RegionPass::default() };
    let mut passes = vec![base];
    for (i, shapes) in layers.iter().enumerate() {
        let below =
            passes.last().map(|p| if p.slender.is_empty() { p.solid.clone() } else { p.slender.clone() });
        passes.push(RegionPass {
            index: i + 1,
            top: H * (i + 2) as f64,
            height: H,
            slender: shapes.clone(),
            below,
            ..RegionPass::default()
        });
    }
    trace(&Regions { carrier: Default::default(), passes }, &Field::uniform(PATHS)).unwrap()
}

/// The plastic a bead of stations lays, over the slab of one whole layer: its spacing times its
/// slab, integrated along it.
fn laid(path: &Path) -> f64 {
    let ends = path.points.windows(2).zip(path.stations.windows(2));
    ends.map(|(p, s)| {
        let at = |s: &Station| bead_spacing(s.width, H) * s.slab * H;
        distance(p[0], p[1]) * (at(&s[0]) + at(&s[1])) / 2.0
    })
    .sum()
}

fn climbs(paths: &Paths) -> Vec<Climb> {
    paths.passes.iter().map(|p| p.climb).collect()
}

#[test]
fn a_shape_too_thin_for_two_walls_is_one_bead_as_wide_as_it_is() {
    for wall in [0.35, 0.45, 0.7] {
        let paths = traced(&[vec![ring([0.0; 2], wall, &|_| 20.0)]]);
        let [bead] = paths.passes[1].paths.as_slice() else { panic!("one bead") };
        assert!(bead.closed && bead.role == Role::OUTER_WALL);
        assert!((bead.width - wall).abs() < 2e-3, "{} for {wall}", bead.width);
        assert!(bead.points.iter().all(|p| (p[0].hypot(p[1]) - 20.0).abs() < 0.013));
        // One ring alone is a loop.
        assert_eq!(climbs(&paths), [Climb::Level; 2]);
    }
}

#[test]
fn a_shape_thicker_at_one_end_is_a_bead_wider_there() {
    let wedge: Region = vec![vec![vec![[0.0, -0.2], [20.0, -0.3], [20.0, 0.3], [0.0, 0.2]]]];
    let paths = traced(&[wedge]);
    let [bead] = paths.passes[1].paths.as_slice() else { panic!("one bead") };
    assert_eq!(bead.stations.len(), bead.points.len());
    for (p, s) in bead.points.iter().zip(&bead.stations).filter(|(p, _)| (1.0..19.0).contains(&p[0])) {
        assert!((s.width - (0.4 + 0.01 * p[0])).abs() < 5e-3, "{} at {}", s.width, p[0]);
        assert_eq!((s.drop, s.slab), (0.0, 1.0));
    }
}

#[test]
fn rings_wind_into_one_climbing_bead_that_lays_what_they_would() {
    let n = 6;
    let paths = traced(&vec![vec![ring([0.0; 2], 0.45, &|_| 20.0)]; n]);
    let mut wanted = vec![Climb::Level, Climb::Starts];
    wanted.extend(vec![Climb::RunsOn; n - 1]);
    assert_eq!(climbs(&paths), wanted);
    let turns: Vec<&Path> = paths.passes[1..].iter().map(|p| &p.paths[0]).collect();
    // Each turn begins where the last one ends.
    for w in turns.windows(2) {
        assert_eq!(w[0].points.last(), w[1].points.first());
    }
    // The height grows with the length: from the layer below's top to its own.
    for turn in &turns[..n - 1] {
        let whole = polyline_length(&turn.points);
        let mut length = 0.0;
        for (i, s) in turn.stations.iter().enumerate() {
            length += if i == 0 { 0.0 } else { distance(turn.points[i - 1], turn.points[i]) };
            assert!((s.drop - H * (1.0 - length / whole)).abs() < 1e-3, "{} at {length}", s.drop);
        }
    }
    // The first turn swells from nothing, those between are full, the last goes round twice and
    // thins out on the top.
    let slabs = |t: &Path| (t.stations[0].slab, t.stations[t.stations.len() - 1].slab);
    assert_eq!(slabs(turns[0]).0, 0.0);
    assert!((slabs(turns[0]).1 - 1.0).abs() < 1e-9);
    assert!(turns[1..n - 1].iter().all(|t| t.stations.iter().all(|s| (s.slab - 1.0).abs() < 1e-3)));
    let last = turns[n - 1];
    assert!(slabs(last).1.abs() < 1e-9 && last.stations.last().unwrap().drop == 0.0);
    // In all, the plastic of the loops.
    let loops = n as f64 * TAU * 20.0 * bead_spacing(0.45, H) * H;
    let spiral: f64 = turns.iter().map(|t| laid(t)).sum();
    assert!((spiral / loops - 1.0).abs() < 2e-3, "{spiral} for {loops}");
}

#[test]
fn a_leaning_spiral_lies_between_its_layers_and_one_too_steep_stays_loops() {
    let cone = |step: f64| -> Paths {
        traced(&(0..6).map(|i| vec![ring([0.0; 2], 0.45, &|_| 20.0 + step * i as f64)]).collect::<Vec<_>>())
    };
    // 45°: each ring a layer's height out from the one below, within half a bead of it.
    let paths = cone(0.2);
    assert_eq!(climbs(&paths)[1..], [&[Climb::Starts][..], &[Climb::RunsOn; 5]].concat());
    for (i, pass) in paths.passes.iter().enumerate().skip(2) {
        let bead = &pass.paths[0];
        for (p, s) in bead.points.iter().zip(&bead.stations) {
            let r = 20.0 + 0.2 * ((i - 1) as f64 - s.drop / H);
            assert!((p[0].hypot(p[1]) - r).abs() < 0.013, "pass {i}: {} for {r}", p[0].hypot(p[1]));
        }
    }
    // Past half a bead's width a layer, the bead's middle would hang over the air.
    assert_eq!(climbs(&cone(0.23)), [Climb::Level; 7]);
}

#[test]
fn only_a_long_ring_alone_on_its_layer_winds() {
    let round = |r: f64, x: f64| ring([x, 0.0], 0.45, &|_| r);
    // Two rings side by side; a ring too short to cool, 63 mm where 80 are asked.
    assert_eq!(climbs(&traced(&vec![vec![round(15.0, -20.0), round(15.0, 20.0)]; 4])), [Climb::Level; 5]);
    assert_eq!(climbs(&traced(&vec![vec![round(10.0, 0.0)]; 4])), [Climb::Level; 5]);
    // An open wall: no ring.
    let open: Region = vec![vec![vec![[0.0, 0.0], [90.0, 0.0], [90.0, 0.45], [0.0, 0.45]]]];
    assert_eq!(climbs(&traced(&vec![open; 4])), [Climb::Level; 5]);
    // A second ring from the fourth layer on: the spiral ends level under it.
    let one = vec![round(15.0, -20.0)];
    let two = vec![round(15.0, -20.0), round(15.0, 20.0)];
    let paths = traced(&[one.clone(), one.clone(), one, two.clone(), two]);
    let l = Climb::Level;
    assert_eq!(climbs(&paths), [l, Climb::Starts, Climb::RunsOn, Climb::RunsOn, l, l]);
    let last = paths.passes[3].paths[0].stations.last().unwrap();
    assert!(last.drop == 0.0 && last.slab.abs() < 1e-9);
}

#[test]
fn a_spiral_turns_moves_and_mirrors_with_its_part() {
    // A pleated ring leaning out, with nothing round about it, and the same placed otherwise.
    let pleats = |a: f64| 20.0 + 1.5 * (7.0 * a).cos() + 3.0 * (2.0 * a).sin() + 2.0 * (a - 0.4).cos();
    let part = |i: usize| ring([0.0; 2], 0.45, &|a| pleats(a) + 0.05 * i as f64);
    let here = traced(&(0..5).map(|i| vec![part(i)]).collect::<Vec<_>>());
    assert_eq!(here.passes[5].climb, Climb::RunsOn);
    for (angle, mirror, shift) in [(37.0, false, [4.0, -3.0]), (110.0, true, [-2.0, 5.0])] {
        let g = placed(&[], angle, mirror, shift).0;
        let place = |region: Region| -> Region {
            let shape =
                |s: &layercraft_geom::Shape| s.iter().map(|c| placed(c, angle, mirror, shift).1).collect();
            region.iter().map(shape).collect()
        };
        let moved: Vec<Region> = (0..5).map(|i| place(vec![part(i)])).collect();
        let there = traced_on(place(disc(30.0)), &moved);
        assert_eq!(climbs(&here), climbs(&there));
        for (a, b) in here.passes.iter().zip(&there.passes).skip(1) {
            let (a, b) = (&a.paths[0], &b.paths[0]);
            for (p, s) in a.points.iter().zip(&a.stations) {
                // At the same height, the same place: compared where the turn passes nearest.
                let q = g(*p);
                let near = (0..b.points.len()).min_by(|&i, &j| {
                    let off =
                        |k: usize| distance(b.points[k], q) + 10.0 * (b.stations[k].drop - s.drop).abs();
                    off(i).total_cmp(&off(j))
                });
                let k = near.unwrap();
                assert!(distance(b.points[k], q) < 0.45, "{angle}°: {q:?} by {:?}", b.points[k]);
                assert!((b.stations[k].drop - s.drop).abs() < 2e-3, "{angle}°: {s:?} {:?}", b.stations[k]);
            }
            assert!(a.points.iter().all(|p| distance_to(g(*p), std::slice::from_ref(&b.points)) < 0.02));
        }
    }
}
