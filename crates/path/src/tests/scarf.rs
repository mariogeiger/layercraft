//! Seams that melt away: which, what they lay, and what is laid before them.

use super::*;
use layercraft_geom::distance;
use layercraft_mesh::solids::prism;
use std::f64::consts::TAU;

const LENGTH: f64 = 10.0;
const H: f64 = 0.2;

fn round(r: f64) -> Vec<Point> {
    (0..360).map(|k| TAU * k as f64 / 360.0).map(|a| [r * a.cos(), r * a.sin()]).collect()
}

/// The prisms of `outlines`, 2 mm high, sliced and traced with seams that melt over `length`.
fn traced(outlines: &[Vec<Point>], length: f64) -> Paths {
    let bodies = outlines.iter().enumerate().map(|(i, o)| prism(&format!("{i}"), o, 0.0, 2.0)).collect();
    let layering = Layering { first_layer_height: H, layer_height: H, foliation: None };
    let sections = section(&Mesh { bodies, ..Mesh::default() }, &layering).unwrap();
    let regions = split(&sections, &Field::uniform(region_params())).unwrap();
    let params = PathParams { melt: Melt { length, clear: 0.7 }, ..PATHS };
    trace(&regions, &Field::uniform(params)).unwrap()
}

fn outer(pass: &PathPass) -> Vec<&Path> {
    pass.paths.iter().filter(|p| p.role == Role::OUTER_WALL).collect()
}

#[test]
fn a_round_loop_s_seam_melts_into_two_wedges_that_lay_what_the_loop_did() {
    let r = 15.0;
    let (melted, whole) = (traced(&[round(r)], LENGTH), traced(&[round(r)], 0.0));
    for (pass, before) in melted.passes.iter().zip(&whole.passes).skip(1) {
        let (path, loop_) = (outer(pass)[0], outer(before)[0]);
        assert!(!path.closed && loop_.closed);
        assert_eq!((path.points[0], path.width), (loop_.points[0], loop_.width));
        assert_eq!((path.stations.len(), path.overhang.len()), (path.points.len(), 0));
        // It begins and ends with no plastic, and climbs from over the layer below to its top.
        let (first, last) = (path.stations[0], path.stations.last().unwrap());
        assert_eq!((first.slab, last.slab, last.drop), (0.0, 0.0, 0.0));
        assert!(first.drop > 0.8 * H && first.drop < H, "{}", first.drop);
        // Once round, and on over the first wedge.
        let around =
            polyline_length(&loop_.points) + distance(loop_.points[0], *loop_.points.last().unwrap());
        assert!((polyline_length(&path.points) - around - LENGTH).abs() < 1e-6);
        // Everywhere round the loop, one whole slab in all.
        let mut s = 0.0;
        let mut at: Vec<(f64, f64)> = Vec::new();
        for (k, station) in path.stations.iter().enumerate() {
            s += if k > 0 { distance(path.points[k - 1], path.points[k]) } else { 0.0 };
            at.push((s, station.slab));
        }
        let slab = |s: f64| {
            let k = at.partition_point(|(q, _)| *q < s).clamp(1, at.len() - 1);
            let ((s0, a), (s1, b)) = (at[k - 1], at[k]);
            if s > at[at.len() - 1].0 { 0.0 } else { a + (b - a) * (s - s0) / (s1 - s0) }
        };
        for k in 1..200 {
            let s = around * k as f64 / 200.0;
            assert!((slab(s) + slab(s + around) - 1.0).abs() < 1e-6, "{s}: {}", slab(s) + slab(s + around));
        }
        // Laid first, with room beside it for the nozzle to start low.
        assert_eq!(pass.paths[0].role, Role::OUTER_WALL);
        assert!(pass.paths.iter().skip(1).all(|p| p.role != Role::OUTER_WALL));
    }
}

#[test]
fn a_seam_stays_where_a_corner_hides_it_on_the_bed_and_on_a_loop_too_short() {
    let square = vec![[0.0, 0.0], [30.0, 0.0], [30.0, 30.0], [0.0, 30.0]];
    let closed = |paths: &Paths| paths.passes.iter().map(|p| outer(p)[0].closed).collect::<Vec<_>>();
    assert!(closed(&traced(&[square], LENGTH)).iter().all(|c| *c));
    assert!(closed(&traced(&[round(3.0)], LENGTH)).iter().all(|c| *c));
    let disc = closed(&traced(&[round(15.0)], LENGTH));
    assert!(disc[0] && disc[1..].iter().all(|c| !c), "{disc:?}");
}

#[test]
fn a_loop_that_hangs_past_its_middle_leans_on_its_inner_walls_and_keeps_its_seam() {
    // A disc on a narrower one: its first layer's wall is over air, the next ones' on it.
    let bodies = vec![prism("foot", &round(12.0), 0.0, 1.0), prism("disc", &round(15.0), 1.0, 2.0)];
    let layering = Layering { first_layer_height: H, layer_height: H, foliation: None };
    let sections = section(&Mesh { bodies, ..Mesh::default() }, &layering).unwrap();
    let regions = split(&sections, &Field::uniform(region_params())).unwrap();
    let params = PathParams { melt: Melt { length: LENGTH, clear: 0.7 }, ..PATHS };
    let paths = trace(&regions, &Field::uniform(params)).unwrap();
    let (over_air, on_it) = (&paths.passes[5], &paths.passes[6]);
    let widest = |pass: &PathPass| outer(pass).into_iter().map(|p| p.closed).collect::<Vec<_>>();
    assert_eq!((widest(over_air), widest(on_it)), (vec![true], vec![false]));
    let position = |pass: &PathPass, role: Role| pass.paths.iter().position(|p| p.role == role).unwrap();
    assert!(position(over_air, Role::INNER_WALL) < position(over_air, Role::OUTER_WALL));
}

#[test]
fn a_loop_beside_one_already_laid_keeps_its_seam_and_the_next_move_is_judged_from_where_it_ends() {
    // Two loops side by side, the nozzle's room to start low taken for the second, then a line
    // outside them, clear of the loops from where the first starts but not from where it ends.
    let line = Path::new(Role::SPARSE, 0.4, false, vec![[15.5, -6.0], [20.0, -6.0]]);
    let melted = |loops: &[f64]| {
        let loops = loops.iter().map(|r| Path::new(Role::OUTER_WALL, 0.4, true, round(*r)));
        let paths: Vec<Path> = loops.chain([line.clone()]).collect();
        let pass = |index: usize| PathPass {
            index,
            top: H * (index + 1) as f64,
            height: H,
            material: 0,
            warp: Default::default(),
            climb: Climb::Level,
            paths: paths.clone(),
        };
        let mut passes = vec![pass(0), pass(1)];
        let params = PathParams { melt: Melt { length: LENGTH, clear: 0.7 }, ..PATHS };
        crate::scarf::melt(&mut passes, &params);
        // Nothing melts on the first layer.
        assert_eq!(passes[0].paths, paths);
        passes.remove(1).paths
    };
    let closed = |paths: &[Path]| paths.iter().map(|p| p.closed).collect::<Vec<_>>();
    assert_eq!(closed(&melted(&[15.0, 14.6])), [false, true, false]);
    assert_eq!(closed(&melted(&[15.0, 14.0])), [false, false, false]);
    assert!(melted(&[15.0])[1].travel_crosses);
}
