//! A spiral's turns run on from layer to layer: one climbing bead, never left, pulled back or
//! stopped before its rim, that lays the slabs its stations give.

use super::*;
use layercraft_geom::bead_spacing;
use layercraft_path::Station;
use std::f64::consts::TAU;

const H: f64 = 0.2;
const WIDTH: f64 = 0.45;
const RADIUS: f64 = 20.0;

/// A flat loop, then a spiral of `turns` turns round the same circle, its last one twice round.
fn spiral(turns: usize) -> Paths {
    let round = |k: usize, u: f64| (RADIUS * (TAU * u).cos(), RADIUS * (TAU * u).sin(), k);
    let shares = |from: usize| (from..=180).map(|i| i as f64 / 180.0);
    let at = |(x, y, _): (f64, f64, usize)| [100.0 + x, 100.0 + y];
    let pass = |index: usize, climb: Climb, path: Path| PathPass {
        climb,
        index,
        top: H * (index + 1) as f64,
        height: H,
        warp: Default::default(),
        paths: vec![path],
        material: 0,
    };
    let base = Path::new(Role::OUTER_WALL, WIDTH, true, shares(1).map(|u| at(round(0, u))).collect());
    let mut passes = vec![pass(0, Climb::Level, base)];
    for k in 1..=turns {
        let mut points: Vec<_> = shares(0).map(|u| at(round(k, u))).collect();
        let slab = |u: f64| if k == 1 { u } else { 1.0 };
        let mut stations: Vec<Station> =
            shares(0).map(|u| Station { width: WIDTH, drop: (1.0 - u) * H, slab: slab(u) }).collect();
        if k == turns {
            points.extend(shares(1).map(|u| at(round(k, u))));
            stations.extend(shares(1).map(|u| Station { width: WIDTH, drop: 0.0, slab: 1.0 - u }));
        }
        let climb = if k == 1 { Climb::Starts } else { Climb::RunsOn };
        passes.push(pass(k, climb, Path { stations, ..Path::new(Role::OUTER_WALL, WIDTH, false, points) }));
    }
    Paths { carrier: Default::default(), passes }
}

/// The moves from the spiral's first bead to its last.
fn inside(program: &Program) -> Vec<&Move> {
    let moves: Vec<&Move> = program.passes[1..].iter().flat_map(|p| &p.moves).collect();
    let first = moves.iter().position(|m| m.bead.is_some()).unwrap();
    let last = moves.iter().rposition(|m| m.bead.is_some()).unwrap();
    moves[first..=last].to_vec()
}

#[test]
fn a_spiral_climbs_in_one_bead_and_lays_its_slabs() {
    let p = params();
    let program = compiled(&spiral(4), &p);
    let moves = inside(&program);
    // Nothing but beads, up or level, from the top of the layer that carries them to the rim's.
    let z: Vec<f64> = moves.iter().map(|m| m.to.unwrap()[2]).collect();
    assert!(moves.iter().all(|m| m.bead.is_some() && m.e >= 0.0 && m.wait == 0.0));
    assert!(z.windows(2).all(|w| w[1] >= w[0] - 1e-12) && z[0] < H * 1.01 + 1e-9);
    assert!((z[z.len() - 1] - 5.0 * H).abs() < 1e-12);
    // The plastic of four loops: the wedges of the first and the last turn make one.
    let circle: f64 = 180.0 * 2.0 * RADIUS * (std::f64::consts::PI / 180.0).sin();
    let loops = 4.0 * circle * bead_spacing(WIDTH, H) * H * p.flow_ratio;
    let laid: f64 = moves.iter().map(|m| m.e).sum::<f64>() * disc_area(p.filament_diameter);
    assert!((laid / loops - 1.0).abs() < 1e-9, "{laid} for {loops}");
    // The nozzle comes down on the layer that carries the spiral, not on the top of its own.
    let travels = program.passes[1].moves.iter().take_while(|m| m.bead.is_none());
    let down = travels.filter_map(|m| m.to).last().unwrap();
    assert!((down[2] - H).abs() < 1e-12);
}

#[test]
fn a_spiral_does_not_stop_between_its_layers() {
    // The turns' corners pass within the jerk: only a stop costs time.
    let mut p = params();
    p.limits.jerk = 10.0;
    let program = compiled(&spiral(4), &p);
    let mut level = program.clone();
    level.passes.iter_mut().for_each(|pass| pass.climb = Climb::Level);
    // Told as passes the machine stops between, the same moves take longer.
    let whole = |program: &Program| summary_of(program, &p).motion_seconds;
    assert!(whole(&program) < whole(&level) - 1e-3, "{} {}", whole(&program), whole(&level));
}

#[test]
fn a_spiral_too_short_to_cool_slows_and_is_never_left() {
    // Far too short to cool at its floor of 10 mm/s: every turn creeps, one bead without a stop.
    let mut p = params();
    p.slow_down_layer_time = 100.0;
    let mut paths = spiral(3);
    let cap = PathPass {
        climb: Climb::Level,
        index: 4,
        top: 5.0 * H,
        paths: paths.passes[0].paths.clone(),
        ..paths.passes[0].clone()
    };
    paths.passes.push(cap);
    let mut program = compiled(&paths, &p);
    let before = program.clone();
    cool(&mut program, &[Field::uniform(p)]).unwrap();
    for (pass, was) in program.passes.iter().zip(&before.passes) {
        assert_eq!(pass.moves.len(), was.moves.len());
        let slowest =
            pass.moves.iter().filter(|m| m.bead.is_some()).map(|m| m.speed).fold(f64::MAX, f64::min);
        assert!(if pass.index < 4 { slowest < 10.0 } else { slowest == 10.0 }, "{} {slowest}", pass.index);
    }
}

#[test]
fn a_spiral_begins_only_where_the_last_turn_ends() {
    let mut paths = spiral(3);
    paths.passes[2].paths[0].points[0] = [100.0, 100.0];
    let err = compile(&paths, &[Field::uniform(params())]).unwrap_err().to_string();
    assert!(err.contains("spiral"), "{err}");
}

#[test]
fn a_layer_change_that_moves_the_nozzle_is_refused_on_a_spiral() {
    let p = params();
    let framed = |change: &str, climb: bool| {
        let mut program = compiled(&spiral(3), &p);
        if !climb {
            program.passes.iter_mut().for_each(|pass| pass.climb = Climb::Level);
        }
        let templates = Templates { layer_change: change.into(), ..Templates::default() };
        frame(&program, &templates, &steady(), &scope())
    };
    assert!(framed("M73 L[layer_num]\nM106 S255 ; the fan\nM991 S0 P1\n", true).is_ok());
    for moving in ["G1 Z5", "G92 E0", "T1", "M400"] {
        assert!(framed(moving, true).unwrap_err().to_string().contains(moving));
        assert!(framed(moving, false).is_ok());
    }
}

#[test]
fn a_spiral_shares_its_layers_with_no_other_program() {
    let program = compiled(&spiral(3), &params());
    assert_eq!(merge(std::slice::from_ref(&program), 25.0).unwrap().passes[2].climb, Climb::RunsOn);
    let err = merge(&[program.clone(), compiled(&line(5.0), &params())], 25.0).unwrap_err();
    assert!(matches!(err, MotionError::SharedSpiral(_)), "{err}");
}
