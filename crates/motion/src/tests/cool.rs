//! A layer too short to cool, all its passes: slowed on its hidden beads, then its surface, then
//! whole, its nozzle never leaving it to wait.

use super::*;
use layercraft_path::{Path, PathPass, Paths};
use layercraft_tune::Field;

#[test]
fn a_layer_too_short_at_its_floor_slows_whole_and_is_never_left() {
    let speeds = |program: &Program| -> Vec<f64> {
        all(program).iter().filter(|m| m.bead.is_some()).map(|m| m.speed).collect()
    };
    let others = |program: &Program| -> Vec<Move> {
        all(program).into_iter().filter(|m| m.bead.is_none()).cloned().collect()
    };
    // 10 mm at 50 mm/s, then at 100 mm/s, is 0.2 s and 0.1 s: 1 s each at the 10 mm/s floor. To
    // take 4 s, the first layer goes at 2.5 mm/s; to take 40 s, it creeps at 1 mm/s, no slower.
    // Nothing lands on the last layer: it keeps to the floor.
    for (goal, expected) in [(4.0, [2.5, 10.0]), (40.0, [1.0, 10.0])] {
        let mut p = params();
        p.slow_down_layer_time = goal;
        let before = compiled(&line(10.0), &p);
        assert_eq!(speeds(&before), [50.0, 100.0]);
        let mut program = before.clone();
        cool(&mut program, &[Field::uniform(p)]).unwrap();
        let laid = speeds(&program);
        assert!(laid.iter().zip(expected).all(|(s, e)| (s - e).abs() < 1e-9), "goal {goal}: {laid:?}");
        // Nothing is added, no wait, no trip off the part; travels, wipes and lifts are as they were.
        assert_eq!(others(&program), others(&before));
    }
}

#[test]
fn a_layer_cools_on_its_hidden_beads_before_its_surface() {
    // 10 mm of outer wall and 10 mm of sparse infill at 100 mm/s: 0.2 s, to last 0.5 s. The
    // infill alone takes the 0.3 s more, at 25 mm/s; the wall keeps its 100 mm/s. To last 1.5 s,
    // the infill falls to its 10 mm/s floor (1 s), and the wall slows to 20 mm/s for the rest.
    let line = |role: Role, y: f64| Path {
        role,
        width: 0.4,
        closed: false,
        points: vec![[10.0, y], [20.0, y]],
        travel_crosses: false,
        overhang: Vec::new(),
        stations: Vec::new(),
    };
    let paths = Paths {
        carrier: Default::default(),
        passes: vec![PathPass {
            climb: Default::default(),
            index: 1,
            top: 0.4,
            height: 0.2,
            warp: Default::default(),
            paths: vec![line(Role::OUTER_WALL, 10.0), {
                let mut back = line(Role::SPARSE, 10.5);
                back.reverse();
                back
            }],
            material: 0,
        }],
    };
    for (goal, expected) in [(0.5, [100.0, 25.0]), (1.5, [20.0, 10.0])] {
        let p = MotionParams { slow_down_layer_time: goal, ..params() };
        let mut program = compiled(&paths, &p);
        cool(&mut program, &[Field::uniform(p)]).unwrap();
        let speeds: Vec<f64> = all(&program).iter().filter(|m| m.bead.is_some()).map(|m| m.speed).collect();
        assert!(speeds.iter().zip(expected).all(|(s, e)| (s - e).abs() < 1e-6), "goal {goal}: {speeds:?}");
    }
}

#[test]
fn a_layer_in_two_passes_cools_as_one() {
    // Layer 0 in two materials, a 10 mm bead each at 100 mm/s, 0.2 s in all; then a layer on it.
    let bead = |y: f64| Move {
        e: 0.1,
        bead: Some(Bead { role: Role::SPARSE, width: 0.4, climbs: false }),
        ..travel([20.0, y, 0.2], 100.0)
    };
    let pass = |index: usize, material: usize, y: f64| Pass {
        index,
        z: 0.2 * (index + 1) as f64,
        height: 0.2,
        warp: Default::default(),
        free: false,
        climb: Default::default(),
        moves: vec![travel([10.0, y, 0.2 * (index + 1) as f64], 300.0), bead(y)],
        material,
    };
    let cooled = |time: f64| {
        let p = MotionParams { slow_down_layer_time: time, slow_down_min_speed: 10.0, ..params() };
        let mut program = Program {
            carrier: Default::default(),
            passes: vec![pass(0, 0, 10.0), pass(0, 1, 20.0), pass(1, 0, 10.0)],
        };
        cool(&mut program, &[Field::uniform(p.clone()), Field::uniform(p)]).unwrap();
        program
    };
    let speeds = |program: &Program| -> Vec<f64> {
        program
            .passes
            .iter()
            .take(2)
            .flat_map(|p| &p.moves)
            .filter(|m| m.bead.is_some())
            .map(|m| m.speed)
            .collect()
    };
    // To take 1 s, the layer's two beads go at 20 mm/s, not each pass alone at 10.
    let one = cooled(1.0);
    assert!(speeds(&one).iter().all(|v| (v - 20.0).abs() < 1e-9), "{:?}", speeds(&one));
    // To take 4 s, past the 2 s both take at their floor, they go at 5 mm/s.
    let four = cooled(4.0);
    assert!(speeds(&four).iter().all(|v| (v - 5.0).abs() < 1e-9), "{:?}", speeds(&four));
}
