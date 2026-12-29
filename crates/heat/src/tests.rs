//! Solids whose heat is known: at rest, cooling alone in the air, and the same tower laid slower.
#![allow(clippy::unwrap_used)]

use super::*;
use layercraft_motion::{Bead, Limits, Move, Pass, estimate};
use layercraft_path::Role;

const LIMITS: Limits = Limits { max_accel: 20000.0, jerk: 9.0, max_speed_xy: 1000.0, max_speed_z: 20.0 };
const HOT: Surroundings = Surroundings { nozzle: 245.0, face: 0.785, plate: 70.0, air: 38.0 };

/// A tower of `n` layers 0.2 mm high, each a bead 10 mm long and 0.4 mm wide laid at `speed`, the
/// nozzle then waiting `wait` seconds.
fn tower(n: usize, speed: f64, wait: f64) -> Program {
    let go = |x: f64, z: f64, speed: f64, bead: Option<Bead>, wait: f64| Move {
        to: Some([x, 10.0, z]),
        arc: None,
        e: 0.0,
        speed,
        accel: 10000.0,
        fan: 1.0,
        bead,
        wait,
    };
    let passes = (0..n)
        .map(|index| {
            let z = 0.2 * (index + 1) as f64;
            let bead = Bead { role: Role::OUTER_WALL, width: 0.4, climbs: false };
            Pass {
                index,
                z,
                height: 0.2,
                material: 0,
                warp: Default::default(),
                free: false,
                climb: Default::default(),
                moves: vec![go(10.0, z, 500.0, None, 0.0), go(20.0, z, speed, Some(bead), wait)],
            }
        })
        .collect();
    Program { carrier: Default::default(), passes }
}

fn heat(program: &Program, s: &Surroundings) -> Vec<LayerHeat> {
    simulate(program, &estimate(program, &LIMITS), s)
}

#[test]
fn plastic_as_hot_as_all_around_it_stays_so() {
    let s = Surroundings { nozzle: 100.0, face: 0.785, plate: 100.0, air: 100.0 };
    let layers = heat(&tower(5, 10.0, 2.0), &s);
    assert_eq!(layers.len(), 5);
    assert!(layers.iter().all(|l| (l.landing - 100.0).abs() < 1e-9), "{layers:?}");
}

#[test]
fn one_layer_cools_to_the_plate_and_the_air_exponentially() {
    // Laid at once, 4 mm² on the plate, 10 mm long: C·V·dT/dt = G·(plate − T) + H·(S + A)·(air − T),
    // whose solution leaves the resting temperature by exp(−t/τ).
    let layers = heat(&tower(1, 1e6, 0.3), &Surroundings { face: 0.0, ..HOT });
    let seconds = layers.first().unwrap().seconds;
    let (area, volume, side) = (4.0, 0.8, 2.0);
    let (plate, air) = (CONDUCTIVITY * area / 0.1, COOLING * (side + area));
    let rest = (plate * HOT.plate + air * HOT.air) / (plate + air);
    let expected = rest + (HOT.nozzle - rest) * (-seconds * (plate + air) / (CAPACITY * volume)).exp();
    let got = layers.first().unwrap().landing;
    assert!((got - expected).abs() < 0.03 * (HOT.nozzle - rest), "{got} for {expected}");
}

#[test]
fn a_tower_laid_slowly_is_nearly_as_cool_as_one_waited_for_and_far_cooler_than_neither() {
    // 5 s a layer at 2 mm/s, or 1 s at 10 mm/s and 4 s off it; and 1 s a layer.
    let last = |program: Program| {
        let layers = heat(&program, &HOT);
        layers.get(38).copied().unwrap()
    };
    let (slow, waited, fast) =
        (last(tower(40, 2.0, 0.0)), last(tower(40, 10.0, 4.0)), last(tower(40, 10.0, 0.0)));
    assert!((slow.seconds - 5.0).abs() < 0.1 && (waited.seconds - 5.0).abs() < 0.1, "{slow:?} {waited:?}");
    assert!((slow.landing - waited.landing).abs() < 25.0, "{slow:?} {waited:?}");
    assert!(fast.landing > slow.landing + 40.0, "{slow:?} {fast:?}");
    assert!(slow.idle == 0.0 && (waited.idle - 4.0).abs() < 1e-9, "{slow:?} {waited:?}");
}
