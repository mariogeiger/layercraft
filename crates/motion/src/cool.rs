//! Giving each layer the time to cool before the next lands on it, over any program: compiled,
//! read from another slicer's G-code, merged or edited.
//!
//! A layer, all its passes, whose beads take less than `slow_down_layer_time` `T` at their speeds
//! is slowed until they take `T`: the hidden beads first, every one by one factor, down to its
//! material's `slow_down_min_speed` (a bead slower already keeps its speed); then, when that is not
//! enough, the beads that show too. The surface keeps one speed from layer to layer, where a layer
//! slowed whole would lay it slower than its neighbours, and show as a band. A layer still shorter
//! than `T` at that floor, as small as a chimney's, slows whole, by one more factor, down to
//! `CREEP`: the nozzle spends the layer's time laying it. It never waits beside the part, where it
//! oozes a string, however far its filament is pulled back, and lays it on the part as it comes
//! back. Nothing lands on the last layer: it keeps to the floor. Travels, wipes and lifts keep
//! their speed. Each pass takes its material's parameters at the layer's centre, the layer the
//! longest `T` among them.

use crate::moves::{end, lengths};
use crate::{Climb, MotionError, MotionParams, Program};
use layercraft_geom::Point;
use layercraft_path::Face;
use layercraft_tune::{Field, centre};
use std::rc::Rc;

/// The slowest a bead is laid to give its layer time, in mm/s. A PETG nozzle left to itself oozes
/// some 0.08 mm³/s, by the strings it left on a lamp shade's tip: what a bead 0.42 mm wide and
/// 0.2 mm high takes at 1 mm/s. Slower, the ooze would lay more than the bead.
const CREEP: f64 = 1.0;

/// One bead of a layer, as its cooling sees it.
struct Laid {
    /// Its pass in the layer and its place among the pass's moves.
    pass: usize,
    index: usize,
    length: f64,
    speed: f64,
    /// Whether it shows on the part's surface.
    shows: bool,
    /// The slowest its material lays it.
    floor: f64,
}

/// Gives each layer of `program` the time to cool before the next, each pass with its material's
/// `fields` (the last given standing for those past them).
pub fn cool(program: &mut Program, fields: &[Field<MotionParams>]) -> Result<(), MotionError> {
    let last = fields.last().ok_or_else(|| MotionError::BadParams("no material's parameters".into()))?;
    let mut at = None;
    let count = program.layers().count();
    // Whether each layer is a turn of a spiral, and whether it goes on from the one before.
    let climbs: Vec<Climb> =
        program.layers().map(|l| l.first().map_or_else(Climb::default, |p| p.climb)).collect();
    for (k, layer) in program.layers_mut().enumerate() {
        let ends: Vec<Point> = layer
            .iter()
            .flat_map(|p| &p.moves)
            .filter(|m| m.bead.is_some())
            .filter_map(|m| m.to)
            .map(|p| [p[0], p[1]])
            .collect();
        let middle = centre(&ends, layer.first().map_or(0.0, |p| p.z));
        let params = layer
            .iter()
            .map(|p| fields.get(p.material).unwrap_or(last).at(middle, MotionParams::check))
            .collect::<Result<Vec<Rc<MotionParams>>, MotionError>>()?;
        let mut beads = Vec::new();
        for (i, (pass, p)) in layer.iter().zip(&params).enumerate() {
            let laid = pass.moves.iter().zip(lengths(&pass.moves, at)).enumerate();
            for (index, (m, length)) in laid.filter(|(_, (m, _))| m.bead.is_some() && m.speed > 0.0) {
                let shows = m.bead.is_some_and(|b| b.role.face != Face::Inside);
                beads.push(Laid {
                    pass: i,
                    index,
                    length,
                    speed: m.speed,
                    shows,
                    floor: p.slow_down_min_speed,
                });
            }
            at = end(&pass.moves, at);
        }
        let runs_on = climbs.get(k + 1) == Some(&Climb::RunsOn);
        // A spiral's last layer is two turns, one on the other: each its time to cool.
        let turns = if !runs_on && climbs.get(k).is_some_and(|c| !c.is_level()) { 2.0 } else { 1.0 };
        let goal = turns * params.iter().map(|p| p.slow_down_layer_time).fold(0.0, f64::max);
        // The time of the beads that show (`visible`) or not, each slowed by `s` above its floor.
        let time = |visible: bool, s: f64| -> f64 {
            beads.iter().filter(|b| b.shows == visible).map(|b| b.length / slowed(b.speed, s, b.floor)).sum()
        };
        let busy: f64 = beads.iter().map(|b| b.length / b.speed).sum();
        if !(busy > 0.0 && busy < goal) {
            continue;
        }
        let slowest = time(false, 0.0) + time(true, 0.0);
        // Hidden beads first; the visible ones only once the hidden are all at their floor.
        let (hidden, visible) = if time(false, 0.0) + time(true, 1.0) >= goal {
            (factor(|s| time(false, s) + time(true, 1.0), goal), 1.0)
        } else {
            (0.0, factor(|s| time(false, 0.0) + time(true, s), goal))
        };
        // Still too short with every bead at its floor: the whole layer slower, by one factor.
        let whole = if slowest < goal && k + 1 < count { slowest / goal } else { 1.0 };
        for b in &beads {
            let at_floor = slowed(b.speed, if b.shows { visible } else { hidden }, b.floor);
            let speed = slowed(at_floor, whole, CREEP);
            if let Some(m) = layer.get_mut(b.pass).and_then(|pass| pass.moves.get_mut(b.index)) {
                m.speed = speed;
            }
        }
    }
    Ok(())
}

/// A bead's speed `v` slowed by the factor `s`, held at `floor` unless it was slower already.
fn slowed(v: f64, s: f64, floor: f64) -> f64 {
    (v * s).max(floor.min(v))
}

/// Halvings of the factor's interval: below `f64` resolution after 60.
const HALVINGS: usize = 60;

/// The largest factor `s` in `[0, 1]` whose time `t(s)`, falling as `s` grows, reaches `goal`;
/// 0 when even that falls short.
fn factor(t: impl Fn(f64) -> f64, goal: f64) -> f64 {
    let (mut lo, mut hi) = (0.0, 1.0);
    if t(lo) < goal {
        return 0.0;
    }
    for _ in 0..HALVINGS {
        let mid = (lo + hi) / 2.0;
        if t(mid) >= goal { lo = mid } else { hi = mid }
    }
    lo
}
