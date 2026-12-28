//! What a program will do to its part, foreseen: the layers still hot when the next lands on them,
//! and those the nozzle leaves to stand off the part, where it oozes a string to bring back.

use crate::defaults::CHAMBER_AIR;
use crate::deliver::Setup;
use layercraft_heat::{LayerHeat, Surroundings, simulate};
use layercraft_motion::{Program, disc_area, estimate};

/// How many of the hottest layers are told.
const HOTTEST: usize = 10;

fn line(l: &LayerHeat) -> String {
    let idle = if l.idle > 0.0 { format!("   {:.1} s off the part", l.idle) } else { String::new() };
    format!("{:>6} {:>9.2} {:>9.1} {:>9.0}{idle}\n", l.index + 1, l.z, l.seconds, l.landing)
}

/// A table of `program`'s layers printed as `setup` says: every one, or the hottest and those the
/// nozzle stands off, in the order they print.
pub fn report(program: &Program, setup: &Setup, all: bool) -> Result<String, String> {
    let heat = &setup.settings.heat;
    let nozzle = heat.nozzle.first().map(|n| n[1]).ok_or("the material has no temperature")?;
    let face = disc_area(setup.settings.printer.nozzle.face_diameter);
    let around = Surroundings { nozzle, face, plate: heat.bed[1], air: CHAMBER_AIR };
    let times = estimate(program, &setup.settings.motion.limits);
    let layers = simulate(program, &times, &around);
    // Nothing lands on the last layer.
    let landed = layers.split_last().map_or(layers.as_slice(), |(_, rest)| rest);
    let mut by_heat: Vec<f64> = landed.iter().map(|l| l.landing).collect();
    by_heat.sort_by(|a, b| b.total_cmp(a));
    let hot = by_heat.get(HOTTEST - 1).copied().unwrap_or(f64::NEG_INFINITY);
    let idle: Vec<&LayerHeat> = layers.iter().filter(|l| l.idle > 0.0).collect();
    let mut out = format!("{:>6} {:>9} {:>9} {:>9}\n", "layer", "z, mm", "time, s", "next, °C");
    for l in landed.iter().filter(|l| all || l.landing >= hot || l.idle > 0.0) {
        out.push_str(&line(l));
    }
    out.push_str(&format!(
        "the hottest layer is at {:.0} °C as the next lands on it; the nozzle stands off the part on {} \
         layers, {:.1} s in all\n",
        by_heat.first().copied().unwrap_or(around.air),
        idle.len(),
        idle.iter().fold(0.0, |t, l| t + l.idle)
    ));
    Ok(out)
}
