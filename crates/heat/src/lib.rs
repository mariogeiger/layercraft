//! The heat of a part as its program prints it: how hot each layer still is when the next lands on
//! it, and how long the nozzle stands off the part, oozing. It foresees a print's flaws from its
//! program, before anything is printed; it changes nothing.
//!
//! A layer is one body at one temperature, its plastic's mean: a bead brings plastic as hot as the
//! nozzle as fast as it is laid; heat conducts to the layers above and below through the area they
//! share, and from the first to the plate; the air takes it from the layer's sides, as long as its
//! outer walls, and from what no layer covers; and the nozzle, while it lays the layer, warms it
//! through the air under its face. With `C` the heat a volume holds, a layer of volume `V`, area
//! `A = V/h` and side `S` follows `C·V·dT/dt = Σ k·min(A, A')·(T' − T)/d + H·(S + uncovered)·(air −
//! T) + a·face·(nozzle − T)/h`, stepped well inside the explicit scheme's limit, `d²·C/(2k)`. What
//! it leaves out: the heat across a layer, so a wide layer's hot spots, and the fan's place and
//! speed, all in `H`.

use layercraft_motion::{Program, chained};
use layercraft_path::Face;

/// Heat the plastic conducts, in W/(mm·K): PLA and PETG taken as one.
const CONDUCTIVITY: f64 = 0.2e-3;
/// Heat held, in J/(mm³·K): some 1.27 g/cm³ holding 1.4 J/(g·K).
const CAPACITY: f64 = 1.78e-3;
/// Heat the part fan's air takes, in W/(mm²·K). Between half and twice this, what a program
/// changes in a part's heat keeps its sign and its order.
const COOLING: f64 = 80e-6;
/// Heat still air conducts, in W/(mm·K).
const AIR_CONDUCTIVITY: f64 = 0.03e-3;
/// The share of the explicit scheme's limit a step takes.
const STEP: f64 = 0.1;
/// The layers under the one being laid whose heat is followed: deeper ones are at rest.
const DEPTH: usize = 50;
/// The most steps between two moves, however long: past them the part has settled.
const MAX_STEPS: f64 = 100_000.0;
/// How long a bead is laid at once, in seconds: a slower one is laid in parts, and shorter ones
/// together. And the most parts of one bead.
const SLICE: f64 = 0.1;
const MAX_SLICES: f64 = 10_000.0;

/// What a program's heat depends on beside its moves, in °C.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Surroundings {
    pub nozzle: f64,
    /// The area of the nozzle's flat face, in mm².
    pub face: f64,
    pub plate: f64,
    pub air: f64,
}

/// What a layer goes through.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LayerHeat {
    /// The layer, from 0, and the height of its top.
    pub index: usize,
    pub z: f64,
    /// From its first bead to the next layer's, in seconds.
    pub seconds: f64,
    /// Its mean temperature as the next layer lands on it; the last layer's, as it ends.
    pub landing: f64,
    /// The seconds the nozzle stands still off its beads, oozing.
    pub idle: f64,
}

/// A layer as laid so far.
#[derive(Debug, Clone, Copy, Default)]
struct Body {
    height: f64,
    volume: f64,
    side: f64,
    temperature: f64,
}

impl Body {
    fn area(&self) -> f64 {
        if self.height > 0.0 { self.volume / self.height } else { 0.0 }
    }

    /// Lays `length` more of a bead `width` wide, as hot as the `nozzle`, `outside` or not.
    fn lay(&mut self, length: f64, width: f64, outside: bool, nozzle: f64) {
        let laid = width * self.height * length;
        let whole = self.volume + laid;
        if whole > 0.0 {
            self.temperature = (self.temperature * self.volume + nozzle * laid) / whole;
        }
        self.volume = whole;
        if outside {
            self.side += length * self.height;
        }
    }
}

/// The heat gained by each of `bodies`, in W: from the plate up when `grounded`, and to the last
/// from the nozzle `laying` it.
fn gains(bodies: &[Body], grounded: bool, laying: bool, s: &Surroundings) -> Vec<f64> {
    let mut gain: Vec<f64> = Vec::with_capacity(bodies.len());
    let mut from_below = bodies.first().filter(|_| grounded).map_or(0.0, |b| {
        CONDUCTIVITY * b.area() * (s.plate - b.temperature) / (b.height / 2.0).max(f64::MIN_POSITIVE)
    });
    for (i, b) in bodies.iter().enumerate() {
        let above = bodies.get(i + 1);
        let shared = above.map_or(0.0, |a| a.area().min(b.area()));
        // What the layer above takes, and what this one shows to the air.
        let up = above.map_or(0.0, |a| {
            let d = (a.height + b.height) / 2.0;
            if d > 0.0 { CONDUCTIVITY * shared * (b.temperature - a.temperature) / d } else { 0.0 }
        });
        let shown = b.side + b.area() - shared;
        gain.push(from_below - up + COOLING * shown * (s.air - b.temperature));
        from_below = up;
    }
    if let (true, Some(b), Some(g)) = (laying, bodies.last(), gain.last_mut())
        && b.height > 0.0
    {
        *g += AIR_CONDUCTIVITY * s.face.min(b.area()) * (s.nozzle - b.temperature) / b.height;
    }
    gain
}

/// Lets `seconds` pass over `bodies`, the nozzle `laying` the last or off it.
fn pass(bodies: &mut [Body], grounded: bool, laying: bool, s: &Surroundings, seconds: f64) {
    let thinnest = bodies.iter().map(|b| b.height).filter(|h| *h > 0.0).fold(f64::INFINITY, f64::min);
    // The plate is half a layer away: a quarter of the time between two layers.
    let limit = STEP * thinnest * thinnest * CAPACITY / (4.0 * CONDUCTIVITY);
    if !(seconds > 0.0 && limit > 0.0 && limit.is_finite()) {
        return;
    }
    let steps = (seconds / limit).ceil().min(MAX_STEPS);
    let dt = (seconds / steps).min(limit);
    for _ in 0..steps as usize {
        let gain = gains(bodies, grounded, laying, s);
        for (b, g) in bodies.iter_mut().zip(gain) {
            if b.volume > 0.0 {
                b.temperature += dt * g / (CAPACITY * b.volume);
            }
        }
    }
}

/// Lets the time spent `laying` the last of `bodies`, then `away` from it, pass; none is left.
fn settle(bodies: &mut [Body], grounded: bool, s: &Surroundings, laying: &mut f64, away: &mut f64) {
    pass(bodies, grounded, true, s, std::mem::take(laying));
    pass(bodies, grounded, false, s, std::mem::take(away));
}

/// The heat of each layer of `program`, whose moves end at `times` (`layercraft_motion::estimate`).
pub fn simulate(program: &Program, times: &[f64], s: &Surroundings) -> Vec<LayerHeat> {
    let mut out: Vec<LayerHeat> = Vec::new();
    let mut bodies: Vec<Body> = Vec::new();
    let mut times = times.iter().copied();
    let (mut now, mut at) = (0.0, None);
    // Time not yet passed over the bodies: the nozzle laying the last, or off it.
    let (mut laying, mut away) = (0.0, 0.0);
    for layer in program.layers() {
        let Some(first) = layer.first() else { continue };
        let mut begun = false;
        for p in layer {
            for (from, m) in chained(&p.moves, at) {
                let then: f64 = times.next().unwrap_or(now);
                let took = (then - now).max(0.0);
                let length = from.map_or(0.0, |f| m.length(f));
                let Some(bead) = m.bead.filter(|_| length > 0.0) else {
                    now = then;
                    away += took;
                    if let Some(l) = out.last_mut().filter(|_| begun) {
                        l.idle += m.wait;
                    }
                    continue;
                };
                if !begun {
                    settle(&mut bodies, out.len() <= DEPTH, s, &mut laying, &mut away);
                    if let (Some(l), Some(b)) = (out.last_mut(), bodies.last()) {
                        l.landing = b.temperature;
                        l.seconds = now - l.seconds;
                    }
                    out.push(LayerHeat {
                        index: first.index,
                        z: first.z,
                        seconds: now,
                        landing: s.nozzle,
                        idle: 0.0,
                    });
                    bodies.push(Body { height: first.height, temperature: s.nozzle, ..Body::default() });
                    if bodies.len() > DEPTH {
                        bodies.remove(0);
                    }
                    begun = true;
                }
                now = then;
                let busy = (took - m.wait).max(0.0);
                let slices = (busy / SLICE).ceil().clamp(1.0, MAX_SLICES);
                for _ in 0..slices as usize {
                    if let Some(b) = bodies.last_mut() {
                        b.lay(length / slices, bead.width, bead.role.face == Face::Outside, s.nozzle);
                    }
                    laying += busy / slices;
                    if laying + away >= SLICE {
                        settle(&mut bodies, out.len() <= DEPTH, s, &mut laying, &mut away);
                    }
                }
                away += took - busy;
                if let Some(l) = out.last_mut() {
                    l.idle += m.wait;
                }
            }
            at = p.moves.iter().rev().find_map(|m| m.to).or(at);
        }
    }
    settle(&mut bodies, out.len() <= DEPTH, s, &mut laying, &mut away);
    if let (Some(l), Some(b)) = (out.last_mut(), bodies.last()) {
        l.landing = b.temperature;
        l.seconds = now - l.seconds;
    }
    out
}

#[cfg(test)]
mod tests;
