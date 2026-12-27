//! Spirals: layers that are each one ring one bead wide become one bead that climbs without end.
//!
//! Where layer after layer the part's whole section is a ring thinner than two walls, `C_k` its
//! centre line on layer `k`, the nozzle need not close each loop and step up: over turn `k` it
//! climbs from the top of layer `k − 1` to that of layer `k`, evenly along the ring. The drawn wall
//! at mid-height of the bead's slab there lies between the two layers' sections: at the share `u`
//! of the turn, the bead runs through `(1 − u)·f + u·q`, `q` on `C_k` and `f` the point of `C_{k−1}`
//! nearest it, as wide as the two rings between them. The turn below passed `f` at its share `v`,
//! `(1 − v)·h` under its layer's top, so the slab under the bead is `u·h + (1 − v)·h` thick: the
//! layer's height, but on the first turn, over the flat layer that carries the spiral, which grows
//! from nothing as `u·h`, and on a last one more, level on the last layer's top, which ends as
//! `(1 − u)·h`. The two wedges make a layer between them: the spiral lays what the rings would,
//! under a level rim. No seam, no lift, no stop: each turn begins where the last one ended.
//!
//! A ring joins a spiral where nothing else is printed on its layer, over a flat layer, each of
//! its points within half a bead of the ring below, so that the bead's middle rests on it, and
//! once round it takes as long as a layer needs to cool (`least_turn`): the nozzle never leaves.

use crate::near::Near;
use crate::{Climb, Path, PathParams, PathPass, Station};
use layercraft_geom::{Point, distance, projection, signed_area};
use layercraft_region::RegionPass;

/// The fewest rings worth a spiral: one alone would be two wedges and no turn.
const FEWEST: usize = 2;

/// The most stations a ring takes.
const MAX_STATIONS: usize = 1 << 20;

/// A point of a ring: where, the share of the ring before it, how wide the ring is there, and the
/// overhang of the segment that ends there.
#[derive(Clone, Copy)]
struct Place {
    at: Point,
    share: f64,
    width: f64,
    overhang: f64,
}

/// A layer's ring, from its start round to its start again, its places at most `step` apart.
struct Ring {
    places: Vec<Place>,
    near: Near,
    step: f64,
}

impl Ring {
    /// The ring of the closed `path`, started at its point nearest `start`, or at its own start.
    fn new(path: &Path, start: Option<Point>) -> Option<Ring> {
        let n = path.points.len();
        let step = path.width;
        if !path.closed || n < 3 || !(step.is_finite() && step > 0.0) {
            return None;
        }
        let corner = |i: usize| {
            let k = i % n;
            let width = path.stations.get(k).map_or(path.width, |s| s.width);
            Some((*path.points.get(k)?, width))
        };
        // The segment, and the share of it, that the ring starts at.
        let (first, from) = match start {
            None => (0, 0.0),
            Some(s) => (0..n)
                .filter_map(|i| {
                    let (a, b) = (corner(i)?.0, corner(i + 1)?.0);
                    let t = projection(s, a, b);
                    Some((distance(s, between(a, b, t)), i, t))
                })
                .min_by(|a, b| a.0.total_cmp(&b.0))
                .map(|(_, i, t)| (i, t))?,
        };
        let mut places: Vec<Place> = Vec::new();
        let mut length = 0.0;
        // Round from the start: the rest of its segment, the others, and its beginning.
        for k in 0..=n {
            let (i, lo) = (first + k, if k == 0 { from } else { 0.0 });
            let hi = if k == n { from } else { 1.0 };
            let ((a, wa), (b, wb)) = (corner(i)?, corner(i + 1)?);
            let overhang = path.overhang.get(i % n).copied().unwrap_or(0.0);
            let span = distance(a, b) * (hi - lo);
            let pieces = (span / step).ceil().max(1.0) as usize;
            if places.len() + pieces > MAX_STATIONS {
                return None;
            }
            let place = |t: f64, share: f64| Place {
                at: between(a, b, t),
                share,
                width: wa + t * (wb - wa),
                overhang,
            };
            if places.is_empty() {
                places.push(place(lo, 0.0));
            }
            for j in (1..=pieces).filter(|_| span > 0.0) {
                let done = j as f64 / pieces as f64;
                places.push(place(lo + done * (hi - lo), length + done * span));
            }
            length += span;
        }
        if length <= 0.0 {
            return None;
        }
        for p in &mut places {
            p.share /= length;
        }
        let near = Near::new(places.iter().enumerate().map(|(i, p)| (p.at, i)));
        Some(Ring { places, near, step })
    }

    /// The ring's place nearest `q`, and how far it lies.
    fn nearest(&self, q: Point) -> Option<(Place, f64)> {
        let closest = self.near.nearest(q)?;
        let reach = distance(self.places.get(closest)?.at, q) + self.step;
        let mut found = Vec::new();
        self.near.within(q, reach, &mut found);
        let on = |i: usize| {
            let (a, b) = (self.places.get(i)?, self.places.get(i + 1)?);
            let t = projection(q, a.at, b.at);
            let at = between(a.at, b.at, t);
            let mix = |x: f64, y: f64| x + t * (y - x);
            let place = Place {
                at,
                share: mix(a.share, b.share),
                width: mix(a.width, b.width),
                overhang: b.overhang,
            };
            Some((place, distance(at, q)))
        };
        found
            .iter()
            .flat_map(|&(_, i)| [i.checked_sub(1), Some(i)])
            .flatten()
            .filter_map(on)
            .min_by(|a, b| a.1.total_cmp(&b.1))
    }

    fn start(&self) -> Option<Point> {
        self.places.first().map(|p| p.at)
    }

    /// Whether every place of the ring lies within half its bead of the ring `below`.
    fn rests_on(&self, below: &Ring) -> bool {
        self.places.iter().all(|p| below.nearest(p.at).is_some_and(|(_, d)| d <= p.width / 2.0))
    }
}

/// The point the share `t` of the way from `a` to `b`.
fn between(a: Point, b: Point, t: f64) -> Point {
    [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])]
}

/// The path of pass `pass` when it is all its layer prints and a ring long enough to cool.
fn lone_ring<'a>(pass: &'a PathPass, region: &RegionPass, least_turn: f64) -> Option<&'a Path> {
    let alone = region.walls.iter().all(Vec::is_empty)
        && region.infill().into_iter().all(Vec::is_empty)
        && region.supports.is_empty()
        && region.support_interface.is_empty()
        && region.slender.iter().map(Vec::len).eq([2]);
    let [path] = pass.paths.as_slice() else { return None };
    let round = alone && path.closed && pass.warp.is_zero();
    let long = path.points.iter().zip(path.points.iter().cycle().skip(1));
    let length: f64 = long.map(|(a, b)| distance(*a, *b)).sum();
    (round && length >= least_turn).then_some(path)
}

/// Winds every run of rings of `passes`, which `regions` were laid as, into a spiral; a ring
/// shorter than its parameters' `least_turn` stays a loop.
pub(crate) fn wind(passes: &mut [PathPass], regions: &[RegionPass], p: &PathParams) {
    let lone = |k: usize| {
        let (pass, region) = (passes.get(k)?, regions.get(k)?);
        let shares = |j: Option<usize>| j.and_then(|j| passes.get(j)).is_some_and(|q| q.index == pass.index);
        if shares(k.checked_sub(1)) || shares(Some(k + 1)) {
            return None;
        }
        lone_ring(pass, region, p.least_turn)
    };
    let flat = |k: Option<usize>| k.and_then(|k| passes.get(k)).is_some_and(|q| q.warp.is_zero());
    let mut runs: Vec<(usize, Vec<Ring>)> = Vec::new();
    // The rings of the run being followed, the first on pass `first`.
    let (mut first, mut rings) = (0, Vec::<Ring>::new());
    // The first layer, on the bed, is laid flat: a spiral starts on the second at the earliest.
    for k in 1..=passes.len() {
        let same = k.checked_sub(1).and_then(|j| passes.get(j)).map(|q| q.material)
            == passes.get(k).map(|q| q.material);
        let below = rings.last();
        let ring = lone(k).and_then(|path| {
            let mut path = path.clone();
            let turned = below.is_some_and(|b| signed_area(&corners(b)) * signed_area(&path.points) < 0.0);
            if turned {
                path = backward(path);
            }
            Ring::new(&path, below.and_then(Ring::start))
        });
        let goes_on = match (&ring, below) {
            (Some(ring), Some(below)) => same && ring.rests_on(below),
            _ => false,
        };
        if !goes_on {
            let run = std::mem::take(&mut rings);
            if run.len() >= FEWEST {
                runs.push((first, run));
            }
            first = k;
        }
        rings.extend(ring.filter(|_| goes_on || flat(k.checked_sub(1))));
    }
    for (first, rings) in runs {
        for (i, ring) in rings.iter().enumerate() {
            let under = i.checked_sub(1).and_then(|j| rings.get(j));
            let height = |k: usize| passes.get(k).map_or(0.0, |q| q.height);
            let heights = [height(first + i - usize::from(i > 0)), height(first + i)];
            let Some(path) = turn(ring, under, heights, i + 1 == rings.len()) else { continue };
            let Some(pass) = passes.get_mut(first + i) else { continue };
            pass.climb = if i == 0 { Climb::Starts } else { Climb::RunsOn };
            if let Some(slot) = pass.paths.first_mut() {
                *slot = Path { role: slot.role, travel_crosses: slot.travel_crosses, ..path };
            }
        }
    }
}

fn corners(ring: &Ring) -> Vec<Point> {
    ring.places.iter().map(|p| p.at).collect()
}

/// A loop run the other way, from the same start.
fn backward(mut path: Path) -> Path {
    path.points.get_mut(1..).into_iter().for_each(<[Point]>::reverse);
    path.stations.get_mut(1..).into_iter().for_each(<[Station]>::reverse);
    path.overhang.reverse();
    path
}

/// One turn of a spiral, round `ring` over the ring `under` it, or over a flat layer; `heights`
/// are those of the layer below and its own. The last turn goes round once more, level.
fn turn(ring: &Ring, under: Option<&Ring>, [below, height]: [f64; 2], last: bool) -> Option<Path> {
    let first = under.and_then(Ring::start).or(ring.start())?;
    let start = ring.places.first()?;
    let slab = |thickness: f64| if height > 0.0 { thickness / height } else { 1.0 };
    let begin = if under.is_some() { slab(below) } else { 0.0 };
    let mut points = vec![first];
    let mut stations = vec![Station { width: start.width, drop: height, slab: begin }];
    let mut overhang = Vec::new();
    let mut lay = |at: Point, station: Station, hangs: f64| {
        if points.last().is_some_and(|p| *p != at) {
            points.push(at);
            stations.push(station);
            overhang.push(hangs);
        }
    };
    for q in ring.places.iter().skip(1) {
        let u = q.share;
        let (at, width, thickness) = match under.and_then(|r| r.nearest(q.at)) {
            Some((f, _)) => {
                // Round the ring a share is one with that a whole turn on.
                let v = f.share - (f.share - u).round();
                let at = if u >= 1.0 { q.at } else { between(f.at, q.at, u) };
                (at, f.width + u * (q.width - f.width), u * height + (1.0 - v) * below)
            }
            None => (q.at, q.width, u * height),
        };
        let station = Station { width, drop: (1.0 - u) * height, slab: slab(thickness.max(0.0)) };
        lay(at, station, q.overhang);
    }
    for q in ring.places.iter().skip(1).filter(|_| last) {
        // Hanging no less than the turn under it, it keeps its speed, and the plastic its flow.
        lay(q.at, Station { width: q.width, drop: 0.0, slab: 1.0 - q.share }, q.overhang);
    }
    let width = stations.iter().map(|s| s.width).sum::<f64>() / stations.len().max(1) as f64;
    if overhang.iter().all(|u| *u <= 0.0) {
        overhang.clear();
    }
    let path = Path::new(crate::Role::OUTER_WALL, width, false, points);
    Some(Path { stations, overhang, ..path })
}
