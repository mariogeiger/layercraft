//! Boolean operations, offsets and line clipping on regions, in integer nanometres.
//!
//! Coordinates go onto one global lattice of `GRID_MM` (integers in nanometres, origin at
//! zero) and `i_overlay`'s integer engine works there exactly. Every result lies on that lattice,
//! so two results agree bit for bit where they meet, and two consecutive points of a contour are
//! at least a lattice step apart.
//!
//! Rounding to the lattice moves a point by under half a step, so two roundings of one edge,
//! such as the sections of a vertical wall at two heights, differ by strips a step thin, an
//! offset leaves needles as thin where very short edges meet, and a chain of operations makes
//! them a few steps thick. The exact results have none: no result keeps a contour thinner than
//! `RESOLUTION_MM`, a thousand steps.

use crate::moved::{Join, moved_contour};
use crate::{GeomError, Point, Polyline, Region, check_points, check_value, signed_area};
use i_overlay::core::fill_rule::FillRule;
use i_overlay::core::overlay::IntOverlayOptions;
use i_overlay::core::overlay_rule::OverlayRule;
use i_overlay::core::single::SingleIntOverlay;
use i_overlay::i_float::int::point::IntPoint;
use i_overlay::string::clip::{ClipRule, IntClip};
use i_overlay::string::overlay::StringOverlay;
use i_overlay::string::rule::StringRule;
use i_triangle::int::triangulatable::IntTriangulatable;
use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::TAU;

/// The lattice every result lies on, in mm: a nanometre, a thousandth of a printer's finest
/// step, and the distance under which CAD programs such as SolidCraft weld points.
pub const GRID_MM: f64 = 1e-6;
/// Lattice steps per millimetre.
pub(crate) const STEPS: f64 = 1e6;
/// The thinnest contour a result keeps, in mm: a micrometre, a printer's finest step, far above
/// the few steps that rounding debris reaches and far below anything a bead can fill.
pub const RESOLUTION_MM: f64 = 1e-3;

/// The smallest interior angle kept sharp by an offset; sharper corners are clipped (radians).
const MITER_MIN_ANGLE: f64 = 0.1;

/// The smallest interior angle an opening grows back sharp: a right angle, less the lattice's
/// rounding. A sharper corner of the shrunk region is where two sides close in on a neck, and its
/// mitre would run on into it.
const OPENED_MIN_ANGLE: f64 = 1.5;

/// How far one stage of a disc offset goes, in mm. The edges of a contour moved past what it
/// bounds all cross: an erosion deep past a thin band, the common case, costs the square of its
/// edges. The disc's erosions and dilations add up, `E(E(A, a), b) = E(A, a + b)`, so that stages
/// reach the same set with the crossings local, what is thin gone early, and an end at empty. A
/// stage is under a bead's half-width, so that a band of a few beads dies within a stage or two;
/// on a Benchy, 0.25 mm spends 9 s in here where 1 mm spent 50 s.
const DISC_STAGE_MM: f64 = 0.25;

/// A point of the lattice, in steps.
pub(crate) type Lattice = IntPoint<i64>;

/// The lattice point nearest `p`.
pub(crate) fn to_lattice(p: &Point) -> Lattice {
    // Checked inputs are within LIMIT_MM, so the steps fit an i64 with room to spare.
    IntPoint::new((p[0] * STEPS).round() as i64, (p[1] * STEPS).round() as i64)
}

pub(crate) fn from_lattice(q: &Lattice) -> Point {
    [q.x as f64 / STEPS, q.y as f64 / STEPS]
}

pub(crate) fn contours_to_lattice(contours: &[Vec<Point>]) -> Vec<Vec<Lattice>> {
    contours.iter().map(|c| c.iter().map(to_lattice).collect()).collect()
}

pub(crate) fn region_to_lattice(region: &Region) -> Vec<Vec<Vec<Lattice>>> {
    region.iter().map(|shape| contours_to_lattice(shape)).collect()
}

pub(crate) fn from_lattice_shapes(shapes: &[Vec<Vec<Lattice>>]) -> Region {
    shapes.iter().map(|shape| shape.iter().map(|c| c.iter().map(from_lattice).collect()).collect()).collect()
}

/// The region of lattice shapes, without their slivers.
fn region_from_lattice(shapes: Vec<Vec<Vec<Lattice>>>) -> Region {
    from_lattice_shapes(&without_slivers(shapes))
}

fn check_region(region: &Region) -> Result<(), GeomError> {
    check_points(region.iter().flatten().flatten())
}

/// The region covered by contours under the even-odd rule: a closed loop of any orientation
/// encloses what is inside it, and an enclosed loop makes a hole.
pub fn union_contours(contours: &[Vec<Point>]) -> Result<Region, GeomError> {
    fill(contours, FillRule::EvenOdd)
}

/// The points of positive winding number: the region bounded by oriented loops, where a
/// counterclockwise loop adds one and a clockwise loop subtracts one. Overlapping solids merge.
pub fn winding_region(contours: &[Vec<Point>]) -> Result<Region, GeomError> {
    fill(contours, FillRule::Positive)
}

fn fill(contours: &[Vec<Point>], rule: FillRule) -> Result<Region, GeomError> {
    check_points(contours.iter().flatten())?;
    let empty: Vec<Vec<Lattice>> = Vec::new();
    Ok(region_from_lattice(contours_to_lattice(contours).overlay(&empty, OverlayRule::Subject, rule)))
}

/// The union of two regions.
pub fn union(a: &Region, b: &Region) -> Result<Region, GeomError> {
    boolean(a, b, OverlayRule::Union)
}

/// The part of `a` outside `b`.
pub fn difference(a: &Region, b: &Region) -> Result<Region, GeomError> {
    boolean(a, b, OverlayRule::Difference)
}

/// The part of `a` inside `b`.
pub fn intersection(a: &Region, b: &Region) -> Result<Region, GeomError> {
    boolean(a, b, OverlayRule::Intersect)
}

fn boolean(a: &Region, b: &Region, rule: OverlayRule) -> Result<Region, GeomError> {
    check_region(a)?;
    check_region(b)?;
    let (a, b) = (region_to_lattice(a), region_to_lattice(b));
    Ok(region_from_lattice(a.overlay(&b, rule, FillRule::NonZero)))
}

/// The region grown by `distance` (shrunk when negative), with mitred corners.
pub fn offset(region: &Region, distance: f64) -> Result<Region, GeomError> {
    mitred(region, distance, MITER_MIN_ANGLE)
}

/// The region grown by `distance`, its corners mitred down to `sharpest`, clipped below (radians).
fn mitred(region: &Region, distance: f64, sharpest: f64) -> Result<Region, GeomError> {
    check_region(region)?;
    check_value(distance)?;
    let steps = (distance * STEPS).round() as i64;
    if region.is_empty() {
        return Ok(Vec::new());
    }
    if steps == 0 {
        return Ok(region.clone());
    }
    let shapes = moved_region(&region_to_lattice(region), steps as f64, Join::Mitre { sharpest });
    Ok(from_lattice_shapes(&shapes))
}

/// The region grown by `distance` (shrunk when negative) with round corners: its Minkowski sum
/// with a disc, or what lies at least that deep in it. It moves with the region's boundary as a
/// set, so a step of rounding there moves it by no more; a mitre, which follows each edge's
/// direction, would turn a step-long edge into a spike. Each arc is cut into equal chords within
/// `RESOLUTION_MM` of it, the same however the region is turned or mirrored, which turns the
/// arc round.
pub fn disc_offset(region: &Region, distance: f64) -> Result<Region, GeomError> {
    check_region(region)?;
    check_value(distance)?;
    let total = (distance * STEPS).round() as i64;
    if region.is_empty() {
        return Ok(Vec::new());
    }
    if total == 0 {
        return Ok(region.clone());
    }
    let shapes = disc_stages(region_to_lattice(region), total, chord_within_resolution(total));
    Ok(from_lattice_shapes(&shapes))
}

/// The erosions of one region by growing depths, each from the one before, the disc's erosions
/// adding up: `E(E(A, a), b) = E(A, a + b)`.
pub struct Erosions {
    shapes: Vec<Vec<Vec<Lattice>>>,
    depth: i64,
    chord: f64,
}

impl Erosions {
    /// A region's erosions, as deep as `deepest` at most, their arcs within `RESOLUTION_MM`.
    pub fn new(region: &Region, deepest: f64) -> Result<Erosions, GeomError> {
        check_region(region)?;
        check_value(deepest)?;
        let chord = chord_within_resolution((deepest * STEPS).round() as i64);
        Ok(Erosions { shapes: region_to_lattice(region), depth: 0, chord })
    }

    /// The erosion `depth` deep, or as deep as it already is.
    pub fn at(&mut self, depth: f64) -> Result<Region, GeomError> {
        check_value(depth)?;
        let target = (depth * STEPS).round() as i64;
        if target > self.depth {
            self.shapes = disc_stages(std::mem::take(&mut self.shapes), self.depth - target, self.chord);
            self.depth = target;
        }
        Ok(from_lattice_shapes(&self.shapes))
    }
}

/// The angle a chord of an arc `steps` of the lattice in radius may span to stay within
/// `RESOLUTION_MM` of it.
fn chord_within_resolution(steps: i64) -> f64 {
    let ratio = 1.0 - RESOLUTION_MM * STEPS / steps.abs().max(1) as f64;
    2.0 * ratio.clamp(-1.0, 1.0).acos()
}

/// A region moved `total` steps of the lattice in equal stages, whose rounding adds up to that
/// exactly, and whose single-vertex turns leave arcs of any radius up to `total` within a chord.
fn disc_stages(mut shapes: Vec<Vec<Vec<Lattice>>>, total: i64, chord: f64) -> Vec<Vec<Vec<Lattice>>> {
    let stages = (total.unsigned_abs() as f64 / (DISC_STAGE_MM * STEPS)).ceil().max(1.0) as i64;
    let mut done = 0;
    for k in 1..=stages {
        let upto = ((total as i128 * k as i128) as f64 / stages as f64).round() as i64;
        shapes = moved_region(&shapes, (upto - done) as f64, Join::Round { chord });
        done = upto;
        if shapes.is_empty() {
            break;
        }
    }
    shapes
}

/// A region with its boundary moved `steps` of the lattice out along its edges' normals, parted
/// edges joined by `join`: the outer contours' offsets less the holes' (`moved_contour`).
fn moved_region(region: &[Vec<Vec<Lattice>>], steps: f64, join: Join) -> Vec<Vec<Vec<Lattice>>> {
    let empty: Vec<Vec<Lattice>> = Vec::new();
    let mut parts: Vec<Vec<Lattice>> = Vec::new();
    for contour in region.iter().flatten() {
        let mut contour = contour.clone();
        contour.dedup();
        while contour.len() > 1 && contour.first() == contour.last() {
            contour.pop();
        }
        let twice_area = doubled_area(&contour);
        if contour.len() < 3 || twice_area == 0 {
            continue;
        }
        let outer = twice_area > 0;
        let grows = outer == (steps > 0.0);
        // Whatever is left has a disc of radius `steps` round it in the contour.
        if !grows && (twice_area.unsigned_abs() as f64) < TAU * steps * steps {
            continue;
        }
        let rule = if outer { FillRule::Positive } else { FillRule::Negative };
        let moved = moved_contour(&contour, steps, join);
        let mut shapes = vec![moved.curve].overlay(&empty, OverlayRule::Subject, rule);
        if !moved.strips.is_empty() {
            let rule = if grows { OverlayRule::Union } else { OverlayRule::Difference };
            shapes = shapes.overlay(&united(&moved.strips), rule, FillRule::NonZero);
        }
        parts.extend(shapes.into_iter().flatten().map(|mut c| {
            if !outer {
                c.reverse();
            }
            c
        }));
    }
    without_slivers(parts.overlay(&empty, OverlayRule::Subject, FillRule::Positive))
}

/// The union of contours each overlapping the next.
fn united(contours: &[Vec<Lattice>]) -> Vec<Vec<Vec<Lattice>>> {
    let parts = contours.iter().map(|c| vec![vec![c.clone()]]).collect();
    by_halves(parts, |a, b| a.overlay(b, OverlayRule::Union, FillRule::NonZero)).unwrap_or_default()
}

/// All of `parts` merged, neighbours first, then the neighbours those make: a union so built meets
/// each outline a few times, where all the parts at once would cross each other.
pub(crate) fn by_halves<T>(mut parts: Vec<T>, mut merge: impl FnMut(&T, &T) -> T) -> Option<T> {
    while parts.len() > 1 {
        let mut merged = Vec::with_capacity(parts.len().div_ceil(2));
        let mut left = parts.into_iter();
        while let Some(a) = left.next() {
            merged.push(match left.next() {
                Some(b) => merge(&a, &b),
                None => a,
            });
        }
        parts = merged;
    }
    parts.pop()
}

/// Twice a lattice contour's signed area, positive counterclockwise.
fn doubled_area(contour: &[Lattice]) -> i128 {
    let n = contour.len();
    (0..n)
        .filter_map(|i| Some((contour.get(i)?, contour.get((i + 1) % n)?)))
        .map(|(a, b)| a.x as i128 * b.y as i128 - b.x as i128 * a.y as i128)
        .sum()
}

/// What of the region a disc of radius `r` within it reaches: shrunk by `r` and grown back,
/// round, the parts narrower than `2r` gone.
pub fn disc_opening(region: &Region, r: f64) -> Result<Region, GeomError> {
    if r <= 0.0 || region.is_empty() {
        return Ok(region.clone());
    }
    let core = disc_offset(region, -r)?;
    intersection(&disc_offset(&core, r)?, region)
}

/// Whether a contour is at least `RESOLUTION_MM` thick, its thickness being twice its area over
/// its perimeter: the width of a strip, half the radius of a disc.
fn resolved(contour: &[Lattice]) -> bool {
    let n = contour.len();
    let perimeter: f64 = (0..n)
        .filter_map(|i| Some((contour.get(i)?, contour.get((i + 1) % n)?)))
        .map(|(a, b)| ((b.x - a.x) as f64).hypot((b.y - a.y) as f64))
        .sum();
    doubled_area(contour).unsigned_abs() as f64 >= perimeter * RESOLUTION_MM * STEPS
}

/// The shapes without the contours thinner than `RESOLUTION_MM`: rounding debris.
fn without_slivers(shapes: Vec<Vec<Vec<Lattice>>>) -> Vec<Vec<Vec<Lattice>>> {
    shapes
        .into_iter()
        .filter(|shape| shape.first().is_some_and(|outer| resolved(outer)))
        .map(|shape| {
            let mut contours = shape.into_iter();
            let outer = contours.next();
            outer.into_iter().chain(contours.filter(|hole| resolved(hole))).collect()
        })
        .collect()
}

/// The pieces of `lines` inside `region`, each running the way its line runs and as far as it
/// runs inside: a piece ends where its line ends, meets the region's boundary or crosses a line.
/// A line that ends where it starts is a ring, which goes on through its start.
pub fn clip_lines(lines: &[Polyline], region: &Region) -> Result<Vec<Polyline>, GeomError> {
    check_points(lines.iter().flatten())?;
    check_region(region)?;
    if lines.is_empty() || region.is_empty() {
        return Ok(Vec::new());
    }
    let rule = ClipRule { invert: false, boundary_included: false };
    let paths = contours_to_lattice(lines);
    let pieces = region_to_lattice(region).clip_paths(&paths, FillRule::NonZero, rule);
    let pieces = rejoined(pieces, &cut_points(&paths));
    Ok(pieces.iter().map(|p| p.iter().map(from_lattice).collect()).collect())
}

/// Where a run of a line inside a region may come back cut in two, the half before ending there
/// and the half after starting there: the start of a ring, a line closed back to it, and the
/// vertices where a line, closed or not, comes in from above and goes back up, in the order x
/// then y, below both of their neighbours, since `i_overlay` walks each run from its least point.
fn cut_points(paths: &[Vec<Lattice>]) -> BTreeSet<Lattice> {
    let mut cuts = BTreeSet::new();
    for path in paths {
        let mut points = path.clone();
        points.dedup();
        let closed = points.len() > 2 && points.first() == points.last();
        if closed {
            points.pop();
            cuts.extend(points.first().copied());
        }
        let n = points.len();
        let inner = if closed { 0..n } else { 1..n.saturating_sub(1) };
        for i in inner {
            let around = [points.get((i + n - 1) % n), points.get(i), points.get((i + 1) % n)];
            if let [Some(before), Some(p), Some(after)] = around
                && p < before
                && p < after
            {
                cuts.insert(*p);
            }
        }
    }
    cuts
}

/// The pieces joined again where one ends and the next starts at one of `cuts`.
fn rejoined(pieces: Vec<Vec<Lattice>>, cuts: &BTreeSet<Lattice>) -> Vec<Vec<Lattice>> {
    let mut starting: BTreeMap<Lattice, Vec<usize>> = BTreeMap::new();
    for (i, piece) in pieces.iter().enumerate() {
        if let Some(start) = piece.first().filter(|s| cuts.contains(s)) {
            starting.entry(*start).or_default().push(i);
        }
    }
    let mut next = vec![None; pieces.len()];
    let mut follows = vec![false; pieces.len()];
    for (i, piece) in pieces.iter().enumerate() {
        let Some(after) = piece.last().and_then(|end| starting.get_mut(end)) else { continue };
        let Some(k) = after.iter().position(|&j| j != i) else { continue };
        let j = after.swap_remove(k);
        if let (Some(n), Some(f)) = (next.get_mut(i), follows.get_mut(j)) {
            (*n, *f) = (Some(j), true);
        }
    }
    // Chains from the pieces that follow none, then the loops left.
    let mut taken = vec![false; pieces.len()];
    let heads = (0..pieces.len()).filter(|&i| follows.get(i) == Some(&false));
    let mut joined = Vec::new();
    for head in heads.chain(0..pieces.len()) {
        let mut chain: Vec<Lattice> = Vec::new();
        let mut at = Some(head);
        while let Some(i) = at.filter(|&i| taken.get(i) == Some(&false)) {
            if let Some(t) = taken.get_mut(i) {
                *t = true;
            }
            let piece = pieces.get(i).map_or(&[][..], |p| p.as_slice());
            chain.extend(piece.iter().skip(usize::from(!chain.is_empty())));
            at = next.get(i).copied().flatten();
        }
        if !chain.is_empty() {
            joined.push(chain);
        }
    }
    joined
}

/// The region without its parts narrower than `2r`: shrunk by `r`, then grown back. Right and
/// blunt corners stay whole; the tip of a sharper one is narrow, and goes.
pub fn opening(region: &Region, r: f64) -> Result<Region, GeomError> {
    if r <= 0.0 || region.is_empty() {
        return Ok(region.clone());
    }
    let core = offset(region, -r)?;
    intersection(&mitred(&core, r, OPENED_MIN_ANGLE)?, region)
}

/// Triangles covering the region exactly, without overlap: their corners, on the lattice, and
/// counterclockwise index triples into them.
pub fn triangulate(region: &Region) -> Result<(Vec<Point>, Vec<[u32; 3]>), GeomError> {
    check_region(region)?;
    let mesh = region_to_lattice(region).triangulate().into_triangulation::<u32>();
    let (triangles, _) = mesh.indices.as_chunks::<3>();
    Ok((mesh.points.iter().map(from_lattice).collect(), triangles.to_vec()))
}

/// The faces segments cut a region into, each a shape of the result, all from one pass so that
/// neighbours share their corners.
pub fn slice(region: &Region, segments: &[[Point; 2]]) -> Result<Region, GeomError> {
    check_region(region)?;
    check_points(segments.iter().flatten())?;
    let paths: Vec<Vec<Lattice>> = segments.iter().map(|s| s.iter().map(to_lattice).collect()).collect();
    Ok(from_lattice_shapes(&sliced(&region_to_lattice(region), &paths)))
}

/// The faces lattice paths cut lattice shapes into, all from one pass, every point kept, so that
/// neighbours share every corner.
pub(crate) fn sliced(shapes: &[Vec<Vec<Lattice>>], paths: &[Vec<Lattice>]) -> Vec<Vec<Vec<Lattice>>> {
    let mut overlay = StringOverlay::from_shape_custom(shapes, IntOverlayOptions::keep_all_points());
    overlay.add_string_source(paths);
    overlay
        .build_graph_view(FillRule::NonZero)
        .map(|graph| graph.extract_shapes_custom(StringRule::Slice, IntOverlayOptions::keep_all_points()))
        .unwrap_or_default()
}

/// The area of a region: outer contours count positive, holes negative.
pub fn area(region: &Region) -> f64 {
    region.iter().flatten().map(|c| signed_area(c)).sum()
}
