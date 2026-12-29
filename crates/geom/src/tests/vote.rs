//! The frame's first axis: the way most of the walls run, which nothing far away turns.

use super::*;

/// The outline turned by `turn` degrees and moved, as a region.
fn placed(outline: &[Point], turn: f64) -> Region {
    let (s, c) = turn.to_radians().sin_cos();
    let at = |p: &Point| [c * p[0] - s * p[1] + 31.0, s * p[0] + c * p[1] - 17.0];
    union_contours(&[outline.iter().map(at).collect()]).unwrap()
}

/// How far the frame's first axis lies from `turn` degrees, as a line.
fn off(outline: &[Point], turn: f64) -> f64 {
    let frame = Frame::of(std::iter::once((&placed(outline, turn), 1.0)));
    let d = (frame.angle() - turn).rem_euclid(180.0);
    d.min(180.0 - d)
}

#[test]
fn a_wing_at_one_end_of_a_bar_does_not_turn_its_axis() {
    let bar = [[0.0, 0.0], [140.0, 0.0], [140.0, 36.0], [0.0, 36.0]];
    // Its axis of inertia turned by 6°, and the lines of every full layer above infill with it.
    let winged = [[0.0, 0.0], [140.0, 0.0], [170.0, -30.0], [190.0, 0.0], [140.0, 36.0], [0.0, 36.0]];
    for turn in [0.0, 23.0, 90.0, 171.0] {
        assert!(off(&bar, turn) < 1e-4, "{turn}°: {}", off(&bar, turn));
        assert!(off(&winged, turn) < 1e-4, "{turn}°: {}", off(&winged, turn));
    }
}

#[test]
fn walls_with_no_majority_leave_the_axis_to_the_spread() {
    // An ellipse's walls run every way alike but for its length, along which it spreads most.
    let ellipse: Vec<Point> = (0..90)
        .map(|k| std::f64::consts::TAU * k as f64 / 90.0)
        .map(|a| [30.0 * a.cos(), 20.0 * a.sin()])
        .collect();
    for turn in [0.0, 40.0] {
        assert!(off(&ellipse, turn) < 1e-3, "{turn}°: {}", off(&ellipse, turn));
    }
}
