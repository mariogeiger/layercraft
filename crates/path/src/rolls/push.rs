//! What sets the rolls going: the walls, where they turn.
//!
//! The field feels a push `σ·Σ (Δn·(x − v)/ρ)·exp(−|x − v|²/2ρ²)` over the walls' vertices `v`,
//! `Δn` how the wall's normal turns there: a wave along the wall, sent from every corner. The
//! turns of a wall's parts add up to the whole's, so an arc pushes alike however finely it is cut;
//! along a straight wall or a circle's the push cancels, for nothing there tells one place from
//! another. The push turns and moves with the walls, reaches no farther than `ρ` and changes sign
//! in a mirror, which leaves the lines, the field's zeros, mirrored. Rolls then spread from the
//! corners at the field's own pace, so what is near a place shapes it before what is far.
//!
//! Where the walls say nothing, as in a disc, a breath in the solid's own frame settles it:
//! `β·cos(q0·x)`, straight lines square to its first axis, even both ways, so the frame's own ways
//! make no difference. It is laid from the solid's centroid, which every far change moves, so it is
//! as faint as can still be told from the arithmetic's rounding: a corner's rolls arrive first.

use super::Nodes;
use layercraft_geom::Point;

/// How hard a wall's turn pushes the field, and the breath.
const SIGMA: f64 = 0.1;
const BREATH: f64 = 1e-12;
/// How far a turn's push is laid, in `ρ`: to where it is fainter than the breath.
const FAR: f64 = 6.0;

/// The push at each node, row after row, of the walls `contours`, in the frame, on rolls `wave`
/// long, each turn's push `reach` wide.
pub(super) fn push(nodes: &Nodes, contours: &[Vec<Point>], wave: f64, reach: f64) -> Vec<f64> {
    let q0 = std::f64::consts::TAU / wave;
    let mut push: Vec<f64> =
        (0..nodes.len()).map(|n| BREATH * (q0 * nodes.node(n % nodes.nx, 0)[0]).cos()).collect();
    for contour in contours {
        for (v, turn) in turns(contour) {
            let lo = nodes.place([v[0] - FAR * reach, v[1] - FAR * reach]);
            let hi = nodes.place([v[0] + FAR * reach, v[1] + FAR * reach]);
            for j in lo[1].max(0)..=hi[1].min(nodes.ny as i64 - 1) {
                for i in lo[0].max(0)..=hi[0].min(nodes.nx as i64 - 1) {
                    let p = nodes.node(i as usize, j as usize);
                    let e = [(p[0] - v[0]) / reach, (p[1] - v[1]) / reach];
                    if let Some(f) = push.get_mut(j as usize * nodes.nx + i as usize) {
                        *f += SIGMA
                            * (turn[0] * e[0] + turn[1] * e[1])
                            * (-0.5 * (e[0] * e[0] + e[1] * e[1])).exp();
                    }
                }
            }
        }
    }
    push
}

/// Each vertex of a contour with how the normal turns there, the same whichever way round.
fn turns(contour: &[Point]) -> impl Iterator<Item = (Point, [f64; 2])> {
    let edges: Vec<(Point, [f64; 2])> = contour
        .iter()
        .zip(contour.iter().cycle().skip(1))
        .filter_map(|(a, b)| {
            let d = [b[0] - a[0], b[1] - a[1]];
            let length = d[0].hypot(d[1]);
            (length > 0.0).then(|| (*a, [d[1] / length, -d[0] / length]))
        })
        .collect();
    let before: Vec<[f64; 2]> =
        edges.iter().cycle().skip(edges.len().saturating_sub(1)).map(|e| e.1).take(edges.len()).collect();
    edges.into_iter().zip(before).map(|((v, n), m)| (v, [n[0] - m[0], n[1] - m[1]]))
}
