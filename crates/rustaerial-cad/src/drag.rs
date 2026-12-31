//! The drag of a body, as three areas.
//!
//! The estimate is the area that the body covers as seen along each axis, with one drag
//! coefficient. For blunt bodies, that is close to one value over a wide range of speeds.

use rustaerial_math::Vec3;
use serde::{Deserialize, Serialize};

use crate::{Look, many};

/// The drag coefficient of blunt things. S. F. Hoerner, "Fluid-Dynamic Drag", 1965, chapter
/// 3, has 1.05 for a cube, 1.17 for plates and 1.2 for a long cylinder across the flow.
const BLUNT: f64 = 1.1;

/// Squares along the longer side of the picture that is measured.
const SQUARES: usize = 2048;

/// What the air pushes against, with the meaning of `drag` in the model format.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Drag {
    /// The areas in m², as seen along x, y and z of the vehicle.
    pub area: [f64; 3],
    /// The drag coefficient for them.
    pub cd: f64,
    /// How it was estimated. Empty if somebody gave it. The model has it as a comment.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub reason: String,
}

impl Drag {
    pub(crate) fn is_valid(&self) -> bool {
        let area = Vec3::from_array(self.area);
        area.is_finite()
            && self.area.iter().all(|area| *area >= 0.0)
            && self.cd > 0.0
            && self.cd.is_finite()
    }
}

/// Estimates the drag of a body from what it looks like, without what touches nothing:
/// the air pushes on propellers too, but that belongs to the rotors.
///
/// The areas that parts cover together count once, and nothing else is known of how one
/// part stands in the wake of another. Smooth bodies have less drag than this.
#[must_use]
pub fn drag(looks: &[Look]) -> Option<Drag> {
    let solid: Vec<&Look> = looks.iter().filter(|look| !look.collision.pieces.is_empty()).collect();
    let areas = many::map(3, |axis| shadow(&solid, axis));
    let area = [areas[0]?, areas[1]?, areas[2]?];
    let reason = format!(
        "the areas are those that the shape covers as seen along each axis, and cd = {BLUNT} is \
         usual for blunt bodies; not measured, and the propellers are left out"
    );
    Some(Drag { area: area.map(|area| crate::write::rounded(area, 3)), cd: BLUNT, reason })
}

/// The area in m² that is covered as seen along an axis, or `None` if nothing is there.
fn shadow(looks: &[&Look], axis: usize) -> Option<f64> {
    let flat = |point: Vec3<f64>| {
        let Vec3 { x, y, z } = point;
        [[y, z], [x, z], [x, y]][axis]
    };
    let surfaces = || looks.iter().filter_map(|look| Some((look, look.shape.surface.as_ref()?)));
    let mut low = [f64::INFINITY; 2];
    let mut high = [f64::NEG_INFINITY; 2];
    for (look, surface) in surfaces() {
        let bounds = surface.bounds(&look.frame).map(flat);
        for side in 0..2 {
            low[side] = low[side].min(bounds[0][side]);
            high[side] = high[side].max(bounds[1][side]);
        }
    }
    let [width, height] = [high[0] - low[0], high[1] - low[1]];
    #[allow(clippy::cast_precision_loss, reason = "a small constant")]
    let step = width.max(height) / SQUARES as f64;
    if !(step > 0.0 && step.is_finite()) {
        return None;
    }
    // One more, so that rounding never leaves the picture.
    let columns = whole(width / step) + 1;
    let mut covered = vec![false; columns * (whole(height / step) + 1)];
    for (look, surface) in surfaces() {
        let place = |point: &Vec3<f64>| {
            let [u, v] = flat(look.frame.point_to_parent(*point));
            [(u - low[0]) / step, (v - low[1]) / step]
        };
        let points: Vec<[f64; 2]> = surface.points.iter().map(place).collect();
        for corners in &surface.triangles {
            let corner = |index: u32| points.get(index as usize).copied();
            if let [Some(a), Some(b), Some(c)] = corners.map(corner) {
                fill(&mut covered, columns, [a, b, c]);
            }
        }
    }
    #[allow(clippy::cast_precision_loss, reason = "a few million")]
    let count = covered.iter().filter(|own| **own).count() as f64;
    Some(count * step * step)
}

/// Marks all squares that have their middle in a triangle.
fn fill(covered: &mut [bool], columns: usize, mut corners: [[f64; 2]; 3]) {
    corners.sort_by(|a, b| a[1].total_cmp(&b[1]));
    let [a, b, c] = corners;
    // Where an edge is at some height.
    let at = |from: [f64; 2], to: [f64; 2], height: f64| {
        from[0] + (to[0] - from[0]) * ((height - from[1]) / (to[1] - from[1]))
    };
    for row in first(a[1])..first(c[1]) {
        #[allow(clippy::cast_precision_loss, reason = "a few thousand")]
        let height = row as f64 + 0.5;
        let long = at(a, c, height);
        let short = if height < b[1] { at(a, b, height) } else { at(b, c, height) };
        let (left, right) = (first(long.min(short)), first(long.max(short)));
        let row = row * columns;
        if let Some(squares) = covered.get_mut(row + left.min(columns)..row + right.min(columns)) {
            squares.fill(true);
        }
    }
}

/// The first square with its middle at or behind a place.
fn first(place: f64) -> usize {
    whole((place - 0.5).ceil())
}

#[allow(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "not below zero, and no larger than the picture"
)]
fn whole(value: f64) -> usize {
    value.max(0.0) as usize
}
