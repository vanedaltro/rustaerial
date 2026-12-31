//! Simple shapes that stand for a detailed one in contacts.
//!
//! A part is cut into pieces ([`split`]), and each becomes a box, a cylinder, a capsule or a
//! sphere if that fits ([`fit`]), or its convex hull ([`hull`]). How far the result is from
//! the part is measured on the part itself ([`measure`]).

mod fit;
mod hull;
mod measure;
mod split;

use rustaerial_math::{Frame, Vec3};
use serde::{Deserialize, Serialize};

use self::measure::{Care, Cover, Part};
use self::split::Goal;
use crate::{CadError, Surface, Watch, many};

type Vector = Vec3<f64>;
type Triangle = [Vector; 3];

/// How closely the shapes for contact follow the parts.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct CollisionSettings {
    /// The most pieces for each part.
    pub pieces: usize,
    /// How far the pieces may be from the part, in m. A part gets no more pieces than it
    /// needs for this. If the most pieces are not enough, the distance is larger.
    pub error: f64,
}

impl Default for CollisionSettings {
    fn default() -> Self {
        Self { pieces: 16, error: 0.002 }
    }
}

impl CollisionSettings {
    pub(crate) fn check(self) -> Result<(), CadError> {
        let wrong = |text: &str| Err(CadError::new("", format!("the settings: {text}")));
        if !(1..=256).contains(&self.pieces) {
            return wrong("'pieces' in 'collision' must be from 1 to 256");
        }
        if !(self.error >= 1e-5 && self.error.is_finite()) {
            return wrong("'error' in 'collision' must be at least 0.00001 m");
        }
        Ok(())
    }
}

/// A convex shape, in the frame of its part.
#[derive(Clone, Debug, PartialEq)]
pub enum Piece {
    /// A box around the origin of `frame`.
    Box {
        /// Its middle and its axes.
        frame: Frame<f64>,
        /// Half the lengths of its sides.
        half_lengths: Vec3<f64>,
    },
    /// A cylinder around the origin of `frame`, along its z axis.
    Cylinder {
        /// Its middle and its axes.
        frame: Frame<f64>,
        /// Its radius.
        radius: f64,
        /// Half its length.
        half_length: f64,
    },
    /// A cylinder with half a sphere on each end, along the z axis of `frame`.
    Capsule {
        /// Its middle and its axes.
        frame: Frame<f64>,
        /// The radius of the cylinder and of its ends.
        radius: f64,
        /// Half the length of the cylinder, without its ends.
        half_length: f64,
    },
    /// A sphere.
    Sphere {
        /// Its middle.
        center: Vec3<f64>,
        /// Its radius.
        radius: f64,
    },
    /// The triangles of a convex shape.
    Hull(Surface),
}

/// What stands for one part.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Collision {
    /// The shapes. Together they contain the part, except for what `error` allows.
    pub pieces: Vec<Piece>,
    /// How far they can be from the part, in m: no point on their common surface is farther
    /// from it, and no point of the part is farther outside of them. This includes the way
    /// to the middle of a hole or gap that they fill. It is measured, and a little too large
    /// rather than too small. `None` if it was not measured.
    pub error: Option<f64>,
}

/// Finds shapes that stand for a part.
///
/// The result depends only on the part and the settings, and not on the computer.
#[must_use]
pub fn collision(surface: &Surface, settings: &CollisionSettings) -> Collision {
    collision_watched(surface, settings, &Watch::default()).unwrap_or_default()
}

/// The same as [`collision()`], or `None` soon after [`Watch::cancel`].
#[must_use]
pub fn collision_watched(
    surface: &Surface,
    settings: &CollisionSettings,
    watch: &Watch,
) -> Option<Collision> {
    if watch.is_cancelled() {
        return None;
    }
    let [low, high] = surface.bounds(&Frame::IDENTITY);
    let size = (high - low).norm();
    // Such a file is broken, and the numbers below would be too large or too small.
    if !(size < 1e6 && low.norm() < 1e6) || settings.check().is_err() {
        return Some(Collision::default());
    }
    let triangles = hull::faces(surface);
    if triangles.is_empty() {
        return Some(Collision::default());
    }
    let part = Part::new(triangles.clone());
    let goal = Goal { pieces: settings.pieces, error: settings.error, watch };
    let groups = split::split(&part, triangles, &goal)?;
    // What hides the inner sides of a piece are the others, for which hulls stand at first.
    let slack = 1e-3 * settings.error;
    let covers = many::map(groups.len(), |index| {
        let hull = hull::hull_of(groups[index].iter())?;
        Some(Cover::new(Piece::Hull(hull), slack))
    });
    let found = many::map(groups.len(), |index| {
        piece(&part, &groups[index], &others(&covers, &[index]), &goal)
    });
    let covers: Vec<Option<Cover>> = found
        .iter()
        .map(|(piece, inward)| Some(Cover::new(piece.clone(), inward + slack)))
        .collect();
    let errors = many::map(groups.len(), |index| {
        let (piece, inward) = &found[index];
        reach(&part, piece, &others(&covers, &[index]), &goal, f64::INFINITY).max(*inward)
    });
    if watch.is_cancelled() {
        return None;
    }
    Some(Collision {
        pieces: found.into_iter().map(|(piece, _)| piece).collect(),
        error: Some(errors.into_iter().fold(0.0, f64::max)),
    })
}

/// What hides sides of some pieces: all others.
fn others<'c>(covers: &'c [Option<Cover>], but: &[usize]) -> Vec<&'c Cover> {
    let others = covers.iter().enumerate().filter(|(index, _)| !but.contains(index));
    others.filter_map(|(_, cover)| cover.as_ref()).collect()
}

/// How far a piece sticks out of the part. The result is not too small, unless it is above
/// `enough`.
fn reach(part: &Part, piece: &Piece, covers: &[&Cover], goal: &Goal<'_>, enough: f64) -> f64 {
    let (allowed, watch) = (goal.error, goal.watch);
    let care = Care { share: 0.02, length: 0.01 * allowed, gap: allowed, work: 60_000, watch };
    let (faces, outside) = fit::triangles(piece);
    part.reach(&faces, covers, care, enough)[1] + outside
}

/// The simplest shape around some triangles of a part that is near enough, and how far the
/// triangles stick out of it. If none is near enough, it is the hull.
fn piece(part: &Part, triangles: &[Triangle], covers: &[&Cover], goal: &Goal<'_>) -> (Piece, f64) {
    if goal.watch.is_cancelled() {
        return (Piece::Sphere { center: Vector::ZERO, radius: 0.0 }, 0.0);
    }
    let Some(hull) = hull::hull_of(triangles.iter()) else {
        return (flat(triangles), 0.0);
    };
    let mut best: Option<(Piece, f64)> = None;
    let mut least = goal.error;
    for piece in fit::candidates(&hull) {
        let inward = fit::sticking_out(&hull.points, &piece);
        if inward > least {
            continue;
        }
        let error = reach(part, &piece, covers, goal, least).max(inward);
        // Of shapes that are about equally good, the first is the simplest.
        if error < least {
            least = 0.9 * error;
            best = Some((piece, inward));
        }
    }
    best.unwrap_or_else(|| {
        let (hull, inward) = hull::simplified(hull);
        (Piece::Hull(hull), inward)
    })
}

/// The nearest place of a surface, for other questions than contacts.
pub(crate) struct Nearest(Part);

impl Nearest {
    pub fn new(surface: &Surface) -> Self {
        Self(Part::new(hull::faces(surface)))
    }

    /// How far a point is from the surface.
    pub fn distance(&self, point: Vector) -> f64 {
        self.0.nearest(point).1
    }
}

pub(crate) use fit::axes_with;
pub(crate) use measure::Part as Tree;

/// A box around triangles that are in one plane or on one line.
fn flat(triangles: &[Triangle]) -> Piece {
    let points: Vec<Vector> = triangles.iter().flatten().copied().collect();
    let shape = Surface { points, triangles: Vec::new() };
    let normal = fit::normals(triangles, 1).first().copied();
    let axes = fit::axes_with(normal.unwrap_or(Vector::new(0.0, 0.0, 1.0)));
    let [low, high] = shape.bounds(&Frame { rotation: axes.transpose(), position: Vector::ZERO });
    let half = ((high - low) * 0.5).to_array().map(|half| half.max(fit::THIN));
    Piece::Box {
        frame: Frame { rotation: axes, position: axes * ((low + high) * 0.5) },
        half_lengths: Vector::from_array(half),
    }
}
