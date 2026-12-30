use rustaerial_math::{Mat3, Real, Vec3};
use rustaerial_model::Model;

use super::{epa, faces};

/// The most points that two shapes can touch at, MuJoCo's `mjMAXCONPAIR`.
const MOST_POINTS: usize = 50;

/// A place where two shapes touch.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Point<T> {
    /// The middle between the two surfaces, in the world.
    pub position: Vec3<T>,
    /// From the first shape to the second, in the world. Length one.
    pub normal: Vec3<T>,
    /// The distance between the surfaces, below zero if they overlap.
    pub distance: T,
    /// Where the first tangent should point to, roughly. Zero if that does not matter.
    pub tangent: Vec3<T>,
}

/// The points at which two shapes touch, and memory to find them.
#[derive(Clone, Debug)]
pub(crate) struct Points<T> {
    list: Vec<Point<T>>,
    reach: T,
    /// Added to the positions of all points.
    origin: Vec3<T>,
    /// The square of the least distance between two points of the list, and the one of
    /// both that is left out first. None if it is not known.
    closest: Option<(T, usize)>,
    pub(super) search: epa::Memory<T>,
    pub(super) faces: faces::Memory<T>,
}

impl<T: Real> Points<T> {
    pub fn new(model: &Model<T>) -> Self {
        Self {
            list: Vec::with_capacity(MOST_POINTS),
            search: epa::Memory::new(),
            faces: faces::Memory::new(model),
            ..Self::none()
        }
    }

    /// Takes no memory, and no points.
    pub fn none() -> Self {
        Self {
            list: Vec::new(),
            reach: T::ZERO,
            origin: Vec3::ZERO,
            closest: None,
            search: epa::Memory::none(),
            faces: faces::Memory::none(),
        }
    }

    /// Begins with another pair.
    pub(super) fn start(&mut self, reach: T) {
        self.list.clear();
        self.reach = reach;
        self.origin = Vec3::ZERO;
        self.closest = None;
    }

    /// From now on, positions are relative to this place.
    pub(super) fn set_origin(&mut self, origin: Vec3<T>) {
        self.origin = origin;
    }

    /// The distance up to which points count.
    pub fn reach(&self) -> T {
        self.reach
    }

    /// Adds a point, but not one that is farther away than [`reach`](Self::reach). If there
    /// are too many, the one is left out that has another one the closest to it. So those
    /// that stay are spread over the whole area. The deepest one always stays.
    pub fn push(&mut self, point: Point<T>) {
        // Nothing that is not a number gets through.
        let is_near = point.distance <= self.reach;
        if !is_near {
            return;
        }
        if self.list.len() < MOST_POINTS {
            self.list.push(point);
            self.closest = None;
            return;
        }
        let deepest = self.deepest();
        let (least, extra) = *self.closest.get_or_insert_with(|| closest(&self.list, deepest));
        let nearest =
            self.list.iter().enumerate().fold((least, None), |nearest, (index, other)| {
                let square = squared_distance(other, &point);
                if square < nearest.0 { (square, Some(index)) } else { nearest }
            });
        let is_deepest = point.distance < self.list[deepest].distance;
        let extra = match nearest.1 {
            Some(_) if !is_deepest => return,
            Some(index) => index,
            None => extra,
        };
        self.list.remove(extra);
        self.list.push(point);
        self.closest = None;
    }

    fn deepest(&self) -> usize {
        let least = |a: usize, b: usize| {
            if self.list[b].distance < self.list[a].distance { b } else { a }
        };
        (0..self.list.len()).fold(0, least)
    }

    pub(super) fn is_empty(&self) -> bool {
        self.list.is_empty()
    }

    /// The points so far, in which one can be replaced.
    pub(super) fn list_mut(&mut self) -> &mut [Point<T>] {
        &mut self.list
    }

    pub(super) fn iter(&self) -> impl Iterator<Item = Point<T>> {
        self.list.iter().map(|point| Point { position: point.position + self.origin, ..*point })
    }
}

fn squared_distance<T: Real>(a: &Point<T>, b: &Point<T>) -> T {
    let way = a.position - b.position;
    way.dot(way)
}

/// The square of the least distance between two points, and one of these, but not `keep`.
fn closest<T: Real>(points: &[Point<T>], keep: usize) -> (T, usize) {
    let mut best = (T::from_f64(f64::INFINITY), 0);
    for (a, one) in points.iter().enumerate() {
        for (b, other) in points.iter().enumerate().skip(a + 1) {
            let square = squared_distance(one, other);
            if square < best.0 {
                best = (square, if b == keep { a } else { b });
            }
        }
    }
    best
}

/// The axes of a contact with this normal, as rows. The first tangent is close to
/// `tangent`, or to y if that is zero, or to z if the normal is close to y.
///
/// Adapted from `mju_makeFrame` in `engine_util_spatial.c` of MuJoCo 4.2.0, see
/// THIRD-PARTY.md. Friction with a pyramid depends on these axes.
pub(super) fn frame<T: Real>(normal: Vec3<T>, tangent: Vec3<T>) -> Mat3<T> {
    let unit = |v: Vec3<T>| v * (T::ONE / v.norm());
    let wanted = if tangent.dot(tangent) >= T::from_f64(0.25) {
        tangent
    } else if normal.y.abs() < T::HALF {
        Vec3::new(T::ZERO, T::ONE, T::ZERO)
    } else {
        Vec3::new(T::ZERO, T::ZERO, T::ONE)
    };
    let mut last = normal.cross(wanted);
    let is_parallel = |v: Vec3<T>| v.dot(v) < T::EPSILON * T::EPSILON;
    if is_parallel(last) {
        last = normal.cross(Vec3::new(T::ONE, T::ZERO, T::ZERO));
        if is_parallel(last) {
            last = normal.cross(Vec3::new(T::ZERO, T::ONE, T::ZERO));
        }
    }
    let first = unit(last.cross(normal));
    Mat3::from_rows(normal, first, normal.cross(first))
}
