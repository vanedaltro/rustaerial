//! Points between terrain and a convex shape.
//!
//! Between four neighbouring heights there are two triangles. Each, with all below it, is
//! a convex prism, and [`convex::touch`] works for that. But the walls between prisms are
//! not real: something that is pushed out through one would be stopped by an edge that is
//! not there. Such points go to the top of the prism instead, or are left out if another
//! prism has them.
//!
//! The idea and the tolerances follow `engine_collision_nonconvex.c` of MuJoCo 4.2.0, see
//! THIRD-PARTY.md, with fewer special cases.

use rustaerial_math::{Frame, Real, Vec3};
use rustaerial_model::{HeightField, Model};

use super::convex::{self, Core, Kind, Touch};
use super::faces::{self, top_normal};
use super::{Placed, Point, Points, quick};

/// The sine of an angle that is only rounding.
const ROUNDING: f64 = 1e-5;

pub(super) fn collide<T: Real>(
    model: &Model<T>,
    field: &Placed<'_, T>,
    other: &Placed<'_, T>,
    points: &mut Points<T>,
) {
    let several = model.options().constraints.several_contacts;
    let reach = points.reach();
    let shape = Core::new(model, other);
    // Everything is in the axes of the field, but relative to the other shape. So its
    // coordinates are small, however large the terrain is.
    let grid = Grid::new(model, &model.height_fields()[field.shape.part], field, other);
    let middle = field.pose.rotation.transpose_mul(other.pose.rotation * other.shape.box_center);
    let axes = field.pose.rotation.transpose();
    let [x, y, z] = [axes.x, axes.y, axes.z].map(|axis| quick::extent(other, axis) + reach);
    let half = Vec3::new(x, y, z);
    let (low, high) = (middle - half, middle + half);
    if high.z < grid.bottom {
        return;
    }
    // Below the other shape by a lot, the bottom only costs accuracy.
    let far = low.z - other.shape.radius * T::from_f64(4.0);
    let bottom = grid.bottom.select_less(far, far, grid.bottom);

    let tolerance = other.shape.radius * T::from_f64(1e-4);
    // Of the prisms where no normal is right, that which is the deepest.
    let mut rejected: Option<Touch<T>> = None;
    for row in grid.cells(low.y, high.y, 1) {
        for column in grid.cells(low.x, high.x, 0) {
            for half in [Half::Left, Half::Right] {
                let place = Place { row, column, half };
                let top = grid.triangle(place);
                if top.iter().all(|corner| corner.z < low.z) {
                    continue;
                }
                let prism = Core {
                    size: radius(&top, bottom),
                    kind: Kind::Prism(top, bottom),
                    pose: Frame { position: Vec3::ZERO, ..field.pose },
                    radius: T::ZERO,
                };
                let found = convex::touch(model, &prism, &shape, reach, &mut points.search);
                let Some(touch) = found else { continue };
                let side = grid.side(&touch, place, &top, &prism.pose, tolerance);
                let real = match side {
                    Side::Surface => Some(touch),
                    _ => grid
                        .faces(place, &top, bottom)
                        .into_iter()
                        .take(if side == Side::Wall { 5 } else { 1 })
                        .flatten()
                        .filter_map(|(face, count)| {
                            let face = &face[..count];
                            push_out(&shape, &prism.pose, face, &touch, side, tolerance)
                        })
                        .reduce(
                            |least, touch| {
                                if touch.distance > least.distance { touch } else { least }
                            },
                        )
                        .filter(|touch| touch.distance <= reach),
                };
                let Some(touch) = real else {
                    if rejected.is_none_or(|deepest| touch.distance < deepest.distance) {
                        rejected = Some(touch);
                    }
                    continue;
                };
                faces::spread(&prism, &shape, &touch, reach, several, &mut points.faces);
                for index in 0..points.faces.found.len() {
                    let point = points.faces.found[index];
                    add(point, other.shape.radius, points);
                }
            }
        }
    }
    if points.is_empty()
        && let Some(touch) = rejected
    {
        points.push(touch.middle());
    }
}

/// Adds a point, unless a neighbouring prism has the same. Of both, the deeper one stays.
fn add<T: Real>(point: Point<T>, size: T, points: &mut Points<T>) {
    let same = size * T::from_f64(1e-3);
    for other in points.list_mut() {
        let way = other.position - point.position;
        if way.dot(way) <= same * same && other.normal.dot(point.normal) > T::from_f64(0.99) {
            if point.distance < other.distance {
                *other = point;
            }
            return;
        }
    }
    points.push(point);
}

/// The corners of a face, against the clock as seen from outside, and their number.
type Face<T> = ([Vec3<T>; 4], usize);

/// Where a prism touches something.
#[derive(Clone, Copy, PartialEq)]
enum Side {
    /// The terrain as a whole has this normal there.
    Surface,
    /// A wall that is only between two prisms.
    Wall,
    /// The upper edge of such a wall, with a normal that is wrong there.
    Edge,
    /// An edge between two triangles in one plane. The neighbour has the same point.
    Seam,
}

/// The way out through a face of a prism: for the point of the shape that is the farthest
/// behind it, or else for that which is the deepest in the prism.
fn push_out<T: Real>(
    shape: &Core<'_, T>,
    pose: &Frame<T>,
    face: &[Vec3<T>],
    touch: &Touch<T>,
    side: Side,
    tolerance: T,
) -> Option<Touch<T>> {
    let normal = top_normal(&[face[0], face[1], face[2]]);
    let out = pose.rotation * normal;
    let is_over = |point: Vec3<T>| {
        let own = pose.point_to_child(point);
        face.iter().enumerate().all(|(index, &corner)| {
            let border = (face[(index + 1) % face.len()] - corner).cross(normal);
            border.dot(own - corner) <= tolerance * border.norm()
        })
    };
    let behind = |point: Vec3<T>| out.dot(point - pose.point_to_parent(face[0]));
    let raise = |point: Vec3<T>| {
        let distance = behind(point);
        Touch { normal: out, surfaces: [point - out * distance, point], distance }
    };
    let deepest = shape.support(-out) - out * shape.radius;
    if behind(shape.support(out) + out * shape.radius) < T::ZERO {
        // It is all behind the face. Then the way out is up, from the prism that has its
        // centre.
        let is_mine = normal.z > T::ZERO && is_over(shape.center());
        return is_mine.then(|| raise(deepest));
    }
    // Beyond the wall, it is not in this prism.
    if is_over(deepest) && touch.normal.dot(deepest - touch.surfaces[0]) <= tolerance {
        return Some(raise(deepest));
    }
    // A long way would be a kick, for something that is only a little in the wall. And
    // what is on the other side of the centre would go through the whole shape.
    let is_near = behind(deepest) >= touch.distance * T::from_f64(7.0) - tolerance;
    let point = touch.surfaces[1];
    let is_ahead = out.dot(point - shape.center()) <= T::ZERO;
    (side != Side::Seam && is_near && is_ahead && is_over(point)).then(|| raise(point))
}

/// The radius of the sphere around a prism, from the centre of the other shape.
fn radius<T: Real>(top: &[Vec3<T>; 3], bottom: T) -> T {
    top.iter()
        .flat_map(|&corner| [corner, Vec3 { z: bottom, ..corner }])
        .map(Vec3::norm)
        .fold(T::ZERO, |most, length| if length > most { length } else { most })
}

/// The number of a row or column. These are small enough to be exact.
#[expect(clippy::cast_precision_loss)]
fn number<T: Real>(line: usize) -> T {
    T::from_f64(line as f64)
}

/// The triangle of a cell that is above the diagonal from its lowest row and column, as
/// seen from above, or the one below that.
#[derive(Clone, Copy, PartialEq)]
enum Half {
    Left,
    Right,
}

#[derive(Clone, Copy)]
struct Place {
    row: usize,
    column: usize,
    half: Half,
}

/// The surface of the terrain.
struct Grid<'a, T> {
    heights: &'a [T],
    rows: usize,
    columns: usize,
    /// The lowest corner and the size of a cell.
    start: [T; 2],
    step: [T; 2],
    /// Where z = 0 is.
    level: T,
    bottom: T,
}

impl<'a, T: Real> Grid<'a, T> {
    fn new(
        model: &'a Model<T>,
        field: &HeightField<T>,
        placed: &Placed<'_, T>,
        other: &Placed<'_, T>,
    ) -> Self {
        let center = placed.pose.point_to_child(other.pose.position);
        let [x, y] = field.half_lengths;
        let count = |lines: usize| number::<T>(lines - 1);
        Self {
            heights: &model.heights()[field.first..][..field.rows * field.columns],
            rows: field.rows,
            columns: field.columns,
            start: [-x - center.x, -y - center.y],
            step: [T::TWO * x / count(field.columns), T::TWO * y / count(field.rows)],
            level: -center.z,
            bottom: -field.depth - center.z,
        }
    }

    /// The cells between two coordinates along x (0) or y (1).
    fn cells(&self, low: T, high: T, axis: usize) -> std::ops::Range<usize> {
        let count = if axis == 0 { self.columns } else { self.rows } - 1;
        let cell = |value: T| ((value - self.start[axis]) / self.step[axis]).to_f64();
        let (low, high) = (cell(low).floor(), cell(high).ceil());
        // The type of the loop needs whole numbers. These are within the grid.
        #[expect(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let inside = |value: f64| value.clamp(0.0, number::<f64>(count)) as usize;
        // Exactly on a line, it touches the cells on both sides.
        inside(low).saturating_sub(usize::from(low == high))..inside(high.max(low + 1.0))
    }

    /// The corners of a triangle, against the clock as seen from above.
    fn triangle(&self, Place { row, column, half }: Place) -> [Vec3<T>; 3] {
        let along = |axis: usize, line: usize| self.start[axis] + self.step[axis] * number(line);
        let corner = |[row, column]: [usize; 2]| Vec3 {
            x: along(0, column),
            y: along(1, row),
            z: self.level + self.heights[row * self.columns + column],
        };
        let (low, high) = ([row, column], [row + 1, column + 1]);
        match half {
            Half::Left => [[row + 1, column], low, high],
            Half::Right => [low, [row, column + 1], high],
        }
        .map(corner)
    }

    /// The triangle at the other side of an edge, which goes from this corner of
    /// [`triangle`](Self::triangle) to the next. None at the border of the terrain.
    fn neighbour(&self, place: Place, edge: usize) -> Option<Place> {
        let Place { row, column, half } = place;
        let (row, column) = match (half, edge) {
            (Half::Left, 0) => (row, column.checked_sub(1)?),
            (Half::Left, 2) => (row + 1, column),
            (Half::Right, 0) => (row.checked_sub(1)?, column),
            (Half::Right, 1) => (row, column + 1),
            // The diagonal of the cell.
            _ => (row, column),
        };
        let half = if half == Half::Left { Half::Right } else { Half::Left };
        let is_inside = row + 1 < self.rows && column + 1 < self.columns;
        is_inside.then_some(Place { row, column, half })
    }

    /// The faces of a prism that are on the surface of the terrain, each with its number of
    /// corners: its top, its bottom, and walls at the border.
    fn faces(&self, place: Place, top: &[Vec3<T>; 3], bottom: T) -> [Option<Face<T>>; 5] {
        let [a, b, c] = *top;
        let low = |corner: Vec3<T>| Vec3 { z: bottom, ..corner };
        let wall = |edge: usize| {
            let (from, to) = (top[edge], top[(edge + 1) % 3]);
            let is_border = self.neighbour(place, edge).is_none();
            is_border.then(|| ([low(from), low(to), to, from], 4))
        };
        // It is not always at the real bottom, but then it is too far away to count.
        let bottom = ([low(a), low(c), low(b), low(a)], 3);
        [Some(([a, b, c, a], 3)), Some(bottom), wall(0), wall(1), wall(2)]
    }

    /// What of a prism it is that touches something.
    fn side(
        &self,
        touch: &Touch<T>,
        place: Place,
        top: &[Vec3<T>; 3],
        pose: &Frame<T>,
        tolerance: T,
    ) -> Side {
        let rounding = T::from_f64(ROUNDING);
        let normal = pose.rotation.transpose_mul(touch.normal);
        let point = pose.point_to_child(touch.surfaces[0]);
        let up = top_normal(top);
        if normal.dot(up) >= T::ONE - rounding {
            return Side::Surface;
        }
        let is_at_top = up.dot(point - top[0]) > -tolerance;
        let mut worst = Side::Surface;
        for edge in 0..3 {
            let start = top[edge];
            let along = top[(edge + 1) % 3] - start;
            let wall = Vec3::new(along.y, -along.x, T::ZERO);
            let is_at_wall = wall.dot(point - start) > -tolerance * wall.norm();
            let Some(neighbour) = self.neighbour(place, edge).filter(|_| is_at_wall) else {
                continue;
            };
            let leans = |out: Vec3<T>| normal.dot(out) > rounding * out.norm();
            let out = along.cross(up);
            if !leans(if is_at_top { out } else { wall }) {
                continue;
            }
            let next = top_normal(&self.triangle(neighbour));
            if is_at_top && next.dot(up) > T::ONE - rounding {
                return Side::Seam;
            }
            // At a ridge, every direction between the normals of both sides is right.
            let is_ridge = is_at_top && next.dot(out) > rounding * out.norm();
            if !is_ridge || leans(along.cross(next)) {
                worst = if is_at_top { Side::Edge } else { Side::Wall };
            }
        }
        worst
    }
}
