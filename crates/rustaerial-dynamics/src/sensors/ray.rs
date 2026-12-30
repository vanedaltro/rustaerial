//! What a ray hits first.
//!
//! The rules are those of `engine_ray.c` of MuJoCo 4.2.0, see THIRD-PARTY.md: a ray that
//! begins inside a shape hits it from inside, a plane can only be hit from above, and
//! below z = 0 a height field is a box of its own, whose upper side counts too. The
//! solutions differ. Convex shapes are where the parts of the ray overlap that are inside
//! each of their surfaces, and neighbouring triangles agree about the edge between them. So
//! no ray slips through, also not in 32 bit.

use rustaerial_math::{Frame, Real, Vec3};
use rustaerial_model::{BodyMotion, Form, HeightField, Model, Shape, Visibility};

/// A ray in the world.
#[derive(Clone, Copy, Debug)]
pub(super) struct Ray<T> {
    pub origin: Vec3<T>,
    /// Length one.
    pub direction: Vec3<T>,
}

/// A point on the surface of a shape.
#[derive(Clone, Copy, Debug)]
pub(super) struct Hit<T> {
    pub distance: T,
    /// Points out of the shape. In the axes of the shape at first, and then in those of
    /// the world. Length one.
    pub normal: Vec3<T>,
    /// The body of the shape.
    pub body: usize,
}

/// The first shape that a ray hits, if it ignores those of one body.
pub(super) fn cast<T: Real>(
    model: &Model<T>,
    bodies: &[BodyMotion<T>],
    ray: &Ray<T>,
    ignored: usize,
) -> Option<Hit<T>> {
    let mut nearest: Option<Hit<T>> = None;
    for shape in model.shapes() {
        if shape.body == ignored || shape.visibility == Visibility::Hidden {
            continue;
        }
        let pose = bodies[shape.body].pose * shape.frame;
        if let Some(hit) = hit(model, shape, &pose, ray)
            && nearest.is_none_or(|nearest| hit.distance < nearest.distance)
        {
            nearest = Some(hit);
        }
    }
    nearest
}

/// Where a ray hits a shape with this pose.
pub(super) fn hit<T: Real>(
    model: &Model<T>,
    shape: &Shape<T>,
    pose: &Frame<T>,
    ray: &Ray<T>,
) -> Option<Hit<T>> {
    let direction = pose.rotation.transpose_mul(ray.direction);
    let origin = pose.point_to_child(ray.origin);
    let mut found = Found { shift: T::ZERO, nearest: None };
    if shape.form == Form::Plane {
        plane(shape, origin, direction, &mut found);
    } else {
        // All lengths count from the point of the ray that is the nearest to the middle of
        // the shape. Far away, 32 bits would not be enough to solve the equations.
        found.shift = -origin.dot(direction);
        let start = origin + direction * found.shift;
        let radius = shape.radius * (T::ONE + T::EPSILON * T::from_f64(16.0));
        if start.dot(start) > radius * radius || found.shift + radius < T::ZERO {
            return None;
        }
        let line = Line { start, direction };
        match shape.form {
            Form::Plane => {}
            Form::Sphere => line.sphere(Vec3::ZERO, shape.size.x).offer(&mut found),
            Form::Ellipsoid => line.ellipsoid(shape.size).offer(&mut found),
            Form::Cylinder => {
                let ends = line.between(2, shape.size.y);
                line.tube(shape.size.x).and(ends).offer(&mut found);
            }
            Form::Box => line.cuboid(shape.size).offer(&mut found),
            Form::Capsule => capsule(&line, shape.size, &mut found),
            Form::Mesh => mesh(model, shape, &line, &mut found),
            Form::HeightField => height_field(model, shape, &line, &mut found),
        }
    }
    let (distance, normal) = found.nearest?;
    Some(Hit { distance, normal: pose.rotation * normal, body: shape.body })
}

/// Whether a point of the world is inside a shape with this pose, and not on its surface.
pub(super) fn is_inside<T: Real>(
    model: &Model<T>,
    shape: &Shape<T>,
    pose: &Frame<T>,
    point: Vec3<T>,
) -> bool {
    let p = pose.point_to_child(point);
    let Vec3 { x, y, z } = shape.size;
    let sideways = p.x * p.x + p.y * p.y;
    match shape.form {
        Form::Plane => p.z < T::ZERO,
        Form::Sphere => p.dot(p) < x * x,
        Form::Capsule => {
            let beyond = (p.z.abs() - y).select_less(T::ZERO, T::ZERO, p.z.abs() - y);
            sideways + beyond * beyond < x * x
        }
        Form::Ellipsoid => {
            let p = Vec3::new(p.x / x, p.y / y, p.z / z);
            p.dot(p) < T::ONE
        }
        Form::Cylinder => p.z.abs() < y && sideways < x * x,
        Form::Box => p.x.abs() < x && p.y.abs() < y && p.z.abs() < z,
        Form::Mesh => {
            let part = &model.meshes()[shape.part];
            let vertices = &model.mesh_vertices()[part.vertices.clone()];
            model.mesh_faces()[part.faces.clone()].iter().all(|face| {
                let corner = model.mesh_corners()[face.corners.start] as usize;
                face.normal.dot(p - vertices[corner]) <= T::ZERO
            })
        }
        // The builder allows no such zone.
        Form::HeightField => false,
    }
}

/// The nearest crossing so far.
struct Found<T> {
    /// The length of the ray up to where the other lengths begin.
    shift: T,
    /// The length from the origin of the ray, and the normal.
    nearest: Option<(T, Vec3<T>)>,
}

impl<T: Real> Found<T> {
    fn offer(&mut self, length: T, normal: Vec3<T>) {
        let length = length + self.shift;
        if length >= T::ZERO && self.nearest.is_none_or(|(nearest, _)| length < nearest) {
            self.nearest = Some((length, normal));
        }
    }
}

/// A line in the axes of a shape.
struct Line<T> {
    start: Vec3<T>,
    direction: Vec3<T>,
}

/// The part of a line that is inside a surface: where it enters and leaves, with the
/// normals there.
#[derive(Clone, Copy)]
struct Inside<T>(Option<[(T, Vec3<T>); 2]>);

impl<T: Real> Inside<T> {
    /// The part that is inside both.
    fn and(self, other: Self) -> Self {
        let (Some([enter, leave]), Some([other_enter, other_leave])) = (self.0, other.0) else {
            return Self(None);
        };
        let enter = if other_enter.0 > enter.0 { other_enter } else { enter };
        let leave = if other_leave.0 < leave.0 { other_leave } else { leave };
        Self((enter.0 <= leave.0).then_some([enter, leave]))
    }

    fn offer(self, found: &mut Found<T>) {
        for (length, normal) in self.0.into_iter().flatten() {
            found.offer(length, normal);
        }
    }
}

impl<T: Real> Line<T> {
    fn at(&self, length: T) -> Vec3<T> {
        self.start + self.direction * length
    }

    /// The part inside a surface where `a x^2 + 2 b x + c` is below zero.
    fn curved(&self, [a, b, c]: [T; 3], normal: impl Fn(Vec3<T>) -> Vec3<T>) -> Inside<T> {
        let square = b * b - a * c;
        if a < T::from_f64(1e-15) || square < T::ZERO {
            return Inside(None);
        }
        let root = square.sqrt();
        Inside(Some([(-b - root) / a, (-b + root) / a].map(|x| {
            let normal = normal(self.at(x));
            (x, normal * (T::ONE / normal.norm()))
        })))
    }

    fn sphere(&self, center: Vec3<T>, radius: T) -> Inside<T> {
        let (from, d) = (self.start - center, self.direction);
        let equation = [d.dot(d), from.dot(d), from.dot(from) - radius * radius];
        self.curved(equation, |point| point - center)
    }

    fn ellipsoid(&self, size: Vec3<T>) -> Inside<T> {
        let one = T::ONE;
        let scale = Vec3::new(one / size.x, one / size.y, one / size.z);
        let from = self.start.component_mul(scale);
        let d = self.direction.component_mul(scale);
        self.curved([d.dot(d), from.dot(d), from.dot(from) - one], |point| {
            point.component_mul(scale).component_mul(scale)
        })
    }

    /// A tube about z without end.
    fn tube(&self, radius: T) -> Inside<T> {
        let flat = |v: Vec3<T>| Vec3::new(v.x, v.y, T::ZERO);
        let (from, d) = (flat(self.start), flat(self.direction));
        let equation = [d.dot(d), from.dot(d), from.dot(from) - radius * radius];
        if equation[0] < T::from_f64(1e-15) && equation[2] <= T::ZERO {
            return Self::everywhere();
        }
        self.curved(equation, flat)
    }

    /// Between two planes at right angles to an axis, this far from the middle.
    fn between(&self, axis: usize, size: T) -> Inside<T> {
        let (from, d) = (self.start.to_array()[axis], self.direction.to_array()[axis]);
        if d == T::ZERO {
            return if from.abs() <= size { Self::everywhere() } else { Inside(None) };
        }
        let ends = [-size, size].map(|side| {
            let mut normal = [T::ZERO; 3];
            normal[axis] = if side < T::ZERO { -T::ONE } else { T::ONE };
            ((side - from) / d, Vec3::from_array(normal))
        });
        Inside(Some(if d > T::ZERO { ends } else { [ends[1], ends[0]] }))
    }

    fn cuboid(&self, size: Vec3<T>) -> Inside<T> {
        self.between(0, size.x).and(self.between(1, size.y)).and(self.between(2, size.z))
    }

    fn everywhere() -> Inside<T> {
        let far = T::from_f64(f64::INFINITY);
        Inside(Some([(-far, Vec3::ZERO), (far, Vec3::ZERO)]))
    }

    /// Where the line crosses a triangle, from any side.
    fn triangle(&self, corners: [Vec3<T>; 3], found: &mut Found<T>) {
        let [a, b, c] = corners.map(|corner| corner - self.start);
        // On which side of each edge the line passes. For the neighbour at an edge the
        // same number has just the other sign, so one of both triangles is always hit.
        let sides = [b.cross(c), c.cross(a), a.cross(b)].map(|side| side.dot(self.direction));
        let all = |is: fn(&T) -> bool| sides.iter().all(is);
        if !all(|side| *side >= T::ZERO) && !all(|side| *side <= T::ZERO) {
            return;
        }
        let sum = sides[0] + sides[1] + sides[2];
        if sum == T::ZERO {
            return;
        }
        // The same mean of the corners that gives the point gives its place on the line.
        let [u, v, w] = sides.map(|side| side / sum);
        let point = a * u + b * v + c * w;
        let normal = (b - a).cross(c - a);
        let normal = normal * (T::ONE / normal.norm());
        let along = point.dot(self.direction) / self.direction.dot(self.direction);
        found.offer(along, normal);
    }
}

fn plane<T: Real>(shape: &Shape<T>, origin: Vec3<T>, direction: Vec3<T>, found: &mut Found<T>) {
    if direction.z > T::from_f64(-1e-15) {
        return;
    }
    let length = -origin.z / direction.z;
    let point = origin + direction * length;
    let is_seen = match shape.visibility {
        Visibility::Within([x, y]) => {
            (x <= T::ZERO || point.x.abs() <= x) && (y <= T::ZERO || point.y.abs() <= y)
        }
        Visibility::Full | Visibility::Hidden => true,
    };
    if is_seen {
        found.offer(length, Vec3::new(T::ZERO, T::ZERO, T::ONE));
    }
}

fn capsule<T: Real>(line: &Line<T>, size: Vec3<T>, found: &mut Found<T>) {
    let (radius, half_length) = (size.x, size.y);
    for (length, normal) in line.tube(radius).0.into_iter().flatten() {
        if line.at(length).z.abs() <= half_length {
            found.offer(length, normal);
        }
    }
    for side in [-T::ONE, T::ONE] {
        let center = Vec3::new(T::ZERO, T::ZERO, side * half_length);
        for (length, normal) in line.sphere(center, radius).0.into_iter().flatten() {
            if line.at(length).z * side >= half_length {
                found.offer(length, normal);
            }
        }
    }
}

fn mesh<T: Real>(model: &Model<T>, shape: &Shape<T>, line: &Line<T>, found: &mut Found<T>) {
    let part = &model.meshes()[shape.part];
    let vertices = &model.mesh_vertices()[part.vertices.clone()];
    for triangle in &model.mesh_triangles()[part.triangles.clone()] {
        line.triangle(triangle.map(|corner| vertices[corner as usize]), found);
    }
}

fn height_field<T: Real>(model: &Model<T>, shape: &Shape<T>, line: &Line<T>, found: &mut Found<T>) {
    let field = &model.height_fields()[shape.part];
    let [x, y] = field.half_lengths;
    let half_depth = field.depth * T::HALF;
    let up = Vec3::new(T::ZERO, T::ZERO, half_depth);
    let below = Line { start: line.start + up, direction: line.direction };
    below.cuboid(Vec3::new(x, y, half_depth)).offer(found);

    let grid = Grid { field, heights: &model.heights()[field.first..] };
    grid.walls(line, found);
    // Rounding must not lose a cell at the edge.
    let highest = shape.box_center.z + shape.box_half_lengths.z;
    let size = x + y + highest + line.start.norm();
    let slack = size * T::EPSILON * T::from_f64(1000.0);
    let half_height = highest * T::HALF + slack;
    let middle = Vec3::new(T::ZERO, T::ZERO, highest * T::HALF);
    let above = Line { start: line.start - middle, direction: line.direction };
    let part = above.cuboid(Vec3::new(x + slack, y + slack, half_height)).0;
    if let Some([(enter, _), (leave, _)]) = part {
        // What is behind the origin does not count.
        let enter = enter.select_less(-found.shift, -found.shift, enter);
        grid.surface(line, [enter, leave], slack, found);
    }
}

/// The heights of a height field.
struct Grid<'a, T> {
    field: &'a HeightField<T>,
    heights: &'a [T],
}

/// The cell along one side in which `place` is, counted from the edge in cells.
#[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "it is clamped")]
fn cell<T: Real>(place: T, cells: usize) -> usize {
    // Too large, negative and unknown numbers become the largest or smallest integer.
    (place.to_f64() as usize).min(cells - 1)
}

#[allow(clippy::cast_precision_loss, reason = "heights are far fewer than 2^53")]
fn count<T: Real>(number: usize) -> T {
    T::from_f64(number as f64)
}

impl<T: Real> Grid<'_, T> {
    fn height(&self, row: usize, column: usize) -> T {
        self.heights[row * self.field.columns + column]
    }

    /// The length of a cell along x and y.
    fn spacing(&self) -> [T; 2] {
        let [x, y] = self.field.half_lengths;
        let length = |half: T, points: usize| T::TWO * half / count(points - 1);
        [length(x, self.field.columns), length(y, self.field.rows)]
    }

    /// The four sides between z = 0 and the edge of the terrain.
    fn walls(&self, line: &Line<T>, found: &mut Found<T>) {
        let (rows, columns) = (self.field.rows, self.field.columns);
        let (sizes, spacing) = (self.field.half_lengths, self.spacing());
        for axis in 0..2 {
            let other = 1 - axis;
            let Some(ends) = line.between(axis, sizes[axis]).0 else { continue };
            for (length, normal) in ends {
                let point = line.at(length).to_array();
                let is_there = point[other].abs() <= sizes[other] && point[2] >= T::ZERO;
                // Also false for a line along this side, which has no such point.
                if !is_there || normal == Vec3::ZERO {
                    continue;
                }
                let place = (point[other] + sizes[other]) / spacing[other];
                let is_far = normal.to_array()[axis] > T::ZERO;
                let first = cell(place, [columns, rows][other] - 1);
                let height = |at: usize| match (axis, is_far) {
                    (0, false) => self.height(at, 0),
                    (0, true) => self.height(at, columns - 1),
                    (_, false) => self.height(0, at),
                    (_, true) => self.height(rows - 1, at),
                };
                let part = place - count(first);
                if point[2] < height(first) * (T::ONE - part) + height(first + 1) * part {
                    found.offer(length, normal);
                }
            }
        }
    }

    /// The triangles that the line can cross between two of its points.
    fn surface(&self, line: &Line<T>, [enter, leave]: [T; 2], slack: T, found: &mut Found<T>) {
        let (rows, columns) = (self.field.rows - 1, self.field.columns - 1);
        let ([x, y], [dx, dy]) = (self.field.half_lengths, self.spacing());
        let (start, d) = (line.start, line.direction);
        // The cells between two places along one side.
        let cells = |a: T, b: T, half: T, spacing: T, most: usize| {
            let (least, greatest) = if a < b { (a, b) } else { (b, a) };
            let at = |place: T| cell((place + half) / spacing, most);
            at(least - slack)..=at(greatest + slack)
        };
        for row in cells(start.y + d.y * enter, start.y + d.y * leave, y, dy, rows) {
            // The part of the line above this row.
            let (mut from, mut to) = (enter, leave);
            if d.y != T::ZERO {
                let low = (dy * count(row) - y - slack - start.y) / d.y;
                let high = (dy * count(row + 1) - y + slack - start.y) / d.y;
                let (first, last) = if low < high { (low, high) } else { (high, low) };
                from = from.select_less(first, first, from);
                to = last.select_less(to, last, to);
            }
            let is_behind = found.nearest.is_some_and(|(nearest, _)| from + found.shift > nearest);
            if from > to || is_behind {
                continue;
            }
            let heights = [start.z + d.z * from, start.z + d.z * to];
            for column in cells(start.x + d.x * from, start.x + d.x * to, x, dx, columns) {
                let corner = |i: usize, j: usize| {
                    let height = self.height(row + i, column + j);
                    Vec3::new(dx * count(column + j) - x, dy * count(row + i) - y, height)
                };
                let [a, b, c, e] = [corner(0, 0), corner(0, 1), corner(1, 0), corner(1, 1)];
                let all = [a.z, b.z, c.z, e.z];
                let is_above = heights.iter().all(|z| all.iter().all(|top| *z > *top + slack));
                let is_below = heights.iter().all(|z| all.iter().all(|top| *z < *top - slack));
                if !is_above && !is_below {
                    line.triangle([a, b, e], found);
                    line.triangle([a, e, c], found);
                }
            }
        }
    }
}
