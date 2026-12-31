//! The 3D view as lines, drawn by the processor. Terminals show the dots as characters.
//!
//! What is behind a surface is not drawn: first all surfaces go into a buffer of distances,
//! then each dot of a line is compared with it. Of surfaces only the sharp edges and the outline
//! are drawn, so a detailed mesh stays as clear as a box.

use std::f64::consts::TAU;
use std::sync::Arc;

use rustaerial_math::{Frame, Mat3, Vec3};
use rustaerial_model::Rotor;
use rustaerial_model::scene::{Scene, ShapeKind};
use rustaerial_render::{Camera, GROUPS, Overlay};

use super::solid::{NOTHING, Solid};
use crate::Document;

/// What a dot belongs to. Where several meet, the last of them wins.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Tone {
    /// Nothing is there.
    #[default]
    Empty,
    /// The grid on a plane.
    Floor,
    /// The edge of a shape.
    Shape,
    /// The same of a body that stands out.
    Chosen,
    /// The circle of a rotor.
    Rotor,
    /// The way that a vehicle took.
    Trail,
    /// An axis: x, y or z.
    Axis(u8),
    /// An arrow or a point, such as a force.
    Mark,
}

/// What to draw.
#[derive(Clone, Copy, Debug)]
pub struct Subject<'s> {
    /// Where all bodies are.
    pub bodies: &'s [Frame<f64>],
    /// The rotors of the model.
    pub rotors: &'s [Rotor<f64>],
    /// What is on top.
    pub overlay: &'s Overlay,
    /// Where it is seen from.
    pub camera: &'s Camera,
    /// What the camera looks at, around which floors have their grid.
    pub target: Vec3<f64>,
}

/// More dots than any terminal has.
const MOST_DOTS: u32 = 4_000_000;
/// By this share a line may be behind a surface and is still on it.
const TOLERANCE: f64 = 2e-3;
/// Added to all places, in dots. Many things are exactly in the middle of the picture, and
/// without it the last digit would decide on which side of it their dots are.
const NUDGE: f64 = 1e-4;
/// From the middle of the grid on a floor to its end.
const GRID_LINES: i32 = 8;
/// How many pieces the circle of a rotor has.
const CIRCLE: u32 = 24;

/// A shape of the scene.
#[derive(Clone, Debug)]
struct Form {
    body: usize,
    pose: Frame<f64>,
    kind: Kind,
    /// Light goes through, so it hides nothing.
    is_clear: bool,
}

#[derive(Clone, Copy, Debug)]
enum Kind {
    /// The number of its solid.
    Solid(usize),
    /// Half of its lengths, or 0 without end.
    Plane([f64; 2]),
}

/// Draws the shapes of a scene. It keeps its memory from picture to picture.
#[derive(Clone, Debug, Default)]
pub struct Sketch {
    forms: Vec<Form>,
    solids: Vec<Solid>,
    canvas: Canvas,
    /// The vertices of a solid as the camera sees them.
    seen: Vec<Vec3<f64>>,
    /// Which triangles of a solid look at the camera.
    fronts: Vec<bool>,
    bodies: Vec<Frame<f64>>,
    overlay: Overlay,
}

impl Sketch {
    /// Finds the edges of all shapes that the renderer shows.
    #[must_use]
    pub fn new(scene: &Scene) -> Self {
        let mut sketch = Self::default();
        // Shapes share meshes and terrain.
        let mut meshes = vec![None; scene.meshes.len()];
        let mut fields = vec![None; scene.height_fields.len()];
        for shape in &scene.shapes {
            // The renderer shows the first three groups, as MuJoCo does.
            let group = usize::try_from(shape.group).unwrap_or(0).min(GROUPS - 1);
            if group >= 3 || shape.color[3] <= 0.0 {
                continue;
            }
            let solids = &mut sketch.solids;
            let mut add = |solid: Solid| {
                solids.push(solid);
                solids.len() - 1
            };
            let solid = match shape.kind {
                ShapeKind::Plane { .. } => None,
                ShapeKind::Sphere { radius } => Some(add(Solid::ball(Vec3::splat(radius)))),
                ShapeKind::Ellipsoid { semi_axes } => Some(add(Solid::ball(semi_axes))),
                ShapeKind::Capsule { radius, half_length } => {
                    Some(add(Solid::capsule(radius, half_length)))
                }
                ShapeKind::Cylinder { radius, half_length } => {
                    Some(add(Solid::cylinder(radius, half_length)))
                }
                ShapeKind::Box { half_lengths } => Some(add(Solid::cube(half_lengths))),
                ShapeKind::Mesh { mesh } => {
                    let Some(shown) = scene.meshes.get(mesh) else { continue };
                    Some(*meshes[mesh].get_or_insert_with(|| add(Solid::mesh(shown))))
                }
                ShapeKind::HeightField { field } => {
                    let Some(shown) = scene.height_fields.get(field) else { continue };
                    Some(*fields[field].get_or_insert_with(|| add(Solid::terrain(&shown.grid))))
                }
            };
            let kind = match (shape.kind, solid) {
                (ShapeKind::Plane { shown }, _) => Kind::Plane(shown),
                (_, Some(solid)) => Kind::Solid(solid),
                _ => continue,
            };
            sketch.forms.push(Form {
                body: shape.body,
                pose: Frame::new(shape.attitude, shape.position),
                kind,
                is_clear: shape.color[3] < 1.0,
            });
        }
        sketch
    }

    /// Draws what a document shows now, as the renderer would. The sketch must be of its scene.
    pub fn show(&mut self, document: &mut Document, size: [u32; 2]) {
        let model = Arc::clone(document.timeline().shown().model());
        let mut bodies = std::mem::take(&mut self.bodies);
        bodies.clear();
        bodies.extend((0..model.bodies().len()).map_while(|body| document.pose(body)));
        let mut overlay = std::mem::take(&mut self.overlay);
        if document.fill_overlay(&mut overlay).is_err() {
            // After a failure, forces have no numbers. The shapes are still worth seeing.
            overlay.clear();
        }
        let orbit = *document.orbit();
        let followed = orbit.follows.and_then(|body| bodies.get(body)).map(|pose| pose.position);
        let camera = orbit.camera(followed);
        let target = orbit.target + followed.unwrap_or(Vec3::ZERO);
        let (rotors, subject) = (model.rotors(), &overlay);
        let subject =
            Subject { bodies: &bodies, rotors, overlay: subject, camera: &camera, target };
        self.draw(&subject, size);
        (self.bodies, self.overlay) = (bodies, overlay);
    }

    /// Draws a picture with so many dots from left to right and from top to bottom. A size that
    /// no terminal has gives an empty one.
    pub fn draw(&mut self, subject: &Subject, size: [u32; 2]) {
        self.canvas.clear(size, subject.camera);
        if self.canvas.tones.is_empty() {
            return;
        }
        for hides in [true, false] {
            for number in 0..self.forms.len() {
                self.form(number, subject, hides);
            }
        }
        for rotor in subject.rotors {
            let Some(body) = subject.bodies.get(rotor.body) else { continue };
            let (center, axis) = (body.point_to_parent(rotor.position), body.rotation * rotor.axis);
            // Any direction beside the axis will do.
            let other = if axis.z.abs() < 0.9 { Vec3::new(0.0, 0.0, 1.0) } else { X };
            let side = axis.cross(other);
            let side = side * (0.5 * rotor.diameter / side.norm());
            let forward = axis.cross(side);
            let at = |piece: u32| {
                let (sin, cos) = (TAU * f64::from(piece) / f64::from(CIRCLE)).sin_cos();
                center + side * cos + forward * sin
            };
            for piece in 0..CIRCLE {
                self.canvas.line(at(piece), at(piece + 1), Tone::Rotor, false);
            }
        }
        self.draw_overlay(subject.overlay);
    }

    /// The columns and rows of the last picture.
    #[must_use]
    pub fn size(&self) -> [u32; 2] {
        self.canvas.size
    }

    /// What is at a dot, from the top left. Nothing is outside of the picture.
    #[must_use]
    pub fn tone(&self, column: u32, row: u32) -> Tone {
        let [width, height] = self.canvas.size;
        if column >= width || row >= height {
            return Tone::Empty;
        }
        self.canvas.tones[(row * width + column) as usize]
    }

    /// Puts the surface of a shape into the buffer of distances, or draws its lines.
    fn form(&mut self, number: usize, subject: &Subject, hides: bool) {
        let Some(form) = self.forms.get(number) else { return };
        let Some(body) = subject.bodies.get(form.body) else { return };
        if hides && form.is_clear {
            return;
        }
        let pose = *body * form.pose;
        let canvas = &mut self.canvas;
        let eye = pose.point_to_child(canvas.eye);
        let solid = match form.kind {
            Kind::Plane(shown) => {
                // From below nothing is seen, as in the renderer.
                if eye.z > 0.0 {
                    canvas.plane(&pose, shown, pose.point_to_child(subject.target), eye, hides);
                }
                return;
            }
            Kind::Solid(solid) => &self.solids[solid],
        };
        let is_chosen = subject.overlay.highlights.iter().any(|it| it.body == form.body);
        let tone = if is_chosen { Tone::Chosen } else { Tone::Shape };
        let center = canvas.to_camera(pose.position);
        let farthest = center.z + solid.radius;
        if farthest.is_nan() || farthest < canvas.near {
            return;
        }
        if center.z > canvas.near && solid.radius * canvas.scale < center.z {
            // It has the size of a dot.
            if !hides {
                canvas.dot(center, tone, false);
            }
            return;
        }
        self.seen.clear();
        self.seen.extend(
            solid.vertices.iter().map(|vertex| canvas.to_camera(pose.point_to_parent(*vertex))),
        );
        self.fronts.clear();
        self.fronts.extend(solid.triangles.iter().zip(&solid.normals).map(|(corners, normal)| {
            (eye - solid.vertices[corners[0] as usize]).dot(*normal) > 0.0
        }));
        if hides {
            for (corners, _) in solid.triangles.iter().zip(&self.fronts).filter(|(_, it)| **it) {
                canvas.surface(corners.map(|corner| self.seen[corner as usize]));
            }
            return;
        }
        for edge in &solid.edges {
            let [first, second] = edge.sides;
            let is_front = self.fronts[first as usize];
            let is_drawn = if second == NOTHING {
                is_front
            } else {
                let other = self.fronts[second as usize];
                is_front != other || (is_front && edge.is_sharp)
            };
            if is_drawn {
                let [from, to] = edge.ends.map(|end| self.seen[end as usize]);
                canvas.seen_line(from, to, tone, false);
            }
        }
    }

    fn draw_overlay(&mut self, overlay: &Overlay) {
        let canvas = &mut self.canvas;
        for trail in &overlay.trails {
            for ends in trail.points.windows(2) {
                canvas.line(ends[0], ends[1], Tone::Trail, false);
            }
        }
        for axes in &overlay.axes {
            for (number, axis) in [X, Y, Z].into_iter().enumerate() {
                let from = axes.pose.position;
                let to = axes.pose.point_to_parent(axis * axes.length);
                let number = u8::try_from(number).unwrap_or_default();
                canvas.line(from, to, Tone::Axis(number), axes.is_on_top);
            }
        }
        for line in &overlay.lines {
            canvas.line(line.from, line.to, Tone::Mark, false);
        }
        for arrow in &overlay.arrows {
            canvas.arrow(arrow.from, arrow.to);
        }
        for point in &overlay.points {
            let center = canvas.to_camera(point.position);
            canvas.dot(center, Tone::Mark, point.is_on_top);
        }
    }
}

const X: Vec3<f64> = Vec3::new(1.0, 0.0, 0.0);
const Y: Vec3<f64> = Vec3::new(0.0, 1.0, 0.0);
const Z: Vec3<f64> = Vec3::new(0.0, 0.0, 1.0);

/// The dots, and how the camera sees. In the axes of the camera here, x is to the right, y up,
/// and z the distance.
#[derive(Clone, Debug)]
struct Canvas {
    size: [u32; 2],
    tones: Vec<Tone>,
    /// One divided by the distance of the nearest surface, 0 where none is. It changes evenly
    /// over a flat surface in a picture, which the distance itself does not.
    nearness: Vec<f64>,
    eye: Vec3<f64>,
    /// Turns the axes of the camera into those of the world.
    axes: Mat3<f64>,
    near: f64,
    /// How many dots a thing of one metre has in a distance of one metre.
    scale: f64,
    stretch: f64,
}

impl Default for Canvas {
    fn default() -> Self {
        Self {
            size: [0; 2],
            tones: Vec::new(),
            nearness: Vec::new(),
            eye: Vec3::ZERO,
            axes: Mat3::IDENTITY,
            near: Camera::NEAR,
            scale: 1.0,
            stretch: 1.0,
        }
    }
}

impl Canvas {
    fn clear(&mut self, size: [u32; 2], camera: &Camera) {
        let count = size[0].checked_mul(size[1]).filter(|count| *count <= MOST_DOTS).unwrap_or(0);
        self.size = if count == 0 { [0; 2] } else { size };
        self.tones.clear();
        self.tones.resize(count as usize, Tone::Empty);
        self.nearness.clear();
        self.nearness.resize(count as usize, 0.0);
        self.eye = camera.position;
        self.axes = camera.attitude.normalized().to_matrix();
        self.near = camera.near;
        self.scale = camera.pixels_per_radian(size[1]);
        self.stretch = camera.stretch;
    }

    fn to_camera(&self, point: Vec3<f64>) -> Vec3<f64> {
        let seen = self.axes.transpose_mul(point - self.eye);
        Vec3::new(seen.x, seen.y, -seen.z)
    }

    /// The place of a point that is in front of the camera, and one divided by its distance.
    fn place(&self, seen: Vec3<f64>) -> [f64; 3] {
        let nearness = 1.0 / seen.z;
        let scale = self.scale * nearness;
        let [width, height] = self.size.map(f64::from);
        let x = width / 2.0 + seen.x * scale * self.stretch + NUDGE;
        [x, height / 2.0 - seen.y * scale + NUDGE, nearness]
    }

    /// A triangle, in the axes of the camera, that hides what is behind it.
    fn surface(&mut self, corners: [Vec3<f64>; 3]) {
        let is_near = corners.map(|corner| corner.z < self.near);
        if is_near == [false; 3] {
            self.fill(corners.map(|corner| self.place(corner)));
        } else if is_near != [true; 3] {
            // Cut off what is behind the camera. Three or four corners are left.
            let mut kept = [Vec3::ZERO; 4];
            let mut count = 0;
            for (corner, next) in [(0, 1), (1, 2), (2, 0)] {
                let (from, to) = (corners[corner], corners[next]);
                if !is_near[corner] {
                    kept[count] = from;
                    count += 1;
                }
                if is_near[corner] != is_near[next] {
                    kept[count] = self.cut(from, to);
                    count += 1;
                }
            }
            let kept = kept.map(|corner| Vec3 { z: corner.z.max(self.near), ..corner });
            for last in 2..count {
                let corners = [kept[0], kept[last - 1], kept[last]];
                self.fill(corners.map(|corner| self.place(corner)));
            }
        }
    }

    /// Where the way between two points is as near as anything can be seen.
    fn cut(&self, from: Vec3<f64>, to: Vec3<f64>) -> Vec3<f64> {
        from + (to - from) * ((self.near - from.z) / (to.z - from.z))
    }

    fn fill(&mut self, [a, b, c]: [[f64; 3]; 3]) {
        let area = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
        if !(area.abs() > 1e-12 && area.is_finite()) {
            return;
        }
        // Nearness is a plane over the picture.
        let (first, second) = (b[2] - a[2], c[2] - a[2]);
        let right = (first * (c[1] - a[1]) - second * (b[1] - a[1])) / area;
        let down = (second * (b[0] - a[0]) - first * (c[0] - a[0])) / area;
        let corners = [a, b, c];
        let [width, height] = self.size;
        let ends = |axis: usize, most: u32| {
            let numbers = corners.map(|corner| corner[axis]);
            let low = numbers.into_iter().fold(f64::INFINITY, f64::min);
            let high = numbers.into_iter().fold(f64::NEG_INFINITY, f64::max);
            [first_dot(low, most), first_dot(high, most)]
        };
        let [top, bottom] = ends(1, height);
        for row in top..bottom {
            let y = f64::from(row) + 0.5;
            // Where the row enters and leaves the triangle.
            let (mut low, mut high) = (f64::INFINITY, f64::NEG_INFINITY);
            for (from, to) in [(a, b), (b, c), (c, a)] {
                if (from[1] <= y) != (to[1] <= y) {
                    let x = from[0] + (to[0] - from[0]) * ((y - from[1]) / (to[1] - from[1]));
                    (low, high) = (low.min(x), high.max(x));
                }
            }
            let start = (row * width) as usize;
            for column in first_dot(low, width)..first_dot(high, width) {
                let x = f64::from(column) + 0.5;
                let nearness = a[2] + right * (x - a[0]) + down * (y - a[1]);
                let own = &mut self.nearness[start + column as usize];
                *own = own.max(nearness);
            }
        }
    }

    /// A line in the world.
    fn line(&mut self, from: Vec3<f64>, to: Vec3<f64>, tone: Tone, is_on_top: bool) {
        self.seen_line(self.to_camera(from), self.to_camera(to), tone, is_on_top);
    }

    /// The same in the axes of the camera.
    fn seen_line(&mut self, from: Vec3<f64>, to: Vec3<f64>, tone: Tone, is_on_top: bool) {
        let (from, to) = match (from.z >= self.near, to.z >= self.near) {
            (true, true) => (from, to),
            (true, false) => (from, self.cut(from, to)),
            (false, true) => (self.cut(from, to), to),
            (false, false) => return,
        };
        let (from, to) = (self.place(from), self.place(to));
        let way = [to[0] - from[0], to[1] - from[1], to[2] - from[2]];
        if !way.iter().all(|way| way.is_finite()) {
            return;
        }
        // Along this axis there is one dot in each column or row. If both are as long, it is
        // always the first, whatever the last digits say.
        let along = usize::from(way[1].abs() > way[0].abs() * (1.0 + 1e-6));
        let (low, high) = (from[along].min(to[along]), from[along].max(to[along]));
        let size = f64::from(self.size[along]);
        if high < 0.0 || low >= size {
            return;
        }
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "it is inside")]
        let [first, last] = [low, high].map(|end| end.clamp(0.0, size - 1.0) as u32);
        for dot in first..=last {
            // The line is asked where the middle of the dot is, and never exactly where it
            // comes into the picture: there the last digit would decide whether it is in.
            let middle = f64::from(dot) + 0.5;
            let share = if way[along] == 0.0 {
                0.0
            } else {
                ((middle - from[along]) / way[along]).clamp(0.0, 1.0)
            };
            let [mut x, mut y, nearness] = [0, 1, 2].map(|axis| from[axis] + way[axis] * share);
            *(if along == 0 { &mut x } else { &mut y }) = middle;
            self.mark([x, y], nearness, tone, is_on_top);
        }
    }

    /// A point in the axes of the camera.
    fn dot(&mut self, seen: Vec3<f64>, tone: Tone, is_on_top: bool) {
        if seen.z >= self.near {
            let [x, y, nearness] = self.place(seen);
            self.mark([x, y], nearness, tone, is_on_top);
        }
    }

    fn mark(&mut self, [x, y]: [f64; 2], nearness: f64, tone: Tone, is_on_top: bool) {
        let [width, height] = self.size;
        let is_in = (0.0..f64::from(width)).contains(&x) && (0.0..f64::from(height)).contains(&y);
        if !is_in {
            return;
        }
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "see above")]
        let (column, row) = (x as u32, y as u32);
        let own = (row * width + column) as usize;
        if self.tones[own] >= tone {
            return;
        }
        if !is_on_top {
            // The farthest surface around counts. The dot is not exactly where the line is, and
            // next to it there may be nothing in front of the line.
            let rows = row.saturating_sub(1)..=(row + 1).min(height - 1);
            let columns = column.saturating_sub(1)..=(column + 1).min(width - 1);
            let around = rows.flat_map(|row| columns.clone().map(move |it| row * width + it));
            let farthest =
                around.map(|dot| self.nearness[dot as usize]).fold(f64::INFINITY, f64::min);
            if nearness * (1.0 + TOLERANCE) < farthest {
                return;
            }
        }
        self.tones[own] = tone;
    }

    /// An arrow is for people to see, so nothing hides it.
    fn arrow(&mut self, from: Vec3<f64>, to: Vec3<f64>) {
        let [from, to] = [from, to].map(|end| self.to_camera(end));
        self.seen_line(from, to, Tone::Mark, true);
        let back = (from - to) * 0.25;
        // Two strokes that lie flat in the picture.
        let beside = Vec3::new(-back.y, back.x, 0.0) * 0.5;
        for side in [beside, -beside] {
            self.seen_line(to, to + back + side, Tone::Mark, true);
        }
    }

    /// A plane with a grid around what the camera looks at. All in the axes of the plane.
    fn plane(
        &mut self,
        pose: &Frame<f64>,
        shown: [f64; 2],
        target: Vec3<f64>,
        eye: Vec3<f64>,
        hides: bool,
    ) {
        let step = round_step((eye - target).norm() * 0.6);
        // It is zero if the camera is at its target.
        if !(step > 0.0 && step.is_finite()) {
            return;
        }
        let reach = f64::from(GRID_LINES) * step;
        // For each axis its first and last place, and whether the plane ends there.
        let sides = [(shown[0], target.x), (shown[1], target.y)].map(|(half, middle)| {
            let middle = (middle / step).round() * step;
            let reach = if hides { 100.0 * reach } else { reach };
            let (low, high) = (middle - reach, middle + reach);
            if half > 0.0 { [low.max(-half), high.min(half)] } else { [low, high] }
        });
        let [[left, right], [front, back]] = sides;
        if left >= right || front >= back {
            return;
        }
        let corner = |x: f64, y: f64| pose.point_to_parent(Vec3::new(x, y, 0.0));
        if hides {
            let corners = [(left, front), (right, front), (right, back), (left, back)]
                .map(|(x, y)| self.to_camera(corner(x, y)));
            self.surface([corners[0], corners[1], corners[2]]);
            self.surface([corners[0], corners[2], corners[3]]);
            return;
        }
        let lines = |[low, high]: [f64; 2], half: f64| {
            let inside = (-GRID_LINES..=GRID_LINES).map(move |line| {
                ((f64::midpoint(low, high) / step).round() + f64::from(line)) * step
            });
            let ends = [low, high].into_iter().filter(move |end| end.abs() == half);
            inside.filter(move |line| (low..=high).contains(line)).chain(ends)
        };
        for x in lines(sides[0], shown[0]) {
            self.line(corner(x, front), corner(x, back), Tone::Floor, false);
        }
        for y in lines(sides[1], shown[1]) {
            self.line(corner(left, y), corner(right, y), Tone::Floor, false);
        }
    }
}

/// The first dot whose middle is not before a place, from 0 to `most`.
fn first_dot(place: f64, most: u32) -> u32 {
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "it stays inside")]
    let dot = (place - 0.5).ceil().clamp(0.0, f64::from(most)) as u32;
    dot
}

/// The nearest of the numbers 1, 2, 5, 10, 20 and so on that is not above.
fn round_step(number: f64) -> f64 {
    let power = 10.0_f64.powf(number.log10().floor());
    let share = number / power;
    power
        * if share >= 5.0 {
            5.0
        } else if share >= 2.0 {
            2.0
        } else {
            1.0
        }
}

#[cfg(test)]
mod tests {
    use std::fmt::Write;
    use std::time::Instant;

    use rustaerial_math::Quat;
    use rustaerial_model::scene::Mesh;
    use rustaerial_render::{
        Arrow, Axes, DepthImage, Driver, Gpu, Highlight, Point, Renderer, World,
    };
    use rustaerial_session::{LoadRequest, Reader, Session};

    use super::*;

    /// One of each kind, with something behind something.
    const SHAPES: &str = r#"<mujoco><asset>
          <mesh name="wedge" vertex="0 0 0  .6 0 0  .6 .5 0  0 .5 0  0 0 .4  0 .5 .4"/>
          <hfield name="hills" nrow="4" ncol="5" size=".6 .5 .3 .1"
            elevation="0 0 .5 .2 0  0 .8 1 .3 0  .2 .4 .6 .9 .1  0 0 .3 .2 0"/>
        </asset><worldbody>
          <geom type="plane" size="0 0 1"/>
          <geom type="plane" size=".7 .4 1" pos="-1.5 0 .8" euler="0 60 0"/>
          <geom type="hfield" hfield="hills" pos="-.3 1.6 .15"/>
          <body name="things" pos="0 0 .6">
            <geom type="box" size=".3 .2 .1" euler="20 30 0"/>
            <geom type="sphere" size=".25" pos=".8 -.2 0"/>
            <geom type="capsule" size=".12 .3" pos="0 -.8 .1" euler="50 0 20"/>
            <geom type="cylinder" size=".2 .25" pos="-.8 -.4 0" euler="0 40 0"/>
            <geom type="ellipsoid" size=".3 .15 .1" pos=".6 .7 .1" euler="0 0 30"/>
            <geom type="mesh" mesh="wedge" pos="-.7 .6 .2" euler="0 0 70"/>
          </body>
        </worldbody></mujoco>"#;

    fn session(model: &str) -> Session {
        Session::load(&LoadRequest::text(model)).unwrap()
    }

    fn draw(session: &Session, camera: &Camera, overlay: &Overlay, size: [u32; 2]) -> Sketch {
        draw_at(session, camera, Vec3::new(0.0, 0.0, 0.5), overlay, size)
    }

    fn draw_at(
        session: &Session,
        camera: &Camera,
        target: Vec3<f64>,
        overlay: &Overlay,
        size: [u32; 2],
    ) -> Sketch {
        let mut sketch = Sketch::new(session.scene());
        let moment = session.moment();
        let mut reader = Reader::new(&moment).unwrap();
        let bodies = 0..session.model().bodies().len();
        let bodies: Vec<_> = bodies.map(|body| reader.body(&moment, body).unwrap()).collect();
        let rotors = session.model().rotors();
        sketch.draw(&Subject { bodies: &bodies, rotors, overlay, camera, target }, size);
        sketch
    }

    fn picture(sketch: &Sketch) -> String {
        let mut text = String::new();
        for row in 0..sketch.size()[1] {
            for column in 0..sketch.size()[0] {
                let _ = text.write_char(match sketch.tone(column, row) {
                    Tone::Empty => ' ',
                    Tone::Floor => '.',
                    Tone::Shape => '#',
                    Tone::Chosen => 'C',
                    Tone::Rotor => 'o',
                    Tone::Trail => 't',
                    Tone::Axis(_) => 'a',
                    Tone::Mark => 'M',
                });
            }
            text.push('\n');
        }
        text
    }

    /// The surfaces are where the renderer has them, seen from several sides and also from
    /// within, so lines on them are too, and are hidden by the same things.
    #[test]
    fn distances_are_those_of_the_renderer() {
        if !rustaerial_render::can_test() {
            return;
        }
        let session = session(SHAPES);
        let mut renderer = Renderer::new(Gpu::open(Driver::Best).unwrap()).unwrap();
        let mut world = World::new(Arc::clone(session.model()), session.scene()).unwrap();
        let mut state = rustaerial_model::State::new(session.model());
        let moment = session.moment();
        Reader::new(&moment).unwrap().state(&moment, &mut state).unwrap();
        world.update(&state).unwrap();
        let size = [320, 180];
        let target = Vec3::new(0.0, 0.0, 0.5);
        for from in [[4.0, 2.5, 2.0], [-3.0, 3.0, 1.0], [0.1, -3.0, 5.0], [0.6, 0.1, 0.7]] {
            let camera = Camera { stretch: 1.1, ..Camera::look_at(Vec3::from_array(from), target) };
            let mut right = DepthImage::default();
            renderer.draw_depth(&world, &camera, size, &mut right).unwrap();
            let sketch = draw(&session, &camera, &Overlay::new(), size);
            let mut wrong = 0;
            for (nearness, distance) in sketch.canvas.nearness.iter().zip(right.distances()) {
                let (own, right) = (*nearness, 1.0 / f64::from(*distance));
                // Round things have fewer sides here.
                wrong += u32::from((own - right).abs() > 0.015 * right.max(0.01));
            }
            // Outlines are a dot off at some places.
            assert!(wrong < size[0] * size[1] / 100, "{wrong} from {from:?}");
        }
    }

    #[test]
    fn lines_are_where_the_camera_has_their_ends() {
        let session = session("<mujoco/>");
        let size = [160, 90];
        let camera = Camera::look_at(Vec3::new(3.0, 1.0, 2.0), Vec3::new(0.0, 0.0, 0.5));
        for point in [[0.0, 0.0, 0.5], [0.5, 0.5, 0.0], [-1.0, 0.7, 1.0], [1.0, -0.8, 0.2]] {
            let mut overlay = Overlay::new();
            let position = Vec3::from_array(point);
            overlay.points.push(Point { position, width: 1.0, color: [1.0; 4], is_on_top: false });
            let sketch = draw(&session, &camera, &overlay, size);
            let place = camera.project(position, size).unwrap();
            let is_there = |column: u32, row: u32| {
                let near = |dot: u32, place: f64| (f64::from(dot) + 0.5 - place).abs() <= 0.501;
                near(column, place.x) && near(row, place.y)
            };
            let all = (0..size[1]).flat_map(|row| (0..size[0]).map(move |column| (column, row)));
            let dots: Vec<_> =
                all.filter(|(column, row)| sketch.tone(*column, *row) == Tone::Mark).collect();
            assert!(dots.len() == 1 && is_there(dots[0].0, dots[0].1), "{dots:?} {place:?}");
        }
    }

    #[test]
    fn a_picture_of_all_shapes_is_as_stored() {
        let session = session(SHAPES);
        let camera = Camera::look_at(Vec3::new(3.0, 1.8, 2.2), Vec3::new(0.0, 0.0, 0.5));
        let mut overlay = Overlay::new();
        overlay.highlights.push(Highlight { body: 1, color: [1.0; 4] });
        let shown = picture(&draw(&session, &camera, &overlay, [150, 90]));
        let path = concat!(env!("CARGO_MANIFEST_DIR"), "/src/drawing/shapes.txt");
        if std::env::var_os("STORE_SCREENS").is_some() {
            std::fs::write(path, &shown).unwrap();
        }
        let stored = std::fs::read_to_string(path).unwrap().replace('\r', "");
        assert!(shown == stored, "\n{shown}");
    }

    /// Another processor calculates other last digits. They may not decide what is seen: not at
    /// the border of the picture, and not where something is exactly in its middle.
    #[test]
    fn the_last_digits_do_not_change_a_picture() {
        let folder = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples");
        let example = |name| Session::load(&LoadRequest::file(folder.join(name))).unwrap();
        let mut random = 1_u32;
        let mut nearly = |number: f64| {
            random = random.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            let part = f64::from(random >> 8) / f64::from(1 << 23) - 1.0;
            number + part * 8.0 * f64::EPSILON * number.abs().max(1.0)
        };
        let target = Vec3::new(0.0, 0.0, 0.5);
        let shapes = Camera::look_at(Vec3::new(3.0, 1.8, 2.2), target);
        let mut scenes = vec![(session(SHAPES), shapes, target, [150, 90])];
        for (name, size) in [
            ("quadrotor.xml", [98, 44]),
            ("quadrotor.xml", [168, 96]),
            ("race.xml", [168, 96]),
            ("hexarotor.xml", [98, 44]),
        ] {
            // As the terminal app shows them at the start.
            let mut document = Document::open(&folder.join(name), || {}).unwrap();
            document.follow(document.vehicle());
            document.orbit_mut().zoom(0.64);
            let body = document.vehicle().unwrap();
            let body = document.pose(body).unwrap().position;
            let camera = document.orbit().camera(Some(body));
            let target = document.orbit().target + body;
            scenes.push((example(name), camera, target, size));
        }
        for (number, (session, camera, target, size)) in scenes.iter().enumerate() {
            let moment = session.moment();
            let mut reader = Reader::new(&moment).unwrap();
            let bodies = 0..session.model().bodies().len();
            let bodies: Vec<_> = bodies.map(|body| reader.body(&moment, body).unwrap()).collect();
            let (rotors, overlay) = (session.model().rotors(), &Overlay::new());
            let mut sketch = Sketch::new(session.scene());
            let subject = Subject { bodies: &bodies, rotors, overlay, camera, target: *target };
            sketch.draw(&subject, *size);
            let right = picture(&sketch);
            for _ in 0..40 {
                let mut vector = |it: Vec3<f64>| Vec3::from_array(it.to_array().map(&mut nearly));
                let position = vector(camera.position);
                let target = vector(*target);
                let moved = |body: &Frame<f64>| Frame { position: vector(body.position), ..*body };
                let bodies: Vec<_> = bodies.iter().map(moved).collect();
                let mut turn = |it: Quat<f64>| Quat {
                    w: nearly(it.w),
                    x: nearly(it.x),
                    y: nearly(it.y),
                    z: nearly(it.z),
                };
                let camera = Camera { position, attitude: turn(camera.attitude), ..*camera };
                let subject = Subject { bodies: &bodies, camera: &camera, target, ..subject };
                sketch.draw(&subject, *size);
                let other = picture(&sketch);
                let is_other = |(row, (a, b)): (usize, (&str, &str))| {
                    (a != b).then(|| format!("{row}\n{a}\n{b}"))
                };
                let wrong: Vec<_> =
                    right.lines().zip(other.lines()).enumerate().filter_map(is_other).collect();
                assert!(wrong.is_empty(), "scene {number}: {}", wrong.join("\n"));
            }
        }
    }

    /// A line through the whole picture has a dot in each column or row, also in the first and
    /// the last one.
    #[test]
    fn lines_go_to_the_border_without_gaps() {
        let empty = session("<mujoco/>");
        let camera = Camera::look_at(Vec3::new(3.0, 1.0, 2.0), Vec3::new(0.0, 0.0, 0.5));
        let [width, height] = [98, 44];
        let mut sketch = draw(&empty, &camera, &Overlay::new(), [width, height]);
        for slope in [0.0, 0.05, -0.13, 0.31] {
            for is_steep in [false, true] {
                sketch.canvas.tones.fill(Tone::Empty);
                let end = |along: f64| {
                    let across = along * slope;
                    let [x, y] = if is_steep { [across, along] } else { [along, across] };
                    Vec3::new(x, y, 2.0)
                };
                sketch.canvas.seen_line(end(-9.0), end(9.0), Tone::Mark, true);
                let (long, short) = if is_steep { (height, width) } else { (width, height) };
                for at in 0..long {
                    let dot = |across| if is_steep { [across, at] } else { [at, across] };
                    let dots =
                        (0..short).map(dot).filter(|[x, y]| sketch.tone(*x, *y) == Tone::Mark);
                    assert_eq!(dots.count(), 1, "{slope} {at}\n{}", picture(&sketch));
                }
            }
        }
    }

    /// Lines that lie on a floor have no gaps, however flat one looks at it.
    #[test]
    fn a_surface_does_not_hide_its_own_lines() {
        let floor =
            session(r#"<mujoco><worldbody><geom type="plane" size="0 0 1"/></worldbody></mujoco>"#);
        for (height, above) in [(0.2, 0.0), (0.7, 0.0), (2.0, 0.0), (6.0, 0.0), (0.3, 0.22)] {
            let from = if above == 0.0 { [3.0, 1.7, height] } else { [0.15, 0.1, height] };
            let target = Vec3::new(0.0, 0.0, above);
            let camera = Camera::look_at(Vec3::from_array(from), target);
            let size = [168, 100];
            let mut sketch = draw_at(&floor, &camera, target, &Overlay::new(), size);
            let (first, second) = (Vec3::new(-2.0, 0.3, 0.0), Vec3::new(2.5, 0.8, 0.0));
            sketch.canvas.tones.fill(Tone::Empty);
            sketch.canvas.line(first, second, Tone::Mark, false);
            let hidden = picture(&sketch);
            sketch.canvas.tones.fill(Tone::Empty);
            sketch.canvas.line(first, second, Tone::Mark, true);
            assert!(hidden == picture(&sketch), "{height}\n{hidden}\n{}", picture(&sketch));
        }
    }

    /// A box in front of a box: nothing of the second is seen, but all of the first.
    #[test]
    fn what_is_behind_something_is_not_drawn() {
        let two = |front: &str| {
            session(&format!(
                r#"<mujoco><worldbody><body><geom type="box" size=".1 .1 .1"/></body>
                <body pos="1 0 0"><geom type="box" size=".1 .3 .3" {front}/></body>
                </worldbody></mujoco>"#
            ))
        };
        let camera = Camera::look_at(Vec3::new(4.0, 0.0, 0.0), Vec3::ZERO);
        let mut overlay = Overlay::new();
        overlay.highlights.push(Highlight { body: 1, color: [1.0; 4] });
        let sees = |session: &Session, overlay: &Overlay, sign| {
            picture(&draw(session, &camera, overlay, [120, 90])).contains(sign)
        };
        let solid = two("");
        assert!(sees(&solid, &overlay, '#') && !sees(&solid, &overlay, 'C'));
        assert!(sees(&two(r#"rgba="1 1 1 .4""#), &overlay, 'C'));
        // Axes of a body are seen through it, others are not.
        let axes = |is_on_top| {
            let axes = Axes { pose: Frame::IDENTITY, length: 0.05, is_on_top };
            Overlay { axes: vec![axes], ..Overlay::new() }
        };
        assert!(!sees(&solid, &axes(false), 'a') && sees(&solid, &axes(true), 'a'));
    }

    #[test]
    fn strange_places_and_sizes_do_no_harm() {
        let session = session(SHAPES);
        let target = Vec3::new(0.0, 0.0, 0.5);
        let mut overlay = Overlay::new();
        for to in [f64::NAN, f64::INFINITY, 1e300, 0.0] {
            let (from, to) = (Vec3::ZERO, Vec3::splat(to));
            overlay.arrows.push(Arrow { from, to, width: 1.0, color: [1.0; 4] });
        }
        for from in [[0.0, 0.0, 0.5], [0.0, 0.0, 0.6], [1e9, 0.0, 1e9], [0.0, 1.6, 0.2]] {
            let camera = Camera::look_at(Vec3::from_array(from), target);
            for size in [[1, 1], [500, 1], [1, 300], [97, 41]] {
                assert_eq!(draw(&session, &camera, &overlay, size).size(), size);
            }
        }
        let camera = Camera::look_at(Vec3::splat(3.0), target);
        for size in [[0, 0], [0, 7], [u32::MAX, u32::MAX], [5000, 5000]] {
            let sketch = draw(&session, &camera, &overlay, size);
            assert_eq!((sketch.size(), sketch.tone(0, 0)), ([0, 0], Tone::Empty));
        }
        let mut sketch = Sketch::new(session.scene());
        let bodies = [Frame::new(Quat::IDENTITY, Vec3::splat(f64::NAN)); 2];
        let subject =
            Subject { bodies: &bodies, rotors: &[], overlay: &overlay, camera: &camera, target };
        sketch.draw(&subject, [80, 40]);
        sketch.draw(&Subject { bodies: &[], ..subject }, [80, 40]);
    }

    /// Prints how long a picture takes. Run it with `--release --ignored --nocapture`.
    #[test]
    #[ignore = "measures"]
    fn time_of_a_detailed_mesh() {
        for side in [100_u32, 300, 1000] {
            #[allow(clippy::cast_possible_truncation, reason = "as in files")]
            let point = |at: u32| {
                let angle = |part: u32| TAU * f64::from(part) / f64::from(side);
                let (around, along) = (angle(at % side), angle(at / side));
                let out = 0.5 + 0.2 * along.cos() + 0.01 * (20.0 * around).sin();
                Vec3::new(out * around.cos(), out * around.sin(), 0.2 * along.sin())
            };
            let vertices: Vec<_> = (0..side * side).map(point).collect();
            #[allow(clippy::cast_possible_truncation, reason = "as in files")]
            let vertices =
                vertices.iter().map(|it| Vec3::from_array(it.to_array().map(|part| part as f32)));
            let triangles = (0..side * side).flat_map(|at| {
                let (row, column) = (at / side, at % side);
                let (up, on) = ((row + 1) % side * side, (column + 1) % side);
                let [a, b, c, d] = [at, row * side + on, up + on, up + column];
                [[a, b, c], [a, c, d]]
            });
            let mesh = Mesh {
                vertices: vertices.collect(),
                triangles: triangles.collect(),
                ..Mesh::default()
            };
            let count = mesh.triangles.len();
            let mut scene = session(SHAPES).scene().clone();
            scene.meshes[0] = mesh;
            let started = Instant::now();
            let mut sketch = Sketch::new(&scene);
            let made = started.elapsed();
            let camera = Camera::look_at(Vec3::new(2.0, 1.0, 1.5), Vec3::ZERO);
            let bodies = [Frame::new(Quat::IDENTITY, Vec3::ZERO); 2];
            let overlay = Overlay::new();
            let subject = Subject {
                bodies: &bodies,
                rotors: &[],
                overlay: &overlay,
                camera: &camera,
                target: Vec3::ZERO,
            };
            let started = Instant::now();
            for _ in 0..20 {
                sketch.draw(&subject, [168, 100]);
            }
            println!("{count} triangles: edges {made:?}, picture {:?}", started.elapsed() / 20);
        }
    }
}
