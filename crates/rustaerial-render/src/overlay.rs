//! What a program shows on top of a world: arrows for forces, trails, frames, lines, and
//! bodies that stand out.
//!
//! Whoever draws fills an [`Overlay`] with plain numbers for each picture. It says what
//! to show and where, not what it means, so the renderer knows nothing of forces.
//! [`Overlay::clear`] keeps the memory for the next picture.

use rustaerial_math::{Frame, Quat, Vec3};

use crate::geometry::Solid;
use crate::instance::{Instance, Look};
use crate::{Camera, Rgba};

/// An arrow, such as a force.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Arrow {
    /// Where it begins, in the world.
    pub from: Vec3<f64>,
    /// Where its tip is. An arrow without length is not drawn.
    pub to: Vec3<f64>,
    /// The thickness of its shaft in metres. The head is wider.
    pub width: f64,
    /// Its colour.
    pub color: Rgba,
}

/// A straight line.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Line {
    /// One end, in the world.
    pub from: Vec3<f64>,
    /// The other end.
    pub to: Vec3<f64>,
    /// Its thickness in pixels, however far away it is.
    pub width: f64,
    /// Its colour.
    pub color: Rgba,
}

/// A point, such as a contact.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Point {
    /// Where it is in the world.
    pub position: Vec3<f64>,
    /// Its diameter in pixels, however far away it is.
    pub width: f64,
    /// Its colour.
    pub color: Rgba,
    /// Whether it is seen through everything in front of it, for what is inside of a body.
    pub is_on_top: bool,
}

/// The way that something took: a line through many points.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Trail {
    /// The points in the world, from the oldest to the newest.
    pub points: Vec<Vec3<f64>>,
    /// Its thickness in pixels.
    pub width: f64,
    /// Its colour at the newest point.
    pub color: Rgba,
    /// Its colour at the oldest point. Between, it changes evenly from point to point.
    pub oldest_color: Rgba,
}

/// The three axes of a frame: x in red, y in green and z in blue.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Axes {
    /// Its pose in the world.
    pub pose: Frame<f64>,
    /// The length of each axis in metres.
    pub length: f64,
    /// Whether it is seen through everything in front of it, for what is inside of a body.
    pub is_on_top: bool,
}

/// A body that stands out, for example because it is selected.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Highlight {
    /// The number of the body.
    pub body: usize,
    /// The colour that is mixed into its own. The opacity says how much of it: 0 changes
    /// nothing, and 1 leaves nothing of its own colour.
    pub color: Rgba,
}

/// Everything that is added to the world in one picture. Things in front of it hide it, except
/// where it says otherwise, and it casts no shadow. It is never in depth images.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Overlay {
    /// Arrows.
    pub arrows: Vec<Arrow>,
    /// Lines.
    pub lines: Vec<Line>,
    /// Trails.
    pub trails: Vec<Trail>,
    /// Frames.
    pub axes: Vec<Axes>,
    /// Points.
    pub points: Vec<Point>,
    /// Bodies that stand out. For a body that is here twice, the last one counts.
    pub highlights: Vec<Highlight>,
}

impl Overlay {
    /// Nothing.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Takes everything away and keeps the memory, except that of the points of trails.
    pub fn clear(&mut self) {
        self.arrows.clear();
        self.lines.clear();
        self.trails.clear();
        self.axes.clear();
        self.points.clear();
        self.highlights.clear();
    }

    /// Calls `add` with every part that has to be drawn, relative to the camera.
    pub(crate) fn draw(&self, camera: &Camera, height: u32, add: &mut impl FnMut(Solid, Instance)) {
        for arrow in &self.arrows {
            draw_arrow(arrow, camera, 1.0, add);
        }
        for Axes { pose, length, is_on_top } in &self.axes {
            let nearest = distance(pose.position - camera.position, camera) - length;
            let scale = if *is_on_top { on_top(nearest, camera) } else { 1.0 };
            let axes = pose.rotation.transpose();
            for (axis, color) in [
                (axes.x, [0.9, 0.15, 0.15, 1.0]),
                (axes.y, [0.15, 0.7, 0.15, 1.0]),
                (axes.z, [0.2, 0.35, 1.0, 1.0]),
            ] {
                let (from, to) = (pose.position, pose.position + axis * *length);
                let arrow = Arrow { from, to, width: length * 0.06, color };
                draw_arrow(&arrow, camera, scale, add);
            }
        }
        let pixel = 1.0 / camera.pixels_per_radian(height);
        for line in &self.lines {
            draw_line(line, pixel, camera, add);
        }
        for point in &self.points {
            let place = point.position - camera.position;
            let distance = distance(place, camera);
            let scale = if point.is_on_top { on_top(distance, camera) } else { 1.0 };
            let radius = point.width / 2.0 * pixel * distance;
            let frame = Frame::new(Quat::<f64>::IDENTITY, place * scale);
            let size = Vec3::splat(radius * scale);
            add(Solid::Ball, Instance::new(&frame, size, 0.0, &Look::flat(point.color)));
        }
        for trail in &self.trails {
            let last = trail.points.len().saturating_sub(1);
            for (index, ends) in trail.points.windows(2).enumerate() {
                #[allow(clippy::cast_precision_loss, reason = "a share of a colour")]
                let share = (index + 1) as f32 / last as f32;
                let mut color = trail.oldest_color;
                for (from, to) in color.iter_mut().zip(trail.color) {
                    *from += (to - *from) * share;
                }
                let line = Line { from: ends[0], to: ends[1], width: trail.width, color };
                draw_line(&line, pixel, camera, add);
            }
        }
    }
}

/// The attitude that turns z into this direction, and the length of the direction. `None`
/// if it has none.
fn along(direction: Vec3<f64>) -> Option<(Quat<f64>, f64)> {
    let length = direction.norm();
    if !(length > 1e-9 && length.is_finite()) {
        return None;
    }
    let z = direction * (1.0 / length);
    // Half way between both, which only fails if they are opposite.
    let attitude = if z.z < -1.0 + 1e-9 {
        Quat::new(0.0, 1.0, 0.0, 0.0)
    } else {
        Quat::new(1.0 + z.z, -z.y, z.x, 0.0).normalized()
    };
    Some((attitude, length))
}

/// So many times as far away as its near end is the far end of a piece of a line. Its width is
/// then right within a tenth.
const LONGEST_PIECE: f64 = 1.2;

/// How much smaller something is drawn that nothing should hide, and as much nearer to the
/// camera: so it is in front of everything and looks the same.
fn on_top(nearest: f64, camera: &Camera) -> f64 {
    (2.0 * camera.near / nearest.max(camera.near)).min(1.0)
}

/// `scale` is that of [`on_top`], or 1.
fn draw_arrow(arrow: &Arrow, camera: &Camera, scale: f64, add: &mut impl FnMut(Solid, Instance)) {
    let direction = arrow.to - arrow.from;
    let Some((attitude, length)) = along(direction) else { return };
    // A short arrow is all head.
    let head = (arrow.width * 4.0).min(length);
    let shaft = length - head;
    let frame = |along: f64| {
        let position = arrow.from + direction * (along / length) - camera.position;
        Frame::new(attitude, position * scale)
    };
    let look = Look::flat(arrow.color);
    let radius = arrow.width / 2.0;
    let half = shaft / 2.0;
    let size = Vec3::new(radius, radius, half) * scale;
    add(Solid::Cylinder, Instance::new(&frame(half), size, 0.0, &look));
    let size = Vec3::new(radius * 2.5, radius * 2.5, head) * scale;
    add(Solid::Cone, Instance::new(&frame(shaft), size, 0.0, &look));
}

/// How far a place relative to the camera is along its axis.
fn distance(place: Vec3<f64>, camera: &Camera) -> f64 {
    place.dot(camera.direction()).max(camera.near)
}

fn draw_line(line: &Line, pixel: f64, camera: &Camera, add: &mut impl FnMut(Solid, Instance)) {
    let direction = line.to - line.from;
    let Some((attitude, length)) = along(direction) else { return };
    let look = Look::flat(line.color);
    // How far both ends are along the axis of the camera. What is behind it is cut off.
    let ends = [line.from, line.to].map(|end| (end - camera.position).dot(camera.direction()));
    let near = ends.map(|end| end.max(camera.near));
    if ends.iter().all(|end| *end < camera.near) {
        return;
    }
    // Each piece is as thick as it has to be in its middle to have this many pixels. So a line
    // that comes nearer has pieces, of which none is much farther away at one end.
    let pieces = ((near[1] / near[0]).ln().abs() / LONGEST_PIECE.ln()).ceil().max(1.0);
    let share = |distance: f64, otherwise: f64| {
        let share = (distance - ends[0]) / (ends[1] - ends[0]);
        if share.is_finite() { share.clamp(0.0, 1.0) } else { otherwise }
    };
    let mut start = share(near[0], 0.0);
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "it is small")]
    for piece in 1..=pieces as u32 {
        let part = f64::from(piece) / pieces;
        // The last one ends where the line does, without an error of rounding.
        let end = if part < 1.0 { near[0] * (near[1] / near[0]).powf(part) } else { near[1] };
        let end = share(end, 1.0);
        let middle = line.from + direction * f64::midpoint(start, end) - camera.position;
        let radius = line.width / 2.0 * pixel * distance(middle, camera);
        let size = Vec3::new(radius, radius, length * (end - start).abs() / 2.0);
        add(Solid::Cylinder, Instance::new(&Frame::new(attitude, middle), size, 0.0, &look));
        start = end;
    }
}
