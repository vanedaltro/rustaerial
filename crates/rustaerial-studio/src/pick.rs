//! Which body is under the pointer.

use rustaerial_math::{Frame, Vec3};
use rustaerial_model::scene::{Scene, Shape, ShapeKind};
use rustaerial_render::{Camera, GROUPS};

/// The first body that a camera sees at a place of its picture. The place is in pixels, as
/// in [`Camera::ray`]. Body 0 is the world. `None` if there is only sky.
///
/// It looks at the same shapes as the renderer: not at those that let all light through, nor
/// at groups that are not shown. And like there, a surface is only seen from its front: a floor
/// not from below, and a solid not from its inside.
#[must_use]
pub fn pick(
    scene: &Scene,
    bodies: &[Frame<f64>],
    groups: [bool; GROUPS],
    camera: &Camera,
    [x, y]: [f64; 2],
    size: [u32; 2],
) -> Option<usize> {
    if size.contains(&0) {
        return None;
    }
    let ray = Ray { origin: camera.position, direction: camera.ray(x, y, size) };
    let mut nearest: Option<(f64, usize)> = None;
    for shape in &scene.shapes {
        let group = usize::try_from(shape.group).unwrap_or(0).min(GROUPS - 1);
        let Some(body) = bodies.get(shape.body).filter(|_| groups[group]) else { continue };
        if shape.color[3] <= 0.0 {
            continue;
        }
        let pose = *body * Frame::new(shape.attitude, shape.position);
        let local = Ray {
            origin: pose.point_to_child(ray.origin),
            direction: pose.rotation.transpose_mul(ray.direction),
        };
        if let Some(distance) = local.hit(shape, scene)
            && nearest.is_none_or(|(nearest, _)| distance < nearest)
        {
            nearest = Some((distance, shape.body));
        }
    }
    nearest.map(|(_, body)| body)
}

#[derive(Clone, Copy)]
struct Ray {
    origin: Vec3<f64>,
    direction: Vec3<f64>,
}

/// The part of a ray that is inside something, by distance.
type Part = Option<[f64; 2]>;

fn both(a: Part, b: Part) -> Part {
    let ([a, b], [c, d]) = (a?, b?);
    let part = [a.max(c), b.min(d)];
    (part[0] <= part[1]).then_some(part)
}

impl Ray {
    /// How far it goes until it hits a shape, in the axes of the shape.
    fn hit(self, shape: &Shape, scene: &Scene) -> Option<f64> {
        let up = Vec3::new(0.0, 0.0, 1.0);
        let part = match shape.kind {
            ShapeKind::Plane { shown } => {
                let distance = -self.origin.z / self.direction.z;
                let at = self.origin + self.direction * distance;
                let is_in = |side: f64, most: f64| most <= 0.0 || side.abs() <= most;
                let is_front = self.origin.z > 0.0;
                let is_hit =
                    is_front && distance > 0.0 && is_in(at.x, shown[0]) && is_in(at.y, shown[1]);
                return is_hit.then_some(distance);
            }
            ShapeKind::Sphere { radius } => self.ellipsoid(Vec3::splat(radius)),
            ShapeKind::Ellipsoid { semi_axes } => self.ellipsoid(semi_axes),
            ShapeKind::Cylinder { radius, half_length } => self.cylinder(radius, half_length),
            ShapeKind::Capsule { radius, half_length } => {
                let end = |side: f64| {
                    let origin = self.origin - up * (side * half_length);
                    Self { origin, ..self }.ellipsoid(Vec3::splat(radius))
                };
                let parts = [self.cylinder(radius, half_length), end(1.0), end(-1.0)];
                // Together they are convex, so the ray is inside from the first to the last.
                parts.into_iter().flatten().reduce(|[a, b], [c, d]| [a.min(c), b.max(d)])
            }
            ShapeKind::Box { half_lengths: Vec3 { x, y, z } } => both(
                both(self.between(|v| v.x, -x, x), self.between(|v| v.y, -y, y)),
                self.between(|v| v.z, -z, z),
            ),
            ShapeKind::Mesh { mesh } => {
                let mesh = scene.meshes.get(mesh)?;
                let corner = |index: u32| {
                    let Vec3 { x, y, z } = *mesh.vertices.get(index as usize)?;
                    Some(Vec3::new(f64::from(x), f64::from(y), f64::from(z)))
                };
                let triangles = mesh
                    .triangles
                    .iter()
                    .filter_map(|&[a, b, c]| self.triangle([corner(a)?, corner(b)?, corner(c)?]))
                    .filter_map(|(distance, is_front)| is_front.then_some(distance));
                return triangles.min_by(f64::total_cmp);
            }
            ShapeKind::HeightField { field } => {
                return self.terrain(&scene.height_fields.get(field)?.grid);
            }
        };
        part.map(|[enters, _]| enters).filter(|enters| *enters > 0.0)
    }

    /// Where one of its coordinates is between two numbers.
    fn between(self, axis: impl Fn(Vec3<f64>) -> f64, low: f64, high: f64) -> Part {
        let (origin, direction) = (axis(self.origin), axis(self.direction));
        if direction == 0.0 {
            let is_inside = (low..=high).contains(&origin);
            return is_inside.then_some([f64::NEG_INFINITY, f64::INFINITY]);
        }
        let (a, b) = ((low - origin) / direction, (high - origin) / direction);
        Some([a.min(b), a.max(b)])
    }

    /// Where `a t^2 + 2 b t + c` is not above zero, with an `a` that is not negative.
    fn quadratic(a: f64, b: f64, c: f64) -> Part {
        if a == 0.0 {
            return (c <= 0.0).then_some([f64::NEG_INFINITY, f64::INFINITY]);
        }
        let root = (b * b - a * c).max(-1.0);
        (root >= 0.0).then(|| [(-b - root.sqrt()) / a, (-b + root.sqrt()) / a])
    }

    fn ellipsoid(self, size: Vec3<f64>) -> Part {
        let scaled = |v: Vec3<f64>| Vec3::new(v.x / size.x, v.y / size.y, v.z / size.z);
        let (origin, direction) = (scaled(self.origin), scaled(self.direction));
        Self::quadratic(direction.dot(direction), origin.dot(direction), origin.dot(origin) - 1.0)
    }

    fn cylinder(self, radius: f64, half_length: f64) -> Part {
        let flat = |v: Vec3<f64>| Vec3::new(v.x, v.y, 0.0);
        let (origin, direction) = (flat(self.origin), flat(self.direction));
        let round = Self::quadratic(
            direction.dot(direction),
            origin.dot(direction),
            origin.dot(origin) - radius * radius,
        );
        both(round, self.between(|v| v.z, -half_length, half_length))
    }

    /// After T. Möller and B. Trumbore, "Fast, Minimum Storage Ray/Triangle Intersection",
    /// *Journal of Graphics Tools* 2(1), 1997. Also returns whether it hits the front, from
    /// where the corners go against the clock.
    fn triangle(self, [a, b, c]: [Vec3<f64>; 3]) -> Option<(f64, bool)> {
        let (first, second) = (b - a, c - a);
        let normal = self.direction.cross(second);
        let scale = 1.0 / first.dot(normal);
        let from = self.origin - a;
        let u = from.dot(normal) * scale;
        let side = from.cross(first);
        let v = self.direction.dot(side) * scale;
        let distance = second.dot(side) * scale;
        // Also refuses what is not a number, of a triangle without an area.
        let is_hit = u >= 0.0 && v >= 0.0 && u + v <= 1.0 && distance > 0.0;
        is_hit.then_some((distance, scale > 0.0))
    }

    /// The top of terrain. It counts from both sides, because its walls and its bottom, which
    /// are drawn too, are below it.
    fn terrain(self, grid: &rustaerial_model::HeightFieldSpec) -> Option<f64> {
        #[allow(clippy::cast_precision_loss, reason = "a grid is not that large")]
        let place = |index: usize, count: usize, half: f64| {
            2.0 * half * index as f64 / count.saturating_sub(1).max(1) as f64 - half
        };
        let point = |row: usize, column: usize| {
            let height = *grid.heights.get(row * grid.columns + column)?;
            let x = place(column, grid.columns, grid.half_lengths[0]);
            Some(Vec3::new(x, place(row, grid.rows, grid.half_lengths[1]), height))
        };
        let mut nearest: Option<f64> = None;
        for row in 1..grid.rows {
            for column in 1..grid.columns {
                let corners = [
                    point(row - 1, column - 1)?,
                    point(row - 1, column)?,
                    point(row, column - 1)?,
                    point(row, column)?,
                ];
                let [a, b, c, d] = corners;
                for triangle in [[a, b, d], [a, d, c]] {
                    if let Some((hit, _)) = self.triangle(triangle) {
                        nearest = Some(nearest.map_or(hit, |nearest| nearest.min(hit)));
                    }
                }
            }
        }
        nearest
    }
}

#[cfg(test)]
mod tests {
    use rustaerial_session::{LoadRequest, Reader, Session};

    use super::*;

    const SIZE: [u32; 2] = [64, 48];
    const SHOWN: [bool; GROUPS] = [true, true, true, false, false, false];

    fn poses(session: &Session) -> Vec<Frame<f64>> {
        let moment = session.moment();
        let mut reader = Reader::new(&moment).unwrap();
        let bodies = 0..session.model().bodies().len();
        bodies.map(|body| reader.body(&moment, body).unwrap()).collect()
    }

    /// Every shape is where the renderer draws it: at every pixel, the body that is picked
    /// is the one that the renderer shows there. From above, from below the floor, and from the
    /// inside of a body.
    #[test]
    fn what_is_picked_is_what_is_seen() {
        const MODEL: &str = "<mujoco><asset>
          <mesh name='gem' vertex='.2 0 0 0 .2 0 -.2 0 0 0 -.2 0 0 0 .3 0 0 -.15'/>
          </asset><worldbody>
          <geom type='plane' size='1.5 1.5 1' pos='0 0 -.3'/>
          <body name='ball' pos='-.6 0 0'><freejoint/><geom size='.2'/></body>
          <body name='egg' pos='-.1 .4 0' euler='30 20 0'><freejoint/>
            <geom type='ellipsoid' size='.1 .2 .3'/></body>
          <body name='pill' pos='.5 .4 0' euler='70 0 30'><freejoint/>
            <geom type='capsule' size='.1 .2'/></body>
          <body name='can' pos='.5 -.3 0' euler='30 0 30'><freejoint/>
            <geom type='cylinder' size='.15 .2'/></body>
          <body name='box' pos='-.1 -.4 0' euler='10 20 30'><freejoint/>
            <geom type='box' size='.1 .2 .15'/></body>
          <body name='gem' pos='-.6 .6 0'><freejoint/><geom type='mesh' mesh='gem'/></body>
          <body name='hidden' pos='0 0 .6'><freejoint/><geom size='.5' group='3'/></body>
        </worldbody></mujoco>";
        if !rustaerial_render::can_test() {
            return;
        }
        let session = Session::load(&LoadRequest::text(MODEL)).unwrap();
        let bodies = poses(&session);
        let gpu = rustaerial_render::Gpu::open(rustaerial_render::Driver::Best).unwrap();
        let mut renderer = rustaerial_render::Renderer::new(gpu).unwrap();
        let mut image = rustaerial_render::Image::default();
        let mut world =
            rustaerial_render::World::new(std::sync::Arc::clone(session.model()), session.scene())
                .unwrap();
        world.update(&rustaerial_model::State::new(session.model())).unwrap();
        for (eye, seen) in [
            (Vec3::new(1.5, -1.0, 1.8), [true; 6]),
            (Vec3::new(1.5, -1.0, -1.8), [true; 6]),
            // In the middle of the ball, and of the mesh.
            (Vec3::new(-0.6, 0.0, 0.0), [false, true, true, true, true, false]),
            (Vec3::new(-0.6, 0.6, 0.05), [true, true, true, true, true, false]),
        ] {
            let target = if eye.x > 0.0 { Vec3::ZERO } else { Vec3::new(0.5, 0.1, 0.0) };
            let mut camera = Camera::look_at(eye, target);
            if eye.x < 0.0 {
                camera.field_of_view = 1.8;
            }
            let mut picked = vec![0; bodies.len()];
            let mut differ = 0;
            // One picture for each body, in which only it has another colour.
            for (body, picked) in picked.iter_mut().enumerate().skip(1) {
                let mut overlay = rustaerial_render::Overlay::new();
                let mut plain = rustaerial_render::Image::default();
                let order = rustaerial_render::PixelOrder::Rgba;
                renderer.draw(&world, &camera, &overlay, SIZE, order, &mut plain).unwrap();
                let color = [1.0, 0.0, 1.0, 1.0];
                overlay.highlights.push(rustaerial_render::Highlight { body, color });
                renderer.draw(&world, &camera, &overlay, SIZE, order, &mut image).unwrap();
                for y in 0..SIZE[1] {
                    for x in 0..SIZE[0] {
                        let at = [f64::from(x) + 0.5, f64::from(y) + 0.5];
                        let found = pick(session.scene(), &bodies, SHOWN, &camera, at, SIZE);
                        let is_picked = found == Some(body);
                        *picked += u32::from(is_picked);
                        differ += u32::from(is_picked != (image.pixel(x, y) != plain.pixel(x, y)));
                    }
                }
            }
            // Only at outlines, where a pixel shows two things.
            let total: u32 = picked.iter().sum();
            for (count, is_seen) in picked[1..7].iter().zip(seen) {
                assert!(if is_seen { *count > 2 } else { *count == 0 }, "{eye:?}: {picked:?}");
            }
            assert_eq!(picked[7], 0);
            assert!(differ < total, "{eye:?}: {differ} of {total}");
        }
    }

    #[test]
    fn meshes_and_terrain_are_hit_at_their_triangles() {
        const MODEL: &str = "<mujoco><asset>
          <mesh name='m' vertex='0 0 0  1 0 0  0 1 0  0 0 1'/>
          <hfield name='h' nrow='3' ncol='3' size='1 1 1 .1' elevation='0 0 0 0 1 0 0 0 0'/>
          </asset><worldbody><geom type='hfield' hfield='h' pos='5 0 0'/>
          <body name='m'><freejoint/><geom type='mesh' mesh='m'/></body>
        </worldbody></mujoco>";
        let session = Session::load(&LoadRequest::text(MODEL)).unwrap();
        let bodies = poses(&session);
        let look = |from: [f64; 3], to: [f64; 3]| {
            let camera = Camera::look_at(Vec3::from_array(from), Vec3::from_array(to));
            pick(session.scene(), &bodies, SHOWN, &camera, [32.0, 24.0], SIZE)
        };
        assert_eq!(look([0.2, 0.2, 5.0], [0.2, 0.2, 0.0]), Some(1));
        assert_eq!(look([0.8, 0.8, 5.0], [0.8, 0.8, 0.0]), None);
        // Over the flat rim of the terrain, but through its summit.
        assert_eq!(look([5.0, -3.0, 0.9], [5.0, 0.0, 0.9]), Some(0));
        assert_eq!(look([5.8, -3.0, 0.9], [5.8, 0.0, 0.9]), None);
        assert_eq!(look([0.0, 0.0, 5.0], [0.0, 0.0, 9.0]), None);
    }
}
