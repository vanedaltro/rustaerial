//! What can be seen of a model, and where it is now.

use std::ops::Range;
use std::sync::Arc;
use std::sync::atomic::{AtomicU64, Ordering};

use rustaerial_dynamics::{Workspace, motion};
use rustaerial_math::{Frame, Mat3, Vec3};
use rustaerial_model::scene::{Light, LightKind, Material, Scene, Shape, TendonLook};
use rustaerial_model::{BodyMotion, Model, State};

use crate::geometry::Geometry;
use crate::instance::{INSTANCE_SIZE, Instance, Look, Mapping};
use crate::lights::{Around, Lamp, MOST_LIGHTS, Shining};
use crate::looks::{self, Builder, FAR, Form, named};
use crate::pictures::Shown;
use crate::views::{Bodies, Place, View};
use crate::{Camera, Highlight, RenderError};

/// How many groups of shapes there are, as in MuJoCo. Higher numbers count as the last.
pub const GROUPS: usize = 6;

/// The shapes, tendons, cameras and lights of a model, placed as one state has them.
///
/// Make it once for a model, and call [`update`](Self::update) for each new state, which
/// allocates no memory.
pub struct World {
    /// Tells a renderer whether it has the triangles of this world already.
    pub(crate) id: u64,
    pub(crate) geometry: Geometry,
    /// The pictures on surfaces.
    pub(crate) pictures: Vec<Shown>,
    /// The number of that for the sky.
    pub(crate) sky: Option<usize>,
    pub(crate) around: Around,
    model: Arc<Model<f64>>,
    workspace: Workspace<f64>,
    /// Those that can be seen, in the order in which they are drawn: solid ones by
    /// geometry, then those that let light through.
    parts: Vec<Part>,
    solid_parts: usize,
    /// The straight parts of each tendon in `parts`. They are beside each other.
    ropes: Vec<Range<usize>>,
    groups: [bool; GROUPS],
    cameras: Vec<Eye>,
    /// Those that shine.
    lights: Vec<Shining>,
    /// The one that casts shadows.
    shadow: Option<usize>,
    has_sun: bool,
    /// The centre of mass of each body with all bodies on it, if a camera needs it.
    centers: Vec<(f64, Vec3<f64>)>,
    needs_centers: bool,
    left_out: Vec<String>,
}

/// Gives the parts of each tendon one after the other, without looking at those before: a tendon
/// can have hundreds of thousands. The straight pieces of a tendon must come together.
struct NextPart<'a> {
    ropes: &'a [Range<usize>],
    tendon: Option<usize>,
    left: Range<usize>,
}

impl<'a> NextPart<'a> {
    fn new(ropes: &'a [Range<usize>]) -> Self {
        Self { ropes, tendon: None, left: 0..0 }
    }

    /// The next part of this tendon, or nothing if it has no more.
    fn of(&mut self, tendon: usize) -> Option<usize> {
        if self.tendon != Some(tendon) {
            self.tendon = Some(tendon);
            self.left = self.ropes.get(tendon).cloned().unwrap_or_default();
        }
        self.left.next()
    }
}

/// A camera of the model.
struct Eye {
    name: String,
    view: View,
    field_of_view: f64,
    stretch: f64,
}

/// A shape, or a straight part of a tendon.
#[derive(Clone, Debug)]
struct Part {
    /// What it belongs to.
    owner: Owner,
    body: usize,
    group: usize,
    pose: Frame<f64>,
    form: Form,
    look: Look,
    /// The number of its picture and one more, or 0 without one.
    picture: usize,
    mapping: Mapping,
    casts_shadow: bool,
    /// Whether it lets light through.
    is_clear: bool,
    /// Whether it is not there now, because a tendon can have fewer parts than places.
    is_hidden: bool,
}

/// A number in the scene.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Owner {
    Shape(usize),
    Tendon(usize),
}

/// A run of instances with the same triangles and picture.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Batch {
    pub geometry: usize,
    /// 0 for none.
    pub picture: usize,
    pub first: u32,
    pub count: u32,
    pub kind: BatchKind,
}

/// How a run is drawn.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum BatchKind {
    /// Hides what is behind it and casts a shadow.
    Solid,
    /// The same without a shadow.
    Shadowless,
    /// Lets light through, casts no shadow, and is drawn from the farthest to the nearest.
    Clear,
    /// On top of the world, without a shadow.
    Overlay,
}

impl World {
    /// Prepares the shapes of a scene. They are where the model has them at the start.
    ///
    /// `scene` must be the one that was read together with the model.
    ///
    /// # Errors
    ///
    /// [`RenderError::State`] if the scene has bodies that the model does not have.
    pub fn new(model: Arc<Model<f64>>, scene: &Scene) -> Result<Self, RenderError> {
        static NEXT: AtomicU64 = AtomicU64::new(1);
        let bodies = model.bodies().len();
        let of_shapes = scene.shapes.iter().map(|shape| shape.body);
        let of_cameras = scene.cameras.iter().map(|camera| camera.body);
        let of_lights = scene.lights.iter().map(|light| light.body);
        if of_shapes.chain(of_cameras).chain(of_lights).any(|body| body >= bodies) {
            return Err(RenderError::State("the scene is of another model".into()));
        }

        let mut world = Self {
            id: NEXT.fetch_add(1, Ordering::Relaxed),
            geometry: Geometry::default(),
            pictures: Vec::new(),
            sky: None,
            around: Around::new(&scene.headlight),
            workspace: Workspace::new(&model),
            parts: Vec::new(),
            solid_parts: 0,
            ropes: Vec::new(),
            groups: [true, true, true, false, false, false],
            cameras: Vec::new(),
            lights: Vec::new(),
            shadow: None,
            has_sun: false,
            centers: vec![(0.0, Vec3::ZERO); bodies],
            needs_centers: true,
            left_out: Vec::new(),
            model,
        };
        let mut builder = Builder::new(scene);
        for (number, shape) in scene.shapes.iter().enumerate() {
            world.add_shape(number, shape, scene, &mut builder);
        }
        for (number, look) in scene.tendons.iter().enumerate().take(world.model.tendons().len()) {
            world.add_tendon(number, look, scene);
        }
        world.sky =
            looks::sky(&scene.textures).and_then(|texture| builder.show(texture, false, scene));
        builder.compare(scene);
        (world.geometry, world.pictures) = (builder.geometry, builder.pictures);
        world.left_out = builder.left_out;
        // Stable, so that the order in the file decides the rest.
        world.parts.sort_by_key(|part| {
            (part.is_clear, !part.casts_shadow, part.picture, part.form.geometry)
        });
        world.solid_parts = world.parts.partition_point(|part| !part.is_clear);
        world.ropes = vec![0..0; world.model.tendons().len()];
        for (number, part) in world.parts.iter().enumerate() {
            if let Owner::Tendon(tendon) = part.owner {
                let range = &mut world.ropes[tendon];
                let first = if range.start == range.end { number } else { range.start };
                *range = first..number + 1;
            }
        }

        // Views that keep a distance have it from the reference pose.
        let start = State::new(&world.model);
        world.update(&start)?;
        let at_start = world.bodies();
        let view = |body, position, attitude, aim| {
            View::new(&at_start, &Place { body, position, attitude }, aim)
        };
        let cameras = scene.cameras.iter().map(|camera| {
            Eye {
                name: camera.name.clone(),
                view: view(camera.body, camera.position, camera.attitude, camera.aim),
                field_of_view: camera.field_of_view,
                // `Builder::compare` says it if there is none.
                stretch: if looks::has_width(camera) { camera.stretch } else { 1.0 },
            }
        });
        let cameras: Vec<_> = cameras.collect();
        let shining: Vec<&Light> = scene
            .lights
            .iter()
            .filter(|light| looks::is_shining(light))
            .take(MOST_LIGHTS)
            .collect();
        let lights: Vec<_> = shining.iter().map(|light| Shining::new(light, &at_start)).collect();
        world.needs_centers = cameras.iter().any(|camera| camera.view.needs_centers())
            || lights.iter().any(|light| light.view.needs_centers());
        world.cameras = cameras;
        world.lights = lights;
        world.shadow = shining.iter().position(|light| light.casts_shadow);
        // A model without lights gets a sun.
        world.has_sun = scene.lights.iter().all(|light| light.kind == LightKind::Image);
        Ok(world)
    }

    fn add_shape(&mut self, number: usize, shape: &Shape, scene: &Scene, builder: &mut Builder) {
        let Some(form) = builder.form(shape, scene) else {
            let name = named("shape", &shape.name, number);
            builder.left_out.push(format!("{name} is not drawn: its surface does not exist"));
            return;
        };
        let usual = Material::default();
        let material = shape.material.and_then(|material| scene.materials.get(material));
        let material = material.unwrap_or(&usual);
        let look = looks::look(shape.color, material);
        if look.color[3] <= 0.0 {
            return;
        }
        let (picture, mapping) = builder.picture(shape, material, scene);
        let shown = picture.checked_sub(1).and_then(|picture| builder.pictures.get(picture));
        self.parts.push(Part {
            owner: Owner::Shape(number),
            body: shape.body,
            group: usize::try_from(shape.group).unwrap_or(0).min(GROUPS - 1),
            pose: Frame::new(shape.attitude, shape.position),
            form,
            is_clear: look.color[3] < 1.0 || shown.is_some_and(Shown::is_clear),
            look,
            picture,
            mapping,
            casts_shadow: shape.casts_shadow,
            is_hidden: false,
        });
    }

    /// Makes room for the straight parts of a tendon, of which each place ends at most one.
    fn add_tendon(&mut self, number: usize, tendon: &TendonLook, scene: &Scene) {
        let own = &self.model.tendons()[number];
        let usual = Material::default();
        let material = tendon.material.and_then(|material| scene.materials.get(material));
        let look = looks::look(tendon.color, material.unwrap_or(&usual));
        if !own.is_spatial || look.color[3] <= 0.0 {
            return;
        }
        let part = Part {
            owner: Owner::Tendon(number),
            body: 0,
            group: 0,
            pose: Frame::IDENTITY,
            form: Builder::rope(tendon.width),
            is_clear: look.color[3] < 1.0,
            look,
            picture: 0,
            mapping: Mapping::None,
            casts_shadow: true,
            is_hidden: true,
        };
        self.parts.extend(std::iter::repeat_n(part, own.parts.len()));
    }

    /// Puts the parts of all tendons between their places.
    fn move_tendons(&mut self) {
        let Self { model, workspace, parts, ropes, .. } = self;
        for range in &*ropes {
            parts[range.clone()].iter_mut().for_each(|part| part.is_hidden = true);
        }
        let mut next = NextPart::new(ropes);
        workspace.visit_tendons(model, |tendon, [from, to]| {
            let Some(part) = next.of(tendon).and_then(|at| parts.get_mut(at)) else { return };
            let (half, width) = ((to - from) * 0.5, part.form.size.x);
            part.is_hidden = false;
            part.form.half_length = half.norm();
            part.form.radius = part.form.half_length + width;
            part.pose = Frame { rotation: along(half), position: from + half };
        });
    }

    /// Moves everything to where a state has it.
    ///
    /// # Errors
    ///
    /// [`RenderError::State`] if the state is of another model, or has infinite or
    /// undefined positions because its simulation failed. Everything then stays where it
    /// was.
    pub fn update(&mut self, state: &State<f64>) -> Result<(), RenderError> {
        if !state.positions.iter().all(|position| position.is_finite()) {
            let problem = "the simulation failed: its positions are infinite or undefined";
            return Err(RenderError::State(problem.into()));
        }
        motion(&self.model, state, &mut self.workspace)
            .map_err(|error| RenderError::State(error.to_string()))?;
        if self.needs_centers {
            self.find_centers(state);
        }
        if !self.ropes.is_empty() {
            self.move_tendons();
        }
        Ok(())
    }

    /// Takes a model with other parameters, which must have the same bodies. Call
    /// [`update`](Self::update) afterwards.
    ///
    /// # Errors
    ///
    /// [`RenderError::State`] if it has another number of bodies.
    pub fn set_model(&mut self, model: Arc<Model<f64>>) -> Result<(), RenderError> {
        if model.bodies().len() != self.model.bodies().len() {
            return Err(RenderError::State("the scene is of another model".into()));
        }
        self.model = model;
        Ok(())
    }

    /// The model.
    #[must_use]
    pub fn model(&self) -> &Arc<Model<f64>> {
        &self.model
    }

    /// The pose of a body in the world. Body 0 is the world itself.
    #[must_use]
    pub fn body(&self, body: usize) -> Option<Frame<f64>> {
        self.workspace.bodies().get(body).map(|motion| motion.pose)
    }

    /// What is in the scene and cannot be drawn, for people.
    #[must_use]
    pub fn left_out(&self) -> &[String] {
        &self.left_out
    }

    /// Which groups of shapes are drawn. At first 0, 1 and 2, as in MuJoCo, because many
    /// models have the shapes for collisions in group 3.
    #[must_use]
    pub fn groups(&self) -> [bool; GROUPS] {
        self.groups
    }

    /// Shows and hides groups of shapes.
    pub fn set_groups(&mut self, groups: [bool; GROUPS]) {
        self.groups = groups;
    }

    /// How many instances there are at most in [`draw`](Self::draw).
    pub(crate) fn part_count(&self) -> usize {
        self.parts.len()
    }

    /// The names of all cameras in the model, empty for those without one.
    pub fn camera_names(&self) -> impl ExactSizeIterator<Item = &str> {
        self.cameras.iter().map(|camera| camera.name.as_str())
    }

    /// A camera of the model, where it is now. `None` if there are fewer.
    #[must_use]
    pub fn camera(&self, number: usize) -> Option<Camera> {
        let camera = self.cameras.get(number)?;
        let pose = camera.view.pose(&self.bodies());
        Some(Camera {
            position: pose.position,
            attitude: pose.attitude,
            field_of_view: camera.field_of_view,
            stretch: camera.stretch,
            near: Camera::NEAR,
        })
    }

    /// A camera that sees everything that moves, or everything if nothing does. It looks
    /// from the front left and from above.
    #[must_use]
    pub fn overview(&self) -> Camera {
        let (center, radius) = self.focus();
        let direction = Vec3::new(0.8, 0.55, 0.5);
        // Exactly as far away as the sphere fits, and a little more to see where it is.
        let distance = radius / (Camera::FIELD_OF_VIEW / 2.0).sin() * 1.6;
        Camera::look_at(center + direction * (distance / direction.norm()), center)
    }

    /// The middle and radius of a sphere around the shapes that move, or around all if
    /// none does. Planes without end do not count.
    #[must_use]
    pub fn focus(&self) -> (Vec3<f64>, f64) {
        let moving = |part: &&Part| {
            // A body moves if it or one that carries it has a joint.
            let mut body = part.body;
            while body != 0 {
                let Some(it) = self.model.bodies().get(body) else { break };
                if !it.joints.is_empty() {
                    return true;
                }
                body = it.parent;
            }
            false
        };
        self.sphere(moving).or_else(|| self.sphere(|_| true)).unwrap_or((Vec3::ZERO, 1.0))
    }

    /// The sphere around the box that has all these shapes.
    fn sphere(&self, is_meant: impl Fn(&&Part) -> bool) -> Option<(Vec3<f64>, f64)> {
        let mut bounds: Option<(Vec3<f64>, Vec3<f64>)> = None;
        let parts = self.visible(&self.parts).filter(|part| part.form.radius.is_finite());
        for part in parts.filter(is_meant) {
            let center = (self.pose(part.body) * part.pose).position;
            let (low, high) = bounds.get_or_insert((center, center));
            let reach = Vec3::splat(part.form.radius);
            *low = each(*low, center - reach, f64::min);
            *high = each(*high, center + reach, f64::max);
        }
        let (low, high) = bounds?;
        Some(((low + high) * 0.5, ((high - low).norm() / 2.0).max(1e-3)))
    }

    fn visible<'p>(&self, parts: &'p [Part]) -> impl Iterator<Item = &'p Part> {
        let groups = self.groups;
        parts.iter().filter(move |part| groups[part.group] && !part.is_hidden)
    }

    fn pose(&self, body: usize) -> Frame<f64> {
        self.workspace.bodies()[body].pose
    }

    fn bodies(&self) -> Bodies<'_> {
        Bodies { motions: self.workspace.bodies(), centers: &self.centers }
    }

    /// Finds the centre of mass of each body together with all bodies on it.
    fn find_centers(&mut self, state: &State<f64>) {
        let motions: &[BodyMotion<f64>] = self.workspace.bodies();
        for ((sum, motion), mass) in self.centers.iter_mut().zip(motions).zip(&state.masses) {
            *sum = (mass.mass, motion.pose.point_to_parent(mass.center) * mass.mass);
        }
        // A parent comes before its children.
        for (number, body) in self.model.bodies().iter().enumerate().skip(1).rev() {
            let (mass, moment) = self.centers[number];
            let parent = &mut self.centers[body.parent];
            parent.0 += mass;
            parent.1 += moment;
        }
        for ((mass, moment), motion) in self.centers.iter_mut().zip(motions) {
            // Without mass, MuJoCo takes the origin of the body.
            *moment = if *mass > 1e-15 { *moment * (1.0 / *mass) } else { motion.pose.position };
        }
    }

    /// The lights that shine, and whether each casts the shadow.
    pub(crate) fn lamps(&self) -> impl Iterator<Item = (Lamp, bool)> {
        let bodies = self.bodies();
        let own = self.lights.iter().enumerate();
        let own =
            own.map(move |(number, light)| (light.lamp(&bodies), self.shadow == Some(number)));
        own.chain(self.has_sun.then(|| (Lamp::sun(), true)))
    }

    /// Fills in everything that a camera at this place has to draw. The lists keep their
    /// memory.
    pub(crate) fn draw(
        &self,
        eye: Vec3<f64>,
        highlights: &[Highlight],
        instances: &mut Vec<[f32; INSTANCE_SIZE]>,
        batches: &mut Batches,
        order: &mut Vec<(f64, usize)>,
    ) {
        let add = |instances: &mut Vec<[f32; INSTANCE_SIZE]>, part: &Part| {
            let Form { size, half_length, radius, .. } = part.form;
            let mut pose = self.pose(part.body) * part.pose;
            let mut mapping = part.mapping;
            if radius.is_infinite() {
                // It goes along with the camera, so that its edge is always far away.
                let seen = pose.point_to_child(eye);
                let along = |size: f64, offset: f64| if size < FAR { 0.0 } else { offset };
                let moved = Vec3::new(along(size.x, seen.x), along(size.y, seen.y), 0.0);
                pose.position = pose.point_to_parent(moved);
                if let Mapping::Flat { scale, offset } = &mut mapping {
                    // The picture stays where it is. Whole pictures do not matter, and
                    // small numbers are exact with 32 bits.
                    offset[0] = (offset[0] + 0.5 * scale[0] / FAR * moved.x) % 1.0;
                    offset[1] = (offset[1] - 0.5 * scale[1] / FAR * moved.y) % 1.0;
                }
            }
            pose.position -= eye;
            let mut look = part.look;
            if matches!(part.owner, Owner::Shape(_)) {
                for highlight in highlights.iter().filter(|it| it.body == part.body) {
                    look = highlighted(part.look, highlight);
                }
            }
            let instance = Instance::new(&pose, size, half_length, &look).with_picture(mapping);
            instances.push(match part.owner {
                Owner::Shape(shape) => instance.with_numbers(part.body, shape).0,
                Owner::Tendon(_) => instance.without_numbers().0,
            });
        };
        let (solid, clear) = self.parts.split_at(self.solid_parts);
        for part in self.visible(solid) {
            let kind = if part.casts_shadow { BatchKind::Solid } else { BatchKind::Shadowless };
            batches.push(Batch::new(part.form.geometry, part.picture, instances.len(), kind));
            add(instances, part);
        }
        order.clear();
        let is_shown = |part: &Part| self.groups[part.group] && !part.is_hidden;
        for (number, part) in clear.iter().enumerate().filter(|(_, part)| is_shown(part)) {
            let center = (self.pose(part.body) * part.pose).position;
            order.push(((center - eye).norm(), number));
        }
        // Equal distances keep the order of the file, so a picture is always the same.
        order.sort_unstable_by(|a, b| b.0.total_cmp(&a.0).then(a.1.cmp(&b.1)));
        for &(_, number) in &*order {
            let part = &clear[number];
            let kind = BatchKind::Clear;
            batches.push(Batch::new(part.form.geometry, part.picture, instances.len(), kind));
            add(instances, part);
        }
    }

    /// The numbers in [`Scene::shapes`] of what can be drawn.
    pub fn shapes(&self) -> impl Iterator<Item = usize> {
        self.parts.iter().filter_map(|part| match part.owner {
            Owner::Shape(shape) => Some(shape),
            Owner::Tendon(_) => None,
        })
    }
}

/// The runs of several views, one after the other.
#[derive(Default)]
pub(crate) struct Batches {
    all: Vec<Batch>,
    /// Where the present view begins.
    start: usize,
}

impl Batches {
    pub fn clear(&mut self) {
        self.all.clear();
        self.start = 0;
    }

    /// Begins another view, and returns the number of its first run.
    pub fn begin(&mut self) -> usize {
        self.start = self.all.len();
        self.start
    }

    pub fn all(&self) -> &[Batch] {
        &self.all
    }

    /// Adds an instance to the last run if it is like it, or begins another.
    pub fn push(&mut self, one: Batch) {
        let last = self.all[self.start..].last_mut();
        match last {
            Some(last) if Batch { first: last.first, count: last.count, ..one } == *last => {
                last.count += 1;
            }
            _ => self.all.push(one),
        }
    }
}

impl Batch {
    /// A run with one instance.
    pub fn new(geometry: usize, picture: usize, at: usize, kind: BatchKind) -> Self {
        // A card has no room for 2^32 instances, which the renderer notices first.
        let first = u32::try_from(at).unwrap_or(u32::MAX);
        Self { geometry, picture, first, count: 1, kind }
    }
}

fn highlighted(mut look: Look, highlight: &Highlight) -> Look {
    let share = highlight.color[3].clamp(0.0, 1.0);
    for (own, other) in look.color.iter_mut().zip(highlight.color).take(3) {
        *own += (other - *own) * share;
    }
    // Also in the shadow.
    look.emission = look.emission.max(0.35 * share);
    look
}

/// Axes of which z points along a vector. A tendon is round, so the others do not matter.
fn along(vector: Vec3<f64>) -> Mat3<f64> {
    let length = vector.norm();
    if length < 1e-12 {
        return Mat3::IDENTITY;
    }
    let z = vector * (1.0 / length);
    // Any vector that is not nearly the same.
    let other = if z.x.abs() < 0.5 { Vec3::new(1.0, 0.0, 0.0) } else { Vec3::new(0.0, 1.0, 0.0) };
    let x = other.cross(z);
    let x = x * (1.0 / x.norm());
    Mat3::from_rows(x, z.cross(x), z).transpose()
}

fn each(a: Vec3<f64>, b: Vec3<f64>, choose: fn(f64, f64) -> f64) -> Vec3<f64> {
    Vec3::new(choose(a.x, b.x), choose(a.y, b.y), choose(a.z, b.z))
}

#[cfg(test)]
mod tests {
    use rustaerial_math::Mat3;

    use super::*;

    #[test]
    fn each_piece_of_a_tendon_gets_the_next_part() {
        let ropes = [2..5, 0..0, 0..2];
        let mut next = NextPart::new(&ropes);
        let all = [0, 0, 1, 2, 2, 2, 3].map(|tendon| next.of(tendon));
        assert_eq!(all, [Some(2), Some(3), None, Some(0), Some(1), None, None]);
    }

    /// Each piece is between its own places, also in the middle and at the end of very many. A
    /// search for the next free part would take minutes here.
    #[test]
    fn very_many_pieces_of_a_tendon_are_all_drawn() {
        const ROUNDS: usize = 100_000;
        let path = "<site site='a'/><site site='b'/>".repeat(ROUNDS);
        let text = format!(
            "<mujoco><worldbody><site name='a' pos='1 0 0'/><site name='b' pos='1 0 2'/>\
             </worldbody><tendon><spatial><site site='b'/><site site='a'/></spatial>\
             <spatial>{path}</spatial></tendon></mujoco>"
        );
        let loaded = rustaerial_format::Loader::new().load_text(&text, "").unwrap();
        let model = Arc::new(loaded.model);
        let mut world = World::new(Arc::clone(&model), &loaded.scene).unwrap();
        world.update(&State::new(&model)).unwrap();
        assert_eq!(world.ropes, [0..2, 2..2 + 2 * ROUNDS]);
        for range in &world.ropes {
            // Each place ends at most one piece, and the first one ends none.
            let (last, others) = world.parts[range.clone()].split_last().unwrap();
            assert!(last.is_hidden);
            for part in others {
                assert!(!part.is_hidden);
                assert!((part.pose.position - Vec3::new(1.0, 0.0, 1.0)).norm() < 1e-12);
                assert!((part.form.half_length - 1.0).abs() < 1e-12);
            }
        }
    }

    /// The file from MuJoCo, made by `tests/data/cameras.py`.
    #[test]
    fn cameras_and_lights_move_as_in_mujoco() {
        let loaded = rustaerial_format::load_file(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/tests/data/cameras.xml"
        ));
        let loaded = loaded.unwrap();
        let model = Arc::new(loaded.model);
        let mut world = World::new(Arc::clone(&model), &loaded.scene).unwrap();
        let mut state = State::new(&model);
        let mut compared = 0;
        for line in include_str!("../tests/data/cameras.txt").lines() {
            let (kind, rest) = line.split_once(' ').unwrap();
            if kind == "#" {
                continue;
            }
            let numbers: Vec<f64> = rest.split(' ').filter_map(|word| word.parse().ok()).collect();
            if kind == "positions" {
                state.positions.copy_from_slice(&numbers);
                world.update(&state).unwrap();
                continue;
            }
            let vector = |at: usize| Vec3::new(numbers[at], numbers[at + 1], numbers[at + 2]);
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "small")]
            let number = numbers[0] as usize;
            let pose = if kind == "camera" {
                world.cameras[number].view.pose(&world.bodies())
            } else {
                world.lights[number].view.pose(&world.bodies())
            };
            let axes = pose.attitude.to_matrix();
            assert!((pose.position - vector(1)).norm() < 1e-9, "{line}\n{pose:?}");
            if kind == "camera" {
                let theirs = Mat3::from_rows(vector(4), vector(7), vector(10));
                let difference = [axes.x - theirs.x, axes.y - theirs.y, axes.z - theirs.z];
                assert!(difference.iter().all(|row| row.norm() < 1e-9), "{line}\n{axes:?}");
            } else {
                let direction = axes * Vec3::new(0.0, 0.0, -1.0);
                assert!((direction - vector(4)).norm() < 1e-9, "{line}\n{direction:?}");
            }
            compared += 1;
        }
        assert_eq!(compared, 4 * (6 + 4));
    }
}
