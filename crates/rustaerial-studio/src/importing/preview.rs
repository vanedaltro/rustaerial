//! What the 3D view shows during an import: every part, and what was found or marked.

use std::f64::consts::TAU;
use std::sync::Arc;

use rustaerial_cad::{Assembly, Plan, Role, Settings, Spin};
use rustaerial_math::{Frame, Quat, Vec3};
use rustaerial_model::scene::{Mesh, Scene, Shape, ShapeKind};
use rustaerial_model::{
    BodyHandle, BodySpec, JointKind, JointSpec, MassProperties, Model, ModelBuilder,
};
use rustaerial_render::{Arrow, Axes, Camera, GROUPS, Highlight, Overlay, Point, Rgba, Trail};
use rustaerial_session::SessionError;

use super::Thing;
use crate::drawing::Still;
use crate::pick::pick;

type Vector = Vec3<f64>;

/// What somebody agreed with.
const AGREED: Rgba = [0.02, 0.58, 0.64, 1.0];
/// What is only a guess.
const GUESS: Rgba = [0.93, 0.55, 0.05, 1.0];
/// What is chosen: a thing, and a part with how strong the colour is.
const CHOSEN: Rgba = [0.15, 0.45, 1.0, 1.0];
const CHOSEN_PART: Rgba = [0.15, 0.55, 1.0, 0.45];
/// What gets not into the model.
const LEFT_OUT: Rgba = [0.75, 0.75, 0.75, 0.9];
const CENTER: Rgba = [0.98, 0.82, 0.10, 1.0];

/// The parts of a file as bodies that can be drawn and clicked.
#[derive(Debug)]
pub(super) struct Preview {
    pub model: Arc<Model<f64>>,
    pub scene: Scene,
    /// The body of each part, or 0 for one that shows nothing.
    bodies: Vec<usize>,
}

impl Preview {
    pub fn new(assembly: &Assembly) -> Result<Self, SessionError> {
        let mut builder = ModelBuilder::new();
        // It turns with all parts on it when somebody says where up is. Nobody simulates it.
        let point = MassProperties { mass: 1.0, principal: Vec3::splat(1.0), ..Default::default() };
        let whole = builder.add_body(
            BodyHandle::WORLD,
            BodySpec {
                mass: point,
                joints: vec![JointSpec { kind: JointKind::Free, ..Default::default() }],
                ..Default::default()
            },
        );
        // Copies share a mesh.
        let mut meshes: Vec<Option<usize>> = Vec::new();
        let mut scene = Scene { name: assembly.file.clone(), ..Scene::default() };
        for shape in &assembly.shapes {
            let surface = shape.surface.as_ref().filter(|surface| !surface.triangles.is_empty());
            meshes.push(surface.map(|surface| {
                scene.meshes.push(Mesh {
                    vertices: surface.points.iter().map(|point| point.cast()).collect(),
                    triangles: surface.triangles.clone(),
                    ..Mesh::default()
                });
                scene.meshes.len() - 1
            }));
        }
        let mut handles = Vec::new();
        for (index, part) in assembly.parts.iter().enumerate() {
            let mesh = part.shape.and_then(|shape| *meshes.get(shape)?);
            handles.push(mesh.map(|mesh| {
                let body = builder.add_body(
                    whole,
                    BodySpec {
                        position: part.frame.position,
                        attitude: Quat::from_matrix(part.frame.rotation),
                        ..Default::default()
                    },
                );
                let color = assembly.shape_of(index).and_then(|shape| shape.color);
                let [red, green, blue] = color.unwrap_or([0.6; 3]);
                (body, mesh, [red, green, blue, 1.0])
            }));
        }
        let model = builder.build::<f64>();
        let model = model.map_err(|error| SessionError::Engine(error.to_string()))?;
        let mut bodies = Vec::new();
        for handle in handles {
            let Some((body, mesh, color)) = handle else {
                bodies.push(0);
                continue;
            };
            let body = model.body_number(body).unwrap_or(0);
            scene.shapes.push(Shape {
                name: String::new(),
                body,
                position: Vec3::ZERO,
                attitude: Quat::IDENTITY,
                kind: ShapeKind::Mesh { mesh },
                color,
                material: None,
                group: 0,
                collision_type: 0,
                collision_affinity: 0,
                casts_shadow: true,
            });
            bodies.push(body);
        }
        scene.joint_limits = vec![None; model.joints().len()];
        Ok(Self { model: Arc::new(model), scene, bodies })
    }

    /// The part at a place of the picture.
    pub fn pick(
        &self,
        assembly: &Assembly,
        pose: &Frame<f64>,
        camera: &Camera,
        size: [u32; 2],
        at: [f64; 2],
    ) -> Option<usize> {
        let mut frames = vec![Frame::IDENTITY; self.model.bodies().len()];
        for (part, body) in assembly.parts.iter().zip(&self.bodies) {
            frames[*body] = *pose * part.frame;
        }
        let body = pick(&self.scene, &frames, [true; GROUPS], camera, at, size)?;
        self.bodies.iter().position(|own| *own == body && body > 0)
    }
}

/// What is looked at.
pub(super) struct Look<'l> {
    pub assembly: &'l Assembly,
    pub settings: &'l Settings,
    pub plan: Option<&'l Plan>,
    pub part: Option<usize>,
    pub thing: Option<Thing>,
    /// About how large everything is.
    pub radius: f64,
}

impl Look<'_> {
    /// Everything on top of the parts, in the axes of the vehicle.
    pub fn still(&self, preview: &Preview) -> Still {
        let pose = pose(self.settings);
        let mut overlay = Overlay::new();
        self.parts(preview, &mut overlay);
        let axes = Axes { pose: Frame::IDENTITY, length: 0.4 * self.radius, is_on_top: true };
        overlay.axes.push(axes);
        for (index, own) in self.settings.rotors.iter().enumerate() {
            let color = self.color(Thing::Rotor(index), own.confirmed);
            let place = pose.point_to_parent(Vec3::from_array(own.position));
            if let Some(axis) = direction(&pose, own.axis) {
                show_rotor(place, axis, own.diameter, own.spin, color, &mut overlay);
            }
        }
        let width = 0.025 * self.radius;
        for (index, own) in self.settings.joints.iter().enumerate() {
            let color = self.color(Thing::Joint(index), own.confirmed);
            let place = pose.point_to_parent(Vec3::from_array(own.position));
            if let Some(axis) = direction(&pose, own.axis) {
                let way = axis * (0.3 * self.radius);
                overlay.arrows.push(Arrow { from: place - way, to: place + way, width, color });
            }
            overlay.points.push(Point { position: place, width: 10.0, color, is_on_top: true });
        }
        for (index, own) in self.settings.sensors.iter().enumerate() {
            let color = self.color(Thing::Sensor(index), own.confirmed);
            let place = pose.point_to_parent(Vec3::from_array(own.position));
            overlay.points.push(Point { position: place, width: 12.0, color, is_on_top: true });
            if let Some(axis) = own.axis.and_then(|axis| direction(&pose, axis)) {
                let to = place + axis * (0.3 * self.radius);
                overlay.arrows.push(Arrow { from: place, to, width, color });
            }
        }
        if let Some(plan) = self.plan {
            let (position, color) = (plan.center(), CENTER);
            overlay.points.push(Point { position, width: 13.0, color, is_on_top: true });
        }
        Still { pose, overlay }
    }

    fn parts(&self, preview: &Preview, overlay: &mut Overlay) {
        let Self { assembly, settings, part, .. } = self;
        let ignored = settings.parts.iter();
        let ignored = ignored.filter(|own| own.confirmed && own.role == Some(Role::Ignore));
        let ignored: Vec<usize> = ignored.filter_map(|own| assembly.find(&own.path)).collect();
        for (index, body) in preview.bodies.iter().enumerate().filter(|(_, body)| **body > 0) {
            // The last one counts.
            if ignored.iter().any(|own| assembly.is_within(index, *own)) {
                overlay.highlights.push(Highlight { body: *body, color: LEFT_OUT });
            }
            if part.is_some_and(|part| assembly.is_within(index, part)) {
                overlay.highlights.push(Highlight { body: *body, color: CHOSEN_PART });
            }
        }
    }

    fn color(&self, thing: Thing, is_confirmed: bool) -> Rgba {
        match (self.thing == Some(thing), is_confirmed) {
            (true, _) => CHOSEN,
            (_, true) => AGREED,
            _ => GUESS,
        }
    }
}

/// Where the axes of the file are in those of the vehicle.
pub(super) fn pose(settings: &Settings) -> Frame<f64> {
    // Up and front on one line are refused before.
    settings.axes.unwrap_or_default().frame().unwrap_or(Frame::IDENTITY)
}

/// An axis of the file, seen from the vehicle. `None` while somebody types it.
fn direction(pose: &Frame<f64>, axis: [f64; 3]) -> Option<Vector> {
    let axis = Vec3::from_array(axis);
    let length = axis.norm();
    (length > 0.0 && length.is_finite()).then(|| pose.rotation * axis * (1.0 / length))
}

/// The circle that the blades reach with a tip that shows which way it turns, and its thrust.
fn show_rotor(
    center: Vector,
    axis: Vector,
    diameter: f64,
    spin: Spin,
    color: Rgba,
    overlay: &mut Overlay,
) {
    if !(diameter > 0.0 && diameter.is_finite()) {
        return;
    }
    let side = if axis.x.abs() < 0.9 { Vec3::new(1.0, 0.0, 0.0) } else { Vec3::new(0.0, 1.0, 0.0) };
    let side = side - axis * axis.dot(side);
    let side = side * (0.5 * diameter / side.norm());
    let forward = axis.cross(side);
    let at = |angle: f64| center + side * angle.cos() + forward * angle.sin();
    let points = (0..=64).map(|step| at(TAU * f64::from(step) / 64.0)).collect();
    overlay.trails.push(Trail { points, width: 4.0, color, oldest_color: color });
    let width = 0.04 * diameter;
    let turn = if spin == Spin::Ccw { 0.35 } else { -0.35 };
    for from in [0.0, 0.5 * TAU] {
        overlay.arrows.push(Arrow { from: at(from), to: at(from + turn), width, color });
    }
    overlay.arrows.push(Arrow { from: center, to: center + axis * (0.6 * diameter), width, color });
}
