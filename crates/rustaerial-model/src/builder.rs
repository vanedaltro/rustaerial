use std::collections::HashSet;

use rustaerial_math::{MINIMUM, Quat, Real, Vec3};

use crate::air::{AirModel, AirSpec};
use crate::aircraft::{self, AircraftSpec};
use crate::controller::{self, ControllerSpec};
use crate::model::Id;
use crate::{
    ActuatorSpec, BatterySpec, Body, BuildError, ConstraintOptions, ConvexMesh, DragSpec, Dynamics,
    Element, Ellipsoid, EqualitySpec, FluidCoefficients, FrictionLoss, HeightFieldSpec, Joint,
    JointFrictionLoss, JointKind, JointLimit, Law, Limit, MassProperties, Model, MountSpec,
    Options, PairSpec, Quantity, Range, RotorSpec, SensorSpec, ShapeSpec, TargetSpec, TendonSpec,
    actuator, contact, equality, propulsion, sensor, tendon,
};

/// A step needs up to two numbers for each actuator or tendon that couples the velocities of its
/// joints, times all velocities, and time in proportion to their product with the number of such
/// actuators or tendons. Neither of both can have more than this.
const MAX_COUPLED: usize = 1 << 23;

/// A body that was added to a [`ModelBuilder`].
/// [`Model::body_number`] gives its number in the compiled model.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct BodyHandle(pub(crate) usize);

impl BodyHandle {
    /// The world, which every model has.
    pub const WORLD: Self = Self(0);
}

/// The description of a body.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct BodySpec {
    /// Empty, or a name that no other body has.
    pub name: String,
    /// Its position in the parent when all joints are at their reference.
    pub position: Vec3<f64>,
    /// Its attitude in the parent then. Any length but zero.
    pub attitude: Quat<f64>,
    /// Its mass. See also [`MassProperties::from_tensor`].
    pub mass: MassProperties<f64>,
    /// What connects it to its parent. Without joints it is fixed there. With
    /// several, each acts after the ones before it.
    pub joints: Vec<JointSpec>,
    /// Shapes for the ellipsoid fluid model.
    pub ellipsoids: Vec<EllipsoidSpec>,
}

/// The description of a joint. Angles are in radians.
#[derive(Clone, Debug, PartialEq)]
pub struct JointSpec {
    /// Empty, or a name that no other joint has.
    pub name: String,
    /// What it allows.
    pub kind: JointKind,
    /// The direction in body axes, of any length but zero. Unused by free and
    /// ball joints.
    pub axis: Vec3<f64>,
    /// The fixed point in body coordinates. Unused by free joints.
    pub anchor: Vec3<f64>,
    /// Force per velocity.
    pub damping: f64,
    /// Force per displacement of the spring. Negative values push away.
    pub stiffness: f64,
    /// The position at which the spring of a hinge or slide joint rests. Springs
    /// of free and ball joints rest in the described pose.
    pub spring_reference: f64,
    /// The value that a hinge or slide joint has in the described pose.
    pub reference: f64,
    /// Inertia added to each velocity, such as that of a motor behind a gear.
    pub armature: f64,
    /// The limits of the sum of all actuator forces on it. Unused by free and ball
    /// joints.
    pub actuator_force_range: Option<Range<f64>>,
    /// How far it can move. `None` means without end. Free joints have no limits.
    pub limit: Option<Limit<f64>>,
    /// Dry friction, which holds each of its velocities.
    pub friction_loss: FrictionLoss<f64>,
}

/// A hinge about z, as in MuJoCo.
impl Default for JointSpec {
    fn default() -> Self {
        Self {
            name: String::new(),
            kind: JointKind::Hinge,
            axis: Vec3::new(0.0, 0.0, 1.0),
            anchor: Vec3::ZERO,
            damping: 0.0,
            stiffness: 0.0,
            spring_reference: 0.0,
            reference: 0.0,
            armature: 0.0,
            actuator_force_range: None,
            limit: None,
            friction_loss: FrictionLoss::default(),
        }
    }
}

/// The description of a shape for the ellipsoid fluid model.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct EllipsoidSpec {
    /// Its centre in the body.
    pub position: Vec3<f64>,
    /// Its attitude in the body. Any length but zero.
    pub attitude: Quat<f64>,
    /// Half its length along each of its axes. Above zero.
    pub semi_axes: Vec3<f64>,
    /// The coefficients of the forces.
    pub coefficients: FluidCoefficients<f64>,
}

/// Collects bodies and actuators and compiles them.
///
/// ```
/// use rustaerial_math::Vec3;
/// use rustaerial_model::{
///     BodyHandle, BodySpec, JointKind, JointSpec, MassProperties, ModelBuilder,
/// };
///
/// let mut builder = ModelBuilder::new();
/// let drone = builder.add_body(
///     BodyHandle::WORLD,
///     BodySpec {
///         name: "drone".into(),
///         position: Vec3::new(0.0, 0.0, 1.0),
///         mass: MassProperties {
///             mass: 1.2,
///             principal: Vec3::new(0.01, 0.01, 0.02),
///             ..Default::default()
///         },
///         joints: vec![JointSpec { kind: JointKind::Free, ..Default::default() }],
///         ..Default::default()
///     },
/// );
/// let model = builder.build::<f64>()?;
/// assert_eq!(model.body_number(drone), Some(1));
/// assert_eq!((model.position_count(), model.velocity_count()), (7, 6));
/// # Ok::<(), rustaerial_model::BuildError>(())
/// ```
#[derive(Clone, Debug, Default)]
pub struct ModelBuilder {
    /// The settings of the model.
    pub options: Options<f64>,
    /// Wind that is not the same everywhere, and whether the density follows the altitude.
    pub air: AirSpec,
    bodies: Vec<(BodyHandle, BodySpec)>,
    actuators: Vec<ActuatorSpec>,
    rotors: Vec<RotorSpec>,
    batteries: Vec<BatterySpec>,
    drags: Vec<DragSpec>,
    shapes: Vec<ShapeSpec>,
    pairs: Vec<PairSpec>,
    exclusions: Vec<[BodyHandle; 2]>,
    meshes: Vec<ConvexMesh>,
    height_fields: Vec<HeightFieldSpec>,
    sensors: Vec<SensorSpec>,
    equalities: Vec<EqualitySpec>,
    tendons: Vec<TendonSpec>,
    aircraft: Vec<AircraftSpec>,
    controllers: Vec<ControllerSpec>,
}

impl ModelBuilder {
    /// A builder with an empty world and the default options.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Adds a body. Mistakes are reported by [`build`](Self::build).
    pub fn add_body(&mut self, parent: BodyHandle, body: BodySpec) -> BodyHandle {
        self.bodies.push((parent, body));
        BodyHandle(self.bodies.len())
    }

    /// Adds an actuator, and returns its number in the compiled model.
    /// Mistakes are reported by [`build`](Self::build).
    pub fn add_actuator(&mut self, actuator: ActuatorSpec) -> usize {
        self.actuators.push(actuator);
        self.actuators.len() - 1
    }

    /// Adds a rotor, and returns its number in the compiled model. Its actuator and
    /// battery can be added later. Mistakes are reported by [`build`](Self::build).
    pub fn add_rotor(&mut self, rotor: RotorSpec) -> usize {
        self.rotors.push(rotor);
        self.rotors.len() - 1
    }

    /// Adds a battery, and returns its number in the compiled model. Mistakes are
    /// reported by [`build`](Self::build).
    pub fn add_battery(&mut self, battery: BatterySpec) -> usize {
        self.batteries.push(battery);
        self.batteries.len() - 1
    }

    /// Adds a drag area, and returns its number in the compiled model. Those of one
    /// body add up. Mistakes are reported by [`build`](Self::build).
    pub fn add_drag(&mut self, drag: DragSpec) -> usize {
        self.drags.push(drag);
        self.drags.len() - 1
    }

    /// Adds a shape that can touch others, and returns its number in the compiled model.
    /// Mistakes are reported by [`build`](Self::build).
    pub fn add_shape(&mut self, shape: ShapeSpec) -> usize {
        self.shapes.push(shape);
        self.shapes.len() - 1
    }

    /// Adds two shapes that can touch whatever else is said about them, with their own
    /// values for the contact. Returns the number of the pair, for error messages.
    pub fn add_pair(&mut self, pair: PairSpec) -> usize {
        self.pairs.push(pair);
        self.pairs.len() - 1
    }

    /// Lets no shape of the first body touch one of the second, except for those of
    /// [`add_pair`](Self::add_pair). Returns the number of the exclusion, for error
    /// messages.
    pub fn add_exclusion(&mut self, first: BodyHandle, second: BodyHandle) -> usize {
        self.exclusions.push([first, second]);
        self.exclusions.len() - 1
    }

    /// Adds a mesh for [`Solid::Mesh`](crate::Solid::Mesh), and returns its number.
    /// Several shapes can use it.
    pub fn add_convex_mesh(&mut self, mesh: ConvexMesh) -> usize {
        self.meshes.push(mesh);
        self.meshes.len() - 1
    }

    /// Adds terrain for [`Solid::HeightField`](crate::Solid::HeightField), and returns
    /// its number. Several shapes can use it.
    pub fn add_height_field(&mut self, field: HeightFieldSpec) -> usize {
        self.height_fields.push(field);
        self.height_fields.len() - 1
    }

    /// Adds a sensor, and returns its number in the compiled model. Mistakes are reported
    /// by [`build`](Self::build).
    pub fn add_sensor(&mut self, sensor: SensorSpec) -> usize {
        self.sensors.push(sensor);
        self.sensors.len() - 1
    }

    /// Adds an equality, and returns its number in the compiled model. Mistakes are reported
    /// by [`build`](Self::build).
    pub fn add_equality(&mut self, equality: EqualitySpec) -> usize {
        self.equalities.push(equality);
        self.equalities.len() - 1
    }

    /// The equalities so far.
    #[must_use]
    pub fn equalities(&self) -> &[EqualitySpec] {
        &self.equalities
    }

    /// The equalities so far, to change them.
    pub fn equalities_mut(&mut self) -> &mut [EqualitySpec] {
        &mut self.equalities
    }

    /// Adds a tendon, and returns its number in the compiled model. Mistakes are reported by
    /// [`build`](Self::build).
    pub fn add_tendon(&mut self, tendon: TendonSpec) -> usize {
        self.tendons.push(tendon);
        self.tendons.len() - 1
    }

    /// The tendons so far.
    #[must_use]
    pub fn tendons(&self) -> &[TendonSpec] {
        &self.tendons
    }

    /// The tendons so far, to change them.
    pub fn tendons_mut(&mut self) -> &mut [TendonSpec] {
        &mut self.tendons
    }

    /// Adds an aircraft, and returns its number in the compiled model. Mistakes are
    /// reported by [`build`](Self::build).
    pub fn add_aircraft(&mut self, aircraft: AircraftSpec) -> usize {
        self.aircraft.push(aircraft);
        self.aircraft.len() - 1
    }

    /// The aircraft so far.
    #[must_use]
    pub fn aircraft(&self) -> &[AircraftSpec] {
        &self.aircraft
    }

    /// The aircraft so far, to change them.
    pub fn aircraft_mut(&mut self) -> &mut [AircraftSpec] {
        &mut self.aircraft
    }

    /// Adds a controller, and returns its number in the compiled model. Mistakes are
    /// reported by [`build`](Self::build).
    pub fn add_controller(&mut self, controller: ControllerSpec) -> usize {
        self.controllers.push(controller);
        self.controllers.len() - 1
    }

    /// The controllers so far.
    #[must_use]
    pub fn controllers(&self) -> &[ControllerSpec] {
        &self.controllers
    }

    /// The controllers so far, to change them.
    pub fn controllers_mut(&mut self) -> &mut [ControllerSpec] {
        &mut self.controllers
    }

    /// The sensors so far.
    #[must_use]
    pub fn sensors(&self) -> &[SensorSpec] {
        &self.sensors
    }

    /// The sensors so far, to change them.
    pub fn sensors_mut(&mut self) -> &mut [SensorSpec] {
        &mut self.sensors
    }

    /// Takes all sensors away. A simulation without them is faster.
    pub fn clear_sensors(&mut self) {
        self.sensors.clear();
    }

    /// The shapes so far.
    #[must_use]
    pub fn shapes(&self) -> &[ShapeSpec] {
        &self.shapes
    }

    /// The shapes so far, to change them.
    pub fn shapes_mut(&mut self) -> &mut [ShapeSpec] {
        &mut self.shapes
    }

    /// The explicit pairs so far, to change them.
    pub fn pairs_mut(&mut self) -> &mut [PairSpec] {
        &mut self.pairs
    }

    /// The bodies so far, in the order in which they were added, without the
    /// world.
    pub fn bodies(&self) -> impl ExactSizeIterator<Item = (BodyHandle, &BodySpec)> {
        self.bodies.iter().enumerate().map(|(index, (_, body))| (BodyHandle(index + 1), body))
    }

    /// A body and its parent. `None` for the world.
    pub(crate) fn parent_and_body(&self, body: BodyHandle) -> Option<(BodyHandle, &BodySpec)> {
        self.bodies.get(body.0.checked_sub(1)?).map(|(parent, body)| (*parent, body))
    }

    /// All bodies but the world, each with its parent.
    pub(crate) fn parents_and_bodies(&self) -> impl Iterator<Item = (BodyHandle, &BodySpec)> {
        self.bodies.iter().map(|(parent, body)| (*parent, body))
    }

    /// A body, to change it. `None` for the world.
    pub fn body_mut(&mut self, body: BodyHandle) -> Option<&mut BodySpec> {
        self.bodies.get_mut(body.0.checked_sub(1)?).map(|(_, body)| body)
    }

    /// The actuators so far.
    #[must_use]
    pub fn actuators(&self) -> &[ActuatorSpec] {
        &self.actuators
    }

    /// The actuators so far, to change them.
    pub fn actuators_mut(&mut self) -> &mut [ActuatorSpec] {
        &mut self.actuators
    }

    /// The rotors so far.
    #[must_use]
    pub fn rotors(&self) -> &[RotorSpec] {
        &self.rotors
    }

    /// The rotors so far, to change them.
    pub fn rotors_mut(&mut self) -> &mut [RotorSpec] {
        &mut self.rotors
    }

    /// The batteries so far.
    #[must_use]
    pub fn batteries(&self) -> &[BatterySpec] {
        &self.batteries
    }

    /// The batteries so far, to change them.
    pub fn batteries_mut(&mut self) -> &mut [BatterySpec] {
        &mut self.batteries
    }

    /// The drag areas so far.
    #[must_use]
    pub fn drags(&self) -> &[DragSpec] {
        &self.drags
    }

    /// The drag areas so far, to change them.
    pub fn drags_mut(&mut self) -> &mut [DragSpec] {
        &mut self.drags
    }

    /// Compiles the model for one number type.
    ///
    /// Bodies are put in depth-first order, the children of a body in the order
    /// in which they were added. This is MuJoCo's order.
    ///
    /// # Errors
    ///
    /// Names the first part that is impossible.
    /// [`problems`](Self::problems) gives all of them.
    pub fn build<T: Real>(&self) -> Result<Model<T>, BuildError> {
        match self.problems::<T>().into_iter().next() {
            Some(problem) => Err(problem),
            None => Ok(self.compile()),
        }
    }

    /// Everything that keeps [`build`](Self::build) from working: for each
    /// option set, body, joint, ellipsoid, actuator, rotor, battery, drag area, shape,
    /// pair, exclusion, height field, sensor, tendon, equality, aircraft, controller and part
    /// of the air the first thing that is wrong.
    #[must_use]
    pub fn problems<T: Real>(&self) -> Vec<BuildError> {
        let mut problems = Vec::new();
        problems.extend(check_options::<T>(&self.options).err());
        self.check_bodies::<T>(&mut problems);
        self.check_moving_mass::<T>(&mut problems);
        self.check_actuators::<T>(&mut problems);
        self.check_propulsion::<T>(&mut problems);
        self.check_contact::<T>(&mut problems);
        self.check_sensors::<T>(&mut problems);
        self.check_ties::<T>(&mut problems);
        self.check_aircraft::<T>(&mut problems);
        self.check_controllers(&mut problems);
        let air = self.air.problems::<T>(&self.options).into_iter();
        problems
            .extend(air.map(|(part, problem)| BuildError::new(Element::Air(part), "", problem)));
        problems
    }

    /// The order of the bodies, by the numbers of their handles.
    fn depth_first(&self) -> Vec<usize> {
        let mut children = vec![Vec::new(); self.bodies.len() + 1];
        for (index, (parent, _)) in self.bodies.iter().enumerate() {
            children[parent.0].push(index + 1);
        }
        let mut order = Vec::with_capacity(children.len());
        let mut waiting = vec![0];
        while let Some(body) = waiting.pop() {
            order.push(body);
            waiting.extend(children[body].iter().rev());
        }
        order
    }

    /// The model with only the world in it, and space for everything else.
    fn start<T: Real>(&self) -> Model<T> {
        let o = &self.options;
        Model {
            options: Options {
                timestep: T::from_f64(o.timestep),
                gravity: o.gravity.cast(),
                integrator: o.integrator,
                wind: o.wind.cast(),
                density: T::from_f64(o.density),
                viscosity: T::from_f64(o.viscosity),
                air_density: T::from_f64(o.air_density),
                magnetic_field: o.magnetic_field.cast(),
                place: o.place,
                implicit_damping: o.implicit_damping,
                actuation: o.actuation,
                constraints: o.constraints.cast(),
            },
            bodies: vec![Body {
                parent: 0,
                position: Vec3::ZERO,
                attitude: Quat::IDENTITY,
                mass: MassProperties::default(),
                joints: 0..0,
                positions: 0..0,
                velocities: 0..0,
                ellipsoids: 0..0,
            }],
            joints: Vec::new(),
            ellipsoids: Vec::new(),
            actuators: Vec::with_capacity(self.actuators.len()),
            rotors: Vec::with_capacity(self.rotors.len()),
            curve_points: Vec::new(),
            batteries: Vec::with_capacity(self.batteries.len()),
            drags: Vec::with_capacity(self.drags.len()),
            shapes: Vec::with_capacity(self.shapes.len()),
            shape_pairs: Vec::new(),
            contact_parameters: Vec::new(),
            contact_capacity: 0,
            meshes: Vec::with_capacity(self.meshes.len()),
            mesh_vertices: Vec::new(),
            mesh_triangles: Vec::new(),
            mesh_faces: Vec::new(),
            mesh_corners: Vec::new(),
            height_fields: Vec::with_capacity(self.height_fields.len()),
            heights: Vec::new(),
            limits: Vec::new(),
            friction_losses: Vec::new(),
            zones: Vec::new(),
            sensors: Vec::with_capacity(self.sensors.len()),
            sensor_value_count: 0,
            equalities: Vec::with_capacity(self.equalities.len()),
            tendons: Vec::with_capacity(self.tendons.len()),
            tendon_parts: Vec::new(),
            laws: Vec::new(),
            sensor_memory: Vec::new(),
            aircraft: Vec::with_capacity(self.aircraft.len()),
            controllers: Vec::with_capacity(self.controllers.len()),
            property_start: Vec::new(),
            air: AirModel::empty(),
            reference_positions: Vec::new(),
            spring_positions: Vec::new(),
            velocities: 0,
            controls: 0,
            activations: 0,
            chains: 0,
            body_names: vec!["world".into()],
            joint_names: Vec::new(),
            actuator_names: Vec::with_capacity(self.actuators.len()),
            rotor_names: Vec::with_capacity(self.rotors.len()),
            battery_names: Vec::with_capacity(self.batteries.len()),
            shape_names: Vec::with_capacity(self.shapes.len()),
            sensor_names: Vec::with_capacity(self.sensors.len()),
            equality_names: Vec::with_capacity(self.equalities.len()),
            tendon_names: Vec::with_capacity(self.tendons.len()),
            aircraft_names: Vec::with_capacity(self.aircraft.len()),
            controller_names: Vec::with_capacity(self.controllers.len()),
            numbers: vec![0; self.bodies.len() + 1],
            state_sizes: [0; Quantity::COUNT],
            id: Id::new(),
        }
    }

    fn compile<T: Real>(&self) -> Model<T> {
        let mut model = self.start();
        for handle in self.depth_first().into_iter().skip(1) {
            model.numbers[handle] = model.bodies.len();
            let (parent, spec) = &self.bodies[handle - 1];
            let parent = model.numbers[parent.0];
            add_compiled(&mut model, parent, spec);
        }
        self.tendons.iter().for_each(|spec| tendon::add_tendon(&mut model, spec));
        self.equalities.iter().for_each(|spec| equality::add_equality(&mut model, spec));
        for spec in &self.actuators {
            actuator::add_compiled(&mut model, spec);
        }
        for spec in &self.rotors {
            propulsion::add_rotor(&mut model, spec);
        }
        for spec in &self.batteries {
            propulsion::add_battery(&mut model, spec);
        }
        for spec in &self.drags {
            propulsion::add_drag(&mut model, spec);
        }
        self.compile_contact(&mut model);
        for spec in &self.sensors {
            sensor::add_sensor(&mut model, &self.meshes, spec, self.options.timestep);
        }
        for spec in &self.aircraft {
            // What cannot fit was found by the check.
            if let Ok(spec) = spec.fitting(self.options.timestep) {
                aircraft::add_aircraft(&mut model, &spec);
            }
        }
        for spec in &self.controllers {
            controller::add_controller(&mut model, spec);
        }
        let parts = (&*model.bodies, &*model.rotors, &*model.aircraft);
        model.air = AirModel::new(&self.air, &self.options, parts);
        // Last, because they depend on everything.
        model.state_sizes = Quantity::ALL.map(|quantity| quantity.size(&model));
        model
    }

    fn compile_contact<T: Real>(&self, model: &mut Model<T>) {
        for mesh in &self.meshes {
            contact::compile_mesh(model, mesh);
        }
        for field in &self.height_fields {
            contact::compile_field(model, field);
        }
        for spec in &self.shapes {
            let body = model.numbers[spec.body.0];
            let shape = contact::compile_shape(spec, body, &self.meshes, &self.height_fields);
            model.shapes.push(shape);
            model.shape_names.push(spec.name.clone());
        }
        let exclusions: Vec<_> = self.exclusions.iter().map(|pair| pair.map(|b| b.0)).collect();
        let options = &self.options.constraints;
        let chosen = contact::choose(
            &model.bodies,
            &model.numbers,
            &self.shapes,
            &self.pairs,
            &exclusions,
            options,
        );
        let usual = chosen.most_contacts.min((8 * self.shapes.len()).max(100));
        // Without a pair there is never a contact.
        let asked = options.contact_capacity.filter(|_| !chosen.pairs.is_empty());
        model.contact_capacity = asked.map_or(usual, |most| most.min(chosen.most_contacts));
        model.shape_pairs = chosen.pairs;
        model.contact_parameters =
            chosen.parameters.iter().map(crate::ContactParameters::cast).collect();
    }

    fn check_bodies<T: Real>(&self, problems: &mut Vec<BuildError>) {
        let mut body_names = HashSet::from(["world"]);
        let mut joint_names = HashSet::new();
        let aircraft: HashSet<_> = self.aircraft.iter().map(|aircraft| aircraft.body.0).collect();
        for (index, (parent, body)) in self.bodies.iter().enumerate() {
            let number = index + 1;
            let is_new = body.name.is_empty() || body_names.insert(&body.name);
            let is_aircraft = aircraft.contains(&number);
            let checked = check_body::<T>(body, number, *parent, is_new);
            if let Err(problem) = checked.and_then(|()| check_mass::<T>(&body.mass, is_aircraft)) {
                problems.push(BuildError::new(Element::Body(number), &body.name, problem));
            }
            for (joint, spec) in body.joints.iter().enumerate() {
                let is_new = spec.name.is_empty() || joint_names.insert(&spec.name);
                let checked = if is_new {
                    check_joint::<T>(spec, &body.joints[..joint], *parent)
                } else {
                    Err("another joint has the same name")
                };
                if let Err(problem) = checked {
                    let element = Element::Joint { body: number, joint };
                    problems.push(BuildError::new(element, &spec.name, problem));
                }
            }
            for (ellipsoid, spec) in body.ellipsoids.iter().enumerate() {
                if let Err(problem) = check_ellipsoid::<T>(spec) {
                    let element = Element::Ellipsoid { body: number, ellipsoid };
                    problems.push(BuildError::new(element, &body.name, problem));
                }
            }
        }
    }

    /// A body that moves needs mass, its own or that of a body fixed to it.
    /// Otherwise any force would accelerate it without limit.
    fn check_moving_mass<T: Real>(&self, problems: &mut Vec<BuildError>) {
        let mut has_mass = vec![false; self.bodies.len() + 1];
        let first = problems.len();
        // Children come after their parents, so going backwards collects them.
        for (index, (parent, body)) in self.bodies.iter().enumerate().rev() {
            let number = index + 1;
            let mass = body.mass.cast::<T>();
            let Vec3 { x, y, z } = mass.principal;
            has_mass[number] |= [mass.mass, x, y, z].iter().all(|v| v.to_f64() > MINIMUM);
            let body_has_mass = has_mass[number];
            if body.joints.is_empty() {
                // A wrong parent is reported already.
                if let Some(parent) = has_mass.get_mut(parent.0) {
                    *parent |= body_has_mass;
                }
            } else if !body_has_mass {
                let problem = "a body with joints needs mass and three moments of inertia above \
                               zero, or a body with them fixed to it";
                problems.push(BuildError::new(Element::Body(number), &body.name, problem));
            }
        }
        problems[first..].reverse();
    }

    fn velocity_count(&self) -> usize {
        let joints = self.bodies.iter().flat_map(|(_, body)| &body.joints);
        joints.map(|joint| joint.kind.velocities()).sum()
    }

    fn check_actuators<T: Real>(&self, problems: &mut Vec<BuildError>) {
        let mut names = HashSet::new();
        let velocities = self.velocity_count();
        let mut coupled = 0;
        for (number, spec) in self.actuators.iter().enumerate() {
            let is_new = spec.name.is_empty() || names.insert(&spec.name);
            let checked = if is_new {
                self.check_target(spec).and_then(|()| check_actuator::<T>(spec))
            } else {
                Err("another actuator has the same name")
            };
            let is_coupled = matches!(
                spec.target,
                TargetSpec::Site { reference: Some(_), .. } | TargetSpec::Tendon(_)
            );
            let outputs = if matches!(spec.law, Law::Orientation(_)) { 3 } else { 1 };
            coupled += if is_coupled { outputs * velocities } else { 0 };
            let checked = if is_coupled
                && (MAX_COUPLED..MAX_COUPLED + outputs * velocities).contains(&coupled)
            {
                Err("this model is too large for so many actuators of tendons or between two sites")
            } else {
                checked
            };
            if let Err(problem) = checked {
                problems.push(BuildError::new(Element::Actuator(number), &spec.name, problem));
            }
        }
    }

    fn check_target(&self, spec: &ActuatorSpec) -> Result<(), &'static str> {
        // It has three outputs, which only these can take.
        if matches!(spec.law, Law::Orientation(_)) {
            match &spec.target {
                TargetSpec::Joint { body, joint, .. } => {
                    let kind = self.joint_kind(crate::JointPlace { body: *body, joint: *joint });
                    if kind.is_some_and(|kind| kind != JointKind::Ball) {
                        return Err("only a ball joint can be turned to an attitude");
                    }
                }
                TargetSpec::Site { reference: None, .. } => {
                    return Err("an actuator for the attitude of a site needs 'refsite'");
                }
                TargetSpec::Tendon(_) => return Err("a tendon has no attitude"),
                _ => {}
            }
        }
        let has_own_values = (spec.damping, spec.armature) != (0.0, 0.0);
        match &spec.target {
            TargetSpec::Joint { body, joint, .. } => {
                let index = body.0.checked_sub(1);
                let body = index.and_then(|index| self.bodies.get(index));
                match body.and_then(|(_, body)| body.joints.get(*joint)) {
                    Some(_) => Ok(()),
                    None => Err("there is no such joint"),
                }
            }
            TargetSpec::Tendon(tendon) => match self.tendons.get(*tendon) {
                Some(tendon) if spec.armature != 0.0 && tendon.goes_around() => {
                    Err("a tendon that goes around a shape cannot have armature")
                }
                Some(_) => Ok(()),
                None => Err("there is no such tendon"),
            },
            _ if has_own_values => {
                Err("only an actuator of a joint or tendon can have damping or armature")
            }
            TargetSpec::Body(body) if body.0 > self.bodies.len() => Err("there is no such body"),
            TargetSpec::Body(_) if !matches!(spec.law, Law::Affine) => {
                Err("the pull of adhesion is a gain times a single control value")
            }
            TargetSpec::Nothing | TargetSpec::Body(_) => Ok(()),
            TargetSpec::Site { site, reference } => {
                [site].into_iter().chain(reference).try_for_each(|mount| self.check_mount(mount))
            }
        }
    }

    fn check_aircraft<T: Real>(&self, problems: &mut Vec<BuildError>) {
        let mut names = HashSet::new();
        for (number, spec) in self.aircraft.iter().enumerate() {
            let is_there = (1..=self.bodies.len()).contains(&spec.body.0);
            let checked = if !spec.name.is_empty() && !names.insert(&spec.name) {
                Err("another aircraft has the same name".into())
            } else if !is_there {
                Err("there is no such body".into())
            } else {
                let fitting = spec.fitting(self.options.timestep);
                fitting.and_then(|spec| spec.check::<T>())
            };
            if let Err(problem) = checked {
                problems.push(BuildError::new(Element::Aircraft(number), &spec.name, problem));
            }
        }
    }

    fn check_controllers(&self, problems: &mut Vec<BuildError>) {
        let (mut names, mut bodies) = (HashSet::new(), HashSet::new());
        for (number, spec) in self.controllers.iter().enumerate() {
            let checked = if !spec.name.is_empty() && !names.insert(&spec.name) {
                Err("another controller has the same name".into())
            } else if !bodies.insert(spec.body) {
                Err("this body has a controller already".into())
            } else {
                spec.check(self.parent_and_body(spec.body).map(|(_, body)| body))
            };
            if let Err(problem) = checked {
                problems.push(BuildError::new(Element::Controller(number), &spec.name, problem));
            }
        }
    }

    pub(crate) fn mesh_count(&self) -> usize {
        self.meshes.len()
    }

    /// Whether a body is `root` or hangs on it, directly or not.
    pub(crate) fn is_below(&self, body: BodyHandle, root: BodyHandle) -> bool {
        // Wrong parents are reported elsewhere. A right one has a smaller number.
        let parent = |body: &BodyHandle| {
            let (parent, _) = self.bodies.get(body.0.checked_sub(1)?)?;
            (parent.0 < body.0).then_some(*parent)
        };
        std::iter::successors(Some(body), parent).any(|body| body == root)
    }

    pub(crate) fn check_mount(&self, mount: &MountSpec) -> Result<(), &'static str> {
        if mount.body.0 > self.bodies.len() {
            return Err("there is no such body");
        }
        if !mount.position.is_finite() || !is_attitude(mount.attitude) {
            return Err("its place must be finite, and its attitude not zero");
        }
        Ok(())
    }

    fn check_propulsion<T: Real>(&self, problems: &mut Vec<BuildError>) {
        let mut names = HashSet::new();
        let mut replaced = HashSet::new();
        for (number, spec) in self.rotors.iter().enumerate() {
            let checked = if !spec.name.is_empty() && !names.insert(&spec.name) {
                Err("another rotor has the same name".into())
            } else if spec.place.is_none() && !replaced.insert(spec.actuator) {
                Err("another rotor replaces this actuator already".into())
            } else {
                let place = spec.place.iter().try_for_each(|mount| self.check_mount(mount));
                let actuator = self.actuators.get(spec.actuator);
                place.map_err(String::from).and_then(|()| {
                    propulsion::check_rotor::<T>(spec, actuator, self.batteries.len())
                })
            };
            if let Err(problem) = checked {
                problems.push(BuildError::new(Element::Rotor(number), &spec.name, problem));
            }
        }
        names.clear();
        for (number, spec) in self.batteries.iter().enumerate() {
            let checked = if !spec.name.is_empty() && !names.insert(&spec.name) {
                Err("another battery has the same name")
            } else {
                propulsion::check_battery::<T>(spec)
            };
            if let Err(problem) = checked {
                problems.push(BuildError::new(Element::Battery(number), &spec.name, problem));
            }
        }
        for (number, spec) in self.drags.iter().enumerate() {
            let checked = if spec.body.0 > self.bodies.len() {
                Err("there is no such body")
            } else {
                propulsion::check_drag::<T>(spec)
            };
            if let Err(problem) = checked {
                problems.push(BuildError::new(Element::Drag(number), "", problem));
            }
        }
    }

    /// Checks tendons and equalities.
    fn check_ties<T: Real>(&self, problems: &mut Vec<BuildError>) {
        let mut names = HashSet::new();
        let velocities = self.velocity_count();
        let mut coupled = 0;
        for (number, spec) in self.tendons.iter().enumerate() {
            let checked = if !spec.name.is_empty() && !names.insert(&spec.name) {
                Err("another tendon has the same name")
            } else {
                self.check_tendon::<T>(spec)
            };
            let is_coupled = spec.damping != 0.0 || spec.armature != 0.0;
            coupled += if is_coupled { velocities } else { 0 };
            let checked =
                if is_coupled && (MAX_COUPLED..MAX_COUPLED + velocities).contains(&coupled) {
                    Err("this model is too large for so many tendons with damping or armature")
                } else {
                    checked
                };
            if let Err(problem) = checked {
                problems.push(BuildError::new(Element::Tendon(number), &spec.name, problem));
            }
        }
        names.clear();
        for (number, spec) in self.equalities.iter().enumerate() {
            let checked = if !spec.name.is_empty() && !names.insert(&spec.name) {
                Err("another equality has the same name")
            } else {
                self.check_equality::<T>(spec)
            };
            if let Err(problem) = checked {
                problems.push(BuildError::new(Element::Equality(number), &spec.name, problem));
            }
        }
    }

    fn check_sensors<T: Real>(&self, problems: &mut Vec<BuildError>) {
        let mut names = HashSet::new();
        // A wrong timestep is reported already.
        let usual = Options::<f64>::default().timestep;
        let timestep = Some(self.options.timestep).filter(|&step| step > 0.0 && step.is_finite());
        let timestep = timestep.unwrap_or(usual);
        let first = problems.len();
        for (number, spec) in self.sensors.iter().enumerate() {
            let checked = if !spec.name.is_empty() && !names.insert(&spec.name) {
                Err("another sensor has the same name".into())
            } else {
                sensor::check_target::<T>(self, spec)
                    .and_then(|()| sensor::check_sensor::<T>(spec, timestep))
            };
            if let Err(problem) = checked {
                problems.push(BuildError::new(Element::Sensor(number), &spec.name, problem));
            }
        }
        if problems.len() == first
            && let Err((number, problem)) = sensor::check_sizes_of_all(&self.sensors, timestep)
        {
            let name = &self.sensors[number].name;
            problems.push(BuildError::new(Element::Sensor(number), name, problem));
        }
    }

    /// Whether each body can move, the world first.
    fn moving_bodies(&self) -> Vec<bool> {
        let mut is_moving = vec![false; self.bodies.len() + 1];
        for (index, (parent, body)) in self.bodies.iter().enumerate() {
            // A wrong parent is reported already.
            let is_carried = is_moving.get(parent.0).copied().unwrap_or(false);
            is_moving[index + 1] = is_carried || !body.joints.is_empty();
        }
        is_moving
    }

    /// How many pairs of shapes [`build`](Self::build) looks at, at most, to find those that
    /// can touch. It needs memory for each that it finds.
    #[must_use]
    pub fn tested_pairs(&self) -> usize {
        let moving = self.moving_bodies();
        contact::tested_pairs(&self.shapes, |body| moving.get(body).copied().unwrap_or(false))
    }

    fn check_contact<T: Real>(&self, problems: &mut Vec<BuildError>) {
        /// More would need gigabytes, and minutes to choose the pairs.
        const MOST_PAIRS: usize = 1 << 23;
        let moving = self.moving_bodies();
        let is_moving = |body: usize| moving.get(body).copied().unwrap_or(false);
        for (number, field) in self.height_fields.iter().enumerate() {
            if let Err(problem) = contact::check_field::<T>(field) {
                problems.push(BuildError::new(Element::HeightField(number), "", problem));
            }
        }
        let mut names = HashSet::new();
        for (number, spec) in self.shapes.iter().enumerate() {
            let checked = if !spec.name.is_empty() && !names.insert(&spec.name) {
                Err("another shape has the same name")
            } else if spec.body.0 > self.bodies.len() {
                Err("there is no such body")
            } else {
                let is_moving = is_moving(spec.body.0);
                let (meshes, fields) = (self.meshes.len(), self.height_fields.len());
                contact::check_shape::<T>(spec, is_moving, meshes, fields)
            };
            if let Err(problem) = checked {
                problems.push(BuildError::new(Element::Shape(number), &spec.name, problem));
            }
        }
        names.clear();
        for (number, spec) in self.pairs.iter().enumerate() {
            let checked = if !spec.name.is_empty() && !names.insert(&spec.name) {
                Err("another pair has the same name")
            } else {
                contact::check_pair::<T>(spec, &self.shapes)
            };
            if let Err(problem) = checked {
                problems.push(BuildError::new(Element::Pair(number), &spec.name, problem));
            }
        }
        for (number, pair) in self.exclusions.iter().enumerate() {
            let pair = pair.map(|body| body.0);
            if let Err(problem) = contact::check_exclusion(pair, self.bodies.len()) {
                problems.push(BuildError::new(Element::Exclusion(number), "", problem));
            }
        }
        if contact::tested_pairs(&self.shapes, is_moving) > MOST_PAIRS {
            let problem = "too many shapes can touch each other; give 0 as collision type and \
                           affinity to those that need not";
            problems.push(BuildError::new(Element::Options, "", problem));
        }
    }
}

fn add_compiled<T: Real>(model: &mut Model<T>, parent: usize, spec: &BodySpec) {
    let ConstraintOptions { limits: has_limits, friction_loss: has_friction_loss, .. } =
        model.options.constraints;
    let body = model.bodies.len();
    let starts = (
        model.joints.len(),
        model.reference_positions.len(),
        model.velocities,
        model.ellipsoids.len(),
    );
    let attitude = spec.attitude.normalized();
    for joint in &spec.joints {
        let axis = joint.axis * (1.0 / joint.axis.norm());
        let number = model.joints.len();
        if let Some(limit) = joint.limit.filter(|_| has_limits) {
            model.limits.push(JointLimit { joint: number, limit: limit.cast() });
        }
        if has_friction_loss && joint.friction_loss.force > 0.0 {
            let loss = joint.friction_loss.cast();
            model.friction_losses.push(JointFrictionLoss { joint: number, loss });
        }
        let is_free = joint.kind == JointKind::Free;
        model.joints.push(Joint {
            kind: joint.kind,
            body,
            position: model.reference_positions.len(),
            velocity: model.velocities,
            axis: axis.cast(),
            anchor: if is_free { Vec3::ZERO } else { joint.anchor.cast() },
            damping: T::from_f64(joint.damping),
            stiffness: T::from_f64(joint.stiffness),
            armature: T::from_f64(joint.armature),
            actuator_force_range: joint
                .actuator_force_range
                .filter(|_| joint.kind.velocities() == 1)
                .map(Range::cast),
        });
        model.joint_names.push(joint.name.clone());
        model.velocities += joint.kind.velocities();
        let (reference, spring) = match joint.kind {
            JointKind::Free => {
                let pose = [&spec.position.to_array()[..], &attitude.to_array()].concat();
                (pose.clone(), pose)
            }
            JointKind::Ball => {
                let rest = Quat::IDENTITY.to_array().to_vec();
                (rest.clone(), rest)
            }
            JointKind::Hinge | JointKind::Slide => {
                (vec![joint.reference], vec![joint.spring_reference])
            }
        };
        model.reference_positions.extend(reference.into_iter().map(T::from_f64));
        model.spring_positions.extend(spring.into_iter().map(T::from_f64));
    }
    for shape in &spec.ellipsoids {
        let c = shape.coefficients;
        model.ellipsoids.push(Ellipsoid {
            body,
            position: shape.position.cast(),
            attitude: shape.attitude.normalized().cast(),
            semi_axes: shape.semi_axes.cast(),
            coefficients: FluidCoefficients {
                blunt_drag: T::from_f64(c.blunt_drag),
                slender_drag: T::from_f64(c.slender_drag),
                angular_drag: T::from_f64(c.angular_drag),
                kutta_lift: T::from_f64(c.kutta_lift),
                magnus_lift: T::from_f64(c.magnus_lift),
            },
        });
    }
    let mass = MassProperties { attitude: spec.mass.attitude.normalized(), ..spec.mass };
    model.body_names.push(spec.name.clone());
    model.bodies.push(Body {
        parent,
        position: spec.position.cast(),
        attitude: attitude.cast(),
        mass: mass.cast(),
        joints: starts.0..model.joints.len(),
        positions: starts.1..model.reference_positions.len(),
        velocities: starts.2..model.velocities,
        ellipsoids: starts.3..model.ellipsoids.len(),
    });
}

/// Whether every value is finite, also after rounding to `T`.
pub(crate) fn fits<T: Real>(values: &[f64]) -> bool {
    values.iter().all(|&value| T::from_f64(value).is_finite())
}

/// Whether every value also is zero or more.
pub(crate) fn fits_and_not_negative<T: Real>(values: &[f64]) -> bool {
    fits::<T>(values) && values.iter().all(|&value| value >= 0.0)
}

pub(crate) fn is_attitude(attitude: Quat<f64>) -> bool {
    let norm = attitude.norm();
    norm.is_finite() && norm > MINIMUM
}

fn check_options<T: Real>(options: &Options<f64>) -> Result<(), BuildError> {
    let Options { timestep, gravity, wind, density, viscosity, air_density, .. } = options;
    let magnetic = options.magnetic_field.to_array();
    let problem = if !fits::<T>(&[*timestep]) || T::from_f64(*timestep) <= T::ZERO {
        "timestep must be finite and above zero"
    } else if !fits::<T>(&gravity.to_array()) || !fits::<T>(&wind.to_array()) {
        "gravity and wind must be finite"
    } else if !fits_and_not_negative::<T>(&[*density, *viscosity, *air_density]) {
        "density and viscosity must be finite and not negative"
    } else if !fits::<T>(&magnetic) || magnetic.iter().any(|value| value.abs() > 1e12) {
        "the magnetic field must be finite and at most 1e12"
    } else if let Err(problem) = options.place.map_or(Ok(()), |place| place.check()) {
        problem
    } else if let Err(problem) = contact::check_options::<T>(&options.constraints) {
        problem
    } else {
        return Ok(());
    };
    Err(BuildError::new(Element::Options, "", problem))
}

/// Checks a body without its joints and shapes.
fn check_body<T: Real>(
    body: &BodySpec,
    number: usize,
    parent: BodyHandle,
    is_new: bool,
) -> Result<(), String> {
    if parent.0 >= number {
        return Err("its parent was not added to this builder before it".into());
    }
    if !is_new {
        return Err("another body has the same name".into());
    }
    if !fits::<T>(&body.position.to_array()) {
        return Err("position must be finite".into());
    }
    if !is_attitude(body.attitude) {
        return Err("attitude must be finite and not zero".into());
    }
    Ok(())
}

fn check_mass<T: Real>(mass: &MassProperties<f64>, is_aircraft: bool) -> Result<(), String> {
    let other = mass.cast::<T>();
    let checked = if is_aircraft {
        mass.check_estimate().and(other.check_estimate())
    } else {
        mass.check().and(other.check())
    };
    checked.map_err(|problem| problem.to_string())
}

/// Checks a joint, given the joints of the same body `before` it. The rules for
/// combinations are MuJoCo's.
fn check_joint<T: Real>(
    joint: &JointSpec,
    before: &[JointSpec],
    parent: BodyHandle,
) -> Result<(), &'static str> {
    // Each joint has one or more velocities. Without this, thousands of joints
    // in one body would each look at all the others.
    let before = &before[..before.len().min(6)];
    let velocities: usize = before.iter().chain([joint]).map(|j| j.kind.velocities()).sum();
    let turns = matches!(joint.kind, JointKind::Ball | JointKind::Hinge);
    if joint.kind == JointKind::Free && parent != BodyHandle::WORLD {
        return Err("a free joint is only possible for a body directly in the world");
    }
    if velocities > 6 {
        return Err("the joints of this body have more than 6 velocities up to here");
    }
    if turns && before.iter().any(|other| other.kind == JointKind::Ball) {
        return Err("no ball or hinge joint can follow a ball joint in the same body");
    }
    if matches!(joint.kind, JointKind::Hinge | JointKind::Slide) {
        let length = joint.axis.norm();
        if !length.is_finite() || length <= MINIMUM {
            return Err("axis must be finite and not zero");
        }
    }
    if !fits::<T>(&joint.anchor.to_array()) {
        return Err("anchor must be finite");
    }
    if !fits::<T>(&[joint.stiffness, joint.spring_reference, joint.reference]) {
        return Err("stiffness and references must be finite");
    }
    if !fits_and_not_negative::<T>(&[joint.damping, joint.armature]) {
        return Err("damping and armature must be finite and not negative");
    }
    if joint.actuator_force_range.is_some_and(|range| !is_range::<T>(range)) {
        return Err("the range of actuator forces must go from a smaller to a larger number");
    }
    if let Some(limit) = &joint.limit {
        contact::check_limit::<T>(limit, joint.kind)?;
    }
    contact::check_friction_loss::<T>(&joint.friction_loss)
}

fn is_range<T: Real>(range: Range<f64>) -> bool {
    let Range { lower, upper } = range.cast::<T>();
    lower < upper
}

fn check_ellipsoid<T: Real>(shape: &EllipsoidSpec) -> Result<(), &'static str> {
    let c = &shape.coefficients;
    let coefficients = [c.blunt_drag, c.slender_drag, c.angular_drag, c.kutta_lift, c.magnus_lift];
    let axes = shape.semi_axes.to_array();
    if !fits::<T>(&shape.position.to_array()) {
        return Err("position must be finite");
    }
    if !is_attitude(shape.attitude) {
        return Err("attitude must be finite and not zero");
    }
    if !fits::<T>(&axes) || axes.iter().any(|&axis| axis <= MINIMUM) {
        return Err("semi-axes must be finite and above zero");
    }
    if !fits_and_not_negative::<T>(&coefficients) {
        return Err("coefficients must be finite and not negative");
    }
    Ok(())
}

/// Checks an actuator without its target.
fn check_actuator<T: Real>(spec: &ActuatorSpec) -> Result<(), &'static str> {
    let time = match spec.dynamics {
        Dynamics::None | Dynamics::Integrator => 0.0,
        Dynamics::Filter(time) | Dynamics::ExactFilter(time) => time,
    };
    let own = [spec.damping, spec.armature, time];
    let square = spec.gear[0] * spec.gear[0];
    if ![&spec.gear[..], &spec.gain, &spec.bias].into_iter().all(fits::<T>) {
        return Err("gear, gain and bias must be finite");
    }
    if !fits_and_not_negative::<T>(&own) || !fits::<T>(&own.map(|value| value * square)) {
        return Err("damping, armature and time constant must be finite and not negative");
    }
    let ranges = [spec.control_range, spec.force_range, spec.activation_range];
    if !ranges.into_iter().flatten().all(is_range::<T>) {
        return Err("a range must go from a smaller to a larger number");
    }
    if let Law::Pid(pid) = &spec.law {
        let ranges = [pid.velocity_range, pid.input_force_range];
        if !ranges.into_iter().flatten().all(is_range::<T>) {
            return Err("a range must go from a smaller to a larger number");
        }
    }
    spec.law.check::<T>()
}
