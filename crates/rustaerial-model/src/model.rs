use std::borrow::Cow;
use std::ops;
use std::sync::atomic::{AtomicU64, Ordering};

use rustaerial_math::{Quat, Real, SpatialMotion, Vec3};

use crate::air::AirModel;
use crate::aircraft::Aircraft;
use crate::controller::Controller;
use crate::state::Sizes;
use crate::{
    Actuator, Battery, ConstraintOptions, ContactMode, ContactParameters, ConvexPart, CurvePoint,
    Drag, Equality, HeightField, JointFrictionLoss, JointLimit, Law, MassProperties, MeshFace,
    Place, Range, Rotor, Sensor, Shape, ShapePair, Tendon, TendonPart,
};

/// How a step is made.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Integrator {
    /// Semi-implicit Euler, as MuJoCo's `Euler`: first the velocity, then the
    /// position with the new velocity. Joint damping is implicit.
    #[default]
    Euler,
    /// The classical Runge-Kutta method of fourth order, as MuJoCo's `RK4`.
    /// Attitudes use the extension of H. Munthe-Kaas to rotations, without which
    /// they would only be of second order.
    RungeKutta4,
    /// Euler, but implicit in velocity for joint damping and for the derivatives
    /// that force stages give, of which only the symmetric part counts. Coriolis
    /// forces stay explicit. A free body with nothing jointed to it is an
    /// exception: it uses the whole derivative, and that of its gyroscopic
    /// forces. This is MuJoCo's `implicitfast`, not its `implicit`.
    ImplicitFast,
}

/// Settings of the whole model. The defaults are MuJoCo's.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Options<T> {
    /// The length of a step in seconds.
    pub timestep: T,
    /// The acceleration of gravity in world axes.
    pub gravity: Vec3<T>,
    /// How a step is made.
    pub integrator: Integrator,
    /// The velocity of the air in world axes.
    pub wind: Vec3<T>,
    /// The density of the air for the simple fluid models, in kg/m^3. Zero turns
    /// it off.
    pub density: T,
    /// The viscosity of the air for the simple fluid models, in Pa s. Zero turns
    /// it off.
    pub viscosity: T,
    /// The density of the air for rotors and drag areas, in kg/m^3. It is separate,
    /// because in MuJoCo no `density` only means no simple fluid models: drones fly
    /// in such files. The default is that of the standard atmosphere at sea level.
    pub air_density: T,
    /// The magnetic field in world axes, for a model without a [`Place`] that has a year.
    /// Its unit is that of the readings; MuJoCo's default is `0 -0.5 0`.
    pub magnetic_field: Vec3<T>,
    /// Where on Earth the model is, and when.
    pub place: Option<Place>,
    /// Whether [`Integrator::Euler`] treats joint damping as implicit. MuJoCo's
    /// `eulerdamp`.
    pub implicit_damping: bool,
    /// Whether actuators do anything. If not, their forces are zero, and their
    /// activations stay as they are, even outside of their range. MuJoCo's
    /// `actuation`.
    pub actuation: bool,
    /// The settings for contacts, joint limits and friction loss.
    pub constraints: ConstraintOptions<T>,
}

impl<T: Real> Default for Options<T> {
    fn default() -> Self {
        Self {
            timestep: T::from_f64(0.002),
            gravity: Vec3::new(T::ZERO, T::ZERO, T::from_f64(-9.81)),
            integrator: Integrator::default(),
            wind: Vec3::ZERO,
            density: T::ZERO,
            viscosity: T::ZERO,
            air_density: T::from_f64(1.225),
            magnetic_field: Vec3::new(T::ZERO, T::from_f64(-0.5), T::ZERO),
            place: None,
            implicit_damping: true,
            actuation: true,
            constraints: ConstraintOptions::default(),
        }
    }
}

/// What a joint allows.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum JointKind {
    /// Any motion. Only for bodies directly in the world.
    Free,
    /// Any rotation about the anchor.
    Ball,
    /// Rotation about the axis through the anchor.
    #[default]
    Hinge,
    /// Translation along the axis.
    Slide,
}

impl JointKind {
    /// How many numbers its position has.
    #[inline]
    #[must_use]
    pub const fn positions(self) -> usize {
        match self {
            Self::Free => 7,
            Self::Ball => 4,
            Self::Hinge | Self::Slide => 1,
        }
    }

    /// How many numbers its velocity has.
    #[inline]
    #[must_use]
    pub const fn velocities(self) -> usize {
        match self {
            Self::Free => 6,
            Self::Ball => 3,
            Self::Hinge | Self::Slide => 1,
        }
    }
}

/// A compiled body.
#[derive(Clone, Debug, PartialEq)]
pub struct Body<T> {
    /// The number of its parent, which is always smaller. The world is its own.
    pub parent: usize,
    /// Its position in the parent when all joints are at their reference.
    pub position: Vec3<T>,
    /// Its attitude in the parent then. Length one.
    pub attitude: Quat<T>,
    /// Its mass at the start. The mass now is in the [`State`](crate::State).
    pub mass: MassProperties<T>,
    /// Its joints in [`Model::joints`], in the order in which they act.
    pub joints: ops::Range<usize>,
    /// Its part of the positions.
    pub positions: ops::Range<usize>,
    /// Its part of the velocities.
    pub velocities: ops::Range<usize>,
    /// Its ellipsoids in [`Model::ellipsoids`].
    pub ellipsoids: ops::Range<usize>,
}

/// A compiled joint between a body and its parent.
///
/// The joints of a body act one after the other. Axis and anchor are fixed in
/// the body, so they move with the joints before this one.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Joint<T> {
    /// What it allows.
    pub kind: JointKind,
    /// The body that it moves.
    pub body: usize,
    /// Its first position.
    pub position: usize,
    /// Its first velocity.
    pub velocity: usize,
    /// The direction, in body axes. Length one. Unused by free and ball joints.
    pub axis: Vec3<T>,
    /// The fixed point, in body coordinates. Zero for a free joint.
    pub anchor: Vec3<T>,
    /// Force per velocity, for each of its velocities.
    pub damping: T,
    /// Force per displacement from [`Model::spring_positions`].
    pub stiffness: T,
    /// Inertia added to each of its velocities, such as a motor's.
    pub armature: T,
    /// The limits of the sum of all actuator forces on it. Only for hinge and
    /// slide joints.
    pub actuator_force_range: Option<Range<T>>,
}

impl<T: Real> Joint<T> {
    /// The motion, in body axes at the body origin, for a unit velocity of a
    /// hinge or slide joint. Zero for the other kinds.
    #[inline]
    #[must_use]
    pub fn subspace(&self) -> SpatialMotion<T> {
        match self.kind {
            JointKind::Hinge => SpatialMotion::new(self.axis, self.anchor.cross(self.axis)),
            JointKind::Slide => SpatialMotion::new(Vec3::ZERO, self.axis),
            JointKind::Free | JointKind::Ball => SpatialMotion::ZERO,
        }
    }
}

/// The coefficients of MuJoCo's ellipsoid fluid model. The defaults are
/// MuJoCo's (`fluidcoef`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FluidCoefficients<T> {
    /// Drag of a blunt body.
    pub blunt_drag: T,
    /// Drag of a slender body.
    pub slender_drag: T,
    /// Drag against turning.
    pub angular_drag: T,
    /// Lift of a surface at an angle to the flow.
    pub kutta_lift: T,
    /// Lift of a turning body.
    pub magnus_lift: T,
}

impl<T: Real> Default for FluidCoefficients<T> {
    fn default() -> Self {
        let n = T::from_f64;
        Self {
            blunt_drag: n(0.5),
            slender_drag: n(0.25),
            angular_drag: n(1.5),
            kutta_lift: n(1.0),
            magnus_lift: n(1.0),
        }
    }
}

/// A shape for the ellipsoid fluid model. A body that has one does not use the
/// inertia-box model.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ellipsoid<T> {
    /// The body that it is fixed to.
    pub body: usize,
    /// Its centre in the body.
    pub position: Vec3<T>,
    /// Turns its axes into body axes. Length one.
    pub attitude: Quat<T>,
    /// Half its length along each of its axes.
    pub semi_axes: Vec3<T>,
    /// The coefficients of the forces.
    pub coefficients: FluidCoefficients<T>,
}

/// A compiled model: flat lists that refer to each other by number. It never
/// changes. Made by [`ModelBuilder::build`](crate::ModelBuilder::build).
#[derive(Clone, Debug, PartialEq)]
pub struct Model<T> {
    pub(crate) options: Options<T>,
    pub(crate) bodies: Vec<Body<T>>,
    pub(crate) joints: Vec<Joint<T>>,
    pub(crate) ellipsoids: Vec<Ellipsoid<T>>,
    pub(crate) actuators: Vec<Actuator<T>>,
    pub(crate) rotors: Vec<Rotor<T>>,
    pub(crate) curve_points: Vec<CurvePoint<T>>,
    pub(crate) batteries: Vec<Battery<T>>,
    pub(crate) drags: Vec<Drag<T>>,
    pub(crate) shapes: Vec<Shape<T>>,
    pub(crate) shape_pairs: Vec<ShapePair>,
    pub(crate) contact_parameters: Vec<ContactParameters<T>>,
    pub(crate) contact_capacity: usize,
    pub(crate) meshes: Vec<ConvexPart>,
    pub(crate) mesh_vertices: Vec<Vec3<T>>,
    pub(crate) mesh_triangles: Vec<[u32; 3]>,
    pub(crate) mesh_faces: Vec<MeshFace<T>>,
    pub(crate) mesh_corners: Vec<u32>,
    pub(crate) height_fields: Vec<HeightField<T>>,
    pub(crate) heights: Vec<T>,
    pub(crate) limits: Vec<JointLimit<T>>,
    pub(crate) friction_losses: Vec<JointFrictionLoss<T>>,
    pub(crate) zones: Vec<Shape<T>>,
    pub(crate) sensors: Vec<Sensor<T>>,
    pub(crate) sensor_value_count: usize,
    pub(crate) equalities: Vec<Equality<T>>,
    pub(crate) tendons: Vec<Tendon<T>>,
    pub(crate) tendon_parts: Vec<TendonPart<T>>,
    pub(crate) laws: Vec<Law<T>>,
    pub(crate) sensor_memory: Vec<T>,
    pub(crate) aircraft: Vec<Aircraft<T>>,
    /// What [`State::properties`](crate::State::properties) is at the start.
    pub(crate) property_start: Vec<T>,
    pub(crate) controllers: Vec<Controller>,
    pub(crate) air: AirModel<T>,
    pub(crate) reference_positions: Vec<T>,
    pub(crate) spring_positions: Vec<T>,
    pub(crate) velocities: usize,
    pub(crate) controls: usize,
    pub(crate) activations: usize,
    /// How many actuators have [`Coupling::Chain`](crate::Coupling::Chain).
    pub(crate) chains: usize,
    pub(crate) body_names: Vec<String>,
    pub(crate) joint_names: Vec<String>,
    pub(crate) actuator_names: Vec<String>,
    pub(crate) rotor_names: Vec<String>,
    pub(crate) battery_names: Vec<String>,
    pub(crate) shape_names: Vec<String>,
    pub(crate) sensor_names: Vec<String>,
    pub(crate) equality_names: Vec<String>,
    pub(crate) tendon_names: Vec<String>,
    pub(crate) aircraft_names: Vec<String>,
    pub(crate) controller_names: Vec<String>,
    /// The number of each body, by the order in which it was added.
    pub(crate) numbers: Vec<usize>,
    /// How many numbers a state has of each quantity.
    pub(crate) state_sizes: Sizes,
    pub(crate) id: Id,
}

/// A number that no other built model has. Does not count when models are compared.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Id(u64);

impl Id {
    pub fn new() -> Self {
        static NEXT: AtomicU64 = AtomicU64::new(0);
        Self(NEXT.fetch_add(1, Ordering::Relaxed))
    }
}

impl PartialEq for Id {
    fn eq(&self, _: &Self) -> bool {
        true
    }
}

impl<T: Real> Model<T> {
    /// A number that differs for every model that was built in this program. Clones have
    /// the same one, because a model never changes. Whoever keeps results that belong to a
    /// model can ask with it whether they still fit.
    #[inline]
    #[must_use]
    pub fn id(&self) -> u64 {
        self.id.0
    }

    /// The same model in air that does not move, for what depends on the vehicle alone. Only
    /// [`Variation::wind`](crate::Variation::wind) moves the air there. It is this one if that is
    /// so already.
    #[must_use]
    pub fn in_still_air(&self) -> Cow<'_, Self> {
        if self.air.is_uniform() && self.options.wind == Vec3::ZERO {
            return Cow::Borrowed(self);
        }
        let options = Options { wind: Vec3::ZERO, ..self.options };
        let air = self.air.without_wind();
        Cow::Owned(Self { id: Id::new(), options, air, ..self.clone() })
    }

    /// The settings.
    #[must_use]
    pub fn options(&self) -> &Options<T> {
        &self.options
    }

    /// All bodies. The first is the world, and parents come before children.
    #[must_use]
    pub fn bodies(&self) -> &[Body<T>] {
        &self.bodies
    }

    /// All joints, in the order of their bodies.
    #[must_use]
    pub fn joints(&self) -> &[Joint<T>] {
        &self.joints
    }

    /// All aircraft, in the order in which they were added.
    #[inline]
    #[must_use]
    pub fn aircraft(&self) -> &[Aircraft<T>] {
        &self.aircraft
    }

    /// Whether an aircraft has a control system, which runs at the end of each step.
    #[inline]
    #[must_use]
    pub fn has_control_systems(&self) -> bool {
        self.aircraft.iter().any(|aircraft| !aircraft.control.is_empty())
    }

    /// All controllers of vehicles with rotors, in the order in which they were added.
    #[inline]
    #[must_use]
    pub fn controllers(&self) -> &[Controller] {
        &self.controllers
    }

    /// The name of a controller. Empty if it has none or does not exist.
    #[must_use]
    pub fn controller_name(&self, controller: usize) -> &str {
        self.controller_names.get(controller).map_or("", String::as_str)
    }

    /// What the named values of all aircraft are at the start, and after them those of all
    /// controllers.
    #[must_use]
    pub fn property_start(&self) -> &[T] {
        &self.property_start
    }

    /// The air: how the wind and the density change with the place and the time.
    #[inline]
    #[must_use]
    pub fn air(&self) -> &AirModel<T> {
        &self.air
    }

    /// The name of an aircraft. Empty if it has none or does not exist.
    #[must_use]
    pub fn aircraft_name(&self, aircraft: usize) -> &str {
        self.aircraft_names.get(aircraft).map_or("", String::as_str)
    }

    /// All ellipsoids, in the order of their bodies.
    #[must_use]
    pub fn ellipsoids(&self) -> &[Ellipsoid<T>] {
        &self.ellipsoids
    }

    /// All actuators, in the order in which they were added. That is also the
    /// order of the control values. Most have one, see [`Actuator::controls`].
    #[inline]
    #[must_use]
    pub fn actuators(&self) -> &[Actuator<T>] {
        &self.actuators
    }

    /// All rotors, in the order in which they were added.
    #[inline]
    #[must_use]
    pub fn rotors(&self) -> &[Rotor<T>] {
        &self.rotors
    }

    /// The coefficients of all propellers. Each rotor has two parts of this list.
    #[inline]
    #[must_use]
    pub fn curve_points(&self) -> &[CurvePoint<T>] {
        &self.curve_points
    }

    /// All batteries, in the order in which they were added.
    #[must_use]
    pub fn batteries(&self) -> &[Battery<T>] {
        &self.batteries
    }

    /// All drag areas, in the order in which they were added.
    #[must_use]
    pub fn drags(&self) -> &[Drag<T>] {
        &self.drags
    }

    /// All shapes that can touch others, in the order in which they were added.
    #[inline]
    #[must_use]
    pub fn shapes(&self) -> &[Shape<T>] {
        &self.shapes
    }

    /// The shapes that can touch each other, two by two. Contacts are in the order of
    /// this list. Empty if contacts are off.
    #[inline]
    #[must_use]
    pub fn shape_pairs(&self) -> &[ShapePair] {
        &self.shape_pairs
    }

    /// What holds for the contacts of [`shape_pairs`](Self::shape_pairs). Many pairs
    /// share the same values.
    #[inline]
    #[must_use]
    pub fn contact_parameters(&self) -> &[ContactParameters<T>] {
        &self.contact_parameters
    }

    /// The most contacts that a copy has at one moment. If there would be more, the
    /// deepest are kept.
    ///
    /// Unless [`ConstraintOptions::contact_capacity`] says something else, this is the
    /// most that all pairs can have together, but no more than 8 for each shape, or 100
    /// if that is more: a box in a pile rests on a few others, not on all.
    #[inline]
    #[must_use]
    pub fn contact_capacity(&self) -> usize {
        self.contact_capacity
    }

    /// The convex meshes of shapes.
    #[must_use]
    pub fn meshes(&self) -> &[ConvexPart] {
        &self.meshes
    }

    /// The vertices of all convex meshes.
    #[inline]
    #[must_use]
    pub fn mesh_vertices(&self) -> &[Vec3<T>] {
        &self.mesh_vertices
    }

    /// The triangles of all convex meshes.
    #[inline]
    #[must_use]
    pub fn mesh_triangles(&self) -> &[[u32; 3]] {
        &self.mesh_triangles
    }

    /// The flat faces of all convex meshes.
    #[inline]
    #[must_use]
    pub fn mesh_faces(&self) -> &[MeshFace<T>] {
        &self.mesh_faces
    }

    /// The corners of all those faces.
    #[inline]
    #[must_use]
    pub fn mesh_corners(&self) -> &[u32] {
        &self.mesh_corners
    }

    /// The height fields of shapes.
    #[must_use]
    pub fn height_fields(&self) -> &[HeightField<T>] {
        &self.height_fields
    }

    /// The heights of all height fields.
    #[inline]
    #[must_use]
    pub fn heights(&self) -> &[T] {
        &self.heights
    }

    /// The limits of all joints that have some, in the order of the joints. Empty if
    /// [`ConstraintOptions::limits`] is off.
    #[inline]
    #[must_use]
    pub fn limits(&self) -> &[JointLimit<T>] {
        &self.limits
    }

    /// The friction loss of all joints that have some, in the order of the joints.
    /// Empty if [`ConstraintOptions::friction_loss`] is off.
    #[inline]
    #[must_use]
    pub fn friction_losses(&self) -> &[JointFrictionLoss<T>] {
        &self.friction_losses
    }

    /// The number after that of the last body that hangs on this one, directly or not.
    pub(crate) fn end_of_subtree(&self, body: usize) -> usize {
        // They come right after it, each after its parent.
        let after = self.bodies.iter().enumerate().skip(body + 1);
        after.take_while(|(_, other)| other.parent >= body).last().map_or(body, |(last, _)| last)
            + 1
    }

    /// The volumes that sensors watch.
    #[must_use]
    pub fn zones(&self) -> &[Shape<T>] {
        &self.zones
    }

    /// All sensors, in the order in which they were added. That is also the order of
    /// their readings.
    #[inline]
    #[must_use]
    pub fn sensors(&self) -> &[Sensor<T>] {
        &self.sensors
    }

    /// How many numbers all sensors give, MuJoCo's `nsensordata`.
    #[inline]
    #[must_use]
    pub fn sensor_value_count(&self) -> usize {
        self.sensor_value_count
    }

    /// What a new state remembers of its sensors:
    /// [`Quantity::SensorMemory`](crate::Quantity::SensorMemory).
    #[inline]
    #[must_use]
    pub fn sensor_memory(&self) -> &[T] {
        &self.sensor_memory
    }

    /// Whether anything in the model can need a constraint force. If not, a step has no
    /// use for the solver, and states have no memory for it.
    #[inline]
    #[must_use]
    pub fn has_constraints(&self) -> bool {
        let contact = self.options.constraints.contact;
        !self.limits.is_empty()
            || !self.friction_losses.is_empty()
            || (contact == ContactMode::Solve && !self.shape_pairs.is_empty())
            || self.has_equalities()
            || self.tendons.iter().any(Tendon::has_constraints)
    }

    /// The equalities, by number.
    #[inline]
    #[must_use]
    pub fn equalities(&self) -> &[Equality<T>] {
        &self.equalities
    }

    /// Whether equalities can do something: there are some, and
    /// [`ConstraintOptions::equalities`](crate::ConstraintOptions::equalities) is on.
    #[inline]
    #[must_use]
    pub fn has_equalities(&self) -> bool {
        self.options.constraints.equalities && !self.equalities.is_empty()
    }

    /// The tendons, by number.
    #[inline]
    #[must_use]
    pub fn tendons(&self) -> &[Tendon<T>] {
        &self.tendons
    }

    /// How those actuators make their force that have a controller or a motor inside, see
    /// [`Actuator::law`].
    #[must_use]
    pub fn laws(&self) -> &[Law<T>] {
        &self.laws
    }

    /// The law of an actuator, [`Law::Affine`] for one that is not in [`laws`](Self::laws).
    #[must_use]
    pub fn law_of(&self, actuator: &Actuator<T>) -> Law<T> {
        actuator.law.and_then(|law| self.laws.get(law).copied()).unwrap_or_default()
    }

    /// The parts of all tendons. Each has its [`Tendon::parts`].
    #[inline]
    #[must_use]
    pub fn tendon_parts(&self) -> &[TendonPart<T>] {
        &self.tendon_parts
    }

    /// The name of an equality, empty if it has none or does not exist.
    #[must_use]
    pub fn equality_name(&self, equality: usize) -> &str {
        self.equality_names.get(equality).map_or("", String::as_str)
    }

    /// The equality with this name.
    #[must_use]
    pub fn equality_named(&self, name: &str) -> Option<usize> {
        find(&self.equality_names, name)
    }

    /// The name of a tendon, empty if it has none or does not exist.
    #[must_use]
    pub fn tendon_name(&self, tendon: usize) -> &str {
        self.tendon_names.get(tendon).map_or("", String::as_str)
    }

    /// The tendon with this name.
    #[must_use]
    pub fn tendon_named(&self, name: &str) -> Option<usize> {
        find(&self.tendon_names, name)
    }

    /// How many control values all actuators have together.
    #[must_use]
    pub fn control_count(&self) -> usize {
        self.controls
    }

    /// How many activations all actuators have together.
    #[must_use]
    pub fn activation_count(&self) -> usize {
        self.activations
    }

    /// How many actuators have [`Coupling::Chain`](crate::Coupling::Chain).
    #[must_use]
    pub fn chain_count(&self) -> usize {
        self.chains
    }

    /// How many numbers the positions of all joints are.
    #[must_use]
    pub fn position_count(&self) -> usize {
        self.reference_positions.len()
    }

    /// How many numbers the velocities of all joints are.
    #[must_use]
    pub fn velocity_count(&self) -> usize {
        self.velocities
    }

    /// The positions at which every body is as described, MuJoCo's `qpos0`. A
    /// new state starts here.
    #[must_use]
    pub fn reference_positions(&self) -> &[T] {
        &self.reference_positions
    }

    /// The positions at which joint springs are at rest, MuJoCo's
    /// `qpos_spring`.
    #[must_use]
    pub fn spring_positions(&self) -> &[T] {
        &self.spring_positions
    }

    /// The name of a body, empty if it has none.
    #[must_use]
    pub fn body_name(&self, body: usize) -> &str {
        self.body_names.get(body).map_or("", String::as_str)
    }

    /// The name of a joint, empty if it has none.
    #[must_use]
    pub fn joint_name(&self, joint: usize) -> &str {
        self.joint_names.get(joint).map_or("", String::as_str)
    }

    /// The name of an actuator, empty if it has none.
    #[must_use]
    pub fn actuator_name(&self, actuator: usize) -> &str {
        self.actuator_names.get(actuator).map_or("", String::as_str)
    }

    /// The number of the actuator with this name. [`Actuator::controls`] has the places of its
    /// control values.
    #[must_use]
    pub fn actuator_named(&self, name: &str) -> Option<usize> {
        find(&self.actuator_names, name)
    }

    /// The name of a rotor, empty if it has none.
    #[must_use]
    pub fn rotor_name(&self, rotor: usize) -> &str {
        self.rotor_names.get(rotor).map_or("", String::as_str)
    }

    /// The number of the rotor with this name.
    #[must_use]
    pub fn rotor_named(&self, name: &str) -> Option<usize> {
        find(&self.rotor_names, name)
    }

    /// The name of a battery, empty if it has none.
    #[must_use]
    pub fn battery_name(&self, battery: usize) -> &str {
        self.battery_names.get(battery).map_or("", String::as_str)
    }

    /// The number of the battery with this name.
    #[must_use]
    pub fn battery_named(&self, name: &str) -> Option<usize> {
        find(&self.battery_names, name)
    }

    /// The name of a shape, empty if it has none.
    #[must_use]
    pub fn shape_name(&self, shape: usize) -> &str {
        self.shape_names.get(shape).map_or("", String::as_str)
    }

    /// The number of the shape with this name.
    #[must_use]
    pub fn shape_named(&self, name: &str) -> Option<usize> {
        find(&self.shape_names, name)
    }

    /// The name of a sensor, empty if it has none.
    #[must_use]
    pub fn sensor_name(&self, sensor: usize) -> &str {
        self.sensor_names.get(sensor).map_or("", String::as_str)
    }

    /// The number of the sensor with this name.
    #[must_use]
    pub fn sensor_named(&self, name: &str) -> Option<usize> {
        find(&self.sensor_names, name)
    }

    /// The number of the body with this name.
    #[must_use]
    pub fn body_named(&self, name: &str) -> Option<usize> {
        find(&self.body_names, name)
    }

    /// The number of the joint with this name.
    #[must_use]
    pub fn joint_named(&self, name: &str) -> Option<usize> {
        find(&self.joint_names, name)
    }

    /// The number of a body in this model. `None` for a handle of another
    /// builder that had more bodies.
    #[must_use]
    pub fn body_number(&self, handle: crate::BodyHandle) -> Option<usize> {
        self.numbers.get(handle.0).copied()
    }
}

fn find(names: &[String], name: &str) -> Option<usize> {
    names.iter().position(|other| !name.is_empty() && other == name)
}
