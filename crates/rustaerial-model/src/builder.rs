use std::collections::HashSet;

use rustaerial_math::{MINIMUM, Quat, Real, Vec3};

use crate::{
    Body, BuildError, Element, Ellipsoid, FluidCoefficients, Joint, JointKind, MassProperties,
    Model, Options,
};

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

/// Collects bodies and compiles them.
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
    bodies: Vec<(BodyHandle, BodySpec)>,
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

    /// Compiles the model for one number type.
    ///
    /// Bodies are put in depth-first order, the children of a body in the order
    /// in which they were added. This is MuJoCo's order.
    ///
    /// # Errors
    ///
    /// Names the first body, joint or option that is impossible.
    pub fn build<T: Real>(&self) -> Result<Model<T>, BuildError> {
        check_options::<T>(&self.options)?;
        self.check_bodies::<T>()?;
        self.check_moving_mass::<T>()?;
        Ok(self.compile())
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

    fn compile<T: Real>(&self) -> Model<T> {
        let o = &self.options;
        let mut model = Model {
            options: Options {
                timestep: T::from_f64(o.timestep),
                gravity: o.gravity.cast(),
                integrator: o.integrator,
                wind: o.wind.cast(),
                density: T::from_f64(o.density),
                viscosity: T::from_f64(o.viscosity),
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
            reference_positions: Vec::new(),
            spring_positions: Vec::new(),
            velocities: 0,
            body_names: vec!["world".into()],
            joint_names: Vec::new(),
            numbers: vec![0; self.bodies.len() + 1],
        };
        for handle in self.depth_first().into_iter().skip(1) {
            model.numbers[handle] = model.bodies.len();
            let (parent, spec) = &self.bodies[handle - 1];
            let parent = model.numbers[parent.0];
            add_compiled(&mut model, parent, spec);
        }
        model
    }

    fn check_bodies<T: Real>(&self) -> Result<(), BuildError> {
        let mut body_names = HashSet::from(["world"]);
        let mut joint_names = HashSet::new();
        for (index, (parent, body)) in self.bodies.iter().enumerate() {
            let number = index + 1;
            let fail =
                |problem: String| Err(BuildError::new(Element::Body(number), &body.name, problem));
            if parent.0 >= number {
                return fail("its parent was not added to this builder before it".into());
            }
            if !body.name.is_empty() && !body_names.insert(&body.name) {
                return fail("another body has the same name".into());
            }
            if !fits::<T>(&body.position.to_array()) {
                return fail("position must be finite".into());
            }
            if !is_attitude(body.attitude) {
                return fail("attitude must be finite and not zero".into());
            }
            if let Err(problem) = body.mass.check().and(body.mass.cast::<T>().check()) {
                return fail(problem.to_string());
            }
            for (joint, spec) in body.joints.iter().enumerate() {
                let fail = |problem: &str| {
                    let element = Element::Joint { body: number, joint };
                    Err(BuildError::new(element, &spec.name, problem))
                };
                if !spec.name.is_empty() && !joint_names.insert(&spec.name) {
                    return fail("another joint has the same name");
                }
                if let Err(problem) = check_joint::<T>(spec, &body.joints[..joint], *parent) {
                    return fail(problem);
                }
            }
            for (ellipsoid, spec) in body.ellipsoids.iter().enumerate() {
                if let Err(problem) = check_ellipsoid::<T>(spec) {
                    let element = Element::Ellipsoid { body: number, ellipsoid };
                    return Err(BuildError::new(element, &body.name, problem));
                }
            }
        }
        Ok(())
    }

    /// A body that moves needs mass, its own or that of a body fixed to it.
    /// Otherwise any force would accelerate it without limit.
    fn check_moving_mass<T: Real>(&self) -> Result<(), BuildError> {
        let mut has_mass = vec![false; self.bodies.len() + 1];
        // Children come after their parents, so going backwards collects them.
        for (index, (parent, body)) in self.bodies.iter().enumerate().rev() {
            let number = index + 1;
            let mass = body.mass.cast::<T>();
            let Vec3 { x, y, z } = mass.principal;
            has_mass[number] |= [mass.mass, x, y, z].iter().all(|v| v.to_f64() > MINIMUM);
            if body.joints.is_empty() {
                has_mass[parent.0] |= has_mass[number];
            } else if !has_mass[number] {
                let problem = "a body with joints needs mass and three moments of inertia above \
                               zero, or a body with them fixed to it";
                return Err(BuildError::new(Element::Body(number), &body.name, problem));
            }
        }
        Ok(())
    }
}

fn add_compiled<T: Real>(model: &mut Model<T>, parent: usize, spec: &BodySpec) {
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
fn fits<T: Real>(values: &[f64]) -> bool {
    values.iter().all(|&value| T::from_f64(value).is_finite())
}

/// Whether every value also is zero or more.
fn fits_and_not_negative<T: Real>(values: &[f64]) -> bool {
    fits::<T>(values) && values.iter().all(|&value| value >= 0.0)
}

fn is_attitude(attitude: Quat<f64>) -> bool {
    let norm = attitude.norm();
    norm.is_finite() && norm > MINIMUM
}

fn check_options<T: Real>(options: &Options<f64>) -> Result<(), BuildError> {
    let Options { timestep, gravity, integrator: _, wind, density, viscosity } = options;
    let problem = if !fits::<T>(&[*timestep]) || T::from_f64(*timestep) <= T::ZERO {
        "timestep must be finite and above zero"
    } else if !fits::<T>(&gravity.to_array()) || !fits::<T>(&wind.to_array()) {
        "gravity and wind must be finite"
    } else if !fits_and_not_negative::<T>(&[*density, *viscosity]) {
        "density and viscosity must be finite and not negative"
    } else {
        return Ok(());
    };
    Err(BuildError::new(Element::Options, "", problem))
}

/// Checks a joint, given the joints of the same body `before` it. The rules for
/// combinations are MuJoCo's.
fn check_joint<T: Real>(
    joint: &JointSpec,
    before: &[JointSpec],
    parent: BodyHandle,
) -> Result<(), &'static str> {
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
    Ok(())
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
