//! Actuators: what turns a control value into a force.

use std::ops;

use rustaerial_math::{Frame, MINIMUM, Quat, Real, Vec3};

use crate::{BodyHandle, JointKind, Law, Model, Pid, TendonPart};

/// A control value or force that is kept between two numbers.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Range<T> {
    /// The smallest value.
    pub lower: T,
    /// The largest value.
    pub upper: T,
}

impl<T: Real> Range<T> {
    /// The nearest value in the range. NaN stays NaN, so that a wrong control
    /// value is noticed.
    #[inline]
    #[must_use]
    pub fn clamp(self, value: T) -> T {
        if value < self.lower {
            self.lower
        } else if value > self.upper {
            self.upper
        } else {
            value
        }
    }

    /// Whether a value is strictly between the two.
    #[inline]
    #[must_use]
    pub fn has_inside(self, value: T) -> bool {
        self.lower < value && value < self.upper
    }

    pub(crate) fn cast<U: Real>(self) -> Range<U> {
        Range { lower: U::from_f64(self.lower.to_f64()), upper: U::from_f64(self.upper.to_f64()) }
    }
}

/// How the control value becomes the input of the force. All but `None` need an
/// activation, an internal state of the actuator that is part of the
/// [`State`](crate::State).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum Dynamics<T> {
    /// The input is the control value.
    #[default]
    None,
    /// The activation changes at the rate of the control value.
    Integrator,
    /// The activation follows the control value with this time constant in
    /// seconds. Each step is that of the integrator.
    Filter(T),
    /// The same, but each step is exact for a constant control value.
    ExactFilter(T),
}

impl<T> Dynamics<T> {
    /// Whether the actuator has an activation.
    #[must_use]
    pub fn has_activation(&self) -> bool {
        !matches!(self, Self::None)
    }
}

/// The description of an actuator.
///
/// Its force along the target is
///
/// ```text
/// (gain[0] + gain[1] length + gain[2] velocity) input
///     + bias[0] + bias[1] length + bias[2] velocity
/// ```
///
/// `length` and `velocity` are those of the target times the gear. This is
/// MuJoCo's `general` actuator with affine gain and bias, and all the simpler
/// ones are special cases of it. With another [`Law`] the force comes from that.
#[derive(Clone, Debug, PartialEq)]
pub struct ActuatorSpec {
    /// Empty, or a name that no other actuator has.
    pub name: String,
    /// What it acts on.
    pub target: TargetSpec,
    /// Scales the force for each direction of the target. A hinge or slide joint
    /// uses the first number and a ball joint the first three. Others use three
    /// for the force and three for the torque.
    pub gear: [f64; 6],
    /// How the control values become the force.
    pub law: Law<f64>,
    /// How the control value becomes the input. Only for [`Law::Affine`].
    pub dynamics: Dynamics<f64>,
    /// The force for each unit of input: constant, per length, per velocity.
    pub gain: [f64; 3],
    /// The force without input: constant, per length, per velocity.
    pub bias: [f64; 3],
    /// The limits of the control value.
    pub control_range: Option<Range<f64>>,
    /// The limits of the force, before the gear.
    pub force_range: Option<Range<f64>>,
    /// The limits of the activation.
    pub activation_range: Option<Range<f64>>,
    /// Whether the input is the activation at the end of the step instead of the
    /// one at its start.
    pub acts_early: bool,
    /// Damping of the motor itself. The joint or tendon gets it times the square of the
    /// gear. Only for these two.
    pub damping: f64,
    /// Inertia of the motor itself, passed on in the same way.
    pub armature: f64,
    /// Whether it does anything. If not, its force is zero and its activation
    /// stays. Damping and armature count all the same, as in MuJoCo.
    pub is_enabled: bool,
}

/// A motor of gear one without a target.
impl Default for ActuatorSpec {
    fn default() -> Self {
        Self {
            name: String::new(),
            target: TargetSpec::Nothing,
            gear: [1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            law: Law::Affine,
            dynamics: Dynamics::None,
            gain: [1.0, 0.0, 0.0],
            bias: [0.0; 3],
            control_range: None,
            force_range: None,
            activation_range: None,
            acts_early: false,
            damping: 0.0,
            armature: 0.0,
            is_enabled: true,
        }
    }
}

/// What a described actuator acts on.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum TargetSpec {
    /// Nothing. The actuator only has a place among the control values.
    #[default]
    Nothing,
    /// A joint.
    Joint {
        /// The body that has the joint.
        body: BodyHandle,
        /// The joint among those of the body.
        joint: usize,
        /// Whether the gear of a ball joint, and the torque of a free joint, is in
        /// the axes of the parent and not in those of the body.
        in_parent: bool,
    },
    /// A place in a body, where the force acts.
    Site {
        /// The place. The gear is in its axes.
        site: MountSpec,
        /// The place that is pushed the other way. Then the gear is in its axes,
        /// and the length is how far the site is from it.
        reference: Option<MountSpec>,
    },
    /// A tendon, by its number in [`ModelBuilder::tendons`](crate::ModelBuilder::tendons). A
    /// positive force makes it longer.
    Tendon(usize),
    /// All contacts of a body, which it pulls together. MuJoCo's `adhesion`.
    Body(BodyHandle),
}

/// A place in a body.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MountSpec {
    /// The body.
    pub body: BodyHandle,
    /// Where it is in the body.
    pub position: Vec3<f64>,
    /// Its attitude in the body. Any length but zero.
    pub attitude: Quat<f64>,
}

/// A compiled actuator. [`ActuatorSpec`] explains the fields that both have.
#[derive(Clone, Debug, PartialEq)]
pub struct Actuator<T> {
    /// What it acts on.
    pub target: Target<T>,
    /// Scales the force for each direction.
    pub gear: [T; 6],
    /// The number of its [`Model::laws`]. `None` for one that has only a gain and a bias, which
    /// is what every step asks first.
    pub law: Option<usize>,
    /// Its places among the control values.
    pub controls: ops::Range<usize>,
    /// Its places among the activations.
    pub activations: ops::Range<usize>,
    /// How the control value becomes the input.
    pub dynamics: Dynamics<T>,
    /// The activation of these dynamics, if they have one.
    pub activation: Option<usize>,
    /// The force for each unit of input.
    pub gain: [T; 3],
    /// The force without input.
    pub bias: [T; 3],
    /// The limits of the control value.
    pub control_range: Option<Range<T>>,
    /// The limits of the force.
    pub force_range: Option<Range<T>>,
    /// The limits of the activation.
    pub activation_range: Option<Range<T>>,
    /// Whether the input is the activation at the end of the step.
    pub acts_early: bool,
    /// Whether it does anything.
    pub is_enabled: bool,
    /// The change of length for a full turn, if the input is an angle that should
    /// be reached the short way round. That is so for a servo on a ball joint, or
    /// on a site that turns against a reference.
    pub period: Option<T>,
    /// Whether rotors use its force as their command. It then pushes nothing itself.
    pub commands_rotor: bool,
    /// Which velocities the force changes.
    pub coupling: Coupling,
}

/// What a compiled actuator acts on.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Target<T> {
    /// Nothing.
    Nothing,
    /// A joint in [`Model::joints`].
    Joint {
        /// Its number.
        joint: usize,
        /// Whether the gear is in the axes of the parent.
        in_parent: bool,
    },
    /// A place in a body.
    Site(Mount<T>),
    /// A place that is pushed against another.
    SiteAgainst {
        /// The place.
        site: Mount<T>,
        /// The other place.
        reference: Mount<T>,
        /// The bodies that feel it: that of the site, that of the reference, and
        /// the last one that carries both. The last takes up the rest, so that
        /// what is below it feels nothing. 0 for those that cannot move.
        feels: [usize; 3],
    },
    /// A tendon in [`Model::tendons`].
    Tendon(usize),
    /// The contacts of a body.
    Body(usize),
}

/// A compiled place in a body.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mount<T> {
    /// The body.
    pub body: usize,
    /// The pose in the body.
    pub frame: Frame<T>,
    /// The attitude of that pose once more. The rotation matrix does not tell which of the
    /// two quaternions for it was meant.
    pub attitude: Quat<T>,
}

impl<T: Real> Mount<T> {
    /// The place in a model that has all bodies.
    pub(crate) fn compiled(model: &Model<T>, spec: &MountSpec) -> Self {
        let attitude = spec.attitude.normalized().cast();
        Self {
            body: model.numbers[spec.body.0],
            frame: Frame::new(attitude, spec.position.cast()),
            attitude,
        }
    }
}

/// Which velocities the force of an actuator changes. An implicit integrator
/// needs to know, because the damping of the actuator couples them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Coupling {
    /// None: there is no target, or it cannot move.
    Nothing,
    /// A single one, or all of a single body.
    Single,
    /// The three of a ball joint.
    Ball,
    /// Several in a chain of joints.
    Chain,
    /// Those of two branches. As in MuJoCo, damping is explicit then.
    Branches,
}

/// The body at or below which the joint is that moves this body. 0 if none does.
fn mover<T: Real>(model: &Model<T>, mut body: usize) -> usize {
    while body != 0 && model.bodies[body].joints.is_empty() {
        body = model.bodies[body].parent;
    }
    body
}

fn common_carrier<T: Real>(model: &Model<T>, mut a: usize, mut b: usize) -> usize {
    // A parent has a smaller number than its children.
    while a != b {
        if a > b {
            a = model.bodies[a].parent;
        } else {
            b = model.bodies[b].parent;
        }
    }
    a
}

/// Which velocities the length of a tendon depends on.
fn tendon_coupling<T: Real>(model: &Model<T>, tendon: usize) -> Coupling {
    let body = |part: &TendonPart<T>| match part {
        TendonPart::Joint { joint, .. } => model.joints[*joint].body,
        TendonPart::Site(place) | TendonPart::Around { place, .. } => mover(model, place.body),
        TendonPart::Pulley { .. } => 0,
    };
    let bodies = || model.tendon_parts[model.tendons[tendon].parts.clone()].iter().map(body);
    let last = bodies().max().unwrap_or(0);
    // All others must be on the way from the last one to the world.
    match last {
        0 => Coupling::Nothing,
        _ if bodies().all(|body| common_carrier(model, body, last) == body) => Coupling::Chain,
        _ => Coupling::Branches,
    }
}

/// Adds a described actuator to a model that has all bodies.
pub(crate) fn add_compiled<T: Real>(model: &mut Model<T>, spec: &ActuatorSpec) {
    let mount = |mount: &MountSpec| Mount::compiled(model, mount);
    let (target, coupling) = match &spec.target {
        TargetSpec::Nothing => (Target::Nothing, Coupling::Nothing),
        TargetSpec::Joint { body, joint, in_parent } => {
            let joint = model.bodies[model.numbers[body.0]].joints.start + joint;
            let is_ball = model.joints[joint].kind == JointKind::Ball;
            let coupling = if is_ball { Coupling::Ball } else { Coupling::Single };
            (Target::Joint { joint, in_parent: *in_parent }, coupling)
        }
        TargetSpec::Site { site, reference: None } => {
            let site = mount(site);
            let is_fixed = mover(model, site.body) == 0;
            let coupling = if is_fixed { Coupling::Nothing } else { Coupling::Single };
            (Target::Site(site), coupling)
        }
        TargetSpec::Site { site, reference: Some(reference) } => {
            let (site, reference) = (mount(site), mount(reference));
            let common = common_carrier(model, site.body, reference.body);
            let bodies = [site.body, reference.body, common];
            let movers = bodies.map(|body| mover(model, body));
            let coupling = match movers {
                [a, b, _] if a == b => Coupling::Nothing,
                [0, _, _] | [_, 0, _] => Coupling::Single,
                [a, b, common] if common == a || common == b => Coupling::Chain,
                _ => Coupling::Branches,
            };
            let feels = std::array::from_fn(|i| if movers[i] == 0 { 0 } else { bodies[i] });
            (Target::SiteAgainst { site, reference, feels }, coupling)
        }
        TargetSpec::Tendon(tendon) => (Target::Tendon(*tendon), tendon_coupling(model, *tendon)),
        TargetSpec::Body(body) => (Target::Body(model.numbers[body.0]), Coupling::Nothing),
    };
    let has_activation = spec.law == Law::Affine && spec.dynamics.has_activation();
    let first = model.activations;
    model.activations += spec.law.activation_count() + usize::from(has_activation);
    let activations = first..model.activations;
    let first = model.controls;
    model.controls += spec.law.control_count();
    let controls = first..model.controls;
    // An attitude has three outputs.
    let outputs = if matches!(spec.law, Law::Orientation(_)) { 3 } else { 1 };
    model.chains += if coupling == Coupling::Chain { outputs } else { 0 };
    let n = T::from_f64;
    // Zero would divide by zero. MuJoCo takes this too.
    let time = |time: f64| n(time.max(MINIMUM));
    let period = period(spec, |joint| model.joints[joint].kind == JointKind::Ball, target);
    let square = spec.gear[0] * spec.gear[0];
    let (damping, armature) = (n(spec.damping * square), n(spec.armature * square));
    if let Target::Joint { joint, .. } = target {
        model.joints[joint].damping += damping;
        model.joints[joint].armature += armature;
    }
    if let Target::Tendon(tendon) = target {
        model.tendons[tendon].damping += damping;
        model.tendons[tendon].armature += armature;
    }
    let law = (spec.law != Law::Affine).then_some(model.laws.len());
    model.laws.extend(law.map(|_| spec.law.cast()));
    model.actuator_names.push(spec.name.clone());
    model.actuators.push(Actuator {
        target,
        gear: spec.gear.map(n),
        dynamics: match spec.dynamics {
            Dynamics::None => Dynamics::None,
            Dynamics::Integrator => Dynamics::Integrator,
            Dynamics::Filter(constant) => Dynamics::Filter(time(constant)),
            Dynamics::ExactFilter(constant) => Dynamics::ExactFilter(time(constant)),
        },
        activation: has_activation.then_some(activations.start),
        law,
        controls,
        activations,
        gain: spec.gain.map(n),
        bias: spec.bias.map(n),
        control_range: spec.control_range.map(Range::cast),
        force_range: spec.force_range.map(Range::cast),
        activation_range: spec.activation_range.map(Range::cast),
        acts_early: spec.acts_early,
        is_enabled: spec.is_enabled,
        period: period.map(n),
        commands_rotor: false,
        coupling,
    });
}

/// See [`Actuator::period`]. A servo pulls towards its input: the force is zero
/// where the length is equal to it.
fn period<T: Real>(
    spec: &ActuatorSpec,
    is_ball: impl Fn(usize) -> bool,
    target: Target<T>,
) -> Option<f64> {
    let ActuatorSpec { gear: [a, b, c, d, e, f], gain, bias, .. } = *spec;
    let is_servo = match spec.law {
        Law::Affine => gain == [-bias[1], 0.0, 0.0],
        Law::Pid(Pid { inputs, .. }) => inputs.position,
        Law::DcMotor(_) | Law::Orientation(_) => false,
    };
    let gear = match target {
        Target::Joint { joint, .. } if is_ball(joint) => Vec3::new(a, b, c),
        Target::SiteAgainst { .. } if [a, b, c] == [0.0; 3] => Vec3::new(d, e, f),
        _ => return None,
    };
    let period = std::f64::consts::TAU * gear.norm();
    (is_servo && period > 0.0).then_some(period)
}
