//! What the actuators of a model do: their forces, the change of their
//! activations, and their damping.
//!
//! The meaning of all values is that of MuJoCo 4.2.0. Its functions
//! `mj_transmission`, `mj_fwdActuation`, `mj_nextActivation` and
//! `mjd_actuator_vel` were the source for the order of clamping, for angles that
//! are reached the short way round, and for which damping is implicit. See
//! THIRD-PARTY.md.
//!
//! Actuators with a [`Law`] of their own are in [`laws`] and
//! [`turning`], and those that pull a body to what it touches in [`suction`].

mod laws;
mod suction;
pub(crate) mod turning;

use rustaerial_math::{Mat3, Quat, Real, SpatialForce, SpatialInertia, SymMat3, Vec3};
use rustaerial_model::{
    Actuator, BodyMotion, Coupling, Dynamics, Forces, Joint, JointKind, JointLoad, Law, Model,
    Options, State, Target,
};

use crate::Workspace;
use crate::kinematics::{attitude, vector};
use crate::tendon::Tendons;
use crate::tree::{self, Axis, Link, Response};
use suction::Pull;

/// Memory for the actuators. Empty if the model has none.
#[derive(Clone, Debug)]
pub(crate) struct Actuation<T: Real> {
    /// How fast each activation changes.
    pub rates: Vec<T>,
    /// What each actuator does.
    pub drives: Vec<Drive<T>>,
    /// The elements xy, xz and yz of the damping of each ball joint, in the places
    /// of its velocities. The others are in [`Forces`].
    across: Vec<T>,
    /// The axes in which the damping of a ball joint is diagonal.
    turns: Vec<Mat3<T>>,
    /// The forces of all actuators on each body.
    pushes: Vec<SpatialForce<T>>,
    /// The forces of all actuators along each velocity.
    efforts: Vec<T>,
    /// For each actuator that couples a chain of joints: the force along each
    /// velocity for a unit force of the actuator, and the accelerations that this
    /// causes.
    moments: Vec<T>,
    responses: Vec<T>,
    response: Response<T>,
    /// One for each tendon, if any of them limits the force of its actuators.
    tensions: Vec<Tension<T>>,
}

/// What all actuators of a tendon that limits them do together.
#[derive(Clone, Copy, Debug)]
struct Tension<T> {
    /// The sum of their forces, without what the bearings and magnets of motors do.
    force: T,
    /// What is left of each, so that the sum is not beyond the limits.
    share: T,
}

/// What an actuator does at one moment.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Drive<T> {
    /// The length and velocity of the target, times the gear.
    pub length: T,
    pub velocity: T,
    pub force: T,
    /// Minus the derivative of the force by the velocity, if it is implicit.
    damping: T,
    /// The forces on bodies for a unit force of the actuator. Body 0 stands for
    /// none.
    pub on_bodies: [(usize, SpatialForce<T>); 3],
    /// The forces along the velocities of a joint for a unit force. This is the
    /// first of `velocities` velocities.
    pub on_joint: [T; 3],
    pub first: usize,
    pub velocities: usize,
    /// The body of that joint.
    pub body: usize,
}

impl<T: Real> Actuation<T> {
    pub fn new(model: &Model<T>) -> Self {
        let actuators = model.actuators().len();
        let some = |number: usize| if actuators == 0 { 0 } else { number };
        let velocities = model.velocity_count();
        let chains = vec![T::ZERO; model.chain_count() * velocities];
        Self {
            rates: vec![T::ZERO; model.activation_count()],
            drives: vec![Drive::default(); actuators],
            across: vec![T::ZERO; some(velocities)],
            turns: vec![Mat3::IDENTITY; actuators],
            pushes: vec![SpatialForce::ZERO; some(model.bodies().len())],
            efforts: vec![T::ZERO; some(velocities)],
            moments: chains.clone(),
            responses: chains,
            response: Response::new(some(model.bodies().len())),
            tensions: vec![Tension { force: T::ZERO, share: T::ONE }; tensions_for(model)],
        }
    }

    /// What decides how much memory there is.
    pub fn sizes(&self) -> [usize; 4] {
        [self.rates.len(), self.drives.len(), self.moments.len(), self.tensions.len()]
    }
}

/// The sizes that [`Actuation::sizes`] gives for this model.
pub(crate) fn sizes_for<T: Real>(model: &Model<T>) -> [usize; 4] {
    let chains = model.chain_count() * model.velocity_count();
    [model.activation_count(), model.actuators().len(), chains, tensions_for(model)]
}

fn tensions_for<T: Real>(model: &Model<T>) -> usize {
    let is_limited = model.tendons().iter().any(|tendon| tendon.actuator_force_range.is_some());
    if is_limited { model.tendons().len() } else { 0 }
}

impl<T: Real> Drive<T> {
    /// How an actuator acts on its target, without the force.
    #[inline]
    pub fn of(
        model: &Model<T>,
        actuator: &Actuator<T>,
        state: &State<T>,
        bodies: &[BodyMotion<T>],
        tendons: &Tendons<T>,
    ) -> Self {
        let [a, b, c, d, e, f] = actuator.gear;
        let (first, second) = (Vec3::new(a, b, c), Vec3::new(d, e, f));
        let mut drive = Self::default();
        match actuator.target {
            // [`Pull`] does what acts on contacts.
            Target::Nothing | Target::Body(_) => {}
            Target::Tendon(tendon) => {
                let motion = &tendons.motions[tendon];
                (drive.length, drive.velocity) = (a * motion.length, a * motion.velocity);
            }
            Target::Joint { joint, in_parent } => {
                let joint = &model.joints()[joint];
                drive.body = joint.body;
                match joint.kind {
                    JointKind::Hinge | JointKind::Slide => {
                        drive.length = a * state.positions[joint.position];
                        drive.velocity = a * state.velocities[joint.velocity];
                        drive.on_joint[0] = a;
                        (drive.first, drive.velocities) = (joint.velocity, 1);
                    }
                    JointKind::Ball => {
                        let turn = attitude(&state.positions, joint.position);
                        let axis = if in_parent { turn.inverse_rotate(first) } else { first };
                        drive.length = turn.rotation_vector().dot(first);
                        drive.velocity = axis.dot(vector(&state.velocities, joint.velocity));
                        drive.on_joint = axis.to_array();
                        (drive.first, drive.velocities) = (joint.velocity, 3);
                    }
                    JointKind::Free => {
                        // The body axes of the first three velocities are those of
                        // the world.
                        let to_body = |v| bodies[joint.body].pose.rotation.transpose_mul(v);
                        let torque = if in_parent { to_body(second) } else { second };
                        let push = SpatialForce::new(torque, to_body(first));
                        drive.on_bodies[0] = (joint.body, push);
                        drive.velocity = bodies[joint.body].velocity.dot(push);
                    }
                }
            }
            Target::Site(site) => {
                let push = site.frame.force_to_parent(SpatialForce::new(second, first));
                drive.on_bodies[0] = (site.body, push);
                drive.velocity = bodies[site.body].velocity.dot(push);
            }
            Target::SiteAgainst { site, reference, feels } => {
                let place = |body: usize, frame| bodies[body].pose * frame;
                let site = place(site.body, site.frame);
                let reference = place(reference.body, reference.frame);
                let apart = reference.point_to_child(site.position);
                drive.length = apart.dot(first);
                if second != Vec3::ZERO {
                    let turned = reference.rotation.transpose() * site.rotation;
                    drive.length += Quat::from_matrix(turned).rotation_vector().dot(second);
                }
                let (force, torque) = (reference.rotation * first, reference.rotation * second);
                // The two forces need not act along the line between the places. The
                // torque of this pair must not reach the bodies that carry both.
                let pair = (site.position - reference.position).cross(force);
                let pushes = [
                    (force, torque, site.position),
                    (-force, -torque, reference.position),
                    (Vec3::ZERO, -pair, Vec3::ZERO),
                ];
                for ((slot, body), push) in drive.on_bodies.iter_mut().zip(feels).zip(pushes) {
                    if body != 0 {
                        let (force, torque, point) = push;
                        let pose = &bodies[body].pose;
                        let force = pose.rotation.transpose_mul(force);
                        let mut push = SpatialForce::at_point(force, pose.point_to_child(point));
                        push.angular += pose.rotation.transpose_mul(torque);
                        *slot = (body, push);
                        drive.velocity += bodies[body].velocity.dot(push);
                    }
                }
            }
        }
        drive
    }

    /// Sets the force before its limits, and the damping, for this input.
    #[inline]
    fn push(&mut self, actuator: &Actuator<T>, input: T) {
        let of_target = |[constant, by_length, by_velocity]: [T; 3]| {
            constant + by_length * self.length + by_velocity * self.velocity
        };
        let input = nearest_turn(actuator, input, self.length);
        self.force = of_target(actuator.gain) * input + of_target(actuator.bias);
        self.damping = -(actuator.gain[2] * input + actuator.bias[2]);
    }

    /// A unit force along one velocity of a joint.
    pub fn along(bodies: &[BodyMotion<T>], joint: &Joint<T>, velocity: usize) -> Self {
        let mut drive = Self::default();
        if joint.kind == JointKind::Free {
            let unit = std::array::from_fn(|at| if at == velocity { T::ONE } else { T::ZERO });
            let push = tree::free_push(unit, bodies[joint.body].pose.rotation);
            drive.on_bodies[0] = (joint.body, push);
        } else {
            drive.on_joint[velocity] = T::ONE;
            (drive.first, drive.velocities) = (joint.velocity, joint.kind.velocities());
            drive.body = joint.body;
        }
        drive
    }
}

/// Adds the forces of all actuators, and their damping if the integrator wants
/// it. Also computes how fast the activations change. Those that command rotors
/// push nothing, and [`command`] has computed their force for the whole step.
pub(crate) fn apply<T: Real>(model: &Model<T>, state: &State<T>, workspace: &mut Workspace<T>) {
    let Workspace { bodies, links, axes, forces, tendons, actuation, contacts, .. } = workspace;
    let has_actuation = model.options().actuation;
    let keeps_efforts = keeps_efforts(model);
    if keeps_efforts {
        actuation.pushes.fill(SpatialForce::ZERO);
        actuation.efforts.fill(T::ZERO);
    }
    if !actuation.tensions.is_empty() {
        share_tendons(model, state, bodies, tendons, actuation);
    }
    for (number, actuator) in model.actuators().iter().enumerate() {
        if let Some(law) = actuator.law {
            let law = &model.laws()[law];
            let scene = Scene { model, state, bodies, tendons };
            let (mut drive, rest) = follow(scene, actuator, law, &mut actuation.rates);
            if actuator.commands_rotor {
                continue;
            }
            limit(actuator, &mut drive, &mut actuation.tensions);
            drive.force += rest;
            add_force(actuator, &drive, tendons, forces);
            if keeps_efforts {
                let Actuation { pushes, efforts, .. } = &mut *actuation;
                add_efforts(actuator, &drive, tendons, pushes, efforts);
            }
            actuation.drives[number] = drive;
            continue;
        }
        let (input, rate) = input(model, actuator, state);
        if let Some(at) = actuator.activation {
            actuation.rates[at] = rate;
        }
        if actuator.commands_rotor {
            continue;
        }
        let mut drive = Drive::of(model, actuator, state, bodies, tendons);
        if let Target::Body(body) = actuator.target {
            let pull = Pull::new(model, bodies, &contacts.found, body);
            drive.velocity = pull.speed();
            if actuator.is_enabled && has_actuation {
                drive.push(actuator, input);
                drive.force = limited(drive.force, actuator.force_range);
                let force = drive.force;
                pull.visit(|body, push| {
                    forces.bodies_mut()[body].force += push * force;
                    actuation.pushes[body] += push * force;
                });
            }
        } else if actuator.is_enabled && has_actuation {
            drive.push(actuator, input);
            limit(actuator, &mut drive, &mut actuation.tensions);
            add_force(actuator, &drive, tendons, forces);
            if keeps_efforts {
                let Actuation { pushes, efforts, .. } = &mut *actuation;
                add_efforts(actuator, &drive, tendons, pushes, efforts);
            }
        }
        actuation.drives[number] = drive;
    }
    if keeps_efforts {
        let Actuation { pushes, efforts, .. } = &mut *actuation;
        tree::project(model, bodies, links, axes, pushes, efforts);
        limit_joints(model, efforts, forces);
    }
    if forces.wants_damping() {
        add_damping(model, actuation, keeps_efforts, forces);
    }
}

/// What [`follow`] looks at.
#[derive(Clone, Copy)]
struct Scene<'a, T: Real> {
    model: &'a Model<T>,
    state: &'a State<T>,
    bodies: &'a [BodyMotion<T>],
    tendons: &'a Tendons<T>,
}

/// What an actuator with a law of its own does before its limits, and the part of its force
/// that no limit holds back.
// Most models have none, and then this should not be in the way of the rest.
#[inline(never)]
fn follow<T: Real>(
    scene: Scene<'_, T>,
    actuator: &Actuator<T>,
    law: &Law<T>,
    rates: &mut [T],
) -> (Drive<T>, T) {
    let Scene { model, state, bodies, tendons } = scene;
    let (mut drive, mut rest) = if let Law::Orientation(servo) = law {
        (turning::follow(model, *servo, actuator, state, bodies, rates), T::ZERO)
    } else {
        let mut drive = Drive::of(model, actuator, state, bodies, tendons);
        let rest = drive.follow(model, law, actuator, state, rates);
        (drive, rest)
    };
    if !actuator.is_enabled || !model.options().actuation {
        (drive.force, drive.damping, rest) = (T::ZERO, T::ZERO, T::ZERO);
        rates[actuator.activations.clone()].fill(T::ZERO);
    }
    (drive, rest)
}

/// Keeps the force of an actuator in its limits, after those of its tendon.
#[inline]
fn limit<T: Real>(actuator: &Actuator<T>, drive: &mut Drive<T>, tensions: &mut [Tension<T>]) {
    if let Target::Tendon(tendon) = actuator.target
        && let Some(tension) = tensions.get_mut(tendon)
    {
        drive.force = limited(drive.force * tension.share, actuator.force_range);
        tension.force += drive.force;
    } else {
        drive.force = limited(drive.force, actuator.force_range);
    }
}

/// Finds out what part of its force each actuator of a tendon keeps. Together they stay in the
/// limits of the tendon.
#[inline(never)]
fn share_tendons<T: Real>(
    model: &Model<T>,
    state: &State<T>,
    bodies: &[BodyMotion<T>],
    tendons: &Tendons<T>,
    actuation: &mut Actuation<T>,
) {
    let Actuation { tensions, rates, .. } = actuation;
    tensions.fill(Tension { force: T::ZERO, share: T::ONE });
    for actuator in model.actuators() {
        let Target::Tendon(tendon) = actuator.target else { continue };
        let is_on = actuator.is_enabled && model.options().actuation;
        if !is_on || model.tendons()[tendon].actuator_force_range.is_none() {
            continue;
        }
        let force = if let Some(law) = actuator.law {
            let scene = Scene { model, state, bodies, tendons };
            follow(scene, actuator, &model.laws()[law], rates).0.force
        } else {
            let mut drive = Drive::of(model, actuator, state, bodies, tendons);
            drive.push(actuator, input(model, actuator, state).0);
            drive.force
        };
        tensions[tendon].force += force;
    }
    for (tendon, Tension { force, share }) in model.tendons().iter().zip(tensions) {
        if let Some(range) = tendon.actuator_force_range {
            let allowed = range.clamp(*force);
            // As in MuJoCo, limits that leave out zero do not make a force where there is none.
            if allowed != *force && *force != T::ZERO {
                *share = allowed / *force;
            }
        }
        *force = T::ZERO;
    }
}

/// Whether the actuators of a tendon are held back by its limits, so that their force does not
/// change with the speed. The sum of what they keep differs from the limit by rounding.
fn is_held<T: Real>(model: &Model<T>, target: Target<T>, tensions: &[Tension<T>]) -> bool {
    let Target::Tendon(tendon) = target else { return false };
    let Some(tension) = tensions.get(tendon) else { return false };
    model.tendons()[tendon].actuator_force_range.is_some_and(|range| {
        let near = |limit: T| limit.abs() * T::EPSILON * T::from_f64(64.0);
        tension.force <= range.lower + near(range.lower)
            || tension.force >= range.upper - near(range.upper)
    })
}

/// The force of an actuator that commands a rotor, before its gear. Zero if it is off.
pub(crate) fn command<T: Real>(
    model: &Model<T>,
    number: usize,
    state: &State<T>,
    bodies: &[BodyMotion<T>],
    tendons: &Tendons<T>,
    actuation: &mut Actuation<T>,
) -> T {
    let actuator = &model.actuators()[number];
    let drive = &mut actuation.drives[number];
    if let Some(law) = actuator.law {
        let law = &model.laws()[law];
        let scene = Scene { model, state, bodies, tendons };
        let (next, rest) = follow(scene, actuator, law, &mut actuation.rates);
        *drive = next;
        drive.force = limited(drive.force, actuator.force_range) + rest;
        drive.damping = T::ZERO;
        return drive.force;
    }
    *drive = Drive::of(model, actuator, state, bodies, tendons);
    if actuator.is_enabled && model.options().actuation {
        let (input, _) = input(model, actuator, state);
        drive.push(actuator, input);
        drive.force = limited(drive.force, actuator.force_range);
        // It does not push the body, so it does not damp it either.
        drive.damping = T::ZERO;
    }
    drive.force
}

/// What the gain of an actuator multiplies, and how fast its activation changes.
#[inline]
fn input<T: Real>(model: &Model<T>, actuator: &Actuator<T>, state: &State<T>) -> (T, T) {
    let control = limited(state.controls[actuator.controls.start], actuator.control_range);
    let Some(at) = actuator.activation else { return (control, T::ZERO) };
    let Options { timestep, actuation, .. } = *model.options();
    let activation = state.activations[at];
    let rate = if actuation { rate(actuator, control, activation) } else { T::ZERO };
    if actuator.acts_early {
        (next_activation(actuator, activation, rate, timestep), rate)
    } else {
        (activation, rate)
    }
}

fn limited<T: Real>(value: T, range: Option<rustaerial_model::Range<T>>) -> T {
    range.map_or(value, |range| range.clamp(value))
}

/// How fast an activation changes.
fn rate<T: Real>(actuator: &Actuator<T>, control: T, activation: T) -> T {
    match actuator.dynamics {
        _ if !actuator.is_enabled => T::ZERO,
        Dynamics::None => T::ZERO,
        Dynamics::Integrator => control,
        Dynamics::Filter(time) | Dynamics::ExactFilter(time) => {
            (nearest_turn(actuator, control, activation) - activation) / time
        }
    }
}

/// The activation after a step in which it changes at this rate at first.
fn next_activation<T: Real>(actuator: &Actuator<T>, activation: T, rate: T, step: T) -> T {
    let time = match actuator.dynamics {
        // The rate falls to zero in this time constant.
        Dynamics::ExactFilter(time) => time * (T::ONE - (-step / time).exp()),
        _ => step,
    };
    limited(activation + rate * time, actuator.activation_range)
}

/// Of all angles that differ from `angle` by full turns, the one nearest to
/// `to`. Only for actuators whose input is an angle.
fn nearest_turn<T: Real>(actuator: &Actuator<T>, angle: T, to: T) -> T {
    let Some(period) = actuator.period else { return angle };
    angle - period * T::from_f64(((angle - to) / period).to_f64().round())
}

/// Moves the activations by a step. `rates` are those over the step, and `starts` the lengths
/// and velocities of the targets at its start.
pub(crate) fn advance<T: Real>(
    model: &Model<T>,
    from: &[T],
    rates: &[T],
    starts: impl Iterator<Item = [T; 2]>,
    to: &mut [T],
) {
    if !model.options().actuation {
        to.copy_from_slice(from);
        return;
    }
    let step = model.options().timestep;
    for (actuator, [length, speed]) in model.actuators().iter().zip(starts) {
        if let Some(law) = actuator.law {
            laws::advance(&model.laws()[law], actuator, from, rates, speed, step, to);
        } else if let Some(at) = actuator.activation {
            let next = next_activation(actuator, from[at], rates[at], step);
            to[at] = nearest_turn(actuator, next, length);
        }
    }
}

/// The places of the velocities of the joint that a drive acts on, with the
/// force along each.
fn on_velocities<'v, T: Real, V>(
    drive: &Drive<T>,
    values: &'v mut [V],
) -> impl Iterator<Item = (&'v mut V, T)> + use<'v, T, V> {
    values[drive.first..][..drive.velocities].iter_mut().zip(drive.on_joint)
}

fn add_force<T: Real>(
    actuator: &Actuator<T>,
    drive: &Drive<T>,
    tendons: &Tendons<T>,
    forces: &mut Forces<T>,
) {
    if let Target::Tendon(tendon) = actuator.target {
        tendons.push(tendon, actuator.gear[0] * drive.force, forces);
        return;
    }
    for (body, push) in drive.on_bodies {
        forces.bodies_mut()[body].force += push * drive.force;
    }
    for (load, moment) in on_velocities(drive, forces.joints_mut()) {
        load.force += moment * drive.force;
    }
}

/// Takes from the joints what the actuators do beyond the limits.
fn limit_joints<T: Real>(model: &Model<T>, efforts: &mut [T], forces: &mut Forces<T>) {
    for joint in model.joints() {
        if let Some(range) = joint.actuator_force_range {
            let effort = &mut efforts[joint.velocity];
            let allowed = range.clamp(*effort);
            forces.joints_mut()[joint.velocity].force += allowed - *effort;
            *effort = allowed;
        }
    }
}

/// Adds the damping to the bodies and joints that it acts on. That of actuators
/// that couple a chain of joints waits for [`solve_chains`].
fn add_damping<T: Real>(
    model: &Model<T>,
    actuation: &mut Actuation<T>,
    knows_efforts: bool,
    forces: &mut Forces<T>,
) {
    let Actuation { drives, across, efforts, tensions, .. } = actuation;
    across.fill(T::ZERO);
    for (actuator, drive) in model.actuators().iter().zip(drives) {
        if actuator.law.is_none() && drive.damping == T::ZERO {
            continue;
        }
        let law = actuator.law.map(|law| &model.laws()[law]);
        // A force at its limit does not change with the velocity. Motors and servos for
        // attitudes have looked at this already.
        let is_free = matches!(law, Some(Law::DcMotor(_) | Law::Orientation(_)))
            || actuator.force_range.is_none_or(|range| range.has_inside(drive.force));
        let is_free = is_free && !is_held(model, actuator.target, tensions);
        let joint = match actuator.target {
            Target::Joint { joint, .. } if knows_efforts => Some(&model.joints()[joint]),
            _ => None,
        };
        let is_joint_free = joint.is_none_or(|joint| {
            let range = joint.actuator_force_range;
            range.is_none_or(|range| range.has_inside(efforts[joint.velocity]))
        });
        if !is_free {
            drive.damping = T::ZERO;
        }
        if let Some(Law::DcMotor(motor)) = law
            && motor.friction.stiffness > T::ZERO
            && actuator.is_enabled
            && !actuator.commands_rotor
            && model.options().actuation
        {
            // The limits of a motor do not hold back its bearings.
            drive.damping += motor.friction.damping;
        }
        if !is_joint_free {
            drive.damping = T::ZERO;
        }
        let damping = drive.damping;
        if damping == T::ZERO {
            continue;
        }
        if let Some(Law::Orientation(_)) = law {
            turning::add_damping(actuator.coupling, drive, damping, forces);
            continue;
        }
        match actuator.coupling {
            Coupling::Nothing | Coupling::Chain | Coupling::Branches => {}
            Coupling::Single | Coupling::Ball => {
                for (body, push) in drive.on_bodies.into_iter().filter(|(body, _)| *body != 0) {
                    let matrix = SpatialInertia::outer(push) * damping;
                    forces.bodies_mut()[body].damping += matrix.into();
                }
                for (load, moment) in on_velocities(drive, forces.joints_mut()) {
                    load.damping += moment * moment * damping;
                }
            }
        }
        if actuator.coupling == Coupling::Ball {
            let [x, y, z] = drive.on_joint;
            for (at, product) in [x * y, x * z, y * z].into_iter().enumerate() {
                across[drive.first + at] += product * damping;
            }
        }
    }
}

/// The ball joints whose damping is not along their axes, by first velocity.
fn turned_balls<'m, T: Real>(
    model: &'m Model<T>,
    across: &'m [T],
) -> impl Iterator<Item = usize> + 'm {
    let balls = model.joints().iter().filter(|joint| joint.kind == JointKind::Ball);
    let is_turned = |&at: &usize| across[at..at + 3].iter().any(|value| *value != T::ZERO);
    balls.map(|joint| joint.velocity).filter(is_turned)
}

/// The solver wants inertia that acts on each velocity alone. So where the
/// damping of a ball joint couples its velocities, this turns its axes to those
/// in which it does not. `time` is that of implicit damping.
pub(crate) fn turn_balls<T: Real>(model: &Model<T>, workspace: &mut Workspace<T>, time: T) {
    let Workspace { axes, forces, added, tendons, actuation, .. } = workspace;
    let Actuation { across, turns, .. } = actuation;
    for (at, turn) in turned_balls(model, across).zip(turns) {
        let [xy, xz, yz] = [0, 1, 2].map(|i| across[at + i] * time);
        let (xx, yy, zz) = (added[at], added[at + 1], added[at + 2]);
        let (values, vectors) = SymMat3 { xx, yy, zz, xy, xz, yz }.eigen();
        added[at..at + 3].copy_from_slice(&values.to_array());
        *turn = vectors;
        turn_axes(&mut axes[at..at + 3], vectors);
        tendons.turn(at, vectors);
        turn_loads(&mut forces.joints_mut()[at..at + 3], vectors);
    }
}

fn turn_loads<T: Real>(loads: &mut [JointLoad<T>], turn: Mat3<T>) {
    let force = Vec3::new(loads[0].force, loads[1].force, loads[2].force);
    for (load, force) in loads.iter_mut().zip(turn.transpose_mul(force).to_array()) {
        load.force = force;
    }
}

fn turn_axes<T: Real>(axes: &mut [Axis<T>], turn: Mat3<T>) {
    let [a, b, c] = [axes[0].motion, axes[1].motion, axes[2].motion];
    let columns = turn.transpose();
    for (axis, column) in axes.iter_mut().zip([columns.x, columns.y, columns.z]) {
        axis.motion = a * column.x + b * column.y + c * column.z;
    }
}

/// Turns the accelerations back, and also the axes and forces, which sensors still need.
pub(crate) fn turn_balls_back<T: Real>(model: &Model<T>, workspace: &mut Workspace<T>) {
    let Workspace { axes, forces, accelerations, tendons, actuation, .. } = workspace;
    for (at, turn) in turned_balls(model, &actuation.across).zip(&actuation.turns) {
        let turned = *turn * vector(accelerations, at);
        accelerations[at..at + 3].copy_from_slice(&turned.to_array());
        turn_axes(&mut axes[at..at + 3], turn.transpose());
        tendons.turn(at, turn.transpose());
        turn_loads(&mut forces.joints_mut()[at..at + 3], turn.transpose());
    }
}

/// The force of all actuators along each velocity, MuJoCo's `qfrc_actuator`. For the state
/// of the last call of [`apply`].
pub(crate) fn efforts<'w, T: Real>(
    model: &Model<T>,
    bodies: &[BodyMotion<T>],
    links: &[Link<T>],
    axes: &[Axis<T>],
    tendons: &Tendons<T>,
    actuation: &'w mut Actuation<T>,
) -> &'w [T] {
    let Actuation { drives, pushes, efforts, .. } = actuation;
    if keeps_efforts(model) {
        // They are known already, together with the limits.
        return efforts;
    }
    pushes.fill(SpatialForce::ZERO);
    efforts.fill(T::ZERO);
    let drives = model.actuators().iter().zip(drives);
    for (actuator, drive) in drives.filter(|(actuator, _)| !actuator.commands_rotor) {
        add_efforts(actuator, drive, tendons, pushes, efforts);
    }
    tree::project(model, bodies, links, axes, pushes, efforts);
    efforts
}

/// Whether [`apply`] has to find out what the actuators do along each velocity: for the limits of
/// joints, and because only there the pull on contacts is known.
fn keeps_efforts<T: Real>(model: &Model<T>) -> bool {
    model.joints().iter().any(|joint| joint.actuator_force_range.is_some())
        || model.actuators().iter().any(|actuator| matches!(actuator.target, Target::Body(_)))
}

fn add_efforts<T: Real>(
    actuator: &Actuator<T>,
    drive: &Drive<T>,
    tendons: &Tendons<T>,
    pushes: &mut [SpatialForce<T>],
    efforts: &mut [T],
) {
    if let Target::Tendon(tendon) = actuator.target {
        for term in tendons.terms(tendon) {
            efforts[term.velocity] += term.along * actuator.gear[0] * drive.force;
        }
        return;
    }
    for (body, push) in drive.on_bodies {
        pushes[body] += push * drive.force;
    }
    for (effort, moment) in on_velocities(drive, efforts) {
        *effort += moment * drive.force;
    }
}

/// Corrects the accelerations for the damping of actuators that couple a chain
/// of joints.
///
/// Such damping adds `c p p^T` to the inertia, with the moments `p` of the
/// actuator. The solver cannot use that, but the inverse of a matrix with such a
/// change follows from the one without it: J. Sherman, W. J. Morrison,
/// "Adjustment of an inverse matrix corresponding to a change in one element of a
/// given matrix", *Annals of Mathematical Statistics* 21(1), 1950. `time` is that
/// of implicit damping.
pub(crate) fn solve_chains<T: Real>(model: &Model<T>, workspace: &mut Workspace<T>, time: T) {
    let Workspace { bodies, links, axes, added, accelerations, tendons, actuation, .. } = workspace;
    let Actuation { drives, moments, responses, response, pushes, .. } = actuation;
    let size = model.velocity_count();
    let mut done = 0;
    let actuators = model.actuators().iter().zip(drives);
    for (actuator, drive) in actuators.filter(|(actuator, _)| actuator.coupling == Coupling::Chain)
    {
        let strength = drive.damping * time;
        if strength == T::ZERO {
            continue;
        }
        let turns = turning::is_attitude(model, actuator);
        for axis in turning::axes().into_iter().take(if turns { 3 } else { 1 }) {
            let (before, moments) = moments.split_at_mut(done * size);
            let (responses_before, responses) = responses.split_at_mut(done * size);
            let (moments, own) = (&mut moments[..size], &mut responses[..size]);
            moments.fill(T::ZERO);
            pushes.fill(SpatialForce::ZERO);
            // Together this is a unit force of the actuator.
            let unit = if turns {
                turning::torque(model, actuator, bodies, axis)
            } else {
                Drive { force: T::ONE, ..*drive }
            };
            add_efforts(actuator, &unit, tendons, pushes, moments);
            tree::project(model, bodies, links, axes, pushes, moments);
            response.solve(model, bodies, links, axes, added, time, moments, own);
            tendons.correct(own);
            // The change of those before is part of the matrix by now. Each response
            // is kept with its strength over the divisor in it, so that this is one
            // product.
            let earlier = before.chunks_exact(size).zip(responses_before.chunks_exact(size));
            for (moments, scaled) in earlier {
                let along = dot(moments, own);
                add_scaled(own, scaled, -along);
            }
            let along = dot(moments, accelerations);
            let factor = strength / (T::ONE + strength * dot(moments, own));
            for value in &mut *own {
                *value *= factor;
            }
            add_scaled(accelerations, own, -along);
            done += 1;
        }
    }
}

fn dot<T: Real>(a: &[T], b: &[T]) -> T {
    a.iter().zip(b).fold(T::ZERO, |sum, (a, b)| sum + *a * *b)
}

fn add_scaled<T: Real>(to: &mut [T], values: &[T], scale: T) {
    for (to, value) in to.iter_mut().zip(values) {
        *to += *value * scale;
    }
}
