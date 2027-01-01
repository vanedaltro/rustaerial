//! Servos that turn a ball joint, or one place against another, to an attitude.
//!
//! Adapted from the parts for `mjTRN_SO3` in `mj_transmission`, `mj_fwdActuation` and
//! `advanceStart` of MuJoCo 4.2.0, see THIRD-PARTY.md.

use rustaerial_math::{MINIMUM, Mat3, Quat, Real, SpatialForce, SpatialInertia, Vec3};
use rustaerial_model::{
    Actuator, BodyMotion, Coupling, Forces, Law, Model, Orientation, State, Target,
};

use super::{Drive, limited};
use crate::kinematics::{attitude, vector};

/// Whether an actuator has the three outputs of an attitude.
pub(crate) fn is_attitude<T: Real>(model: &Model<T>, actuator: &Actuator<T>) -> bool {
    actuator.law.is_some_and(|law| matches!(model.laws()[law], Law::Orientation(_)))
}

/// Three torques at right angles. Damping of all three is the same in any axes.
pub(crate) fn axes<T: Real>() -> [Vec3<T>; 3] {
    let (zero, one) = (T::ZERO, T::ONE);
    [Vec3::new(one, zero, zero), Vec3::new(zero, one, zero), Vec3::new(zero, zero, one)]
}

/// A torque on the target, in the axes of a ball joint or in those of the world. The place that
/// it is turned against gets the opposite. The force of the drive is one.
pub(crate) fn torque<T: Real>(
    model: &Model<T>,
    actuator: &Actuator<T>,
    bodies: &[BodyMotion<T>],
    torque: Vec3<T>,
) -> Drive<T> {
    let mut drive = Drive { force: T::ONE, ..Drive::default() };
    match actuator.target {
        Target::Joint { joint, .. } => {
            let joint = &model.joints()[joint];
            drive.on_joint = torque.to_array();
            (drive.first, drive.velocities, drive.body) = (joint.velocity, 3, joint.body);
        }
        Target::SiteAgainst { feels: [own, other, _], .. } => {
            // Together they turn nothing that carries both, so the third place stays empty.
            let pushes = [(own, torque), (other, -torque)];
            for (slot, (body, torque)) in drive.on_bodies.iter_mut().zip(pushes) {
                if body != 0 {
                    let torque = bodies[body].pose.rotation.transpose_mul(torque);
                    *slot = (body, SpatialForce::new(torque, Vec3::ZERO));
                }
            }
        }
        // The builder allows nothing else.
        _ => {}
    }
    drive
}

/// What a servo does. Its length is the angle from the reference, its velocity how fast it
/// turns, and its force the size of the torque.
pub(super) fn follow<T: Real>(
    model: &Model<T>,
    servo: Orientation,
    actuator: &Actuator<T>,
    state: &State<T>,
    bodies: &[BodyMotion<T>],
    rates: &mut [T],
) -> Drive<T> {
    // The attitude, how fast it turns in the axes of what turns, and these axes in those that
    // `torque` wants.
    let (now, speed, own) = match actuator.target {
        Target::Joint { joint, .. } => {
            let joint = &model.joints()[joint];
            let speed = vector(&state.velocities, joint.velocity);
            (attitude(&state.positions, joint.position), speed, Mat3::IDENTITY)
        }
        Target::SiteAgainst { site, reference, .. } => {
            let [(own, turning), (other, others)] = [site, reference].map(|place| {
                let BodyMotion { pose, velocity } = &bodies[place.body];
                (pose.rotation * place.frame.rotation, pose.rotation * velocity.angular)
            });
            let now = Quat::from_matrix(other.transpose() * own);
            (now, own.transpose_mul(turning - others), own)
        }
        _ => return Drive::default(),
    };
    let wanted = wanted(model, servo, actuator, state, rates);
    let error = (now.conjugate() * wanted).rotation_vector();
    let [constant, _, by_speed] = actuator.bias;
    let constant = Vec3::new(constant, constant, constant);
    let push = error * actuator.gain[0] + constant + speed * by_speed;
    let size = push.norm();
    let is_limited = actuator.force_range.is_some_and(|range| size >= range.upper);
    let allowed = limited(size, actuator.force_range);
    let direction = if size > T::ZERO { push * (T::ONE / size) } else { push };
    Drive {
        length: now.rotation_vector().norm(),
        velocity: speed.norm(),
        force: allowed,
        damping: if is_limited { T::ZERO } else { -by_speed },
        ..torque(model, actuator, bodies, own * direction)
    }
}

/// The attitude to reach. Also writes how fast the activations change, if there are some.
fn wanted<T: Real>(
    model: &Model<T>,
    servo: Orientation,
    actuator: &Actuator<T>,
    state: &State<T>,
    rates: &mut [T],
) -> Quat<T> {
    let control =
        |at: usize| limited(state.controls[actuator.controls.start + at], actuator.control_range);
    let given = Vec3::new(control(0), control(1), control(2));
    if servo.takes_quaternion {
        let Vec3 { x: w, y: x, z: y } = given;
        let given = Quat::new(w, x, y, control(3));
        let size = given.norm();
        // No attitude at all means the one of the reference, as in MuJoCo.
        return if size < T::from_f64(MINIMUM) { Quat::IDENTITY } else { given.normalized() };
    }
    if !servo.is_integrated {
        return Quat::from_rotation_vector(given);
    }
    let places = actuator.activations.clone();
    rates[places.clone()].copy_from_slice(&given.to_array());
    let mut turn = vector(&state.activations, places.start);
    if actuator.acts_early {
        let next = (turn + given * model.options().timestep).to_array();
        turn = Vec3::from_array(next.map(|value| limited(value, actuator.activation_range)));
    }
    Quat::from_rotation_vector(turn)
}

/// Adds the damping of a servo to what it acts on, unless it couples a chain of joints: then
/// [`solve_chains`](super::solve_chains) does it.
pub(super) fn add_damping<T: Real>(
    coupling: Coupling,
    drive: &Drive<T>,
    damping: T,
    forces: &mut Forces<T>,
) {
    match coupling {
        Coupling::Nothing | Coupling::Chain | Coupling::Branches => {}
        Coupling::Ball => {
            for load in &mut forces.joints_mut()[drive.first..][..drive.velocities] {
                load.damping += damping;
            }
        }
        Coupling::Single => {
            for (body, _) in drive.on_bodies.into_iter().filter(|(body, _)| *body != 0) {
                for axis in axes() {
                    let turn = SpatialInertia::outer(SpatialForce::new(axis, Vec3::ZERO));
                    forces.bodies_mut()[body].damping += (turn * damping).into();
                }
            }
        }
    }
}

/// Replaces a rotation vector of more than half a turn by the one for the same attitude that is
/// shorter, so that it does not grow for ever.
pub(super) fn shorten<T: Real>(turn: &mut [T]) {
    let angle = vector(turn, 0).norm();
    if angle > T::PI {
        let whole = T::TWO * T::PI;
        let scale = (angle - whole * T::from_f64((angle / whole).to_f64().round())) / angle;
        for value in turn {
            *value *= scale;
        }
    }
}
