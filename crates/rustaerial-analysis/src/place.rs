//! Puts a vehicle into the flight that is asked for.

use rustaerial_dynamics::motion;
use rustaerial_flight::{air_at, mach_of_calibrated};
use rustaerial_math::{Quat, Vec3};
use rustaerial_model::{Model, StageInput, State, StateError};

use crate::evaluate::mass_and_center;
use crate::{Flight, SpeedOf};

/// The motion of a vehicle that follows from a flight.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Course {
    /// The acceleration of the origin of the body, in world axes, if the velocity in the axes of
    /// the body does not change.
    pub steady: Vec3<f64>,
    /// How far the centre of mass is from that origin.
    pub center: Vec3<f64>,
}

/// Writes position, attitude and velocity of `body`. `values` are the numbers of a [`Flight`] in
/// their order. Joints are at their places already.
pub(crate) fn place(
    model: &Model<f64>,
    workspace: &mut rustaerial_dynamics::Workspace<f64>,
    state: &mut State<f64>,
    body: usize,
    speed_of: SpeedOf,
    values: &[f64; Flight::COUNT],
) -> Result<Course, StateError> {
    let &[height, speed, climb, track, attack, sideslip, bank, turn_rate, pull_up] = values;
    let about = |[x, y, z]: [f64; 3], angle| Quat::from_axis_angle(Vec3::new(x, y, z), angle);
    // A turn about y by the right-hand rule moves the nose down.
    let path = about([0.0, 0.0, 1.0], track)
        * about([0.0, 1.0, 0.0], -climb)
        * about([1.0, 0.0, 0.0], bank);
    let attitude = path * about([0.0, 0.0, 1.0], sideslip) * about([0.0, 1.0, 0.0], -attack);
    let attitude = attitude.normalized();
    let places = model.bodies()[body].positions.clone();
    state.positions[places.start + 3..places.end].copy_from_slice(&attitude.to_array());
    motion(model, state, workspace)?;
    let (_, center) = mass_and_center(model, state, workspace.bodies(), body);
    let positions = &mut state.positions[places];
    positions[2] = height - center.z;
    let middle = Vec3::new(positions[0], positions[1], positions[2]) + center;
    let input = StageInput {
        model,
        state,
        bodies: workspace.bodies(),
        rotor_accelerations: workspace.rotor_accelerations(),
    };
    let (moving, speed) = match speed_of {
        SpeedOf::Ground => (Vec3::ZERO, speed),
        SpeedOf::Air => (air_at(&input, body, middle).velocity, speed),
        SpeedOf::CalibratedAir => {
            let air = air_at(&input, body, middle);
            let mach = mach_of_calibrated(speed, air.air.pressure);
            (air.velocity, mach * air.air.speed_of_sound)
        }
    };
    let along = path.rotate(Vec3::new(speed, 0.0, 0.0));
    let turning = Vec3::new(0.0, 0.0, turn_rate) + path.rotate(Vec3::new(0.0, -pull_up, 0.0));
    // Without what moves along, which the turn does not change.
    let origin = along - turning.cross(center);
    let velocities = &mut state.velocities[model.bodies()[body].velocities.clone()];
    velocities[..3].copy_from_slice(&(origin + moving).to_array());
    velocities[3..6].copy_from_slice(&attitude.inverse_rotate(turning).to_array());
    Ok(Course { steady: turning.cross(origin), center })
}

/// The height of the centre of mass of a vehicle, and the direction of its nose.
pub(crate) fn height_and_heading(
    model: &Model<f64>,
    workspace: &mut rustaerial_dynamics::Workspace<f64>,
    state: &State<f64>,
    body: usize,
) -> Result<[f64; 2], StateError> {
    motion(model, state, workspace)?;
    let (_, center) = mass_and_center(model, state, workspace.bodies(), body);
    let pose = &workspace.bodies()[body].pose;
    let nose = pose.rotation * Vec3::new(1.0, 0.0, 0.0);
    Ok([pose.position.z + center.z, nose.y.atan2(nose.x)])
}
