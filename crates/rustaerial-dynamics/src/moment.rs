//! Accelerations at one moment, and not over a step.

use rustaerial_math::Real;
use rustaerial_model::{Model, Rotor, RotorCommand, RotorDrive, Stages, State, StateError};

use crate::Workspace;
use crate::forward::{Implicit, Moment, evaluate, is_free_body, move_bodies};
use crate::rotors;

/// Computes the accelerations as [`forward`](crate::forward()) does, but lets the rotors speed up
/// as they do at this very moment. `forward` takes the mean over the timestep of the model, and
/// that differs for a rotor that is nearly as fast as a step. Linear models need the moment.
///
/// `step` is a short time from which the rate comes, such as 1e-5 s. What is left of its length
/// is of the order of the square of `step` over the time that a rotor needs. This needs 64 bit.
///
/// A motor with a speed controller gets to its speed within one step of the simulation, if the
/// battery allows it, and has no rate at a moment. On its way the rotor turns its body the other way,
/// which has to be somewhere. So it follows with a lag here, of half a timestep: that has the same
/// delay as the even way over a step.
///
/// # Errors
///
/// [`StateError::WrongSize`] if the state is of another model.
pub fn forward_at_moment<T: Real>(
    model: &Model<T>,
    stages: &Stages<T>,
    state: &State<T>,
    workspace: &mut Workspace<T>,
    step: T,
) -> Result<(), StateError> {
    workspace.fit(model, state)?;
    evaluate_moment(model, stages, state, workspace, step);
    Ok(())
}

/// See [`forward_at_moment`]. The sizes were checked.
pub(crate) fn evaluate_moment<T: Real>(
    model: &Model<T>,
    stages: &Stages<T>,
    state: &State<T>,
    workspace: &mut Workspace<T>,
    step: T,
) {
    if !model.rotors().is_empty() {
        move_bodies(model, state, workspace, is_free_body(model));
        rotors::advance(model, stages, state, workspace, step * T::TWO);
        workspace.rotors.keep_rates();
        rotors::advance(model, stages, state, workspace, step);
        workspace.rotors.extrapolate_rates();
        let has_controller = |rotor: &Rotor<T>| {
            matches!(rotor.drive, RotorDrive::Motor { .. })
                && rotor.command != RotorCommand::Throttle
        };
        if model.rotors().iter().any(has_controller) {
            workspace.rotors.keep_rates();
            rotors::advance(model, stages, state, workspace, model.options().timestep);
            workspace.rotors.join_rates(model.rotors().iter().map(has_controller));
        }
    }
    evaluate(model, stages, state, workspace, Implicit::NONE, Moment::Within);
}
