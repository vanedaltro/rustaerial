use std::sync::Arc;

use rustaerial::math::Vec3;
use rustaerial::model::{ContactMode, JointKind, StateError};
use rustaerial::{Simulation, State};

use crate::session::build;
use crate::{Session, SessionError};

/// How often a better value is tried.
const TRIES: usize = 200;
/// No control value is larger than this.
const MOST: f64 = 1e9;
/// The largest speed that may be left after a step, as a share of what gravity gives.
const STILL: f64 = 1e-9;

impl Session {
    /// The one control value that, given to every actuator, lets the first copy hover
    /// where it is now, with rotors that already turn. A floor or a wall there does not
    /// help it.
    ///
    /// Many vehicles have none, such as one whose rotors carry different loads: then the
    /// result is `None`. So it is with actuators that have an activation, because their
    /// force changes after the first step. The value is tried in a simulation of its own,
    /// and this session stays as it is.
    ///
    /// # Errors
    ///
    /// When there is no memory for that simulation.
    pub fn hover_control(&self) -> Result<Option<f64>, SessionError> {
        let model = self.simulation.model();
        let gravity = model.options().gravity;
        let fall = gravity.norm() * model.options().timestep;
        let is_free = model.joints().first().is_some_and(|joint| joint.kind == JointKind::Free);
        // One step says nothing about a force that follows its control value slowly.
        let is_slow = model.actuators().iter().any(|actuator| !actuator.activations.is_empty());
        if !is_free || model.actuators().is_empty() || is_slow || fall == 0.0 {
            return Ok(None);
        }
        let failed = |error: StateError| SessionError::Engine(error.to_string());
        let mut start = State::new(model);
        self.simulation.states().load(0, &mut start).map_err(failed)?;
        start.velocities.fill(0.0);
        // A controller of the model would give others.
        for controller in model.controllers() {
            start.properties[controller.numbers.start] = 0.0;
        }
        // On the floor, every control value that is too small keeps it still.
        let mut builder = (*self.builder).clone();
        builder.options.constraints.contact = ContactMode::Off;
        let model = Arc::new(build(&builder)?);
        // What constraints need is not the same now.
        let State { warm_start, record, .. } = State::new(&model);
        (start.warm_start, start.record) = (warm_start, record);
        let mut simulation = Simulation::new(model, 1)?;
        // The speeds after one step as a share of what gravity gives: that of the vehicle
        // against gravity, and the largest of all.
        let mut try_control = |control: f64| -> Result<Option<(f64, f64)>, SessionError> {
            let mut state = start.clone();
            state.controls.fill(control);
            simulation.states_mut().store(0, &state).map_err(failed)?;
            simulation.settle_rotors()?;
            simulation.step(1)?;
            if simulation.failures().count() > 0 {
                return Ok(None);
            }
            simulation.states().load(0, &mut state).map_err(failed)?;
            let velocity = Vec3::new(state.velocities[0], state.velocities[1], state.velocities[2]);
            let up = -velocity.dot(gravity) / gravity.norm();
            let most = state.velocities.iter().fold(0.0, |most: f64, speed| most.max(speed.abs()));
            Ok(Some((up / fall, most / fall)))
        };
        // Zero is too little. A value that is too much is found by doubling, unless the
        // actuators have a limit before that.
        let mut little = (0.0, -1.0);
        let mut much: Option<(f64, f64)> = None;
        let mut control = 1.0;
        for index in 0..TRIES {
            let Some((up, most)) = try_control(control)? else { return Ok(None) };
            if most <= STILL {
                return Ok(Some(control));
            }
            let is_new = control != little.0 && much.is_none_or(|much| control != much.0);
            if !is_new || !up.is_finite() || control > MOST {
                break;
            }
            if up < 0.0 {
                little = (control, up);
            } else {
                much = Some((control, up));
            }
            control = match much {
                None => 2.0 * control,
                // A straight line between both is exact where thrust is the control value.
                Some(much) if index % 2 == 0 => {
                    little.0 - little.1 * (much.0 - little.0) / (much.1 - little.1)
                }
                // Halves are sure to come closer.
                Some(much) => f64::midpoint(little.0, much.0),
            };
        }
        Ok(None)
    }
}
