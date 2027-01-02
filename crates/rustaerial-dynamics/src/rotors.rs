//! How a step treats rotors and batteries. Their physics is in a force stage;
//! here is only what belongs to integration.
//!
//! Before anything else in a step, the stage computes the speeds at its end. In
//! between, each speed changes evenly. So the momentum that a rotor gains is
//! exactly what its reaction torque takes from the body, whatever the integrator.

use rustaerial_math::Real;
use rustaerial_model::{BatteryState, Model, RotorState, RotorsMut, StageInput, Stages, State};

use crate::Workspace;
use crate::actuation;

/// Memory for rotors and batteries. Empty if the model has none.
#[derive(Clone, Debug)]
pub(crate) struct Rotors<T> {
    /// The force of the actuator that commands each rotor.
    commands: Vec<T>,
    /// How fast each speed changes during the step.
    pub accelerations: Vec<T>,
    /// The start of the step.
    start: Vec<RotorState<T>>,
    start_batteries: Vec<BatteryState<T>>,
    /// The end of the step.
    next: Vec<RotorState<T>>,
    next_batteries: Vec<BatteryState<T>>,
    /// Rates from before, see [`Rotors::extrapolate_rates`] and [`Rotors::join_rates`].
    longer: Vec<T>,
}

impl<T: Real> Rotors<T> {
    pub fn new(model: &Model<T>) -> Self {
        let zeros = vec![T::ZERO; model.rotors().len()];
        let rotors = vec![RotorState::default(); model.rotors().len()];
        let batteries = vec![BatteryState::default(); model.batteries().len()];
        Self {
            commands: zeros.clone(),
            longer: zeros.clone(),
            accelerations: zeros,
            start: rotors.clone(),
            start_batteries: batteries.clone(),
            next: rotors,
            next_batteries: batteries,
        }
    }

    pub fn sizes(&self) -> [usize; 2] {
        [self.next.len(), self.next_batteries.len()]
    }

    /// Sets the speeds in the state to those after `time` in the step.
    pub fn move_speeds(&self, time: T, state: &mut State<T>) {
        let rates = self.start.iter().zip(&self.accelerations);
        for (rotor, (start, rate)) in state.rotors.iter_mut().zip(rates) {
            rotor.speed = start.speed + *rate * time;
        }
    }

    /// Writes the end of the step into the state.
    pub fn finish(&self, state: &mut State<T>) {
        state.rotors.copy_from_slice(&self.next);
        state.batteries.copy_from_slice(&self.next_batteries);
    }

    /// Undoes everything since the start of the step.
    pub fn undo(&self, state: &mut State<T>) {
        state.rotors.copy_from_slice(&self.start);
        state.batteries.copy_from_slice(&self.start_batteries);
    }

    /// Notes the rates, such as those over a step of twice the length.
    pub fn keep_rates(&mut self) {
        self.longer.copy_from_slice(&self.accelerations);
    }

    /// From the rates over a step and over one of twice the length, those without any length.
    pub fn extrapolate_rates(&mut self) {
        for (rate, longer) in self.accelerations.iter_mut().zip(&self.longer) {
            *rate = *rate + (*rate - *longer);
        }
    }

    /// From the rates at a moment that were kept, and those over a timestep: rotors with a speed
    /// controller get to the speed at the end of the step with half its length as lag. Where the
    /// battery or the motor gives no more, they are as slow as they are at this moment.
    pub fn join_rates(&mut self, have_controllers: impl Iterator<Item = bool>) {
        let rates = self.accelerations.iter_mut().zip(&self.longer);
        for ((rate, now), has_controller) in rates.zip(have_controllers) {
            let follows = *rate + *rate;
            *rate = if has_controller && follows.abs() < now.abs() { follows } else { *now };
        }
    }

    /// Takes the speeds, voltages and currents, but no charge.
    pub fn settle(&self, state: &mut State<T>) {
        for (rotor, next) in state.rotors.iter_mut().zip(&self.next) {
            rotor.speed = next.speed;
        }
        for (battery, next) in state.batteries.iter_mut().zip(&self.next_batteries) {
            (battery.voltage, battery.current) = (next.voltage, next.current);
        }
    }
}

/// Lets the stages compute the end of a step of this length. The motion of the
/// bodies must be in the workspace.
pub(crate) fn advance<T: Real>(
    model: &Model<T>,
    stages: &Stages<T>,
    state: &State<T>,
    workspace: &mut Workspace<T>,
    step: T,
) {
    let Workspace { bodies, rotors, tendons, actuation, .. } = workspace;
    let Rotors { commands, accelerations, start, start_batteries, next, next_batteries, .. } =
        rotors;
    for (command, rotor) in commands.iter_mut().zip(model.rotors()) {
        *command = actuation::command(model, rotor.actuator, state, bodies, tendons, actuation);
    }
    for (rotors, batteries) in [(start, start_batteries), (&mut *next, &mut *next_batteries)] {
        rotors.copy_from_slice(&state.rotors);
        batteries.copy_from_slice(&state.batteries);
    }
    // Not known yet, and those of another copy must not count.
    accelerations.fill(T::ZERO);
    let input = StageInput { model, state, bodies, rotor_accelerations: accelerations };
    let mut end = RotorsMut { rotors: next, batteries: next_batteries };
    stages.advance_rotors(&input, step, commands, &mut end);
    let speeds = state.rotors.iter().zip(next);
    for (acceleration, (now, next)) in accelerations.iter_mut().zip(speeds) {
        *acceleration = (next.speed - now.speed) / step;
    }
}
