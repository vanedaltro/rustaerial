use rustaerial_math::{Quat, Real, Vec3};
use rustaerial_model::{
    Integrator, Joint, JointKind, Model, Quantity, StageInput, Stages, State, StateError,
};

use crate::Workspace;
use crate::actuation::advance;
use crate::forward::{Implicit, Moment, evaluate, is_free_body, move_bodies};
use crate::kinematics::{attitude, vector};
use crate::{rotors, sensors};

/// What a step keeps besides the accelerations.
#[derive(Clone, Debug)]
pub(crate) struct Memory<T> {
    /// The state at the start of the step.
    positions: Vec<T>,
    velocities: Vec<T>,
    activations: Vec<T>,
    /// The rates at which the positions change, in the places of the velocities.
    rates: Vec<T>,
    mean_rates: Vec<T>,
    mean_accelerations: Vec<T>,
    mean_activation_rates: Vec<T>,
    /// The length and velocity of each actuator at the start of the step.
    drives: Vec<[T; 2]>,
    /// The numbers of aircraft at the start of the step, and after it.
    pub properties: [Vec<T>; 2],
    /// The control values before the controllers of the model gave others.
    controls: Vec<T>,
    /// What the copy keeps of the air after the step, and before it once it is over.
    air: Vec<T>,
}

impl<T: Real> Memory<T> {
    pub fn new(model: &Model<T>) -> Self {
        let zeros = vec![T::ZERO; model.velocity_count()];
        Self {
            positions: vec![T::ZERO; model.position_count()],
            velocities: zeros.clone(),
            activations: vec![T::ZERO; model.activation_count()],
            rates: zeros.clone(),
            mean_rates: zeros.clone(),
            mean_accelerations: zeros,
            mean_activation_rates: vec![T::ZERO; model.activation_count()],
            drives: vec![[T::ZERO; 2]; model.actuators().len()],
            properties: [model.property_start().to_vec(), model.property_start().to_vec()],
            controls: vec![T::ZERO; model.control_count()],
            air: model.air().start.clone(),
        }
    }

    pub fn position_count(&self) -> usize {
        self.positions.len()
    }

    pub fn property_count(&self) -> usize {
        self.properties[0].len()
    }

    pub fn air_count(&self) -> usize {
        self.air.len()
    }
}

/// Makes one step with the integrator and timestep of the model.
///
/// Sensors measure at its start, and what they show afterwards is in the state.
/// [`SensorSpec`](rustaerial_model::SensorSpec) explains it.
///
/// The applied forces, the control values and the masses in the state stay the
/// same during the step, unless the model has controllers, which give control values at its
/// start. Allocates nothing, unless `workspace` was made for a
/// model of another size. Afterwards `workspace` holds what was last calculated
/// within the step, not the motion of the new state.
///
/// # Errors
///
/// - [`StateError::WrongSize`] if the state is of another model.
/// - [`StateError::NotFinite`] if the step gives infinite or NaN values. It names
///   the quantity of the state that already had some, or else the first that
///   got them.
///
/// The state is then as before the call.
pub fn step<T: Real>(
    model: &Model<T>,
    stages: &Stages<T>,
    state: &mut State<T>,
    workspace: &mut Workspace<T>,
) -> Result<(), StateError> {
    workspace.fit(model, state)?;
    workspace.memory.positions.copy_from_slice(&state.positions);
    workspace.memory.velocities.copy_from_slice(&state.velocities);
    workspace.memory.activations.copy_from_slice(&state.activations);
    let has_aircraft = !state.properties.is_empty();
    let has_controllers = !model.controllers().is_empty();
    if has_controllers {
        workspace.memory.controls.copy_from_slice(&state.controls);
        workspace.memory.properties[0].copy_from_slice(&state.properties);
        stages.steer(model, state);
        workspace.memory.properties[1].copy_from_slice(&state.properties);
    } else if has_aircraft {
        for list in &mut workspace.memory.properties {
            list.copy_from_slice(&state.properties);
        }
    }
    let has_controls = has_aircraft && model.has_control_systems();
    if has_controls && !has_past(model, state) {
        begin(model, stages, state, workspace, Implicit::of_step(model));
    }
    let start = state.time;
    match model.options().integrator {
        Integrator::Euler | Integrator::ImplicitFast => euler(model, stages, state, workspace),
        Integrator::RungeKutta4 => runge_kutta(model, stages, state, workspace),
    }
    state.time = start;
    let has_rotors = !state.rotors.is_empty();
    if has_rotors {
        workspace.rotors.finish(state);
    }
    let has_sensors = !model.sensors().is_empty();
    let is_measured = !has_sensors || workspace.sensors.is_finite(model, state);
    if has_aircraft {
        state.properties.copy_from_slice(&workspace.memory.properties[1]);
    }
    // The control systems run where the next step begins, in the air of that moment.
    let changes_air = !model.air().is_lasting();
    if changes_air {
        std::mem::swap(&mut state.air, &mut workspace.memory.air);
    }
    let is_done = is_measured
        && state.is_finite()
        && (!has_controls || control_after(model, stages, state, workspace));
    if is_done {
        if has_sensors {
            workspace.sensors.finish(model, state);
        }
        if workspace.constraints.is_on() {
            let Workspace { constraints, accelerations, .. } = &*workspace;
            let last =
                if constraints.is_active() { &constraints.accelerations } else { accelerations };
            state.warm_start.copy_from_slice(last);
        }
        if let Some(record) = &mut state.record {
            record.include(workspace.record);
        }
        state.advance(model.options().timestep);
        return Ok(());
    }
    let is_finite = |values: &[T]| values.iter().all(|value| value.is_finite());
    // Rotors come first in a step, so they are the cause.
    let is_rotor_finite = state.rotors.iter().all(|rotor| rotor.speed.is_finite());
    let result = if !is_rotor_finite {
        Quantity::Rotors
    } else if !is_finite(&state.velocities) {
        Quantity::Velocities
    } else if !is_finite(&state.positions) {
        Quantity::Positions
    } else if !is_finite(&state.activations) {
        Quantity::Activations
    } else if !is_finite(&state.properties) {
        Quantity::Properties
    } else if !is_finite(&state.air) {
        Quantity::Air
    } else if is_measured {
        Quantity::Batteries
    } else {
        Quantity::SensorValues
    };
    if has_rotors {
        workspace.rotors.undo(state);
    }
    state.positions.copy_from_slice(&workspace.memory.positions);
    state.velocities.copy_from_slice(&workspace.memory.velocities);
    state.activations.copy_from_slice(&workspace.memory.activations);
    if has_aircraft {
        state.properties.copy_from_slice(&workspace.memory.properties[0]);
    }
    if has_controllers {
        state.controls.copy_from_slice(&workspace.memory.controls);
    }
    if changes_air {
        std::mem::swap(&mut state.air, &mut workspace.memory.air);
    }
    Err(StateError::NotFinite { quantity: state.not_finite().unwrap_or(result) })
}

/// Gives every rotor the speed that it reaches in the end with the control values
/// and the motion of the state, and every battery the voltage and current that
/// belong to it. Uses no time and no charge.
///
/// A new state has rotors that stand still, so a vehicle would fall until they turn
/// fast enough. After this call it can begin in flight.
///
/// # Errors
///
/// - [`StateError::WrongSize`] if the state is of another model.
/// - [`StateError::NotFinite`] if a speed, voltage or current would be infinite or
///   NaN. The state is then as before the call.
pub fn settle_rotors<T: Real>(
    model: &Model<T>,
    stages: &Stages<T>,
    state: &mut State<T>,
    workspace: &mut Workspace<T>,
) -> Result<(), StateError> {
    workspace.fit(model, state)?;
    if state.rotors.is_empty() {
        return Ok(());
    }
    move_bodies(model, state, workspace, is_free_body(model));
    rotors::advance(model, stages, state, workspace, T::ONE / T::ZERO);
    workspace.rotors.settle(state);
    if state.is_finite() {
        return Ok(());
    }
    workspace.rotors.undo(state);
    let quantity = state.not_finite().unwrap_or(Quantity::Rotors);
    Err(StateError::NotFinite { quantity })
}

/// Runs the control systems of aircraft at the start of a flight, if they did not run yet, and
/// changes their numbers in the state. The first [`step`] does it by itself, so this is only to
/// see before it what they do. It changes nothing in models without control systems.
///
/// Like JSBSim, this runs them twice and computes the forces in between, because they see some of
/// these one step late.
///
/// # Errors
///
/// - [`StateError::WrongSize`] if the state is of another model.
/// - [`StateError::NotFinite`] if a number would be NaN. The state is then as before the call.
pub fn start_control_systems<T: Real>(
    model: &Model<T>,
    stages: &Stages<T>,
    state: &mut State<T>,
    workspace: &mut Workspace<T>,
) -> Result<(), StateError> {
    workspace.fit(model, state)?;
    if !model.has_control_systems() || has_past(model, state) {
        return Ok(());
    }
    for list in &mut workspace.memory.properties {
        list.copy_from_slice(&state.properties);
    }
    begin(model, stages, state, workspace, Implicit::of_step(model));
    if state.properties.iter().all(|value| value.is_finite()) {
        return Ok(());
    }
    state.properties.copy_from_slice(&workspace.memory.properties[0]);
    Err(StateError::NotFinite { quantity: Quantity::Properties })
}

/// Whether the aircraft remember a step before.
pub(crate) fn has_past<T: Real>(model: &Model<T>, state: &State<T>) -> bool {
    model.aircraft().iter().all(|aircraft| state.properties[aircraft.numbers.start] != T::ZERO)
}

/// See [`start_control_systems`]. The state and the memory have the same numbers of aircraft.
#[inline(never)]
pub(crate) fn begin<T: Real>(
    model: &Model<T>,
    stages: &Stages<T>,
    state: &mut State<T>,
    workspace: &mut Workspace<T>,
    implicit: Implicit<T>,
) {
    move_bodies(model, state, workspace, is_free_body(model));
    control(model, stages, state, workspace, T::ZERO);
    evaluate(model, stages, state, workspace, implicit, Moment::Start);
    note(model, stages, state, workspace);
    control(model, stages, state, workspace, T::ZERO);
}

/// Runs the control systems at the end of a step, where the next one begins. Returns whether all
/// numbers are finite. The time stays that of the start.
#[inline(never)]
fn control_after<T: Real>(
    model: &Model<T>,
    stages: &Stages<T>,
    state: &mut State<T>,
    workspace: &mut Workspace<T>,
) -> bool {
    let timestep = model.options().timestep;
    let clock = (state.time, state.time_carry, state.steps);
    // Their time and random numbers are those of the next step.
    state.advance(timestep);
    move_bodies(model, state, workspace, is_free_body(model));
    control(model, stages, state, workspace, timestep);
    (state.time, state.time_carry, state.steps) = clock;
    state.properties.iter().all(|value| value.is_finite())
}

/// Runs the control systems on what is noted for the next step, with the motion in the workspace.
/// Afterwards the state has the same numbers.
pub(crate) fn control<T: Real>(
    model: &Model<T>,
    stages: &Stages<T>,
    state: &mut State<T>,
    workspace: &mut Workspace<T>,
    elapsed: T,
) {
    let Workspace { bodies, forces, rotors, memory, .. } = workspace;
    let input = StageInput { model, state, bodies, rotor_accelerations: &rotors.accelerations };
    stages.control(&input, forces.aircraft_mut().0, elapsed, &mut memory.properties[1]);
    state.properties.copy_from_slice(&memory.properties[1]);
}

/// Lets the stages note what the next step needs. Returns whether this is the first step.
pub(crate) fn note<T: Real>(
    model: &Model<T>,
    stages: &Stages<T>,
    state: &State<T>,
    workspace: &mut Workspace<T>,
) -> bool {
    let Workspace { bodies, forces, rotors, accelerations, memory, .. } = workspace;
    let input = StageInput { model, state, bodies, rotor_accelerations: &rotors.accelerations };
    stages.remember(&input, forces, accelerations, &mut memory.properties[1])
}

/// Notes what aircraft need in the next step, after the start of this one was computed. The
/// first step has nothing from before, so its start is computed again with what was noted.
///
/// Apart from the integrators, so that models without aircraft do not feel it.
#[inline(never)]
fn note_start<T: Real>(
    model: &Model<T>,
    stages: &Stages<T>,
    state: &mut State<T>,
    workspace: &mut Workspace<T>,
    implicit: Implicit<T>,
) {
    if note(model, stages, state, workspace) {
        state.properties.copy_from_slice(&workspace.memory.properties[1]);
        evaluate(model, stages, state, workspace, implicit, Moment::Start);
        note(model, stages, state, workspace);
    }
}

/// Lets what the copy keeps of the air go on by a step. The state changes only when the step is
/// over, so that all parts of it see the same gust.
#[inline(never)]
fn advance_air<T: Real>(
    model: &Model<T>,
    stages: &Stages<T>,
    state: &State<T>,
    workspace: &mut Workspace<T>,
) {
    let Workspace { bodies, rotors, memory, .. } = workspace;
    let input = StageInput { model, state, bodies, rotor_accelerations: &rotors.accelerations };
    memory.air.copy_from_slice(&state.air);
    stages.advance_air(&input, model.options().timestep, &mut memory.air);
}

/// First the velocities, then the positions with the new velocities. This makes
/// Euler's method keep the energy of an oscillation on average, as in MuJoCo.
fn euler<T: Real>(
    model: &Model<T>,
    stages: &Stages<T>,
    state: &mut State<T>,
    workspace: &mut Workspace<T>,
) {
    let time = model.options().timestep;
    let implicit = Implicit::of_step(model);
    evaluate(model, stages, state, workspace, implicit, Moment::Start);
    if !state.properties.is_empty() {
        note_start(model, stages, state, workspace, implicit);
    }
    if !model.sensors().is_empty() {
        sensors::measure_due(model, stages, state, workspace, implicit);
    }
    if !model.air().is_lasting() {
        advance_air(model, stages, state, workspace);
    }
    let Workspace { accelerations, actuation, memory, .. } = workspace;
    add(&memory.velocities, accelerations, time, &mut state.velocities);
    move_positions(model, &memory.positions, &state.velocities, time, &mut state.positions);
    if !state.activations.is_empty() {
        let starts = actuation.drives.iter().map(|drive| [drive.length, drive.velocity]);
        let Memory { activations, .. } = &*memory;
        advance(model, activations, &actuation.rates, starts, &mut state.activations);
    }
}

/// The classical method: E. Hairer, S. P. Nørsett, G. Wanner, *Solving Ordinary
/// Differential Equations I*, Springer 1993, section II.1.
fn runge_kutta<T: Real>(
    model: &Model<T>,
    stages: &Stages<T>,
    state: &mut State<T>,
    workspace: &mut Workspace<T>,
) {
    let (step, start) = (model.options().timestep, state.time);
    let (outer, inner) = (T::from_f64(1.0 / 6.0), T::from_f64(1.0 / 3.0));
    // Without them there is nothing to do for the actuators here.
    let has_activations = !state.activations.is_empty();
    // Rates of another copy could be infinite, and zero times that is NaN.
    workspace.memory.rates.fill(T::ZERO);
    workspace.memory.mean_rates.fill(T::ZERO);
    workspace.memory.mean_accelerations.fill(T::ZERO);
    workspace.memory.mean_activation_rates.fill(T::ZERO);
    for (part, weight) in [(T::ZERO, outer), (T::HALF, inner), (T::HALF, inner), (T::ONE, outer)] {
        let time = part * step;
        // The start of the first is the state itself.
        if part > T::ZERO {
            let Workspace { accelerations, actuation, memory, .. } = &*workspace;
            add(&memory.velocities, accelerations, time, &mut state.velocities);
            if has_activations {
                add(&memory.activations, &actuation.rates, time, &mut state.activations);
            }
            move_positions(model, &memory.positions, &memory.rates, time, &mut state.positions);
            workspace.rotors.move_speeds(time, state);
            state.time = start + time;
        }
        let moment = if part == T::ZERO { Moment::Start } else { Moment::Within };
        evaluate(model, stages, state, workspace, Implicit::NONE, moment);
        if moment == Moment::Start && !state.properties.is_empty() {
            note_start(model, stages, state, workspace, Implicit::NONE);
        }
        if moment == Moment::Start && !model.sensors().is_empty() {
            sensors::measure_due(model, stages, state, workspace, Implicit::NONE);
        }
        if moment == Moment::Start && !model.air().is_lasting() {
            advance_air(model, stages, state, workspace);
        }
        let Workspace { accelerations, actuation, memory, .. } = &mut *workspace;
        if has_activations {
            if part == T::ZERO {
                for (start, drive) in memory.drives.iter_mut().zip(&actuation.drives) {
                    *start = [drive.length, drive.velocity];
                }
            }
            for (mean, rate) in memory.mean_activation_rates.iter_mut().zip(&actuation.rates) {
                *mean += weight * *rate;
            }
        }
        set_rates(model, &state.velocities, time, &mut memory.rates);
        for (mean, rate) in memory.mean_rates.iter_mut().zip(&memory.rates) {
            *mean += weight * *rate;
        }
        for (mean, acceleration) in memory.mean_accelerations.iter_mut().zip(accelerations) {
            *mean += weight * *acceleration;
        }
    }
    let memory = &workspace.memory;
    add(&memory.velocities, &memory.mean_accelerations, step, &mut state.velocities);
    move_positions(model, &memory.positions, &memory.mean_rates, step, &mut state.positions);
    if has_activations {
        let Memory { activations, mean_activation_rates: rates, drives, .. } = memory;
        advance(model, activations, rates, drives.iter().copied(), &mut state.activations);
    }
}

/// `to = from + rates * time`
fn add<T: Real>(from: &[T], rates: &[T], time: T, to: &mut [T]) {
    for ((to, from), rate) in to.iter_mut().zip(from).zip(rates) {
        *to = *from + *rate * time;
    }
}

/// Where the first of the three angular velocities of a joint is, if it has an
/// attitude.
fn turning<T>(joint: &Joint<T>) -> Option<usize> {
    match joint.kind {
        JointKind::Free => Some(3),
        JointKind::Ball => Some(0),
        JointKind::Hinge | JointKind::Slide => None,
    }
}

/// The positions after moving for `time` with constant `rates`. An attitude
/// turns about an axis that is fixed in the body, which is exact for a constant
/// angular velocity.
fn move_positions<T: Real>(model: &Model<T>, from: &[T], rates: &[T], time: T, to: &mut [T]) {
    for joint in model.joints() {
        let turning = turning(joint);
        // An attitude comes last and has as many numbers before it as the angular
        // velocity.
        let straight = turning.unwrap_or(1);
        let (at, rate) = (joint.position, joint.velocity);
        add(&from[at..][..straight], &rates[rate..], time, &mut to[at..]);
        if turning.is_some() {
            let (at, rate) = (at + straight, rate + straight);
            let turned = attitude(from, at).integrated(vector(rates, rate), time);
            to[at..at + 4].copy_from_slice(&turned.to_array());
        }
    }
}

/// Replaces the rates of one stage by those of the next, which moved for `time`
/// with the former.
///
/// These are the velocities, except for attitudes. A stage describes an attitude
/// by the shortest rotation vector `u` since the start of the step, and its rate
/// of change is not the angular velocity `w` but
///
/// ```text
/// w + u x w / 2 + c u x (u x w),   c = (1 - (|u|/2) / tan(|u|/2)) / |u|^2
/// ```
///
/// H. Munthe-Kaas, "High order Runge-Kutta methods on manifolds", *Applied
/// Numerical Mathematics* 29(1), 1999. The average of the angular velocities
/// themselves would only be of second order.
fn set_rates<T: Real>(model: &Model<T>, velocities: &[T], time: T, rates: &mut [T]) {
    for joint in model.joints() {
        let velocity = joint.velocity;
        let Some(straight) = turning(joint) else {
            rates[velocity] = velocities[velocity];
            continue;
        };
        rates[velocity..][..straight].copy_from_slice(&velocities[velocity..][..straight]);
        let at = velocity + straight;
        let mut turn = vector(rates, at) * time;
        if turn.dot(turn) > T::PI * T::PI {
            // Longer vectors describe the same attitude, but the formula grows
            // without limit towards a full turn. MuJoCo takes the shortest too.
            turn = Quat::from_rotation_vector(turn).rotation_vector();
        }
        let rate = rate_of_rotation_vector(turn, vector(velocities, at));
        rates[at..at + 3].copy_from_slice(&rate.to_array());
    }
}

fn rate_of_rotation_vector<T: Real>(turn: Vec3<T>, angular: Vec3<T>) -> Vec3<T> {
    let n = T::from_f64;
    let square = turn.dot(turn);
    let factor = if square < n(1e-4) {
        // The formula would divide zero by zero. The next term of this series is
        // below 1e-12.
        n(1.0 / 12.0) + square * n(1.0 / 720.0)
    } else {
        let half = square.sqrt() * T::HALF;
        let (sin, cos) = half.sin_cos();
        (T::ONE - half * cos / sin) / square
    };
    let once = turn.cross(angular);
    angular + once * T::HALF + turn.cross(once) * factor
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The definition: while the rotation vector changes with this rate, the
    /// attitude turns with the angular velocity.
    #[test]
    fn the_rate_of_a_rotation_vector_gives_the_angular_velocity() {
        let axis = Vec3::new(0.6, -0.48, 0.64);
        let angular = Vec3::new(-0.7, 1.1, 0.4);
        // Around the change of formula at 0.01, and up to a large turn.
        for angle in [0.0, 1e-5, 0.00999, 0.01001, 0.3, 3.0] {
            let turn = axis * angle;
            let rate = rate_of_rotation_vector(turn, angular);
            // Central difference: the error is about time^2 = 1e-10, and that of
            // rounding 1e-16 / time = 1e-11.
            let time = 1e-5;
            let at = |time: f64| Quat::from_rotation_vector(turn + rate * time);
            let turned = (at(-time).conjugate() * at(time)).rotation_vector();
            let error = (turned * (0.5 / time) - angular).norm();
            assert!(error < 1e-9, "{angle}: {error:e}");
        }
    }

    #[test]
    fn both_formulas_meet_in_32_bit() {
        let angular = Vec3::new(-0.7_f32, 1.1, 0.4);
        let at = |angle: f32| rate_of_rotation_vector(Vec3::new(0.0, angle, 0.0), angular);
        // The rates differ by the change of angle, 2e-6, and by rounding.
        assert!((at(0.009999) - at(0.010001)).norm() < 3e-6);
    }
}
