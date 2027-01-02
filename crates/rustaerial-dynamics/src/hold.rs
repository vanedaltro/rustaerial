//! What aircraft remember, while nothing moves.

use rustaerial_math::Real;
use rustaerial_model::aircraft::{Aircraft, StepAt};
use rustaerial_model::{Model, StageInput, Stages, State, StateError};

use crate::Workspace;
use crate::forward::{Implicit, Moment, evaluate};
use crate::moment::evaluate_moment;
use crate::step::{begin, control, has_past, note};

/// For how long [`hold`] lets go on what.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Hold<T> {
    /// The time for control systems, in seconds. Longer than a timestep.
    pub time: T,
    /// The time for what adds up in them without end: integrals, and the drift of sensors. Zero
    /// keeps these as they are.
    pub growth: T,
    /// Whether the velocity in the axes of the body counts as constant, as in steady flight.
    /// Otherwise the forces get to know how it changes: some depend on how fast the angle of
    /// attack does.
    pub is_steady: bool,
    /// Whether the speeds of engines stay as they are. Otherwise each engine gets the speed that
    /// it reaches in the end.
    pub keeps_engines: bool,
    /// The short step of [`forward_at_moment`](crate::forward_at_moment()), if rotors speed up as
    /// they do at this moment. `None` lets them do it as in a step.
    pub moment: Option<T>,
}

/// Computes the accelerations as [`forward`](crate::forward()) does. Then it lets everything that
/// aircraft remember go on, while the vehicle stays where it is and as fast as it is: control
/// systems, the speeds of engines, and what functions see one step late.
///
/// If this changes nothing, all of it is in its steady state, and so are the accelerations in the
/// workspace. `rustaerial-analysis` calls it until that is so. Delays and engines are at their end
/// after each call.
///
/// Rotors and batteries stay as they are, see [`settle_rotors`](crate::settle_rotors). The time of
/// the state does not go on, and random numbers stay the same. Without aircraft this is `forward`.
///
/// # Errors
///
/// [`StateError::WrongSize`] if the state is of another model. Values that are not finite can be
/// in the state afterwards; ask [`State::is_finite`].
pub fn hold<T: Real>(
    model: &Model<T>,
    stages: &Stages<T>,
    state: &mut State<T>,
    workspace: &mut Workspace<T>,
    hold: &Hold<T>,
) -> Result<(), StateError> {
    workspace.fit(model, state)?;
    let compute = |state: &State<T>, workspace: &mut Workspace<T>| match hold.moment {
        Some(step) => evaluate_moment(model, stages, state, workspace, step),
        None => evaluate(model, stages, state, workspace, Implicit::NONE, Moment::Start),
    };
    if model.aircraft().is_empty() {
        compute(state, workspace);
        return Ok(());
    }
    for list in &mut workspace.memory.properties {
        list.copy_from_slice(&state.properties);
    }
    let has_controls = model.has_control_systems();
    if has_controls && !has_past(model, state) {
        begin(model, stages, state, workspace, Implicit::NONE);
        // These runs see values that are not there yet, and an integral would keep what they add.
        let [start, now] = &mut workspace.memory.properties;
        for place in model.aircraft().iter().flat_map(|aircraft| &aircraft.control.integrals) {
            state.properties[*place] = start[*place];
            now[*place] = start[*place];
        }
    }
    compute(state, workspace);
    note(model, stages, state, workspace);
    if hold.is_steady {
        for aircraft in model.aircraft() {
            let rates = aircraft.numbers.start + Aircraft::<T>::RATES;
            workspace.memory.properties[1][rates..rates + 3].fill(T::ZERO);
        }
    }
    if has_controls {
        // Every channel runs once, and its run stands for this time, also if it skips steps else.
        set_timesteps(model, workspace, |step| if step.grows { hold.growth } else { hold.time });
        control(model, stages, state, workspace, hold.time);
        // The registers belong to the next step again.
        let timestep = model.options().timestep;
        set_timesteps(model, workspace, |step| timestep * T::from_f64(step.count));
    } else {
        state.properties.copy_from_slice(&workspace.memory.properties[1]);
    }
    let Workspace { bodies, rotors, memory, .. } = workspace;
    if hold.keeps_engines {
        let [start, now] = &mut memory.properties;
        for aircraft in model.aircraft() {
            for engine in &aircraft.engines {
                let place = aircraft.stored + engine.speed;
                now[place] = start[place];
            }
        }
    } else {
        let input = StageInput { model, state, bodies, rotor_accelerations: &rotors.accelerations };
        stages.settle(&input, &mut memory.properties[1]);
    }
    state.properties.copy_from_slice(&memory.properties[1]);
    Ok(())
}

/// Tells the components of control systems how long it is from one run to the next.
fn set_timesteps<T: Real>(
    model: &Model<T>,
    workspace: &mut Workspace<T>,
    time: impl Fn(&StepAt) -> T,
) {
    let (works, _) = workspace.forces.aircraft_mut();
    for (aircraft, work) in model.aircraft().iter().zip(works) {
        for step in &aircraft.control.timesteps {
            work.registers[step.register.index()] = time(step);
        }
    }
}
