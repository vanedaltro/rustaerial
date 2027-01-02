//! Finds out how fast the rotors of vehicles react, by flying them.

use rustaerial_dynamics::{Workspace, settle_rotors, step};
use rustaerial_math::{Real, Vec3};
use rustaerial_model::{Model, Stages, State};

use super::{Airframe, Vehicle};

/// In seconds. A slower vehicle cannot be flown anyway.
const LONGEST: f64 = 2.0;
/// Enough for a timestep of 0.01 ms. A file can have one that would take for ever.
const MOST_STEPS: usize = 200_000;
/// How many bodies all steps together may move, which takes some seconds. A file can have very
/// many vehicles too.
const MOST_MOVED: usize = 4_000_000;

/// Lets the rotors of all these vehicles hover in still air, asks for a little more, and waits. Gives the
/// [`lag`](Airframe::lag) of each. They fly at the same time, so many take no more steps than one.
///
/// `go_on` is asked before each step, and its error ends the work.
///
/// # Errors
///
/// Which of them is the problem, and what it is.
pub(super) fn measure<T: Real>(
    model: &Model<T>,
    stages: &Stages<T>,
    flyers: &[(&Vehicle, &Airframe<T>)],
    state: &State<T>,
    go_on: &dyn Fn() -> Result<(), String>,
) -> Result<Vec<T>, (usize, String)> {
    let mut lags = vec![T::ZERO; flyers.len()];
    if flyers.is_empty() {
        return Ok(lags);
    }
    let stopped = |problem| (0, problem);
    // Gusts would change the speed of the rotors too.
    let model = &*model.in_still_air();
    let mut state = State { variation: state.variation.clone(), ..State::new(model) };
    state.variation.wind = Vec3::ZERO;
    // The controllers of the model would change the values that are given here.
    for controller in model.controllers() {
        state.properties[controller.numbers.start] = T::ZERO;
    }
    let mut workspace = Workspace::new(model);
    let command = |state: &mut State<T>, is_more: bool| {
        for (vehicle, frame) in flyers {
            let weight = T::from_f64(frame.weight);
            let (tenth, room) = (T::from_f64(0.1), frame.most_thrust / weight - T::ONE);
            let more = T::ONE + tenth.select_less(room, tenth, room * T::HALF);
            let factor = if is_more { more } else { T::ONE };
            for rotor in &frame.rotors {
                let control = rotor.control(rotor.lift * weight * factor);
                state.controls[vehicle.controls[rotor.slot]] = control;
            }
        }
    };
    // The thrust grows with the square of the speed.
    let squares = |state: &State<T>, flyer: usize| -> f64 {
        let rotors = &flyers[flyer].0.rotors;
        rotors.iter().map(|&number| state.rotors[number].speed.to_f64().powi(2)).sum()
    };
    let all = |state: &State<T>| -> Vec<f64> {
        (0..flyers.len()).map(|flyer| squares(state, flyer)).collect()
    };
    go_on().map_err(stopped)?;
    command(&mut state, true);
    if settle_rotors(model, stages, &mut state, &mut workspace).is_err() {
        return Ok(lags);
    }
    let end = all(&state);
    command(&mut state, false);
    if settle_rotors(model, stages, &mut state, &mut workspace).is_err() {
        return Ok(lags);
    }
    let start = all(&state);
    // Actuators without rotors push at once.
    let mut waiting: Vec<(usize, f64)> =
        (0..flyers.len()).filter(|&flyer| end[flyer] > start[flyer]).map(|it| (it, 0.0)).collect();
    command(&mut state, true);
    let timestep = model.options().timestep.to_f64();
    let wanted = 1.0 - (-1.0_f64).exp();
    let bodies = model.bodies().len();
    let most = MOST_STEPS.min(MOST_MOVED / bodies.max(1));
    let mut time = 0.0;
    for _ in 0..most {
        if waiting.is_empty() {
            return Ok(lags);
        }
        go_on().map_err(stopped)?;
        if time >= LONGEST || step(model, stages, &mut state, &mut workspace).is_err() {
            for (flyer, _) in waiting {
                lags[flyer] = T::from_f64(LONGEST);
            }
            return Ok(lags);
        }
        waiting.retain_mut(|(flyer, before)| {
            let (start, end) = (start[*flyer], end[*flyer]);
            let part = (squares(&state, *flyer) - start) / (end - start);
            if part >= wanted {
                let lag = time + timestep * (wanted - *before) / (part - *before);
                lags[*flyer] = T::from_f64(lag);
            }
            *before = part;
            part < wanted
        });
        time += timestep;
    }
    let Some((flyer, _)) = waiting.first() else { return Ok(lags) };
    Err((
        *flyer,
        format!(
            "{most} steps of {timestep:e} s are not enough to find out how fast its rotors react, \
             and more would take too long in a model with {bodies} bodies; use a longer timestep"
        ),
    ))
}
