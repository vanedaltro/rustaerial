//! Finds what a vehicle remembers from step to step.

use rustaerial_model::State;
use rustaerial_model::aircraft::AircraftSpec;

use super::coordinate::{Coordinate, StateOf, delays};
use super::eigen::LARGEST;
use super::linearizer::Linearizer;
use super::model::LinearModel;
use crate::TrimError;
use crate::names::name_of_number;

/// What counts as a number that only keeps its value.
const SAME: f64 = 1e-9;

/// The states of the linearizer, and all further ones that matter in so many steps.
///
/// It computes the model with all numbers that an aircraft keeps, which are some hundreds, and
/// leaves out those without an effect.
pub(super) fn add(
    linearizer: &Linearizer,
    specs: &[AircraftSpec],
    state: &State<f64>,
    steps: usize,
) -> Result<Vec<Coordinate>, TrimError> {
    let model = linearizer.evaluator().model();
    let mut states = linearizer.asked().states.clone();
    let own = states.len();
    let mut add = |coordinate: Coordinate| {
        if !states[..own].iter().any(|state| state.of == coordinate.of) {
            states.push(coordinate);
        }
    };
    (0..model.rotors().len()).for_each(|rotor| add(Coordinate::rotor(model, rotor)));
    // These count steps, or say where something is, and mean nothing in between.
    let mut counters: Vec<usize> = Vec::new();
    let mut rings = Vec::new();
    for aircraft in model.aircraft() {
        counters.push(aircraft.numbers.start);
        let control = &aircraft.control;
        for register in control.channels.iter().filter_map(|channel| channel.counter) {
            let slot = control.slots.iter().find(|slot| slot.register == register);
            counters.extend(slot.map(|slot| slot.place));
        }
    }
    for (first, length) in delays(model) {
        rings.push(first..=first + length);
        if length > LARGEST {
            return Err(TrimError::new(format!(
                "a delay of a control system has {length} steps, and a linear model can have at \
                 most {LARGEST} states; take a longer timestep"
            )));
        }
        for age in 0..length {
            let name =
                format!("{}, {age} runs before its end", name_of_number(model, specs, first));
            add(Coordinate::new(name, "", StateOf::Delayed { first, length, age }));
        }
    }
    for aircraft in model.aircraft() {
        for place in aircraft.numbers.clone() {
            // What an input writes stays as it is in between, and is no memory.
            let is_written = linearizer.asked().inputs.iter().any(|input| input.writes(place));
            if !is_written
                && !counters.contains(&place)
                && !rings.iter().any(|ring| ring.contains(&place))
            {
                let name = name_of_number(model, specs, place);
                add(Coordinate::new(name, "", StateOf::Number(place)));
            }
        }
    }
    check_size(states.len())?;
    let linear = linearizer.with_states(states.clone())?.over_steps(state, steps)?;
    let is_needed = needed(&linear, own);
    let mut numbers = is_needed.iter();
    states.retain(|_| numbers.next() == Some(&true));
    Ok(states)
}

/// Refuses more states than a model over steps can begin with. Those that do not matter are only
/// known once the whole model was computed.
pub(crate) fn check_size(states: usize) -> Result<(), TrimError> {
    if states <= LARGEST {
        return Ok(());
    }
    Err(TrimError::new(format!(
        "over steps, a linear model can have at most {LARGEST} states, and begins with all {states} \
         of the whole model; to choose some does not help here, but a model in continuous time does, \
         or a smaller model"
    )))
}

/// Which states matter for the first `own` ones and the outputs, and are not always the same.
fn needed(linear: &LinearModel, own: usize) -> Vec<bool> {
    let size = linear.a.rows();
    let mut changes = vec![true; size];
    loop {
        // What only follows from itself and from constants is a constant too, or dies out at once.
        let is_constant = |state: usize| {
            let row = linear.a.row(state).iter().enumerate();
            let mut others = row.filter(|(other, _)| *other != state && changes[*other]);
            let itself = linear.a[(state, state)];
            others.all(|(_, value)| value.abs() < SAME)
                && linear.b.row(state).iter().all(|value| *value == 0.0)
                && (itself == 0.0 || (itself - 1.0).abs() < SAME)
        };
        let Some(state) = (own..size).find(|state| changes[*state] && is_constant(*state)) else {
            break;
        };
        changes[state] = false;
    }
    let mut is_needed: Vec<_> = (0..size)
        .map(|state| {
            let is_seen = (0..linear.c.rows()).any(|output| linear.c[(output, state)] != 0.0);
            state < own || (is_seen && changes[state])
        })
        .collect();
    let mut next: Vec<_> = (0..size).filter(|state| is_needed[*state]).collect();
    while let Some(state) = next.pop() {
        for (other, value) in linear.a.row(state).iter().enumerate() {
            if *value != 0.0 && changes[other] && !is_needed[other] {
                is_needed[other] = true;
                next.push(other);
            }
        }
    }
    is_needed
}
