//! Requests for linear models.

use rustaerial_model::State;
use serde::{Deserialize, Serialize};

use super::Vehicle;
use crate::linear::{
    Coordinate, Input, LinearModel, Linearization, Linearizer, Output, Seen, StateOf, check_size,
};
use crate::{Control, Evaluator, Measure, Number, Trim, TrimError};

/// What a linear model shall have, by names.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct LinearRequest {
    /// The body that flies. The first one that can, if it is empty.
    pub vehicle: String,
    /// Its states, in this order. Without names, all of them: the motion, lags, and what control
    /// systems remember.
    pub states: Vec<String>,
    /// Its inputs, by the [names](super) of actuators and values. Without names, those that the
    /// trim found, or that a trim would.
    pub inputs: Vec<String>,
    /// Its outputs: states, [measures](MEASURES), or values of an aircraft. Without names, all
    /// states.
    pub outputs: Vec<String>,
    /// How many steps of the simulation it goes over. 0 is a model in continuous time.
    pub steps: usize,
}

/// The outputs that every vehicle has besides its states, each with its unit. Angles are in
/// radians.
pub const MEASURES: [(&str, &str, Measure); 11] = [
    ("altitude", "m", Measure::Height),
    ("airspeed", "m/s", Measure::Airspeed),
    ("ground speed", "m/s", Measure::GroundSpeed),
    ("climb rate", "m/s", Measure::ClimbRate),
    ("angle of attack", "rad", Measure::AngleOfAttack),
    ("sideslip", "rad", Measure::Sideslip),
    ("roll", "rad", Measure::Roll),
    ("pitch", "rad", Measure::Pitch),
    ("heading", "rad", Measure::Heading),
    ("load factor", "1", Measure::LoadFactor),
    ("power", "W", Measure::Power),
];

impl LinearRequest {
    /// The linear model around a state. `trim` is the one that gave the state, if there is one.
    /// The evaluator needs [the names](Evaluator::with_names) if there is an aircraft.
    ///
    /// # Errors
    ///
    /// When a name does not exist, and as [`Linearizer`].
    pub fn run(
        &self,
        evaluator: &Evaluator<f64>,
        trim: Option<&Trim>,
        state: &State<f64>,
    ) -> Result<LinearModel, TrimError> {
        let model = evaluator.model();
        let vehicle = Vehicle::named(evaluator, &self.vehicle)?;
        let inputs = if self.inputs.is_empty() {
            let is_free = |control: &&Control| matches!(control.value, Number::Free(_));
            match trim {
                Some(trim) => trim.controls.iter().filter(is_free).cloned().collect(),
                None => vehicle.controls()?,
            }
        } else {
            let control =
                |name: &String| vehicle.control(name)?.ok_or_else(|| vehicle.unknown(name));
            self.inputs.iter().map(control).collect::<Result<Vec<_>, _>>()?
        };
        let inputs: Vec<_> = inputs.into_iter().map(|control| Input::new(control, "")).collect();
        let mut states = Coordinate::motion(model);
        if self.steps == 0 {
            states.extend(Coordinate::lags(model));
            let integrals = Coordinate::integrals(model, evaluator.specs()).into_iter();
            states.extend(
                integrals.filter(|integral| !inputs.iter().any(|input| writes(input, integral))),
            );
        }
        let mut asked = Linearization { states, inputs, outputs: Vec::new() };
        if self.steps == 0 {
            if !self.states.is_empty() {
                let names: Vec<_> = self.states.iter().map(String::as_str).collect();
                asked.take_states(&names)?;
            }
            asked.outputs = self.outputs(&vehicle, &asked.states)?;
            let linear = Linearizer::with_evaluator(evaluator.clone(), &asked)?.at(state)?;
            if !self.states.is_empty() {
                return Ok(linear);
            }
            // The integrals of a controller that is off.
            let is_idle = |number: usize| {
                let of = &asked.states[number].of;
                let is_integral =
                    matches!(of, StateOf::Number(at) if evaluator.integrals().contains(at));
                let row = linear.a.row(number).iter().chain(linear.b.row(number));
                is_integral
                    && row.chain([&linear.drift[number]]).all(|value| *value == 0.0)
                    && (0..linear.a.rows()).all(|row| linear.a[(row, number)] == 0.0)
            };
            let idle: Vec<_> = (0..asked.states.len()).map(is_idle).collect();
            if !idle.contains(&true) {
                return Ok(linear);
            }
            let mut idle = idle.iter();
            asked.states.retain(|_| idle.next() == Some(&false));
            asked.outputs = self.outputs(&vehicle, &asked.states)?;
            return Linearizer::with_evaluator(evaluator.clone(), &asked)?.at(state);
        }
        check_size(asked.states.len())?;
        // What is remembered is found first, so that one can choose among it. An output can be one
        // of that, and has no name yet.
        let known = |name: &&String| {
            let alone = Self { outputs: vec![(*name).clone()], ..Self::default() };
            alone.outputs(&vehicle, &asked.states).is_ok()
        };
        let known = self.outputs.iter().filter(known).cloned().collect();
        let first = Self { outputs: known, ..Self::default() };
        asked.outputs = first.outputs(&vehicle, &asked.states)?;
        let mut linearizer = Linearizer::with_evaluator(evaluator.clone(), &asked)?;
        linearizer.add_memory(evaluator.specs(), state, self.steps)?;
        let mut all = linearizer.asked().clone();
        if !self.states.is_empty() {
            let names: Vec<_> = self.states.iter().map(String::as_str).collect();
            all.take_states(&names)?;
        }
        all.outputs = self.outputs(&vehicle, &all.states)?;
        Linearizer::with_evaluator(evaluator.clone(), &all)?.over_steps(state, self.steps)
    }

    fn outputs(
        &self,
        vehicle: &Vehicle<'_>,
        states: &[Coordinate],
    ) -> Result<Vec<Output>, TrimError> {
        let shown = |number: usize, state: &Coordinate| Output {
            name: state.name.clone(),
            unit: state.unit.clone(),
            factor: 1.0,
            seen: Seen::State(number),
        };
        if self.outputs.is_empty() {
            return Ok(states.iter().enumerate().map(|(at, state)| shown(at, state)).collect());
        }
        let find = |name: &String| {
            if let Some(number) = states.iter().position(|state| state.name == *name) {
                return Ok(shown(number, &states[number]));
            }
            if let Some((_, unit, measure)) = MEASURES.iter().find(|(own, ..)| own == name) {
                return Ok(Output::new(name, unit, vehicle.body, *measure));
            }
            let aircraft = vehicle.aircraft;
            let property =
                aircraft.and_then(|(number, _, spec)| Measure::property(number, spec, name));
            property.map(|measure| Output::new(name, "", vehicle.body, measure)).ok_or_else(|| {
                let names = states.iter().map(|state| state.name.as_str());
                let names: Vec<_> = names.chain(MEASURES.iter().map(|(name, ..)| *name)).collect();
                let or = if aircraft.is_some() { ", or a value of the aircraft" } else { "" };
                TrimError::new(format!(
                    "no output is called '{name}'; there are: {}{or}",
                    names.join(", ")
                ))
            })
        };
        self.outputs.iter().map(find).collect()
    }
}

/// Whether an input writes the number that is a state.
fn writes(input: &Input, state: &Coordinate) -> bool {
    matches!(state.of, StateOf::Number(place) if input.writes(place))
}
