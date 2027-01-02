//! Computes linear models by differences.

use std::f64::consts::{PI, TAU};
use std::sync::Arc;

use rustaerial_model::aircraft::AircraftSpec;
use rustaerial_model::{Model, State, StateError};

use super::coordinate::{Chart, StateOf, check};
use super::eigen::LARGEST;
use super::model::{Check, LinearModel, Matrix, Signal};
use super::{Linearization, Seen, memory};
use crate::evaluate::Lags;
use crate::{Evaluator, Measure, Number, TrimError};

/// The steps that are tried are the size of a number, or 1 if it is smaller, times these. Each is
/// a quarter of the one before, from 8e-3 to 3e-8.
const LARGEST_STEP: f64 = 1.0 / 128.0;
const STEPS: i32 = 10;
/// What counts as no change at all, for each unit of a result. A few times the rounding of a sum
/// of forces.
const NOTHING: f64 = 1e-12;
/// A column whose largest number is below this counts as one without effect, in which nothing has to
/// be right to many digits.
const SMALL: f64 = 1e-2;
/// The most steps of the engine between two of the linear model.
const MOST_STEPS: usize = 1_000_000;
/// After how many steps the evaluator is asked whether to go on.
const ASK_EVERY: usize = 64;

/// Computes [linear models](LinearModel) of one vehicle around any states.
#[derive(Clone, Debug)]
pub struct Linearizer {
    evaluator: Evaluator<f64>,
    asked: Linearization,
}

/// Whether the model is one in continuous time, or how many steps of the engine it has in one.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Time {
    Continuous,
    Steps(usize),
}

/// What is needed for the values next to a state.
struct Problem<'a> {
    evaluator: &'a mut Evaluator<f64>,
    asked: &'a Linearization,
    time: Time,
    of: Vec<StateOf>,
    lags: Lags<f64>,
    /// Where the vehicle is, and where it is after the steps.
    start: Chart,
    end: Chart,
    state: State<f64>,
    /// The inputs there, in the unit of their control.
    inputs: Vec<f64>,
}

impl Linearizer {
    /// For a model with everything that is in it, but for its controllers for rotors: these are
    /// switched off, as in a trim.
    ///
    /// # Errors
    ///
    /// When something in the list belongs to another model. The text says what.
    pub fn new(model: Arc<Model<f64>>, asked: &Linearization) -> Result<Self, TrimError> {
        Self::with_evaluator(Evaluator::new(model), asked)
    }

    /// The same with an evaluator that exists already, which can have further forces.
    ///
    /// # Errors
    ///
    /// See [`new`](Self::new).
    pub fn with_evaluator(
        evaluator: Evaluator<f64>,
        asked: &Linearization,
    ) -> Result<Self, TrimError> {
        let model = evaluator.model();
        for state in &asked.states {
            check(&evaluator, state.of, &state.name, false)?;
            check_factor(&state.name, state.factor)?;
            if let StateOf::Number(place) = state.of
                && let Some(input) = asked.inputs.iter().find(|input| input.writes(place))
            {
                return Err(TrimError::new(format!(
                    "the input '{}' writes the same number as the state '{}'; remove one of them",
                    input.control.name, state.name
                )));
            }
        }
        for input in &asked.inputs {
            // Its value is no part of this, so it does not have to make sense.
            input.control.clone().with_value(Number::Kept).check(model)?;
            check_factor(&input.control.name, input.factor)?;
        }
        for output in &asked.outputs {
            check_factor(&output.name, output.factor)?;
            let is_known = match output.seen {
                Seen::State(number) => number < asked.states.len(),
                Seen::Measure { body, .. } => body > 0 && body < model.bodies().len(),
            };
            if !is_known {
                return Err(TrimError::new(format!(
                    "the output '{}' shows a state or a body that does not exist",
                    output.name
                )));
            }
        }
        let size = asked.states.len().max(asked.inputs.len()).max(asked.outputs.len());
        if size > LARGEST {
            return Err(TrimError::new(format!(
                "a linear model can have at most {LARGEST} states, inputs and outputs each, and \
                 not {size}; choose some of them"
            )));
        }
        let all = asked.states.iter().enumerate();
        for (number, state) in all {
            if asked.states[..number].iter().any(|other| other.of == state.of) {
                return Err(TrimError::new(format!(
                    "the state '{}' is in the list twice",
                    state.name
                )));
            }
        }
        Ok(Self { evaluator, asked: asked.clone() })
    }

    /// What the models have.
    #[must_use]
    pub fn asked(&self) -> &Linearization {
        &self.asked
    }

    /// The linear model in continuous time around a state, such as that of a
    /// [`Found`](crate::Found).
    ///
    /// Each number comes from a central difference, with a step that is tested for its column: see
    /// [`Check`].
    ///
    /// # Errors
    ///
    /// - When the state belongs to another model, or is not finite.
    /// - When a state only changes from step to step.
    /// - When the accelerations next to the state are not finite.
    pub fn at(&mut self, state: &State<f64>) -> Result<LinearModel, TrimError> {
        for coordinate in &self.asked.states {
            check(&self.evaluator, coordinate.of, &coordinate.name, true)?;
        }
        self.compute(state, Time::Continuous)
    }

    /// The linear model of this many steps of the simulation, with its integrator and timestep.
    /// The inputs stay the same meanwhile, and the outputs are those at the start.
    ///
    /// States that are left out begin as they are in the state. So this needs the speeds of
    /// [all rotors](Self::add_memory), and of control systems all that matters in their memory.
    ///
    /// # Errors
    ///
    /// - As [`at`](Self::at), and when a step fails.
    /// - When a channel of a control system runs only every few steps, and `steps` is no multiple
    ///   of that.
    pub fn over_steps(
        &mut self,
        state: &State<f64>,
        steps: usize,
    ) -> Result<LinearModel, TrimError> {
        if !(1..=MOST_STEPS).contains(&steps) {
            return Err(TrimError::new(format!(
                "a linear model goes over 1 to {MOST_STEPS} steps, and not over {steps}"
            )));
        }
        for aircraft in self.evaluator.model().aircraft() {
            for channel in &aircraft.control.channels {
                let rate = channel.rate as usize;
                if channel.counter.is_some() && !steps.is_multiple_of(rate) {
                    return Err(TrimError::new(format!(
                        "a channel of the control system runs in every {rate}th step only, so the \
                         model has to go over a multiple of {rate} steps and not over {steps}"
                    )));
                }
            }
        }
        self.compute(state, Time::Steps(steps))
    }

    /// Adds what the vehicle remembers from step to step to the states, for
    /// [`over_steps`](Self::over_steps) with as many steps: the speeds of all rotors, and the
    /// numbers of aircraft that change and have an effect on the motion or on an output. So
    /// filters, integrals, delays, rate limits and what is seen one step late are all in the
    /// model. Call this once all other states, inputs and outputs are in place. Outputs stay what
    /// they are.
    ///
    /// `specs` are the descriptions of the aircraft in the order of the model, for the names. It
    /// can be empty.
    ///
    /// # Errors
    ///
    /// As `over_steps`, and when a delay has more numbers than a linear model can have states.
    pub fn add_memory(
        &mut self,
        specs: &[AircraftSpec],
        state: &State<f64>,
        steps: usize,
    ) -> Result<(), TrimError> {
        let states = memory::add(self, specs, state, steps)?;
        self.asked.states = states;
        Ok(())
    }

    /// The evaluator, for what else is wanted at the same model.
    #[must_use]
    pub fn evaluator(&self) -> &Evaluator<f64> {
        &self.evaluator
    }

    /// The same with these states instead.
    pub(super) fn with_states(&self, states: Vec<super::Coordinate>) -> Result<Self, TrimError> {
        let asked = Linearization { states, ..self.asked.clone() };
        Self::with_evaluator(self.evaluator.clone(), &asked)
    }

    fn compute(&mut self, state: &State<f64>, time: Time) -> Result<LinearModel, TrimError> {
        let mut problem = Problem::new(&mut self.evaluator, &self.asked, state, time)?;
        problem.solve()
    }
}

fn check_factor(name: &str, factor: f64) -> Result<(), TrimError> {
    if factor.is_finite() && factor != 0.0 {
        return Ok(());
    }
    Err(TrimError::new(format!("the factor of '{name}' has to be finite and not zero")))
}

impl<'a> Problem<'a> {
    fn new(
        evaluator: &'a mut Evaluator<f64>,
        asked: &'a Linearization,
        state: &State<f64>,
        time: Time,
    ) -> Result<Self, TrimError> {
        let model = Arc::clone(evaluator.model());
        state.check(&model)?;
        if let Some(quantity) = state.not_finite() {
            return Err(StateError::NotFinite { quantity }.into());
        }
        let of: Vec<_> = asked.states.iter().map(|state| state.of).collect();
        let speeds = model.aircraft().iter().flat_map(|aircraft| {
            aircraft.engines.iter().map(|engine| StateOf::Number(aircraft.stored + engine.speed))
        });
        let speeds: Vec<_> = speeds.collect();
        let engines = speeds.iter().filter(|speed| of.contains(speed)).count();
        if time == Time::Continuous && engines != 0 && engines != speeds.len() {
            return Err(TrimError::new(
                "either the speeds of all engines are states, or those of none",
            ));
        }
        let has = |kind: fn(usize) -> StateOf| move |at: usize| (kind, at);
        let listed = |(kind, at): (fn(usize) -> StateOf, usize)| of.contains(&kind(at));
        let lags = Lags {
            activations: (0..model.activation_count())
                .map(has(StateOf::Activation))
                .map(listed)
                .collect(),
            rotors: (0..model.rotors().len()).map(has(StateOf::Rotor)).map(listed).collect(),
            engines: engines != 0,
            speeds: vec![0.0; model.rotors().len()],
        };
        let mut base = state.clone();
        let is_new = |number: &usize| state.properties[*number] == 0.0;
        let mut starts = model.aircraft().iter().map(|aircraft| aircraft.numbers.start);
        if time != Time::Continuous && starts.any(|number| is_new(&number)) {
            // What an aircraft remembers of its first step is not what it remembers later.
            evaluator.settle(&mut base, true)?;
        }
        let start = Chart::new(&model, &base);
        let inputs = asked.inputs.iter().map(|input| input.control.read(&base)).collect();
        let mut problem = Self {
            evaluator,
            asked,
            time,
            of,
            lags,
            end: start.clone(),
            start,
            state: base,
            inputs,
        };
        if let Time::Steps(steps) = time {
            problem.go_on(steps)?;
            problem.evaluator.go_on()?;
            #[expect(clippy::cast_precision_loss, reason = "at most a million")]
            let time = steps as f64 * model.options().timestep;
            problem.end.follow(&model, &problem.state, time);
        }
        Ok(problem)
    }

    fn go_on(&mut self, steps: usize) -> Result<(), StateError> {
        for step in 0..steps {
            if step % ASK_EVERY == ASK_EVERY - 1 && self.evaluator.go_on().is_err() {
                // Whoever wants the result asks again.
                break;
            }
            self.evaluator.step(&mut self.state)?;
        }
        Ok(())
    }

    /// Writes what the states do and what the outputs are at this distance from the start, in SI
    /// units. False if that is not possible there.
    fn evaluate(&mut self, states: &[f64], inputs: &[f64], results: &mut [f64]) -> bool {
        if self.evaluator.go_on().is_err() {
            return false;
        }
        let model = Arc::clone(self.evaluator.model());
        self.state.clone_from(&self.start.state);
        self.start.move_to(&model, &self.of, states, &mut self.state);
        for ((input, value), change) in self.asked.inputs.iter().zip(&self.inputs).zip(inputs) {
            if *change != 0.0 {
                input.control.write(&mut self.state, value + change);
            }
        }
        let is_possible = match self.time {
            Time::Continuous => {
                self.evaluator.rest(&mut self.state, false, Some(&mut self.lags)).is_ok()
            }
            Time::Steps(_) => self.evaluator.accelerations(&self.state).is_ok(),
        };
        let (changes, outputs) = results.split_at_mut(self.of.len());
        for (result, output) in outputs.iter_mut().zip(&self.asked.outputs) {
            *result = match output.seen {
                // This is known without differences.
                Seen::State(_) => 0.0,
                Seen::Measure { body, measure } => {
                    self.evaluator.measure(&self.state, body, &measure)
                }
            };
        }
        if let Time::Steps(steps) = self.time
            && self.go_on(steps).is_err()
        {
            return false;
        }
        for (change, of) in changes.iter_mut().zip(&self.of) {
            *change = match self.time {
                Time::Continuous => self.start.rate(self.evaluator, *of, &self.state),
                Time::Steps(_) => self.end.distance(&model, *of, &self.state),
            };
        }
        is_possible && results.iter().all(|value| value.is_finite())
    }

    fn solve(&mut self) -> Result<LinearModel, TrimError> {
        let asked = self.asked;
        let (states, inputs, outputs) =
            (asked.states.len(), asked.inputs.len(), asked.outputs.len());
        let mut middle = vec![0.0; states + outputs];
        if !self.evaluate(&vec![0.0; states], &vec![0.0; inputs], &mut middle) {
            self.evaluator.go_on()?;
            return Err(TrimError::new(
                "the accelerations or outputs at this state are not finite, so it has no linear \
                 model",
            ));
        }
        let model = Arc::clone(self.evaluator.model());
        let values: Vec<_> = self.of.iter().map(|of| self.start.value(&model, *of)).collect();
        let size = |value: &f64| value.abs().max(1.0);
        let result_sizes: Vec<_> =
            values.iter().map(size).chain(middle[states..].iter().map(size)).collect();
        let input_size = |(input, value): (&super::Input, &f64)| match input.control.value {
            Number::Free(unknown) if unknown.scale.is_finite() && unknown.scale > 0.0 => {
                unknown.scale
            }
            _ => size(value),
        };
        let input_sizes: Vec<_> = asked.inputs.iter().zip(&self.inputs).map(input_size).collect();
        let mut linear = self.frame(&middle, &values);
        let mut column = Column::new(&middle, &result_sizes, self.angles());
        for number in 0..states + inputs {
            let (size, factor, name) = match number.checked_sub(states) {
                None => {
                    let state = &asked.states[number];
                    (size(&values[number]), state.factor, &state.name)
                }
                Some(input) => {
                    let control = &asked.inputs[input];
                    (input_sizes[input], control.factor, &control.control.name)
                }
            };
            let found = column.find(self, number, size);
            self.evaluator.go_on()?;
            let Some(check) = found else {
                return Err(TrimError::new(format!(
                    "next to this state, with a little more or less of '{name}', the \
                     accelerations are not finite"
                )));
            };
            linear.checks.push(check);
            for (row, slope) in column.best.iter().enumerate() {
                let (own, to) = match row.checked_sub(states) {
                    None => (asked.states[row].factor, row),
                    Some(output) => (asked.outputs[output].factor, output),
                };
                if row >= states && matches!(asked.outputs[to].seen, Seen::State(_)) {
                    continue;
                }
                let matrix = match (row < states, number < states) {
                    (true, true) => &mut linear.a,
                    (true, false) => &mut linear.b,
                    (false, true) => &mut linear.c,
                    (false, false) => &mut linear.d,
                };
                let at = if number < states { number } else { number - states };
                matrix[(to, at)] = slope * own / factor;
            }
        }
        Ok(linear)
    }

    /// The model with everything but the slopes. `middle` has the results at the start, and
    /// `values` the values of the states there.
    fn frame(&self, middle: &[f64], values: &[f64]) -> LinearModel {
        let (asked, model) = (self.asked, self.evaluator.model());
        let (states, inputs, outputs) =
            (asked.states.len(), asked.inputs.len(), asked.outputs.len());
        let signal = |name: &str, unit: &str, value: f64| Signal {
            name: name.to_owned(),
            unit: unit.to_owned(),
            value,
        };
        let mut linear = LinearModel {
            timestep: match self.time {
                Time::Continuous => None,
                #[expect(clippy::cast_precision_loss, reason = "at most a million")]
                Time::Steps(steps) => Some(steps as f64 * model.options().timestep),
            },
            states: asked
                .states
                .iter()
                .zip(values)
                .map(|(state, value)| signal(&state.name, &state.unit, value * state.factor))
                .collect(),
            inputs: asked
                .inputs
                .iter()
                .zip(&self.inputs)
                .map(|(input, value)| {
                    signal(&input.control.name, &input.unit, value * input.factor)
                })
                .collect(),
            outputs: Vec::new(),
            a: Matrix::zero(states, states),
            b: Matrix::zero(states, inputs),
            c: Matrix::zero(outputs, states),
            d: Matrix::zero(outputs, inputs),
            drift: self.drift(model, middle),
            checks: Vec::with_capacity(states + inputs),
        };
        for (number, output) in asked.outputs.iter().enumerate() {
            let value = match output.seen {
                Seen::State(state) => {
                    linear.c[(number, state)] = output.factor;
                    linear.states[state].value
                }
                Seen::Measure { .. } => middle[states + number],
            };
            linear.outputs.push(signal(&output.name, &output.unit, value * output.factor));
        }
        linear
    }

    /// How the states change at the start, in their units.
    fn drift(&self, model: &Model<f64>, middle: &[f64]) -> Vec<f64> {
        let states = self.asked.states.iter().zip(middle);
        let drift = states.map(|(state, rate)| {
            let rate = match (self.time, state.of) {
                (Time::Continuous, _) => *rate,
                // The place of a free joint goes on with the vehicle, and so for a ball.
                (Time::Steps(_), StateOf::Position(at)) if self.start.goes_along(model, at) => 0.0,
                (Time::Steps(_), of) => self.start.distance(model, of, &self.end.state),
            };
            rate * state.factor
        });
        drift.collect()
    }

    /// Whether each result is an angle that begins again after a full turn.
    fn angles(&self) -> Vec<bool> {
        use Measure::{AngleOfAttack, Heading, Pitch, Roll, Sideslip};
        let outputs = self.asked.outputs.iter().map(|output| match output.seen {
            Seen::Measure { measure, .. } => {
                matches!(measure, Roll | Pitch | Heading | AngleOfAttack | Sideslip)
            }
            Seen::State(_) => false,
        });
        self.of.iter().map(|_| false).chain(outputs).collect()
    }
}

/// The slopes of all results over one state or input, with the memory to find them.
struct Column<'a> {
    middle: &'a [f64],
    sizes: &'a [f64],
    angles: Vec<bool>,
    sides: [Vec<f64>; 2],
    now: Vec<f64>,
    before: Vec<f64>,
    best: Vec<f64>,
}

impl<'a> Column<'a> {
    fn new(middle: &'a [f64], sizes: &'a [f64], angles: Vec<bool>) -> Self {
        let zero = vec![0.0; middle.len()];
        Self {
            middle,
            sizes,
            angles,
            sides: [zero.clone(), zero.clone()],
            now: zero.clone(),
            before: zero.clone(),
            best: zero,
        }
    }

    /// Finds the slopes for the state with this number, or for an input if it is beyond them.
    /// `None` if nothing is finite next to the start.
    fn find(&mut self, problem: &mut Problem<'_>, number: usize, size: f64) -> Option<Check> {
        let states = problem.of.len();
        let mut places = vec![0.0; states + problem.inputs.len()];
        let mut best: Option<Check> = None;
        let mut has_before = false;
        let mut last = 0.0;
        for round in 0..STEPS {
            let step = size * LARGEST_STEP * 0.25_f64.powi(round);
            let is_possible = [step, -step].into_iter().zip(&mut self.sides).all(|(by, side)| {
                places[number] = by;
                let (states, inputs) = places.split_at(states);
                problem.evaluate(states, inputs, side)
            });
            if !is_possible {
                (has_before, last) = (false, 0.0);
                continue;
            }
            std::mem::swap(&mut self.now, &mut self.before);
            let [more, less] = &self.sides;
            let (mut largest, mut change, mut corner) = (0.0_f64, 0.0_f64, 0.0_f64);
            for row in 0..self.now.len() {
                let wrap = |angle: f64| if self.angles[row] { shortest(angle) } else { angle };
                let share = size / self.sizes[row];
                self.now[row] = wrap(more[row] - less[row]) / (2.0 * step);
                largest = largest.max(self.now[row].abs() * share);
                change = change.max((self.now[row] - self.before[row]).abs() * share);
                let (up, down) =
                    (wrap(more[row] - self.middle[row]), wrap(self.middle[row] - less[row]));
                corner = corner.max((up - down).abs() / step * share);
            }
            let scale = largest.max(SMALL);
            // Two slopes can be equal by chance. A smaller step cannot be better than by the
            // square of its size, and not better than its rounding.
            let change = (change / scale).max(last / 16.0);
            last = if has_before { change } else { 0.0 };
            let rounding = NOTHING * size / step / scale;
            let check = Check { step, error: change + rounding, corner: corner / scale };
            let is_better = best.is_none_or(|best| check.error < best.error);
            if has_before && is_better {
                best = Some(check);
                for (row, slope) in self.best.iter_mut().enumerate() {
                    let now = self.now[row];
                    // Rounding would couple what has nothing to do with each other.
                    let least = NOTHING * self.sizes[row].max(self.middle[row].abs()) / step;
                    // And a slope that falls as fast as the step is zero in the end, such as that
                    // of the drag at rest, which has the square of the speed.
                    let vanishes = now.abs() <= 0.26 * self.before[row].abs();
                    *slope = if vanishes || now.abs() < least { 0.0 } else { now };
                }
            }
            has_before = true;
        }
        best
    }
}

/// The same angle between half a turn to each side.
fn shortest(angle: f64) -> f64 {
    if angle.abs() <= PI { angle } else { angle - (angle / TAU).round() * TAU }
}
