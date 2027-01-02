//! Finds the steady state for a trim.

use std::f64::consts::TAU;
use std::sync::Arc;

use rustaerial_dynamics::Workspace;
use rustaerial_math::Vec3;
use rustaerial_model::aircraft::Aircraft;
use rustaerial_model::{Dynamics, JointKind, Model, Quantity, Range, Stages, State, StateError};

use crate::control::{check, joint_number};
use crate::evaluate::parts;
use crate::found::{Found, Left, Outcome, Value};
use crate::names::{name_of_joint, name_of_number};
use crate::place::{height_and_heading, place};
use crate::solve::{Equations, Search, Solver, Unknown};
use crate::tie::{self, Tie};
use crate::{
    Axes, Condition, Control, Evaluator, Flight, JointRule, Measure, Number, Preference, SpeedOf,
    Trim, TrimError,
};

/// The most free numbers, and the most equations. The solver is for small problems: its time grows
/// with the third power.
const MOST: usize = 200;
/// How far away the ground is looked for, in metres.
const FAR: f64 = 1000.0;
/// The shortest step on the way there, also for thinner shapes.
const THINNEST: f64 = 0.01;

/// How far to both sides [`Value::peak`] looks, in scales of the number.
const PEAK: f64 = 0.05;

const UNLIMITED: Range<f64> = Range { lower: f64::NEG_INFINITY, upper: f64::INFINITY };

/// What a free number is.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Target {
    /// The number of a [`Flight`] with this place.
    Flight(usize),
    /// A control by its number.
    Control(usize),
    /// A position of the state, at which a joint rests.
    Position(usize),
    /// The same for a joint that something holds, so it can be chosen.
    Held(usize),
    /// The force that holds a joint, by its velocity.
    Force(usize),
    /// An activation.
    Activation(usize),
    /// An integral of a control system, by its place among the properties.
    Integral(usize),
}

/// An equation.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Equation {
    /// The acceleration along or about an axis of the body, by its number in [`Axes::NAMES`].
    Axis(usize),
    /// The acceleration of a velocity.
    Joint(usize),
    /// The rate of an activation.
    Activation(usize),
    /// The rate of an integral of a control system, by its number.
    Integral(usize),
    Condition(Condition),
}

/// Solves one [`Trim`] from any start. All memory is taken when it is made, but for the answers.
#[derive(Clone, Debug)]
pub struct Trimmer {
    problem: Problem,
    solver: Solver,
    unknowns: Vec<Unknown>,
    search: Search,
    names: Vec<String>,
    equation_names: Vec<String>,
}

/// What does not change during a search, and the memory for an evaluation.
#[derive(Clone, Debug)]
struct Problem {
    evaluator: Evaluator<f64>,
    body: usize,
    speed_of: SpeedOf,
    flight: [Number; Flight::COUNT],
    controls: Vec<Control>,
    /// Positions of joints that are given.
    held: Vec<(usize, f64)>,
    targets: Vec<Target>,
    unknowns: Vec<Unknown>,
    equations: Vec<Equation>,
    preference: Preference,
    may_touch: bool,
    /// The state from which the search began, and the one of the last evaluation.
    base: State<f64>,
    state: State<f64>,
    values: [f64; Flight::COUNT],
    is_quiet: bool,
}

impl Trimmer {
    /// Prepares a trim for a model with everything that is in it.
    ///
    /// # Errors
    ///
    /// When the trim cannot be asked for this model. The text says what to change.
    pub fn new(model: Arc<Model<f64>>, trim: &Trim) -> Result<Self, TrimError> {
        Self::with_evaluator(Evaluator::new(model), trim)
    }

    /// The same with further forces.
    ///
    /// # Errors
    ///
    /// See [`new`](Self::new).
    pub fn with_stages(
        model: Arc<Model<f64>>,
        stages: Stages<f64>,
        trim: &Trim,
    ) -> Result<Self, TrimError> {
        Self::with_evaluator(Evaluator::with_stages(model, stages), trim)
    }

    /// The same with an evaluator that exists already, which takes less time.
    ///
    /// # Errors
    ///
    /// See [`new`](Self::new).
    pub fn with_evaluator(evaluator: Evaluator<f64>, trim: &Trim) -> Result<Self, TrimError> {
        let model = Arc::clone(evaluator.model());
        check_trim(&model, trim)?;
        let mut list = List::default();
        for (place, (number, name)) in
            trim.flight.numbers().into_iter().zip(Flight::NAMES).enumerate()
        {
            check(name, number)?;
            if name == "speed" {
                check_speed(number)?;
            }
            list.add(name.to_owned(), number, Target::Flight(place));
        }
        for (place, control) in trim.controls.iter().enumerate() {
            control.check(&model)?;
            list.add(control.name.clone(), control.value, Target::Control(place));
        }
        for (place, name) in Axes::NAMES.into_iter().enumerate() {
            if trim.axes.list()[place] {
                list.demand(name.to_owned(), Equation::Axis(place));
            }
        }
        let mut held = Vec::new();
        list.add_joints(&model, trim, &mut held)?;
        list.add_activations(&model);
        list.add_integrals(&evaluator, trim);
        for (number, condition) in trim.conditions.iter().enumerate() {
            list.demand(format!("condition {}", number + 1), Equation::Condition(*condition));
        }
        let List { names, targets, unknowns, equation_names, equations } = list;
        let (count, demands) = (targets.len(), equations.len());
        if count > MOST || demands > MOST || demands == 0 {
            return Err(TrimError::new(format!(
                "this trim has {count} free numbers and {demands} equations, and from 1 to {MOST} \
                 equations are possible with at most {MOST} free numbers"
            )));
        }
        let state = State::new(&model);
        Ok(Self {
            solver: Solver::new(count, demands),
            // The nearest solution is the one to which the search goes by itself.
            search: match trim.preference {
                Preference::Nearest => Search { slides: 0, ..trim.search },
                Preference::Least(_) => trim.search,
            },
            unknowns: unknowns.clone(),
            names,
            equation_names,
            problem: Problem {
                evaluator,
                body: trim.body,
                speed_of: trim.flight.speed_of,
                flight: trim.flight.numbers(),
                controls: trim.controls.clone(),
                held,
                targets,
                unknowns,
                equations,
                preference: trim.preference,
                may_touch: trim.may_touch,
                base: state.clone(),
                state,
                values: [0.0; Flight::COUNT],
                is_quiet: true,
            },
        })
    }

    /// Searches from a state. It gives everything that the trim does not ask for: where the
    /// vehicle is, masses, wind, the charge of batteries, the settings of aircraft, and other
    /// bodies, whose accelerations nobody looks at.
    ///
    /// The same input gives the same answer, whatever was searched before. If there is no steady state, the answer says so.
    ///
    /// # Errors
    ///
    /// When the state belongs to another model or has numbers that are not finite.
    pub fn find(&mut self, start: &State<f64>) -> Result<Found, TrimError> {
        let Self { problem, solver, search, .. } = self;
        // The next search begins with what was asked again, and not with what this one makes of it.
        let unknowns = &mut self.unknowns.clone();
        problem.begin(start)?;
        // Joints begin where they are.
        for (unknown, target) in unknowns.iter_mut().zip(&problem.targets) {
            let now = match *target {
                Target::Position(place) => start.positions[place],
                Target::Activation(place) => start.activations[place],
                Target::Integral(place) => start.properties[place],
                _ => continue,
            };
            let Range { lower, upper } = unknown.range;
            let by = now - unknown.start;
            unknown.start = now;
            unknown.range = match target {
                Target::Position(_) => Range { lower: lower + by, upper: upper + by },
                Target::Integral(_) => UNLIMITED,
                _ => unknown.range,
            };
        }
        if problem.may_touch {
            problem.stand(unknowns);
        }
        problem.keep_idle_integrals(unknowns);
        problem.unknowns.copy_from_slice(unknowns);
        let ending = solver.solve(problem, unknowns, search);
        problem.evaluator.go_on()?;
        let mut left = vec![0.0; problem.equations.len()];
        let peaks = if ending.is_solved {
            vec![0.0; unknowns.len()]
        } else {
            problem.peaks(solver, &mut left)
        };
        // Leaves the state of the result.
        let is_possible = problem.evaluate(solver.unknowns(), &mut left).is_some();
        if !is_possible {
            return Err(TrimError::new(
                "the accelerations are not finite, wherever the search began; give a start \
                 that the vehicle can fly",
            ));
        }
        let (outcome, tied_to) = problem.outcome(ending.is_solved);
        let values = self.names.iter().zip(solver.unknowns()).enumerate();
        // An integral that stands still whatever the flight does is no part of the answer.
        let idle = problem.targets.iter().zip(unknowns.iter()).filter_map(|(target, unknown)| {
            let Target::Integral(place) = target else { return None };
            is_fixed(unknown).then_some(*place)
        });
        let idle: Vec<_> = idle.collect();
        let is_idle = |target: &Target| matches!(target, Target::Integral(at) if idle.contains(at));
        let values = values.filter(|(number, _)| !is_idle(&problem.targets[*number]));
        let integrals = problem.evaluator.integrals();
        let named = self.equation_names.iter().zip(&problem.equations).zip(&left);
        let named = named.filter(|((_, equation), _)| {
            !matches!(equation, Equation::Integral(at) if idle.contains(&integrals[*at]))
        });
        let model = Arc::clone(problem.evaluator.model());
        let restless = problem.evaluator.restless();
        Ok(Found {
            outcome,
            unknowns: values
                .map(|(number, (name, value))| Value {
                    name: name.clone(),
                    value: *value,
                    limit: solver.limit(number).filter(|_| !is_fixed(&unknowns[number])),
                    pressure: if ending.is_solved || is_fixed(&unknowns[number]) {
                        0.0
                    } else {
                        solver.pressure(number)
                    },
                    peak: peaks[number],
                })
                .collect(),
            left: named
                .map(|((name, equation), share)| {
                    let scale = match equation {
                        Equation::Condition(condition) => condition.scale,
                        _ => 1.0,
                    };
                    Left { name: name.clone(), value: share * scale, share: *share }
                })
                .collect(),
            power: problem.evaluator.measure(&problem.state, problem.body, &Measure::Power),
            freedom: ending.freedom,
            is_best: ending.is_best,
            restless: restless
                .iter()
                .map(|place| name_of_number(&model, problem.evaluator.specs(), *place))
                .collect(),
            tied_to,
            evaluations: ending.evaluations,
            state: problem.state.clone(),
            model,
        })
    }
}

/// The free numbers and equations while a trim is read.
#[derive(Default)]
struct List {
    names: Vec<String>,
    targets: Vec<Target>,
    unknowns: Vec<Unknown>,
    equation_names: Vec<String>,
    equations: Vec<Equation>,
}

impl List {
    fn add(&mut self, name: String, number: Number, target: Target) {
        if let Number::Free(unknown) = number {
            self.names.push(name);
            self.targets.push(target);
            self.unknowns.push(unknown);
        }
    }

    fn demand(&mut self, name: String, equation: Equation) {
        self.equation_names.push(name);
        self.equations.push(equation);
    }

    /// Each joint of the vehicle has to rest, where its forces let it or where something holds
    /// it.
    fn add_joints(
        &mut self,
        model: &Model<f64>,
        trim: &Trim,
        held: &mut Vec<(usize, f64)>,
    ) -> Result<(), TrimError> {
        let bodies = parts(model, trim.body);
        for (number, joint) in model.joints().iter().enumerate() {
            if !bodies.contains(&joint.body) || joint.kind == JointKind::Free {
                continue;
            }
            let name = name_of_joint(model, number);
            if joint.kind == JointKind::Ball {
                return Err(TrimError::new(format!(
                    "{name} is a ball joint, whose place a trim cannot find; take hinges for it"
                )));
            }
            let rule = trim.joints.iter().find(|(other, _)| *other == number);
            let is_hinge = joint.kind == JointKind::Hinge;
            match rule.map_or(JointRule::Rests, |(_, rule)| *rule) {
                JointRule::Rests => {
                    // The search moves these limits to where the joint is.
                    let place = joint_number(0.0, is_hinge);
                    self.add(name.clone(), place, Target::Position(joint.position));
                }
                JointRule::Held(place) => {
                    check(&name, place)?;
                    if let Number::Given(place) = place {
                        held.push((joint.position, place));
                    }
                    self.add(name.clone(), place, Target::Held(joint.position));
                    let force = Number::free(0.0, -f64::INFINITY, f64::INFINITY);
                    self.add(format!("force on {name}"), force, Target::Force(joint.velocity));
                }
            }
            self.demand(format!("acceleration of {name}"), Equation::Joint(joint.velocity));
        }
        Ok(())
    }

    /// Activations that do not simply follow their control value have to stop too.
    fn add_activations(&mut self, model: &Model<f64>) {
        for (number, actuator) in model.actuators().iter().enumerate() {
            let follows =
                matches!(actuator.dynamics, Dynamics::Filter(_) | Dynamics::ExactFilter(_));
            for place in actuator.activations.clone() {
                if (follows && actuator.activation == Some(place)) || !actuator.is_enabled {
                    continue;
                }
                let name = format!(
                    "activation {} of actuator {number}",
                    place - actuator.activations.start
                );
                let (lower, upper) = actuator
                    .activation_range
                    .map_or((-f64::INFINITY, f64::INFINITY), |range| (range.lower, range.upper));
                let value = Number::free(0.0, lower, upper);
                self.add(name.clone(), value, Target::Activation(place));
                self.demand(format!("rate of {name}"), Equation::Activation(place));
            }
        }
    }
}

impl List {
    /// Integrals of control systems have to stop, and so they are what it takes for that. One that
    /// is a control already has its value from there.
    fn add_integrals(&mut self, evaluator: &Evaluator<f64>, trim: &Trim) {
        let model = evaluator.model();
        let bodies = parts(model, trim.body);
        for (number, place) in evaluator.integrals().iter().enumerate() {
            let has_it = |aircraft: &&Aircraft<f64>| aircraft.numbers.contains(place);
            let owner = model.aircraft().iter().find(has_it);
            if !owner.is_some_and(|aircraft| bodies.contains(&aircraft.body)) {
                continue;
            }
            let name = name_of_number(model, evaluator.specs(), *place);
            let writes = |control: &Control| {
                let mut places = control.places.iter();
                places.any(|at| at.quantity == Quantity::Properties && at.index == *place)
            };
            if !trim.controls.iter().any(writes) {
                let value = Number::Free(Unknown { start: 0.0, range: UNLIMITED, scale: 0.1 });
                self.add(name.clone(), value, Target::Integral(*place));
            }
            self.demand(format!("rate of {name}"), Equation::Integral(number));
        }
    }
}

/// A speed below zero would be a flight backwards with the angles of one forwards.
fn check_speed(speed: Number) -> Result<(), TrimError> {
    let least = match speed {
        Number::Kept => return Ok(()),
        Number::Given(value) => value,
        Number::Free(unknown) => unknown.range.lower,
    };
    if least >= 0.0 {
        return Ok(());
    }
    Err(TrimError::new(format!(
        "the speed cannot be {least}: it is never negative; to fly backwards, turn the track \
         or give an angle of attack or sideslip"
    )))
}

/// Checks what does not belong to a single number.
fn check_trim(model: &Model<f64>, trim: &Trim) -> Result<(), TrimError> {
    let joints = model.bodies().get(trim.body).map_or(0..0, |body| body.joints.clone());
    let mut kinds = model.joints()[joints].iter().map(|joint| joint.kind);
    if trim.body == 0 || kinds.next() != Some(JointKind::Free) {
        return Err(TrimError::new(format!(
            "the body {} '{}' has no free joint, so it cannot fly; name the one that carries the \
             vehicle",
            trim.body,
            model.body_name(trim.body)
        )));
    }
    let bodies = parts(model, trim.body);
    for (number, _) in &trim.joints {
        let is_own = model
            .joints()
            .get(*number)
            .is_some_and(|joint| bodies.contains(&joint.body) && joint.kind != JointKind::Free);
        if !is_own {
            return Err(TrimError::new(format!(
                "the joint {number} '{}' is none of the vehicle that a trim can hold",
                model.joint_name(*number)
            )));
        }
    }
    let is_right = |condition: &Condition| {
        condition.value.is_finite() && condition.scale > 0.0 && condition.scale.is_finite()
    };
    if !trim.conditions.iter().all(is_right) {
        return Err(TrimError::new("a condition needs a finite value and a scale above zero"));
    }
    let Search { tolerance, rounds, restarts, .. } = trim.search;
    if !(tolerance > 0.0 && tolerance.is_finite()) || rounds > 10_000 || restarts > 10_000 {
        return Err(TrimError::new(
            "a search needs a tolerance above zero, and at most 10000 rounds and restarts",
        ));
    }
    Ok(())
}

impl Problem {
    /// Takes over a state from which a search begins.
    fn begin(&mut self, start: &State<f64>) -> Result<(), TrimError> {
        let model = Arc::clone(self.evaluator.model());
        start.check(&model)?;
        if let Some(quantity) = start.not_finite() {
            return Err(StateError::NotFinite { quantity }.into());
        }
        self.base.clone_from(start);
        let bodies = parts(&model, self.body);
        for body in bodies.clone() {
            self.base.velocities[model.bodies()[body].velocities.clone()].fill(0.0);
        }
        for controller in model.controllers() {
            if bodies.contains(&controller.body) {
                self.base.properties[controller.numbers.start] = 0.0;
            }
        }
        for (place, value) in &self.held {
            self.base.positions[*place] = *value;
        }
        for control in &self.controls {
            if let Number::Given(value) = control.value {
                control.write(&mut self.base, value);
            }
        }
        let workspace = self.evaluator.workspace_mut();
        let [height, heading] = height_and_heading(&model, workspace, &self.base, self.body)?;
        for (place, (value, number)) in self.values.iter_mut().zip(&self.flight).enumerate() {
            *value = match (number, Flight::NAMES[place]) {
                (Number::Given(value), _) => *value,
                (Number::Free(unknown), _) => unknown.start,
                (Number::Kept, "height") => height,
                (Number::Kept, "track") => heading,
                (Number::Kept, _) => 0.0,
            };
        }
        self.state.clone_from(&self.base);
        Ok(())
    }

    /// Lets the search begin at the height at which the ground carries the vehicle. Above it, the
    /// vehicle falls at any height, so the solver would not know where to go; far below it, the
    /// ground is stiff.
    fn stand(&mut self, unknowns: &mut [Unknown]) {
        let height = self.targets.iter().position(|target| *target == Target::Flight(0));
        let up = self.equations.iter().position(|equation| *equation == Equation::Axis(2));
        let (Some(height), Some(up)) = (height, up) else { return };
        // No step may jump over a table. One in which the vehicle is deeper than the middle pushes it
        // out below, so a step is at most half as long as the thinnest shape is thick.
        let own = parts(self.evaluator.model(), self.body);
        let shapes =
            self.evaluator.model().shapes().iter().filter(|shape| own.contains(&shape.body));
        let thickness = shapes.map(|shape| {
            let Vec3 { x, y, z } = shape.box_half_lengths;
            x.min(y).min(z)
        });
        let longest = thickness.filter(|half| *half > 0.0).fold(FAR, f64::min).max(THINNEST);
        let mut at: Vec<_> = unknowns.iter().map(|unknown| unknown.start).collect();
        let mut left = vec![0.0; self.equations.len()];
        let mut falls = |height_now: f64| {
            at[height] = height_now;
            self.compute(&at, &mut left).map(|_| left[up] <= 0.0)
        };
        let start = unknowns[height].start;
        let Some(is_falling) = falls(start) else { return };
        // Ever larger steps, down to it or up out of it.
        let (mut known, mut step) = (start, longest.min(1e-3));
        let other = loop {
            let next = if is_falling { known - step } else { known + step };
            match falls(next) {
                Some(now) if now != is_falling => break next,
                Some(_) if (next - start).abs() < FAR => {
                    (known, step) = (next, (step * 2.0).min(longest));
                }
                _ => return,
            }
        };
        let (mut above, mut below) = if is_falling { (known, other) } else { (other, known) };
        for _ in 0..50 {
            let middle = f64::midpoint(above, below);
            match falls(middle) {
                Some(true) => above = middle,
                Some(false) => below = middle,
                None => return,
            }
        }
        let Range { lower, upper } = unknowns[height].range;
        unknowns[height].start = below.min(upper).max(lower);
    }

    /// Fixes the integrals that stand still whatever the flight does, such as those of an
    /// autopilot that is off. They could be anything, and would take the place of the controls.
    fn keep_idle_integrals(&mut self, unknowns: &mut [Unknown]) {
        if !self.targets.iter().any(|target| matches!(target, Target::Integral(_))) {
            return;
        }
        let mut is_idle = vec![true; self.evaluator.integrals().len()];
        let mut left = vec![0.0; self.equations.len()];
        // At the start an error can be zero by chance, but hardly next to it on both sides.
        for share in [0.0, 0.0137, -0.0173] {
            let near = unknowns.iter().zip(1_u8..=u8::MAX).map(|(unknown, number)| {
                let by = share * unknown.scale / f64::from(number).sqrt();
                (unknown.start + by).min(unknown.range.upper).max(unknown.range.lower)
            });
            let near: Vec<_> = near.collect();
            if self.compute(&near, &mut left).is_some() {
                let rates = self.evaluator.integral_rates();
                for (is_idle, rate) in is_idle.iter_mut().zip(rates) {
                    *is_idle &= *rate == 0.0;
                }
            }
        }
        for (unknown, target) in unknowns.iter_mut().zip(&self.targets) {
            let Target::Integral(place) = target else { continue };
            let number = self.evaluator.integrals().iter().position(|other| other == place);
            if number.is_some_and(|number| is_idle[number]) {
                unknown.range = Range { lower: unknown.start, upper: unknown.start };
            }
        }
    }

    /// For each number, how much more is left next to it on both sides, see [`Value::peak`].
    fn peaks(&mut self, solver: &Solver, left: &mut [f64]) -> Vec<f64> {
        let mut at = solver.unknowns().to_vec();
        let missing = solver.left();
        let size: f64 = missing.iter().map(|left| left * left).sum();
        let mut peaks = vec![0.0; at.len()];
        for (number, peak) in peaks.iter_mut().enumerate() {
            let Unknown { range, scale, .. } = self.unknowns[number];
            if solver.limit(number).is_some() || size == 0.0 {
                continue;
            }
            let here = at[number];
            let mut least = f64::INFINITY;
            for by in [-PEAK * scale, PEAK * scale] {
                at[number] = (here + by).min(range.upper).max(range.lower);
                // Only what is missing counts. Other equations also change next to the result, and
                // other numbers would make up for that.
                let along =
                    |left: &[f64]| left.iter().zip(missing).map(|(a, b)| a * b).sum::<f64>();
                let more = self.compute(&at, left).map_or(f64::INFINITY, |_| along(left) / size);
                least = least.min(more - 1.0);
            }
            at[number] = here;
            *peak = if least.is_finite() { least.max(0.0) } else { 0.0 };
        }
        peaks
    }

    /// What kind of answer the present state is, and the body that the vehicle is tied to.
    fn outcome(&self, is_solved: bool) -> (Outcome, Option<String>) {
        let model = self.evaluator.model();
        let tie = tie::find(&self.evaluator, &self.state, &parts(model, self.body));
        let is_held = self.is_touching() || tie == Some(Tie::Fixed);
        let outcome = match tie {
            _ if !is_solved => Outcome::NotFound,
            Some(Tie::Moving(body)) => {
                return (Outcome::Tied, Some(model.body_name(body).to_owned()));
            }
            _ if is_held && !self.may_touch => Outcome::Touching,
            _ if !self.is_quiet => Outcome::Restless,
            _ => Outcome::Steady,
        };
        (outcome, None)
    }

    /// Whether something carries the vehicle besides the air.
    fn is_touching(&self) -> bool {
        let model = self.evaluator.model();
        let workspace: &Workspace<f64> = self.evaluator.workspace();
        let own = parts(model, self.body);
        let touches = |bodies: [usize; 2]| own.contains(&bodies[0]) != own.contains(&bodies[1]);
        let mut contacts = workspace.contacts().iter();
        let mut aircraft = model.aircraft().iter().zip(workspace.aircraft());
        contacts.any(|contact| touches(contact.bodies) && contact.is_touching(model))
            || aircraft.any(|(aircraft, work)| {
                let Vec3 { x, y, z } = work.ground.linear;
                own.contains(&aircraft.body) && [x, y, z] != [0.0; 3]
            })
    }

    /// Writes the state for these numbers, and computes its accelerations. `None` if something is
    /// not finite.
    fn compute(&mut self, unknowns: &[f64], left: &mut [f64]) -> Option<f64> {
        // Without an answer, the solver soon comes to its end.
        self.evaluator.go_on().ok()?;
        let Self { evaluator, state, base, .. } = self;
        // What an evaluation changes, without taking memory.
        state.positions.copy_from_slice(&base.positions);
        state.velocities.copy_from_slice(&base.velocities);
        state.activations.copy_from_slice(&base.activations);
        state.controls.copy_from_slice(&base.controls);
        state.joint_forces.copy_from_slice(&base.joint_forces);
        state.rotors.copy_from_slice(&base.rotors);
        state.batteries.copy_from_slice(&base.batteries);
        state.properties.copy_from_slice(&base.properties);
        for (value, target) in unknowns.iter().zip(&self.targets) {
            match *target {
                Target::Flight(place) => self.values[place] = *value,
                Target::Control(number) => self.controls[number].write(state, *value),
                Target::Position(place) | Target::Held(place) => state.positions[place] = *value,
                Target::Force(place) => state.joint_forces[place] = *value,
                Target::Activation(place) => state.activations[place] = *value,
                Target::Integral(place) => state.properties[place] = *value,
            }
        }
        let model = Arc::clone(evaluator.model());
        let workspace = evaluator.workspace_mut();
        let course =
            place(&model, workspace, state, self.body, self.speed_of, &self.values).ok()?;
        self.is_quiet = evaluator.settle(state, true).ok()?;
        let [linear, angular] = evaluator.root_acceleration(self.body);
        let attitude = evaluator.workspace().bodies()[self.body].pose.rotation;
        // At the centre of mass, where a force does not turn the vehicle too.
        let missing = linear - course.steady + (attitude * angular).cross(course.center);
        let along = [
            attitude * Vec3::new(1.0, 0.0, 0.0),
            attitude * Vec3::new(0.0, 1.0, 0.0),
            attitude * Vec3::new(0.0, 0.0, 1.0),
        ];
        let accelerations = evaluator.workspace().accelerations();
        let rates = evaluator.workspace().activation_rates();
        for (left, equation) in left.iter_mut().zip(&self.equations) {
            *left = match *equation {
                Equation::Axis(axis @ 0..3) => missing.dot(along[axis]),
                Equation::Axis(axis) => angular.to_array()[axis - 3],
                Equation::Joint(velocity) => accelerations[velocity],
                Equation::Activation(place) => rates[place],
                Equation::Integral(number) => evaluator.integral_rates()[number],
                Equation::Condition(Condition { measure, value, scale }) => {
                    let apart = evaluator.measure(state, self.body, &measure) - value;
                    let apart = match measure {
                        // Half a turn to the left is half a turn to the right.
                        Measure::Heading | Measure::Roll => {
                            apart - TAU * (apart / TAU).round_ties_even()
                        }
                        _ => apart,
                    };
                    apart / scale
                }
            };
        }
        let objective = match self.preference {
            Preference::Nearest => {
                let free = unknowns.iter().zip(&self.unknowns).zip(&self.targets);
                let is_wish = |target: &Target| {
                    matches!(target, Target::Flight(_) | Target::Control(_) | Target::Held(_))
                };
                let wanted = free.filter(|(_, target)| is_wish(target));
                wanted.map(|((x, wish), _)| ((x - wish.start) / wish.scale).powi(2)).sum()
            }
            Preference::Least(measure) => evaluator.measure(state, self.body, &measure),
        };
        objective.is_finite().then_some(objective)
    }
}

impl Equations for Problem {
    fn evaluate(&mut self, unknowns: &[f64], left: &mut [f64]) -> Option<f64> {
        self.compute(unknowns, left)
    }
}

/// Whether a number has only one possible value.
fn is_fixed(unknown: &Unknown) -> bool {
    unknown.range.lower == unknown.range.upper
}
