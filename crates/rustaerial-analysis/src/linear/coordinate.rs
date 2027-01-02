//! Numbers that say how far a state is from another, without the redundant ones of attitudes.

use rustaerial_math::{Quat, Vec3};
use rustaerial_model::aircraft::{AircraftSpec, Operation, Timed};
use rustaerial_model::{Dynamics, Joint, JointKind, Model, State};

use crate::names::{name_of_joint, name_of_number};
use crate::{Evaluator, TrimError};

/// What a state of a linear model is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StateOf {
    /// A small change of the place along the velocity with this number.
    /// [The module](crate::linear) says along which axes that is for free and ball joints.
    Position(usize),
    /// The velocity with this number. That of a free joint is along the axes of its body.
    Velocity(usize),
    /// An activation of an actuator.
    Activation(usize),
    /// The speed of a rotor.
    Rotor(usize),
    /// One of the [numbers of aircraft](rustaerial_model::State::properties), by its place: the
    /// speed of an engine, an integral, or anything else that a control system remembers. Models in
    /// continuous time can only have the first two.
    Number(usize),
    /// What went into a delay of a control system some runs ago, for models from step to step.
    Delayed {
        /// The place of the first number of the delay, which says where its ring begins.
        first: usize,
        /// How many numbers the ring has.
        length: usize,
        /// How many of the ring's numbers leave it before this one does.
        age: usize,
    },
}

/// A state of a linear model, with the name and the unit that results have.
#[derive(Clone, Debug, PartialEq)]
pub struct Coordinate {
    /// Its name.
    pub name: String,
    /// Its unit, for the reader.
    pub unit: String,
    /// How many of this unit are 1 in SI units. It can be negative, which turns the sign.
    pub factor: f64,
    /// What it is.
    pub of: StateOf,
}

/// The names of places, attitude, velocity and turning of a free joint, with what is positive.
const FREE: [(&str, f64); 12] = [
    ("way ahead", 1.0),
    ("way to the left", 1.0),
    ("height", 1.0),
    ("tilt to the right", 1.0),
    // By the right-hand rule, a turn about the axis to the left moves the nose down.
    ("tilt up", -1.0),
    ("turn to the left", 1.0),
    ("speed forward", 1.0),
    ("speed to the left", 1.0),
    ("speed up", 1.0),
    ("roll rate", 1.0),
    ("pitch rate", -1.0),
    ("yaw rate", 1.0),
];

impl Coordinate {
    /// In SI units.
    #[must_use]
    pub fn new(name: impl Into<String>, unit: &str, of: StateOf) -> Self {
        Self { name: name.into(), unit: unit.to_owned(), factor: 1.0, of }
    }

    /// The same under another name.
    #[must_use]
    pub fn named(self, name: &str) -> Self {
        Self { name: name.to_owned(), ..self }
    }

    /// The same in another unit, of which `factor` are 1 in SI units: 57.3 for degrees.
    #[must_use]
    pub fn in_unit(self, unit: &str, factor: f64) -> Self {
        Self { unit: unit.to_owned(), factor: self.factor.signum() * factor, ..self }
    }

    /// The places and velocities of all joints: first all places, then all velocities.
    ///
    /// Pitch and pitch rate are positive upwards, roll and roll rate to the right, and yaw and yaw
    /// rate to the left.
    #[must_use]
    pub fn motion(model: &Model<f64>) -> Vec<Self> {
        let is_free = |joint: &&Joint<f64>| joint.kind == JointKind::Free;
        let is_alone = model.joints().iter().filter(is_free).count() == 1;
        let mut all = Vec::new();
        for is_rate in [false, true] {
            for (number, joint) in model.joints().iter().enumerate() {
                let own = name_of_joint(model, number);
                let mut add = |axis: usize, name: String, unit: &str, factor: f64| {
                    let at = joint.velocity + axis;
                    let of = if is_rate { StateOf::Velocity(at) } else { StateOf::Position(at) };
                    let unit = if is_rate { format!("{unit}/s") } else { unit.to_owned() };
                    all.push(Self { name, unit, factor, of });
                };
                let rate = if is_rate { "rate of " } else { "" };
                match joint.kind {
                    JointKind::Free => {
                        let body = match model.body_name(joint.body) {
                            _ if is_alone => String::new(),
                            "" => format!("body {} ", joint.body),
                            name => format!("{name} "),
                        };
                        let half = if is_rate { &FREE[6..] } else { &FREE[..6] };
                        for (axis, (name, factor)) in half.iter().enumerate() {
                            let unit = if axis < 3 { "m" } else { "rad" };
                            add(axis, format!("{body}{name}"), unit, *factor);
                        }
                    }
                    JointKind::Ball => {
                        for (axis, letter) in ["x", "y", "z"].iter().enumerate() {
                            add(axis, format!("{rate}{own} about {letter}"), "rad", 1.0);
                        }
                    }
                    JointKind::Hinge => add(0, format!("{rate}{own}"), "rad", 1.0),
                    JointKind::Slide => add(0, format!("{rate}{own}"), "m", 1.0),
                }
            }
        }
        all
    }

    /// What follows its input with a lag: activations of actuators, rotors, and engines of
    /// aircraft. A motor that a speed controller keeps at its speed is one too, with half a timestep.
    #[must_use]
    pub fn lags(model: &Model<f64>) -> Vec<Self> {
        let mut all = Vec::new();
        for (number, actuator) in model.actuators().iter().enumerate() {
            if !actuator.is_enabled || actuator.dynamics == Dynamics::None {
                continue;
            }
            let name = match model.actuator_name(number) {
                "" => format!("actuator {number}"),
                name => name.to_owned(),
            };
            for place in actuator.activations.clone() {
                let name = match place - actuator.activations.start {
                    0 => format!("activation of {name}"),
                    other => format!("activation {other} of {name}"),
                };
                all.push(Self::new(name, "", StateOf::Activation(place)));
            }
        }
        all.extend((0..model.rotors().len()).map(|number| Self::rotor(model, number)));
        for (number, aircraft) in model.aircraft().iter().enumerate() {
            for (engine, compiled) in aircraft.engines.iter().enumerate() {
                let owner = match model.aircraft_name(number) {
                    _ if model.aircraft().len() == 1 => String::new(),
                    name => format!(" of {name}"),
                };
                let name = format!("speed of engine {engine}{owner}");
                let place = aircraft.stored + compiled.speed;
                all.push(Self::new(name, "rad/s", StateOf::Number(place)));
            }
        }
        all
    }

    /// The speed of a rotor.
    pub(super) fn rotor(model: &Model<f64>, number: usize) -> Self {
        let name = match model.rotor_name(number) {
            "" => format!("speed of rotor {number}"),
            name => format!("speed of rotor {name}"),
        };
        Self::new(name, "rad/s", StateOf::Rotor(number))
    }

    /// The integrals of control systems. `specs` are the descriptions of the aircraft, which know
    /// the names of their numbers, in the order of the model; it can be empty.
    #[must_use]
    pub fn integrals(model: &Model<f64>, specs: &[AircraftSpec]) -> Vec<Self> {
        let places = model.aircraft().iter().flat_map(|aircraft| &aircraft.control.integrals);
        let integral = |place: &usize| {
            Self::new(name_of_number(model, specs, *place), "", StateOf::Number(*place))
        };
        places.map(integral).collect()
    }
}

/// The delays of all control systems: the place of their first number, and the length of the ring
/// that comes after it.
pub(super) fn delays(model: &Model<f64>) -> impl Iterator<Item = (usize, usize)> + '_ {
    let controls = model.aircraft().iter().map(|aircraft| &aircraft.control);
    controls.flat_map(|control| {
        control.program.instructions.iter().filter_map(|instruction| {
            let Operation::Timed(Timed::Delay(length)) = instruction.operation else { return None };
            let first = instruction.inputs[1];
            let slot = control.slots.iter().find(|slot| slot.register == first)?;
            Some((slot.place, length as usize))
        })
    })
}

/// Checks that a state is one of this model, and of this kind of linear model.
pub(super) fn check(
    evaluator: &Evaluator<f64>,
    of: StateOf,
    name: &str,
    is_continuous: bool,
) -> Result<(), TrimError> {
    let model = evaluator.model();
    let is_known = match of {
        StateOf::Position(at) | StateOf::Velocity(at) => at < model.velocity_count(),
        StateOf::Activation(at) => at < model.activation_count(),
        StateOf::Rotor(at) => at < model.rotors().len(),
        StateOf::Number(at) => at < model.property_start().len(),
        StateOf::Delayed { first, length, age } => {
            age < length && delays(model).any(|delay| delay == (first, length))
        }
    };
    if !is_known {
        return Err(TrimError::new(format!("the state '{name}' belongs to another model")));
    }
    let has_rate = match of {
        StateOf::Number(at) => {
            evaluator.integrals().contains(&at) || engine_at(model, at).is_some()
        }
        StateOf::Delayed { .. } => false,
        _ => true,
    };
    if is_continuous && !has_rate {
        return Err(TrimError::new(format!(
            "the state '{name}' only changes from step to step, so a model in continuous time \
             cannot have it; leave it out, or ask for a model over steps"
        )));
    }
    Ok(())
}

/// The aircraft and its engine whose speed has this place.
fn engine_at(model: &Model<f64>, place: usize) -> Option<(usize, usize)> {
    model.aircraft().iter().enumerate().find_map(|(number, aircraft)| {
        let is_it = |engine: &rustaerial_model::aircraft::Engine<f64>| {
            aircraft.stored + engine.speed == place
        };
        Some((number, aircraft.engines.iter().position(is_it)?))
    })
}

/// The state from which others are measured, with the horizontal axes that belong to each free
/// joint.
#[derive(Clone, Debug)]
pub(super) struct Chart {
    pub state: State<f64>,
    /// For each velocity, the joint that it belongs to, and which of its velocities it is.
    joints: Vec<(usize, usize)>,
    /// For each joint, the direction of the nose. It turns with the vehicle from step to step.
    headings: Vec<f64>,
}

const UP: Vec3<f64> = Vec3 { x: 0.0, y: 0.0, z: 1.0 };

fn vector(list: &[f64], at: usize) -> Vec3<f64> {
    Vec3::new(list[at], list[at + 1], list[at + 2])
}

fn attitude(list: &[f64], at: usize) -> Quat<f64> {
    let [w, x, y, z] = [list[at], list[at + 1], list[at + 2], list[at + 3]];
    Quat { w, x, y, z }.normalized()
}

fn part(vector: Vec3<f64>, axis: usize) -> f64 {
    vector.to_array()[axis]
}

/// The direction of the nose. If that points up or down, it is the one that the nose had before it
/// was raised.
fn heading(attitude: Quat<f64>) -> f64 {
    let nose = attitude.rotate(Vec3::new(1.0, 0.0, 0.0));
    let top = attitude.rotate(UP);
    let along = if nose.z.abs() < 0.99 { nose } else { top * -nose.z.signum() };
    along.y.atan2(along.x)
}

impl Chart {
    pub fn new(model: &Model<f64>, state: &State<f64>) -> Self {
        let mut joints = vec![(0, 0); model.velocity_count()];
        for (number, joint) in model.joints().iter().enumerate() {
            let count = match joint.kind {
                JointKind::Free => 6,
                JointKind::Ball => 3,
                JointKind::Hinge | JointKind::Slide => 1,
            };
            for axis in 0..count {
                joints[joint.velocity + axis] = (number, axis);
            }
        }
        let headings = model.joints().iter().map(|joint| match joint.kind {
            JointKind::Free => heading(attitude(&state.positions, joint.position + 3)),
            _ => 0.0,
        });
        Self { joints, headings: headings.collect(), state: state.clone() }
    }

    /// Takes the state that this one became after `time`.
    pub fn follow(&mut self, model: &Model<f64>, next: &State<f64>, time: f64) {
        for (joint, heading) in model.joints().iter().zip(&mut self.headings) {
            if joint.kind == JointKind::Free {
                *heading += turn_rate(joint, &self.state) * time;
            }
        }
        self.state.clone_from(next);
    }

    /// The value of a state of a linear model where it was computed. Ways and turns begin at zero,
    /// and only the height is an absolute one.
    pub fn value(&self, model: &Model<f64>, of: StateOf) -> f64 {
        let state = &self.state;
        match of {
            StateOf::Position(at) => {
                let (joint, axis) = self.joint(model, at);
                match joint.kind {
                    JointKind::Free if axis == 2 => state.positions[joint.position + 2],
                    JointKind::Free | JointKind::Ball => 0.0,
                    JointKind::Hinge | JointKind::Slide => state.positions[joint.position],
                }
            }
            StateOf::Velocity(at) => self.velocity(model, state, at),
            StateOf::Activation(at) => state.activations[at],
            StateOf::Rotor(at) => state.rotors[at].speed,
            StateOf::Number(at) => state.properties[at],
            StateOf::Delayed { first, length, age } => {
                state.properties[place_in_ring(state, first, length, age)]
            }
        }
    }

    /// Whether the place along a velocity counts from a body that goes on as in the chart.
    pub fn goes_along(&self, model: &Model<f64>, at: usize) -> bool {
        matches!(self.joint(model, at).0.kind, JointKind::Free | JointKind::Ball)
    }

    fn joint<'a>(&self, model: &'a Model<f64>, at: usize) -> (&'a Joint<f64>, usize) {
        let (number, axis) = self.joints[at];
        (&model.joints()[number], axis)
    }

    fn velocity(&self, model: &Model<f64>, state: &State<f64>, at: usize) -> f64 {
        let (joint, axis) = self.joint(model, at);
        if joint.kind != JointKind::Free || axis >= 3 {
            return state.velocities[at];
        }
        let attitude = attitude(&state.positions, joint.position + 3);
        part(attitude.inverse_rotate(vector(&state.velocities, joint.velocity)), axis)
    }

    /// Writes the state at these distances into `state`, which is a copy of that of the chart.
    /// `states` and `distances` are in SI units.
    pub fn move_to(
        &self,
        model: &Model<f64>,
        states: &[StateOf],
        distances: &[f64],
        state: &mut State<f64>,
    ) {
        let mut turned = [0.0; 6];
        for (number, joint) in model.joints().iter().enumerate() {
            if !matches!(joint.kind, JointKind::Free | JointKind::Ball) {
                continue;
            }
            // All of a joint together, since turns and velocities depend on each other.
            turned.fill(0.0);
            let mut speed = [0.0; 3];
            for (of, distance) in states.iter().zip(distances) {
                match *of {
                    StateOf::Position(at) if self.joints[at].0 == number => {
                        turned[self.joints[at].1] = *distance;
                    }
                    StateOf::Velocity(at) if self.joints[at].0 == number => {
                        let axis = self.joints[at].1;
                        if joint.kind == JointKind::Free && axis < 3 {
                            speed[axis] = *distance;
                        } else {
                            state.velocities[at] += distance;
                        }
                    }
                    _ => {}
                }
            }
            let first = if joint.kind == JointKind::Free { 3 } else { 0 };
            let place = joint.position + first;
            let before = attitude(&state.positions, place);
            let turn = vector(&turned, first);
            let now = if joint.kind == JointKind::Free {
                let level = Quat::from_axis_angle(UP, self.headings[number]);
                let way = level.rotate(vector(&turned, 0));
                for (position, way) in
                    state.positions[joint.position..].iter_mut().zip(way.to_array())
                {
                    *position += way;
                }
                let now = Quat::from_rotation_vector(level.rotate(turn)) * before;
                let own = before.inverse_rotate(vector(&state.velocities, joint.velocity));
                let velocity = now.rotate(own + vector(&speed, 0));
                state.velocities[joint.velocity..joint.velocity + 3]
                    .copy_from_slice(&velocity.to_array());
                now
            } else {
                before * Quat::from_rotation_vector(turn)
            };
            state.positions[place..place + 4].copy_from_slice(&now.normalized().to_array());
        }
        for (of, distance) in states.iter().zip(distances) {
            match *of {
                StateOf::Position(at) | StateOf::Velocity(at) => {
                    let (joint, _) = self.joint(model, at);
                    if matches!(joint.kind, JointKind::Hinge | JointKind::Slide) {
                        match of {
                            StateOf::Position(_) => state.positions[joint.position] += distance,
                            _ => state.velocities[at] += distance,
                        }
                    }
                }
                StateOf::Activation(at) => state.activations[at] += distance,
                StateOf::Rotor(at) => state.rotors[at].speed += distance,
                StateOf::Number(at) => state.properties[at] += distance,
                StateOf::Delayed { first, length, age } => {
                    let place = place_in_ring(state, first, length, age);
                    state.properties[place] += distance;
                }
            }
        }
    }

    /// How far a state is from that of the chart.
    pub fn distance(&self, model: &Model<f64>, of: StateOf, state: &State<f64>) -> f64 {
        let StateOf::Position(at) = of else {
            let value = match of {
                StateOf::Velocity(at) => self.velocity(model, state, at),
                StateOf::Activation(at) => state.activations[at],
                StateOf::Rotor(at) => state.rotors[at].speed,
                StateOf::Number(at) => state.properties[at],
                StateOf::Delayed { first, length, age } => {
                    state.properties[place_in_ring(state, first, length, age)]
                }
                StateOf::Position(_) => 0.0,
            };
            return value - self.value(model, of);
        };
        let (joint, axis) = self.joint(model, at);
        let (now, start) = (&state.positions, &self.state.positions);
        let place = joint.position;
        match joint.kind {
            JointKind::Hinge | JointKind::Slide => now[place] - start[place],
            JointKind::Ball => {
                let turned = attitude(start, place).conjugate() * attitude(now, place);
                part(turned.rotation_vector(), axis)
            }
            JointKind::Free => {
                let level = Quat::from_axis_angle(UP, self.headings[self.joints[at].0]);
                if axis < 3 {
                    return part(
                        level.inverse_rotate(vector(now, place) - vector(start, place)),
                        axis,
                    );
                }
                let turned = attitude(now, place + 3) * attitude(start, place + 3).conjugate();
                part(level.inverse_rotate(turned.rotation_vector()), axis - 3)
            }
        }
    }

    /// How fast that changes, for a state whose accelerations the evaluator has just computed. Free
    /// and ball joints count from where the vehicle would be that goes on as in the chart.
    pub fn rate(&self, evaluator: &Evaluator<f64>, of: StateOf, state: &State<f64>) -> f64 {
        let model = &**evaluator.model();
        let workspace = evaluator.workspace();
        match of {
            StateOf::Position(at) => {
                let (joint, axis) = self.joint(model, at);
                match joint.kind {
                    JointKind::Hinge | JointKind::Slide => state.velocities[at],
                    JointKind::Ball => {
                        let turning =
                            |state: &State<f64>| vector(&state.velocities, joint.velocity);
                        let start = attitude(&self.state.positions, joint.position);
                        let now = attitude(&state.positions, joint.position);
                        // It counts from where the body would be that turns on as in the chart.
                        let own = (start.conjugate() * now).inverse_rotate(turning(&self.state));
                        // What is left out is of the second order, and a central difference has
                        // none.
                        part(turning(state) - own, axis)
                    }
                    JointKind::Free => self.free_rate(joint, self.joints[at].0, axis, state),
                }
            }
            StateOf::Velocity(at) => {
                let (joint, axis) = self.joint(model, at);
                let accelerations = workspace.accelerations();
                if joint.kind != JointKind::Free || axis >= 3 {
                    return accelerations[at];
                }
                let attitude = attitude(&state.positions, joint.position + 3);
                let own = |list: &[f64]| attitude.inverse_rotate(vector(list, joint.velocity));
                let turning = vector(&state.velocities, joint.velocity + 3);
                part(own(accelerations) - turning.cross(own(&state.velocities)), axis)
            }
            StateOf::Activation(at) => workspace.activation_rates()[at],
            StateOf::Rotor(at) => workspace.rotor_accelerations()[at],
            StateOf::Number(at) => {
                if let Some((aircraft, engine)) = engine_at(model, at) {
                    return workspace.aircraft()[aircraft].engines[engine].acceleration;
                }
                let integral = evaluator.integrals().iter().position(|place| *place == at);
                integral.map_or(0.0, |number| evaluator.integral_rates()[number])
            }
            StateOf::Delayed { .. } => 0.0,
        }
    }

    fn free_rate(&self, joint: &Joint<f64>, number: usize, axis: usize, state: &State<f64>) -> f64 {
        let level = Quat::from_axis_angle(UP, self.headings[number]);
        let turning = UP * turn_rate(joint, &self.state);
        let place = joint.position;
        let (now, start) = (&state.positions, &self.state.positions);
        if axis < 3 {
            let way = level.inverse_rotate(vector(now, place) - vector(start, place));
            let speed = |state: &State<f64>| vector(&state.velocities, joint.velocity);
            let apart = level.inverse_rotate(speed(state) - speed(&self.state));
            return part(apart - turning.cross(way), axis);
        }
        let (now, start) = (attitude(now, place + 3), attitude(start, place + 3));
        let turned = now * start.conjugate();
        let rate = |state: &State<f64>| vector(&state.velocities, joint.velocity + 3);
        let apart = now.rotate(rate(state)) - turned.rotate(start.rotate(rate(&self.state)));
        // What is left out is of the second order, and a central difference has none.
        let turn = level.inverse_rotate(turned.rotation_vector());
        part(level.inverse_rotate(apart) - turning.cross(turn), axis - 3)
    }
}

/// How fast a free joint turns about the vertical axis.
fn turn_rate(joint: &Joint<f64>, state: &State<f64>) -> f64 {
    let attitude = attitude(&state.positions, joint.position + 3);
    attitude.rotate(vector(&state.velocities, joint.velocity + 3)).z
}

/// Where the number is that leaves the ring of a delay after `age` others.
fn place_in_ring(state: &State<f64>, first: usize, length: usize, age: usize) -> usize {
    // A place that no step has written begins anew, as in the delay itself.
    #[expect(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "above")]
    let now = state.properties[first] as usize;
    let now = if now < length { now } else { 0 };
    first + 1 + (now + age) % length
}
