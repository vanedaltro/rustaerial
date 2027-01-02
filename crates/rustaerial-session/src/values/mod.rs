//! Every state, input and parameter of a model, with a path, a unit and a
//! description.

mod air;
mod aircraft;
mod controllers;
pub(crate) mod fields;
mod sensors;
mod states;
mod ties;
mod units;

use std::collections::HashMap;

use air::AirReading;
pub(crate) use aircraft::Scale;
use rustaerial::Model;
use rustaerial::format::Files;
use rustaerial::math::Vec3;
use rustaerial::model::aircraft::View;
use rustaerial::model::{
    Actuator, BodyHandle, CopyRef, EqualityKind, JointKind, Law, ModelBuilder, Quantity,
    SensorMemory, Variation,
};
use serde::Serialize;

use crate::SessionError;
use crate::data::Data;
use crate::names::{is_chosen, nearest, segment};
use fields::{ElementPaths, Labels, Owner, WXYZ, XYZ, fields};
use sensors::{ErrorUnits, parts};
pub(crate) use states::{Check, Motions, for_copies};
use units::{ForceUnits, UNKNOWN};

/// What a value is for.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum ValueKind {
    /// Changes by itself during a run.
    State,
    /// Acts on the model and stays until it is changed, such as a control value.
    Input,
    /// Belongs to the model.
    Parameter,
    /// Follows from other values.
    Derived,
}

/// When a value can be changed.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum When {
    /// Not at all.
    Never,
    /// Only before the first step, and again after a reset.
    AtStart,
    /// Before and during a run.
    Always,
}

/// What a named value is.
#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
pub struct ValueInfo {
    /// Its name, such as `rotor/front_left/speed`.
    pub path: String,
    /// Its unit. `1` for a plain ratio or count. Empty for what is not a number, and
    /// if the unit depends on other values, as for a general actuator.
    pub unit: &'static str,
    /// What it means.
    pub description: &'static str,
    /// What it is for.
    pub kind: ValueKind,
    /// The names of its numbers, if there are several. Each has a path of its own,
    /// such as `body/chassis/position/x`.
    pub components: &'static [&'static str],
    /// When it can be changed.
    pub change: When,
    /// Whether each copy has its own.
    pub is_per_copy: bool,
}

/// Where a value comes from.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Source {
    /// Numbers in the state of each copy, and the parameter that gives them at the
    /// start.
    State { slots: Slots, parameter: Option<(Owner, usize)> },
    /// A field of a description: the part, and the number of the field.
    Parameter(Owner, usize),
    /// How many steps were made.
    Steps,
    /// The seed of all random numbers.
    Seed,
    /// The number of the copy.
    Copy,
    /// The motion of a body that does not move freely.
    Motion { body: usize, part: MotionPart },
    /// The share of the charge that is left in a battery.
    ChargeLeft(usize),
    /// How long ago the reading of a sensor was measured.
    SensorAge(usize),
    /// A number in the state of each copy, in another unit.
    Scaled { slots: Slots, scale: Scale },
    /// What follows from the motion of an aircraft and the forces on it.
    Aircraft { number: usize, view: View },
    /// The air at a point of a body.
    Air { body: usize, point: Vec3<f64>, reading: AirReading },
}

/// Some numbers of a quantity, one after the other.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Slots {
    pub quantity: Quantity,
    pub first: usize,
    pub count: usize,
    /// What they must be.
    pub check: Check,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum MotionPart {
    Position,
    Attitude,
    Velocity,
    AngularVelocity,
}

#[derive(Clone, Debug)]
pub(crate) struct Entry {
    pub info: ValueInfo,
    pub source: Source,
}

/// One value, or one of its components.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub(crate) struct Selected {
    /// Its number in [`Values::entries`].
    pub value: usize,
    pub component: Option<usize>,
}

/// All values of a model. The numbers of the entries depend only on what cannot be
/// changed, so they stay when a parameter changes.
#[derive(Debug)]
pub(crate) struct Values {
    entries: Vec<Entry>,
    numbers: HashMap<String, usize>,
    paths: ElementPaths,
}

impl Values {
    /// `model` must be what the builder gives.
    pub fn new(builder: &mut ModelBuilder, model: &Model<f64>) -> Self {
        let (paths, bodies) = element_paths(builder, model);
        let mut list = List { builder, entries: Vec::new(), paths: &paths };
        list.simulation();
        for (number, (handle, path)) in bodies.iter().enumerate() {
            list.body(model, number + 1, *handle, path);
        }
        for number in 0..model.actuators().len() {
            list.actuator(model, number);
        }
        for (number, path) in paths.rotors.iter().enumerate() {
            list.rotor(model, number, path);
        }
        for number in 0..model.batteries().len() {
            list.battery(model, number);
        }
        for number in 0..model.drags().len() {
            let place = Variation::places(model)[2] + number;
            let description = "Its area, as a share of what the model says";
            list.factor(format!("drag/@{number}/area_factor"), place, description);
            list.parameters(Owner::Drag(number), &format!("drag/@{number}/"));
        }
        for (number, path) in paths.shapes.iter().enumerate() {
            list.parameters(Owner::Shape(number), &format!("{path}/"));
        }
        for number in 0..list.builder.pairs_mut().len() {
            let path = format!("pair/{}", segment(&list.builder.pairs_mut()[number].name, number));
            list.parameters(Owner::Pair(number), &format!("{path}/"));
        }
        for number in 0..model.sensors().len() {
            list.sensor(model, number);
        }
        for number in 0..model.tendons().len() {
            let path = format!("{}/", list.paths.tendons[number]);
            list.parameters(Owner::Tendon(number), &path);
        }
        for number in 0..model.equalities().len() {
            list.equality(model, number);
        }
        for number in 0..model.aircraft().len() {
            list.aircraft(model, number);
        }
        for number in 0..model.controllers().len() {
            list.controller(model, number);
        }
        let bodies: Vec<_> = bodies.into_iter().map(|(_, path)| path).collect();
        list.air(model, &bodies);
        // These come last: whether they exist depends on parameters, and the numbers of
        // the others must stay.
        list.constraints(model);
        let entries = list.entries;
        let numbers = entries.iter().enumerate();
        let numbers = numbers.map(|(number, entry)| (entry.info.path.clone(), number)).collect();
        Self { entries, numbers, paths }
    }

    pub fn entries(&self) -> &[Entry] {
        &self.entries
    }

    pub fn entry(&self, selected: Selected) -> &Entry {
        &self.entries[selected.value]
    }

    /// The path of a value or component.
    pub fn path(&self, selected: Selected) -> String {
        let info = &self.entry(selected).info;
        match selected.component.and_then(|component| info.components.get(component)) {
            Some(component) => format!("{}/{component}", info.path),
            None => info.path.clone(),
        }
    }

    /// The value or component with this path.
    pub fn find(&self, path: &str) -> Result<Selected, SessionError> {
        self.look_up(path).ok_or_else(|| self.unknown(path))
    }

    /// The same without the search for a path that is like a wrong one, which takes long.
    pub fn look_up(&self, path: &str) -> Option<Selected> {
        if let Some(&value) = self.numbers.get(path) {
            return Some(Selected { value, component: None });
        }
        let (path, component) = path.rsplit_once('/')?;
        let &value = self.numbers.get(path)?;
        let components = self.entries[value].info.components;
        let component = components.iter().position(|name| *name == component)?;
        Some(Selected { value, component: Some(component) })
    }

    fn unknown(&self, path: &str) -> SessionError {
        let paths = self.entries.iter().map(|entry| entry.info.path.as_str());
        let suggestion = nearest(path, paths).map(str::to_owned);
        SessionError::UnknownValue { path: path.to_owned(), suggestion }
    }

    /// The single numbers of all values that a pattern chooses. `files` can end it early.
    pub fn choose(&self, pattern: &str, files: &dyn Files) -> Result<Vec<Selected>, SessionError> {
        let mut chosen = Vec::new();
        let mut path = String::new();
        for (value, Entry { info, .. }) in self.entries.iter().enumerate() {
            if value % 64 == 0 {
                reserve(files, 0)?;
            }
            if info.components.is_empty() {
                if is_chosen(pattern, &info.path) {
                    chosen.push(Selected { value, component: None });
                }
                continue;
            }
            for (component, name) in info.components.iter().enumerate() {
                path.clear();
                path.extend([&info.path, "/", name]);
                if is_chosen(pattern, &path) {
                    chosen.push(Selected { value, component: Some(component) });
                }
            }
        }
        if chosen.is_empty() { Err(self.unknown(pattern)) } else { Ok(chosen) }
    }

    /// Where a value is in the state now, if it is there.
    pub fn slots(&self, selected: Selected) -> Option<Slots> {
        match self.entry(selected).source {
            Source::State { slots, .. } | Source::Scaled { slots, .. } => Some(slots),
            _ => None,
        }
    }

    /// Whether [`read`](Self::read) needs the motion of bodies for this value.
    pub fn needs_motions(&self, selected: Selected) -> bool {
        self.entry(selected).source.needs_motions()
    }

    /// What a value, or one of its components, is in a copy with this seed and number.
    /// `builder` and `model` must be
    /// those that these values were made of, and `motions` must look at the copy if they
    /// are [needed](Self::needs_motions).
    pub fn read(
        &self,
        selected: Selected,
        builder: &ModelBuilder,
        model: &Model<f64>,
        (copy, seed, number): (&CopyRef<'_, f64>, u64, usize),
        motions: Option<&Motions>,
    ) -> Data {
        let data = match self.entry(selected).source {
            // The fields are only given to change them. Copying the description is fast
            // enough for a few. For many, `read_parameter` takes the same copy again.
            Source::Parameter(..) => {
                return self.read_parameter(selected, &mut builder.clone());
            }
            Source::Seed => Data::Integer(seed),
            Source::Copy => Data::Integer(number as u64),
            Source::Steps => Data::Integer(copy.steps()),
            source => {
                let mut numbers = Vec::with_capacity(4);
                source.read_copy(model, copy, motions, |number| numbers.push(number));
                match source {
                    Source::State { slots, .. } => slots.data(&numbers),
                    _ => Data::from_numbers(&numbers),
                }
            }
        };
        component_of(data, selected.component)
    }

    /// What a parameter, or one of its components, is in this description, which stays as it
    /// is. Nothing for a value that is no parameter.
    pub fn read_parameter(&self, selected: Selected, builder: &mut ModelBuilder) -> Data {
        let (Source::Parameter(owner, field)
        | Source::State { parameter: Some((owner, field)), .. }) = self.entry(selected).source
        else {
            return Data::Nothing;
        };
        let fields = fields(builder, owner, &self.paths);
        let data = fields.get(field).map_or(Data::Nothing, |field| field.place.read());
        component_of(data, selected.component)
    }

    /// Changes a parameter in this description.
    pub fn write_parameter(
        &self,
        builder: &mut ModelBuilder,
        (owner, field): (Owner, usize),
        component: Option<usize>,
        data: &Data,
    ) -> Result<(), String> {
        let mut fields = fields(builder, owner, &self.paths);
        let field = fields.get_mut(field).ok_or("there is no such parameter")?;
        field.place.write(component, data)
    }
}

fn component_of(data: Data, component: Option<usize>) -> Data {
    let Some(component) = component else { return data };
    // A limit that is not set has no components.
    let number = data.numbers().and_then(|numbers| numbers.get(component).copied());
    number.map_or(Data::Nothing, Data::Number)
}

/// Asks whoever gives the files for memory. With zero bytes it only asks whether to go on.
pub(crate) fn reserve(files: &dyn Files, bytes: u64) -> Result<(), SessionError> {
    files.reserve(bytes).map_err(|error| SessionError::Request(format!("it had to stop: {error}")))
}

/// The paths of all elements, and the bodies without the world in the order of the
/// compiled model.
fn element_paths(
    builder: &ModelBuilder,
    model: &Model<f64>,
) -> (ElementPaths, Vec<(BodyHandle, String)>) {
    let mut paths = ElementPaths::default();
    paths.bodies.insert(BodyHandle::WORLD, "body/world".into());
    let mut bodies = Vec::new();
    for (handle, spec) in builder.bodies() {
        let number = model.body_number(handle).unwrap_or_default();
        let path = format!("body/{}", segment(&spec.name, number));
        paths.bodies.insert(handle, path.clone());
        bodies.push((number, handle, path));
        let first = model.bodies().get(number).map_or(0, |body| body.joints.start);
        for (joint, spec) in spec.joints.iter().enumerate() {
            let path = format!("joint/{}", segment(&spec.name, first + joint));
            paths.joints.insert((handle, joint), path);
        }
    }
    let actuators = builder.actuators().iter().enumerate();
    paths.actuators = actuators
        .map(|(number, spec)| format!("actuator/{}", segment(&spec.name, number)))
        .collect();
    let rotors = builder.rotors().iter().enumerate();
    paths.rotors =
        rotors.map(|(number, spec)| format!("rotor/{}", segment(&spec.name, number))).collect();
    let sensors = builder.sensors().iter().enumerate();
    paths.sensors =
        sensors.map(|(number, spec)| format!("sensor/{}", segment(&spec.name, number))).collect();
    let shapes = builder.shapes().iter().enumerate();
    paths.shapes =
        shapes.map(|(number, spec)| format!("shape/{}", segment(&spec.name, number))).collect();
    let batteries = builder.batteries().iter().enumerate();
    paths.batteries = batteries
        .map(|(number, spec)| format!("battery/{}", segment(&spec.name, number)))
        .collect();
    let tendons = builder.tendons().iter().enumerate();
    paths.tendons =
        tendons.map(|(number, spec)| format!("tendon/{}", segment(&spec.name, number))).collect();
    bodies.sort_by_key(|(number, ..)| *number);
    (paths, bodies.into_iter().map(|(_, handle, path)| (handle, path)).collect())
}

/// Collects the entries.
struct List<'a> {
    builder: &'a mut ModelBuilder,
    entries: Vec<Entry>,
    paths: &'a ElementPaths,
}

/// The components, the check and the number of numbers that belong together.
struct Shape(Labels, Check, usize);

const ONE: Shape = Shape(&[], Check::Finite, 1);
const THREE: Shape = Shape(XYZ, Check::Finite, 3);
const ATTITUDE: Shape = Shape(WXYZ, Check::Attitude, 4);

impl List<'_> {
    fn add(&mut self, info: ValueInfo, source: Source) {
        self.entries.push(Entry { info, source });
    }

    /// A value in the state of each copy that can always be changed.
    fn state(
        &mut self,
        path: String,
        kind: ValueKind,
        unit: &'static str,
        (quantity, first): (Quantity, usize),
        Shape(components, check, count): Shape,
        description: &'static str,
    ) {
        let info = ValueInfo {
            path,
            unit,
            description,
            kind,
            components,
            change: When::Always,
            is_per_copy: true,
        };
        let slots = Slots { quantity, first, count, check };
        self.add(info, Source::State { slots, parameter: None });
    }

    /// A single value that is only to be read.
    fn read_only(
        &mut self,
        path: String,
        kind: ValueKind,
        unit: &'static str,
        source: Source,
        description: &'static str,
    ) {
        let info = ValueInfo {
            path,
            unit,
            description,
            kind,
            components: &[],
            change: When::Never,
            is_per_copy: true,
        };
        self.add(info, source);
    }

    /// All parameters of a part. `prefix` comes before their names.
    fn parameters(&mut self, owner: Owner, prefix: &str) {
        for (number, field) in fields(self.builder, owner, self.paths).into_iter().enumerate() {
            let info = ValueInfo {
                path: format!("{prefix}{}", field.name),
                unit: field.unit,
                description: field.description,
                kind: ValueKind::Parameter,
                components: field.place.labels(),
                change: field.when,
                is_per_copy: false,
            };
            self.entries.push(Entry { info, source: Source::Parameter(owner, number) });
        }
    }

    fn simulation(&mut self) {
        let one = |quantity| Source::State {
            slots: Slots { quantity, first: 0, count: 1, check: Check::Finite },
            parameter: None,
        };
        let state = ValueKind::State;
        self.add(
            ValueInfo {
                path: "simulation/time".into(),
                unit: "s",
                description: "Simulated time",
                kind: state,
                components: &[],
                change: When::AtStart,
                // All copies go through the same times.
                is_per_copy: false,
            },
            one(Quantity::Time),
        );
        self.read_only(
            "simulation/time_rounding".into(),
            state,
            "s",
            one(Quantity::TimeCarry),
            "What rounding took from the time so far; the engine corrects it",
        );
        self.read_only("simulation/steps".into(), state, "1", Source::Steps, "Steps made so far");
        self.read_only(
            "simulation/copy".into(),
            ValueKind::Parameter,
            "1",
            Source::Copy,
            "Number of the copy, on which its random numbers depend",
        );
        self.add(
            ValueInfo {
                path: "simulation/seed".into(),
                unit: "1",
                description: "What all random numbers depend on",
                kind: ValueKind::Parameter,
                components: &[],
                change: When::AtStart,
                is_per_copy: false,
            },
            Source::Seed,
        );
        self.parameters(Owner::Options, "");
        self.state(
            "air/added_wind".into(),
            ValueKind::Input,
            "m/s",
            (Quantity::Variation, 0),
            THREE,
            "Velocity of the air that this copy has in addition to `air/wind`",
        );
        let description = "How much denser the air of this copy is for all forces";
        self.factor("air/density_factor".into(), 3, description);
    }

    /// A factor by which a copy differs from the model.
    fn factor(&mut self, path: String, place: usize, description: &'static str) {
        let shape = Shape(&[], Check::AboveZero, 1);
        let place = (Quantity::Variation, place);
        self.state(path, ValueKind::Input, "1", place, shape, description);
    }

    fn body(&mut self, model: &Model<f64>, number: usize, handle: BodyHandle, path: &str) {
        let joints = model.bodies()[number].joints.clone();
        let free = model.joints()[joints.clone()].iter().find(|j| j.kind == JointKind::Free);
        let motion = [
            ("position", "m", MotionPart::Position, THREE, "Position of its origin in the world"),
            (
                "attitude",
                "1",
                MotionPart::Attitude,
                ATTITUDE,
                "Attitude in the world, as a quaternion with the scalar first",
            ),
            (
                "velocity",
                "m/s",
                MotionPart::Velocity,
                THREE,
                "Velocity of its origin, in world axes",
            ),
            (
                "angular_velocity",
                "rad/s",
                MotionPart::AngularVelocity,
                THREE,
                "Angular velocity, in body axes",
            ),
        ];
        for (name, unit, part, shape, description) in motion {
            let path = format!("{path}/{name}");
            // A free joint holds just these numbers. Those of other bodies follow
            // from their joints.
            if let Some(joint) = free {
                let place = match part {
                    MotionPart::Position => (Quantity::Positions, joint.position),
                    MotionPart::Attitude => (Quantity::Positions, joint.position + 3),
                    MotionPart::Velocity => (Quantity::Velocities, joint.velocity),
                    MotionPart::AngularVelocity => (Quantity::Velocities, joint.velocity + 3),
                };
                self.state(path, ValueKind::State, unit, place, shape, description);
            } else {
                let source = Source::Motion { body: number, part };
                self.read_only(path, ValueKind::Derived, unit, source, description);
                self.name_components(shape.0);
            }
        }
        let forces = |offset| (Quantity::BodyForces, 6 * number + offset);
        self.state(
            format!("{path}/applied_force"),
            ValueKind::Input,
            "N",
            forces(3),
            THREE,
            "Force that you apply at its centre of mass, in world axes",
        );
        self.state(
            format!("{path}/applied_torque"),
            ValueKind::Input,
            "N*m",
            forces(0),
            THREE,
            "Torque that you apply, in world axes",
        );
        let first = self.entries.len();
        self.parameters(Owner::Body(handle), &format!("{path}/"));
        // Each copy has its own mass, which the parameters give at the start.
        let places = [(0, 1), (1, 3), (4, 3), (7, 4)];
        let checks = [Check::Mass, Check::Mass, Check::Mass, Check::Attitude];
        let fields = self.entries[first..].iter_mut().take(fields::MASS_FIELDS);
        for ((entry, (offset, count)), check) in fields.zip(places).zip(checks) {
            entry.info.is_per_copy = true;
            if let Source::Parameter(owner, field) = entry.source {
                let first = 11 * number + offset;
                let slots = Slots { quantity: Quantity::Masses, first, count, check };
                entry.source = Source::State { slots, parameter: Some((owner, field)) };
            }
        }
        for (index, number) in joints.enumerate() {
            self.joint(model, number);
            let path = self.paths.joints.get(&(handle, index)).cloned().unwrap_or_default();
            self.parameters(Owner::Joint(handle, index), &format!("{path}/"));
        }
        for index in 0..model.bodies()[number].ellipsoids.len() {
            let owner = Owner::Ellipsoid(handle, index);
            self.parameters(owner, &format!("{path}/ellipsoid_{index}/"));
        }
    }

    fn joint(&mut self, model: &Model<f64>, number: usize) {
        let joint = model.joints()[number];
        let path = format!("joint/{}", segment(model.joint_name(number), number));
        let position = (Quantity::Positions, joint.position);
        let velocity = (Quantity::Velocities, joint.velocity);
        let force = (Quantity::JointForces, joint.velocity);
        let state = ValueKind::State;
        let name = |name: &str| format!("{path}/{name}");
        let (length, speed, push) = match joint.kind {
            JointKind::Slide => ("m", "m/s", "N"),
            _ => ("rad", "rad/s", "N*m"),
        };
        match joint.kind {
            // Its motion is that of its body.
            JointKind::Free => {}
            JointKind::Ball => {
                let description = "Attitude in the axes before it, as a quaternion";
                self.state(name("attitude"), state, "1", position, ATTITUDE, description);
                let description = "Angular velocity, in body axes";
                self.state(name("velocity"), state, speed, velocity, THREE, description);
            }
            JointKind::Hinge | JointKind::Slide => {
                self.state(name("position"), state, length, position, ONE, "Its position");
                self.state(name("velocity"), state, speed, velocity, ONE, "Its velocity");
            }
        }
        let input = ValueKind::Input;
        match joint.kind {
            JointKind::Free => {
                let turning = (Quantity::JointForces, joint.velocity + 3);
                let description = "Force that you apply at the origin of its body, in world axes";
                self.state(name("applied_force"), input, "N", force, THREE, description);
                let description = "Torque that you apply, in body axes";
                self.state(name("applied_torque"), input, "N*m", turning, THREE, description);
            }
            JointKind::Ball => {
                let description = "Torque that you apply, in body axes";
                self.state(name("applied_force"), input, push, force, THREE, description);
            }
            JointKind::Hinge | JointKind::Slide => {
                let description = "Force or torque that you apply";
                self.state(name("applied_force"), input, push, force, ONE, description);
            }
        }
    }

    /// What the solver and the search for contacts remember.
    fn constraints(&mut self, model: &Model<f64>) {
        let state = |quantity, first, count| Source::State {
            slots: Slots { quantity, first, count, check: Check::Finite },
            parameter: None,
        };
        if model.has_constraints() {
            let description = "Acceleration at the last step, where the solver starts the next";
            for (number, joint) in model.joints().iter().enumerate() {
                let path = format!("joint/{}", segment(model.joint_name(number), number));
                let groups: &[(&str, &str, usize)] = match joint.kind {
                    JointKind::Free => {
                        &[("acceleration", "m/s2", 3), ("angular_acceleration", "rad/s2", 3)]
                    }
                    JointKind::Ball => &[("acceleration", "rad/s2", 3)],
                    JointKind::Hinge => &[("acceleration", "rad/s2", 1)],
                    JointKind::Slide => &[("acceleration", "m/s2", 1)],
                };
                let mut first = joint.velocity;
                for (name, unit, count) in groups {
                    let source = state(Quantity::WarmStart, first, *count);
                    let path = format!("{path}/{name}");
                    self.read_only(path, ValueKind::State, unit, source, description);
                    if *count == 3 {
                        self.name_components(XYZ);
                    }
                    first += count;
                }
            }
        }
        let mut record = |offset, name: &str, description| {
            let source = state(Quantity::Record, offset, 1);
            self.read_only(name.into(), ValueKind::State, "1", source, description);
        };
        if !model.shape_pairs().is_empty() {
            record(
                0,
                "contact/first_touch",
                "The pair of shapes that touched first, counted from 1; 0 if none has",
            );
            record(
                1,
                "contact/left_out",
                "The most contacts that were left out at one moment, because there were too many",
            );
        }
        if model.has_constraints() {
            record(
                2,
                "solver/unsolved_steps",
                "Steps in which the solver ended before its result was exact",
            );
        }
    }

    fn actuator(&mut self, model: &Model<f64>, number: usize) {
        let path = self.paths.actuators[number].clone();
        let units = ForceUnits::of_actuator(self.builder, number);
        let rotor = model.rotors().iter().any(|rotor| rotor.actuator == number);
        let description = match (rotor, units.control) {
            (true, _) => "Control value, which commands its rotor",
            (_, UNKNOWN) => "Control value, whose meaning follows from gain and bias",
            _ => "Control value",
        };
        let name = |name: &str| format!("{path}/{name}");
        let actuator = &model.actuators()[number];
        let law = model.law_of(actuator);
        let Actuator { controls, activations, .. } = actuator;
        let is_single = law == Law::Affine;
        for (place, own) in controls.clone().zip(law.control_names()) {
            let (own, unit, description) = if is_single {
                (name(own), units.control, description)
            } else {
                (name(&format!("control_{own}")), UNKNOWN, "One of its control values")
            };
            let place = (Quantity::Controls, place);
            self.state(own, ValueKind::Input, unit, place, ONE, description);
        }
        for (place, own) in activations.clone().zip(law.activation_names()) {
            let place = (Quantity::Activations, place);
            let own = name(&format!("activation_{own}"));
            let description = "A part of its internal state";
            self.state(own, ValueKind::State, UNKNOWN, place, ONE, description);
        }
        if let Some(activation) = model.actuators()[number].activation {
            let activations = (Quantity::Activations, activation);
            let description = "Its internal state, which follows the control value";
            let state = ValueKind::State;
            self.state(name("activation"), state, units.input, activations, ONE, description);
        }
        self.parameters(Owner::Actuator(number), &name(""));
    }

    fn equality(&mut self, model: &Model<f64>, number: usize) {
        let path = format!("equality/{}/", segment(model.equality_name(number), number));
        let place = (Quantity::Equalities, number);
        let shape = Shape(&[], Check::Flag, 1);
        let description = "Whether it holds now; this attaches and releases";
        self.state(format!("{path}active"), ValueKind::Input, "", place, shape, description);
        let has_places = matches!(
            model.equalities()[number].kind,
            EqualityKind::Connect(_) | EqualityKind::Weld { .. }
        );
        let places = [
            ("held_position", "m", 0, THREE, "Where it holds the second body, in the axes of that"),
            (
                "held_attitude",
                "1",
                3,
                ATTITUDE,
                "How it holds the second body turned, in the axes of that; only a weld needs it",
            ),
        ];
        for (name, unit, offset, shape, description) in places.into_iter().filter(|_| has_places) {
            let place = (Quantity::HeldPlaces, 7 * number + offset);
            self.state(format!("{path}{name}"), ValueKind::Input, unit, place, shape, description);
        }
        self.parameters(Owner::Equality(number), &path);
    }

    fn rotor(&mut self, model: &Model<f64>, number: usize, path: &str) {
        let place = |offset| (Quantity::Rotors, 3 * number + offset);
        let state = ValueKind::State;
        self.state(
            format!("{path}/speed"),
            state,
            "rad/s",
            place(0),
            Shape(&[], Check::NotNegative, 1),
            "How fast it turns, never below zero",
        );
        self.state(
            format!("{path}/effectiveness"),
            ValueKind::Input,
            "1",
            place(1),
            Shape(&[], Check::Share, 1),
            "Share of the rotor that works, from 0 for a failed one to 1",
        );
        self.state(
            format!("{path}/steps_outside"),
            state,
            "1",
            place(2),
            Shape(&[], Check::NotNegative, 1),
            "Steps in which its advance ratio was outside of its table",
        );
        for (offset, name, description) in [
            (0, "thrust_factor", "Its thrust, as a share of what the model says"),
            (1, "torque_factor", "Its torque and power, as a share of what the model says"),
            (2, "speed_constant_factor", "The speed constant of its motor, in the same way"),
            (
                3,
                "resistance_factor",
                "The resistance of its motor, or else its time constant, in the same way",
            ),
        ] {
            let place = Variation::places(model)[0] + 4 * number + offset;
            self.factor(format!("{path}/{name}"), place, description);
        }
        self.parameters(Owner::Rotor(number), &format!("{path}/"));
    }

    fn battery(&mut self, model: &Model<f64>, number: usize) {
        let path = self.paths.batteries[number].clone();
        let state = ValueKind::State;
        let name = |name: &str| format!("{path}/{name}");
        self.state(
            name("charge_used"),
            state,
            "C",
            (Quantity::Batteries, 4 * number),
            Shape(&[], Check::NotNegative, 1),
            "Charge taken from it since it was full",
        );
        for (offset, last, unit, description) in [
            (
                1,
                "charge_rounding",
                "C",
                "What rounding took from the charge; the engine corrects it",
            ),
            (2, "voltage", "V", "Voltage at its contacts during the last step"),
            (3, "current", "A", "Current during the last step"),
        ] {
            let first = 4 * number + offset;
            let slots =
                Slots { quantity: Quantity::Batteries, first, count: 1, check: Check::Finite };
            let source = Source::State { slots, parameter: None };
            self.read_only(name(last), state, unit, source, description);
        }
        self.read_only(
            name("charge_left"),
            ValueKind::Derived,
            "1",
            Source::ChargeLeft(number),
            "Share of its charge that is left, from 0 to 1",
        );
        for (offset, factor, description) in [
            (0, "voltage_factor", "Its voltage without current, as a share of the model's"),
            (1, "capacity_factor", "The charge that it holds, in the same way"),
            (2, "resistance_factor", "Its internal resistance, in the same way"),
        ] {
            let place = Variation::places(model)[1] + 3 * number + offset;
            self.factor(name(factor), place, description);
        }
        self.parameters(Owner::Battery(number), &format!("{path}/"));
    }

    fn sensor(&mut self, model: &Model<f64>, number: usize) {
        let sensor = &model.sensors()[number];
        let path = self.paths.sensors[number].clone();
        let name = |name: &str| format!("{path}/{name}");
        let spec = &self.builder.sensors()[number];
        let (parts, units) = (parts(self.builder, spec), ErrorUnits::new(self.builder, spec));
        let slots = |quantity, first, count| Source::State {
            slots: Slots { quantity, first, count, check: Check::Finite },
            parameter: None,
        };
        let state = ValueKind::State;
        for part in &parts {
            let first = sensor.values.start + part.first;
            let source = slots(Quantity::SensorValues, first, part.count());
            let description = sensors::description(sensor.kind);
            self.read_only(name(&part.name), state, part.unit, source, description);
            self.name_components(part.components);
        }
        // The errors of an attitude are three small turns.
        let errors = if sensor.error_count() == sensor.values.len() {
            parts
        } else {
            let (name, unit) = ("value".to_owned(), units.error);
            vec![sensors::Part { name, unit, components: units.components, first: 0 }]
        };
        for part in &errors {
            let what = match part.name.as_str() {
                "value" => name("present_bias"),
                part => name(&format!("{part}_present_bias")),
            };
            let unit = if units.error == "rad" { "rad" } else { part.unit };
            let place = (Quantity::SensorMemory, sensor.bias().start + part.first);
            let shape = Shape(part.components, Check::Finite, part.count());
            let description = "Its bias now, with what drift and the start added; the first step \
                               adds the random part";
            self.state(what, state, unit, place, shape, description);
        }
        let faults = |offset| (Quantity::SensorFaults, 4 * number + offset);
        self.state(
            name("fault"),
            ValueKind::Input,
            "",
            faults(0),
            Shape(&[], Check::Fault, 1),
            "What is wrong with it: none, frozen, dropped (nothing new arrives) or biased",
        );
        self.state(
            name("fault_bias"),
            ValueKind::Input,
            units.error,
            faults(1),
            Shape(units.components, Check::Finite, units.components.len().max(1)),
            "What is added to its measurements while its fault is biased",
        );
        self.read_only(
            name("samples"),
            state,
            "1",
            slots(Quantity::SensorMemory, sensor.memory.start + SensorMemory::SAMPLES, 1),
            "How many readings have arrived; when it changes, there is a new one",
        );
        self.read_only(
            name("age"),
            ValueKind::Derived,
            "s",
            Source::SensorAge(number),
            "How long ago its reading was measured",
        );
        self.read_only(
            name("memory"),
            state,
            UNKNOWN,
            slots(Quantity::SensorMemory, sensor.memory.start, sensor.memory.len()),
            "All that it remembers, such as readings on their way; its length depends on the \
             settings",
        );
        self.factor(
            name("delay_factor"),
            Variation::places(model)[3] + number,
            "Its delay, as a share of the model's; at most 1 has an effect",
        );
        self.parameters(Owner::Sensor(number), &format!("{path}/"));
    }

    /// Gives names to the numbers of the value that was added last.
    fn name_components(&mut self, components: Labels) {
        if let Some(entry) = self.entries.last_mut() {
            entry.info.components = components;
        }
    }
}
