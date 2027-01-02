//! Reads and changes the numbers in the states of copies.

use rustaerial::dynamics::{Workspace, forward, motion, start_control_systems};
use rustaerial::math::{Frame, Quat};
use rustaerial::model::{BatchState, CopyMut, CopyRef, Quantity, Stages, StateError};
use rustaerial::sim::with_model_stages;
use rustaerial::{Model, State};

use super::fields::{ATTITUDE_COMPONENT, Owner, attitude, choose, word};
use super::sensors::FAULTS;
use super::{MotionPart, Slots, Source};
use crate::data::Data;

/// What the numbers of a state must be, besides finite.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Check {
    Finite,
    NotNegative,
    AboveZero,
    /// From 0 to 1.
    Share,
    /// Four numbers that get length one.
    Attitude,
    /// What a body can have. [`Slots::write`] does not check it, because it depends
    /// on the other numbers of the mass.
    Mass,
    /// A word for what is wrong with a sensor.
    Fault,
    /// 1 for true and 0 for false.
    Flag,
}

impl Slots {
    /// Calls `with` for each number.
    pub fn read(&self, copy: &CopyRef<'_, f64>, with: impl FnMut(f64)) {
        let lane = copy.quantity(self.quantity);
        let numbers = self.first..self.first + self.count;
        numbers.filter_map(|index| lane.get(index)).for_each(with);
    }

    /// What these numbers of the state mean.
    pub fn data(&self, numbers: &[f64]) -> Data {
        match (self.check, numbers) {
            (Check::Fault, [number]) => word(FAULTS, number),
            (Check::Flag, [number]) => Data::Flag(*number != 0.0),
            _ => Data::from_numbers(numbers),
        }
    }

    /// The numbers to write for this data, or what is wrong with it.
    pub fn accept(&self, component: Option<usize>, data: &Data) -> Result<Vec<f64>, String> {
        if component.is_some() && self.check == Check::Attitude {
            return Err(ATTITUDE_COMPONENT.into());
        }
        if self.check == Check::Fault {
            // What a person types as `none` is already nothing.
            let none = Data::Text("none".into());
            let word = if *data == Data::Nothing { &none } else { data };
            return Ok(vec![choose(FAULTS, word)?]);
        }
        if self.check == Check::Flag {
            return match data {
                Data::Flag(flag) => Ok(vec![f64::from(*flag)]),
                _ => Err("it is either true or false".into()),
            };
        }
        let count = if component.is_some() { 1 } else { self.count };
        let numbers = data.exactly(count)?;
        let fits = |fits: fn(&f64) -> bool| numbers.iter().all(fits);
        match self.check {
            Check::Attitude => return Ok(attitude(&numbers)?.to_array().to_vec()),
            Check::NotNegative if !fits(|number| *number >= 0.0) => {
                return Err("it must not be negative".into());
            }
            Check::AboveZero if !fits(|number| *number > 0.0) => {
                return Err("it must be above 0".into());
            }
            Check::Share if !fits(|number| (0.0..=1.0).contains(number)) => {
                return Err("it must be from 0 to 1".into());
            }
            _ => {}
        }
        Ok(numbers)
    }

    /// Writes accepted numbers into a copy.
    pub fn write(&self, copy: &mut CopyMut<'_, f64>, component: Option<usize>, numbers: &[f64]) {
        let first = self.first + component.unwrap_or(0);
        let lane = copy.quantity_mut(self.quantity);
        for (index, number) in numbers.iter().enumerate() {
            if let Some(slot) = lane.get_mut(first + index) {
                *slot = *number;
            }
        }
        // The rounding of the old value does not belong to the new one.
        let carry = match self.quantity {
            Quantity::Time => copy.quantity_mut(Quantity::TimeCarry).get_mut(0),
            Quantity::Batteries => copy.quantity_mut(Quantity::Batteries).get_mut(self.first + 1),
            _ => None,
        };
        if let Some(carry) = carry {
            *carry = 0.0;
        }
    }
}

/// Finds out how bodies move that are not free. Keeps its memory, because a
/// recording asks for each row.
#[derive(Debug)]
pub(crate) struct Motions {
    pub(super) state: State<f64>,
    pub(super) workspace: Workspace<f64>,
    /// The forces of a model with aircraft, whose values follow from them.
    stages: Option<Stages<f64>>,
}

impl Motions {
    pub fn new(model: &Model<f64>) -> Self {
        let has_aircraft = !model.aircraft().is_empty();
        let stages = has_aircraft.then(|| with_model_stages(model, Stages::new()));
        Self { state: State::new(model), workspace: Workspace::new(model), stages }
    }

    /// Goes to a copy. [`read`](Self::read) then tells about it.
    pub fn look_at(&mut self, model: &Model<f64>, copy: &CopyRef<'_, f64>) {
        copy.load(&mut self.state);
        // Cannot fail, because the state came from this model.
        let _ = match &self.stages {
            Some(stages) => {
                // Before the first step, this shows what control systems do at the start.
                let _ = start_control_systems(model, stages, &mut self.state, &mut self.workspace);
                forward(model, stages, &self.state, &mut self.workspace)
            }
            None => motion(model, &self.state, &mut self.workspace),
        };
    }

    /// Goes to a copy, and calculates all that acts on it too.
    pub fn act(
        &mut self,
        model: &Model<f64>,
        stages: &Stages<f64>,
        copy: &CopyRef<'_, f64>,
    ) -> Result<(&State<f64>, &Workspace<f64>), StateError> {
        copy.load(&mut self.state);
        forward(model, stages, &self.state, &mut self.workspace)?;
        Ok((&self.state, &self.workspace))
    }

    /// The state of the copy.
    pub fn state(&self) -> &State<f64> {
        &self.state
    }

    /// Where a body is.
    pub fn pose(&self, body: usize) -> Option<Frame<f64>> {
        self.workspace.bodies().get(body).map(|motion| motion.pose)
    }

    pub fn read(&self, body: usize, part: MotionPart, with: impl FnMut(f64)) {
        let Some(body) = self.workspace.bodies().get(body) else { return };
        let rotation = body.pose.rotation;
        match part {
            MotionPart::Position => body.pose.position.to_array().into_iter().for_each(with),
            MotionPart::Attitude => {
                Quat::from_matrix(rotation).to_array().into_iter().for_each(with);
            }
            // The engine keeps it in the axes of the body.
            MotionPart::Velocity => {
                (rotation * body.velocity.linear).to_array().into_iter().for_each(with);
            }
            MotionPart::AngularVelocity => {
                body.velocity.angular.to_array().into_iter().for_each(with);
            }
        }
    }
}

/// Where to write into a state, the parameter that changes too, and the numbers.
type Accepted = (Slots, Option<(Owner, usize)>, Vec<f64>);

impl Source {
    /// What changes in a state for this data, and the parameter that changes with it.
    pub fn accept(&self, component: Option<usize>, data: &Data) -> Result<Accepted, String> {
        match self {
            Self::State { slots, parameter } => {
                Ok((*slots, *parameter, slots.accept(component, data)?))
            }
            Self::Scaled { slots, scale } => {
                let numbers = slots.accept(component, data)?.into_iter();
                Ok((*slots, None, numbers.map(|number| scale.number(number)).collect()))
            }
            _ => Err("it cannot be changed".into()),
        }
    }

    /// Whether [`read_copy`](Self::read_copy) needs somebody who looked at the copy.
    pub fn needs_motions(&self) -> bool {
        matches!(self, Self::Motion { .. } | Self::Aircraft { .. } | Self::Air { .. })
    }

    /// The numbers of a value that a copy has, or none if it is a parameter.
    /// `motions` must look at this copy if the value [needs](Self::needs_motions) them.
    pub fn read_copy(
        &self,
        model: &Model<f64>,
        copy: &CopyRef<'_, f64>,
        motions: Option<&Motions>,
        mut with: impl FnMut(f64),
    ) {
        #[allow(clippy::cast_precision_loss, reason = "2^53 steps take centuries")]
        match *self {
            Self::State { slots, .. } => slots.read(copy, with),
            Self::Steps => with(copy.steps() as f64),
            Self::Motion { body, part } => {
                if let Some(motions) = motions {
                    motions.read(body, part, with);
                }
            }
            Self::Scaled { slots, scale } => slots.read(copy, |number| with(scale.value(number))),
            Self::Aircraft { number, ref view } => {
                let value = motions.and_then(|motions| motions.aircraft(model, number, view));
                if let Some(value) = value {
                    with(value);
                }
            }
            Self::Air { body, point, reading } => {
                if let Some(motions) = motions {
                    motions.air(model, (body, point), reading, with);
                }
            }
            Self::ChargeLeft(number) => {
                if let (Some(battery), Some(state)) =
                    (copy.varied_battery(model, number), copy.battery(number))
                {
                    with(battery.charge_left(&state));
                }
            }
            Self::SensorAge(number) => {
                if let Some(sensor) = model.sensors().get(number) {
                    // Without a reading, the zeros that it shows are as old as the copy.
                    let age = copy.sensor_status(sensor).age.map_or(copy.steps(), u64::from);
                    with(age as f64 * model.options().timestep);
                }
            }
            Self::Parameter(..) | Self::Seed | Self::Copy => {}
        }
    }
}

/// Every copy, or only one.
pub(crate) fn for_copies(
    states: &mut BatchState<f64>,
    copy: Option<usize>,
    mut work: impl FnMut(&mut CopyMut<'_, f64>),
) {
    let copies = copy.map_or(0..states.copies(), |copy| copy..copy + 1);
    for copy in copies {
        if let Some(mut copy) = states.copy_mut(copy) {
            work(&mut copy);
        }
    }
}
