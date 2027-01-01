//! Sensors: what is true at the start of a step, and the readings that follow from it.
//!
//! 1. [`measure_due`] runs after the accelerations at the start of a step are known. It
//!    writes the true values of every sensor that is due into the workspace. A force stage
//!    can know them ([`ForceStage::measure`](rustaerial_model::ForceStage::measure)), and
//!    otherwise `truth` computes them.
//! 2. [`Sensors::finish`] runs at the end, when it is sure that the step succeeded. It
//!    applies the errors (`chain`) and delays (`delay`), and writes into the state. So a
//!    step that fails leaves everything as it was.

mod chain;
mod delay;
mod distance;
mod load;
mod ray;
mod subtree;
mod touch;
mod truth;

use rustaerial_math::{Real, SpatialMotion};
use rustaerial_model::{
    Forces, Model, Sensor, SensorFault, SensorKind, SensorMemory, SensorTargetKind, StageInput,
    StageKind, Stages, State, StateError,
};

use crate::Workspace;
use crate::actuation;
use crate::collision::distance as gap;
use crate::forward::{Implicit, forward, make_explicit};

/// What sensors keep in the workspace. Empty for a model without any.
#[derive(Clone, Debug)]
pub(crate) struct Sensors<T> {
    /// The true values, in the places of the readings.
    values: Vec<T>,
    /// The acceleration that each body feels, in its axes and about its origin. Empty if
    /// no sensor needs it.
    bodies: Vec<SpatialMotion<T>>,
    /// Keeps the accelerations of the step meanwhile.
    accelerations: Vec<T>,
    /// The force of all actuators along each velocity, for those sensors that ask for it.
    efforts: Vec<T>,
    /// The forces of propellers and the like, for load cells.
    loads: Option<Forces<T>>,
    /// The force of everything along each tendon, for load cells. Empty if none of them goes
    /// through places.
    tensions: Vec<T>,
    /// Memory for the distances between shapes.
    distances: Option<gap::Memory<T>>,
}

/// Which parts of [`Sensors`] a sensor needs.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[allow(clippy::struct_excessive_bools, reason = "a set of independent parts")]
struct Needs {
    accelerations: bool,
    efforts: bool,
    loads: bool,
    distances: bool,
}

impl Needs {
    fn of(kind: SensorKind) -> Self {
        let loads = matches!(kind, SensorKind::Force | SensorKind::Torque);
        let is_acceleration = matches!(
            kind,
            SensorKind::Accelerometer
                | SensorKind::FrameAcceleration
                | SensorKind::FrameAngularAcceleration
        );
        Self {
            accelerations: loads || is_acceleration,
            efforts: kind == SensorKind::JointActuatorForce,
            loads,
            distances: kind.info().target == SensorTargetKind::Between,
        }
    }

    fn of_all<T: Real>(model: &Model<T>) -> Self {
        let sensors = model.sensors().iter().map(|sensor| Self::of(sensor.kind));
        sensors.fold(Self::default(), |all, own| Self {
            accelerations: all.accelerations || own.accelerations,
            efforts: all.efforts || own.efforts,
            loads: all.loads || own.loads,
            distances: all.distances || own.distances,
        })
    }
}

impl<T: Real> Sensors<T> {
    pub fn new(model: &Model<T>) -> Self {
        let has = |needs: bool, count: usize| if needs { count } else { 0 };
        let needs = Needs::of_all(model);
        let (bodies, velocities) = (model.bodies().len(), model.velocity_count());
        let is_pulled = needs.loads && model.tendons().iter().any(|tendon| tendon.is_spatial);
        Self {
            values: vec![T::ZERO; model.sensor_value_count()],
            bodies: vec![SpatialMotion::ZERO; has(needs.accelerations, bodies)],
            accelerations: vec![T::ZERO; has(needs.accelerations, velocities)],
            efforts: vec![T::ZERO; has(needs.efforts, velocities)],
            loads: needs.loads.then(|| Forces::new(model)),
            tensions: vec![T::ZERO; has(is_pulled, model.tendons().len())],
            distances: needs.distances.then(gap::Memory::new),
        }
    }

    /// Whether this is the memory for the sensors of a model that has the right number of
    /// bodies and velocities.
    #[inline]
    pub fn fits(&self, model: &Model<T>) -> bool {
        // Every step asks, also those of models without sensors.
        model.sensors().is_empty() && self.values.is_empty() || self.has_all(model)
    }

    #[inline(never)]
    fn has_all(&self, model: &Model<T>) -> bool {
        let has = Needs {
            accelerations: !self.bodies.is_empty(),
            efforts: !self.efforts.is_empty() || model.velocity_count() == 0,
            loads: self.loads.is_some(),
            distances: self.distances.is_some(),
        };
        let needs = Needs::of_all(model);
        let is_enough = |needs: bool, has: bool| has || !needs;
        self.values.len() == model.sensor_value_count()
            && is_enough(needs.accelerations, has.accelerations)
            && is_enough(needs.efforts, has.efforts)
            && is_enough(needs.loads, has.loads)
            && is_enough(needs.distances, has.distances)
    }

    /// Whether the readings of this step will be finite.
    #[inline(never)]
    pub fn is_finite(&self, model: &Model<T>, state: &State<T>) -> bool {
        // Together with the largest settings that a sensor can have this is still a finite
        // number in 32 bit.
        let largest = T::from_f64(1e25);
        let is_true = |sensor: &Sensor<T>| {
            !is_due(sensor, state) || are_within(largest, &self.values[sensor.values.clone()])
        };
        let is_fault = |fault: &SensorFault<T>| match fault {
            SensorFault::Biased(bias) => are_within(largest, &bias.to_array()),
            _ => true,
        };
        // The largest reading is about 2e37, and sums of a few of them are finite too.
        let largest_reading = T::from_f64(4e37);
        let is_memory = |sensor: &Sensor<T>| {
            let memory = &state.sensor_memory[sensor.memory.clone()];
            let (head, rest) = memory.split_at(SensorMemory::HEAD);
            // The bias, and its instability.
            let (errors, ring) = rest.split_at(rest.len() - delay::ring_size(sensor));
            are_within(largest_reading, head)
                && are_within(largest, errors)
                && are_within(largest_reading, ring)
        };
        model.sensors().iter().all(|sensor| is_true(sensor) && is_memory(sensor))
            && state.sensor_faults.iter().all(is_fault)
    }

    /// Makes the readings from the true values. The state still has the number of steps
    /// from the start of the step.
    #[inline(never)]
    pub fn finish(&mut self, model: &Model<T>, state: &mut State<T>) {
        let (seed, copy, step) = (state.key.seed, state.key.copy, state.steps);
        let State { sensor_values, sensor_memory, sensor_faults, variation, .. } = state;
        let faults = sensor_faults.iter().zip(&variation.sensor_delays);
        for (sensor, (fault, delay)) in model.sensors().iter().zip(faults) {
            let memory = &mut sensor_memory[sensor.memory.clone()];
            let shown = &mut sensor_values[sensor.values.clone()];
            let measured = &mut self.values[sensor.values.clone()];
            if memory[SensorMemory::STARTED] == T::ZERO {
                memory[SensorMemory::STARTED] = T::ONE;
                delay::start(sensor, step, memory);
            }
            let is_due = memory[SensorMemory::WAIT] <= T::ZERO;
            if is_due {
                let moment = chain::Moment { seed, copy, step };
                chain::apply(sensor, *fault, moment, memory, measured);
            }
            let link = delay::Link { delay: sensor.chain.delay * *delay, fault: *fault };
            delay::pass_on(sensor, link, step, memory, is_due.then_some(measured), shown);
            if is_due {
                delay::wait_for_next(sensor, memory);
            }
            memory[SensorMemory::WAIT] -= T::ONE;
        }
    }
}

/// Whether no number is larger than this or undefined. It does not stop at the first one,
/// so that the compiler can compare several at once: a long delay has thousands.
fn are_within<T: Real>(largest: T, values: &[T]) -> bool {
    values.iter().fold(true, |all, value| all & (value.abs() <= largest))
}

/// Whether a sensor measures in the step that begins now.
fn is_due<T: Real>(sensor: &Sensor<T>, state: &State<T>) -> bool {
    state.sensor_memory[sensor.memory.start + SensorMemory::WAIT] <= T::ZERO
}

/// Computes the true values of the sensors that measure in this step.
/// [`evaluate`](crate::forward::evaluate) must have filled the workspace for the start of
/// the step, with `implicit`.
#[inline(never)]
pub(crate) fn measure_due<T: Real>(
    model: &Model<T>,
    stages: &Stages<T>,
    state: &State<T>,
    workspace: &mut Workspace<T>,
    implicit: Implicit<T>,
) {
    measure_some(model, stages, state, workspace, implicit, |sensor| is_due(sensor, state));
}

fn measure_some<T: Real>(
    model: &Model<T>,
    stages: &Stages<T>,
    state: &State<T>,
    workspace: &mut Workspace<T>,
    implicit: Implicit<T>,
    is_wanted: impl Fn(&Sensor<T>) -> bool,
) {
    let mut done = Needs::default();
    for sensor in model.sensors().iter().filter(|sensor| is_wanted(sensor)) {
        let needs = Needs::of(sensor.kind);
        if needs.accelerations && !done.accelerations {
            done.accelerations = true;
            // Sensors show what the forces at the start of the step cause. The step itself
            // goes on with what implicit damping leaves of it.
            workspace.sensors.accelerations.copy_from_slice(&workspace.accelerations);
            make_explicit(model, state, workspace, implicit);
            truth::accelerate_bodies(model, workspace);
            if !workspace.sensors.tensions.is_empty() {
                load::find_tensions(model, workspace);
            }
            workspace.accelerations.copy_from_slice(&workspace.sensors.accelerations);
        }
        let Workspace { bodies, links, axes, tendons, actuation, rotors, sensors, .. } =
            &mut *workspace;
        if needs.efforts && !done.efforts && !model.actuators().is_empty() {
            done.efforts = true;
            let efforts = actuation::efforts(model, bodies, links, axes, tendons, actuation);
            sensors.efforts.copy_from_slice(efforts);
        }
        let input = StageInput { model, state, bodies, rotor_accelerations: &rotors.accelerations };
        if needs.loads
            && !done.loads
            && let Some(loads) = &mut sensors.loads
        {
            done.loads = true;
            loads.reset(false);
            stages.apply_some(StageKind::Aerodynamics.., &input, loads);
        }
        if !stages.measure(&input, sensor, &mut sensors.values[sensor.values.clone()]) {
            truth::measure(model, state, workspace, sensor);
        }
    }
}

/// Computes what every sensor would show now if it had no errors and no delay. The order is
/// that of [`State::sensor_values`]. The state does not change, also not its readings.
///
/// After [`step()`](crate::step()) these are the true values at the end of the step, while
/// the readings are from its start.
///
/// # Errors
///
/// [`StateError::WrongSize`] if the state is of another model.
pub fn measure<'w, T: Real>(
    model: &Model<T>,
    stages: &Stages<T>,
    state: &State<T>,
    workspace: &'w mut Workspace<T>,
) -> Result<&'w [T], StateError> {
    if model.sensors().is_empty() {
        state.check(model)?;
        return Ok(&[]);
    }
    forward(model, stages, state, workspace)?;
    measure_some(model, stages, state, workspace, Implicit::NONE, |_| true);
    Ok(&workspace.sensors.values)
}
