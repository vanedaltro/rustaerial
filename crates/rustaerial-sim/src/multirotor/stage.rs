use rustaerial_math::{Real, Vec3};
use rustaerial_model::{
    BuildError, ControlLevel, Element, ForceStage, Forces, Model, StageInput, Stages, State,
};

use super::airframe::most_thrusts;
use super::loops::{
    MOST_ROTORS, default_attitude_gain, default_position_gain, default_rate_gain,
    default_velocity_gain, default_yaw_gain, most_yaw_gain, steps_of,
};
use super::{Airframe, Goal, Loops, MEMORY, Vehicle, actuated_bodies, lag};

/// The [`Controller`](rustaerial_model::Controller)s of a model at work.
#[derive(Clone, Debug)]
pub struct Controllers<T> {
    list: Vec<Flown<T>>,
}

/// A controller with its vehicle.
#[derive(Clone, Debug)]
struct Flown<T> {
    level: ControlLevel,
    /// The place of its numbers in the state, see `Controller::numbers`.
    first: usize,
    vehicle: Vehicle,
    frame: Airframe<T>,
    loops: Loops<T>,
}

impl<T: Real> Controllers<T> {
    /// The controllers of a model, if it has some. They take their gains from how the vehicles
    /// fly with these `stages`.
    ///
    /// # Errors
    ///
    /// When a controller cannot fly its vehicle, for example because the rotors are too weak.
    pub fn new(model: &Model<T>, stages: &Stages<T>) -> Result<Option<Self>, BuildError> {
        Self::with_stop(model, stages, &|| Ok(()))
    }

    /// The same, but asks `go_on` before each part of the work, and ends with its error.
    fn with_stop(
        model: &Model<T>,
        stages: &Stages<T>,
        go_on: &dyn Fn() -> Result<(), String>,
    ) -> Result<Option<Self>, BuildError> {
        if model.controllers().is_empty() {
            return Ok(None);
        }
        let wrong = |number: usize, problem: String| {
            BuildError::new(Element::Controller(number), model.controller_name(number), problem)
        };
        let state = State::new(model);
        let owners = actuated_bodies(model);
        let limits = most_thrusts(model, stages, &state).map_err(|problem| wrong(0, problem))?;
        let describe = |number: usize| {
            go_on()?;
            let controller = &model.controllers()[number];
            let vehicle = Vehicle::new(model, controller.body, &owners)?;
            let frame = Airframe::describe(model, &vehicle, &state, &limits)?;
            let frame = if controller.level == ControlLevel::Mixer {
                frame.with_few_rotors()?
            } else if model.options().gravity.norm() == T::ZERO {
                return Err("only the level 'mixer' works without gravity".into());
            } else {
                frame.if_flyable()?
            };
            let most = most_yaw_gain(&frame);
            if controller.settings.yaw_gain.is_some_and(|gain| gain > most) {
                return Err(format!(
                    "its rotors are tilted so that they turn it the wrong way at first, and with a \
                     yaw_gain above {most:.3} it would swing"
                ));
            }
            Ok((number, vehicle, frame))
        };
        let count = model.controllers().len();
        let parts = (0..count).map(|number| describe(number).map_err(|it| wrong(number, it)));
        let mut parts = parts.collect::<Result<Vec<_>, _>>()?;
        // A mixer does not need to know how fast its rotors are.
        let is_slow = |number: usize| model.controllers()[number].level != ControlLevel::Mixer;
        let slow: Vec<_> = parts.iter().filter(|(number, ..)| is_slow(*number)).collect();
        let flyers: Vec<_> = slow.iter().map(|(_, vehicle, frame)| (vehicle, frame)).collect();
        let lags = lag::measure(model, stages, &flyers, &state, go_on)
            .map_err(|(flyer, problem)| wrong(slow[flyer].0, problem))?;
        for ((.., frame), lag) in parts.iter_mut().filter(|it| is_slow(it.0)).zip(lags) {
            frame.lag = lag;
        }
        let list = parts.into_iter();
        let list = list.map(|(number, vehicle, frame)| Flown::new(model, number, vehicle, frame));
        Ok(Some(Self { list: list.collect() }))
    }
}

impl<T: Real> Flown<T> {
    fn new(model: &Model<T>, number: usize, vehicle: Vehicle, frame: Airframe<T>) -> Self {
        let controller = &model.controllers()[number];
        let own = &controller.settings;
        let timestep = model.options().timestep.to_f64();
        let every = steps_of(own.rate, timestep);
        #[allow(clippy::cast_precision_loss, reason = "a rate is no such number of steps")]
        let period = every as f64 * timestep;
        let frames = std::slice::from_ref(&frame);
        let rate = own.rate_gain.unwrap_or_else(|| default_rate_gain(frames, period));
        let yaw = own.yaw_gain.unwrap_or_else(|| default_yaw_gain(frames, rate));
        let attitude = own.attitude_gain.unwrap_or_else(|| default_attitude_gain(rate));
        let velocity = own.velocity_gain.unwrap_or_else(|| default_velocity_gain(attitude));
        let position = own.position_gain.unwrap_or_else(|| default_position_gain(velocity));
        let loops = Loops {
            gravity: model.options().gravity.norm(),
            every,
            period: T::from_f64(period),
            rate_gain: T::from_f64(rate),
            yaw_gain: T::from_f64(yaw),
            attitude_gain: T::from_f64(attitude),
            velocity_gain: T::from_f64(velocity),
            position_gain: T::from_f64(position),
            most_rate: own.most_rate.cast(),
            most_slope: T::from_f64(own.most_tilt.tan()),
            most_speed: own.most_speed.cast(),
        };
        Self { level: controller.level, first: controller.numbers.start, vehicle, frame, loops }
    }

    fn steer(&self, state: &mut State<T>) {
        let numbers = &mut state.properties[self.first..][..5 + MEMORY];
        let (told, kept) = numbers.split_at_mut(5);
        if told[0] == T::ZERO {
            // What it learned is old when it works again.
            kept.fill(T::ZERO);
            return;
        }
        if !self.loops.is_due(state.steps) {
            return;
        }
        let goal = goal(self.level, [told[1], told[2], told[3], told[4]]);
        let mut memory = [T::ZERO; MEMORY];
        memory.copy_from_slice(kept);
        let mut given = [(0, T::ZERO); MOST_ROTORS];
        let mut count = 0;
        self.loops.fly(&self.frame, &self.vehicle, state, &goal, &mut memory, |slot, control| {
            given[count] = (slot, control);
            count += 1;
        });
        for (slot, control) in &given[..count] {
            state.controls[self.vehicle.controls[*slot]] = *control;
        }
        state.properties[self.first + 5..][..MEMORY].copy_from_slice(&memory);
    }
}

/// What the four commands of a level mean.
fn goal<T: Real>(level: ControlLevel, [a, b, c, d]: [T; 4]) -> Goal<T> {
    match level {
        ControlLevel::Mixer => Goal::Forces { thrust: a, torque: Vec3::new(b, c, d) },
        ControlLevel::Rates => Goal::Rates { thrust: a, rates: Vec3::new(b, c, d) },
        ControlLevel::Attitude => Goal::Attitude { thrust: a, roll: b, pitch: c, heading_rate: d },
        ControlLevel::Velocity => Goal::Velocity { velocity: Vec3::new(a, b, c), heading_rate: d },
        ControlLevel::Position => Goal::Position { position: Vec3::new(a, b, c), heading: d },
    }
}

impl<T: Real> ForceStage<T> for Controllers<T> {
    fn apply(&self, _: &StageInput<'_, T>, _: &mut Forces<T>) {}

    fn steer(&self, _: &Model<T>, state: &mut State<T>) {
        for flown in &self.list {
            flown.steer(state);
        }
    }
}

/// Switches off the controller that the model has for a vehicle, so that the control values come
/// from somewhere else: a policy, or somebody who flies by hand.
pub fn let_go<T: Real>(model: &Model<T>, vehicle: &Vehicle, state: &mut State<T>) {
    for controller in model.controllers() {
        if controller.body == vehicle.bodies.start {
            state.properties[controller.numbers.start] = T::ZERO;
        }
    }
}

/// Whether all controllers of a model can fly their vehicles. That takes some steps of the whole
/// model. `go_on` is asked before each, and its error ends the work.
///
/// # Errors
///
/// Names the first that cannot, and says why.
pub fn check<T: Real>(
    model: &Model<T>,
    go_on: &dyn Fn() -> Result<(), String>,
) -> Result<(), BuildError> {
    if model.controllers().is_empty() {
        return Ok(());
    }
    let stages = crate::cpu::with_parts_of(model, Stages::new());
    Controllers::with_stop(model, &stages, go_on).map(|_| ())
}
