//! Accelerations of a state without a step, and states at rest.

use std::fmt::{self, Debug, Formatter};
use std::ops::Range;
use std::sync::Arc;

use rustaerial_dynamics::{Hold, Workspace, forward, forward_at_moment, hold, settle_rotors, step};
use rustaerial_flight::AircraftForces;
use rustaerial_math::{Real, Vec3};
use rustaerial_model::aircraft::{AircraftSpec, View};
use rustaerial_model::{
    BodyMotion, Dynamics, Model, Quantity, StageInput, Stages, State, StateError,
};
use rustaerial_sim::with_parts_of;

use crate::TrimError;

/// How long each call of [`hold`] stands for, in seconds. After so long a time, Tustin's rule, which
/// all filters use, turns what is left of the past around: nearly all of it, with the other sign.
/// The mean of two calls is then at the end, however slow or swinging the filter is.
const LONG: f64 = 1e6;
/// The most calls. Each part of a control system that waits for another needs about three.
const MOST_CALLS: usize = 120;
/// What counts as no change: so many times the rounding.
const ROUNDING: f64 = 1024.0;
/// How fast something may still change that adds up over time, in its unit for each second. It gets
/// what the solver leaves of its equations, times the gains of the control system.
const SLOW: f64 = 1e-6;

/// The short step for rates at a moment, in seconds. The fastest rotors need some milliseconds, so
/// its square leaves about 1e-6 of their rate.
const MOMENT: f64 = 1e-5;

/// What is a state of its own in a linear model, so it does not come to rest.
#[derive(Clone, Debug)]
pub(crate) struct Lags<T> {
    /// Each activation.
    pub activations: Vec<bool>,
    /// Each rotor.
    pub rotors: Vec<bool>,
    /// The engines of all aircraft.
    pub engines: bool,
    /// The speeds of the rotors meanwhile.
    pub speeds: Vec<T>,
}

/// Says whether a calculation has to stop.
#[derive(Clone, Default)]
struct Stop(Option<Arc<dyn Fn() -> bool + Send + Sync>>);

impl Debug for Stop {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        f.debug_tuple("Stop").field(&self.0.is_some()).finish()
    }
}

/// Computes the accelerations of states of one model. Allocates only when it is made.
///
/// It uses the calculation of the simulation, [`forward()`], so a state without accelerations here
/// has none in a simulation either.
#[derive(Clone, Debug)]
pub struct Evaluator<T: Real> {
    model: Arc<Model<T>>,
    stages: Arc<Stages<T>>,
    workspace: Workspace<T>,
    /// To read values of aircraft.
    aircraft: Option<AircraftForces<T>>,
    /// Whether something in control systems adds up over time.
    grows: bool,
    /// The places of integrals among the properties, and how fast each changes.
    integrals: Vec<usize>,
    integral_rates: Vec<T>,
    before: Vec<T>,
    /// The places among the properties that did not come to rest.
    restless: Vec<usize>,
    stop: Stop,
    /// The descriptions of the aircraft, which know the names of their numbers. It can be empty.
    specs: Arc<[AircraftSpec]>,
}

impl<T: Real> Evaluator<T> {
    /// With everything that is in the model.
    #[must_use]
    pub fn new(model: Arc<Model<T>>) -> Self {
        Self::with_stages(model, Stages::new())
    }

    /// With further forces too.
    #[must_use]
    pub fn with_stages(model: Arc<Model<T>>, stages: Stages<T>) -> Self {
        let controls = || model.aircraft().iter().map(|aircraft| &aircraft.control);
        let integrals: Vec<_> =
            controls().flat_map(|control| &control.integrals).copied().collect();
        Self {
            stages: Arc::new(with_parts_of(&model, stages)),
            workspace: Workspace::new(&model),
            aircraft: AircraftForces::new(&model),
            grows: controls().flat_map(|control| &control.timesteps).any(|step| step.grows),
            integral_rates: vec![T::ZERO; integrals.len()],
            integrals,
            before: model.property_start().to_vec(),
            restless: Vec::with_capacity(model.property_start().len()),
            stop: Stop::default(),
            specs: Arc::from([]),
            model,
        }
    }

    /// The same with the descriptions of the aircraft in the order of the model, so that results
    /// have the names of their numbers.
    #[must_use]
    pub fn with_names(self, specs: &[AircraftSpec]) -> Self {
        Self { specs: specs.into(), ..self }
    }

    pub(crate) fn specs(&self) -> &[AircraftSpec] {
        &self.specs
    }

    /// Ends trims, linear models and sweeps with this evaluator, and with copies of it, once
    /// `must_stop` is true. They ask it before each evaluation, from several threads, and return
    /// an error that [says so](TrimError::is_stop).
    pub fn stop_when(&mut self, must_stop: impl Fn() -> bool + Send + Sync + 'static) {
        self.stop = Stop(Some(Arc::new(must_stop)));
    }

    /// An error if the calculation has to stop.
    pub(crate) fn go_on(&self) -> Result<(), TrimError> {
        if self.stop.0.as_ref().is_some_and(|must_stop| must_stop()) {
            return Err(TrimError::stopped());
        }
        Ok(())
    }

    /// The model.
    #[must_use]
    pub fn model(&self) -> &Arc<Model<T>> {
        &self.model
    }

    /// What the last calculation left: the accelerations, the rates of activations, the motion and
    /// load of each body, contacts.
    #[must_use]
    pub fn workspace(&self) -> &Workspace<T> {
        &self.workspace
    }

    pub(crate) fn workspace_mut(&mut self) -> &mut Workspace<T> {
        &mut self.workspace
    }

    /// The acceleration for each velocity of the state as it is, as MuJoCo's `qacc`. Rotors turn
    /// as fast as the state says, and control systems of aircraft do not run.
    ///
    /// # Errors
    ///
    /// [`StateError::WrongSize`] if the state is of another model.
    pub fn accelerations(&mut self, state: &State<T>) -> Result<&[T], StateError> {
        forward(&self.model, &self.stages, state, &mut self.workspace)?;
        Ok(self.workspace.accelerations())
    }

    /// Brings everything to rest that follows from motion and controls after some time, and
    /// computes the accelerations then. The motion, the places of joints and the controls stay.
    ///
    /// - Actuators that follow their control value with a lag have reached it. Other activations,
    ///   such as integrals, stay, and [`Workspace::activation_rates`] says how fast they change.
    /// - Rotors turn as fast as they do in the end, and batteries have the voltage of that
    ///   current.
    /// - Aircraft forget what they remember. Their engines have reached their speed, filters and
    ///   actuators of control systems their end, and everything that went into a delay has arrived.
    ///   Each channel has run. So the result is a function of the state alone.
    /// - Integrals of control systems stay too, and [`integral_rates`](Self::integral_rates) says
    ///   how fast they change. The drift of sensors is as at the start.
    /// - Random numbers are those of the step of the state.
    ///
    /// With `is_steady`, the forces see a velocity that does not change in the axes of the body, as
    /// in a trim. Otherwise they see the change that they cause themselves, as in a linear
    /// model: some depend on how fast the angle of attack changes.
    ///
    /// Returns whether everything came to rest. An integral whose input is not zero does not, nor
    /// a control system that counts its runs; [`restless`](Self::restless) has what still changes.
    ///
    /// # Errors
    ///
    /// - [`StateError::WrongSize`] if the state is of another model.
    /// - [`StateError::NotFinite`] if a rotor or a number of an aircraft would not be finite. The
    ///   state can have any numbers then.
    pub fn settle(&mut self, state: &mut State<T>, is_steady: bool) -> Result<bool, StateError> {
        self.rest(state, is_steady, None)
    }

    /// The same, but what has a lag of its own stays as it is. Rotors then speed up as they do at
    /// this moment.
    pub(crate) fn rest(
        &mut self,
        state: &mut State<T>,
        is_steady: bool,
        mut lags: Option<&mut Lags<T>>,
    ) -> Result<bool, StateError> {
        let Self { model, stages, workspace, .. } = self;
        self.restless.clear();
        self.integral_rates.fill(T::ZERO);
        state.check(model)?;
        for actuator in model.actuators() {
            let (Dynamics::Filter(_) | Dynamics::ExactFilter(_), Some(place)) =
                (actuator.dynamics, actuator.activation)
            else {
                continue;
            };
            if lags.as_ref().is_some_and(|lags| lags.activations[place]) {
                continue;
            }
            let control = state.controls[actuator.controls.start];
            let control = actuator.control_range.map_or(control, |range| range.clamp(control));
            state.activations[place] =
                actuator.activation_range.map_or(control, |range| range.clamp(control));
        }
        if let Some(lags) = &mut lags {
            let turning = state.rotors.iter().zip(&mut lags.speeds);
            turning.for_each(|(rotor, speed)| *speed = rotor.speed);
        }
        settle_rotors(model, stages, state, workspace)?;
        if let Some(lags) = &lags {
            let kept = lags.speeds.iter().zip(&lags.rotors);
            for (rotor, (speed, is_kept)) in state.rotors.iter_mut().zip(kept) {
                if *is_kept {
                    rotor.speed = *speed;
                }
            }
        }
        let moment = lags.as_ref().map(|_| T::from_f64(MOMENT));
        for aircraft in model.aircraft() {
            let memory = aircraft.stored + aircraft.stored_count..aircraft.numbers.end;
            state.properties[memory.clone()].copy_from_slice(&model.property_start()[memory]);
            state.properties[aircraft.numbers.start..aircraft.stored].fill(T::ZERO);
        }
        if model.aircraft().is_empty() {
            match moment {
                Some(step) => forward_at_moment(model, stages, state, workspace, step)?,
                None => forward(model, stages, state, workspace)?,
            }
            return Ok(true);
        }
        let keeps_engines = lags.is_some_and(|lags| lags.engines);
        let time = T::from_f64(LONG);
        let hours = Hold { time, growth: T::ZERO, is_steady, keeps_engines, moment };
        let mut is_resting = false;
        for call in 1..=MOST_CALLS {
            self.before.copy_from_slice(&state.properties);
            hold(model, stages, state, workspace, &hours)?;
            if !state.properties.iter().all(|value| value.is_finite()) {
                return Err(StateError::NotFinite { quantity: Quantity::Properties });
            }
            let mut pairs = state.properties.iter_mut().zip(&self.before);
            // The first call notes that there was one.
            if call > 1 && pairs.all(|(now, before)| is_same(*now, *before)) {
                is_resting = true;
                break;
            }
            // What comes from one call before is right after each, and the rest in the middle.
            if call % 2 == 0 && call < MOST_CALLS {
                for (now, before) in state.properties.iter_mut().zip(&self.before) {
                    *now = (*now + *before) * T::HALF;
                }
            }
        }
        if is_resting && self.grows {
            // What adds up stood still so far. A second shows how fast it changes.
            self.before.copy_from_slice(&state.properties);
            hold(model, stages, state, workspace, &Hold { growth: T::ONE, ..hours })?;
            if !state.properties.iter().all(|value| value.is_finite()) {
                return Err(StateError::NotFinite { quantity: Quantity::Properties });
            }
            for (rate, place) in self.integral_rates.iter_mut().zip(&self.integrals) {
                *rate = state.properties[*place] - self.before[*place];
            }
        }
        let limit = if is_resting { T::from_f64(SLOW) } else { T::ZERO };
        let pairs = state.properties.iter().zip(&self.before).enumerate();
        let changed = pairs.filter(|(_, (now, before))| {
            !is_same(**now, **before) && (**now - **before).abs() > limit
        });
        self.restless.extend(changed.map(|(place, _)| place));
        if is_resting && self.grows {
            state.properties.copy_from_slice(&self.before);
        }
        Ok(self.restless.is_empty())
    }

    /// Makes a step of the model, without its controllers for rotors.
    pub(crate) fn step(&mut self, state: &mut State<T>) -> Result<(), StateError> {
        step(&self.model, &self.stages, state, &mut self.workspace)
    }

    /// The places of the integrals of all control systems among the
    /// [properties](State::properties).
    #[must_use]
    pub fn integrals(&self) -> &[usize] {
        &self.integrals
    }

    /// How fast each of them changes in the state that [`settle`](Self::settle) left, for a
    /// second.
    #[must_use]
    pub fn integral_rates(&self) -> &[T] {
        &self.integral_rates
    }

    /// The places among the [properties](State::properties) that still change in the state that
    /// the last [`settle`](Self::settle) left.
    #[must_use]
    pub fn restless(&self) -> &[usize] {
        &self.restless
    }

    /// The acceleration of the origin of a body with a free joint in world axes, and that of its
    /// turning in body axes. Zero for other bodies.
    pub(crate) fn root_acceleration(&self, body: usize) -> [Vec3<T>; 2] {
        let places = self.model.bodies().get(body).map(|body| body.velocities.clone());
        let found = places.and_then(|places| self.workspace.accelerations().get(places));
        match found {
            Some(&[a, b, c, d, e, f]) => [Vec3::new(a, b, c), Vec3::new(d, e, f)],
            _ => [Vec3::ZERO; 2],
        }
    }

    /// A value of an aircraft for the motion of the last calculation.
    pub(crate) fn property(
        &self,
        input: &StageInput<'_, T>,
        aircraft: usize,
        view: &View,
    ) -> Option<T> {
        let accelerations = self.workspace.accelerations();
        self.aircraft?.read(input, aircraft, view, self.workspace.aircraft(), accelerations)
    }
}

fn is_same<T: Real>(now: T, before: T) -> bool {
    (now - before).abs() <= (now.abs() + T::ONE) * T::EPSILON * T::from_f64(ROUNDING)
}

/// A body and those that hang on it. They come right after it.
pub(crate) fn parts<T: Real>(model: &Model<T>, body: usize) -> Range<usize> {
    let others = model.bodies().iter().skip(body + 1);
    body..body + 1 + others.take_while(|other| other.parent >= body).count()
}

/// The mass of a vehicle, and how far its centre is from the origin of its body, in world axes.
pub(crate) fn mass_and_center<T: Real>(
    model: &Model<T>,
    state: &State<T>,
    bodies: &[BodyMotion<T>],
    body: usize,
) -> (T, Vec3<T>) {
    let origin = bodies[body].pose.position;
    let (mut mass, mut sum) = (T::ZERO, Vec3::ZERO);
    for part in parts(model, body) {
        let own = &state.masses[part];
        mass += own.mass;
        sum += (bodies[part].pose.point_to_parent(own.center) - origin) * own.mass;
    }
    (mass, if mass > T::ZERO { sum * (T::ONE / mass) } else { Vec3::ZERO })
}
