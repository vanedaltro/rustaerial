//! The action levels without a task, for a person who flies.

use std::sync::Arc;

use rustaerial_math::Real;
use rustaerial_model::{Model, State};
use rustaerial_sim::multirotor::let_go;

use crate::registry::{Action, Registry};
use crate::settings::suggestion;
use crate::setup::vehicles;
use crate::{EnvError, Field, Settings, Setup, TermSpec, Touch, Vehicle, View};

/// Turns what somebody wants, such as turn rates, into the control values of one vehicle. It
/// is the action of a task, with the same controllers, settings and numbers, but without
/// episodes.
///
/// ```
/// use std::sync::Arc;
/// use rustaerial_env::{Pilot, TermSpec};
/// use rustaerial_model::State;
///
/// # fn main() -> Result<(), rustaerial_env::EnvError> {
/// # let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples/quadrotor.xml");
/// # let model = Arc::new(rustaerial_format::load_file(path).unwrap().model);
/// let mut pilot = Pilot::<f64>::new(Arc::clone(&model), &TermSpec::new("rates"), None)?;
/// // The thrust, and the turn rates about x, y and z.
/// assert_eq!(pilot.fields()[0].name, "thrust");
/// pilot.set_action(&[0.2, 0.0, 0.0, 0.0])?;
/// let mut state = State::new(&model);
/// // Before every engine step.
/// pilot.control(&mut state);
/// # Ok(())
/// # }
/// ```
pub struct Pilot<T: Real> {
    setup: Setup<T>,
    action: Box<dyn Action<T>>,
    fields: Vec<Field>,
    /// What is wanted now.
    wanted: Vec<T>,
    /// What the controllers remember.
    memory: Vec<T>,
    /// The control values of the vehicle.
    controls: Vec<T>,
}

impl<T: Real> std::fmt::Debug for Pilot<T> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Pilot").field("wanted", &self.wanted).finish_non_exhaustive()
    }
}

impl<T: Real> Pilot<T> {
    /// Prepares an action level, such as `rates`. Without the name of a body with a free
    /// joint, it flies the first one.
    ///
    /// # Errors
    ///
    /// When there is no such level or vehicle, a setting is wrong, or the vehicle cannot fly
    /// with this level.
    pub fn new(
        model: Arc<Model<T>>,
        level: &TermSpec,
        vehicle: Option<&str>,
    ) -> Result<Self, EnvError> {
        let names: Vec<String> = vehicle.into_iter().map(str::to_owned).collect();
        let mut vehicles = vehicles(&model, &names)?;
        vehicles.truncate(1);
        let timestep = model.options().timestep.to_f64();
        let mut setup = Setup {
            model,
            vehicles,
            steps_per_action: 1,
            action_time: timestep,
            action_limit: u32::MAX,
            commands: Vec::new(),
            aircraft: Vec::new(),
            action_size: 0,
            trims: None,
        };
        let levels = Registry::<T>::default().actions;
        let Some(entry) = levels.iter().find(|entry| entry.name == level.term) else {
            let known: Vec<&str> = levels.iter().map(|entry| entry.name).collect();
            let hint = suggestion(&level.term, &known);
            return Err(EnvError::task("action", format!("there is no '{}'{hint}", level.term)));
        };
        let mut settings =
            Settings::new(format!("action '{}'", level.term), level.settings.clone());
        let action = (entry.make)(&mut settings, &setup)?;
        settings.finish()?;
        let fields = action.fields();
        setup.action_size = fields.len();
        let mut pilot = Self {
            wanted: vec![T::ZERO; fields.len()],
            memory: vec![T::ZERO; action.memory()],
            controls: vec![T::ZERO; setup.vehicles[0].actuators.len()],
            setup,
            action,
            fields,
        };
        pilot.action.start(&mut pilot.wanted);
        Ok(pilot)
    }

    /// The numbers of an action.
    #[must_use]
    pub fn fields(&self) -> &[Field] {
        &self.fields
    }

    /// What it flies.
    #[must_use]
    pub fn vehicle(&self) -> &Vehicle {
        &self.setup.vehicles[0]
    }

    /// What it was told last.
    #[must_use]
    pub fn action(&self) -> &[T] {
        &self.wanted
    }

    /// Tells what is wanted from now on. Numbers beyond their range are cut to it.
    ///
    /// # Errors
    ///
    /// When there are too many or too few numbers, or one is not finite.
    pub fn set_action(&mut self, wanted: &[T]) -> Result<(), EnvError> {
        if wanted.len() != self.wanted.len() || !wanted.iter().all(|number| number.is_finite()) {
            let problem = format!("an action has {} finite numbers", self.wanted.len());
            return Err(EnvError::Batch(problem));
        }
        for ((own, wanted), field) in self.wanted.iter_mut().zip(wanted).zip(&self.fields) {
            let [low, high] = field.range.unwrap_or([-1.0, 1.0]).map(T::from_f64);
            let wanted = wanted.select_less(low, low, *wanted);
            *own = high.select_less(wanted, high, wanted);
        }
        Ok(())
    }

    /// Writes the control values of the vehicle into a state, and switches off the controller
    /// that the model has for it. Call it before every engine step.
    pub fn control(&mut self, state: &mut State<T>) {
        let_go(&self.setup.model, &self.setup.vehicles[0], state);
        let view = View {
            setup: &self.setup,
            state,
            agent: 0,
            actions_made: 0,
            actions: &self.wanted,
            previous: &self.wanted,
            commands: &[],
            touches: &[Touch::default()],
        };
        self.action.control(&view, &mut self.memory, &mut self.controls);
        for (&place, control) in self.setup.vehicles[0].controls.iter().zip(&self.controls) {
            state.controls[place] = *control;
        }
    }

    /// Forgets what the controllers learned, as at the start of an episode. The action stays.
    pub fn restart(&mut self) {
        self.memory.fill(T::ZERO);
    }

    /// Goes on for a pilot of the same level whose model had other parameters.
    pub fn take_over(&mut self, other: &Self) {
        if other.memory.len() == self.memory.len() && other.wanted.len() == self.wanted.len() {
            self.memory.clone_from(&other.memory);
            self.wanted.clone_from(&other.wanted);
        }
    }
}
