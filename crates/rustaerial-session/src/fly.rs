//! Flying by hand: what a person wants becomes control values before every step.

use rustaerial::env::{Pilot, TermSpec};
use rustaerial::model::Quantity;
use rustaerial::{Model, State};
use serde::{Deserialize, Serialize};
use std::sync::Arc;

use crate::{Session, SessionError};

/// How a vehicle is flown.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct FlyRequest {
    /// The action level, as in learning environments: `motor`, `rates`, `attitude`,
    /// `velocity` or `position`. All but `motor` use a controller.
    pub level: String,
    /// The body that is flown, which must have a free joint. Without a name, the first one.
    #[serde(default)]
    pub vehicle: Option<String>,
}

impl FlyRequest {
    /// The first vehicle of the model, with this level.
    pub fn new(level: impl Into<String>) -> Self {
        Self { level: level.into(), vehicle: None }
    }
}

/// How the vehicle is flown now.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Flying {
    /// The action level.
    pub level: String,
    /// The name of the body that is flown.
    pub vehicle: String,
    /// The number of that body.
    pub body: usize,
    /// What each number of [`Session::steer`] is, such as `roll_rate`.
    pub fields: Vec<String>,
    /// The numbers that were given last.
    pub action: Vec<f64>,
}

/// The one who flies copy 0.
pub(crate) struct Hands {
    request: FlyRequest,
    pilot: Pilot<f64>,
    state: State<f64>,
}

impl Session {
    /// From now on, what [`steer`](Self::steer) says flies copy 0: it gives the control
    /// values of the vehicle before every step. At first it hovers, or as near to that as
    /// the level can. Someone who flies already goes on with the other level.
    ///
    /// # Errors
    ///
    /// When there is no such level or vehicle, or the vehicle cannot be flown like this.
    pub fn fly(&mut self, request: &FlyRequest) -> Result<(), SessionError> {
        let model = self.simulation.model();
        let pilot = pilot(model, request)?;
        self.hands = Some(Hands { request: request.clone(), pilot, state: State::new(model) });
        Ok(())
    }

    /// What the vehicle should do from now on, with the numbers of the level, each from -1
    /// to 1.
    ///
    /// # Errors
    ///
    /// When nobody flies, or the numbers are too many, too few or not finite.
    pub fn steer(&mut self, action: &[f64]) -> Result<(), SessionError> {
        let Some(hands) = &mut self.hands else {
            return Err(SessionError::Request("nobody flies the vehicle".into()));
        };
        let steered = hands.pilot.set_action(action);
        steered.map_err(|error| SessionError::Request(error.to_string()))
    }

    /// Lets go. The control values stay as they are now.
    pub fn stop_flying(&mut self) {
        self.hands = None;
    }

    /// How the vehicle is flown, if somebody does.
    #[must_use]
    pub fn flying(&self) -> Option<Flying> {
        let Hands { request, pilot, .. } = self.hands.as_ref()?;
        Some(Flying {
            level: request.level.clone(),
            vehicle: pilot.vehicle().name.clone(),
            body: pilot.vehicle().bodies.start,
            fields: pilot.fields().iter().map(|field| field.name.clone()).collect(),
            action: pilot.action().to_vec(),
        })
    }

    /// The one who flies, for a model with other parameters.
    pub(crate) fn hands_for(&self, model: &Arc<Model<f64>>) -> Result<Option<Hands>, SessionError> {
        let Some(hands) = &self.hands else { return Ok(None) };
        let mut pilot = pilot(model, &hands.request)?;
        pilot.take_over(&hands.pilot);
        let request = hands.request.clone();
        Ok(Some(Hands { request, pilot, state: State::new(model) }))
    }

    /// A new start, of which the controllers know nothing.
    pub(crate) fn restart_flying(&mut self) {
        if let Some(hands) = &mut self.hands {
            hands.pilot.restart();
        }
    }

    /// Gives the control values for the next step.
    pub(crate) fn control(&mut self) {
        let Some(Hands { pilot, state, .. }) = &mut self.hands else { return };
        let states = self.simulation.states_mut();
        if states.load(0, state).is_err() {
            return;
        }
        pilot.control(state);
        if let Some(mut copy) = states.copy_mut(0) {
            let controls = copy.quantity_mut(Quantity::Controls);
            for (place, control) in controls.iter_mut().zip(&state.controls) {
                *place = *control;
            }
        }
    }
}

fn pilot(model: &Arc<Model<f64>>, request: &FlyRequest) -> Result<Pilot<f64>, SessionError> {
    let level = TermSpec::new(&request.level);
    let pilot = Pilot::new(Arc::clone(model), &level, request.vehicle.as_deref());
    pilot.map_err(|error| SessionError::Request(format!("it cannot be flown: {error}")))
}
