//! What a trim can change besides the flight itself.

use std::f64::consts::PI;

use rustaerial_model::aircraft::{AircraftSpec, Source};
use rustaerial_model::{Model, Quantity, Range, State};

use crate::{Number, TrimError};

/// A number of a state that a [`Control`] writes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Place {
    /// [`Quantity::Controls`], [`Quantity::Properties`] or [`Quantity::JointForces`].
    pub quantity: Quantity,
    /// Which one of these.
    pub index: usize,
    /// It is the value of the control times this.
    pub factor: f64,
}

impl Place {
    /// The list that has the number. `None` for a quantity that a control cannot write.
    pub(crate) fn list<'a>(&self, state: &'a mut State<f64>) -> Option<&'a mut Vec<f64>> {
        match self.quantity {
            Quantity::Controls => Some(&mut state.controls),
            Quantity::Properties => Some(&mut state.properties),
            Quantity::JointForces => Some(&mut state.joint_forces),
            _ => None,
        }
    }
}

/// A control of a vehicle: the input of an actuator, a command of an aircraft such as
/// `fcs/elevator-cmd-norm`, a force along a joint, or several of these together.
#[derive(Clone, Debug, PartialEq)]
pub struct Control {
    /// How results call it.
    pub name: String,
    /// What it writes, at least one.
    pub places: Vec<Place>,
    /// Its value.
    pub value: Number,
}

impl Control {
    /// The input of an actuator, free within its control range. Of one with several inputs this
    /// is the first.
    ///
    /// # Errors
    ///
    /// When there is no such actuator.
    pub fn actuator(model: &Model<f64>, actuator: usize) -> Result<Self, TrimError> {
        let found = model.actuators().get(actuator).filter(|found| !found.controls.is_empty());
        let Some(found) = found else {
            return Err(TrimError::new(format!("there is no actuator with the number {actuator}")));
        };
        let name = match model.actuator_name(actuator) {
            "" => format!("actuator {actuator}"),
            name => name.to_owned(),
        };
        let value = match found.control_range {
            // A motor that only pushes one way is not at its end in most flights.
            Some(Range { lower, upper }) if lower >= 0.0 => {
                Number::free(f64::midpoint(lower, upper), lower, upper)
            }
            Some(Range { lower, upper }) => {
                Number::free(0.0_f64.min(upper).max(lower), lower, upper)
            }
            None => Number::free(0.0, -f64::INFINITY, f64::INFINITY),
        };
        let place =
            Place { quantity: Quantity::Controls, index: found.controls.start, factor: 1.0 };
        Ok(Self { name, places: vec![place], value })
    }

    /// All actuators that work.
    #[must_use]
    pub fn actuators(model: &Model<f64>) -> Vec<Self> {
        let all = model.actuators().iter().enumerate().filter(|(_, actuator)| actuator.is_enabled);
        all.filter_map(|(number, _)| Self::actuator(model, number).ok()).collect()
    }

    /// A number of an aircraft under one of its names, in the unit of that name. `aircraft` is its
    /// number in the model, and `spec` what it was built from.
    ///
    /// It is free from -1 to 1, or from 0 to 1 if the name is one of a throttle, flap or the
    /// like. Change [`value`](Self::value) for other limits.
    ///
    /// # Errors
    ///
    /// When nothing has this name, or when it cannot be changed.
    pub fn property(
        model: &Model<f64>,
        aircraft: usize,
        spec: &AircraftSpec,
        name: &str,
    ) -> Result<Self, TrimError> {
        let Some(compiled) = model.aircraft().get(aircraft) else {
            return Err(TrimError::new(format!("there is no aircraft with the number {aircraft}")));
        };
        let Some(view) = spec.properties.look_up(name, &spec.ground.contacts) else {
            return Err(TrimError::new(format!(
                "the aircraft has no '{name}'; the list of its values has all names"
            )));
        };
        let (Source::Stored(place), false) = (view.source, view.takes_size) else {
            return Err(TrimError::new(format!(
                "'{name}' follows from other values, so it cannot be a control; take the command \
                 that changes it"
            )));
        };
        if place >= compiled.stored_count {
            return Err(TrimError::new("this description belongs to another aircraft"));
        }
        let one_way = ["throttle", "mixture", "flap", "brake", "spoiler", "gear", "advance"];
        let is_one_way = one_way.iter().any(|part| name.contains(part));
        let value =
            if is_one_way { Number::free(0.5, 0.0, 1.0) } else { Number::free(0.0, -1.0, 1.0) };
        let place = Place {
            quantity: Quantity::Properties,
            index: compiled.stored + place,
            factor: 1.0 / view.factor,
        };
        Ok(Self { name: name.to_owned(), places: vec![place], value })
    }

    /// The commands of all throttles of an aircraft together, as `fcs/throttle-cmd-norm`.
    ///
    /// # Errors
    ///
    /// When it has no engine.
    pub fn throttles(
        model: &Model<f64>,
        aircraft: usize,
        spec: &AircraftSpec,
    ) -> Result<Self, TrimError> {
        let name = "fcs/throttle-cmd-norm";
        let property = |name: &str| Self::property(model, aircraft, spec, name);
        let throttles = spec.engines.iter().map(|engine| match engine.number {
            0 => property(name),
            number => property(&format!("{name}[{number}]")),
        });
        Self::together(name, throttles.collect::<Result<_, _>>()?)
    }

    /// Several controls that get the same value, such as all throttles. It has the limits of the
    /// first. Change the factors of [`places`](Self::places) for surfaces that move against each
    /// other.
    ///
    /// # Errors
    ///
    /// Without any control.
    pub fn together(name: &str, controls: Vec<Self>) -> Result<Self, TrimError> {
        let Some(value) = controls.first().map(|control| control.value) else {
            return Err(TrimError::new(format!("'{name}' needs at least one control")));
        };
        let places = controls.into_iter().flat_map(|control| control.places).collect();
        Ok(Self { name: name.to_owned(), places, value })
    }

    /// The same with another value or other limits.
    #[must_use]
    pub fn with_value(self, value: Number) -> Self {
        Self { value, ..self }
    }

    /// Writes a value to all its places, as a trim does. Places that the state does not have are
    /// left out.
    pub fn write(&self, state: &mut State<f64>, value: f64) {
        for place in &self.places {
            if let Some(number) = place.list(state).and_then(|list| list.get_mut(place.index)) {
                *number = value * place.factor;
            }
        }
    }

    /// Its value in a state: that of the first place.
    pub(crate) fn read(&self, state: &State<f64>) -> f64 {
        let value = |place: &Place| {
            let list = match place.quantity {
                Quantity::Controls => &state.controls,
                Quantity::Properties => &state.properties,
                Quantity::JointForces => &state.joint_forces,
                _ => return None,
            };
            Some(list.get(place.index)? / place.factor)
        };
        self.places.iter().find(|place| place.factor != 0.0).and_then(value).unwrap_or(0.0)
    }

    /// Checks that it can be written to states of this model.
    pub(crate) fn check(&self, model: &Model<f64>) -> Result<(), TrimError> {
        let is_right = |place: &Place| {
            let is_known = matches!(
                place.quantity,
                Quantity::Controls | Quantity::Properties | Quantity::JointForces
            );
            is_known && place.index < place.quantity.size(model) && place.factor.is_finite()
        };
        if self.places.is_empty() || !self.places.iter().all(is_right) {
            return Err(TrimError::new(format!(
                "the control '{}' belongs to another model: it writes a number that this one does \
                 not have",
                self.name
            )));
        }
        check(&self.name, self.value)
    }
}

/// Checks that a number makes sense.
pub(crate) fn check(name: &str, number: Number) -> Result<(), TrimError> {
    let is_right = match number {
        Number::Kept => true,
        Number::Given(value) => value.is_finite(),
        Number::Free(unknown) => {
            let Range { lower, upper } = unknown.range;
            unknown.start.is_finite()
                && lower <= upper
                && unknown.scale > 0.0
                && unknown.scale.is_finite()
        }
    };
    if is_right {
        return Ok(());
    }
    Err(TrimError::new(match number {
        Number::Free(_) => format!(
            "'{name}' needs a finite start, a lower limit below the upper one, and a scale above \
             zero"
        ),
        _ => format!("'{name}' needs a finite number"),
    }))
}

/// The limits at which the search for the place of a joint ends: a full turn for a hinge.
pub(crate) fn joint_number(start: f64, is_hinge: bool) -> Number {
    if is_hinge {
        return Number::Free(crate::solve::Unknown {
            start,
            range: Range { lower: start - PI, upper: start + PI },
            scale: 0.3,
        });
    }
    let range = Range { lower: f64::NEG_INFINITY, upper: f64::INFINITY };
    Number::Free(crate::solve::Unknown { start, range, scale: 0.1 })
}
