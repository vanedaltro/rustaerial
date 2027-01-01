//! The terms that come with this crate. Each file has the terms of one kind, and a `list` of
//! them with their names.

pub(crate) mod actions;
pub(crate) mod commands;
pub(crate) mod ends;
pub(crate) mod observations;
pub(crate) mod random;
pub(crate) mod rewards;
#[cfg(test)]
mod tests;

use rustaerial_math::{Real, Vec3};

use crate::setup::FreeBody;
use crate::{EnvError, Settings, Setup, Touch, View};

/// The axes in which a vector is given.
#[derive(Clone, Copy, Debug)]
enum Axes {
    World,
    Body,
}

impl Axes {
    /// Reads the setting `axes`.
    fn read(settings: &mut Settings) -> Result<Self, EnvError> {
        let choice = settings.choice("axes", Some("world"), &["world", "body"])?;
        Ok(if choice == 0 { Self::World } else { Self::Body })
    }

    /// Turns a vector from world axes into these.
    fn turned<T: Real>(self, view: &View<'_, T>, vector: Vec3<T>) -> Vec3<T> {
        match self {
            Self::World => vector,
            Self::Body => view.attitude().inverse_rotate(vector),
        }
    }
}

/// What a term is about: the vehicle, or another body, such as its load.
#[derive(Clone, Copy, Debug)]
struct Subject(Option<FreeBody>);

impl Subject {
    /// Reads the setting `body`. Without it, it is the vehicle.
    fn read<T: Real>(settings: &mut Settings, setup: &Setup<T>) -> Result<Self, EnvError> {
        Ok(Self(if settings.has("body") { Some(setup.free_body(settings)?) } else { None }))
    }

    fn position<T: Real>(self, view: &View<'_, T>) -> Vec3<T> {
        self.0.map_or_else(|| view.position(), |body| body.position(view.state))
    }

    fn velocity<T: Real>(self, view: &View<'_, T>) -> Vec3<T> {
        self.0.map_or_else(|| view.velocity(), |body| body.velocity(view.state))
    }
}

/// What a term about touching looks at.
#[derive(Clone, Copy, Debug)]
enum What {
    Anything,
    World,
    Vehicle,
}

impl What {
    /// Reads the setting `what`.
    fn read(settings: &mut Settings) -> Result<Self, EnvError> {
        let choices = ["anything", "world", "vehicle"];
        let choice = settings.choice("what", Some("anything"), &choices)?;
        Ok([Self::Anything, Self::World, Self::Vehicle][choice])
    }

    fn is_touched<T>(self, touch: &Touch<T>) -> bool {
        match self {
            Self::Anything => touch.world || touch.vehicle,
            Self::World => touch.world,
            Self::Vehicle => touch.vehicle,
        }
    }
}

/// A box in the world.
struct Space<T> {
    low: Vec3<T>,
    high: Vec3<T>,
}

impl<T: Real> Space<T> {
    /// Reads the settings `low` and `high`.
    fn read(settings: &mut Settings) -> Result<Self, EnvError> {
        let low = settings.numbers("low", [-5.0, -5.0, -1.0])?;
        let high = settings.numbers("high", [5.0, 5.0, 5.0])?;
        if low.iter().zip(&high).any(|(low, high)| low >= high) {
            return Err(settings.error("'low' must be below 'high' for every axis"));
        }
        let vector = |corner: [f64; 3]| Vec3::from_array(corner.map(T::from_f64));
        Ok(Self { low: vector(low), high: vector(high) })
    }

    fn has(&self, place: Vec3<T>) -> bool {
        let is_negative = |vector: Vec3<T>| vector.to_array().iter().any(|side| *side < T::ZERO);
        !is_negative(place - self.low) && !is_negative(self.high - place)
    }
}

fn write<T: Real>(vector: Vec3<T>, values: &mut [T]) {
    values.copy_from_slice(&[vector.x, vector.y, vector.z]);
}
