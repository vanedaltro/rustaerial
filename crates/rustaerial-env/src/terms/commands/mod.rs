//! What vehicles are told to do.

mod formation;
mod gates;
mod landing;
mod trajectory;

use rustaerial_math::{Real, Vec3};

use crate::registry::{Command, Entry};
use crate::setup::FreeBody;
use crate::{Draw, EnvError, Field, Settings, View};
use formation::Formation;
use gates::Gates;
use landing::Landing;
use trajectory::Trajectory;

pub(crate) fn list<T: Real>() -> Vec<Entry<T, dyn Command<T>>> {
    vec![
        Entry {
            name: "position",
            summary: "A place in the world where the vehicle should be. With `spread`, another \
                      one in every episode, up to so far away along each axis",
            make: |settings, _| {
                let place = Place::read(settings, [0.0, 0.0, 1.0])?;
                Ok(Box::new(Position { place, spread: spread(settings)? }))
            },
        },
        Entry {
            name: "body",
            summary: "Where another body that moves freely is, such as a load, and its velocity. \
                      `offset` is added to its place",
            make: |settings, setup| {
                let body = setup.free_body(settings)?;
                let offset = settings.numbers("offset", [0.0; 3])?.map(T::from_f64);
                Ok(Box::new(Followed { body, offset: Vec3::from_array(offset) }))
            },
        },
        Entry {
            name: "formation",
            summary: "For each vehicle its own place in a level grid, which moves straight on",
            make: |settings, setup| Ok(Box::new(Formation::new(settings, setup)?)),
        },
        Entry {
            name: "trajectory",
            summary: "A point that flies a circle or a figure eight, with another size, speed and \
                      direction in every episode",
            make: |settings, setup| Ok(Box::new(Trajectory::new(settings, setup)?)),
        },
        Entry {
            name: "gates",
            summary: "Gates to fly through one after the other, again and again. It finds passes \
                      between two actions too",
            make: |settings, _| Ok(Box::new(Gates::new(settings)?)),
        },
        Entry {
            name: "landing",
            summary: "A place on the ground, and how long the vehicle has been standing on it",
            make: |settings, setup| Ok(Box::new(Landing::new(settings, setup)?)),
        },
    ]
}

/// A place in the world, or one that moves with where the model has the vehicle.
struct Place<T> {
    position: Vec3<T>,
    is_from_start: bool,
}

impl<T: Real> Place<T> {
    fn read(settings: &mut Settings, default: [f64; 3]) -> Result<Self, EnvError> {
        let position = settings.numbers("position", default)?.map(T::from_f64);
        let from = settings.choice("from", Some("world"), &["world", "start"])?;
        Ok(Self { position: Vec3::from_array(position), is_from_start: from == 1 })
    }

    fn of(&self, view: &View<'_, T>) -> Vec3<T> {
        if !self.is_from_start {
            return self.position;
        }
        let start = &view.setup.model.reference_positions()[view.vehicle().positions..];
        self.position + Vec3::new(start[0], start[1], start[2])
    }
}

/// The setting `spread`: how far a place can be from the usual one along each axis.
fn spread<T: Real>(settings: &mut Settings) -> Result<[T; 3], EnvError> {
    if !settings.has("spread") {
        return Ok([T::ZERO; 3]);
    }
    let spread = settings.numbers("spread", [0.0; 3])?;
    if spread.iter().any(|spread| *spread < 0.0) {
        return Err(settings.error("'spread' must not be negative"));
    }
    Ok(spread.map(T::from_f64))
}

/// A place up to `spread` beside this one.
fn beside<T: Real>(place: Vec3<T>, spread: [T; 3], draw: &mut Draw) -> Vec3<T> {
    place + Vec3::from_array(spread.map(|spread| draw.uniform([-spread, spread])))
}

struct Position<T> {
    place: Place<T>,
    spread: [T; 3],
}

impl<T: Real> Command<T> for Position<T> {
    fn fields(&self) -> Vec<Field> {
        Field::vector("m")
    }

    fn start(&self, view: &View<'_, T>, draw: &mut Draw, values: &mut [T]) {
        super::write(beside(self.place.of(view), self.spread, draw), values);
    }
}

struct Followed<T> {
    body: FreeBody,
    offset: Vec3<T>,
}

impl<T: Real> Command<T> for Followed<T> {
    fn fields(&self) -> Vec<Field> {
        vector("", "", "m").into_iter().chain(vector("velocity_", "", "m/s")).collect()
    }

    fn start(&self, view: &View<'_, T>, _: &mut Draw, values: &mut [T]) {
        super::write(self.body.position(view.state) + self.offset, &mut values[..3]);
        super::write(self.body.velocity(view.state), &mut values[3..]);
    }

    fn update(&self, view: &View<'_, T>, draw: &mut Draw, values: &mut [T]) {
        self.start(view, draw, values);
    }
}

/// The three numbers of a vector with something before and after the letter of the axis.
fn vector(before: &str, after: &str, unit: &str) -> [Field; 3] {
    ["x", "y", "z"].map(|axis| Field::new(&format!("{before}{axis}{after}"), unit))
}
