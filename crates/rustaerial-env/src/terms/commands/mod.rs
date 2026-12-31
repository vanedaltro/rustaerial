//! What vehicles are told to do.

mod gates;
mod landing;
mod trajectory;

use rustaerial_math::{Real, Vec3};

use crate::registry::{Command, Entry};
use crate::{Draw, EnvError, Field, Settings, View};
use gates::Gates;
use landing::Landing;
use trajectory::Trajectory;

pub(crate) fn list<T: Real>() -> Vec<Entry<T, dyn Command<T>>> {
    vec![
        Entry {
            name: "position",
            summary: "A place in the world where the vehicle should be",
            make: |settings, _| Ok(Box::new(Position(Place::read(settings, [0.0, 0.0, 1.0])?))),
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

struct Position<T>(Place<T>);

impl<T: Real> Command<T> for Position<T> {
    fn fields(&self) -> Vec<Field> {
        Field::vector("m")
    }

    fn start(&self, view: &View<'_, T>, _: &mut Draw, values: &mut [T]) {
        super::write(self.0.of(view), values);
    }
}

/// The three numbers of a vector with something before and after the letter of the axis.
fn vector(before: &str, after: &str, unit: &str) -> [Field; 3] {
    ["x", "y", "z"].map(|axis| Field::new(&format!("{before}{axis}{after}"), unit))
}
