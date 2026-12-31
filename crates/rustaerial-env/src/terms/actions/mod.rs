//! Action levels: what the numbers of an action mean.

mod flight;
mod motor;

use rustaerial_math::Real;

use crate::registry::{Action, Entry};
use flight::{Flight, Level};
use motor::Motor;

pub(crate) fn list<T: Real>() -> Vec<Entry<T, dyn Action<T>>> {
    vec![
        Entry {
            name: "motor",
            summary: "One number for each actuator: -1 is the least control value and 1 the most",
            make: |settings, setup| Ok(Box::new(Motor::new(settings, setup)?)),
        },
        Entry {
            name: "rates",
            summary: "The thrust, and how fast the vehicle turns about each of its axes",
            make: |settings, setup| Ok(Box::new(Flight::new(settings, setup, Level::Rates)?)),
        },
        Entry {
            name: "attitude",
            summary: "The thrust, roll and pitch, and how fast the heading changes",
            make: |settings, setup| Ok(Box::new(Flight::new(settings, setup, Level::Attitude)?)),
        },
        Entry {
            name: "velocity",
            summary: "The velocity in world axes, and how fast the heading changes",
            make: |settings, setup| Ok(Box::new(Flight::new(settings, setup, Level::Velocity)?)),
        },
        Entry {
            name: "position",
            summary: "A place in a box in the world, and the heading",
            make: |settings, setup| Ok(Box::new(Flight::new(settings, setup, Level::Position)?)),
        },
    ]
}
