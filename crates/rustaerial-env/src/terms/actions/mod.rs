//! Action levels: what the numbers of an action mean.

mod flight;
mod motor;
mod properties;

use rustaerial_math::Real;
use rustaerial_model::Range;

use crate::registry::{Action, Entry};
use flight::{Flight, Level};
use motor::Motor;
use properties::PropertyCommands;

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
        Entry {
            name: "properties",
            summary: "Named numbers of an aircraft, such as the output of a channel of its control \
                      system, which the action can replace",
            make: |settings, setup| Ok(Box::new(PropertyCommands::new(settings, setup)?)),
        },
    ]
}

/// The number of an action, from -1 to 1, that gives this value, or the nearest one.
fn share<T: Real>(range: &Range<T>, value: T) -> T {
    let half = (range.upper - range.lower) * T::HALF;
    if half > T::ZERO { within((value - range.lower) / half - T::ONE, T::ONE) } else { T::ZERO }
}

/// The number that is nearest to `value` from `-most` to `most`.
fn within<T: Real>(value: T, most: T) -> T {
    let value = value.select_less(-most, -most, value);
    most.select_less(value, most, value)
}
