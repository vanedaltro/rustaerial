use std::ops::Range;

use rustaerial_math::Real;

use super::{Space, Subject, What};
use crate::registry::{End, Entry};
use crate::{CommandPlace, View};

pub(crate) fn list<T: Real>() -> Vec<Entry<T, dyn End<T>>> {
    vec![
        Entry {
            name: "too_far",
            summary: "The vehicle, or another `body`, is further than `distance` from the \
                      commanded position",
            make: |settings, setup| {
                let target = setup.position_command(settings, "target")?;
                let subject = Subject::read(settings, setup)?;
                let distance = T::from_f64(settings.positive("distance", 2.0)?);
                Ok(Box::new(TooFar { target, subject, distance }))
            },
        },
        Entry {
            name: "outside",
            summary: "The vehicle has left the box in the world between `low` and `high`",
            make: |settings, _| Ok(Box::new(Outside(Space::read(settings)?))),
        },
        Entry {
            name: "tilted",
            summary: "The vehicle is tilted by more than `angle` in rad",
            make: |settings, _| {
                let angle = settings.within("angle", 1.5, [0.0, std::f64::consts::PI])?;
                Ok(Box::new(Tilted(T::from_f64(angle.cos()))))
            },
        },
        Entry {
            name: "touching",
            summary: "The vehicle touched something",
            make: |settings, _| Ok(Box::new(Touching(What::read(settings)?))),
        },
        Entry {
            name: "impact",
            summary: "The vehicle met something faster than `speed` in m/s",
            make: |settings, _| Ok(Box::new(Impact(T::from_f64(settings.positive("speed", 1.0)?)))),
        },
        Entry {
            name: "gate_missed",
            summary: "The vehicle flew past the next gate instead of through it",
            make: |settings, setup| {
                let find = |command: &CommandPlace| command.column("missed");
                let column = setup.command(settings, "target", "has gates", "gates", find)?;
                Ok(Box::new(Shown(column)))
            },
        },
        Entry {
            name: "landed",
            summary: "The vehicle stands where it should",
            make: |settings, setup| {
                let find = |command: &CommandPlace| command.column("landed");
                let what = "is a place to land";
                Ok(Box::new(Shown(setup.command(settings, "target", what, "landing", find)?)))
            },
        },
    ]
}

struct TooFar<T> {
    target: Range<usize>,
    subject: Subject,
    distance: T,
}

impl<T: Real> End<T> for TooFar<T> {
    fn has_ended(&self, view: &View<'_, T>) -> bool {
        (view.command_vector(&self.target) - self.subject.position(view)).norm() > self.distance
    }
}

struct Outside<T>(Space<T>);

impl<T: Real> End<T> for Outside<T> {
    fn has_ended(&self, view: &View<'_, T>) -> bool {
        !self.0.has(view.position())
    }
}

/// With the cosine of the angle.
struct Tilted<T>(T);

impl<T: Real> End<T> for Tilted<T> {
    fn has_ended(&self, view: &View<'_, T>) -> bool {
        view.up().z < self.0
    }
}

struct Touching(What);

impl<T: Real> End<T> for Touching {
    fn has_ended(&self, view: &View<'_, T>) -> bool {
        self.0.is_touched(&view.touch())
    }
}

struct Impact<T>(T);

impl<T: Real> End<T> for Impact<T> {
    fn has_ended(&self, view: &View<'_, T>) -> bool {
        view.touch().impact > self.0
    }
}

/// A command has noticed it.
struct Shown(usize);

impl<T: Real> End<T> for Shown {
    fn has_ended(&self, view: &View<'_, T>) -> bool {
        view.commands()[self.0] != T::ZERO
    }
}
