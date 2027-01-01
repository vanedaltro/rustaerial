use std::ops::Range;

use rustaerial_math::{Real, Vec3};

use super::{Space, Subject, What};
use crate::registry::{Entry, Reward};
use crate::{EnvError, Settings, Setup, View};

pub(crate) fn list<T: Real>() -> Vec<Entry<T, dyn Reward<T>>> {
    vec![
        Entry {
            name: "closeness",
            summary: "1 if the vehicle, or another `body`, is at the commanded position, and \
                      exp(-1/2) at the distance `width` from it",
            make: |settings, setup| {
                let target = setup.position_command(settings, "target")?;
                let subject = Subject::read(settings, setup)?;
                let width = T::from_f64(settings.positive("width", 0.5)?);
                Ok(Box::new(Closeness { target, subject, width }))
            },
        },
        Entry {
            name: "velocity_match",
            summary: "1 at the commanded velocity, and exp(-1/2) if it is off by `width`",
            make: |settings, setup| {
                let target = setup.velocity_command(settings)?;
                let width = T::from_f64(settings.positive("width", 1.0)?);
                Ok(Box::new(VelocityMatch { target, width }))
            },
        },
        Entry {
            name: "upright",
            summary: "The cosine of the tilt: 1 upright, 0 on the side, -1 upside down",
            make: |_, _| Ok(Box::new(Upright)),
        },
        Entry { name: "alive", summary: "1 for every action", make: |_, _| Ok(Box::new(Alive)) },
        Entry {
            name: "turning",
            summary: "The square of the turn rate in (rad/s)^2, with a factor for each axis; \
                      give it a negative weight",
            make: |settings, _| {
                let factors = settings.numbers("axes", [1.0; 3])?.map(T::from_f64);
                Ok(Box::new(Turning(Vec3::from_array(factors))))
            },
        },
        Entry {
            name: "speed",
            summary: "The square of the speed in (m/s)^2 of the vehicle, or of another `body`; \
                      give it a negative weight",
            make: |settings, setup| Ok(Box::new(Speed(Subject::read(settings, setup)?))),
        },
        Entry {
            name: "action_change",
            summary: "The sum of the squares of how the action changed; give it a negative weight",
            make: |_, _| Ok(Box::new(ActionChange)),
        },
        Entry {
            name: "effort",
            summary: "The sum of the squares of the action; give it a negative weight",
            make: |_, _| Ok(Box::new(Effort)),
        },
        Entry {
            name: "touching",
            summary: "1 if the vehicle touched something during the action; give it a negative \
                      weight",
            make: |settings, _| Ok(Box::new(Touching(What::read(settings)?))),
        },
        Entry {
            name: "outside",
            summary: "1 if the vehicle has left the box in the world between `low` and `high`; \
                      give it a negative weight",
            make: |settings, _| Ok(Box::new(Outside(Space::read(settings)?))),
        },
        Entry {
            name: "crowding",
            summary: "How much other vehicles are closer than `distance`: from 0 there to 1 at \
                      the same place, added up; give it a negative weight",
            make: |settings, _| {
                Ok(Box::new(Crowding(T::from_f64(settings.positive("distance", 1.0)?))))
            },
        },
        Entry {
            name: "impact",
            summary: "The speed in m/s with which the vehicle met something during the action; \
                      give it a negative weight",
            make: |_, _| Ok(Box::new(Impact)),
        },
        Entry {
            name: "gate_passed",
            summary: "1 when the vehicle flew through the next gate",
            make: |settings, setup| Ok(Box::new(Shown::new(settings, setup, "passed")?)),
        },
        Entry {
            name: "gate_progress",
            summary: "How many metres the vehicle came closer to the next gate",
            make: |settings, setup| Ok(Box::new(Shown::new(settings, setup, "gained")?)),
        },
        Entry {
            name: "landed",
            summary: "1 while the vehicle stands where it should",
            make: |settings, setup| Ok(Box::new(Shown::new(settings, setup, "landed")?)),
        },
    ]
}

/// 1 without a difference, and less the larger it is.
fn bell<T: Real>(difference: Vec3<T>, width: T) -> T {
    let distance = difference.norm() / width;
    (-T::HALF * distance * distance).exp()
}

struct Closeness<T> {
    target: Range<usize>,
    subject: Subject,
    width: T,
}

impl<T: Real> Reward<T> for Closeness<T> {
    fn reward(&self, view: &View<'_, T>) -> T {
        bell(view.command_vector(&self.target) - self.subject.position(view), self.width)
    }
}

struct VelocityMatch<T> {
    target: Range<usize>,
    width: T,
}

impl<T: Real> Reward<T> for VelocityMatch<T> {
    fn reward(&self, view: &View<'_, T>) -> T {
        bell(view.command_vector(&self.target) - view.velocity(), self.width)
    }
}

struct Upright;

impl<T: Real> Reward<T> for Upright {
    fn reward(&self, view: &View<'_, T>) -> T {
        view.up().z
    }
}

struct Alive;

impl<T: Real> Reward<T> for Alive {
    fn reward(&self, _: &View<'_, T>) -> T {
        T::ONE
    }
}

struct Turning<T>(Vec3<T>);

impl<T: Real> Reward<T> for Turning<T> {
    fn reward(&self, view: &View<'_, T>) -> T {
        let rate = view.turn_rate();
        rate.dot(rate.component_mul(self.0))
    }
}

struct Speed(Subject);

impl<T: Real> Reward<T> for Speed {
    fn reward(&self, view: &View<'_, T>) -> T {
        let velocity = self.0.velocity(view);
        velocity.dot(velocity)
    }
}

struct ActionChange;

impl<T: Real> Reward<T> for ActionChange {
    fn reward(&self, view: &View<'_, T>) -> T {
        let pairs = view.action().iter().zip(view.previous_action());
        pairs.fold(T::ZERO, |sum, (now, before)| sum + (*now - *before) * (*now - *before))
    }
}

struct Effort;

impl<T: Real> Reward<T> for Effort {
    fn reward(&self, view: &View<'_, T>) -> T {
        view.action().iter().fold(T::ZERO, |sum, value| sum + *value * *value)
    }
}

struct Touching(What);

impl<T: Real> Reward<T> for Touching {
    fn reward(&self, view: &View<'_, T>) -> T {
        if self.0.is_touched(&view.touch()) { T::ONE } else { T::ZERO }
    }
}

struct Outside<T>(Space<T>);

impl<T: Real> Reward<T> for Outside<T> {
    fn reward(&self, view: &View<'_, T>) -> T {
        if self.0.has(view.position()) { T::ZERO } else { T::ONE }
    }
}

/// With the distance at which it begins.
struct Crowding<T>(T);

impl<T: Real> Reward<T> for Crowding<T> {
    fn reward(&self, view: &View<'_, T>) -> T {
        let others = (0..view.setup.vehicles.len()).filter(|&agent| agent != view.agent);
        others.fold(T::ZERO, |sum, agent| {
            let distance = (view.of(agent).position() - view.position()).norm();
            sum + distance.select_less(self.0, T::ONE - distance / self.0, T::ZERO)
        })
    }
}

struct Impact;

impl<T: Real> Reward<T> for Impact {
    fn reward(&self, view: &View<'_, T>) -> T {
        view.touch().impact
    }
}

/// A number that a command has found out.
struct Shown(usize);

impl Shown {
    fn new<T: Real>(
        settings: &mut Settings,
        setup: &Setup<T>,
        field: &str,
    ) -> Result<Self, EnvError> {
        let example = if field == "landed" { "landing" } else { "gates" };
        let what = format!("knows '{field}'");
        let find = |command: &crate::CommandPlace| command.column(field);
        Ok(Self(setup.command(settings, "target", &what, example, find)?))
    }
}

impl<T: Real> Reward<T> for Shown {
    fn reward(&self, view: &View<'_, T>) -> T {
        view.commands()[self.0]
    }
}
